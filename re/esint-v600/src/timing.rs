//! Hardware geometry, scan-mode resolution lookup, `StShift` fast-dump timing,
//! 64-entry CCD Timing Generator (TG) compiler, stepper motor kinematic ramp
//! generator, static slew moves, and `SYMBOL_807` scan-start hardware programming.

use crate::tables::*;
use crate::usb::V600Usb;

/// CCD shift / shutter / fast-dump timing descriptor (mirrors `stShift`).
#[derive(Debug, Clone, Copy, Default)]
pub struct StShift {
    pub lamp_on_max: u32,
    pub min_active_time: u32,
    pub min_line_period: u32,
    pub start_pixel: u16,
    pub end_pixel: u16,
    pub shutter_base: u32,
    pub ccd_period: u32,
    pub shutter_r: u32,
    pub shutter_g: u32,
    pub shutter_b: u32,
    pub ratio_r: u32,
    pub ratio_g: u32,
    pub ratio_b: u32,
    pub tg_pulse_start: u32,
    pub tg_pulse_end: u32,
    pub dump_end: u32,
    pub dump_start: u32,
}

impl StShift {
    /// Convert to the 8 `u32` timing fields passed to `1E 21` and the TG compiler.
    pub fn to_ccd_time_fields(&self) -> [u32; 8] {
        [
            self.ccd_period,
            self.shutter_r,
            self.shutter_g,
            self.shutter_b,
            self.dump_end,
            self.dump_start,
            self.tg_pulse_start,
            self.tg_pulse_end,
        ]
    }
}

/// Complete scan configuration & derived hardware/pipeline parameters.
#[derive(Debug, Clone)]
pub struct ScanContext {
    // Request fields (from ESC/I or direct API)
    pub req_x_dpi: u32,
    pub req_y_dpi: u32,
    pub x_offset: u32,
    pub y_offset: u32,
    pub x_width: u32,
    pub y_lines: u32,
    pub color_mode: u8,
    pub req_depth: u8,
    pub option: u8,          // 0=FBF, 1/4=TPU visible, 3=TPU IR
    pub scan_speed_mode: u8, // 0=normal, 1=high-speed
    pub block_lines: u16,
    pub gamma_mode: u8,      // 3=linear, 4=power ~1.8
    pub threshold: u8,
    pub film_type: u8,       // 0=positive, 1=negative
    pub disable_shading: bool,
    pub flags_28: u8,

    // Derived source booleans
    pub is_tpu: bool,
    pub is_ir: bool,
    pub is_fbf: bool,

    // Table lookup results
    pub hw_x_dpi: u32,
    pub ccd_mode_idx: u8,
    pub hw_x_scale: u32,
    pub sw_x_scale: u32,
    pub motor_num: u8,
    pub motor_den: u8,
    pub period_quantum: u32,
    pub line_period_us: u32,
    pub tpu_sh_min: u32,
    pub tpu_sh_max: u32,
    pub tpu_exp_max: u32,
    pub gain_default: [u8; 3],
    pub gain_min: [u8; 3],
    pub gain_max: [u8; 3],

    // Geometry & pipeline flags (`SYMBOL_482` / `SYMBOL_480`)
    pub hw_bpp: u8,
    pub post_sw_bpp: u8,
    pub out_bpp: u8,
    pub aligned_px: u32,
    pub hw_ccd_px: u32,
    pub eff_ccd_px: u32,
    pub pre_sw_width: u32,
    pub eff_width: u32,
    pub hw_start_px: u32,
    pub hw_end_px: u32,
    pub min_line_time_us: u32,
    pub raw_usb_line_bytes: usize,
    pub l2l_buf_line_bytes: usize,
    pub post_sw_line_bytes: usize,
    pub host_out_line_bytes: usize,
    pub fir_mode: u8,
    pub pass2_chroma_smooth: bool,
    pub streak_enabled: bool,
    pub streak_thresh: [u32; 3],
    pub despike_enabled: bool,
    pub to_gray_sw: bool,
    pub to_mono1_sw: bool,
    pub line_seq_rgb: bool,
    pub dropout_mode: u8, // 0=none, 1=R/G/B dropout software
    pub hw_single_ch: bool,
    pub y_avg2: bool,
    pub y_avg4: bool,

    // Vertical & block geometry
    pub l2l_max_depth: u32,
    pub total_hw_lines: u32,
    pub trailing_pad_lines: u32,
    pub target_y_step: u32,
    pub usb_block_lines: u16,
    pub usb_last_block_lines: u16,
    pub usb_num_blocks: u32,
    pub host_block_lines: u16,
    pub host_last_block_lines: u16,
    pub host_num_blocks: u32,
    pub host_block_bytes: usize,
    pub host_last_block_bytes: usize,

    // Hardware & calibration state
    pub tpu_attached: bool,
    pub eeprom_fbf_valid: bool,
    pub eeprom_x_off: u16,
    pub fbf_lamp_cmd: u8,
    pub lamp1_pwm: u32,
    pub lamp2_pwm: u32,
    pub tpu_lamp_pwm: u32,
    pub cal_base_pos: u32,
    pub post_cal_pos: u32,
    pub gamma_codes: [u8; 3],
    pub gamma_exposure_scaled: bool,
    pub fast_mode: bool,
    pub service_flag_2b: u8,

    // Shading state
    pub sh_bit_split: u8,
    pub sh_rshifts: u8,
    pub white_min: [u16; 3],
    pub dark_min: [u16; 6],
    pub shading_packed: Option<Vec<u16>>,

    // TPU Negative & IR alignment state
    pub tpu_neg_shutters: [u32; 3],
    pub tpu_neg_div_rgb: [u32; 3],
    pub tpu_neg_saved_gains: [u8; 3],
    pub ir_x_zoom: u32,
    pub ir_y_offset: i32,
    pub alt_x_width: u32,
    pub alt_x_offset_delta: i32,
    pub tpu_ir_mode6: bool,

    // Active shifts (slot 3 = main scan)
    pub main_shift: StShift,
}

impl Default for ScanContext {
    fn default() -> Self {
        Self {
            req_x_dpi: 400,
            req_y_dpi: 400,
            x_offset: 0,
            y_offset: 0,
            x_width: 128,
            y_lines: 32,
            color_mode: 0x13,
            req_depth: 8,
            option: 0,
            scan_speed_mode: 0,
            block_lines: 16,
            gamma_mode: 3,
            threshold: 0x80,
            film_type: 0,
            disable_shading: false,
            flags_28: 0,
            is_tpu: false,
            is_ir: false,
            is_fbf: true,
            hw_x_dpi: 400,
            ccd_mode_idx: 5,
            hw_x_scale: 100_000,
            sw_x_scale: 100_000,
            motor_num: 1,
            motor_den: 4,
            period_quantum: 0x80,
            line_period_us: 1320,
            tpu_sh_min: 0,
            tpu_sh_max: 0,
            tpu_exp_max: 0,
            gain_default: [0; 3],
            gain_min: [0; 3],
            gain_max: [63; 3],
            hw_bpp: 8,
            post_sw_bpp: 8,
            out_bpp: 8,
            aligned_px: 128,
            hw_ccd_px: 128,
            eff_ccd_px: 128,
            pre_sw_width: 128,
            eff_width: 128,
            hw_start_px: 107,
            hw_end_px: 235,
            min_line_time_us: 1320,
            raw_usb_line_bytes: 384,
            l2l_buf_line_bytes: 384,
            post_sw_line_bytes: 384,
            host_out_line_bytes: 384,
            fir_mode: 0,
            pass2_chroma_smooth: false,
            streak_enabled: false,
            streak_thresh: [0; 3],
            despike_enabled: false,
            to_gray_sw: false,
            to_mono1_sw: false,
            line_seq_rgb: false,
            dropout_mode: 0,
            hw_single_ch: false,
            y_avg2: false,
            y_avg4: false,
            l2l_max_depth: 0,
            total_hw_lines: 32,
            trailing_pad_lines: 0,
            target_y_step: 0x041C,
            usb_block_lines: 32,
            usb_last_block_lines: 32,
            usb_num_blocks: 1,
            host_block_lines: 16,
            host_last_block_lines: 16,
            host_num_blocks: 2,
            host_block_bytes: 0,
            host_last_block_bytes: 0,
            tpu_attached: true,
            eeprom_fbf_valid: false,
            eeprom_x_off: 0,
            fbf_lamp_cmd: 0x0A,
            lamp1_pwm: 0,
            lamp2_pwm: 0,
            tpu_lamp_pwm: 0,
            cal_base_pos: 0,
            post_cal_pos: 0,
            gamma_codes: [10, 10, 10],
            gamma_exposure_scaled: false,
            fast_mode: false,
            service_flag_2b: 0,
            sh_bit_split: 0,
            sh_rshifts: 0,
            white_min: [0; 3],
            dark_min: [0; 6],
            shading_packed: None,
            tpu_neg_shutters: [0; 3],
            tpu_neg_div_rgb: [1000, 1000, 1000],
            tpu_neg_saved_gains: [0; 3],
            ir_x_zoom: 100_000,
            ir_y_offset: 0,
            alt_x_width: 0,
            alt_x_offset_delta: 0,
            tpu_ir_mode6: false,
            main_shift: StShift::default(),
        }
    }
}

impl ScanContext {
    /// High-speed clock predicate (`SYMBOL_489`): `is_fbf && req_x_dpi <= 1600`.
    pub fn high_speed(&self) -> bool {
        self.is_fbf && self.req_x_dpi <= 1600
    }

    pub fn geom(&self) -> &'static CcdModeGeom {
        &CCD_MODE_GEOMETRY[self.ccd_mode_idx as usize]
    }
}

/// Align `x` up to a multiple of `q` (when `q > 0`).
#[inline]
pub fn align_up(x: u32, q: u32) -> u32 {
    if q == 0 {
        x
    } else {
        ((x + q - 1) / q) * q
    }
}

/// Greatest common divisor for arbitrary Y DPI motor step ratio (`SYMBOL_805`).
pub fn gcd_u32(mut a: u32, mut b: u32) -> u32 {
    while b != 0 {
        let t = a % b;
        a = b;
        b = t;
    }
    a.max(1)
}

/// Compute `(motor_num, motor_den)` for arbitrary `y_dpi` (`SYMBOL_805`).
pub fn motor_ratio_for_dpi(y_dpi: u32) -> (u8, u8) {
    let g = gcd_u32(y_dpi, 1600);
    ((y_dpi / g) as u8, (1600 / g) as u8)
}

/// Map `hw_x_dpi` to `ccd_mode_idx` (`0..=5`).
pub fn hw_dpi_to_ccd_mode(hw_x_dpi: u32) -> u8 {
    match hw_x_dpi {
        6400 => 0,
        3200 => 1,
        1600 => 2,
        800 => 3,
        533 => 4,
        _ => 5, // 400
    }
}

/// Resolve `scan_x_tables` and `scan_y_tables` into `ScanContext` (`SYMBOL_797`).
pub fn resolve_scan_tables(ctx: &mut ScanContext) {
    ctx.is_tpu = ctx.tpu_attached && matches!(ctx.option, 1 | 3 | 4);
    ctx.is_ir = ctx.tpu_attached && ctx.option == 3;
    ctx.is_fbf = !ctx.is_tpu;

    ctx.hw_x_scale = 100_000;
    ctx.sw_x_scale = 100_000;
    ctx.hw_x_dpi = ctx.req_x_dpi;
    ctx.motor_num = 1;
    ctx.motor_den = 1;
    ctx.period_quantum = 0x80;
    ctx.line_period_us = 0;

    let color_off = if ctx.req_depth == 1 {
        2
    } else if ctx.color_mode == 0x12 || ctx.color_mode == 0x13 {
        0
    } else {
        1
    };

    if ctx.is_ir {
        let base = if ctx.tpu_ir_mode6 { 3 } else { 0 };
        let grp = base + color_off;
        let xrow = SCAN_X_TPU_IR[grp]
            .iter()
            .find(|r| r.req_x_dpi == ctx.req_x_dpi)
            .unwrap_or_else(|| SCAN_X_TPU_IR[grp].last().unwrap());
        let yrow = SCAN_Y_TPU_IR[grp]
            .iter()
            .find(|r| r.req_y_dpi == ctx.req_y_dpi)
            .unwrap_or_else(|| SCAN_Y_TPU_IR[grp].last().unwrap());

        ctx.hw_x_dpi = xrow.hw_x_dpi;
        ctx.hw_x_scale = xrow.hw_x_scale;
        ctx.sw_x_scale = xrow.sw_x_scale;
        ctx.tpu_sh_min = xrow.tpu_sh_min;
        ctx.tpu_sh_max = xrow.tpu_sh_max;
        ctx.gain_default = xrow.gain_default;
        ctx.gain_min = xrow.gain_min;
        ctx.gain_max = xrow.gain_max;

        ctx.ccd_mode_idx = hw_dpi_to_ccd_mode(ctx.hw_x_dpi);
        ctx.motor_num = yrow.motor_num;
        ctx.motor_den = yrow.motor_den;
        ctx.period_quantum = yrow.period_quantum;
        ctx.tpu_exp_max = align_up(xrow.tpu_exp_max, ctx.period_quantum);
        ctx.line_period_us = yrow.line_times_ccd_5_to_0[5 - ctx.ccd_mode_idx as usize];
        return;
    }

    let base = if ctx.scan_speed_mode == 1 { 3 } else { 0 };
    let grp = base + color_off;

    if ctx.is_fbf {
        let xrow = SCAN_X_FBF[grp]
            .iter()
            .find(|r| r.req_x_dpi == ctx.req_x_dpi)
            .unwrap_or_else(|| SCAN_X_FBF[grp].last().unwrap());
        // `SYMBOL_834` (`SCAN_Y_FBF_A`) omits 2400 dpi (duplicating 3200 dpi), so `libesintA1`'s
        // `SYMBOL_797` search falls through into adjacent `SYMBOL_836` (`SCAN_Y_FBF_B`).
        let yrow = SCAN_Y_FBF_A[grp]
            .iter()
            .find(|r| r.req_y_dpi == ctx.req_y_dpi)
            .or_else(|| SCAN_Y_FBF_B[grp].iter().find(|r| r.req_y_dpi == ctx.req_y_dpi))
            .unwrap_or_else(|| SCAN_Y_FBF_A[grp].last().unwrap());

        ctx.hw_x_dpi = xrow.hw_x_dpi;
        ctx.hw_x_scale = xrow.hw_x_scale;
        ctx.sw_x_scale = xrow.sw_x_scale;
        ctx.gain_default = xrow.gain_default;
        ctx.gain_min = xrow.gain_min;
        ctx.gain_max = xrow.gain_max;

        ctx.ccd_mode_idx = hw_dpi_to_ccd_mode(ctx.hw_x_dpi);
        ctx.motor_num = yrow.motor_num;
        ctx.motor_den = yrow.motor_den;
        ctx.period_quantum = yrow.period_quantum;
        ctx.line_period_us = yrow.line_times_ccd_5_to_0[5 - ctx.ccd_mode_idx as usize];
    } else if ctx.film_type == 0 {
        // TPU Positive
        let xrow = SCAN_X_TPU_POS[grp]
            .iter()
            .find(|r| r.req_x_dpi == ctx.req_x_dpi)
            .unwrap_or_else(|| SCAN_X_TPU_POS[grp].last().unwrap());
        let yrow = SCAN_Y_TPU_POS[grp]
            .iter()
            .find(|r| r.req_y_dpi == ctx.req_y_dpi)
            .unwrap_or_else(|| SCAN_Y_TPU_POS[grp].last().unwrap());

        ctx.hw_x_dpi = xrow.hw_x_dpi;
        ctx.hw_x_scale = xrow.hw_x_scale;
        ctx.sw_x_scale = xrow.sw_x_scale;
        ctx.tpu_sh_min = xrow.tpu_sh_min;
        ctx.tpu_sh_max = xrow.tpu_sh_max;
        ctx.gain_default = xrow.gain_default;
        ctx.gain_min = xrow.gain_min;
        ctx.gain_max = xrow.gain_max;

        ctx.ccd_mode_idx = hw_dpi_to_ccd_mode(ctx.hw_x_dpi);
        ctx.motor_num = yrow.motor_num;
        ctx.motor_den = yrow.motor_den;
        ctx.period_quantum = yrow.period_quantum;
        ctx.tpu_exp_max = align_up(xrow.tpu_exp_max, ctx.period_quantum);
    } else {
        // TPU Negative
        let xrow = SCAN_X_TPU_NEG[grp]
            .iter()
            .find(|r| r.req_x_dpi == ctx.req_x_dpi)
            .unwrap_or_else(|| SCAN_X_TPU_NEG[grp].last().unwrap());
        let yrow = SCAN_Y_TPU_NEG[grp]
            .iter()
            .find(|r| r.req_y_dpi == ctx.req_y_dpi)
            .unwrap_or_else(|| SCAN_Y_TPU_NEG[grp].last().unwrap());

        ctx.hw_x_dpi = xrow.hw_x_dpi;
        ctx.hw_x_scale = xrow.hw_x_scale;
        ctx.sw_x_scale = xrow.sw_x_scale;
        ctx.tpu_sh_min = xrow.tpu_sh_min;
        ctx.tpu_sh_max = xrow.tpu_sh_max;
        ctx.gain_default = xrow.gain_default;
        ctx.gain_min = xrow.gain_min;
        ctx.gain_max = xrow.gain_max;

        ctx.ccd_mode_idx = hw_dpi_to_ccd_mode(ctx.hw_x_dpi);
        ctx.motor_num = yrow.motor_num;
        ctx.motor_den = yrow.motor_den;
        ctx.period_quantum = yrow.period_quantum;
        ctx.tpu_exp_max = align_up(xrow.tpu_exp_max, ctx.period_quantum);
    }
}

/// Compute horizontal window, pixel alignment, byte strides, FIR, and streak thresholds (`SYMBOL_482`).
pub fn compute_x_geometry(ctx: &mut ScanContext) {
    ctx.to_gray_sw = false;
    ctx.to_mono1_sw = false;
    ctx.line_seq_rgb = false;
    ctx.streak_enabled = true;
    ctx.pass2_chroma_smooth = false;
    ctx.hw_single_ch = false;
    ctx.dropout_mode = 0;
    ctx.fir_mode = 0;
    ctx.despike_enabled = false;
    ctx.y_avg2 = false;
    ctx.y_avg4 = false;
    ctx.streak_thresh = [0; 3];

    if matches!(ctx.hw_x_dpi, 6400 | 3200) || (ctx.hw_x_dpi == 1600 && ctx.req_x_dpi == 1600) {
        ctx.fir_mode = 2;
    }

    ctx.out_bpp = ctx.req_depth;

    match ctx.color_mode {
        0x12 | 0x13 => {
            // Color RGB
            if ctx.color_mode == 0x12 {
                ctx.line_seq_rgb = true;
            }
            ctx.hw_bpp = ctx.req_depth;
            ctx.post_sw_bpp = ctx.req_depth;
            if !ctx.is_ir {
                ctx.streak_enabled = true;
                if ctx.is_tpu {
                    if ctx.req_x_dpi >= 1600 {
                        ctx.pass2_chroma_smooth = true;
                    }
                } else if ctx.scan_speed_mode == 0 {
                    if ctx.req_x_dpi >= 400 {
                        ctx.pass2_chroma_smooth = true;
                    }
                } else if ctx.scan_speed_mode == 1 && ctx.req_x_dpi >= 800 {
                    ctx.pass2_chroma_smooth = true;
                }
            }
        }
        0x00 => {
            // Grayscale / 1-bit Lineart (hardware scans RGB, host converts to gray / 1-bit)
            ctx.to_gray_sw = true;
            ctx.streak_enabled = true;
            if ctx.req_depth == 1 {
                ctx.to_mono1_sw = true;
                ctx.hw_bpp = 8;
                ctx.post_sw_bpp = 8;
            } else {
                ctx.hw_bpp = ctx.req_depth;
                ctx.post_sw_bpp = ctx.req_depth;
            }
            if !ctx.is_ir {
                if ctx.is_tpu {
                    if ctx.req_x_dpi >= 1600 {
                        ctx.pass2_chroma_smooth = true;
                    }
                } else if ctx.req_x_dpi >= 400 {
                    ctx.pass2_chroma_smooth = true;
                }
            }
        }
        0x10 | 0x20 | 0x30 => {
            // Single-channel color dropout
            ctx.dropout_mode = match ctx.ccd_mode_idx {
                0 => 3,
                1 => 2,
                _ => 1,
            };
            ctx.streak_enabled = true;
            if ctx.req_depth == 1 {
                ctx.to_mono1_sw = true;
                ctx.hw_bpp = 8;
                ctx.post_sw_bpp = 8;
                if !ctx.is_ir && ctx.ccd_mode_idx > 3 {
                    ctx.streak_enabled = false;
                }
            } else {
                ctx.hw_bpp = ctx.req_depth;
                ctx.post_sw_bpp = ctx.req_depth;
            }
            if !ctx.is_ir {
                if ctx.is_tpu {
                    if ctx.req_x_dpi >= 1600 {
                        ctx.pass2_chroma_smooth = true;
                    }
                } else if ctx.req_x_dpi >= 400 {
                    ctx.pass2_chroma_smooth = true;
                }
            }
        }
        _ => {
            ctx.hw_bpp = ctx.req_depth;
            ctx.post_sw_bpp = ctx.req_depth;
        }
    }

    // Vertical moving average flags
    if ctx.is_tpu {
        if ctx.req_y_dpi >= 4800 {
            ctx.y_avg4 = true;
        } else if ctx.req_y_dpi == 3200 {
            ctx.y_avg2 = true;
        }
    } else if ctx.req_y_dpi == 3200 || ctx.req_y_dpi == 2400 {
        ctx.y_avg2 = true;
    } else if ctx.req_y_dpi > 3200 {
        ctx.y_avg4 = true;
    }

    if ctx.is_ir {
        ctx.fir_mode = 2;
    } else if ctx.is_tpu
        && ctx.ccd_mode_idx == 0
        && ctx.film_type == 0
        && ctx.hw_bpp != 1
        && !ctx.hw_single_ch
    {
        ctx.despike_enabled = true;
    }

    if ctx.hw_single_ch {
        ctx.streak_enabled = false;
    }

    // Effective X width (TPU IR may override via fiducial alignment)
    ctx.eff_width = if ctx.is_ir && ctx.alt_x_width != 0 {
        ctx.alt_x_width
    } else {
        ctx.x_width
    };
    ctx.pre_sw_width = if ctx.sw_x_scale == 50_000 {
        ctx.eff_width * 2
    } else {
        ctx.eff_width
    };

    // ASIC capture alignment quantum
    let align_q: u32 = if ctx.hw_x_scale == 37_500 {
        384
    } else if ctx.hw_x_scale == 75_000 {
        192
    } else if ctx.hw_bpp == 1 {
        128
    } else {
        16
    };
    ctx.aligned_px = align_up(ctx.pre_sw_width, align_q);

    // CCD optical pixel span
    if ctx.ccd_mode_idx == 0 {
        ctx.eff_ccd_px = ctx.eff_width * (100_000 / ctx.sw_x_scale);
        ctx.hw_ccd_px = ctx.aligned_px;
    } else {
        ctx.hw_ccd_px = (ctx.aligned_px * 100_000) / ctx.hw_x_scale;
        let num = ((ctx.eff_width * 100_000) / ctx.sw_x_scale) * 100_000;
        let mut eff = num / ctx.hw_x_scale;
        if num % ctx.hw_x_scale != 0 {
            eff += 4;
            if eff > ctx.hw_ccd_px {
                eff = ctx.hw_ccd_px;
            }
        }
        ctx.eff_ccd_px = eff;
    }

    // Byte widths
    let (l2l_ch, post_ch, out_ch): (u32, u32, u32) = if ctx.to_gray_sw || ctx.dropout_mode != 0 {
        let hw_ch = if ctx.hw_single_ch { 1 } else { 3 };
        (hw_ch, hw_ch, 1)
    } else {
        (3, 3, 3)
    };
    ctx.raw_usb_line_bytes = ((ctx.aligned_px * 3 * ctx.hw_bpp as u32) >> 3) as usize;
    ctx.l2l_buf_line_bytes = ((ctx.pre_sw_width * l2l_ch * ctx.hw_bpp as u32) >> 3) as usize;
    ctx.post_sw_line_bytes = ((ctx.eff_width * post_ch * ctx.post_sw_bpp as u32) >> 3) as usize;
    ctx.host_out_line_bytes = ((ctx.x_width * out_ch * ctx.out_bpp as u32) >> 3) as usize;

    // CCD optical start pixel
    let geom = CCD_MODE_GEOMETRY[ctx.ccd_mode_idx as usize];
    let base_start = if ctx.is_tpu {
        geom.tpu_start as u32
    } else {
        geom.fbf_start as u32
    };
    let mut start = base_start;

    if ctx.eeprom_fbf_valid {
        let div = geom.divisor as u32;
        if (ctx.eeprom_x_off as i16) < 0 {
            let mag = (0x8000u32 - (ctx.eeprom_x_off as u32 & 0x7FFF)) / div;
            start = start.saturating_sub(mag);
        } else {
            start = start.saturating_add(ctx.eeprom_x_off as u32 / div);
        }
    }

    if ctx.is_ir && ctx.alt_x_offset_delta != 0 {
        if ctx.alt_x_offset_delta < 0 {
            start = start.saturating_sub(ctx.alt_x_offset_delta.unsigned_abs());
        } else {
            start = start.saturating_add(ctx.alt_x_offset_delta as u32);
        }
    }

    let scaled_x_off = if ctx.ccd_mode_idx == 0 {
        if ctx.sw_x_scale == 100_000 {
            ctx.x_offset
        } else {
            ctx.x_offset * 2
        }
    } else {
        let num = ((ctx.x_offset * 100_000) / ctx.sw_x_scale) * 100_000;
        let mut off = num / ctx.hw_x_scale;
        if num % ctx.hw_x_scale != 0 {
            off += 4;
        }
        off
    };

    ctx.hw_start_px = if (ctx.flags_28 & 4) != 0 {
        start.saturating_sub(scaled_x_off)
    } else {
        start + scaled_x_off
    };
    ctx.hw_end_px = ctx.hw_start_px + ctx.hw_ccd_px;

    // Minimum line period clamp
    let end_px = ctx.hw_end_px.max(geom.total_ccd_pixels as u32);
    if !ctx.is_tpu {
        if ctx.high_speed() {
            let active = (end_px * 3) / 10;
            ctx.min_line_time_us = active + 184;
            while ctx.line_period_us.saturating_sub(184) < active {
                ctx.line_period_us += ctx.period_quantum;
            }
        } else {
            let active = end_px >> 1;
            ctx.min_line_time_us = active + 200;
            while ctx.line_period_us.saturating_sub(200) < active {
                ctx.line_period_us += ctx.period_quantum;
            }
        }
    } else {
        ctx.min_line_time_us = (end_px >> 1) + 200;
    }

    // Streak filter thresholds (matches all 9 table branches in SYMBOL_482 @ 0x3c630..0x3cc50)
    if !ctx.hw_single_ch && ctx.streak_enabled {
        let table: &[StreakThreshEntry] = if ctx.is_ir {
            if ctx.tpu_ir_mode6 {
                STREAK_THRESH_SYMBOL_630
            } else {
                STREAK_THRESH_SYMBOL_629
            }
        } else if ctx.is_tpu {
            let is_area2 = ctx.option == 4;
            if ctx.film_type == 1 {
                if is_area2 {
                    STREAK_THRESH_SYMBOL_631
                } else {
                    STREAK_THRESH_SYMBOL_632
                }
            } else if is_area2 {
                STREAK_THRESH_SYMBOL_633
            } else {
                STREAK_THRESH_SYMBOL_634
            }
        } else if ctx.scan_speed_mode == 1 {
            STREAK_THRESH_SYMBOL_627
        } else {
            STREAK_THRESH_SYMBOL_628
        };
        let entry = table
            .iter()
            .find(|e| e.max_x_dpi == ctx.hw_x_dpi)
            .unwrap_or_else(|| table.last().unwrap());
        ctx.streak_thresh = entry.thresh;
        if ctx.streak_thresh == [0, 0, 0] {
            ctx.streak_enabled = false;
        }
    }
}

/// Compute vertical line count, padding, host block sizes, and target motor step (`SYMBOL_480` + `SYMBOL_484`).
pub fn compute_y_geometry(ctx: &mut ScanContext) {
    let base_lines = ctx.y_lines + ctx.l2l_max_depth;
    let mnum = ctx.motor_num as u32;
    let rem = base_lines % mnum;
    if rem != 0 {
        ctx.trailing_pad_lines = mnum - rem;
        ctx.total_hw_lines = base_lines + ctx.trailing_pad_lines;
    } else {
        ctx.trailing_pad_lines = 0;
        ctx.total_hw_lines = base_lines;
    }

    // Host ESC/I block sizing
    let blk_lines: u32 = if ctx.block_lines == 0 {
        1
    } else if ctx.line_seq_rgb {
        if (ctx.block_lines as u32) <= ctx.y_lines * 3 {
            (ctx.block_lines / 3).max(1) as u32
        } else {
            ctx.y_lines
        }
    } else {
        (ctx.block_lines as u32).min(ctx.y_lines)
    };
    ctx.host_block_lines = blk_lines as u16;
    ctx.host_num_blocks = (ctx.y_lines - 1) / blk_lines + 1;
    let last_rem = ctx.y_lines % blk_lines;
    ctx.host_last_block_lines = if last_rem != 0 {
        last_rem as u16
    } else {
        blk_lines as u16
    };
    ctx.host_block_bytes = blk_lines as usize * ctx.host_out_line_bytes;
    ctx.host_last_block_bytes = ctx.host_last_block_lines as usize * ctx.host_out_line_bytes;

    // USB hardware block sizing (`SYMBOL_484`)
    let max_usb_data = crate::usb::BULK_READ_CHUNK - 8; // 0xC7F8
    let usb_blk = if max_usb_data < ctx.raw_usb_line_bytes {
        1u32
    } else {
        let mut bl = (max_usb_data / ctx.raw_usb_line_bytes) as u32;
        if bl > ctx.total_hw_lines {
            bl = ctx.total_hw_lines;
        }
        bl.max(1)
    };
    ctx.usb_block_lines = usb_blk as u16;
    ctx.usb_num_blocks = (ctx.total_hw_lines - 1) / usb_blk + 1;
    let urem = ctx.total_hw_lines % usb_blk;
    ctx.usb_last_block_lines = if urem != 0 {
        urem as u16
    } else {
        usb_blk as u16
    };

    // Target absolute motor step
    let mut delta = (ctx.y_offset * ctx.motor_den as u32) / ctx.motor_num as u32;
    if ctx.is_ir {
        delta = (delta as i32 + ctx.ir_y_offset) as u32;
    }
    let home_base: u32 = if ctx.is_tpu { 0x01D7 } else { 0x041C };
    ctx.target_y_step = if (ctx.flags_28 & 8) != 0 {
        home_base.saturating_sub(delta)
    } else {
        home_base + delta
    };
}

/// Simple non-fast-dump `StShift` (`SYMBOL_469`).
pub fn build_shift_simple(
    start_px: u32,
    width_px: u32,
    ccd_period: u32,
    high_speed: bool,
) -> StShift {
    let margin = if high_speed { 184 } else { 200 };
    StShift {
        lamp_on_max: ccd_period,
        min_active_time: ccd_period.saturating_sub(margin),
        min_line_period: ccd_period,
        start_pixel: start_px as u16,
        end_pixel: (start_px + width_px) as u16,
        ccd_period,
        ..Default::default()
    }
}

/// Fast-dump `StShift` with explicit `ccd_period` (`SYMBOL_471` when `use_high_speed_margin`, `SYMBOL_472` when false).
pub fn build_shift_fast_dump(
    ccd_mode_idx: u8,
    x_start: u32,
    width: u32,
    ccd_period: u32,
    period_quantum: u32,
    high_speed: bool,
) -> StShift {
    let geom = CCD_MODE_GEOMETRY[ccd_mode_idx as usize];
    let total = geom.total_ccd_pixels as u32;
    let margin = if high_speed { 184 } else { 200 };

    let div: u32 = match ccd_mode_idx {
        0 | 6 => 4,
        1 | 7 => 2,
        _ => {
            // Low-res mode: no fast-dump
            let min_p = align_up(((total + 1) >> 1) + margin, period_quantum);
            return StShift {
                lamp_on_max: ccd_period,
                min_active_time: min_p.saturating_sub(margin),
                min_line_period: min_p,
                start_pixel: x_start as u16,
                end_pixel: (x_start + width) as u16,
                ccd_period,
                ..Default::default()
            };
        }
    };

    let (u_lead, rem, active_base) = if x_start < 501 {
        (0u32, 0u32, x_start + 80)
    } else {
        let u = (((x_start - 80) / div) / 24) * 24 >> 1;
        let r = (x_start - 80) - 2 * div * u;
        (u, r, r + 160)
    };
    let active = active_base + width;
    let mut mid = (active + 1) >> 1;
    if matches!(ccd_mode_idx, 0 | 6) && (mid & 1) == 1 {
        mid += 1;
    }

    let (start_px, end_px, dump_start_base, dump_end_base) = if x_start < 501 {
        (x_start, x_start + width, 0u32, mid + u_lead)
    } else {
        let sp = rem + 80 + u_lead * 2;
        (sp, sp + width, u_lead, mid + u_lead)
    };

    let tail_ticks = (total.saturating_sub(active) / div) >> 1;
    let min_p = align_up(mid + tail_ticks + margin, period_quantum);

    StShift {
        lamp_on_max: ccd_period,
        min_active_time: min_p.saturating_sub(margin),
        min_line_period: min_p,
        start_pixel: start_px as u16,
        end_pixel: end_px as u16,
        ccd_period,
        dump_end: dump_end_base + margin,
        dump_start: if dump_start_base == 0 {
            0
        } else {
            dump_start_base + margin
        },
        ..Default::default()
    }
}

/// Auto-period fast-dump `StShift` (`SYMBOL_470`: sets `ccd_period = min_line_period`).
pub fn build_shift_auto(
    ccd_mode_idx: u8,
    x_start: u32,
    width: u32,
    period_quantum: u32,
    high_speed: bool,
) -> StShift {
    let mut sh = build_shift_fast_dump(ccd_mode_idx, x_start, width, 0, period_quantum, high_speed);
    sh.ccd_period = sh.min_line_period;
    sh.lamp_on_max = sh.min_line_period;
    sh
}

/// TPU Negative film shutter expansion (`SYMBOL_473`).
pub fn expand_negative_shift(
    ccd_mode_idx: u8,
    period_quantum: u32,
    shutters: [u32; 3],
    shift: &mut StShift,
) -> u32 {
    let geom = CCD_MODE_GEOMETRY[ccd_mode_idx as usize];
    let total = geom.total_ccd_pixels as u32;
    let (div, pad) = match ccd_mode_idx {
        0 | 6 => (4u32, 24u32),
        1 | 7 => (2u32, 24u32),
        _ => (1u32, 1u32),
    };
    let half_read = ((total + pad) / div) >> 1;

    let s_max = shutters[0].max(shutters[1]).max(shutters[2]);
    let s_min = shutters[0].min(shutters[1]).min(shutters[2]);

    let mut span = if s_min <= half_read {
        s_max.max(half_read)
    } else {
        s_max
    };
    if s_min < half_read {
        if s_max < half_read {
            span = (s_max + half_read) - s_min;
        } else {
            span += half_read - s_min;
        }
    }

    let base_t = s_max + shift.ccd_period;
    let new_period = align_up(shift.ccd_period + span + 400, period_quantum);
    shift.ccd_period = new_period;
    shift.shutter_base = new_period.saturating_sub(span + 400);
    shift.shutter_r = base_t - shutters[0];
    shift.shutter_g = base_t - shutters[1];
    shift.shutter_b = base_t - shutters[2];
    shift.tg_pulse_start = base_t - s_max - 2;
    shift.tg_pulse_end = (base_t - s_min) + 0x66;
    base_t
}

/// Compile 64-entry (256-byte) CCD Timing Generator schedule (`SYMBOL_597` / `SYMBOL_596`).
pub fn compile_tg_table(time_fields: [u32; 8], high_speed: bool) -> [u8; 256] {
    let line_period_us = time_fields[0];
    let sh_r = time_fields[1];
    let sh_g = time_fields[2];
    let sh_b = time_fields[3];
    let dump_end = time_fields[4];
    let dump_start = time_fields[5];
    let tg_pulse_start = time_fields[6];
    let tg_pulse_end = time_fields[7];

    let t = |us: u32| -> u32 {
        if high_speed {
            (us * 10) / 3
        } else {
            us * 2
        }
    };
    let t_end = |us: u32| -> u32 {
        if high_speed {
            (us * 10 + 1000) / 3
        } else {
            us * 2 + 200
        }
    };

    let seeds = if high_speed {
        &CCD_TG_SEED_HIGH_SPEED
    } else {
        &CCD_TG_SEED_STANDARD
    };
    let base_tick: u32 = if high_speed { 0x265 } else { 400 };

    let mut flags = [0xFFFF_FFFFu32; 64];
    let mut ticks = [0xFFFF_FFFFu32; 64];
    for i in 0..3 {
        flags[i] = seeds[i].flags;
        ticks[i] = seeds[i].tick;
    }
    let mut n = 3usize;

    let mut push = |fl: u32, tk: u32| {
        if n < 64 {
            flags[n] = fl;
            ticks[n] = tk;
            n += 1;
        }
    };

    if sh_r != 0 {
        push(0x0040_0000, t(sh_r));
        push(0x0040_0000, t_end(sh_r));
    }
    if sh_g != 0 {
        push(0x0080_0000, t(sh_g));
        push(0x0080_0000, t_end(sh_g));
    }
    if sh_b != 0 {
        push(0x0100_0000, t(sh_b));
        push(0x0100_0000, t_end(sh_b));
    }

    if dump_end == 0 {
        if dump_start == 0 {
            push(0x1000_0000, base_tick);
        }
    } else {
        if dump_start == 0 {
            push(0x1000_0000, base_tick);
        } else {
            push(0x2000_0000, base_tick);
            push(0x1000_0000, t(dump_start));
        }
        if tg_pulse_start == 0 {
            push(0x2000_0000, t(dump_end));
        } else {
            push(0x3000_0000, t(tg_pulse_start));
            if tg_pulse_end < dump_end {
                push(0x1000_0000, t(tg_pulse_end));
                push(0x2000_0000, t(dump_end));
            } else {
                if dump_end < tg_pulse_start {
                    push(0x2000_0000, t(dump_end));
                }
                push(0x2000_0000, t(tg_pulse_end));
            }
        }
    }

    // Exact sort + merge identical ticks (mirrors SYMBOL_597/596 O(64^2) loop)
    for i in 0..63 {
        for j in (i + 1)..64 {
            if ticks[j] < ticks[i] {
                ticks.swap(i, j);
                flags.swap(i, j);
            } else if ticks[i] == ticks[j] {
                flags[i] |= flags[j];
                ticks[j] = 0xFFFF_FFFF;
                flags[j] = 0xFFFF_FFFF;
            }
        }
    }

    // Trailing close tick if last active entry has mode bits == 0x2000_0000
    for i in 0..64 {
        if flags[i] == 0xFFFF_FFFF {
            if i > 0 && (flags[i - 1] & 0x3000_0000) == 0x2000_0000 {
                flags[i] = 0x1000_0000;
                ticks[i] = t(line_period_us).saturating_sub(8);
            }
            break;
        }
    }

    let mut out = [0u8; 256];
    for i in 0..64 {
        let word = flags[i] | ticks[i];
        out[i * 4..i * 4 + 4].copy_from_slice(&word.to_le_bytes());
    }
    out
}

/// Motor speed profile derived from PPS (`SYMBOL_483`).
pub fn compute_motor_profile(line_period_us: u32, motor_num: u8, motor_den: u8) -> (u32, u8) {
    let pps = (motor_den as u64 * 1_000_000) / (line_period_us as u64 * motor_num as u64).max(1);
    let pps32 = pps as u32;
    let profile = if pps32 >= 2000 {
        0
    } else if pps32 >= 700 {
        1
    } else {
        2
    };
    (pps32, profile)
}

/// Kinematic constant-acceleration motor ramp builder (`SYMBOL_475`).
pub fn build_motor_ramp(
    line_period_us: u32,
    motor_num: u8,
    motor_den: u8,
    profile: u8,
    n_accel: u16,
    n_decel: u16,
    shift_const: u8,
    has_pad: bool,
    pad_steps: u16,
) -> Vec<u16> {
    let t_step: u32 = (motor_num as u32 * line_period_us) / (motor_den as u32).max(1);

    if profile == 2 {
        let val = match shift_const {
            2 => (t_step >> 2) as u16,
            3 => (t_step >> 3) as u16,
            4 => (t_step >> 4) as u16,
            _ => (t_step >> 4) as u16,
        };
        return vec![val];
    }

    let (div, na, nd) = if profile == 0 {
        (1u32, n_accel as usize, n_decel as usize)
    } else {
        (2u32, (n_accel as usize) * 2, (n_decel as usize) * 2)
    };

    let f_end = 1_000_000.0 / (t_step as f64);
    let f_term = (f_end / 400.0) * (f_end / 400.0);
    let cruise = (t_step / div) as u16;

    let build_half = |n: usize| -> Vec<u16> {
        let two_n = (n as f64) + (n as f64);
        let m = two_n - 3.0;
        let disc = (m * m + f_term) - 1.0;
        let root = disc.sqrt();
        let numer = f_end * f_end - 160_000.0;
        let a = (numer + numer) / ((root + two_n) - 3.0);
        let v0 = a / -800.0 + 400.0;

        let mut out = Vec::with_capacity(n);
        let mut prev_t = 0.0f64;
        for k in 1..=n {
            let kf = k as f64;
            let tk = (((kf + kf) * a + v0 * v0).sqrt() - v0) / a;
            let dt = if k == 1 { tk } else { tk - prev_t };
            prev_t = tk;
            out.push(((dt * 1_000_000.0) / (div as f64)) as i32 as u16);
        }
        if !out.is_empty() {
            out[n - 1] = cruise;
        }
        out
    };

    let mut ramp = build_half(na);
    if has_pad && pad_steps > 0 {
        let pad_count = if profile == 1 {
            (pad_steps as usize) * 2
        } else {
            pad_steps as usize
        };
        for _ in 0..pad_count {
            ramp.push(cruise);
        }
    }
    if n_accel != n_decel || has_pad {
        ramp.extend_from_slice(&build_half(nd));
    }
    ramp
}

/// Static slew move (`SYMBOL_511`): uploads static ramp, configures `1E 01`, triggers `1E 05`,
/// sleeps exact travel duration + mechanical settling margin (401 or 701 ms), then waits ready.
pub fn slew_move(usb: &mut V600Usb, steps: u32, reverse: bool, is_tpu: bool) -> Result<(), String> {
    if steps == 0 {
        return Ok(());
    }
    let (total_steps, accel_max, decel_max, flags, travel_us) = if steps < 0x280 {
        usb.cmd_sram_write_u16(0x05, SRAM_MOTOR_RAMP_ADDR, &SLEW_RAMP_SHORT)?;
        let fl = if reverse { 0x38 } else { 0x18 };
        (steps, 0u16, 0u16, fl, steps.saturating_mul(0x8A0))
    } else if steps < 0x404 {
        let ramp_sum: u32 = SLEW_RAMP_MEDIUM_256.iter().map(|&v| v as u32).sum();
        usb.cmd_sram_write_u16(0x05, SRAM_MOTOR_RAMP_ADDR, &SLEW_RAMP_MEDIUM_256)?;
        let fl = if reverse { 0x30 } else { 0x10 };
        let cruise_steps = steps - 0x200;
        let us = cruise_steps.saturating_mul(250).saturating_add(ramp_sum * 2);
        (cruise_steps, 0x00FFu16, 0x00FFu16, fl, us)
    } else {
        let mut ramp = Vec::with_capacity(768);
        let (ramp_sum, cruise_us) = if is_tpu {
            ramp.extend_from_slice(&SLEW_RAMP_TPU_ACCEL_512);
            ramp.extend_from_slice(&SLEW_RAMP_TPU_DECEL_256);
            (
                SLEW_RAMP_TPU_ACCEL_512.iter().map(|&v| v as u32).sum::<u32>(),
                0xDEu32,
            )
        } else {
            ramp.extend_from_slice(&SLEW_RAMP_FBF_ACCEL_512);
            ramp.extend_from_slice(&SLEW_RAMP_FBF_DECEL_256);
            (
                SLEW_RAMP_FBF_ACCEL_512.iter().map(|&v| v as u32).sum::<u32>(),
                0xA0u32,
            )
        };
        usb.cmd_sram_write_u16(0x05, SRAM_MOTOR_RAMP_ADDR, &ramp)?;
        let fl = if reverse { 0x30 } else { 0x10 };
        let cruise_steps = steps - 0x300;
        let us = cruise_steps.saturating_mul(cruise_us).saturating_add(ramp_sum * 2);
        (cruise_steps, 0x01FFu16, 0x00FFu16, fl, us)
    };

    usb.cmd_set_motor_ctrl(total_steps, 0, accel_max, decel_max, flags)?;
    usb.cmd_exec_slew()?;
    let travel_ms = travel_us / 1000;
    let sleep_ms = if travel_ms + 1 > 799 {
        travel_ms + 0x2BD // +701 ms
    } else {
        travel_ms + 0x191 // +401 ms
    };
    crate::usb::hw_sleep_ms(sleep_ms as u64);
    usb.wait_ready()?;
    Ok(())
}

/// Parameters for a single hardware scan or calibration capture programmed via `SYMBOL_807`.
#[derive(Debug, Clone)]
pub struct HwScanRequest {
    pub scan_type: u8,
    pub ccd_mode_idx: u8,
    pub high_speed: bool,
    pub shift: StShift,
    pub lines: u32,
    pub hw_bpp: u8,
    pub hw_x_scale: u32,
    pub motor_num: u8,
    pub motor_den: u8,
    pub block_lines: u16,
    pub y_offset: u32,
    pub color_mode: u8,
    pub threshold: u8,
    pub is_tpu: bool,
    pub is_ir: bool,
    pub is_fbf: bool,
    pub disable_shading: bool,
    pub gamma_mode: u8,
    pub gamma_codes: [u8; 3],
    pub lamp1_pwm: u32,
    pub lamp2_pwm: u32,
    pub tpu_lamp_pwm: u32,
    pub sh_bit_split: u8,
    pub sh_rshifts: u8,
    pub white_min: [u16; 3],
    pub dark_min: [u16; 6],
    pub shading_packed: Option<Vec<u16>>,
    pub cur_y_offset_from_base: u32,
    pub target_y_step: u32,
    pub fast_mode: bool,
    pub service_flag_2b: u8,
}

impl HwScanRequest {
    /// Build a calibration capture request from `ScanContext`.
    pub fn for_cal(
        ctx: &ScanContext,
        scan_type: u8,
        shift: StShift,
        lines: u32,
        hw_bpp: u8,
        motor_num: u8,
        motor_den: u8,
        y_offset: u32,
    ) -> Self {
        Self {
            scan_type,
            ccd_mode_idx: ctx.ccd_mode_idx,
            high_speed: ctx.high_speed(),
            shift,
            lines,
            hw_bpp,
            hw_x_scale: 100_000,
            motor_num,
            motor_den,
            block_lines: lines as u16,
            y_offset,
            color_mode: 0x13,
            threshold: 0x80,
            is_tpu: ctx.is_tpu,
            is_ir: ctx.is_ir,
            is_fbf: ctx.is_fbf,
            disable_shading: true,
            gamma_mode: ctx.gamma_mode,
            gamma_codes: ctx.gamma_codes,
            lamp1_pwm: ctx.lamp1_pwm,
            lamp2_pwm: ctx.lamp2_pwm,
            tpu_lamp_pwm: ctx.tpu_lamp_pwm,
            sh_bit_split: 0,
            sh_rshifts: 0,
            white_min: ctx.white_min,
            dark_min: ctx.dark_min,
            shading_packed: None,
            cur_y_offset_from_base: 0,
            target_y_step: 0,
            fast_mode: false,
            service_flag_2b: ctx.service_flag_2b,
        }
    }

    /// Build the main scan request (`scan_type == 5`) from `ScanContext`.
    pub fn for_main_scan(ctx: &ScanContext) -> Self {
        let blk = if ctx.usb_num_blocks == 1 {
            ctx.usb_last_block_lines
        } else {
            ctx.usb_block_lines
        };
        let cur_off = ctx.post_cal_pos.wrapping_sub(ctx.cal_base_pos) & 0x1FFFF;
        Self {
            scan_type: 5,
            ccd_mode_idx: ctx.ccd_mode_idx,
            high_speed: ctx.high_speed(),
            shift: ctx.main_shift,
            lines: ctx.total_hw_lines,
            hw_bpp: ctx.hw_bpp,
            hw_x_scale: ctx.hw_x_scale,
            motor_num: ctx.motor_num,
            motor_den: ctx.motor_den,
            block_lines: blk,
            y_offset: ctx.y_offset,
            color_mode: ctx.color_mode,
            threshold: ctx.threshold,
            is_tpu: ctx.is_tpu,
            is_ir: ctx.is_ir,
            is_fbf: ctx.is_fbf,
            disable_shading: ctx.disable_shading,
            gamma_mode: ctx.gamma_mode,
            gamma_codes: ctx.gamma_codes,
            lamp1_pwm: ctx.lamp1_pwm,
            lamp2_pwm: ctx.lamp2_pwm,
            tpu_lamp_pwm: ctx.tpu_lamp_pwm,
            sh_bit_split: ctx.sh_bit_split,
            sh_rshifts: ctx.sh_rshifts,
            white_min: ctx.white_min,
            dark_min: ctx.dark_min,
            shading_packed: ctx.shading_packed.clone(),
            cur_y_offset_from_base: cur_off,
            target_y_step: ctx.target_y_step,
            fast_mode: ctx.fast_mode,
            service_flag_2b: ctx.service_flag_2b,
        }
    }
}

/// Build the 22-byte `1E 41` packet for a scan request (`SYMBOL_800` + `SYMBOL_785`).
pub fn build_scan_cfg_1e41(req: &HwScanRequest) -> [u8; 22] {
    let is_main = req.scan_type == 5;
    let mut fmt_scale: u8 = 0;

    if matches!(req.scan_type, 0 | 1 | 2 | 3 | 5) {
        fmt_scale = match req.hw_x_scale {
            50_000 => 0x10,
            25_000 => 0x20,
            12_500 => 0x30,
            6_250 => 0x40,
            3_125 => 0x50,
            75_000 => 0xA0,
            37_500 => 0xB0,
            _ => 0x00,
        };
    }
    fmt_scale |= match req.hw_bpp {
        1 => 0x03,
        8 => 0x01,
        _ => 0x00, // 16-bit
    };

    let sh_ctrl: u8 = if is_main {
        if req.disable_shading {
            0x00
        } else {
            (req.sh_bit_split & 0xCF) | 0x80
        }
    } else if matches!(req.scan_type, 0x16 | 0x1B | 0x2D) {
        0x40
    } else {
        0x00
    };

    let speed_en: u8 = if is_main { 0x80 } else { 0x00 };
    // Hardware always captures 3-channel RGB (`stScanning_Param.hw_color_mode == 0x13`);
    // grayscale, color dropout, and 1-bit binarization are performed on the host.
    let mono_flag: u8 = 0;
    let sh_rshifts: u8 = if is_main && !req.disable_shading {
        req.sh_rshifts
    } else {
        0x00
    };

    let scan_flags: u8 = if req.scan_type < 0x2E {
        let bit = 1u64 << req.scan_type;
        if (bit & 0x2000_0840_000F) != 0 {
            0x80
        } else if (bit & 0x1FE0) != 0 {
            0xA0
        } else {
            0x00
        }
    } else {
        0x00
    };

    let mut pkt = [0u8; 22];
    pkt[0..2].copy_from_slice(&req.shift.start_pixel.to_le_bytes());
    pkt[2..4].copy_from_slice(&req.shift.end_pixel.to_le_bytes());
    pkt[4..8].copy_from_slice(&req.lines.to_le_bytes());
    pkt[8] = fmt_scale;
    pkt[9] = req.motor_num;
    pkt[10] = req.motor_den;
    pkt[11] = sh_ctrl;
    pkt[12] = speed_en;
    pkt[13] = mono_flag;
    pkt[14] = 0x00;
    pkt[15] = sh_rshifts;
    pkt[16] = req.threshold;
    pkt[17] = scan_flags;
    pkt[18..20].copy_from_slice(&req.block_lines.to_le_bytes());
    pkt[20] = u8::from(req.high_speed);
    pkt[21] = 0x00;
    pkt
}

/// Complete `SYMBOL_807` hardware programming sequence (does NOT send `1E 47`).
pub fn program_scan_hardware(usb: &mut V600Usb, req: &HwScanRequest) -> Result<[u8; 22], String> {
    let time_fields = req.shift.to_ccd_time_fields();
    let (pps, profile) = compute_motor_profile(req.shift.ccd_period, req.motor_num, req.motor_den);

    // 1. Build 1E 41 config and send 1E 5A exposure/gamma scaling (`SYMBOL_800` -> `SYMBOL_784`)
    let cfg_1e41 = build_scan_cfg_1e41(req);
    let exp_mode = if cfg_1e41[12] == 0x80 {
        req.gamma_mode.wrapping_sub(2)
    } else {
        0
    };
    let ch_scale = [
        (req.gamma_codes[0].saturating_sub(10)) / 5,
        (req.gamma_codes[1].saturating_sub(10)) / 5,
        (req.gamma_codes[2].saturating_sub(10)) / 5,
    ];
    usb.cmd_set_exposure_scale(exp_mode, ch_scale)?;

    // 2. Motor control & carriage pre-positioning if moving scan (`scan_flags & 0x80 != 0`)
    let moving = (cfg_1e41[17] & 0x80) != 0;
    let mut total_steps = 0u32;
    let mut lead_in: u16 = 0;
    let mut accel_max: u16 = 0;
    let mut decel_max: u16 = 0;
    let mut motor_flags: u8 = 0;
    let mut has_pad = false;
    let mut pad_steps: u16 = 0;

    if moving {
        let mut init_lead: u32 = if req.scan_type == 5 {
            if req.target_y_step > req.cur_y_offset_from_base {
                req.target_y_step - req.cur_y_offset_from_base
            } else {
                0
            }
        } else {
            req.y_offset
        };

        match profile {
            0 => {
                motor_flags = 0x00;
                accel_max = 0x01FF;
                decel_max = 0x00FF;
            }
            1 => {
                motor_flags = 0x02;
                accel_max = 0x00FF;
                decel_max = 0x00FF;
            }
            _ => {
                motor_flags = 0x08;
                accel_max = 0x0000;
                decel_max = 0x0000;
            }
        }
        total_steps = (req.lines * req.motor_den as u32) / (req.motor_num as u32).max(1) + init_lead;
        lead_in = init_lead as u16;

        // `SYMBOL_808` lead-in & carriage pre-positioning
        let mden = req.motor_den as u32;
        let mut handled_fast_pad = false;
        if req.y_offset == 0 && req.is_fbf {
            if pps >= 3001 {
                total_steps = total_steps.wrapping_sub(0x200);
                init_lead = init_lead.wrapping_sub(0x200);
                handled_fast_pad = true;
            } else if pps >= 1001 && pps < 2000 {
                total_steps = total_steps.wrapping_sub(0x100);
                init_lead = init_lead.wrapping_sub(0x100);
                handled_fast_pad = true;
            }
        }

        if handled_fast_pad {
            has_pad = true;
            if init_lead % mden == 0 {
                lead_in = init_lead as u16;
                pad_steps = 0;
            } else {
                lead_in = ((init_lead / mden) * mden) as u16;
                pad_steps = (init_lead as u16).wrapping_sub(lead_in);
                total_steps = total_steps.wrapping_sub(pad_steps as u32);
                accel_max = accel_max.wrapping_add(pad_steps);
            }
        } else {
            let lead_base: u32 = if req.y_offset != 0 && pps <= 150 {
                0x20
            } else if pps < 1000 && req.y_offset == 0 && pps <= 150 {
                0x20
            } else if pps >= 5500 {
                0xA0
            } else {
                0x80
            };

            let bit = if req.scan_type < 0x2E {
                1u64 << req.scan_type
            } else {
                0
            };
            let mut skip_tail_slew = false;
            let mut cur_lead = init_lead;

            if (bit & 0x2000_0840_0FC0) != 0 {
                // Shading / calibration scan types: keep cur_lead, no reverse slew
                skip_tail_slew = true;
            } else if (bit & 0x2F) != 0 {
                // Main scan & types 0,1,2,3,5
                let min_lead = (lead_base / mden) * mden;
                let mut did_slew_fwd = false;

                if profile == 0 {
                    let threshold_hi = if pps < 5001 {
                        min_lead + 0x200
                    } else {
                        min_lead * 2 + 0x600
                    };
                    let sub_amt = min_lead + 0x200;
                    if cur_lead > threshold_hi {
                        let mut new_lead = min_lead.max(mden);
                        let mut slew_dist = cur_lead - sub_amt;
                        let mut new_total = (total_steps - cur_lead) + min_lead;
                        if new_lead % mden != 0 {
                            let aligned = (new_lead / mden) * mden;
                            slew_dist = (new_lead + slew_dist) - aligned;
                            new_total = new_total - new_lead + aligned;
                            new_lead = aligned;
                        }
                        slew_move(usb, slew_dist, false, req.is_tpu)?;
                        cur_lead = new_lead;
                        total_steps = new_total;
                        did_slew_fwd = true;
                    } else if cur_lead < sub_amt {
                        let rev = sub_amt - cur_lead;
                        total_steps = total_steps + rev - 0x200;
                        slew_move(usb, rev, true, req.is_tpu)?;
                        cur_lead = cur_lead + rev - 0x200;
                    } else {
                        total_steps -= 0x200;
                        cur_lead -= 0x200;
                    }
                } else if profile == 1 {
                    let sub_amt = min_lead + 0x100;
                    if cur_lead > sub_amt {
                        let mut new_lead = min_lead.max(mden);
                        let mut slew_dist = cur_lead - sub_amt;
                        let mut new_total = (total_steps - cur_lead) + min_lead;
                        if new_lead % mden != 0 {
                            let aligned = (new_lead / mden) * mden;
                            slew_dist = (new_lead + slew_dist) - aligned;
                            new_total = new_total - new_lead + aligned;
                            new_lead = aligned;
                        }
                        slew_move(usb, slew_dist, false, req.is_tpu)?;
                        cur_lead = new_lead;
                        total_steps = new_total;
                        did_slew_fwd = true;
                    } else if cur_lead < sub_amt {
                        total_steps = (total_steps - cur_lead) + min_lead;
                        cur_lead = min_lead;
                    } else {
                        total_steps -= 0x100;
                        cur_lead -= 0x100;
                    }
                } else {
                    // profile == 2
                    let sub_amt = min_lead;
                    if cur_lead > sub_amt {
                        let mut new_lead = min_lead.max(mden);
                        let mut slew_dist = cur_lead - sub_amt;
                        let mut new_total = (total_steps - cur_lead) + min_lead;
                        if new_lead % mden != 0 {
                            let aligned = (new_lead / mden) * mden;
                            slew_dist = (new_lead + slew_dist) - aligned;
                            new_total = new_total - new_lead + aligned;
                            new_lead = aligned;
                        }
                        slew_move(usb, slew_dist, false, req.is_tpu)?;
                        cur_lead = new_lead;
                        total_steps = new_total;
                        did_slew_fwd = true;
                    } else if cur_lead < sub_amt {
                        total_steps = (total_steps - cur_lead) + min_lead;
                        cur_lead = min_lead;
                    }
                }

                if did_slew_fwd {
                    lead_in = cur_lead as u16;
                    skip_tail_slew = true;
                }
            }

            if !skip_tail_slew || (bit & 0x2000_0840_0FC0) != 0 {
                let mut adj = cur_lead.max(mden);
                if adj % mden != 0 {
                    let aligned = (adj / mden) * mden;
                    let diff = adj - aligned;
                    total_steps = total_steps - diff;
                    if !skip_tail_slew {
                        slew_move(usb, diff, false, req.is_tpu)?;
                    }
                    adj = aligned;
                }
                lead_in = adj as u16;
            }
        }
    }

    // 3. Select CCD mode (`1E 11`)
    usb.cmd_set_ccd_mode(req.ccd_mode_idx, req.high_speed)?;

    // 4. Program AFE (`1E 31`) — skipped in `SYMBOL_496` fast mode (`0x10e8 == 1`)
    if !req.fast_mode {
        usb.cmd_set_afe(usb.afe_offsets, usb.afe_gains, false)?;
    }

    // 5. Program CCD timing (`1E 21`) & TG table (`1E 84` type 7)
    let tg_table = compile_tg_table(time_fields, req.high_speed);
    usb.cmd_set_ccd_time(time_fields, &tg_table)?;

    // 6. Program lamp PWM (`1E 22`, `SYMBOL_792`)
    let (l1, l2, lt, lmode) = match req.scan_type {
        0 | 1 | 4 => (0, 0, req.tpu_lamp_pwm, 0),
        2 => (0, 0, 0, 0),
        7 | 0x17 => (req.lamp1_pwm, 0, 0, 1),
        9 | 0x19 | 0x1A | 0x1C => (0, 0, req.tpu_lamp_pwm, 4),
        _ => {
            if req.is_ir {
                (0, 0, 0, 0)
            } else if req.is_tpu {
                (0, 0, req.tpu_lamp_pwm, 0)
            } else {
                (req.lamp1_pwm, req.lamp2_pwm, 0, 0)
            }
        }
    };
    usb.cmd_set_lamp_pwm(l1, l2, lt, lmode, req.high_speed, 0)?;

    // 7. Program ASIC scan config (`1E 41`)
    usb.cmd_set_scan_cfg(&cfg_1e41)?;

    // 8. Program shading pedestals (`1E 42`) — skipped in `SYMBOL_496` fast mode
    if !req.fast_mode {
        if matches!(req.scan_type, 0x05 | 0x16 | 0x1B | 0x2D) {
            usb.cmd_set_shading_pedestals(req.white_min, req.dark_min, [0; 3])?;
        } else {
            usb.cmd_set_shading_pedestals([0; 3], [0; 6], [0; 3])?;
        }
    }

    // 9. Program shading targets (`1E 43`, `SYMBOL_802` + `SYMBOL_787`)
    let set2: [u16; 3] = if req.is_tpu {
        [0x8000, 0x8000, 0x8000]
    } else if req.service_flag_2b != 0 {
        if (req.service_flag_2b & 0x0C) != 0 {
            [0x8000, 0x8000, 0x8000]
        } else {
            // Matches `SYMBOL_802` @ 0x2fdab (`jne 2fd68`): leaves R=0x7809, sets G/B=0x8000
            [0x7809, 0x8000, 0x8000]
        }
    } else {
        [0x7809, 0x79EC, 0x7AF2]
    };
    let set1: [u16; 3] = if req.scan_type == 5 {
        set2
    } else {
        [0x8000, 0x8000, 0x8000]
    };
    usb.cmd_set_shading_targets(set1, set2, [0; 3])?;

    // 10. Upload shading RAM (`1E 84` type 6) on main scan — skipped in fast mode
    if req.scan_type == 5 && !req.disable_shading && !req.fast_mode {
        if let Some(ref packed) = req.shading_packed {
            usb.cmd_sram_write_u16(0x06, SRAM_SHADING_LUT_ADDR, packed)?;
        }
    }

    // 11. Upload motor ramp (`1E 84` type 5) & motor move (`1E 01`)
    if moving {
        let (na, nd) = match profile {
            0 => (0x0200u16, 0x0100u16),
            1 => (0x0100u16, 0x0100u16),
            _ => (1u16, 1u16),
        };
        let shift_const = (motor_flags >> 1) & 7;
        let ramp = build_motor_ramp(
            req.shift.ccd_period,
            req.motor_num,
            req.motor_den,
            profile,
            na,
            nd,
            shift_const,
            has_pad,
            pad_steps,
        );
        usb.cmd_sram_write_u16(0x05, SRAM_MOTOR_RAMP_ADDR, &ramp)?;
        usb.cmd_set_motor_ctrl(total_steps, lead_in, accel_max, decel_max, motor_flags)?;
    }

    Ok(cfg_1e41)
}
