//! High-level direct Rust driver API for the Epson Perfection V600 Photo (`GT-X820`).
//!
//! Speaks `0x1B` / `0x1E` USB Bulk commands directly via [`V600Usb`], bypassing SANE
//! and the legacy ESC/I byte-framing layer while reusing the bit-exact timing,
//! calibration, shading, and image reconstruction pipeline.

use std::thread;
use std::time::{Duration, Instant};

use crate::calibrate::{
    apply_tpu_pos_gamma_scaling, calibrate_fbf, calibrate_tpu_ir, calibrate_tpu_visible,
    run_shading, tpu_prescan,
};
use crate::pipeline::{
    compute_l2l_config, estimate_gamma_code, normalize_gamma_codes, ScanPipeline,
};
use crate::service::capture_factory_shading_strip;
use crate::tables::{
    SCAN_X_FBF, SCAN_X_TPU_IR, SCAN_X_TPU_NEG, SCAN_X_TPU_POS, SCAN_Y_FBF_A, SCAN_Y_FBF_B,
    SCAN_Y_TPU_IR, SCAN_Y_TPU_NEG, SCAN_Y_TPU_POS, SRAM_USER_GAMMA_256_ADDRS,
};
use crate::timing::{
    build_shift_auto, build_shift_fast_dump, build_shift_simple, compute_x_geometry,
    compute_y_geometry, program_scan_hardware, resolve_scan_tables, slew_move, HwScanRequest,
    ScanContext,
};
use crate::usb::{UsbTransport, V600Usb};

/// Flatbed maximum physical area in inches (`8.50" × 11.70"`).
pub const FBF_MAX_WIDTH_IN: f64 = 8.50;
pub const FBF_MAX_HEIGHT_IN: f64 = 11.70;
/// TPU maximum physical area in inches (`2.70" × 9.54"`).
pub const TPU_MAX_WIDTH_IN: f64 = 2.70;
pub const TPU_MAX_HEIGHT_IN: f64 = 9.54;

/// Scan illumination / optical source.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScanSource {
    /// Flatbed reflective scan (`option = 0`).
    Flatbed,
    /// Transparency unit positive film / slide (`option = 1, film_type = 0`).
    TpuPositive,
    /// Transparency unit negative film with orange-mask balance (`option = 1, film_type = 1`).
    TpuNegative,
    /// Transparency unit Area 2 visible with fiducial capture (`option = 4, film_type = 0`).
    TpuArea2Positive,
    /// Transparency unit Area 2 negative with fiducial capture (`option = 4, film_type = 1`).
    TpuArea2Negative,
    /// Transparency unit Infrared / Digital ICE dust channel (`option = 3`).
    TpuIr,
    /// Transparency unit Infrared alternate mode (`option = 3, tpu_ir_mode6 = true`).
    TpuIrMode6,
}

impl ScanSource {
    pub fn is_tpu(self) -> bool {
        !matches!(self, ScanSource::Flatbed)
    }

    pub fn is_ir(self) -> bool {
        matches!(self, ScanSource::TpuIr | ScanSource::TpuIrMode6)
    }

    pub fn option_byte(self) -> u8 {
        match self {
            ScanSource::Flatbed => 0,
            ScanSource::TpuPositive | ScanSource::TpuNegative => 1,
            ScanSource::TpuArea2Positive | ScanSource::TpuArea2Negative => 4,
            ScanSource::TpuIr | ScanSource::TpuIrMode6 => 3,
        }
    }

    pub fn film_type(self) -> u8 {
        match self {
            ScanSource::TpuNegative | ScanSource::TpuArea2Negative => 1,
            _ => 0,
        }
    }

    pub fn max_area_inches(self) -> (f64, f64) {
        if self.is_tpu() {
            (TPU_MAX_WIDTH_IN, TPU_MAX_HEIGHT_IN)
        } else {
            (FBF_MAX_WIDTH_IN, FBF_MAX_HEIGHT_IN)
        }
    }

    /// Supported hardware X DPIs for this source in normal (`high_speed = false`)
    /// or high-speed (`high_speed = true`, table group `3..5`) mode.
    pub fn supported_x_dpis(self, high_speed: bool) -> Vec<u32> {
        let grp = if high_speed { 3 } else { 0 };
        let mut v: Vec<u32> = match self {
            ScanSource::Flatbed => SCAN_X_FBF[grp].iter().map(|r| r.req_x_dpi).collect(),
            ScanSource::TpuPositive | ScanSource::TpuArea2Positive => {
                SCAN_X_TPU_POS[grp].iter().map(|r| r.req_x_dpi).collect()
            }
            ScanSource::TpuNegative | ScanSource::TpuArea2Negative => {
                SCAN_X_TPU_NEG[grp].iter().map(|r| r.req_x_dpi).collect()
            }
            ScanSource::TpuIr | ScanSource::TpuIrMode6 => {
                SCAN_X_TPU_IR[0].iter().map(|r| r.req_x_dpi).collect()
            }
        };
        v.sort_unstable();
        v.dedup();
        v
    }

    /// Supported hardware Y DPIs for this source in normal (`high_speed = false`)
    /// or high-speed (`high_speed = true`, table group `3..5`) mode.
    pub fn supported_y_dpis(self, high_speed: bool) -> Vec<u32> {
        let grp = if high_speed { 3 } else { 0 };
        let mut v: Vec<u32> = match self {
            ScanSource::Flatbed => SCAN_Y_FBF_A[grp]
                .iter()
                .chain(SCAN_Y_FBF_B[grp].iter())
                .map(|r| r.req_y_dpi)
                .collect(),
            ScanSource::TpuPositive | ScanSource::TpuArea2Positive => {
                SCAN_Y_TPU_POS[grp].iter().map(|r| r.req_y_dpi).collect()
            }
            ScanSource::TpuNegative | ScanSource::TpuArea2Negative => {
                SCAN_Y_TPU_NEG[grp].iter().map(|r| r.req_y_dpi).collect()
            }
            ScanSource::TpuIr | ScanSource::TpuIrMode6 => {
                SCAN_Y_TPU_IR[0].iter().map(|r| r.req_y_dpi).collect()
            }
        };
        v.sort_unstable();
        v.dedup();
        v
    }

    /// Union of all supported X DPIs across both normal and high-speed table groups.
    pub fn supported_x_dpis_all(self) -> Vec<u32> {
        let mut v = self.supported_x_dpis(false);
        v.extend(self.supported_x_dpis(true));
        v.sort_unstable();
        v.dedup();
        v
    }

    /// Union of all supported Y DPIs across both normal and high-speed table groups.
    pub fn supported_y_dpis_all(self) -> Vec<u32> {
        let mut v = self.supported_y_dpis(false);
        v.extend(self.supported_y_dpis(true));
        v.sort_unstable();
        v.dedup();
        v
    }
}

/// Output pixel format / color mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ColorMode {
    /// 3-channel pixel-interleaved RGB (`0x13`).
    Color,
    /// 1-channel grayscale (`0x00`, host-converted `20/60/20`).
    Gray,
    /// 1-bit MSB-first thresholded monochrome (`0x00`, depth 1).
    Lineart,
    /// Single-channel red dropout (`0x10`).
    DropoutRed,
    /// Single-channel green dropout (`0x20`).
    DropoutGreen,
    /// Single-channel blue dropout (`0x30`).
    DropoutBlue,
}

impl ColorMode {
    pub fn wire_code(self) -> u8 {
        match self {
            ColorMode::Color => 0x13,
            ColorMode::Gray | ColorMode::Lineart => 0x00,
            ColorMode::DropoutRed => 0x10,
            ColorMode::DropoutGreen => 0x20,
            ColorMode::DropoutBlue => 0x30,
        }
    }

    pub fn channels(self) -> u8 {
        match self {
            ColorMode::Color => 3,
            _ => 1,
        }
    }
}

/// Flatbed illumination lamp selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FbfLamp {
    Dual,
    Main,
    Sub,
}

impl FbfLamp {
    pub fn lamp_cmd(self) -> u8 {
        match self {
            FbfLamp::Main => 0x01,
            FbfLamp::Sub => 0x08,
            FbfLamp::Dual => 0x0A,
        }
    }

    pub fn service_bits(self) -> u8 {
        match self {
            FbfLamp::Main => 0x01,
            FbfLamp::Sub => 0x02,
            FbfLamp::Dual => 0x00,
        }
    }
}

/// Optional flatbed post-calibration lamp PWM attenuation (`ESC 0xD7` bits 2..3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LampPower {
    Full100,
    Pct85,
    Pct58,
    Pct3,
}

impl LampPower {
    pub fn service_bits(self) -> u8 {
        match self {
            LampPower::Full100 => 0x00,
            LampPower::Pct3 => 0x04,
            LampPower::Pct58 => 0x08,
            LampPower::Pct85 => 0x0C,
        }
    }
}

/// Low-level `1E A2` illumination control commands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LampCommand {
    FbfOff = 0x00,
    FbfMainOn = 0x01,
    TpuOn = 0x02,
    TpuOff = 0x03,
    Ir0On = 0x04,
    Ir0Off = 0x05,
    Ir1On = 0x06,
    Ir1Off = 0x07,
    FbfSubOn = 0x08,
    FbfSubOff = 0x09,
    FbfDualOn = 0x0A,
    FbfDualOff = 0x0B,
}

/// On-device gamma curve configuration (`1E 5A` + optional 256-entry `1E 84` type `0x03`).
#[derive(Debug, Clone)]
pub struct GammaConfig {
    /// Hardware base gamma mode: `3` = linear, `4` = power (~1.8).
    pub hw_mode: u8,
    /// Optional per-channel 256-entry user LUTs uploaded to SRAM `0x021FFC00..E00`.
    pub user_luts: Option<[[u8; 256]; 3]>,
}

impl Default for GammaConfig {
    fn default() -> Self {
        Self {
            hw_mode: 3,
            user_luts: None,
        }
    }
}

impl GammaConfig {
    /// Build a linear 1:1 256-entry LUT.
    pub fn identity_lut() -> [u8; 256] {
        let mut lut = [0u8; 256];
        for i in 0..256 {
            lut[i] = i as u8;
        }
        lut
    }

    /// Build a power-law 256-entry user LUT (`out = round(255 * (in/255)^(1/gamma))`).
    pub fn power_lut(gamma: f64) -> [u8; 256] {
        let inv = 1.0 / gamma.max(0.05);
        let mut lut = [0u8; 256];
        for i in 0..256 {
            let v = ((i as f64 / 255.0).powf(inv) * 255.0).round();
            lut[i] = v.clamp(0.0, 255.0) as u8;
        }
        lut
    }
}

/// Optional manual AFE & exposure override for locked / repeatable scans.
#[derive(Debug, Clone, Default)]
pub struct ManualExposure {
    /// Manual AFE offsets `[R, G, B]` (`1E 31`).
    pub afe_offsets: Option<[u16; 3]>,
    /// Manual AFE PGA gain indices `[R, G, B]` (`0..=63`, `1E 31`).
    pub afe_gains: Option<[u8; 3]>,
    /// Manual lamp PWM on-time in microseconds (`1E 22`).
    pub lamp_pwm_us: Option<u32>,
    /// Manual electronic shutter times `[R, G, B]` in microseconds (`1E 21`).
    pub shutters_us: Option<[u32; 3]>,
    /// Skip automatic AFE / shutter calibration loop and use manual or active/preset values.
    pub skip_calibration: bool,
}

/// Active exposure / AFE parameters programmed for a scan session.
#[derive(Debug, Clone, Copy)]
pub struct ExposureSummary {
    pub afe_offsets: [u16; 3],
    pub afe_gains: [u8; 3],
    pub line_period_us: u32,
    pub lamp1_pwm_us: u32,
    pub lamp2_pwm_us: u32,
    pub tpu_lamp_pwm_us: u32,
    pub shutters_us: [u32; 3],
    pub high_speed_table: bool,
    pub fast_preview_1e68: bool,
}

/// Complete high-level scan request.
#[derive(Debug, Clone)]
pub struct ScanConfig {
    pub source: ScanSource,
    pub x_dpi: u32,
    pub y_dpi: u32,
    pub x_offset: u32,
    pub y_offset: u32,
    pub width: u32,
    pub height: u32,
    pub color_mode: ColorMode,
    /// Bit depth per channel: `1` (lineart), `8`, or `16`.
    pub bit_depth: u8,
    /// 1-bit binarization threshold (`0..=255`).
    pub threshold: u8,
    pub gamma: GammaConfig,
    pub fbf_lamp: FbfLamp,
    pub lamp_power: LampPower,
    /// Disable hardware shading correction (raw CCD diagnostic mode).
    pub disable_shading: bool,
    /// Select high-speed hardware timing table group (`scan_speed_mode = 1`, group `3..5`),
    /// unlocking 533 dpi FBF, 960/4000/5600/8000 dpi TPU Y, and faster FBF line periods.
    pub high_speed: bool,
    /// Enable `SYMBOL_496` (`1E 68` + `1E 93 00` + `1E 48`) fast full-width 200/400 dpi FBF preview.
    pub fast_mode: bool,
    /// Optional manual AFE offsets/gains, lamp PWM, electronic shutters, and auto-cal bypass.
    pub exposure: ManualExposure,
    /// Maximum seconds to wait if the lamp reports warm-up (`1B 03` bit `0x01`).
    pub warmup_timeout_secs: u64,
}

impl Default for ScanConfig {
    fn default() -> Self {
        Self {
            source: ScanSource::Flatbed,
            x_dpi: 400,
            y_dpi: 400,
            x_offset: 0,
            y_offset: 0,
            width: 3400,
            height: 4680,
            color_mode: ColorMode::Color,
            bit_depth: 8,
            threshold: 0x80,
            gamma: GammaConfig::default(),
            fbf_lamp: FbfLamp::Dual,
            lamp_power: LampPower::Full100,
            disable_shading: false,
            high_speed: false,
            fast_mode: false,
            exposure: ManualExposure::default(),
            warmup_timeout_secs: 60,
        }
    }
}

impl ScanConfig {
    /// Returns true if high-speed table group (`3..5`) should be selected — either explicitly
    /// requested via `high_speed` or automatically required by a high-speed-only DPI
    /// (such as `533 dpi` FBF or `960/4000/5600/8000 dpi` TPU Y).
    pub fn effective_high_speed(&self) -> bool {
        if self.source.is_ir() {
            return false;
        }
        if self.high_speed {
            return true;
        }
        let normal_x = self.source.supported_x_dpis(false);
        let normal_y = self.source.supported_y_dpis(false);
        let hs_x = self.source.supported_x_dpis(true);
        let hs_y = self.source.supported_y_dpis(true);
        (!normal_x.contains(&self.x_dpi) && hs_x.contains(&self.x_dpi))
            || (!normal_y.contains(&self.y_dpi) && hs_y.contains(&self.y_dpi))
    }

    /// Returns true if this config satisfies `SYMBOL_496` (`1E 68` / `1E 48`) fast preview constraints.
    pub fn is_fast_496_eligible(&self) -> bool {
        self.source == ScanSource::Flatbed
            && self.fbf_lamp == FbfLamp::Dual
            && self.bit_depth != 16
            && ((self.x_dpi == 200 && self.width == 0x06A4 && matches!(self.y_dpi, 200 | 240))
                || (self.x_dpi == 400
                    && self.width == 0x0D48
                    && matches!(self.y_dpi, 240 | 400)))
    }

    /// Validate scan parameters against hardware constraints.
    pub fn validate(&self, tpu_attached: bool) -> Result<(), String> {
        if self.source.is_tpu() && !tpu_attached {
            return Err("TPU source requested, but no TPU unit is attached".to_string());
        }
        let eff_hs = self.effective_high_speed();
        let valid_x = self.source.supported_x_dpis(eff_hs);
        if !valid_x.contains(&self.x_dpi) {
            return Err(format!(
                "unsupported X DPI {} for {:?} (high_speed={}); supported: {:?} (all: {:?})",
                self.x_dpi,
                self.source,
                eff_hs,
                valid_x,
                self.source.supported_x_dpis_all()
            ));
        }
        let valid_y = self.source.supported_y_dpis(eff_hs);
        if !valid_y.contains(&self.y_dpi) {
            return Err(format!(
                "unsupported Y DPI {} for {:?} (high_speed={}); supported: {:?} (all: {:?})",
                self.y_dpi,
                self.source,
                eff_hs,
                valid_y,
                self.source.supported_y_dpis_all()
            ));
        }
        if !self.source.is_tpu() && self.x_dpi >= 3200 && (self.y_dpi < 400 || self.y_dpi % 400 != 0)
        {
            return Err(format!(
                "flatbed X DPI {} requires Y DPI >= 400 and divisible by 400 (got {})",
                self.x_dpi, self.y_dpi
            ));
        }
        if self.fast_mode && !self.is_fast_496_eligible() {
            return Err(
                "--fast (1E 68/1E 48 preset mode) requires Flatbed, Dual lamp, 1- or 8-bit depth, \
                 and full-width 200 dpi (width=1700, y_dpi=200|240) or 400 dpi (width=3400, y_dpi=240|400); \
                 use --high-speed for faster timing tables at other resolutions"
                    .to_string(),
            );
        }
        if let Some(gains) = self.exposure.afe_gains {
            for (i, &g) in gains.iter().enumerate() {
                if g > 63 {
                    return Err(format!(
                        "manual AFE gain[{}]={} out of hardware range 0..=63",
                        i, g
                    ));
                }
            }
        }
        match self.color_mode {
            ColorMode::Lineart => {
                if self.bit_depth != 1 {
                    return Err("lineart mode requires bit_depth = 1".to_string());
                }
            }
            ColorMode::Color => {
                if !matches!(self.bit_depth, 8 | 16) {
                    return Err("color mode requires bit_depth = 8 or 16".to_string());
                }
            }
            _ => {
                if !matches!(self.bit_depth, 1 | 8 | 16) {
                    return Err("bit_depth must be 1, 8, or 16".to_string());
                }
            }
        }
        if self.width == 0 || self.height == 0 {
            return Err("scan width and height must be > 0".to_string());
        }
        if self.bit_depth == 1 && (self.width % 8) != 0 {
            return Err(format!(
                "1-bit scans require width divisible by 8 (got {})",
                self.width
            ));
        }
        let (max_w_in, max_h_in) = self.source.max_area_inches();
        let max_w_px = (max_w_in * self.x_dpi as f64).floor() as u32;
        let max_h_px = (max_h_in * self.y_dpi as f64).floor() as u32;
        if self.x_offset.saturating_add(self.width) > max_w_px {
            return Err(format!(
                "scan X range {}..{} exceeds bed width {} px ({:.2}\" @ {} dpi)",
                self.x_offset,
                self.x_offset + self.width,
                max_w_px,
                max_w_in,
                self.x_dpi
            ));
        }
        if self.y_offset.saturating_add(self.height) > max_h_px {
            return Err(format!(
                "scan Y range {}..{} exceeds bed height {} px ({:.2}\" @ {} dpi)",
                self.y_offset,
                self.y_offset + self.height,
                max_h_px,
                max_h_in,
                self.y_dpi
            ));
        }
        if !matches!(self.gamma.hw_mode, 3 | 4) {
            return Err(format!(
                "gamma hw_mode must be 3 (linear) or 4 (power), got {}",
                self.gamma.hw_mode
            ));
        }
        Ok(())
    }
}

/// Parsed live scanner status snapshot.
#[derive(Debug, Clone)]
pub struct ScannerStatus {
    pub raw_status: [u8; 2],
    pub firmware_active: bool,
    pub fatal_error: bool,
    pub busy: bool,
    pub motor_busy: bool,
    pub warming_up: bool,
    pub option_code: u8,
    pub tpu_attached: bool,
    pub adf_attached: bool,
    pub ext_cover_status: u8,
    pub lamp_status: u8,
    pub button: u8,
    pub fbf_pos: u32,
    pub tpu_pos: Option<u16>,
}

/// Cached fast-calibration preset from `1E 93`.
#[derive(Debug, Clone)]
pub struct CalPreset {
    pub id: u8,
    pub offsets: [u16; 3],
    pub gains: [u8; 3],
    pub exposure_pwm: u32,
}

/// Full hardware, firmware, and factory calibration snapshot.
#[derive(Debug, Clone)]
pub struct ScannerInfo {
    pub identity_raw: String,
    pub vendor: String,
    pub model: String,
    pub firmware_version: String,
    pub status: ScannerStatus,
    pub fbf_eeprom: [u8; 10],
    pub tpu_fiducial: Option<[u8; 18]>,
    pub tpu_home_offset: Option<u32>,
    pub color_spacing: [u32; 7],
    pub active_afe_offsets: [u16; 3],
    pub active_afe_gains: [u8; 3],
    pub factory_lamp_cal: [u8; 13],
    pub cal_telemetry: [u8; 28],
}

/// Direct high-level driver over [`V600Usb`].
pub struct V600Driver {
    pub usb: V600Usb,
    pub tpu_attached: bool,
    pub firmware_uploaded_on_open: bool,
    param_block: [u8; 42],
    gamma_codes: [u8; 3],
    last_streak_thresh: [u32; 3],
}

impl V600Driver {
    /// Open and initialize the scanner: upload firmware (if not running), wait ready,
    /// read parameter block, detect attached TPU, and synchronize host RTC (`1E E1`).
    pub fn open(transport: Box<dyn UsbTransport>, firmware_bytes: &[u8]) -> Result<Self, String> {
        let mut usb = V600Usb::new(transport);
        let uploaded = usb.ensure_firmware_loaded_bytes(firmware_bytes)?;
        let st = usb.wait_ready()?;
        if (st[0] & 0x10) == 0 {
            return Err("firmware is not active".to_string());
        }
        let param_block = usb.cmd_read_param_block()?;
        let st2 = usb.cmd_status()?;
        let tpu_attached = (st2[1] & 0x07) == 1;
        usb.cmd_set_rtc()?;

        Ok(Self {
            usb,
            tpu_attached,
            firmware_uploaded_on_open: uploaded,
            param_block,
            gamma_codes: [10, 10, 10],
            last_streak_thresh: [0; 3],
        })
    }

    /// Wrap a raw transport without uploading firmware or sending init commands.
    /// Useful for inspecting bootloader state (`1B 03`) or forcing firmware upload.
    pub fn open_raw(transport: Box<dyn UsbTransport>) -> Self {
        Self {
            usb: V600Usb::new(transport),
            tpu_attached: false,
            firmware_uploaded_on_open: false,
            param_block: [0u8; 42],
            gamma_codes: [10, 10, 10],
            last_streak_thresh: [0; 3],
        }
    }

    /// Query live scanner status, cover/lamp flags, button state, and carriage positions.
    pub fn status(&mut self) -> Result<ScannerStatus, String> {
        let raw = self.usb.cmd_status()?;
        let firmware_active = (raw[0] & 0x10) != 0;
        let option_code = raw[1] & 0x07;
        let tpu_attached = option_code == 1;
        self.tpu_attached = tpu_attached;

        if !firmware_active {
            return Ok(ScannerStatus {
                raw_status: raw,
                firmware_active: false,
                fatal_error: (raw[0] & 0x80) != 0,
                busy: (raw[0] & 0x40) != 0,
                motor_busy: (raw[0] & 0x02) != 0,
                warming_up: (raw[0] & 0x01) != 0,
                option_code,
                tpu_attached,
                adf_attached: option_code == 2,
                ext_cover_status: 0,
                lamp_status: 0,
                button: 0,
                fbf_pos: 0,
                tpu_pos: None,
            });
        }

        let ext_cover_status = self.usb.cmd_ext_cover_status()?;
        let lamp_status = self.usb.cmd_lamp_status()?;
        let button = self.usb.cmd_read_button()?;
        let (fbf_pos, tpu_pos) = if tpu_attached {
            let (f, t) = self.usb.cmd_read_carriage_pos()?;
            (f as u32, Some(t))
        } else {
            (self.usb.read_fbf_pos(false)?, None)
        };

        Ok(ScannerStatus {
            raw_status: raw,
            firmware_active,
            fatal_error: (raw[0] & 0x80) != 0,
            busy: (raw[0] & 0x40) != 0,
            motor_busy: (raw[0] & 0x02) != 0,
            warming_up: (raw[0] & 0x01) != 0,
            option_code,
            tpu_attached,
            adf_attached: option_code == 2,
            ext_cover_status,
            lamp_status,
            button,
            fbf_pos,
            tpu_pos,
        })
    }

    /// Collect comprehensive hardware, firmware, EEPROM, AFE, and telemetry information.
    pub fn info(&mut self) -> Result<ScannerInfo, String> {
        let _ = self.usb.wait_ready()?;
        let id = self.usb.cmd_read_identity()?;
        let identity_raw = String::from_utf8_lossy(&id).to_string();
        let vendor = String::from_utf8_lossy(&id[0..8]).trim().to_string();
        let model = String::from_utf8_lossy(&id[8..24]).trim().to_string();
        let firmware_version = String::from_utf8_lossy(&id[24..28]).trim().to_string();

        let status = self.status()?;
        let fbf_eeprom = self.usb.cmd_read_fbf_eeprom()?;
        let (tpu_fiducial, tpu_home_offset) = if status.tpu_attached {
            (
                Some(self.usb.cmd_read_tpu_fiducial()?),
                Some(self.usb.cmd_read_tpu_home()?),
            )
        } else {
            (None, None)
        };
        let color_spacing = self.usb.cmd_read_color_spacing()?;
        let (active_afe_offsets, active_afe_gains) = self.usb.cmd_read_active_afe()?;
        let factory_lamp_cal = self.usb.cmd_read_factory_lamp_cal()?;
        let cal_telemetry = self.usb.cmd_read_cal_telemetry()?;

        Ok(ScannerInfo {
            identity_raw,
            vendor,
            model,
            firmware_version,
            status,
            fbf_eeprom,
            tpu_fiducial,
            tpu_home_offset,
            color_spacing,
            active_afe_offsets,
            active_afe_gains,
            factory_lamp_cal,
            cal_telemetry,
        })
    }

    /// Read all 4 firmware fast-calibration preset slots (`1E 93`, IDs `0, 2, 3, 4`).
    pub fn read_cal_presets(&mut self) -> Result<Vec<CalPreset>, String> {
        let mut out = Vec::with_capacity(4);
        for id in [0u8, 2, 3, 4] {
            let (offsets, gains, exposure_pwm) = self.usb.cmd_read_cal_preset(id)?;
            out.push(CalPreset {
                id,
                offsets,
                gains,
                exposure_pwm,
            });
        }
        Ok(out)
    }

    /// Hardware & firmware reset (`1B 40`), followed by `wait_ready()`.
    pub fn reset(&mut self) -> Result<(), String> {
        self.usb.wait_ready()?;
        self.usb.cmd_reset()?;
        self.usb.wait_ready()?;
        self.param_block = self.usb.cmd_read_param_block()?;
        self.gamma_codes = [10, 10, 10];
        Ok(())
    }

    /// Return the flatbed carriage to its home sensor (`1E FA`) and wait ready.
    pub fn home_fbf(&mut self) -> Result<(), String> {
        self.usb.wait_ready()?;
        self.usb.cmd_home_fbf()?;
        self.usb.wait_ready()?;
        Ok(())
    }

    /// Move the FBF carriage to an absolute step position (using current `1E 86` / `1B 25`).
    pub fn move_fbf_to_step(&mut self, target_step: u32) -> Result<u32, String> {
        self.usb.wait_ready()?;
        let cur = self.usb.read_fbf_pos(self.tpu_attached)?;
        if cur != target_step {
            let (steps, rev) = if target_step > cur {
                (target_step - cur, false)
            } else {
                (cur - target_step, true)
            };
            self.usb.cmd_select_motor(0x00)?;
            slew_move(&mut self.usb, steps, rev, false)?;
        }
        self.usb.read_fbf_pos(self.tpu_attached)
    }

    /// Move the TPU carriage to an absolute step position (requires TPU attached).
    pub fn move_tpu_to_step(&mut self, target_step: u16) -> Result<u16, String> {
        if !self.tpu_attached {
            return Err("TPU is not attached".to_string());
        }
        self.usb.wait_ready()?;
        let (_, cur) = self.usb.cmd_read_carriage_pos()?;
        if cur != target_step {
            let (steps, rev) = if target_step > cur {
                ((target_step - cur) as u32, false)
            } else {
                ((cur - target_step) as u32, true)
            };
            self.usb.cmd_select_motor(0x02)?;
            slew_move(&mut self.usb, steps, rev, true)?;
        }
        let (_, new_pos) = self.usb.cmd_read_carriage_pos()?;
        Ok(new_pos)
    }

    /// Relative carriage slew move (`is_tpu = false` for FBF, `true` for TPU).
    pub fn slew_relative(&mut self, steps: u32, reverse: bool, is_tpu: bool) -> Result<(), String> {
        if is_tpu && !self.tpu_attached {
            return Err("TPU is not attached".to_string());
        }
        self.usb.wait_ready()?;
        self.usb.cmd_select_motor(if is_tpu { 0x02 } else { 0x00 })?;
        slew_move(&mut self.usb, steps, reverse, is_tpu)
    }

    /// Control scanner illumination (`1E A2`).
    pub fn set_lamp(&mut self, cmd: LampCommand) -> Result<(), String> {
        self.usb.wait_ready()?;
        self.usb.cmd_lamp(cmd as u8)
    }

    /// Trigger explicit lamp warm-up (`1E 77`).
    pub fn trigger_warmup(&mut self) -> Result<(), String> {
        self.usb.wait_ready()?;
        self.usb.cmd_lamp_warmup()
    }

    /// Wait until lamp warm-up (`1B 03` bit `0x01`) and busy bits (`0x42`) clear.
    pub fn wait_warmup(&mut self, timeout: Duration) -> Result<(), String> {
        let start = Instant::now();
        loop {
            let st = self.usb.cmd_status()?;
            if (st[0] & 0x80) != 0 {
                return Err(format!("scanner reported fatal error during warm-up ({:02X?})", st));
            }
            if (st[0] & 0x01) == 0 && (st[0] & 0x42) == 0 {
                return Ok(());
            }
            if start.elapsed() >= timeout {
                return Err(format!(
                    "lamp warm-up timed out after {}s (status={:02X?})",
                    timeout.as_secs(),
                    st
                ));
            }
            thread::sleep(Duration::from_millis(500));
        }
    }

    /// Upload 3 × 256-entry user gamma LUTs to device SRAM (`1E 84` type `0x03`).
    pub fn upload_user_gamma_luts(&mut self, luts: &[[u8; 256]; 3]) -> Result<(), String> {
        for ch in 0..3 {
            self.gamma_codes[ch] = estimate_gamma_code(&luts[ch]);
            self.usb
                .cmd_sram_write(0x03, SRAM_USER_GAMMA_256_ADDRS[ch], &luts[ch])?;
        }
        Ok(())
    }

    /// Read raw 42-byte firmware `stESC_CMD` parameter block (`1E 53`).
    pub fn read_param_block(&mut self) -> Result<[u8; 42], String> {
        self.usb.wait_ready()?;
        let p = self.usb.cmd_read_param_block()?;
        self.param_block = p;
        Ok(p)
    }

    /// Execute two-phase `1E D4` factory calibration buffer read (`is_d5` uses subcommand 2).
    pub fn read_service_d4(&mut self, is_d5: bool) -> Result<(Vec<u8>, Vec<u8>), String> {
        self.usb.wait_ready()?;
        let hdr = self.usb.cmd_service_d4(0, 10)?;
        let w = u16::from_le_bytes([hdr[0], hdr[1]]) as u32;
        let h = u16::from_le_bytes([hdr[2], hdr[3]]) as u32;
        let bpp = hdr[4] as u32;
        let ch = hdr[5] as u32;
        let data_len = ((w * h * bpp * ch) >> 3) as usize;
        let sub = if is_d5 { 2 } else { 1 };
        let body = if data_len > 0 {
            self.usb.cmd_service_d4(sub, data_len)?
        } else {
            Vec::new()
        };
        Ok((hdr, body))
    }

    /// Execute three-phase `1E D6` factory defect/shading buffer read.
    pub fn read_service_d6(&mut self) -> Result<(Vec<u8>, Vec<u8>, Vec<u8>), String> {
        self.usb.wait_ready()?;
        let hdr = self.usb.cmd_service_d6(0, 6)?;
        let n_cnt = u16::from_le_bytes([hdr[0], hdr[1]]) as usize;
        let m_cnt = hdr[2] as usize;
        let n_times_m = n_cnt.saturating_mul(m_cnt);
        let p1 = if n_times_m > 0 {
            self.usb.cmd_service_d6(1, n_times_m)?
        } else {
            Vec::new()
        };
        let p2 = if n_times_m > 0 {
            self.usb.cmd_service_d6(2, n_times_m * 2)?
        } else {
            Vec::new()
        };
        Ok((hdr, p1, p2))
    }

    /// Capture a factory 3-plane `[R(W), G(W), B(W)]` shading reference strip (`SYMBOL_706`/`707`).
    pub fn capture_factory_strip(
        &mut self,
        source: ScanSource,
        dark: bool,
        lamp: FbfLamp,
    ) -> Result<(Vec<u8>, usize), String> {
        if source.is_tpu() && !self.tpu_attached {
            return Err("TPU is not attached".to_string());
        }
        let mut pb = self.param_block;
        pb[26] = source.option_byte();
        let mode = if dark { 0 } else { 1 };
        capture_factory_shading_strip(
            &mut self.usb,
            &pb,
            self.tpu_attached,
            mode,
            lamp.lamp_cmd(),
            self.last_streak_thresh,
        )
    }

    /// Prepare, calibrate, program hardware, start `1E 47`/`1E 48`, and return a streaming [`ScanSession`].
    pub fn start_scan(&mut self, cfg: &ScanConfig) -> Result<ScanSession<'_>, String> {
        cfg.validate(self.tpu_attached)?;

        // Upload user gamma LUTs if specified; otherwise reset gamma_codes to 10 (linear identity).
        if let Some(ref luts) = cfg.gamma.user_luts {
            self.upload_user_gamma_luts(luts)?;
        } else {
            let ident = GammaConfig::identity_lut();
            self.upload_user_gamma_luts(&[ident, ident, ident])?;
        }

        // Sync 42-byte firmware parameter block (`1E 57`) matching `libesintA1` state.
        let mut pb = self.param_block;
        pb[0..4].copy_from_slice(&cfg.x_dpi.to_le_bytes());
        pb[4..8].copy_from_slice(&cfg.y_dpi.to_le_bytes());
        pb[8..12].copy_from_slice(&cfg.x_offset.to_le_bytes());
        pb[12..16].copy_from_slice(&cfg.y_offset.to_le_bytes());
        pb[16..20].copy_from_slice(&cfg.width.to_le_bytes());
        pb[20..24].copy_from_slice(&cfg.height.to_le_bytes());
        let mut color_wire = cfg.color_mode.wire_code();
        if cfg.source.is_ir() && matches!(color_wire, 0x00 | 0x10 | 0x20 | 0x30) {
            color_wire = 0x20;
        }
        let eff_high_speed = cfg.effective_high_speed();
        pb[24] = color_wire;
        pb[25] = cfg.bit_depth;
        pb[26] = cfg.source.option_byte();
        pb[27] = u8::from(eff_high_speed || cfg.fast_mode);
        pb[28] = 0; // auto block_lines
        pb[29] = cfg.gamma.hw_mode;
        pb[33] = cfg.threshold;
        pb[37] = cfg.source.film_type();
        self.param_block = pb;
        self.usb.cmd_write_param_block(&self.param_block)?;

        // Build ScanContext
        let service_flag_2b = cfg.fbf_lamp.service_bits() | cfg.lamp_power.service_bits();
        let mut ctx = ScanContext::default();
        ctx.req_x_dpi = cfg.x_dpi;
        ctx.req_y_dpi = cfg.y_dpi;
        ctx.x_offset = cfg.x_offset;
        ctx.y_offset = cfg.y_offset;
        ctx.x_width = cfg.width;
        ctx.y_lines = cfg.height;
        ctx.color_mode = color_wire;
        ctx.req_depth = cfg.bit_depth;
        ctx.option = cfg.source.option_byte();
        ctx.scan_speed_mode = u8::from(eff_high_speed);
        ctx.block_lines = 0;
        ctx.gamma_mode = cfg.gamma.hw_mode;
        ctx.threshold = cfg.threshold;
        ctx.film_type = cfg.source.film_type();
        ctx.disable_shading = cfg.disable_shading;
        ctx.flags_28 = u8::from(cfg.disable_shading);
        ctx.tpu_attached = self.tpu_attached;
        ctx.tpu_ir_mode6 = cfg.source == ScanSource::TpuIrMode6;
        ctx.gamma_codes = self.gamma_codes;
        ctx.service_flag_2b = service_flag_2b;
        ctx.fbf_lamp_cmd = cfg.fbf_lamp.lamp_cmd();

        // Check `SYMBOL_496` fast mode (validated above)
        if cfg.fast_mode {
            self.usb.cmd_fast_mode_1e68()?;
            ctx.fast_mode = true;
        }

        // 1. Resolve scan tables
        resolve_scan_tables(&mut ctx);

        // 2. Illumination / TPU pre-scan positioning & warm-up wait
        if ctx.is_tpu {
            tpu_prescan(&mut self.usb, &mut ctx)?;
            resolve_scan_tables(&mut ctx);
        } else {
            let _ = self.usb.cmd_status()?;
            let _ = self.usb.cmd_lamp_status()?;
            self.usb.cmd_lamp(ctx.fbf_lamp_cmd)?;
            let st_after = self.usb.cmd_status()?;
            if (st_after[0] & 0x01) != 0 {
                self.wait_warmup(Duration::from_secs(cfg.warmup_timeout_secs))?;
            }
            match ctx.fbf_lamp_cmd {
                0x01 => {
                    ctx.lamp1_pwm = ctx.line_period_us;
                    ctx.lamp2_pwm = 0;
                }
                0x08 => {
                    ctx.lamp1_pwm = 0;
                    ctx.lamp2_pwm = ctx.line_period_us;
                }
                _ => {
                    ctx.lamp1_pwm = ctx.line_period_us;
                    ctx.lamp2_pwm = ctx.line_period_us;
                }
            }
        }

        // 3. Read FBF factory EEPROM (`1E 87 00`)
        let eep = self.usb.cmd_read_fbf_eeprom()?;
        ctx.eeprom_fbf_valid = eep[0] == 1;
        ctx.eeprom_x_off = u16::from_le_bytes([eep[2], eep[3]]);

        // 4. Normalize gamma codes & compute X geometry
        normalize_gamma_codes(&mut ctx);
        compute_x_geometry(&mut ctx);
        self.last_streak_thresh = ctx.streak_thresh;

        // 5. Build initial main_shift
        if ctx.is_fbf || ctx.is_ir {
            ctx.main_shift = if ctx.ccd_mode_idx < 2 {
                build_shift_fast_dump(
                    ctx.ccd_mode_idx,
                    ctx.hw_start_px,
                    ctx.hw_ccd_px,
                    ctx.line_period_us,
                    ctx.period_quantum,
                    ctx.high_speed(),
                )
            } else {
                build_shift_simple(
                    ctx.hw_start_px,
                    ctx.hw_ccd_px,
                    ctx.line_period_us,
                    ctx.high_speed(),
                )
            };
        } else {
            ctx.main_shift = build_shift_auto(
                ctx.ccd_mode_idx,
                ctx.hw_start_px,
                ctx.hw_ccd_px,
                ctx.period_quantum,
                false,
            );
            ctx.line_period_us = ctx.main_shift.ccd_period;
        }

        // 6. Record pre-calibration FBF carriage position
        ctx.cal_base_pos = self.usb.read_fbf_pos(ctx.tpu_attached)?;

        // 7. Run source-specific calibration (or `1E 93 00` preset in fast mode, or skip when requested)
        if ctx.fast_mode {
            let (offsets, gains, exp_pwm) = self.usb.cmd_read_cal_preset(0)?;
            self.usb.afe_offsets = offsets;
            self.usb.afe_gains = gains;
            ctx.lamp1_pwm = exp_pwm;
            ctx.lamp2_pwm = exp_pwm;
        } else if cfg.exposure.skip_calibration {
            let (active_off, active_gain) = self.usb.cmd_read_active_afe()?;
            let off = cfg.exposure.afe_offsets.unwrap_or(active_off);
            let gain = cfg.exposure.afe_gains.unwrap_or(active_gain);
            self.usb.cmd_set_afe(off, gain, true)?;
            if ctx.is_tpu && !ctx.is_ir && ctx.film_type == 1 {
                ctx.tpu_neg_saved_gains = gain;
                let base_sh = cfg
                    .exposure
                    .shutters_us
                    .unwrap_or([ctx.main_shift.shutter_r, ctx.main_shift.shutter_g, ctx.main_shift.shutter_b]);
                ctx.tpu_neg_shutters = base_sh;
            }
        } else if ctx.is_ir {
            calibrate_tpu_ir(&mut self.usb, &mut ctx)?;
        } else if ctx.is_tpu {
            calibrate_tpu_visible(&mut self.usb, &mut ctx)?;
        } else {
            calibrate_fbf(&mut self.usb, &mut ctx)?;
        }

        // 7b. Apply any explicit manual AFE / lamp PWM / electronic shutter overrides before shading & main scan
        if cfg.exposure.afe_offsets.is_some() || cfg.exposure.afe_gains.is_some() {
            let off = cfg.exposure.afe_offsets.unwrap_or(self.usb.afe_offsets);
            let gain = cfg.exposure.afe_gains.unwrap_or(self.usb.afe_gains);
            self.usb.cmd_set_afe(off, gain, true)?;
            if ctx.is_tpu && !ctx.is_ir && ctx.film_type == 1 {
                ctx.tpu_neg_saved_gains = gain;
            }
        }
        if let Some(pwm) = cfg.exposure.lamp_pwm_us {
            if ctx.is_tpu {
                if pwm > ctx.main_shift.ccd_period {
                    let q = ctx.period_quantum.max(1);
                    let expanded = ((pwm + 200 + q - 1) / q) * q;
                    ctx.main_shift.ccd_period = expanded;
                    ctx.line_period_us = expanded;
                }
                ctx.tpu_lamp_pwm = pwm;
                if !ctx.is_ir && ctx.film_type == 1 {
                    ctx.tpu_neg_shutters[0] = pwm;
                }
            } else {
                let clamped = pwm.min(ctx.line_period_us);
                match ctx.fbf_lamp_cmd {
                    0x01 => {
                        ctx.lamp1_pwm = clamped;
                        ctx.lamp2_pwm = 0;
                    }
                    0x08 => {
                        ctx.lamp1_pwm = 0;
                        ctx.lamp2_pwm = clamped;
                    }
                    _ => {
                        ctx.lamp1_pwm = clamped;
                        ctx.lamp2_pwm = clamped;
                    }
                }
            }
        }
        if let Some(sh) = cfg.exposure.shutters_us {
            ctx.main_shift.shutter_r = sh[0];
            ctx.main_shift.shutter_g = sh[1];
            ctx.main_shift.shutter_b = sh[2];
            if ctx.is_tpu && !ctx.is_ir && ctx.film_type == 1 {
                ctx.tpu_neg_shutters = sh;
            }
        }

        // 8. Dark & white shading calibration
        if !ctx.disable_shading && !ctx.fast_mode {
            run_shading(&mut self.usb, &mut ctx)?;
        }

        // 9. TPU Positive gamma scaling
        if ctx.is_tpu && !ctx.is_ir && ctx.film_type == 0 {
            apply_tpu_pos_gamma_scaling(&mut ctx);
        }

        // 10. Post-calibration FBF carriage position
        ctx.post_cal_pos = self.usb.read_fbf_pos(ctx.tpu_attached)?;

        // 11. Compute L2L config & Y geometry
        let l2l_cfg = compute_l2l_config(&mut self.usb, &mut ctx)?;
        compute_y_geometry(&mut ctx);

        // 12. TPU Negative lamp PWM & optional FBF lamp attenuation
        if ctx.is_tpu && !ctx.is_ir && ctx.film_type == 1 {
            ctx.tpu_lamp_pwm = ctx.tpu_neg_shutters[0];
        }
        if ctx.is_fbf && service_flag_2b != 0 && (service_flag_2b & 0x0C) != 0 {
            let pct = match service_flag_2b & 0x0C {
                0x04 => 3u32,
                0x08 => 58u32,
                0x0C => 85u32,
                _ => 100u32,
            };
            let p = ctx.line_period_us;
            match ctx.fbf_lamp_cmd {
                0x01 => {
                    ctx.lamp1_pwm = (ctx.lamp1_pwm.min(p) * pct) / 100;
                    ctx.lamp2_pwm = 0;
                }
                0x08 => {
                    ctx.lamp1_pwm = 0;
                    ctx.lamp2_pwm = (ctx.lamp2_pwm.min(p) * pct) / 100;
                }
                0x0A => {
                    if ctx.lamp1_pwm >= p {
                        let v = (p * pct) / 100;
                        ctx.lamp1_pwm = v;
                        ctx.lamp2_pwm = v;
                    } else {
                        ctx.lamp1_pwm = (ctx.lamp1_pwm * pct) / 100;
                        ctx.lamp2_pwm = (ctx.lamp2_pwm * pct) / 100;
                    }
                }
                _ => {
                    ctx.lamp1_pwm = 0;
                    ctx.lamp2_pwm = 0;
                }
            }
        }

        // 13. Program hardware (`SYMBOL_807`) and start streaming (`1E 47` / `1E 48`)
        let main_req = HwScanRequest::for_main_scan(&ctx);
        let _ = program_scan_hardware(&mut self.usb, &main_req)?;
        if ctx.fast_mode {
            self.usb.cmd_start_scan_fast()?;
        } else {
            self.usb.cmd_start_scan()?;
        }

        let channels = cfg.color_mode.channels();
        let bit_depth = cfg.bit_depth;
        let exposure_summary = ExposureSummary {
            afe_offsets: self.usb.afe_offsets,
            afe_gains: self.usb.afe_gains,
            line_period_us: ctx.line_period_us,
            lamp1_pwm_us: ctx.lamp1_pwm,
            lamp2_pwm_us: ctx.lamp2_pwm,
            tpu_lamp_pwm_us: ctx.tpu_lamp_pwm,
            shutters_us: [
                ctx.main_shift.shutter_r,
                ctx.main_shift.shutter_g,
                ctx.main_shift.shutter_b,
            ],
            high_speed_table: ctx.scan_speed_mode == 1,
            fast_preview_1e68: ctx.fast_mode,
        };
        Ok(ScanSession {
            usb: &mut self.usb,
            pipeline: ScanPipeline::new(ctx, l2l_cfg),
            channels,
            bit_depth,
            exposure_summary,
            finished: false,
            cancelled: false,
        })
    }
}

/// Active streaming scan session yielding reconstructed host scanlines one by one.
pub struct ScanSession<'a> {
    usb: &'a mut V600Usb,
    pipeline: ScanPipeline,
    channels: u8,
    bit_depth: u8,
    exposure_summary: ExposureSummary,
    finished: bool,
    cancelled: bool,
}

impl<'a> ScanSession<'a> {
    pub fn exposure_summary(&self) -> ExposureSummary {
        self.exposure_summary
    }
    pub fn width(&self) -> u32 {
        self.pipeline.ctx().x_width
    }

    pub fn height(&self) -> u32 {
        self.pipeline.ctx().y_lines
    }

    pub fn x_dpi(&self) -> u32 {
        self.pipeline.ctx().req_x_dpi
    }

    pub fn y_dpi(&self) -> u32 {
        self.pipeline.ctx().req_y_dpi
    }

    pub fn channels(&self) -> u8 {
        self.channels
    }

    pub fn bit_depth(&self) -> u8 {
        self.bit_depth
    }

    pub fn line_bytes(&self) -> usize {
        self.pipeline.ctx().host_out_line_bytes
    }

    pub fn ctx(&self) -> &ScanContext {
        self.pipeline.ctx()
    }

    /// Read and reconstruct the next host scanline. Returns `Ok(None)` when all lines are read.
    pub fn next_line(&mut self) -> Result<Option<Vec<u8>>, String> {
        if self.finished || self.cancelled {
            return Ok(None);
        }
        match self.pipeline.next_host_line(self.usb)? {
            Some(line) => Ok(Some(line)),
            None => {
                self.finished = true;
                Ok(None)
            }
        }
    }

    /// Abort the active scan cleanly (`1E 18`, 1000 ms drain sleep, read 1-byte reply).
    pub fn cancel(&mut self) -> Result<u8, String> {
        if self.finished || self.cancelled {
            return Ok(0x06);
        }
        self.cancelled = true;
        self.usb.cmd_cancel_scan()
    }
}

impl Drop for ScanSession<'_> {
    fn drop(&mut self) {
        if !self.finished && !self.cancelled {
            let _ = self.usb.cmd_cancel_scan();
        }
    }
}
