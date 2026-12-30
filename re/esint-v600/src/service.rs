//! Factory / maintenance ESC/I service command helpers (`SYMBOL_531`–`SYMBOL_550`,
//! `SYMBOL_571`, `SYMBOL_706`, `SYMBOL_707`) for the Epson Perfection V600 (`GT-X820`).

use crate::calibrate::{
    calibrate_fbf, calibrate_tpu_ir, calibrate_tpu_visible, capture_cal_scan, move_fbf_to_tpu_park,
    move_tpu_to, tpu_edge_detect,
};
use crate::pipeline::StreakFilter;
use crate::tables::{AFE_GAIN_LUT_X1000, CCD_MODE_GEOMETRY};
use crate::timing::{
    build_shift_auto, build_shift_fast_dump, build_shift_simple, program_scan_hardware,
    resolve_scan_tables, HwScanRequest, ScanContext,
};
use crate::usb::V600Usb;

/// `SYMBOL_571` (`ESC #`): XOR keys at `.rodata` `0x4442C` (8B) and `0x44434` (5B).
const UNLOCK_KEY8: [u8; 8] = [129, 121, 249, 68, 151, 26, 93, 54];
const UNLOCK_KEY5: [u8; 5] = [198, 48, 184, 83, 156];

/// SRAM addresses for `ESC 0xD2` (`SYMBOL_536`, 256B user gamma tables: G, R, B -> 0x21FFC00/D00/E00).
pub const SERVICE_D2_GAMMA_ADDRS: [u32; 3] = [0x021F_FC00, 0x021F_FD00, 0x021F_FE00];
/// SRAM addresses for `ESC 0xD3` (`SYMBOL_537`, 8192B HW gamma LUTs: G, R, B -> 0x380000/2000/4000).
pub const SERVICE_D3_GAMMA_ADDRS: [u32; 3] = [0x0038_0000, 0x0038_2000, 0x0038_4000];

/// `SYMBOL_571` (`ESC #`): Decode 32-byte service unlock challenge and compare against
/// the first 32 bytes of `1E 53` (`param_block`). Returns `true` if all 32 bytes match.
pub fn verify_service_unlock(usb: &mut V600Usb, challenge: &[u8]) -> Result<bool, String> {
    let p = usb.cmd_read_param_block()?;
    if challenge.len() < 32 {
        return Ok(false);
    }
    let mut all_ok = true;
    for i in 0..32usize {
        let b = challenge[i];
        // Note: original uses arithmetic right shift (`sar $3`) on zero-extended `movzbl` (always >= 0),
        // which is identical to unsigned `rotate_right(3)` on `u8`.
        let v1 = b.rotate_right(3) ^ UNLOCK_KEY8[i & 7];
        let v2 = v1.rotate_right(5) ^ UNLOCK_KEY5[i % 5];
        if v2 != p[i] {
            all_ok = false;
        }
    }
    Ok(all_ok)
}

/// `SYMBOL_477`: Look up AFE gain code in `AFE_GAIN_LUT` (`SYMBOL_595`).
#[inline]
fn lookup_gain_lut(idx: u16) -> u16 {
    AFE_GAIN_LUT_X1000.get(idx as usize).copied().unwrap_or(0)
}

/// `SYMBOL_531` (`ESC 0xC9`): Read 28B calibration telemetry (`1E B0`) and format 24B reply.
pub fn read_cal_telemetry_24(usb: &mut V600Usb) -> Result<[u8; 24], String> {
    let raw = usb.cmd_read_cal_telemetry()?;
    let w0 = u32::from_le_bytes(raw[0..4].try_into().unwrap());
    let w1 = u32::from_le_bytes(raw[4..8].try_into().unwrap());
    let w2 = u32::from_le_bytes(raw[8..12].try_into().unwrap());
    let w3 = u32::from_le_bytes(raw[12..16].try_into().unwrap());
    let h0 = u16::from_le_bytes([raw[16], raw[17]]);
    let h1 = u16::from_le_bytes([raw[18], raw[19]]);
    let h2 = u16::from_le_bytes([raw[20], raw[21]]);
    let h3 = u16::from_le_bytes([raw[22], raw[23]]);
    let h4 = u16::from_le_bytes([raw[24], raw[25]]);
    let h5 = u16::from_le_bytes([raw[26], raw[27]]);

    let mut out = [0u8; 24];
    out[0..3].copy_from_slice(&w0.to_le_bytes()[0..3]);
    out[3..6].copy_from_slice(&w2.to_le_bytes()[0..3]);
    out[6..9].copy_from_slice(&w1.to_le_bytes()[0..3]);
    out[9..12].copy_from_slice(&w3.to_le_bytes()[0..3]);
    out[12..14].copy_from_slice(&lookup_gain_lut(h1).to_le_bytes());
    out[14..16].copy_from_slice(&lookup_gain_lut(h0).to_le_bytes());
    out[16..18].copy_from_slice(&lookup_gain_lut(h2).to_le_bytes());
    out[18..20].copy_from_slice(&h4.to_le_bytes());
    out[20..22].copy_from_slice(&h3.to_le_bytes());
    out[22..24].copy_from_slice(&h5.to_le_bytes());
    Ok(out)
}

/// `SYMBOL_532` (`ESC 0xCA`): Read 28B calibration telemetry (`1E B0`) and format 12B reply.
pub fn read_cal_telemetry_12(usb: &mut V600Usb) -> Result<[u8; 12], String> {
    let raw = usb.cmd_read_cal_telemetry()?;
    let h0 = u16::from_le_bytes([raw[16], raw[17]]);
    let h1 = u16::from_le_bytes([raw[18], raw[19]]);
    let h2 = u16::from_le_bytes([raw[20], raw[21]]);
    let h3 = u16::from_le_bytes([raw[22], raw[23]]);
    let h4 = u16::from_le_bytes([raw[24], raw[25]]);
    let h5 = u16::from_le_bytes([raw[26], raw[27]]);

    let mut out = [0u8; 12];
    out[0..2].copy_from_slice(&lookup_gain_lut(h1).to_le_bytes());
    out[2..4].copy_from_slice(&h4.to_le_bytes());
    out[4..6].copy_from_slice(&lookup_gain_lut(h0).to_le_bytes());
    out[6..8].copy_from_slice(&h3.to_le_bytes());
    out[8..10].copy_from_slice(&lookup_gain_lut(h2).to_le_bytes());
    out[10..12].copy_from_slice(&h5.to_le_bytes());
    Ok(out)
}

/// `SYMBOL_543` (`ESC 0xD9`): Read memory/EEPROM at `(addr, len)` previously set by `ESC 0xD8`.
pub fn service_mem_read(usb: &mut V600Usb, addr: u32, len: u16) -> Result<Vec<u8>, String> {
    usb.wait_ready()?;
    match addr {
        0x00FF_FBF0 => {
            // FBF EEPROM (`1E 87 00`), repacked big-endian into 10 bytes
            let eep = usb.cmd_read_fbf_eeprom()?;
            let mut out = vec![0u8; 10];
            out[0] = 0;
            out[1] = eep[0];
            for i in 0..4usize {
                let v = u16::from_le_bytes([eep[2 + i * 2], eep[3 + i * 2]]);
                out[2 + i * 2] = (v >> 8) as u8;
                out[3 + i * 2] = (v & 0xFF) as u8;
            }
            Ok(out)
        }
        0x00FF_FBD0 => {
            // TPU fiducial EEPROM (`1E 87 01`) + `1E 89`, repacked big-endian into 24 bytes
            let fid = usb.cmd_read_tpu_fiducial()?;
            let cal_word = usb.cmd_read_tpu_cal_word()?;
            let mut out = vec![0u8; 24];
            out[0] = 0;
            out[1] = fid[0];
            out[2] = 0;
            out[3] = 0; // struct offset 1 is never populated by SYMBOL_603(4)
            // Pairs from fid: (off 2,4), (off 10,12) -> wait: SYMBOL_603 stores fid[2..18] into struct offsets
            // 4,6,8,10, 14,16,18,20, and SYMBOL_543 reads struct offsets 4,6, 14,16, 24,26, 34,36 (only 4,6,14,16 are populated!)
            let w04 = u16::from_le_bytes([fid[2], fid[3]]);
            let w06 = u16::from_le_bytes([fid[4], fid[5]]);
            let w0e = u16::from_le_bytes([fid[10], fid[11]]);
            let w10 = u16::from_le_bytes([fid[12], fid[13]]);
            out[4..6].copy_from_slice(&w04.to_be_bytes());
            out[6..8].copy_from_slice(&w06.to_be_bytes());
            out[8..10].copy_from_slice(&w0e.to_be_bytes());
            out[10..12].copy_from_slice(&w10.to_be_bytes());
            // Struct offsets 0x18, 0x1a, 0x22, 0x24 remain 0
            out[20..24].copy_from_slice(&cal_word.to_be_bytes());
            Ok(out)
        }
        0x00FF_FBC0 => {
            // Color line-spacing table (`1E 97`, raw 28 bytes)
            let raw = usb.cmd_read_color_spacing_raw()?;
            Ok(raw.to_vec())
        }
        _ => usb.cmd_sram_read(0x09, addr, len as usize),
    }
}

/// `SYMBOL_544` (`ESC 0xDA`): Write memory/EEPROM at `(addr, len)` previously set by `ESC 0xD8`.
pub fn service_mem_write(
    usb: &mut V600Usb,
    addr: u32,
    len: u16,
    data: &[u8],
) -> Result<(), String> {
    usb.wait_ready()?;
    if addr == 0x00FF_FBC0 {
        let mut buf = [0u8; 28];
        let copy_n = data.len().min(28);
        buf[..copy_n].copy_from_slice(&data[..copy_n]);
        usb.cmd_write_color_spacing_raw(&buf)
    } else {
        let n = (len as usize).min(data.len());
        usb.cmd_sram_write(0x09, addr, &data[..n])
    }
}

/// `SYMBOL_706` / `SYMBOL_707`: Factory white/dark reference strip capture for
/// `ESC 0xCB` (`mode=1, lamp=0x0A`), `ESC 0xD1` (`mode=0, lamp=0x0A`),
/// `ESC 0xE5` (`mode=1, lamp=0x01`), and `ESC 0xE6` (`mode=1, lamp=0x08`).
///
/// Returns `[R_plane(W), G_plane(W), B_plane(W)]` (`3 * W` bytes) where `W` is
/// `0x21C0` (IR), `0x4380` (TPU), or `0xD480` (FBF).
pub fn capture_factory_shading_strip(
    usb: &mut V600Usb,
    param_block: &[u8; 42],
    tpu_attached: bool,
    mode: u8,
    lamp_cmd: u8,
    last_streak_thresh: [u32; 3],
) -> Result<(Vec<u8>, usize), String> {
    // 1. Write 42-byte param block (`SYMBOL_882` called by `SYMBOL_706` phase 1)
    let _ = usb.cmd_read_param_block()?;
    usb.cmd_write_param_block(param_block)?;

    // 2. Reset caches (`SYMBOL_648`, `646`, `647`)
    usb.invalidate_caches();

    let option = param_block[26];
    let is_tpu = matches!(option, 1 | 3 | 4);
    let is_ir = option == 3;
    let is_fbf = !is_tpu;

    let mut ctx = ScanContext::default();
    ctx.tpu_attached = tpu_attached;
    ctx.option = option;
    ctx.is_tpu = is_tpu;
    ctx.is_ir = is_ir;
    ctx.is_fbf = is_fbf;
    ctx.film_type = 0; // SYMBOL_707 always clears stScanning_Param (film_type = 0)
    ctx.req_x_dpi = if is_ir { 3200 } else { 6400 };
    ctx.req_y_dpi = if is_ir { 1600 } else { 3200 };
    ctx.color_mode = 0x13;
    ctx.req_depth = 8;
    ctx.hw_bpp = 8;
    ctx.threshold = 0x80;
    ctx.disable_shading = true;
    ctx.gamma_mode = 3;
    ctx.gamma_codes = [10, 10, 10];
    ctx.fbf_lamp_cmd = if is_ir {
        0x04
    } else if is_tpu {
        0x02
    } else {
        lamp_cmd
    };

    // 3. Lamp warmup check (`SYMBOL_494`)
    usb.wait_ready()?;
    let _ = usb.cmd_lamp_status()?;
    if is_fbf {
        usb.cmd_lamp(lamp_cmd)?;
    } else if is_ir {
        usb.cmd_lamp(0x06)?;
    } else {
        usb.cmd_lamp(0x02)?;
    }

    // 4. TPU positioning or FBF lamp ON (`SYMBOL_867` / `860` / `856` / `793` / `705`)
    if is_tpu {
        move_fbf_to_tpu_park(usb, true)?;
        if option == 3 {
            move_tpu_to(usb, 0x410, false, true)?;
        } else if option == 1 {
            let (_, tpu_pos) = usb.cmd_read_carriage_pos()?;
            if tpu_pos == 0x2C8 {
                move_tpu_to(usb, 0, true, true)?;
            }
        }
        let _ = tpu_edge_detect(usb, option)?;
        usb.cmd_select_motor(0x03)?;
    } else {
        // `SYMBOL_705`: ensure requested FBF lamp is ON
        usb.cmd_lamp(lamp_cmd)?;
    }

    // 5. Scan table lookup (`SYMBOL_797`)
    let scan_type: u8 = if mode == 1 {
        if is_ir {
            0x0A
        } else if is_tpu {
            0x08
        } else {
            0x06
        }
    } else if is_ir {
        0x0B
    } else if is_tpu {
        0x09
    } else {
        0x07
    };
    resolve_scan_tables(&mut ctx);

    // 6. Read FBF EEPROM (`1E 87 00`)
    let eep = usb.cmd_read_fbf_eeprom()?;
    ctx.eeprom_fbf_valid = eep[0] == 1;
    ctx.eeprom_x_off = u16::from_le_bytes([eep[2], eep[3]]);

    // 7. Compute strip start & width from `CCD_MODE_GEOMETRY`
    let geom = &CCD_MODE_GEOMETRY[ctx.ccd_mode_idx as usize];
    let (base_start, raw_width) = if is_ir || is_tpu {
        (geom.tpu_start as u32, geom.tpu_width as u32)
    } else {
        (geom.fbf_start as u32, geom.fbf_width as u32)
    };
    let width = raw_width & !7;

    // Adjust line period if `(base_start + raw_width + 1) / 2 > line_period_us - 200` (FBF only)
    if is_fbf {
        let need = (base_start + raw_width + 1) >> 1;
        while need > ctx.line_period_us.saturating_sub(200) {
            ctx.line_period_us += ctx.period_quantum;
        }
    }

    let start_px = if ctx.eeprom_fbf_valid {
        if (ctx.eeprom_x_off & 0x8000) == 0 {
            let mut off = ctx.eeprom_x_off;
            if ctx.req_x_dpi == 3200 {
                off >>= 1;
            } else if ctx.req_x_dpi == 1600 {
                off >>= 2;
            }
            ((base_start + off as u32) & 0xFFFF) as u32
        } else {
            let mut mag = 0x8000u16.wrapping_sub(ctx.eeprom_x_off & 0x7FFF);
            if ctx.req_x_dpi == 3200 {
                mag >>= 1;
            } else if ctx.req_x_dpi == 1600 {
                mag >>= 2;
            }
            if (base_start as u16) < mag {
                0
            } else {
                base_start - (mag as u32)
            }
        }
    } else {
        base_start
    };

    ctx.hw_start_px = start_px;
    ctx.hw_ccd_px = width;
    ctx.x_width = width;
    ctx.y_lines = 34;

    // Re-check line period after `start_px` + `width` (FBF)
    if is_fbf {
        let need = (start_px + width + 1) >> 1;
        while need > ctx.line_period_us.saturating_sub(200) {
            ctx.line_period_us += ctx.period_quantum;
        }
    }

    // 8. Build shift & calibrate (`SYMBOL_486` / `SYMBOL_858` / `SYMBOL_670`)
    if is_ir {
        ctx.main_shift = if ctx.ccd_mode_idx <= 1 {
            build_shift_fast_dump(
                ctx.ccd_mode_idx,
                start_px,
                width,
                ctx.line_period_us,
                ctx.period_quantum,
                ctx.high_speed(),
            )
        } else {
            build_shift_simple(start_px, width, ctx.line_period_us, ctx.high_speed())
        };
        calibrate_tpu_ir(usb, &mut ctx)?;
    } else if is_tpu {
        ctx.main_shift = build_shift_auto(
            ctx.ccd_mode_idx,
            start_px,
            width,
            ctx.period_quantum,
            false,
        );
        ctx.line_period_us = ctx.main_shift.ccd_period;
        calibrate_tpu_visible(usb, &mut ctx)?;
        ctx.gamma_codes = [10, 10, 10];
    } else {
        ctx.main_shift = if ctx.ccd_mode_idx <= 1 {
            build_shift_fast_dump(
                ctx.ccd_mode_idx,
                start_px,
                width,
                ctx.line_period_us,
                ctx.period_quantum,
                ctx.high_speed(),
            )
        } else {
            build_shift_simple(start_px, width, ctx.line_period_us, ctx.high_speed())
        };
        match lamp_cmd {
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
        calibrate_fbf(usb, &mut ctx)?;
    }

    // 9. If `mode == 0` (`ESC 0xD1`), turn lamp OFF (`SYMBOL_704`)
    if mode == 0 {
        let off_cmd = if is_ir {
            0x07
        } else if is_tpu {
            0x03
        } else {
            0x0B
        };
        usb.cmd_lamp(off_cmd)?;
    }

    // 10. Capture 34 lines × `width * 3` bytes (8-bit RGB, moving scan `y_offset = 4`)
    let line_bytes = (width as usize) * 3;
    let total_bytes = line_bytes * 34;
    let mut req = HwScanRequest::for_cal(
        &ctx,
        scan_type,
        ctx.main_shift,
        34,
        8,
        ctx.motor_num,
        ctx.motor_den,
        4,
    );
    req.block_lines = 34;
    let _ = program_scan_hardware(usb, &req)?;
    let mut raw = capture_cal_scan(usb, total_bytes)?;
    usb.wait_ready()?;

    // 11. Run `SYMBOL_637` streak filter over all 34 lines + 1 flush call (`y = 0..=34`, `pass2 = false`),
    // then `SYMBOL_708` shifts lines `1..34` down to `0..33` (32 valid lines for 4×8 peak).
    let mut sf = StreakFilter::new(width as usize, 8, last_streak_thresh, false, false, 34);
    let mut filtered_rows: Vec<Vec<u8>> = Vec::with_capacity(34);
    for l in 0..34usize {
        let row = &raw[l * line_bytes..(l + 1) * line_bytes];
        if let Some(out_row) = sf.push_line(row) {
            filtered_rows.push(out_row);
        }
    }
    if let Some(out_row) = sf.flush_last() {
        filtered_rows.push(out_row);
    }
    // `StreakFilter` emits lines `0..34` in `filtered_rows`; `SYMBOL_708` copies row `i+1` into `i`
    // because in-place `SYMBOL_637` writes line `y-1` into the slot of line `y` (1-line lag).
    // Wait: `StreakFilter::push_line` already strips the 1-line lag (returns `None` on `y=0`,
    // then returns repaired line `0..=33`), so `filtered_rows[0..32]` correspond to `raw[0..32]`
    // after `SYMBOL_708`!
    for l in 0..32usize.min(filtered_rows.len()) {
        raw[l * line_bytes..(l + 1) * line_bytes].copy_from_slice(&filtered_rows[l]);
    }

    // 12. Peak of 4 blocks of 8 lines (`SYMBOL_845`, `SYMBOL_456`, `SYMBOL_725`)
    let mut peak = vec![0u8; line_bytes];
    let mut sum = vec![0u16; line_bytes];
    for blk in 0..4usize {
        sum.fill(0);
        for l in 0..8usize {
            let row = &raw[(blk * 8 + l) * line_bytes..(blk * 8 + l + 1) * line_bytes];
            for i in 0..line_bytes {
                sum[i] = sum[i].wrapping_add(row[i] as u16);
            }
        }
        for i in 0..line_bytes {
            let avg = (sum[i] / 8) as u8;
            if avg > peak[i] {
                peak[i] = avg;
            }
        }
    }

    // 13. Deinterleave RGBRGB... into `[R(W), G(W), B(W)]` (`SYMBOL_517`)
    let w = width as usize;
    let mut planar = vec![0u8; w * 3];
    for x in 0..w {
        planar[x] = peak[x * 3];
        planar[w + x] = peak[x * 3 + 1];
        planar[2 * w + x] = peak[x * 3 + 2];
    }
    Ok((planar, w))
}
