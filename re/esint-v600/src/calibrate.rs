//! Host-side closed-loop calibration and shading pipeline for the Epson V600 (GT-X820):
//! - AFE PGA gain & electronic shutter closed-loop steps
//! - 8-bit SAR optical-black offset calibration
//! - Flatbed (FBF) calibration (high-res & low-res `1E A8` factory cal)
//! - TPU positioning, edge detection, lamp check, and fiducial mark alignment
//! - TPU Positive, TPU Negative (orange-mask balance), and TPU IR calibration
//! - Optical-black dark pedestal, 32-line peak-of-4-blocks white shading,
//!   16/64-line dark shading + 49-tap hot-pixel filter, and dynamic bit-split RAM packing.

use crate::tables::*;
use crate::timing::*;
use crate::usb::V600Usb;

/// Helper: capture `data_bytes` of raw scan data from `1E 47` (plus 8-byte hardware trailer).
pub fn capture_cal_scan(usb: &mut V600Usb, data_bytes: usize) -> Result<Vec<u8>, String> {
    usb.cmd_start_scan()?;
    let mut raw = vec![0u8; data_bytes + 8];
    usb.read_bulk_chunked(&mut raw)?;
    raw.truncate(data_bytes);
    let _ = usb.wait_ready()?;
    Ok(raw)
}

/// Deinterleave 8-bit RGB (`[R0,G0,B0, ...]`, or wire BGR) into 3 planar vectors `[ch0, ch1, ch2]`.
/// Note: `libesintA1` (`SYMBOL_517`) treats sample `[3*i + 0]` as channel 0 (`R`), `[3*i + 1]` as `G`,
/// `[3*i + 2]` as `B` during calibration loops.
fn deinterleave_8(src: &[u8], width: usize) -> [Vec<u8>; 3] {
    let mut out = [vec![0u8; width], vec![0u8; width], vec![0u8; width]];
    for i in 0..width {
        out[0][i] = src[i * 3];
        out[1][i] = src[i * 3 + 1];
        out[2][i] = src[i * 3 + 2];
    }
    out
}

/// Deinterleave 16-bit LE RGB into 3 planar `u16` vectors.
fn deinterleave_16(src: &[u8], width: usize) -> [Vec<u16>; 3] {
    let mut out = [vec![0u16; width], vec![0u16; width], vec![0u16; width]];
    for i in 0..width {
        let base = i * 6;
        out[0][i] = u16::from_le_bytes([src[base], src[base + 1]]);
        out[1][i] = u16::from_le_bytes([src[base + 2], src[base + 3]]);
        out[2][i] = u16::from_le_bytes([src[base + 4], src[base + 5]]);
    }
    out
}

/// Smallest `idx ∈ 0..=63` with `AFE_GAIN_LUT_X1000[idx] >= val` (`SYMBOL_509`).
pub fn find_gain_idx(val: u16) -> u8 {
    for i in 0..64 {
        if AFE_GAIN_LUT_X1000[i] >= val {
            return i as u8;
        }
    }
    63
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LoopStatus {
    Converged,     // 1
    SaturatedLow,  // 3 (too bright)
    SaturatedHigh, // 4 (too dark)
    Adjusting,     // 5
}

/// AFE PGA gain closed-loop step (`SYMBOL_490` + `SYMBOL_476`).
fn afe_gain_step(
    gain_idx: &mut u8,
    meas: u8,
    min_tgt: u8,
    target: u8,
    max_tgt: u8,
    min_g: u8,
    max_g: u8,
) -> LoopStatus {
    let m = meas.max(1);
    if m < min_tgt {
        if *gain_idx >= max_g {
            return LoopStatus::SaturatedHigh;
        }
    } else if m > max_tgt {
        if *gain_idx <= min_g {
            return LoopStatus::SaturatedLow;
        }
    } else {
        return LoopStatus::Converged;
    }

    let desired = if *gain_idx == 63 && m >= 254 {
        1804.0f64
    } else {
        (target as f64 / m as f64) * (AFE_GAIN_LUT_X1000[(*gain_idx).min(63) as usize] as f64)
    };
    let mut next = find_gain_idx(desired as u16).clamp(min_g, max_g);
    if target < m && next == *gain_idx && next > min_g {
        next -= 1;
    }
    *gain_idx = next;
    LoopStatus::Adjusting
}

/// Electronic shutter / lamp PWM closed-loop step (`SYMBOL_859`).
fn shutter_step(
    shutter: &mut u32,
    meas: u32,
    min_sh: u32,
    max_sh: u32,
    min_tgt: u32,
    target: u32,
    max_tgt: u32,
) -> LoopStatus {
    let m = meas.max(1);
    if m < min_tgt {
        if *shutter >= max_sh {
            *shutter = max_sh;
            return LoopStatus::SaturatedHigh;
        }
        let next = ((*shutter as u64 * target as u64) / m as u64) as u32;
        *shutter = next.min(max_sh);
        LoopStatus::Adjusting
    } else if m > max_tgt {
        if *shutter <= min_sh {
            *shutter = min_sh;
            return LoopStatus::SaturatedLow;
        }
        let next = ((*shutter as u64 * target as u64) / m as u64) as u32;
        *shutter = next.max(min_sh);
        LoopStatus::Adjusting
    } else {
        LoopStatus::Converged
    }
}

/// 8-bit SAR ADC optical-black offset calibration (`SYMBOL_450`, `SYMBOL_849`, `SYMBOL_667`).
fn sar_offset_cal(
    usb: &mut V600Usb,
    ctx: &ScanContext,
    ch_mask: u8,
    turn_lamp_off: bool,
    tpu_neg_shift: Option<StShift>,
) -> Result<(), String> {
    let geom = ctx.geom();
    let ob_w: u32 = if geom.ob_width < 16 {
        16
    } else {
        (geom.ob_width & !0x0F) as u32
    };
    let ob_start = geom.ob_start as u32;
    let line_bytes = (ob_w as usize) * 6;
    let total_bytes = line_bytes * 4;

    let shift = if let Some(sh) = tpu_neg_shift {
        sh
    } else {
        build_shift_fast_dump(
            ctx.ccd_mode_idx,
            ob_start,
            ob_w,
            ctx.line_period_us,
            ctx.period_quantum,
            if ctx.is_tpu { false } else { ctx.high_speed() },
        )
    };

    let mut req = HwScanRequest::for_cal(ctx, 0x13, shift, 4, 16, ctx.motor_num, ctx.motor_den, 0);
    if ctx.is_tpu && !ctx.is_ir && ctx.film_type == 1 {
        req.tpu_lamp_pwm = ctx.tpu_lamp_pwm;
    }
    let cfg_1e41 = program_scan_hardware(usb, &req)?;

    if !turn_lamp_off {
        let _ = usb.cmd_read_active_afe()?;
    } else {
        // TPU SAR offset restores pre-equalization gains for negative film
        if ctx.is_tpu && !ctx.is_ir && ctx.film_type == 1 {
            usb.afe_gains = ctx.tpu_neg_saved_gains;
        }
    }

    let mut offsets = [0x0080u16; 3];
    let mut done = [
        (ch_mask & 1) == 0,
        (ch_mask & 2) == 0,
        (ch_mask & 4) == 0,
    ];
    let mut mask: u16 = 0x80;

    for iter in 0..8 {
        for c in 0..3 {
            if !done[c] {
                offsets[c] |= mask;
            }
        }
        usb.wait_ready()?;
        usb.cmd_set_afe(offsets, usb.afe_gains, false)?;
        if turn_lamp_off {
            let off_cmd = if ctx.is_ir { 0x05 } else { 0x03 };
            usb.cmd_lamp(off_cmd)?;
        }
        if iter > 0 || turn_lamp_off {
            usb.cmd_set_scan_cfg(&cfg_1e41)?;
        }
        let raw = capture_cal_scan(usb, total_bytes)?;

        let mut sums = [0u64; 3];
        for l in 0..4 {
            let planar = deinterleave_16(&raw[l * line_bytes..(l + 1) * line_bytes], ob_w as usize);
            for c in 0..3 {
                sums[c] += planar[c].iter().map(|&v| v as u64).sum::<u64>();
            }
        }
        let denom = (ob_w as u64) * 4;
        for c in 0..3 {
            if (ch_mask & (1 << c)) != 0 {
                let avg = sums[c] / denom;
                if avg > 0x0600 {
                    offsets[c] &= !mask;
                    done[c] = false;
                } else if avg < 0x0400 {
                    done[c] = false;
                } else {
                    done[c] = true;
                }
            }
        }
        usb.afe_offsets = offsets;
        if done[0] && done[1] && done[2] {
            break;
        }
        mask >>= 1;
    }

    if turn_lamp_off {
        let on_cmd = if ctx.is_ir { 0x04 } else { 0x02 };
        usb.cmd_lamp(on_cmd)?;
    }
    Ok(())
}

// ============================================================================
// Flatbed (FBF) Calibration (`SYMBOL_486`)
// ============================================================================

struct FbfGainResult {
    converged: bool,
    over_exp: u8,
    under_exp: u8,
}

fn fbf_gain_loop(usb: &mut V600Usb, ctx: &ScanContext) -> Result<FbfGainResult, String> {
    let geom = ctx.geom();
    let width = (geom.fbf_width & !0x0F) as u32;
    let start = geom.fbf_start as u32;
    let line_bytes = (width as usize) * 3;
    let total_bytes = line_bytes * 4;

    let shift = build_shift_fast_dump(
        ctx.ccd_mode_idx,
        start,
        width,
        ctx.line_period_us,
        ctx.period_quantum,
        ctx.high_speed(),
    );
    let req = HwScanRequest::for_cal(ctx, 0x14, shift, 4, 8, ctx.motor_num, ctx.motor_den, 0);
    let cfg_1e41 = program_scan_hardware(usb, &req)?;

    let mut gains = usb.afe_gains;
    let mut sat_lo = [0u8; 3];
    let mut sat_hi = [0u8; 3];
    let mut st = [LoopStatus::Adjusting; 3];
    let mut converged = false;

    for _iter in 0..10 {
        usb.wait_ready()?;
        usb.cmd_set_afe(usb.afe_offsets, gains, false)?;
        usb.cmd_set_scan_cfg(&cfg_1e41)?;
        let raw = capture_cal_scan(usb, total_bytes)?;

        // Average 4 lines
        let mut sum = vec![0u32; line_bytes];
        for l in 0..4 {
            let row = &raw[l * line_bytes..(l + 1) * line_bytes];
            for i in 0..line_bytes {
                sum[i] += row[i] as u32;
            }
        }
        let avg: Vec<u8> = sum.iter().map(|&v| (v / 4) as u8).collect();
        let planar = deinterleave_8(&avg, width as usize);

        for c in 0..3 {
            let peak = planar[c].iter().copied().max().unwrap_or(1).max(1);
            st[c] = afe_gain_step(&mut gains[c], peak, 220, 224, 234, 0, ctx.gain_max[c]);
            match st[c] {
                LoopStatus::SaturatedLow => {
                    sat_lo[c] += 1;
                    sat_hi[c] = 0;
                }
                LoopStatus::SaturatedHigh => {
                    sat_hi[c] += 1;
                    sat_lo[c] = 0;
                }
                _ => {
                    sat_lo[c] = 0;
                    sat_hi[c] = 0;
                }
            }
        }
        usb.afe_gains = gains;

        if st == [LoopStatus::Converged; 3] {
            converged = true;
            break;
        }
        let any_adj = st.iter().any(|&s| s == LoopStatus::Adjusting);
        if !any_adj {
            let any_lo = st.iter().any(|&s| s == LoopStatus::SaturatedLow);
            let any_hi = st.iter().any(|&s| s == LoopStatus::SaturatedHigh);
            if any_lo && sat_lo.iter().any(|&c| c >= 3) {
                converged = true;
                break;
            }
            if any_hi && sat_hi.iter().any(|&c| c >= 3) {
                converged = true;
                break;
            }
        }
    }

    let mut over_exp = 0u8;
    let mut under_exp = 0u8;
    for c in 0..3 {
        if st[c] == LoopStatus::SaturatedLow {
            over_exp |= 1 << c;
        }
        if st[c] == LoopStatus::SaturatedHigh {
            under_exp |= 1 << c;
        }
    }
    if over_exp == 0 && under_exp == 0 {
        for c in 0..3 {
            if gains[c] < 23 {
                over_exp |= 1 << c;
            }
        }
    }

    Ok(FbfGainResult {
        converged: converged && over_exp == 0 && under_exp == 0,
        over_exp,
        under_exp,
    })
}

fn fbf_adjust_exposure(
    usb: &mut V600Usb,
    ctx: &mut ScanContext,
    over_exp: u8,
    under_exp: u8,
) -> Result<FbfGainResult, String> {
    let pick_ch = |mask: u8| -> Option<usize> {
        if (mask & 2) != 0 {
            Some(1)
        } else if (mask & 1) != 0 {
            Some(0)
        } else if (mask & 4) != 0 {
            Some(2)
        } else {
            None
        }
    };

    if over_exp != 0 {
        if let Some(c) = pick_ch(over_exp) {
            let g = AFE_GAIN_LUT_X1000[usb.afe_gains[c].min(63) as usize] as u32;
            if ctx.fbf_lamp_cmd == 0x08 {
                ctx.lamp1_pwm = 0;
                ctx.lamp2_pwm = align_up((g * ctx.lamp2_pwm) / 0x05C0, ctx.period_quantum);
            } else {
                let pwm = align_up((g * ctx.lamp1_pwm) / 0x05C0, ctx.period_quantum);
                if ctx.fbf_lamp_cmd == 0x01 {
                    ctx.lamp1_pwm = pwm;
                    ctx.lamp2_pwm = 0;
                } else {
                    ctx.lamp1_pwm = pwm;
                    ctx.lamp2_pwm = pwm;
                }
            }
        }
    } else if under_exp != 0 {
        if let Some(c) = pick_ch(under_exp) {
            let gi = usb.afe_gains[c].min(63) as usize;
            let g_cur = AFE_GAIN_LUT_X1000[gi] as u32;
            let g_prev = AFE_GAIN_LUT_X1000[gi.saturating_sub(1)] as u32;
            ctx.line_period_us = align_up((g_cur * ctx.line_period_us) / g_prev, ctx.period_quantum);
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
        }
    }
    fbf_gain_loop(usb, ctx)
}

/// FBF white verification & lamp/obstruction check (`SYMBOL_454`).
fn fbf_white_verify(usb: &mut V600Usb, ctx: &ScanContext) -> Result<(u8, u8), String> {
    let geom = ctx.geom();
    let width = (geom.fbf_width & !0x0F) as u32;
    let start = geom.fbf_start as u32;
    let line_bytes = (width as usize) * 3;
    let total_bytes = line_bytes * 4;

    let shift = build_shift_fast_dump(
        ctx.ccd_mode_idx,
        start,
        width,
        ctx.line_period_us,
        ctx.period_quantum,
        ctx.high_speed(),
    );
    let req = HwScanRequest::for_cal(ctx, 0x14, shift, 4, 8, ctx.motor_num, ctx.motor_den, 0);
    let _ = program_scan_hardware(usb, &req)?;
    let raw = capture_cal_scan(usb, total_bytes)?;

    let mut sum = vec![0u32; line_bytes];
    for l in 0..4 {
        let row = &raw[l * line_bytes..(l + 1) * line_bytes];
        for i in 0..line_bytes {
            sum[i] += row[i] as u32;
        }
    }
    let avg: Vec<u8> = sum.iter().map(|&v| (v / 4) as u8).collect();
    let planar = deinterleave_8(&avg, width as usize);

    // 20-pixel window check on Green channel
    let mut min20 = 255u32;
    let n_win = (width as usize) / 20;
    for w in 0..n_win {
        let s: u32 = planar[1][w * 20..w * 20 + 20]
            .iter()
            .map(|&v| v as u32)
            .sum();
        min20 = min20.min(s / 20);
    }
    if min20 < 30 {
        let _ = usb.cmd_report_cal_error(0x10);
        return Err(format!("FBF lamp/obstruction check failed (min20_g={})", min20));
    }

    let mut over_exp = 0u8;
    let mut under_exp = 0u8;
    for c in 0..3 {
        let peak = planar[c].iter().copied().max().unwrap_or(1).max(1);
        if peak < 220 {
            under_exp |= 1 << c;
        } else if peak > 234 || usb.afe_gains[c] < 23 {
            over_exp |= 1 << c;
        }
    }
    Ok((over_exp, under_exp))
}

/// Check whether an FBF scan qualifies for firmware fast-calibration preset cache (`1E 93`).
/// Matches `SYMBOL_497` (preset 2), `SYMBOL_498` (preset 3), and `SYMBOL_499` (preset 4).
fn fbf_fast_preset_id(ctx: &ScanContext) -> Option<u8> {
    if !ctx.is_fbf || ctx.fbf_lamp_cmd != 0x0A || ctx.req_depth == 16 {
        return None;
    }
    if ctx.scan_speed_mode == 0 && ctx.req_x_dpi == 600 && ctx.req_y_dpi == 600 {
        return Some(2); // SYMBOL_497
    }
    if ctx.scan_speed_mode == 1 && ctx.req_x_dpi == 533 && ctx.req_y_dpi == 600 {
        return Some(3); // SYMBOL_498
    }
    let match_499 = if ctx.scan_speed_mode == 1 {
        (ctx.req_x_dpi == 200 && matches!(ctx.req_y_dpi, 200 | 240))
            || (ctx.req_x_dpi == 400 && matches!(ctx.req_y_dpi, 240 | 400))
    } else {
        (ctx.req_x_dpi == 200 && matches!(ctx.req_y_dpi, 200 | 240))
            || (ctx.req_x_dpi == 400 && matches!(ctx.req_y_dpi, 320 | 400))
    };
    if match_499 {
        Some(4) // SYMBOL_499
    } else {
        None
    }
}

/// 1-line white-strip verification of a `1E 93` firmware calibration preset (`SYMBOL_748`).
/// Returns `Ok(true)` if all 3 channels have `180 <= max <= 253` and `min > 0`.
fn verify_fbf_cal_preset(usb: &mut V600Usb, ctx: &ScanContext) -> Result<bool, String> {
    let geom = ctx.geom();
    let start = geom.ob_start as u32;
    let width = ((((geom.fbf_start as u32) + (geom.fbf_width as u32)) - start) >> 4) * 16;
    let line_bytes = (width as usize) * 3;

    let shift = build_shift_simple(start, width, ctx.line_period_us, ctx.high_speed());
    let req = HwScanRequest::for_cal(ctx, 0x14, shift, 1, 8, ctx.motor_num, ctx.motor_den, 0);
    let _ = program_scan_hardware(usb, &req)?;
    let raw = capture_cal_scan(usb, line_bytes)?;
    let planar = deinterleave_8(&raw, width as usize);

    for c in 0..3 {
        let max_v = planar[c].iter().copied().max().unwrap_or(0);
        let min_v = planar[c].iter().copied().min().unwrap_or(0);
        if max_v.wrapping_sub(0xB4) >= 0x4A || min_v == 0 {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Complete Flatbed (FBF) calibration (`SYMBOL_486` + `1E 93` / `SYMBOL_748` fast preset).
pub fn calibrate_fbf(usb: &mut V600Usb, ctx: &mut ScanContext) -> Result<(), String> {
    if let Some(preset_id) = fbf_fast_preset_id(ctx) {
        let (offsets, gains, exp_pwm) = usb.cmd_read_cal_preset(preset_id)?;
        usb.afe_offsets = offsets;
        usb.afe_gains = gains;
        ctx.lamp1_pwm = exp_pwm;
        ctx.lamp2_pwm = exp_pwm;
        if verify_fbf_cal_preset(usb, ctx)? {
            return Ok(());
        }
    }

    usb.cmd_set_afe([0x0080; 3], [0; 3], true)?;

    if ctx.ccd_mode_idx < 2 {
        // High-res CCD modes (6400 & 3200 dpi)
        let mut res = fbf_gain_loop(usb, ctx)?;
        if !res.converged && (res.over_exp != 0 || res.under_exp != 0) {
            for _ in 0..5 {
                res = fbf_adjust_exposure(usb, ctx, res.over_exp, res.under_exp)?;
                if res.converged || (res.over_exp == 0 && res.under_exp == 0) {
                    break;
                }
            }
        }
        sar_offset_cal(usb, ctx, 7, false, None)?;
        let (over, under) = fbf_white_verify(usb, ctx)?;
        if over != 0 || under != 0 {
            let _ = fbf_gain_loop(usb, ctx)?;
            sar_offset_cal(usb, ctx, 7, false, None)?;
        }
        // Sync line_period_us (`SYMBOL_777`)
        let active_pwm = if ctx.fbf_lamp_cmd == 0x08 {
            ctx.lamp2_pwm
        } else {
            ctx.lamp1_pwm
        };
        if active_pwm != ctx.line_period_us {
            ctx.line_period_us = active_pwm.max(ctx.main_shift.min_line_period);
            ctx.main_shift = build_shift_fast_dump(
                ctx.ccd_mode_idx,
                ctx.hw_start_px,
                ctx.hw_ccd_px,
                ctx.line_period_us,
                ctx.period_quantum,
                ctx.high_speed(),
            );
        }
    } else {
        // Low-res CCD modes (1600 / 800 / 533 / 400 dpi): factory-assisted lamp PWM (`SYMBOL_709`)
        let rec = usb.cmd_read_factory_lamp_cal()?;
        let ref_period = u16::from_le_bytes([rec[3], rec[4]]) as f32;
        let ref_div = rec[5] as f32;
        let ref_duty_pct = rec[6] as f32;
        let ref_lamp_cnt = rec[10] as f32;
        let ref_gain_idx = rec[11].min(63) as usize;
        let ref_level = (rec[12].max(1)) as f32;

        let div: f32 = match ctx.ccd_mode_idx {
            2 => 1.0,
            3 => 2.0,
            4 => 3.0,
            _ => 4.0,
        };
        let lamp_cnt: f32 = if ctx.fbf_lamp_cmd == 0x0A { 2.0 } else { 1.0 };
        let ref_gain = AFE_GAIN_LUT_X1000[ref_gain_idx] as f32;

        for k in (2..=10).rev() {
            let duty_pct = (((k as f32)
                * (ref_gain / 1442.0f32)
                * (ref_div / div)
                * (ref_period / ctx.line_period_us as f32)
                * ref_duty_pct
                * (226.0f32 / ref_level)
                * (ref_lamp_cnt / lamp_cnt))
                / 10.0f32) as i32 as u32;
            let pwm = (duty_pct * ctx.line_period_us) / 100;
            match ctx.fbf_lamp_cmd {
                0x01 => {
                    ctx.lamp1_pwm = pwm;
                    ctx.lamp2_pwm = 0;
                }
                0x08 => {
                    ctx.lamp1_pwm = 0;
                    ctx.lamp2_pwm = pwm;
                }
                0x0A => {
                    ctx.lamp1_pwm = pwm;
                    ctx.lamp2_pwm = pwm;
                }
                _ => {
                    ctx.lamp1_pwm = 0;
                    ctx.lamp2_pwm = 0;
                }
            }
            let _ = fbf_gain_loop(usb, ctx)?;
            let min_g = usb.afe_gains[0].min(usb.afe_gains[1]).min(usb.afe_gains[2]);
            if AFE_GAIN_LUT_X1000[min_g.min(63) as usize] >= 0x05A3 {
                break;
            }
        }

        sar_offset_cal(usb, ctx, 7, false, None)?;
        let _ = fbf_gain_loop(usb, ctx)?;
        sar_offset_cal(usb, ctx, 7, false, None)?;
    }

    Ok(())
}

// ============================================================================
// TPU Pre-Scan Positioning, Lamp Check & Fiducial Alignment (`SYMBOL_651`)
// ============================================================================

/// Move FBF carriage to `0x0596` (`1430`, `SYMBOL_867`).
pub(crate) fn move_fbf_to_tpu_park(usb: &mut V600Usb, is_tpu: bool) -> Result<(), String> {
    let (fbf_pos, _) = usb.cmd_read_carriage_pos()?;
    if fbf_pos != 0x0596 {
        usb.cmd_select_motor(0)?;
        if fbf_pos < 0x0596 {
            slew_move(usb, 0x0596 - fbf_pos as u32, false, is_tpu)?;
        } else {
            slew_move(usb, fbf_pos as u32 - 0x0596, true, is_tpu)?;
        }
        usb.wait_ready()?;
    }
    Ok(())
}

/// Move TPU carriage to `target_pos` (`SYMBOL_860`).
pub(crate) fn move_tpu_to(usb: &mut V600Usb, target_pos: u32, reverse: bool, is_tpu: bool) -> Result<(), String> {
    let (_, tpu_pos) = usb.cmd_read_carriage_pos()?;
    let cur = tpu_pos as u32;
    if cur == target_pos {
        return Ok(());
    }
    let steps = cur.abs_diff(target_pos);
    usb.cmd_select_motor(2)?;
    slew_move(usb, steps, reverse, is_tpu)
}

/// TPU edge detection (`SYMBOL_856`). Returns TPU home offset.
pub(crate) fn tpu_edge_detect(usb: &mut V600Usb, option: u8) -> Result<u16, String> {
    let is_ir = option == 3;
    let lamp_cmd = if is_ir { 0x06 } else { 0x02 };
    usb.cmd_lamp(lamp_cmd)?;
    usb.cmd_select_motor(2)?;

    let fbf_start_800 = CCD_MODE_GEOMETRY[3].fbf_start as u32; // 215
    let start_px = fbf_start_800 + 3000;
    let width = 384u32;
    let lines = 150u32;
    let ccd_period = 0x1680u32; // 5760

    let g = if is_ir { 0x32u8 } else { 0x1Eu8 };
    usb.afe_offsets = [0x0080; 3];
    usb.afe_gains = [g; 3];

    let shift = build_shift_simple(start_px, width, ccd_period, false);
    let (mnum, mden) = motor_ratio_for_dpi(200); // 1/8
    let req = HwScanRequest {
        scan_type: if is_ir { 2 } else { 0 },
        ccd_mode_idx: 3,
        high_speed: false,
        shift,
        lines,
        hw_bpp: 8,
        hw_x_scale: 100_000,
        motor_num: mnum,
        motor_den: mden,
        block_lines: lines as u16,
        y_offset: 0,
        color_mode: 0x13,
        threshold: 0x80,
        is_tpu: true,
        is_ir,
        is_fbf: false,
        disable_shading: true,
        gamma_mode: 3,
        gamma_codes: [10; 3],
        lamp1_pwm: 0,
        lamp2_pwm: 0,
        tpu_lamp_pwm: if is_ir { 0 } else { ccd_period },
        sh_bit_split: 0,
        sh_rshifts: 0,
        white_min: [0; 3],
        dark_min: [0; 6],
        shading_packed: None,
        cur_y_offset_from_base: 0,
        target_y_step: 0,
        fast_mode: false,
        service_flag_2b: 0,
    };
    let _ = program_scan_hardware(usb, &req)?;
    let raw = capture_cal_scan(usb, (width * lines * 3) as usize)?;

    // Green channel per-line mean + 26-bin histogram
    let mut line_avg = [0u32; 150];
    let mut hist = [0u32; 26];
    for y in 0..150 {
        let mut s = 0u32;
        let row = &raw[y * (width as usize * 3)..(y + 1) * (width as usize * 3)];
        for x in 0..width as usize {
            s += row[x * 3 + 1] as u32;
        }
        let avg = s / width;
        line_avg[y] = avg;
        let bin = (avg / 10).min(25) as usize;
        hist[bin] += 1;
    }
    let mut max_bin = 0u32;
    for b in (0..26).rev() {
        if hist[b] != 0 {
            max_bin = b as u32;
            break;
        }
    }
    let thresh = if max_bin > 0 { max_bin * 5 } else { 5 };

    let mut above_cnt = 0u32;
    let mut edge = 0u32;
    for y in 0..150 {
        if line_avg[y] > thresh {
            above_cnt += 1;
        } else if above_cnt > 5 {
            edge = y as u32;
            break;
        }
    }

    let offset = if edge == 0 {
        slew_move(usb, 0x02C8, false, true)?;
        0x00B1u16
    } else {
        let steps = (0x00B1u32.saturating_sub(edge)) * 8 + 0x0100;
        slew_move(usb, steps, true, true)?;
        steps as u16
    };
    Ok(offset)
}

/// TPU lamp brightness & uniformity check (`SYMBOL_866`).
fn tpu_lamp_check(usb: &mut V600Usb) -> Result<(), String> {
    let start_px = 0x0A51u32;
    let width = 0x0650u32; // 1616
    let lines = 4u32;
    let ccd_period = 0x1F80u32; // 8064

    usb.cmd_set_afe([0x0080; 3], [1; 3], true)?;
    let _ = usb.cmd_read_active_afe()?;

    let shift = build_shift_simple(start_px, width, ccd_period, false);
    let (mnum, mden) = motor_ratio_for_dpi(800); // 1/2
    let req = HwScanRequest {
        scan_type: 4,
        ccd_mode_idx: 3,
        high_speed: false,
        shift,
        lines,
        hw_bpp: 16,
        hw_x_scale: 100_000,
        motor_num: mnum,
        motor_den: mden,
        block_lines: 4,
        y_offset: 0,
        color_mode: 0x13,
        threshold: 0x80,
        is_tpu: true,
        is_ir: false,
        is_fbf: false,
        disable_shading: true,
        gamma_mode: 3,
        gamma_codes: [10; 3],
        lamp1_pwm: 0,
        lamp2_pwm: 0,
        tpu_lamp_pwm: ccd_period,
        sh_bit_split: 0,
        sh_rshifts: 0,
        white_min: [0; 3],
        dark_min: [0; 6],
        shading_packed: None,
        cur_y_offset_from_base: 0,
        target_y_step: 0,
        fast_mode: false,
        service_flag_2b: 0,
    };
    let _ = program_scan_hardware(usb, &req)?;
    let line_bytes = (width as usize) * 6;
    let raw = capture_cal_scan(usb, line_bytes * 4)?;

    // Average 4 lines
    let n_u16 = (width as usize) * 3;
    let mut sum = vec![0u32; n_u16];
    for l in 0..4 {
        let row = &raw[l * line_bytes..(l + 1) * line_bytes];
        for i in 0..n_u16 {
            sum[i] += u16::from_le_bytes([row[i * 2], row[i * 2 + 1]]) as u32;
        }
    }
    let avg: Vec<u16> = sum.iter().map(|&v| (v / 4) as u16).collect();
    let green: Vec<u16> = (0..width as usize).map(|x| avg[x * 3 + 1]).collect();

    let mean_g: u64 = green.iter().map(|&v| v as u64).sum::<u64>() / (width as u64);
    if mean_g < 0x2000 {
        let _ = usb.cmd_report_cal_error(0x01);
        return Err(format!("TPU lamp dark (mean_g={})", mean_g));
    }
    let mut min20 = u64::MAX;
    for w in 0..(width as usize / 20) {
        let s: u64 = green[w * 20..w * 20 + 20].iter().map(|&v| v as u64).sum();
        min20 = min20.min(s / 20);
    }
    if min20 < 20_000 {
        let _ = usb.cmd_report_cal_error(0x20);
        return Err(format!("TPU lamp non-uniform/obstructed (min20_g={})", min20));
    }
    Ok(())
}

/// Fiducial mark blob detector (`SYMBOL_862`), returns `(found, cx_6400, cy_6400, w_6400, h_6400)`.
fn detect_fiducial_blob(buf: &[u8], thresh: u8, x_dpi: u32, y_dpi: u32) -> (bool, u16, u16, u16, u16) {
    let w = 0x398usize; // 920
    let h = 0x1E4usize; // 484
    let mut best_w = 0u32;
    let mut min_y = u32::MAX;
    let mut max_y = 0u32;
    let mut run_h = 0u32;
    let mut cx_acc = 0u32;
    let mut cy = 0u32;
    let mut bh = 0u32;
    let mut found = false;

    for y in 0..h {
        let row = &buf[y * w..(y + 1) * w];
        let mut x_min = u32::MAX;
        let mut x_max = 0u32;
        let mut run_w = 0u32;
        let mut line_cx = 0u32;

        for x in 0..w {
            if row[x] > thresh {
                x_min = x_min.min(x as u32);
                x_max = x_max.max(x as u32);
                run_w += 1;
            } else if run_w >= 0x25 && run_w < 0xA5 {
                best_w = best_w.max(x_max - x_min);
                line_cx = (x_min + x_max) >> 1;
            } else {
                x_min = u32::MAX;
                x_max = 0;
                run_w = 0;
                line_cx = 0;
            }
        }
        if line_cx == 0 {
            if run_h >= 0x1B && run_h < 0x7C {
                found = true;
                cy = (min_y + max_y) >> 1;
                bh = max_y - min_y;
            } else {
                found = false;
                cy = 0;
                min_y = u32::MAX;
                max_y = 0;
                run_h = 0;
            }
        } else {
            if run_h == 0 {
                cx_acc = line_cx;
            } else {
                cx_acc = (cx_acc + line_cx) >> 1;
            }
            min_y = min_y.min(y as u32);
            max_y = max_y.max(y as u32);
            run_h += 1;
        }
    }

    (
        found,
        ((cx_acc * 6400) / x_dpi) as u16,
        ((cy * 6400) / y_dpi) as u16,
        ((best_w * 6400) / x_dpi) as u16,
        ((bh * 6400) / y_dpi) as u16,
    )
}

/// TPU IR fiducial mark capture & alignment (`SYMBOL_865` + `864` + `863` + `862` + `861`).
fn tpu_ir_fiducial_align(
    usb: &mut V600Usb,
    ctx: &mut ScanContext,
    saved_fbf_pos: u16,
    saved_tpu_pos: u16,
) -> Result<(), String> {
    // 1. Setup 3200x2400 IR fiducial scan context (`SYMBOL_865`)
    usb.cmd_select_motor(0)?;
    let eep0 = usb.cmd_read_fbf_eeprom()?;
    ctx.eeprom_fbf_valid = eep0[0] == 1;
    ctx.eeprom_x_off = u16::from_le_bytes([eep0[2], eep0[3]]);

    let mut fid_ctx = ScanContext::default();
    fid_ctx.req_x_dpi = 3200;
    fid_ctx.req_y_dpi = 2400;
    fid_ctx.option = 3;
    fid_ctx.color_mode = 0x13;
    fid_ctx.req_depth = 8;
    fid_ctx.tpu_attached = true;
    fid_ctx.tpu_ir_mode6 = false;
    resolve_scan_tables(&mut fid_ctx);

    let fbf_start_3200 = CCD_MODE_GEOMETRY[1].fbf_start as u32; // 842
    let mut fid_start = fbf_start_3200 + 0x1FE3;
    if ctx.eeprom_fbf_valid {
        if (ctx.eeprom_x_off as i16) < 0 {
            fid_start = fid_start.saturating_sub((0x8000u32 - (ctx.eeprom_x_off as u32 & 0x7FFF)) >> 1);
        } else {
            fid_start += (ctx.eeprom_x_off as u32) >> 1;
        }
    }
    let fid_width = 0x2480u32; // 9344
    let mut fid_shift = build_shift_auto(1, fid_start, fid_width, fid_ctx.period_quantum, false);
    fid_ctx.line_period_us = fid_shift.ccd_period;

    // 2. Quick IR gain cal at 3200x2400 (`SYMBOL_864` -> `SYMBOL_869`)
    usb.cmd_set_afe([0x0080; 3], fid_ctx.gain_default, true)?;
    tpu_ir_gain_loop(usb, &fid_ctx)?;
    fid_shift.ccd_period = align_up((fid_shift.ccd_period * 400) / 0xEB, fid_ctx.period_quantum);

    // 3. Position TPU to 0x410 and FBF to 0x206
    move_tpu_to(usb, 0x0410, true, true)?;
    usb.cmd_select_motor(0)?;
    let (fbf_now, _) = usb.cmd_read_carriage_pos()?;
    if fbf_now > 0x0206 {
        slew_move(usb, fbf_now as u32 - 0x0206, true, true)?;
    }

    // 4. Capture 490 lines (484 + 2400/400) @ 3200x2400 (`SYMBOL_863`)
    let extra_lines = (2400 / 400) as u32; // 6
    let total_lines = 0x1E4 + extra_lines; // 490
    let (mnum, mden) = (fid_ctx.motor_num, fid_ctx.motor_den); // 3, 2
    let span = (fid_shift.end_pixel - fid_shift.start_pixel) as u32;
    let line_bytes = (span as usize) * 3;
    let total_bytes = (total_lines as usize) * line_bytes;

    let (n_blocks, blk_lines) = if total_lines * 0x6D80 <= 0x00D0_0000 {
        (1usize, total_lines as u16)
    } else {
        (2usize, (total_lines >> 1) as u16)
    };

    let req = HwScanRequest {
        scan_type: 3,
        ccd_mode_idx: 1,
        high_speed: false,
        shift: fid_shift,
        lines: total_lines,
        hw_bpp: 8,
        hw_x_scale: 100_000,
        motor_num: mnum,
        motor_den: mden,
        block_lines: blk_lines,
        y_offset: 0x20,
        color_mode: 0x13,
        threshold: 0x80,
        is_tpu: true,
        is_ir: true,
        is_fbf: false,
        disable_shading: true,
        gamma_mode: 3,
        gamma_codes: [10; 3],
        lamp1_pwm: 0,
        lamp2_pwm: 0,
        tpu_lamp_pwm: 0,
        sh_bit_split: 0,
        sh_rshifts: 0,
        white_min: [0; 3],
        dark_min: [0; 6],
        shading_packed: None,
        cur_y_offset_from_base: 0,
        target_y_step: 0,
        fast_mode: false,
        service_flag_2b: 0,
    };
    let _ = program_scan_hardware(usb, &req)?;
    usb.cmd_start_scan()?;
    let blk_data = (blk_lines as usize) * line_bytes;
    let mut raw = vec![0u8; total_bytes];
    for b in 0..n_blocks {
        let mut chunk = vec![0u8; blk_data + 8];
        usb.read_bulk_chunked(&mut chunk)?;
        let dst_off = b * (total_bytes / n_blocks);
        let copy_len = blk_data.min(total_bytes - dst_off);
        raw[dst_off..dst_off + copy_len].copy_from_slice(&chunk[..copy_len]);
    }
    usb.wait_ready()?;

    // Extract left and right 920-px Green windows
    let w = 0x398usize;
    let mut left_g = vec![0u8; (total_lines as usize) * w];
    let mut right_g = vec![0u8; (total_lines as usize) * w];
    for y in 0..total_lines as usize {
        let row = &raw[y * line_bytes..];
        for x in 0..w {
            left_g[y * w + x] = row[1 + x * 3];
            right_g[y * w + x] = row[1 + x * 3 + 0x616E];
        }
    }
    // 2-staggered vertical alignment of odd/even columns
    let shift_off = (extra_lines as usize) * w;
    let even_shift = (fid_shift.start_pixel & 1) != 0;
    for y in 0..0x1E4usize {
        for x in 0..w {
            let do_shift = if even_shift { (x & 1) == 0 } else { (x & 1) != 0 };
            if do_shift {
                left_g[y * w + x] = left_g[y * w + shift_off + x];
                right_g[y * w + x] = right_g[y * w + shift_off + x];
            }
        }
    }

    // 26-bin histogram on even columns of left_g
    let mut hist = [0u32; 26];
    for idx in (0..(0x1E4 * w)).step_by(2) {
        let bin = (left_g[idx] / 10).min(25) as usize;
        hist[bin] += 1;
    }
    let mut p1 = 0usize;
    let mut p1_cnt = 0u32;
    for b in 0..26 {
        if hist[b] >= p1_cnt {
            p1_cnt = hist[b];
            p1 = b;
        }
    }
    let mut p2 = p1;
    if p1 < 22 {
        let mut p2_cnt = 0u32;
        for b in (p1 + 3)..26 {
            if hist[b] >= p2_cnt {
                p2_cnt = hist[b];
                p2 = b;
            }
        }
    }
    let thresh = (((p1 + p2) * 5) & 0xFF) as u8;

    let (_fl, ir_lx, ir_ly, _, _) = detect_fiducial_blob(&left_g, thresh, 3200, 2400);
    let (_fr, ir_rx, ir_ry, _, _) = detect_fiducial_blob(&right_g, thresh, 3200, 2400);

    // Read visible fiducial marks via 1E 87 01
    let vis_rec = usb.cmd_read_tpu_fiducial()?;
    let vis_lx = u16::from_le_bytes([vis_rec[2], vis_rec[3]]);
    let vis_ly = u16::from_le_bytes([vis_rec[4], vis_rec[5]]);
    let vis_rx = u16::from_le_bytes([vis_rec[10], vis_rec[11]]);
    let vis_ry = u16::from_le_bytes([vis_rec[12], vis_rec[13]]);

    // Return carriages to saved positions
    let (fbf_after, _) = usb.cmd_read_carriage_pos()?;
    if saved_fbf_pos > fbf_after {
        slew_move(usb, (saved_fbf_pos - fbf_after) as u32, false, true)?;
    }
    move_tpu_to(usb, saved_tpu_pos as u32, false, true)?;

    // Compute IR alignment parameters (`SYMBOL_861`)
    let _ = usb.cmd_read_tpu_fiducial()?;
    let (mut vlx, vly, mut vrx, vry, mut ilx, ily, mut irx, iry);
    let ir_valid = ir_rx < 0x064F && ir_lx > 0x00E1 && ir_ry <= 0x0423 && ir_ly > 0x00E1;
    let vis_valid = vis_rx < 0x064F && vis_lx > 0x00E1 && vis_ry <= 0x0423 && vis_ly > 0x00E1;

    if vis_valid {
        vlx = vis_lx as u32;
        vly = vis_ly as i32;
        vrx = vis_rx as u32;
        vry = vis_ry as i32;
        if ir_valid {
            ilx = ir_lx as u32;
            ily = ir_ly as i32;
            irx = ir_rx as u32;
            iry = ir_ry as i32;
        } else {
            ilx = vis_lx.wrapping_sub(0x3B) as u32;
            irx = vis_rx.wrapping_add(0x3B) as u32;
            ily = vis_ly as i32;
            iry = vis_ry as i32;
        }
    } else {
        vlx = 0x398;
        vrx = 0x398;
        vly = 0x1E4;
        vry = 0x1E4;
        ilx = 0x35D;
        irx = 0x3D3;
        ily = 0x1E4;
        iry = 0x1E4;
    }

    let eep = usb.cmd_read_fbf_eeprom()?;
    ctx.eeprom_fbf_valid = eep[0] == 1;
    ctx.eeprom_x_off = u16::from_le_bytes([eep[2], eep[3]]);

    if ctx.eeprom_fbf_valid {
        if (ctx.eeprom_x_off as i16) < 0 {
            let mag = 0x8000u32 - (ctx.eeprom_x_off as u32 & 0x7FFF);
            vlx = vlx.wrapping_sub(mag);
            vrx = vrx.wrapping_sub(mag);
            ilx = ilx.wrapping_sub(mag);
            irx = irx.wrapping_sub(mag);
        } else {
            let mag = ctx.eeprom_x_off as u32;
            vlx += mag;
            vrx += mag;
            ilx += mag;
            irx += mag;
        }
    }

    // `SYMBOL_651` @ 0x1abdb: `SYMBOL_861` (IR X/Y offset & zoom alignment) runs ONLY for `is_ir` (`option == 3`),
    // NOT for `option == 4` (TPU Area 2 Visible).
    if !ctx.is_ir {
        return Ok(());
    }

    let vis_span = (vrx + 0x40F0) - vlx;
    let ir_span = (irx + 0x40F0) - ilx;
    let ratio = (ir_span * 100_000) / vis_span;

    let geom = ctx.geom();
    let hw_dpi = ctx.hw_x_dpi;
    let base_ref = (hw_dpi * 0x1FE3) / 3200 + geom.fbf_start as u32;
    let mut vis_x_ref = (vlx * hw_dpi) / 6400 + base_ref;
    let mut ir_x_ref = (ilx * hw_dpi) / 6400 + base_ref;
    let mut scan_x_pos = (ctx.x_offset * hw_dpi) / ctx.req_x_dpi + geom.tpu_start as u32;

    if ctx.eeprom_fbf_valid {
        let corr = if (ctx.eeprom_x_off as i16) < 0 {
            let mag = 0x8000u32 - (ctx.eeprom_x_off as u32 & 0x7FFF);
            (((mag * hw_dpi) >> 8) & 0xFF) * 0x0A47 >> 16
        } else {
            (((ctx.eeprom_x_off as u32 * hw_dpi) >> 8) & 0xFF) * 0x0A47 >> 16
        };
        if (ctx.eeprom_x_off as i16) < 0 {
            vis_x_ref += corr;
            ir_x_ref += corr;
            scan_x_pos += corr;
        } else {
            vis_x_ref = vis_x_ref.wrapping_sub(corr);
            ir_x_ref = ir_x_ref.wrapping_sub(corr);
            scan_x_pos = scan_x_pos.wrapping_sub(corr);
        }
    }

    let mapped_delta: i32 = if scan_x_pos < vis_x_ref {
        -((((vis_x_ref - scan_x_pos) * ratio) / 100_000) as i32)
    } else {
        (((scan_x_pos - vis_x_ref) * ratio) / 100_000) as i32
    };
    let mut mapped_pos = (ir_x_ref as i32 + mapped_delta) as u32;

    if ctx.eeprom_fbf_valid {
        let corr = if (ctx.eeprom_x_off as i16) < 0 {
            let mag = 0x8000u32 - (ctx.eeprom_x_off as u32 & 0x7FFF);
            (((mag * hw_dpi) >> 8) & 0xFF) * 0x0A47 >> 16
        } else {
            (((ctx.eeprom_x_off as u32 * hw_dpi) >> 8) & 0xFF) * 0x0A47 >> 16
        };
        if (ctx.eeprom_x_off as i16) < 0 {
            mapped_pos = mapped_pos.wrapping_sub(corr);
        } else {
            mapped_pos = mapped_pos.wrapping_add(corr);
        }
    }

    let tpu_start = geom.tpu_start as u32;
    ctx.x_offset = 0;
    ctx.alt_x_offset_delta = mapped_pos as i32 - tpu_start as i32;

    let dy_r = iry - vry;
    let dy_l = ily - vly;
    ctx.ir_y_offset = ((dy_r / 4) + (dy_l / 4)) / 2;
    ctx.ir_x_zoom = (vis_span * 100_000) / ir_span;
    ctx.alt_x_width = (ratio * ctx.x_width) / 100_000 + 4;

    Ok(())
}

/// TPU pre-scan positioning, edge detect, lamp check, and fiducial alignment (`SYMBOL_651`).
pub fn tpu_prescan(usb: &mut V600Usb, ctx: &mut ScanContext) -> Result<(), String> {
    if ctx.option < 3 {
        // TPU Visible (option == 1)
        move_fbf_to_tpu_park(usb, true)?;
        let (_, tpu_pos) = usb.cmd_read_carriage_pos()?;
        if tpu_pos == 0x02C8 {
            move_tpu_to(usb, 0, true, true)?;
        }
        let home_off = tpu_edge_detect(usb, ctx.option)?;
        usb.cmd_write_tpu_home(home_off as u32)?;
        tpu_lamp_check(usb)?;
    } else {
        // TPU IR (option == 3) or TPU Visible with fiducial capture (option == 4)
        let (fbf_pos, _) = usb.cmd_read_carriage_pos()?;
        if fbf_pos != 0 {
            usb.cmd_select_motor(0)?;
            usb.cmd_home_fbf()?;
        }
        if ctx.is_ir {
            move_tpu_to(usb, 0x0410, false, true)?;
            usb.cmd_lamp(0x06)?;
        } else {
            move_tpu_to(usb, 0, true, true)?;
        }
        move_fbf_to_tpu_park(usb, true)?;
        let _ = tpu_edge_detect(usb, ctx.option)?;
        let (saved_fbf, saved_tpu) = usb.cmd_read_carriage_pos()?;
        if ctx.option != 3 {
            tpu_lamp_check(usb)?;
        }
        tpu_ir_fiducial_align(usb, ctx, saved_fbf, saved_tpu)?;
    }
    usb.cmd_select_motor(3)?;
    Ok(())
}

// ============================================================================
// TPU Visible (Positive & Negative) Calibration (`SYMBOL_858`)
// ============================================================================

/// TPU Positive shutter search (`SYMBOL_851`).
fn tpu_pos_shutter_search(usb: &mut V600Usb, ctx: &mut ScanContext, ch_mask: u8) -> Result<(), String> {
    let geom = ctx.geom();
    let width = (geom.tpu_width & !0x0F) as u32;
    let start = geom.tpu_start as u32;
    let line_bytes = (width as usize) * 3;
    let total_bytes = line_bytes * 4;

    let mut shift = build_shift_auto(ctx.ccd_mode_idx, start, width, ctx.period_quantum, false);
    let mut pwm = if ctx.ccd_mode_idx < 3 { 4000u32 } else { 1500u32 };
    if pwm > shift.ccd_period {
        pwm = shift.ccd_period;
    }
    ctx.tpu_lamp_pwm = pwm;

    let req = HwScanRequest::for_cal(ctx, 0x1E, shift, 4, 8, ctx.motor_num, ctx.motor_den, 0);
    let cfg_1e41 = program_scan_hardware(usb, &req)?;

    let mut sat_lo = 0u8;
    let mut sat_hi = 0u8;
    for _iter in 0..10 {
        usb.wait_ready()?;
        let tf = shift.to_ccd_time_fields();
        let tg = compile_tg_table(tf, false);
        usb.cmd_set_ccd_time(tf, &tg)?;
        usb.cmd_set_lamp_pwm(0, 0, ctx.tpu_lamp_pwm, 0, false, 0)?;
        usb.cmd_set_scan_cfg(&cfg_1e41)?;
        let raw = capture_cal_scan(usb, total_bytes)?;

        // Average peak across 4 lines (mirrors SYMBOL_851)
        let mut peak_sum = [0u32; 3];
        for l in 0..4 {
            let planar = deinterleave_8(&raw[l * line_bytes..(l + 1) * line_bytes], width as usize);
            for c in 0..3 {
                if (ch_mask & (1 << c)) != 0 {
                    peak_sum[c] += planar[c].iter().copied().max().unwrap_or(0) as u32;
                }
            }
        }
        let c = if (ch_mask & 1) != 0 {
            0
        } else if (ch_mask & 2) != 0 {
            1
        } else {
            2
        };
        let meas = (peak_sum[c] >> 2).max(1);
        let st = shutter_step(&mut ctx.tpu_lamp_pwm, meas, 0, ctx.tpu_exp_max, 222, 226, 234);

        // Update shift period if pwm exceeds min_line_period (`SYMBOL_474`)
        if ctx.tpu_lamp_pwm > shift.min_line_period {
            shift.ccd_period = align_up(ctx.tpu_lamp_pwm, ctx.period_quantum);
            shift.lamp_on_max = shift.ccd_period.saturating_sub(200);
        } else {
            shift.lamp_on_max = shift.ccd_period.saturating_sub(200);
        }

        match st {
            LoopStatus::Converged => break,
            LoopStatus::SaturatedLow => {
                sat_lo += 1;
                sat_hi = 0;
                if sat_lo >= 3 {
                    break;
                }
            }
            LoopStatus::SaturatedHigh => {
                sat_hi += 1;
                sat_lo = 0;
                if sat_hi >= 3 {
                    break;
                }
            }
            LoopStatus::Adjusting => {
                sat_lo = 0;
                sat_hi = 0;
            }
        }
    }
    Ok(())
}

/// TPU Positive gain search (`SYMBOL_850`).
fn tpu_pos_gain_search(
    usb: &mut V600Usb,
    ctx: &ScanContext,
    ch_mask: u8,
) -> Result<(bool, u8, u8), String> {
    let geom = ctx.geom();
    let width = (geom.tpu_width & !0x0F) as u32;
    let start = geom.tpu_start as u32;
    let line_bytes = (width as usize) * 3;
    let total_bytes = line_bytes * 4;

    let mut shift = build_shift_fast_dump(
        ctx.ccd_mode_idx,
        start,
        width,
        ctx.line_period_us,
        ctx.period_quantum,
        false,
    );
    if ctx.tpu_lamp_pwm > shift.min_line_period {
        shift.ccd_period = align_up(ctx.tpu_lamp_pwm, ctx.period_quantum);
    }
    let req = HwScanRequest::for_cal(ctx, 0x1E, shift, 4, 8, ctx.motor_num, ctx.motor_den, 0);
    let cfg_1e41 = program_scan_hardware(usb, &req)?;

    let mut gains = usb.afe_gains;
    let mut sat_lo = [0u8; 3];
    let mut sat_hi = [0u8; 3];
    let mut st = [LoopStatus::Converged; 3];
    let mut converged = false;

    for _iter in 0..11 {
        usb.wait_ready()?;
        usb.cmd_set_afe(usb.afe_offsets, gains, false)?;
        usb.cmd_set_scan_cfg(&cfg_1e41)?;
        let raw = capture_cal_scan(usb, total_bytes)?;

        let mut peak_sum = [0u32; 3];
        for l in 0..4 {
            let planar = deinterleave_8(&raw[l * line_bytes..(l + 1) * line_bytes], width as usize);
            for c in 0..3 {
                if (ch_mask & (1 << c)) != 0 {
                    peak_sum[c] += planar[c].iter().copied().max().unwrap_or(0) as u32;
                }
            }
        }
        for c in 0..3 {
            if (ch_mask & (1 << c)) != 0 {
                let meas = (peak_sum[c] >> 2).max(1) as u8;
                st[c] = afe_gain_step(&mut gains[c], meas, 220, 224, 234, 0, 63);
                match st[c] {
                    LoopStatus::SaturatedLow => {
                        sat_lo[c] += 1;
                        sat_hi[c] = 0;
                    }
                    LoopStatus::SaturatedHigh => {
                        sat_hi[c] += 1;
                        sat_lo[c] = 0;
                    }
                    _ => {
                        sat_lo[c] = 0;
                        sat_hi[c] = 0;
                    }
                }
            } else {
                st[c] = LoopStatus::Converged;
            }
        }
        usb.afe_gains = gains;

        if st == [LoopStatus::Converged; 3] {
            converged = true;
            break;
        }
        let any_adj = st.iter().any(|&s| s == LoopStatus::Adjusting);
        if !any_adj {
            if (st.iter().any(|&s| s == LoopStatus::SaturatedLow) && sat_lo.iter().any(|&c| c >= 3))
                || (st.iter().any(|&s| s == LoopStatus::SaturatedHigh) && sat_hi.iter().any(|&c| c >= 3))
            {
                converged = true;
                break;
            }
        }
    }

    let mut over_exp = 0u8;
    let mut under_exp = 0u8;
    for c in 0..3 {
        if (ch_mask & (1 << c)) != 0 {
            if st[c] == LoopStatus::SaturatedLow || gains[c] <= ctx.gain_min[c] {
                over_exp |= 1 << c;
            }
            if st[c] == LoopStatus::SaturatedHigh || gains[c] > ctx.gain_max[c] {
                under_exp |= 1 << c;
            }
        }
    }
    Ok((converged && over_exp == 0 && under_exp == 0, over_exp, under_exp))
}

/// TPU Negative single-channel shutter search (`SYMBOL_852`).
fn tpu_neg_shutter_search(usb: &mut V600Usb, ctx: &mut ScanContext, ch: usize) -> Result<(), String> {
    let geom = ctx.geom();
    let width = (geom.tpu_width & !0x0F) as u32;
    let start = geom.tpu_start as u32;
    let line_bytes = (width as usize) * 3;
    let total_bytes = line_bytes * 4;

    let mut shift = build_shift_auto(ctx.ccd_mode_idx, start, width, ctx.period_quantum, false);
    let mut shutter = if ctx.ccd_mode_idx < 3 { 4000u32 } else { 1500u32 };
    if shutter > shift.ccd_period {
        shutter = shift.ccd_period;
    }
    ctx.tpu_lamp_pwm = shutter;
    ctx.tpu_neg_shutters[ch] = shutter;

    let req = HwScanRequest::for_cal(ctx, 0x1D, shift, 4, 8, ctx.motor_num, ctx.motor_den, 0);
    let cfg_1e41 = program_scan_hardware(usb, &req)?;

    let mut sat_lo = 0u8;
    let mut sat_hi = 0u8;
    for _iter in 0..10 {
        usb.wait_ready()?;
        let tf = shift.to_ccd_time_fields();
        let tg = compile_tg_table(tf, false);
        usb.cmd_set_ccd_time(tf, &tg)?;
        usb.cmd_set_lamp_pwm(0, 0, ctx.tpu_lamp_pwm, 0, false, 0)?;
        usb.cmd_set_scan_cfg(&cfg_1e41)?;
        let raw = capture_cal_scan(usb, total_bytes)?;

        let mut peak_sum = 0u32;
        for l in 0..4 {
            let planar = deinterleave_8(&raw[l * line_bytes..(l + 1) * line_bytes], width as usize);
            peak_sum += planar[ch].iter().copied().max().unwrap_or(0) as u32;
        }
        let meas = (peak_sum >> 2).max(1);
        let st = shutter_step(&mut shutter, meas, 0, ctx.tpu_exp_max, 222, 226, 234);
        ctx.tpu_neg_shutters[ch] = shutter;
        ctx.tpu_lamp_pwm = shutter;

        if shutter > shift.min_line_period {
            shift.ccd_period = align_up(shutter, ctx.period_quantum);
            shift.lamp_on_max = shift.ccd_period.saturating_sub(200);
        } else {
            shift.lamp_on_max = shift.ccd_period.saturating_sub(200);
        }

        match st {
            LoopStatus::Converged => break,
            LoopStatus::SaturatedLow => {
                sat_lo += 1;
                sat_hi = 0;
                if sat_lo >= 3 {
                    break;
                }
            }
            LoopStatus::SaturatedHigh => {
                sat_hi += 1;
                sat_lo = 0;
                if sat_hi >= 3 {
                    break;
                }
            }
            LoopStatus::Adjusting => {
                sat_lo = 0;
                sat_hi = 0;
            }
        }
    }
    Ok(())
}

/// Highest gain index whose `AFE_GAIN_LUT_X1000[idx] <= target` (`SYMBOL_855`).
fn highest_gain_le(target: u16) -> (u8, u16) {
    let mut idx = 0u8;
    for i in 0..64 {
        if AFE_GAIN_LUT_X1000[i] > target {
            if i == 0 {
                return (0, AFE_GAIN_LUT_X1000[0]);
            }
            return ((i - 1) as u8, AFE_GAIN_LUT_X1000[i - 1]);
        }
        idx = i as u8;
    }
    (idx, AFE_GAIN_LUT_X1000[idx as usize])
}

/// Complete TPU Visible calibration (`SYMBOL_858`).
pub fn calibrate_tpu_visible(usb: &mut V600Usb, ctx: &mut ScanContext) -> Result<(), String> {
    usb.cmd_set_afe([0x0080; 3], ctx.gain_default, true)?;
    ctx.tpu_neg_div_rgb = [1000, 1000, 1000];

    if ctx.film_type == 1 {
        // TPU Negative Film (orange-mask compensation)
        for ch in 0..3 {
            tpu_neg_shutter_search(usb, ctx, ch)?;
            ctx.tpu_neg_saved_gains[ch] = usb.afe_gains[ch];
        }

        // Equalize channel balance (`SYMBOL_855`)
        let sr = ctx.tpu_neg_shutters[0].max(1);
        let sg = ctx.tpu_neg_shutters[1];
        let sb = ctx.tpu_neg_shutters[2];
        let g_g0 = AFE_GAIN_LUT_X1000[usb.afe_gains[1].min(63) as usize] as u32;
        let g_b0 = AFE_GAIN_LUT_X1000[usb.afe_gains[2].min(63) as usize] as u32;

        let target_g = ((((sg * 1000) / sr) * 2 * g_g0) / 1000) as u16;
        let (idx_g, val_g) = highest_gain_le(target_g);
        let target_b = ((((sb * 1000) / sr) * 3 * g_b0) / 1000) as u16;
        let (idx_b, val_b) = highest_gain_le(target_b);

        usb.afe_gains[1] = idx_g;
        usb.afe_gains[2] = idx_b;
        ctx.tpu_neg_div_rgb = [
            1000,
            (target_g as u32 * 1000) / (val_g as u32),
            (target_b as u32 * 1000) / (val_b as u32),
        ];
        // Save equalized gains to restore for dark shading & main scan
        let eq_gains = usb.afe_gains;

        // `SYMBOL_877`: update main_shift.ccd_period if shutter_r > main_shift.ccd_period
        if ctx.main_shift.ccd_period < ctx.tpu_neg_shutters[0] {
            ctx.main_shift.ccd_period = align_up(ctx.tpu_neg_shutters[0], ctx.period_quantum);
        }

        // Run TPU SAR offset with expanded negative shift and pre-equalization gains (`SYMBOL_849`)
        let geom = ctx.geom();
        let ob_w: u32 = if geom.ob_width < 16 {
            16
        } else {
            (geom.ob_width & !0x0F) as u32
        };
        let mut ob_shift =
            build_shift_auto(ctx.ccd_mode_idx, geom.ob_start as u32, ob_w, ctx.period_quantum, false);
        ctx.tpu_lamp_pwm = expand_negative_shift(
            ctx.ccd_mode_idx,
            ctx.period_quantum,
            ctx.tpu_neg_shutters,
            &mut ob_shift,
        );
        sar_offset_cal(usb, ctx, 7, true, Some(ob_shift))?;
        // Keep equalized gains remembered for dark shading & main scan
        // Store equalized gains in `usb.afe_gains` (and keep pre-eq in `ctx.tpu_neg_saved_gains`)
        usb.afe_gains = eq_gains;
    } else {
        // TPU Positive Film
        tpu_pos_shutter_search(usb, ctx, 1)?;
        let (ok, mut over, mut under) = tpu_pos_gain_search(usb, ctx, 6)?;
        if !ok && (over != 0 || under != 0) {
            for _ in 0..5 {
                let pick = |mask: u8| -> Option<usize> {
                    if (mask & 2) != 0 {
                        Some(1)
                    } else if (mask & 1) != 0 {
                        Some(0)
                    } else if (mask & 4) != 0 {
                        Some(2)
                    } else {
                        None
                    }
                };
                if over != 0 {
                    if let Some(c) = pick(over) {
                        let g = AFE_GAIN_LUT_X1000[usb.afe_gains[c].min(63) as usize] as u32;
                        ctx.tpu_lamp_pwm = align_up((g * ctx.tpu_lamp_pwm) / 0x05C0, ctx.period_quantum);
                    }
                } else if under != 0 {
                    if let Some(c) = pick(under) {
                        let g = AFE_GAIN_LUT_X1000[usb.afe_gains[c].min(63) as usize] as u32;
                        let gmax = AFE_GAIN_LUT_X1000[ctx.gain_max[c].min(63) as usize] as u32;
                        ctx.tpu_lamp_pwm = ((g * ctx.tpu_lamp_pwm) / gmax).min(ctx.tpu_exp_max);
                        if ctx.tpu_lamp_pwm > ctx.line_period_us {
                            ctx.line_period_us = align_up(ctx.tpu_lamp_pwm, ctx.period_quantum);
                            ctx.main_shift = build_shift_fast_dump(
                                ctx.ccd_mode_idx,
                                ctx.hw_start_px,
                                ctx.hw_ccd_px,
                                ctx.line_period_us,
                                ctx.period_quantum,
                                false,
                            );
                        }
                    }
                }
                let (ok2, o2, u2) = tpu_pos_gain_search(usb, ctx, 7)?;
                over = o2;
                under = u2;
                if ok2 || (over == 0 && under == 0) {
                    break;
                }
            }
        }
        // `SYMBOL_877`: sync line_period_us & rebuild main_shift
        if ctx.tpu_lamp_pwm != ctx.line_period_us {
            if ctx.tpu_lamp_pwm < ctx.main_shift.min_line_period {
                ctx.line_period_us = ctx.main_shift.min_line_period;
            } else {
                ctx.line_period_us = align_up(ctx.tpu_lamp_pwm, ctx.period_quantum);
            }
            ctx.main_shift = build_shift_fast_dump(
                ctx.ccd_mode_idx,
                ctx.hw_start_px,
                ctx.hw_ccd_px,
                ctx.line_period_us,
                ctx.period_quantum,
                false,
            );
        }
        sar_offset_cal(usb, ctx, 7, true, None)?;
    }

    Ok(())
}

// ============================================================================
// TPU IR / Digital ICE Calibration (`SYMBOL_670`)
// ============================================================================

fn tpu_ir_gain_loop(usb: &mut V600Usb, ctx: &ScanContext) -> Result<(), String> {
    let geom = ctx.geom();
    let width = (geom.tpu_width & !0x0F) as u32;
    let start = geom.tpu_start as u32;
    let line_bytes = (width as usize) * 3;
    let total_bytes = line_bytes * 4;

    let shift = build_shift_fast_dump(
        ctx.ccd_mode_idx,
        start,
        width,
        ctx.line_period_us,
        ctx.period_quantum,
        false,
    );
    let req = HwScanRequest::for_cal(ctx, 0x29, shift, 4, 8, ctx.motor_num, ctx.motor_den, 0);
    let cfg_1e41 = program_scan_hardware(usb, &req)?;

    let mut gains = usb.afe_gains;
    let mut sat_lo = [0u8; 3];
    let mut sat_hi = [0u8; 3];
    let mut st = [LoopStatus::Adjusting; 3];

    for _iter in 0..10 {
        usb.wait_ready()?;
        usb.cmd_set_afe(usb.afe_offsets, gains, false)?;
        usb.cmd_set_scan_cfg(&cfg_1e41)?;
        let raw = capture_cal_scan(usb, total_bytes)?;

        let mut sum = vec![0u32; line_bytes];
        for l in 0..4 {
            let row = &raw[l * line_bytes..(l + 1) * line_bytes];
            for i in 0..line_bytes {
                sum[i] += row[i] as u32;
            }
        }
        let avg: Vec<u8> = sum.iter().map(|&v| (v / 4) as u8).collect();
        let planar = deinterleave_8(&avg, width as usize);

        for c in 0..3 {
            let peak = planar[c].iter().copied().max().unwrap_or(1).max(1);
            st[c] = afe_gain_step(&mut gains[c], peak, 220, 224, 234, 0, ctx.gain_max[c]);
            match st[c] {
                LoopStatus::SaturatedLow => {
                    sat_lo[c] += 1;
                    sat_hi[c] = 0;
                }
                LoopStatus::SaturatedHigh => {
                    sat_hi[c] += 1;
                    sat_lo[c] = 0;
                }
                _ => {
                    sat_lo[c] = 0;
                    sat_hi[c] = 0;
                }
            }
        }
        usb.afe_gains = gains;

        if st == [LoopStatus::Converged; 3] {
            break;
        }
        let any_adj = st.iter().any(|&s| s == LoopStatus::Adjusting);
        if !any_adj {
            if (st.iter().any(|&s| s == LoopStatus::SaturatedLow) && sat_lo.iter().any(|&c| c >= 3))
                || (st.iter().any(|&s| s == LoopStatus::SaturatedHigh) && sat_hi.iter().any(|&c| c >= 3))
            {
                break;
            }
        }
    }
    Ok(())
}

pub fn calibrate_tpu_ir(usb: &mut V600Usb, ctx: &mut ScanContext) -> Result<(), String> {
    usb.cmd_set_afe([0x0080; 3], [0; 3], true)?;
    tpu_ir_gain_loop(usb, ctx)?;
    sar_offset_cal(usb, ctx, 7, false, None)?;
    Ok(())
}

// ============================================================================
// Dark & White Shading Calibration & Dynamic RAM Packing
// ============================================================================

/// Phase-aware 49-tap outlier-rejecting moving average (`SYMBOL_463`).
fn filter_dark_shading_49tap(dark_buf: &mut [u16], width: usize, ccd_mode_idx: u8) {
    let stride: usize = match ccd_mode_idx {
        0 => 4,
        1 => 2,
        _ => 1,
    };
    let orig = dark_buf.to_vec();
    for c in 0..3 {
        let mut prev_avg = [0x0600u32; 4];
        for i in 0..width {
            let phase = i % stride;
            let limit = prev_avg[phase] + 0x3200;
            let mut sum = 0u64;
            let mut cnt = 0u64;
            let start = i.saturating_sub(25 * stride);
            // Align start to same phase as i
            let rem = (i - start) % stride;
            let first = start + rem;
            let end = (i + 24 * stride).min(width.saturating_sub(1));
            let mut j = first;
            while j <= end {
                let v = orig[j * 3 + c] as u32;
                if v < limit {
                    sum += v as u64;
                    cnt += 1;
                }
                j += stride;
            }
            if cnt > 0 {
                let mean = (sum / cnt) as u32;
                dark_buf[i * 3 + c] = mean as u16;
                prev_avg[phase] = mean;
            }
        }
    }
}

/// Apply gamma exposure scaling for TPU Positive (`SYMBOL_468`).
pub fn apply_tpu_pos_gamma_scaling(ctx: &mut ScanContext) {
    if ctx.gamma_exposure_scaled {
        return;
    }
    ctx.gamma_exposure_scaled = true;
    let min_g = ctx.gamma_codes[0]
        .min(ctx.gamma_codes[1])
        .min(ctx.gamma_codes[2]);
    if min_g == 10 {
        ctx.gamma_codes = [10, 10, 10];
        return;
    }
    if ctx.main_shift.ccd_period == ctx.tpu_lamp_pwm {
        ctx.tpu_lamp_pwm = (ctx.main_shift.ccd_period * min_g as u32) / 10;
        ctx.main_shift.ccd_period = align_up(ctx.tpu_lamp_pwm, ctx.period_quantum);
    } else {
        ctx.tpu_lamp_pwm = (ctx.tpu_lamp_pwm * min_g as u32) / 10;
        if ctx.tpu_lamp_pwm >= ctx.main_shift.ccd_period {
            ctx.main_shift.ccd_period = align_up(ctx.tpu_lamp_pwm, ctx.period_quantum);
        }
    }
    ctx.gamma_codes = [min_g; 3];
}

/// Complete shading pipeline (`SYMBOL_812` FBF / `SYMBOL_880` TPU / `SYMBOL_676` IR).
pub fn run_shading(usb: &mut V600Usb, ctx: &mut ScanContext) -> Result<(), String> {
    let is_tpu_neg = ctx.is_tpu && !ctx.is_ir && ctx.film_type == 1;
    let saved_eq_gains = usb.afe_gains;

    // -------------------------------------------------------------------------
    // Step 1 — Optical Black Dark Pedestal (`SYMBOL_461` / `857` / `669`)
    // -------------------------------------------------------------------------
    let geom = ctx.geom();
    let ob_start = geom.ob_start as u32;
    let ob_w: u32 = if geom.ob_width < 16 {
        16
    } else {
        (geom.ob_width & !0x0F) as u32
    };
    let ob_lines: u32 = if ctx.is_fbf { 4 } else { 8 };
    let ob_line_bytes = (ob_w as usize) * 6;

    let ob_shift = if is_tpu_neg {
        let mut sh = build_shift_auto(ctx.ccd_mode_idx, ob_start, ob_w, ctx.period_quantum, false);
        ctx.tpu_lamp_pwm = expand_negative_shift(
            ctx.ccd_mode_idx,
            ctx.period_quantum,
            ctx.tpu_neg_shutters,
            &mut sh,
        );
        usb.afe_gains = ctx.tpu_neg_saved_gains;
        sh
    } else if ctx.is_tpu && !ctx.is_ir {
        build_shift_fast_dump(
            ctx.ccd_mode_idx,
            ob_start,
            ob_w,
            ctx.line_period_us,
            ctx.period_quantum,
            false,
        )
    } else if ctx.ccd_mode_idx < 2 {
        build_shift_fast_dump(
            ctx.ccd_mode_idx,
            ob_start,
            ob_w,
            ctx.line_period_us,
            ctx.period_quantum,
            ctx.high_speed(),
        )
    } else {
        build_shift_simple(ob_start, ob_w, ctx.line_period_us, ctx.high_speed())
    };

    if ctx.is_tpu && !ctx.is_ir {
        usb.cmd_lamp(0x03)?; // TPU lamp OFF
    }
    let ob_scan_type = if ctx.is_ir {
        0x2C
    } else if ctx.is_tpu {
        0x1A
    } else {
        0x15
    };
    let ob_req = HwScanRequest::for_cal(
        ctx,
        ob_scan_type,
        ob_shift,
        ob_lines,
        16,
        ctx.motor_num,
        ctx.motor_den,
        0,
    );
    let _ = program_scan_hardware(usb, &ob_req)?;
    let ob_raw = capture_cal_scan(usb, ob_line_bytes * (ob_lines as usize))?;
    if ctx.is_tpu && !ctx.is_ir {
        usb.cmd_lamp(0x02)?; // TPU lamp ON
    }

    let dual_tap = if ctx.is_tpu && !ctx.is_ir {
        ctx.ccd_mode_idx == 1
    } else {
        ctx.ccd_mode_idx < 2
    };
    if dual_tap {
        let mut even_sum = [0u64; 3];
        let mut odd_sum = [0u64; 3];
        for l in 0..ob_lines as usize {
            let planar = deinterleave_16(&ob_raw[l * ob_line_bytes..(l + 1) * ob_line_bytes], ob_w as usize);
            for c in 0..3 {
                for x in (0..ob_w as usize).step_by(2) {
                    even_sum[c] += planar[c][x] as u64;
                    odd_sum[c] += planar[c][x + 1] as u64;
                }
            }
        }
        let denom = ((ob_w as u64) >> 1) * (ob_lines as u64);
        let ref_start = if ctx.is_tpu && !ctx.is_ir {
            ctx.main_shift.start_pixel as u32
        } else {
            ctx.hw_start_px
        };
        let swap = ((ob_start ^ ref_start) & 1) != 0;
        for c in 0..3 {
            let e = (even_sum[c] / denom) as u16;
            let o = (odd_sum[c] / denom) as u16;
            if swap {
                ctx.dark_min[c * 2] = o;
                ctx.dark_min[c * 2 + 1] = e;
            } else {
                ctx.dark_min[c * 2] = e;
                ctx.dark_min[c * 2 + 1] = o;
            }
        }
    } else {
        let mut sum = [0u64; 3];
        for l in 0..ob_lines as usize {
            let planar = deinterleave_16(&ob_raw[l * ob_line_bytes..(l + 1) * ob_line_bytes], ob_w as usize);
            for c in 0..3 {
                sum[c] += planar[c].iter().map(|&v| v as u64).sum::<u64>();
            }
        }
        let denom = (ob_w as u64) * (ob_lines as u64);
        for c in 0..3 {
            let v = (sum[c] / denom) as u16;
            ctx.dark_min[c * 2] = v;
            ctx.dark_min[c * 2 + 1] = v;
        }
    }

    // -------------------------------------------------------------------------
    // Step 2 — 32-Line White Shading Capture (`SYMBOL_814` / `881` / `677`)
    // -------------------------------------------------------------------------
    let n_samples = (ctx.hw_ccd_px as usize) * 3;
    let line_bytes = n_samples * 2;
    let white_scan_type = if ctx.is_ir {
        0x2D
    } else if ctx.is_tpu {
        0x1B
    } else {
        0x16
    };
    let white_shift = if is_tpu_neg {
        let mut sh = build_shift_auto(
            ctx.ccd_mode_idx,
            ctx.hw_start_px,
            ctx.hw_ccd_px,
            ctx.period_quantum,
            false,
        );
        ctx.tpu_lamp_pwm = expand_negative_shift(
            ctx.ccd_mode_idx,
            ctx.period_quantum,
            ctx.tpu_neg_shutters,
            &mut sh,
        );
        usb.afe_gains = ctx.tpu_neg_saved_gains;
        sh
    } else if ctx.is_tpu && !ctx.is_ir {
        build_shift_fast_dump(
            ctx.ccd_mode_idx,
            ctx.hw_start_px,
            ctx.hw_ccd_px,
            ctx.line_period_us,
            ctx.period_quantum,
            false,
        )
    } else {
        ctx.main_shift
    };

    let (mnum_3200, mden_3200) = motor_ratio_for_dpi(3200); // 2, 1
    let white_req = HwScanRequest::for_cal(
        ctx,
        white_scan_type,
        white_shift,
        32,
        16,
        mnum_3200,
        mden_3200,
        4,
    );
    let _ = program_scan_hardware(usb, &white_req)?;
    let white_raw = capture_cal_scan(usb, 32 * line_bytes)?;

    // Peak of 4 blocks of 8 lines
    let mut white_buf = vec![0u16; n_samples];
    let mut blk_sum = vec![0u32; n_samples];
    for blk in 0..4 {
        blk_sum.fill(0);
        for l in 0..8 {
            let row = &white_raw[(blk * 8 + l) * line_bytes..(blk * 8 + l + 1) * line_bytes];
            for i in 0..n_samples {
                blk_sum[i] += u16::from_le_bytes([row[i * 2], row[i * 2 + 1]]) as u32;
            }
        }
        for i in 0..n_samples {
            let avg = (blk_sum[i] / 8) as u16;
            if avg > white_buf[i] {
                white_buf[i] = avg;
            }
        }
    }

    // TPU Negative digital white-shading balance division
    if is_tpu_neg {
        for x in 0..ctx.hw_ccd_px as usize {
            for c in 0..3 {
                let idx = x * 3 + c;
                white_buf[idx] = ((white_buf[idx] as u32 * 1000) / ctx.tpu_neg_div_rgb[c]) as u16;
            }
        }
    }

    // For TPU Positive, apply gamma exposure scaling BEFORE dark shading (`SYMBOL_880`)
    if ctx.is_tpu && !ctx.is_ir && ctx.film_type == 0 {
        apply_tpu_pos_gamma_scaling(ctx);
    }

    // -------------------------------------------------------------------------
    // Step 3 — 16/64-Line Dark Shading Capture (`SYMBOL_810` / `879` / `675`)
    // -------------------------------------------------------------------------
    let dark_total_lines: u32 = if ctx.is_fbf { 16 } else { 64 };
    let mut chunks = 1u32;
    let mut lines_per_chunk = dark_total_lines;
    while (lines_per_chunk as usize) * line_bytes > 1_700_000 && chunks < dark_total_lines {
        chunks += 1;
        lines_per_chunk = dark_total_lines / chunks;
    }
    let actual_lines = chunks * lines_per_chunk;

    // Turn lamp OFF
    let lamp_off_cmd = if ctx.is_ir {
        0x07
    } else if ctx.is_tpu {
        0x03
    } else {
        match ctx.fbf_lamp_cmd {
            0x01 => 0x00,
            0x08 => 0x09,
            _ => 0x0B,
        }
    };
    usb.cmd_lamp(lamp_off_cmd)?;
    if ctx.is_ir {
        // SYMBOL_675: allow 300 ms optical decay after turning IR emitter off before dark capture
        crate::usb::hw_sleep_ms(300);
    }

    if is_tpu_neg {
        ctx.tpu_lamp_pwm = ctx.tpu_neg_shutters[0];
        usb.afe_gains = saved_eq_gains;
    }

    let dark_scan_type = if ctx.is_ir {
        0x2E
    } else if ctx.is_tpu {
        0x1C
    } else {
        0x17
    };
    let dark_req = HwScanRequest::for_cal(
        ctx,
        dark_scan_type,
        ctx.main_shift,
        lines_per_chunk,
        16,
        ctx.motor_num,
        ctx.motor_den,
        0,
    );
    let dark_cfg_1e41 = program_scan_hardware(usb, &dark_req)?;

    let mut dark_sum = vec![0u32; n_samples];
    for _ch in 0..chunks {
        usb.cmd_set_scan_cfg(&dark_cfg_1e41)?;
        let raw = capture_cal_scan(usb, (lines_per_chunk as usize) * line_bytes)?;
        for l in 0..lines_per_chunk as usize {
            let row = &raw[l * line_bytes..(l + 1) * line_bytes];
            for i in 0..n_samples {
                dark_sum[i] += u16::from_le_bytes([row[i * 2], row[i * 2 + 1]]) as u32;
            }
        }
    }

    // Turn lamp back ON
    let lamp_on_cmd = if ctx.is_ir {
        0x06
    } else if ctx.is_tpu {
        0x02
    } else {
        ctx.fbf_lamp_cmd
    };
    usb.cmd_lamp(lamp_on_cmd)?;

    let mut dark_buf: Vec<u16> = dark_sum
        .iter()
        .map(|&v| (v / actual_lines) as u16)
        .collect();
    filter_dark_shading_49tap(&mut dark_buf, ctx.hw_ccd_px as usize, ctx.ccd_mode_idx);

    // -------------------------------------------------------------------------
    // Step 4 — Dynamic Bit-Split Compression & Packing (`SYMBOL_811` + `815` + `465`)
    // -------------------------------------------------------------------------
    ctx.sh_bit_split = 0;
    ctx.sh_rshifts = 0;

    // 4a. Dark range compression (`SYMBOL_811`) — uses `eff_ccd_px`!
    let eff_px = ctx.eff_ccd_px as usize;
    let is_high_res = ctx.ccd_mode_idx < 2;
    let n_taps = if is_high_res { 6 } else { 3 };
    let px_per_group = if is_high_res { 2 } else { 1 };
    let n_groups = eff_px / px_per_group;

    let mut d_min = [u16::MAX; 6];
    let mut d_max = [0u16; 6];
    for g in 0..n_groups {
        let base = g * n_taps;
        for t in 0..n_taps {
            let v = dark_buf[base + t];
            if v > d_max[t] {
                d_max[t] = v;
            }
            if v < d_min[t] {
                d_min[t] = v;
            }
        }
    }
    let mut max_span = 0u16;
    for t in 0..n_taps {
        let sp = d_max[t].saturating_sub(d_min[t]);
        if sp > max_span {
            max_span = sp;
        }
    }

    let dark_rshift: u8;
    if max_span < 0x0020 {
        ctx.sh_bit_split = 3;
        dark_rshift = 0;
    } else if max_span < 0x0040 {
        ctx.sh_bit_split = 2;
        dark_rshift = 0;
    } else if max_span < 0x0080 {
        ctx.sh_bit_split = 1;
        dark_rshift = 0;
    } else if max_span < 0x0100 {
        ctx.sh_bit_split = 0;
        dark_rshift = 0;
    } else {
        ctx.sh_bit_split = 0;
        dark_rshift = if max_span < 0x0200 {
            1
        } else if max_span < 0x0400 {
            2
        } else if max_span < 0x0800 {
            3
        } else if max_span < 0x1000 {
            4
        } else if max_span < 0x2000 {
            5
        } else if max_span < 0x4000 {
            6
        } else if max_span < 0x8000 {
            7
        } else {
            8
        };
    }

    for g in 0..n_groups {
        let base = g * n_taps;
        for t in 0..n_taps {
            dark_buf[base + t] = dark_buf[base + t].wrapping_sub(d_min[t]);
        }
    }
    if is_high_res {
        ctx.dark_min = [d_min[0], d_min[3], d_min[1], d_min[4], d_min[2], d_min[5]];
    } else {
        ctx.dark_min = [d_min[0], d_min[0], d_min[1], d_min[1], d_min[2], d_min[2]];
    }

    // 4b. White range compression (`SYMBOL_815`) — uses `eff_ccd_px`!
    let mut w_min = [u16::MAX; 3];
    let mut w_max = [0u16; 3];
    for x in 0..eff_px {
        for c in 0..3 {
            let v = white_buf[x * 3 + c];
            if v > w_max[c] {
                w_max[c] = v;
            }
            if v < w_min[c] {
                w_min[c] = v;
            }
        }
    }
    let w_span = (w_max[0].saturating_sub(w_min[0]))
        .max(w_max[1].saturating_sub(w_min[1]))
        .max(w_max[2].saturating_sub(w_min[2])) as u32;
    let w_cap = 1u32 << (8 + ctx.sh_bit_split);
    let mut white_rshift = 0u8;
    if w_span >= w_cap {
        white_rshift = 8;
        for sh in 1..=7u8 {
            if w_span < (w_cap << sh) {
                white_rshift = sh;
                break;
            }
        }
    }
    ctx.sh_rshifts = (white_rshift << 4) | dark_rshift;
    ctx.white_min = w_min;

    for x in 0..eff_px {
        for c in 0..3 {
            let idx = x * 3 + c;
            white_buf[idx] = white_buf[idx].wrapping_sub(w_min[c]) >> white_rshift;
        }
    }

    // 4c. Pack into 16-bit shading RAM words (`SYMBOL_465`)
    // Note: `SYMBOL_465` packs `eff_ccd_px * 3` samples (and remaining padding up to `hw_ccd_px * 3` is 0).
    let dark_bits = 8 - ctx.sh_bit_split;
    let mut packed = vec![0u16; n_samples];
    let eff_samples = eff_px * 3;
    for i in 0..eff_samples {
        packed[i] = (dark_buf[i] >> dark_rshift) | (white_buf[i] << dark_bits);
    }
    ctx.shading_packed = Some(packed);

    Ok(())
}
