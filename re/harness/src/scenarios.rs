//! Built-in suite of isolated V600 scan scenarios covering every major code path
//! in `libesintA1.so.2.0.1` (cold boot, FBF low/high-res, 1/8/16-bit, streak filter,
//! TPU positive/negative, TPU IR, gamma LUTs, and mid-scan cancel).

use crate::types::{ColorMode, ScanScenario, ScanSource, SceneKind};

pub fn builtin_scenarios() -> Vec<ScanScenario> {
    let mut list = Vec::new();

    // 1. Cold boot (ROM bootloader esfwA1.bin upload + checksum) + FBF 400dpi 8-bit RGB
    let mut s = ScanScenario::default_fbf("cold_boot_fbf_400_rgb8", 400, 128, 32);
    s.cold_boot = true;
    list.push(s);

    // 2. FBF 800dpi 16-bit RGB with streak & hot-pixel defect scene + gamma mode 4
    let mut s = ScanScenario::default_fbf("fbf_800_rgb16_defects_g4", 800, 128, 32);
    s.depth = 16;
    s.gamma_mode = 4;
    s.scene = SceneKind::WithDefects;
    list.push(s);

    // 3. FBF 1600dpi 8-bit RGB with custom user gamma curve (ESC z)
    let mut s = ScanScenario::default_fbf("fbf_1600_rgb8_user_gamma", 1600, 128, 24);
    let mut lut = [0u8; 256];
    for i in 0..256 {
        let f = (i as f64 / 255.0).powf(1.0 / 1.5);
        lut[i] = (f * 255.0).round() as u8;
    }
    s.user_gamma_lut = Some(lut);
    list.push(s);

    // 4. FBF 3200dpi 8-bit RGB (2-staggered CCD L2L + 4-tap FIR + 1E 97 color spacing + high-res FBF cal)
    let mut s = ScanScenario::default_fbf("fbf_3200_rgb8_stagger2", 3200, 128, 16);
    s.block_lines = 8;
    list.push(s);

    // 5. FBF 6400dpi 8-bit RGB (4-staggered CCD L2L + 6-tap FIR + 12 ring buffers)
    let mut s = ScanScenario::default_fbf("fbf_6400_rgb8_stagger4", 6400, 128, 12);
    s.block_lines = 4;
    list.push(s);

    // 6. FBF 400dpi 8-bit Grayscale (luminance 20/60/20)
    let mut s = ScanScenario::default_fbf("fbf_400_gray8", 400, 128, 32);
    s.color_mode = ColorMode::Gray;
    list.push(s);

    // 7. FBF 400dpi 1-bit Lineart (thresholding)
    let mut s = ScanScenario::default_fbf("fbf_400_mono1", 400, 128, 32);
    s.color_mode = ColorMode::Gray;
    s.depth = 1;
    s.threshold = 0x70;
    list.push(s);

    // 8. TPU Positive Film 1600dpi 8-bit RGB (edge detect + lamp check + TPU cal + 64-line dark shading)
    let mut s = ScanScenario::default_fbf("tpu_pos_1600_rgb8", 1600, 128, 24);
    s.source = ScanSource::TpuPositive;
    list.push(s);

    // 9. TPU Negative Film 1600dpi 16-bit RGB (3-channel R/G/B shutter search + orange-mask balance)
    let mut s = ScanScenario::default_fbf("tpu_neg_1600_rgb16", 1600, 128, 16);
    s.source = ScanSource::TpuNegative;
    s.depth = 16;
    list.push(s);

    // 10. TPU IR / Film Digital ICE 800dpi 8-bit mono (fiducial mark alignment + IR cal + IR zoom)
    let mut s = ScanScenario::default_fbf("tpu_ir_800_mono8", 800, 128, 24);
    s.source = ScanSource::TpuIr;
    s.color_mode = ColorMode::DropoutG;
    list.push(s);

    // 11. Mid-scan Cancel (`CAN` -> `1E 18`) after 1 block
    let mut s = ScanScenario::default_fbf("fbf_400_cancel_mid_scan", 400, 128, 48);
    s.block_lines = 16;
    s.cancel_after_blocks = Some(1);
    list.push(s);

    // 12. FBF 200dpi 8-bit RGB (`sw_x_scale = 50000` -> `SYMBOL_846` 2:1 software X downsample)
    let s = ScanScenario::default_fbf("fbf_200_rgb8_sw_downsample", 200, 128, 32);
    list.push(s);

    // 13. FBF 600dpi 8-bit RGB (`hw_x_scale = 75000`, 192-px ASIC capture alignment)
    let s = ScanScenario::default_fbf("fbf_600_rgb8_scale75", 600, 128, 32);
    list.push(s);

    // 14. FBF 600x1200 asymmetric DPI with nonzero X/Y crop window (`x_offset=64, y_offset=120`)
    let mut s = ScanScenario::default_fbf("fbf_600x1200_crop", 600, 128, 24);
    s.y_dpi = 1200;
    s.x_offset = 64;
    s.y_offset = 120;
    list.push(s);

    // 15. FBF 1600x2400 dpi (2-line vertical moving average `y_avg2`)
    let mut s = ScanScenario::default_fbf("fbf_1600x2400_vma2", 1600, 128, 24);
    s.y_dpi = 2400;
    list.push(s);

    // 16. FBF 1600x4800 dpi (4-line vertical moving average `y_avg4`)
    let mut s = ScanScenario::default_fbf("fbf_1600x4800_vma4", 1600, 128, 16);
    s.y_dpi = 4800;
    s.block_lines = 8;
    list.push(s);

    // 17. FBF-only unit with no TPU attached (`tpu_attached = false`, `1B 25 0x37F844` carriage pos)
    let mut s = ScanScenario::default_fbf("fbf_only_no_tpu_400_rgb8", 400, 128, 32);
    s.tpu_attached = false;
    list.push(s);

    // 18. TPU Area-2 Positive (`option = 4`, exercises TPU fiducial calibration + `1E 88` write)
    let mut s = ScanScenario::default_fbf("tpu_area2_pos_1600_rgb8", 1600, 128, 24);
    s.source = ScanSource::TpuArea2Positive;
    list.push(s);

    // 19. Lamp warm-up retry (`ESC w` -> `1E 77` -> `FS F` WU bit `0x02` -> `FS G` reject `0x80` -> poll -> retry)
    let mut s = ScanScenario::default_fbf("fbf_400_warmup_retry", 400, 128, 24);
    s.warmup_polls = 2;
    list.push(s);

    // 20. Multi-scan session (400dpi preview followed by 1600dpi cropped scan without `ESC @` reset)
    let mut s = ScanScenario::default_fbf("multi_scan_preview_then_crop", 400, 128, 24);
    let mut s2 = ScanScenario::default_fbf("multi_scan_crop_part2", 1600, 128, 24);
    s2.x_offset = 48;
    s2.y_offset = 96;
    s.follow_up = Some(Box::new(s2));
    list.push(s);

    // 21. Legacy ESC/I query + setter suite + multi-block `ESC G` scan
    let mut s = ScanScenario::default_fbf("legacy_esci_commands", 400, 128, 24);
    s.block_lines = 8;
    s.use_legacy_esci = true;
    list.push(s);

    list
}

pub fn find_scenario(name: &str) -> Option<ScanScenario> {
    builtin_scenarios()
        .into_iter()
        .chain(matrix_scenarios())
        .find(|s| s.name == name)
}

fn make_gamma_lut(pow: f64, floor: u8, ceil: u8) -> [u8; 256] {
    let mut lut = [0u8; 256];
    let span = (ceil.saturating_sub(floor)) as f64;
    for i in 0..256 {
        let f = (i as f64 / 255.0).powf(pow);
        lut[i] = (floor as f64 + f * span).round().clamp(0.0, 255.0) as u8;
    }
    lut
}

/// Comprehensive systematic matrix exercising every valid DPI, color mode, depth,
/// block-boundary, wide multi-chunk USB scanline, stagger phase, fast-dump offset,
/// odd width, gamma mode, speed mode, hardware variation, and multi-scan path.
pub fn matrix_scenarios() -> Vec<ScanScenario> {
    let mut list = Vec::new();

    // -------------------------------------------------------------------------
    // A. Full FBF X DPI sweep (200, 400, 600, 800, 1200, 1600, 3200, 6400) x 8-bit & 16-bit
    // -------------------------------------------------------------------------
    for &dpi in &[200u32, 400, 600, 800, 1200, 1600, 3200, 6400] {
        for &depth in &[8u8, 16] {
            let h = if dpi >= 3200 { 12 } else { 20 };
            let mut s = ScanScenario::default_fbf(
                &format!("mx_fbf_{}dpi_rgb{}", dpi, depth),
                dpi,
                128,
                h,
            );
            s.depth = depth;
            s.block_lines = 8; // tests partial final block (20%8=4, 12%8=4)
            s.scene = SceneKind::WithDefects;
            list.push(s);
        }
    }

    // -------------------------------------------------------------------------
    // B. Full FBF Y DPI sweep (200, 240, 320, 400, 600, 800, 1200, 1600, 2400, 3200, 4800, 6400)
    // -------------------------------------------------------------------------
    for &(xd, yd) in &[
        (400u32, 200u32),
        (400, 240),
        (400, 320),
        (400, 600),
        (800, 1200),
        (800, 2400),
        (1600, 3200),
        (1600, 4800),
        (1600, 6400),
        (3200, 6400),
    ] {
        let mut s = ScanScenario::default_fbf(
            &format!("mx_fbf_{}x{}_rgb8", xd, yd),
            xd,
            96,
            16,
        );
        s.y_dpi = yd;
        s.block_lines = 8;
        list.push(s);
    }

    // -------------------------------------------------------------------------
    // C. All Color Modes x Depths (Rgb, RgbLineSeq, Gray, DropoutR, DropoutG, DropoutB)
    // -------------------------------------------------------------------------
    for &(label, mode, depth) in &[
        ("rgb_lineseq_8", ColorMode::RgbLineSeq, 8u8),
        ("rgb_lineseq_16", ColorMode::RgbLineSeq, 16),
        ("gray_16", ColorMode::Gray, 16),
        ("gray_1_thresh40", ColorMode::Gray, 1),
        ("dropout_r_8", ColorMode::DropoutR, 8),
        ("dropout_r_16", ColorMode::DropoutR, 16),
        ("dropout_r_1", ColorMode::DropoutR, 1),
        ("dropout_g_8", ColorMode::DropoutG, 8),
        ("dropout_g_16", ColorMode::DropoutG, 16),
        ("dropout_g_1", ColorMode::DropoutG, 1),
        ("dropout_b_8", ColorMode::DropoutB, 8),
        ("dropout_b_16", ColorMode::DropoutB, 16),
        ("dropout_b_1", ColorMode::DropoutB, 1),
    ] {
        let mut s = ScanScenario::default_fbf(&format!("mx_mode_{}", label), 400, 128, 20);
        s.color_mode = mode;
        s.depth = depth;
        s.block_lines = 12;
        if depth == 1 {
            s.threshold = 0x40;
        }
        list.push(s);
    }

    // -------------------------------------------------------------------------
    // D. Block-lines boundary & divisibility torture (exact, partial, single-block, 0, 1, 255)
    // -------------------------------------------------------------------------
    for &(label, h, blk) in &[
        ("exact_div_16x8", 16u32, 8u8),
        ("partial_rem_19x8", 19, 8),
        ("single_block_6x16", 6, 16),
        ("single_line_1x16", 1, 16),
        ("blk0_auto_10x0", 10, 0),
        ("blk1_perline_5x1", 5, 1),
        ("blk255_cap_20x255", 20, 255),
    ] {
        let mut s = ScanScenario::default_fbf(&format!("mx_blk_{}", label), 800, 128, h);
        s.block_lines = blk;
        list.push(s);
    }

    // -------------------------------------------------------------------------
    // E. Wide scanlines exceeding BULK_READ_CHUNK - 8 (51,192 B -> usb_block_lines = 1, multi-chunk USB!)
    //    Includes exact full-bed 1600 dpi 16-bit width = 13,600 px (81,600 B/line)!
    // -------------------------------------------------------------------------
    {
        let mut s = ScanScenario::default_fbf("mx_wide_1600_rgb16_fullwidth_exact", 1600, 13600, 4);
        s.depth = 16;
        s.block_lines = 2; // exact multiple (4 % 2 == 0) + 81,600 B/line!
        list.push(s);

        let mut s = ScanScenario::default_fbf("mx_wide_1600_rgb16_fullwidth_rem", 1600, 13600, 3);
        s.depth = 16;
        s.block_lines = 2; // remainder (3 % 2 == 1) + 81,600 B/line!
        list.push(s);

        let mut s = ScanScenario::default_fbf("mx_wide_6400_rgb8_20000px", 6400, 20000, 2);
        s.block_lines = 1; // 60,000 B/line, 4-staggered!
        list.push(s);

        let mut s = ScanScenario::default_fbf("mx_wide_3200_rgb16_9000px", 3200, 9000, 2);
        s.depth = 16;
        s.block_lines = 2; // 54,000 B/line, 2-staggered 16-bit!
        list.push(s);
    }

    // -------------------------------------------------------------------------
    // F. Odd & unaligned widths across RGB8, RGB16, Gray8, Mono1, 200dpi sw-downsample
    // -------------------------------------------------------------------------
    for &(label, dpi, w, mode, depth) in &[
        ("odd_w17_rgb8", 400u32, 17u32, ColorMode::Rgb, 8u8),
        ("odd_w63_rgb16", 800, 63, ColorMode::Rgb, 16),
        ("odd_w129_gray8", 400, 129, ColorMode::Gray, 8),
        ("align_w16_mono1", 400, 16, ColorMode::Gray, 1),
        ("align_w72_mono1", 400, 72, ColorMode::Gray, 1),
        ("odd_w101_200dpi_swx", 200, 101, ColorMode::Rgb, 8),
        ("odd_w77_600dpi_scale75", 600, 77, ColorMode::Rgb, 8),
        ("odd_w131_3200dpi_st2", 3200, 131, ColorMode::Rgb, 8),
        ("odd_w133_6400dpi_st4", 6400, 133, ColorMode::Rgb, 8),
    ] {
        let mut s = ScanScenario::default_fbf(&format!("mx_{}", label), dpi, w, 12);
        s.color_mode = mode;
        s.depth = depth;
        s.block_lines = 6;
        list.push(s);
    }

    // -------------------------------------------------------------------------
    // G. Stagger phase sweep (hw_start_px & 3 in 0..4) & fast-dump threshold (<501 vs >=501)
    // -------------------------------------------------------------------------
    for phase in 0..4u32 {
        let mut s = ScanScenario::default_fbf(
            &format!("mx_6400_phase{}_near", phase),
            6400,
            96,
            8,
        );
        s.x_offset = phase;
        s.block_lines = 4;
        list.push(s);

        let mut s = ScanScenario::default_fbf(
            &format!("mx_6400_phase{}_fastdump", phase),
            6400,
            96,
            8,
        );
        s.x_offset = 1200 + phase; // forces x_start >= 501 fast-dump!
        s.depth = 16;
        s.block_lines = 4;
        list.push(s);
    }
    for phase in 0..2u32 {
        let mut s = ScanScenario::default_fbf(
            &format!("mx_3200_phase{}_fastdump", phase),
            3200,
            96,
            8,
        );
        s.x_offset = 800 + phase;
        s.depth = 16;
        s.block_lines = 4;
        list.push(s);
    }

    // -------------------------------------------------------------------------
    // H. Right-edge & bottom-edge crops near full-bed maximum extents
    // -------------------------------------------------------------------------
    {
        // FBF max @ 400 dpi = 3400 x 4680
        let mut s = ScanScenario::default_fbf("mx_fbf_400_far_corner", 400, 128, 16);
        s.x_offset = 3272;
        s.y_offset = 4664;
        s.block_lines = 8;
        list.push(s);

        // FBF max @ 1600 dpi = 13600 x 18720
        let mut s = ScanScenario::default_fbf("mx_fbf_1600_far_corner", 1600, 128, 16);
        s.x_offset = 13472;
        s.y_offset = 18704;
        s.block_lines = 8;
        list.push(s);
    }

    // -------------------------------------------------------------------------
    // I. TPU Positive / Negative / Area2 / IR across multiple DPIs & depths
    // -------------------------------------------------------------------------
    for &(label, src, dpi, depth, mode) in &[
        ("tpu_pos_400_rgb8", ScanSource::TpuPositive, 400u32, 8u8, ColorMode::Rgb),
        ("tpu_pos_800_rgb16", ScanSource::TpuPositive, 800, 16, ColorMode::Rgb),
        ("tpu_pos_3200_rgb8", ScanSource::TpuPositive, 3200, 8, ColorMode::Rgb),
        ("tpu_pos_6400_rgb8", ScanSource::TpuPositive, 6400, 8, ColorMode::Rgb),
        ("tpu_pos_1600_gray16", ScanSource::TpuPositive, 1600, 16, ColorMode::Gray),
        ("tpu_neg_400_rgb8", ScanSource::TpuNegative, 400, 8, ColorMode::Rgb),
        ("tpu_neg_800_rgb8", ScanSource::TpuNegative, 800, 8, ColorMode::Rgb),
        ("tpu_neg_3200_rgb16", ScanSource::TpuNegative, 3200, 16, ColorMode::Rgb),
        ("tpu_neg_1600_gray8", ScanSource::TpuNegative, 1600, 8, ColorMode::Gray),
        ("tpu_area2_800_rgb16", ScanSource::TpuArea2Positive, 800, 16, ColorMode::Rgb),
        ("tpu_ir_800_mono16", ScanSource::TpuIr, 800, 16, ColorMode::DropoutG),
        ("tpu_ir_1600_mono16", ScanSource::TpuIr, 1600, 16, ColorMode::DropoutG),
        ("tpu_ir_3200_mono8", ScanSource::TpuIr, 3200, 8, ColorMode::DropoutG),
    ] {
        let h = if dpi >= 3200 { 8 } else { 16 };
        let mut s = ScanScenario::default_fbf(&format!("mx_{}", label), dpi, 128, h);
        s.source = src;
        s.depth = depth;
        s.color_mode = mode;
        s.block_lines = 8;
        list.push(s);
    }

    // -------------------------------------------------------------------------
    // J. Per-channel gamma LUTs (`ESC z R/G/B`), gamma_mode 3 & 4, speed mode 1, shading off
    // -------------------------------------------------------------------------
    {
        let rgb_luts = [
            make_gamma_lut(0.7, 5, 250),
            make_gamma_lut(1.0, 0, 255),
            make_gamma_lut(1.6, 10, 240),
        ];
        for &gm in &[3u8, 4] {
            let mut s = ScanScenario::default_fbf(
                &format!("mx_perch_gamma_g{}_fbf", gm),
                800,
                128,
                16,
            );
            s.gamma_mode = gm;
            s.per_channel_gamma = Some(rgb_luts);
            list.push(s);

            let mut s = ScanScenario::default_fbf(
                &format!("mx_perch_gamma_g{}_tpupos", gm),
                1600,
                128,
                16,
            );
            s.source = ScanSource::TpuPositive;
            s.gamma_mode = gm;
            s.per_channel_gamma = Some(rgb_luts);
            list.push(s);
        }

        // Fast/preview speed mode (scan_speed_mode = 1)
        for &dpi in &[400u32, 800, 1600] {
            let mut s = ScanScenario::default_fbf(&format!("mx_fbf_{}_speed1", dpi), dpi, 128, 16);
            s.scan_speed_mode = 1;
            list.push(s);
        }

        // Shading disabled across FBF, TPU Positive (exercises apply_tpu_pos_gamma_scaling!), TPU Negative
        for &(label, src) in &[
            ("fbf_noshade", ScanSource::Flatbed),
            ("tpupos_noshade", ScanSource::TpuPositive),
            ("tpuneg_noshade", ScanSource::TpuNegative),
        ] {
            let mut s = ScanScenario::default_fbf(&format!("mx_{}", label), 800, 128, 16);
            s.source = src;
            s.disable_shading = true;
            list.push(s);
        }
    }

    // -------------------------------------------------------------------------
    // K. Hardware physics variations: dim/bright lamp (1E 93 preset fail!), EEPROM, 1E 97, short USB reads
    // -------------------------------------------------------------------------
    {
        // Dim lamp on 600 dpi -> 1E 93 preset verification FAILS -> falls back to full FBF calibration!
        let mut s = ScanScenario::default_fbf("mx_hw_600_dim_lamp_preset_fail", 600, 128, 16);
        s.lamp_scale_pct = 45;
        list.push(s);

        // Bright lamp on 600 dpi -> 1E 93 preset verification FAILS (saturated > 253) -> full cal!
        let mut s = ScanScenario::default_fbf("mx_hw_600_bright_lamp_preset_fail", 600, 128, 16);
        s.lamp_scale_pct = 185;
        list.push(s);

        // Dim & bright lamps on 1600 dpi FBF, TPU Pos, TPU Neg
        for &(label, src, pct) in &[
            ("fbf_1600_dim45", ScanSource::Flatbed, 45u16),
            ("fbf_1600_bright175", ScanSource::Flatbed, 175),
            ("tpupos_1600_dim50", ScanSource::TpuPositive, 50),
            ("tpupos_1600_bright170", ScanSource::TpuPositive, 170),
            ("tpuneg_1600_dim55", ScanSource::TpuNegative, 55),
        ] {
            let mut s = ScanScenario::default_fbf(&format!("mx_hw_{}", label), 1600, 128, 16);
            s.source = src;
            s.lamp_scale_pct = pct;
            list.push(s);
        }

        // Invalid FBF EEPROM (`eep[0] == 0`) & larger x_off (`64`)
        let mut s = ScanScenario::default_fbf("mx_hw_eeprom_invalid", 800, 128, 16);
        s.eeprom_fbf_valid = false;
        s.eeprom_fbf_x_off = 99;
        list.push(s);

        let mut s = ScanScenario::default_fbf("mx_hw_eeprom_xoff64", 1600, 128, 16);
        s.eeprom_fbf_x_off = 64;
        list.push(s);

        // Non-nominal 1E 97 color spacing values: in-range (3950, 4050) & out-of-range (3500)
        for &sp in &[3950u32, 4050, 3500] {
            let mut s = ScanScenario::default_fbf(&format!("mx_hw_3200_spacing_{}", sp), 3200, 128, 12);
            s.color_spacing_val = sp;
            s.block_lines = 4;
            list.push(s);
        }
    }

    // -------------------------------------------------------------------------
    // L. Error / NAK path probing & Legacy ESC/I variants & multi-scan source switching
    // -------------------------------------------------------------------------
    {
        let mut s = ScanScenario::default_fbf("mx_err_probes_with_tpu", 400, 64, 8);
        s.exercise_error_paths = true;
        list.push(s);

        let mut s = ScanScenario::default_fbf("mx_err_probes_no_tpu", 400, 64, 8);
        s.tpu_attached = false;
        s.exercise_error_paths = true;
        list.push(s);

        // Legacy ESC G with 16-bit, partial final block, and gray
        let mut s = ScanScenario::default_fbf("mx_legacy_escg_rgb16_rem", 400, 96, 19);
        s.depth = 16;
        s.block_lines = 8;
        s.use_legacy_esci = true;
        list.push(s);

        let mut s = ScanScenario::default_fbf("mx_legacy_escg_mono1", 400, 104, 12);
        s.color_mode = ColorMode::Gray;
        s.depth = 1;
        s.block_lines = 5;
        s.use_legacy_esci = true;
        list.push(s);

        // Multi-scan source switching: FBF -> TPU Positive without ESC @ reset
        let mut s = ScanScenario::default_fbf("mx_multi_fbf_then_tpupos", 400, 128, 16);
        let mut s2 = ScanScenario::default_fbf("mx_multi_part2_tpupos", 800, 128, 16);
        s2.source = ScanSource::TpuPositive;
        s.follow_up = Some(Box::new(s2));
        list.push(s);

        // Multi-scan TPU Negative -> FBF without ESC @ reset
        let mut s = ScanScenario::default_fbf("mx_multi_tpuneg_then_fbf", 800, 128, 16);
        s.source = ScanSource::TpuNegative;
        let s2 = ScanScenario::default_fbf("mx_multi_part2_fbf", 600, 128, 16);
        s.follow_up = Some(Box::new(s2));
        list.push(s);

        // =====================================================================
        // 13. Exhaustive service / factory sub-protocol (`ESC #`, `0xB1`, `0xC9..0xE6`),
        //     `SYMBOL_706`/`707` 3-plane strip captures, `SYMBOL_481` max-area clamping,
        //     and `SYMBOL_496` (`1E 68`) fast-mode 200 dpi
        // =====================================================================
        let mut s = ScanScenario::default_fbf("mx_service_commands_all", 400, 64, 8);
        s.exercise_service_commands = true;
        list.push(s);

        for (name, cmd, source) in [
            ("mx_factory_strip_cb_fbf", 0xCBu8, ScanSource::Flatbed),
            ("mx_factory_strip_d1_fbf_dark", 0xD1u8, ScanSource::Flatbed),
            ("mx_factory_strip_e5_lamp1", 0xE5u8, ScanSource::Flatbed),
            ("mx_factory_strip_e6_lamp2", 0xE6u8, ScanSource::Flatbed),
            ("mx_factory_strip_cb_tpu", 0xCBu8, ScanSource::TpuPositive),
            ("mx_factory_strip_cb_tpu_ir", 0xCBu8, ScanSource::TpuIr),
        ] {
            let mut s = ScanScenario::default_fbf(name, 400, 64, 8);
            s.source = source;
            s.exercise_factory_strip = Some(cmd);
            list.push(s);
        }

        // `SYMBOL_496` (`1E 68` fast 400 dpi full-width mode when `1E 53` initializes `param_block[27] == 1`)
        // Note: 3400 == 0x0D48 satisfies both `SYMBOL_496` (`400x400 dpi, width=3400`) and `ESC A` 8-pixel alignment.
        let mut s = ScanScenario::default_fbf("mx_fast_mode_1e68_400dpi", 400, 3400, 8);
        s.init_param_speed1 = true;
        s.use_legacy_esci = true;
        s.block_lines = 4;
        list.push(s);
    }

    list
}

/// Deterministic XorShift64 PRNG for zero-dependency seeded fuzzing.
struct Rng(u64);
impl Rng {
    fn new(seed: u64) -> Self {
        Self(if seed == 0 { 0x9E37_79B9_7F4A_7C15 } else { seed })
    }
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }
    fn pick<'a, T>(&mut self, items: &'a [T]) -> &'a T {
        let idx = (self.next_u64() as usize) % items.len();
        &items[idx]
    }
    fn range(&mut self, lo: u32, hi_incl: u32) -> u32 {
        if hi_incl <= lo {
            return lo;
        }
        lo + (self.next_u64() as u32) % (hi_incl - lo + 1)
    }
    fn chance(&mut self, num: u32, den: u32) -> bool {
        (self.next_u64() as u32 % den) < num
    }
}

/// Generate `count` deterministic pseudo-random valid & edge-case scenarios from `seed`.
pub fn fuzz_scenarios(seed: u64, count: usize) -> Vec<ScanScenario> {
    let mut rng = Rng::new(seed);
    let mut out = Vec::with_capacity(count);

    let fbf_x_dpis = [200u32, 400, 600, 800, 1200, 1600, 3200, 6400];
    let fbf_y_dpis = [200u32, 240, 320, 400, 600, 800, 1200, 1600, 2400, 3200, 4800, 6400];
    let tpu_x_dpis = [400u32, 800, 1200, 1600, 3200, 6400];
    let tpu_y_dpis = [400u32, 800, 1200, 1600, 3200, 4800, 6400];

    for i in 0..count {
        let source = *rng.pick(&[
            ScanSource::Flatbed,
            ScanSource::Flatbed,
            ScanSource::Flatbed,
            ScanSource::TpuPositive,
            ScanSource::TpuNegative,
            ScanSource::TpuArea2Positive,
            ScanSource::TpuIr,
        ]);

        let (x_dpi, y_dpi) = match source {
            ScanSource::Flatbed => {
                let xd = *rng.pick(&fbf_x_dpis);
                let yd = if rng.chance(2, 3) {
                    xd
                } else {
                    let y = *rng.pick(&fbf_y_dpis);
                    if xd >= 3200 && (y < 400 || (y % 400) != 0) {
                        *rng.pick(&[400u32, 800, 1200, 1600, 2400, 3200, 4800, 6400])
                    } else {
                        y
                    }
                };
                (xd, yd)
            }
            ScanSource::TpuIr => {
                let d = *rng.pick(&[800u32, 1600, 3200]);
                (d, d)
            }
            _ => {
                let xd = *rng.pick(&tpu_x_dpis);
                let yd = if rng.chance(3, 4) { xd } else { *rng.pick(&tpu_y_dpis) };
                (xd, yd)
            }
        };

        let color_mode = if matches!(source, ScanSource::TpuIr) {
            ColorMode::DropoutG
        } else {
            *rng.pick(&[
                ColorMode::Rgb,
                ColorMode::Rgb,
                ColorMode::Rgb,
                ColorMode::Gray,
                ColorMode::DropoutR,
                ColorMode::DropoutG,
                ColorMode::DropoutB,
            ])
        };

        let depth = match color_mode {
            ColorMode::Rgb | ColorMode::RgbLineSeq => *rng.pick(&[8u8, 16]),
            _ => {
                if matches!(source, ScanSource::TpuIr) {
                    *rng.pick(&[8u8, 16])
                } else {
                    *rng.pick(&[1u8, 8, 16])
                }
            }
        };

        // Keep widths/heights bounded so fuzz runs stay fast while hitting alignment & block edges
        let max_x_px = if source.is_tpu() {
            (17280u64 * x_dpi as u64 / 6400) as u32
        } else {
            (54400u64 * x_dpi as u64 / 6400) as u32
        };
        let max_y_px = if source.is_tpu() {
            (61056u64 * y_dpi as u64 / 6400) as u32
        } else {
            (74880u64 * y_dpi as u64 / 6400) as u32
        };

        let mut width = rng.range(16, 256).min(max_x_px.max(16));
        if depth == 1 {
            width = (width / 8).max(1) * 8;
        }
        let height = if y_dpi >= 3200 {
            rng.range(2, 16)
        } else {
            rng.range(2, 32)
        };
        let max_x_off = max_x_px.saturating_sub(width).min(2000);
        let max_y_off = max_y_px.saturating_sub(height).min(2000);
        let x_offset = if rng.chance(1, 2) { 0 } else { rng.range(0, max_x_off) };
        let y_offset = if rng.chance(1, 2) { 0 } else { rng.range(0, max_y_off) };
        let block_lines = *rng.pick(&[0u8, 1, 2, 3, 4, 5, 7, 8, 12, 16, 32, 255]);

        let mut s = ScanScenario::default_fbf(
            &format!("fuzz_{:04}_s{:x}", i, seed),
            x_dpi,
            width,
            height,
        );
        s.source = source;
        s.y_dpi = y_dpi;
        s.x_offset = x_offset;
        s.y_offset = y_offset;
        s.color_mode = color_mode;
        s.depth = depth;
        s.block_lines = block_lines;
        s.gamma_mode = *rng.pick(&[3u8, 4]);
        s.threshold = rng.range(0x20, 0xE0) as u8;
        s.scan_speed_mode = if !source.is_tpu() && rng.chance(1, 4) { 1 } else { 0 };
        s.disable_shading = rng.chance(1, 6);
        s.tpu_attached = if source.is_tpu() { true } else { rng.chance(4, 5) };
        s.cold_boot = rng.chance(1, 10);
        s.scene = *rng.pick(&[
            SceneKind::ColorBarsAndGrid,
            SceneKind::WithDefects,
            SceneKind::FlatMidGray,
        ]);
        s.lamp_scale_pct = *rng.pick(&[70u16, 85, 100, 100, 100, 130, 165]);
        s.eeprom_fbf_valid = rng.chance(4, 5);
        s.eeprom_fbf_x_off = *rng.pick(&[0u16, 16, 32, 64]);
        s.color_spacing_val = *rng.pick(&[3950u32, 4000, 4000, 4050, 3500]);
        if rng.chance(1, 4) {
            let p = *rng.pick(&[0.65f64, 1.0, 1.5, 2.2]);
            s.user_gamma_lut = Some(make_gamma_lut(p, 0, 255));
        } else if rng.chance(1, 5) {
            s.per_channel_gamma = Some([
                make_gamma_lut(0.8, 0, 250),
                make_gamma_lut(1.1, 4, 255),
                make_gamma_lut(1.5, 8, 240),
            ]);
        }
        // Only use legacy ESC G when width % 8 == 0 (ESC A requirement), blk > 0 (ESC d 0 crashes oracle), and FBF
        if !source.is_tpu() && (width % 8) == 0 && block_lines > 0 && rng.chance(1, 8) {
            s.use_legacy_esci = true;
        }
        out.push(s);
    }

    out
}
