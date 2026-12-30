//! ESC/I client that drives any `EsciDriver` (e.g., `libesintA1.so.2.0.1` or a
//! candidate `.so` / Rust ESC/I implementation) through a `ScanScenario`
//! against a `VirtualV600` device.

use crate::types::{EsciDriver, RunArtifact, ScanScenario, UsbTransport};
use crate::virtual_v600::VirtualV600;

const ACK: u8 = 0x06;
const CAN: u8 = 0x18;
const ESC: u8 = 0x1B;
const FS: u8 = 0x1C;

/// Thin wrapper so we can reclaim the concrete `VirtualV600` after `EsciDriver::fini()`
/// by sharing ownership via `Rc<RefCell<VirtualV600>>`.
use std::cell::RefCell;
use std::rc::Rc;

struct SharedVirtualUsb(Rc<RefCell<VirtualV600>>);

impl UsbTransport for SharedVirtualUsb {
    fn write_bulk(&mut self, data: &[u8]) -> Result<usize, String> {
        self.0.borrow_mut().write_bulk(data)
    }
    fn read_bulk(&mut self, buf: &mut [u8]) -> Result<usize, String> {
        self.0.borrow_mut().read_bulk(buf)
    }
}

fn expect_ack(drv: &mut dyn EsciDriver, ctx: &str) -> Result<(), String> {
    let mut b = [0u8; 1];
    drv.read(&mut b)?;
    if b[0] != ACK {
        return Err(format!("{}: expected ACK (0x06), got 0x{:02X}", ctx, b[0]));
    }
    Ok(())
}

/// Runs a complete `ScanScenario` through `EsciDriver` against a fresh `VirtualV600`.
pub fn run_esci_scenario(
    drv: &mut dyn EsciDriver,
    scenario: &ScanScenario,
) -> Result<RunArtifact, String> {
    let vdev = Rc::new(RefCell::new(VirtualV600::from_scenario(scenario)));
    drv.init(Box::new(SharedVirtualUsb(Rc::clone(&vdev))))?;

    let run_res = execute_esci_sequence(drv, scenario);

    // Always call fini() so thread-local transport is cleaned up even on error.
    let _ = drv.fini();

    let (image_bytes, esci_replies, cancelled) = run_res?;
    let dev = vdev.borrow();
    let final_hw = dev.snapshot();
    let main_scan_hw = dev
        .main_scan_snapshot
        .clone()
        .unwrap_or_else(|| final_hw.clone());

    Ok(RunArtifact {
        driver_label: drv.name().to_string(),
        scenario_name: scenario.name.clone(),
        width: scenario.width,
        height: scenario.height,
        channels: scenario.color_mode.channels(),
        depth: scenario.depth,
        bytes_per_line: scenario.expected_bytes_per_line(),
        image_bytes,
        esci_replies,
        cancelled,
        main_scan_hw,
        final_hw,
        trace: dev.trace.clone(),
    })
}

fn read_two_phase(drv: &mut dyn EsciDriver, cmd: u8, out_replies: &mut Vec<u8>) -> Result<Vec<u8>, String> {
    drv.write(&[ESC, cmd])?;
    let mut info = [0u8; 4];
    drv.read(&mut info)?;
    if info[0] != 0x02 {
        return Err(format!("ESC 0x{:02X}: expected STX (0x02), got 0x{:02X}", cmd, info[0]));
    }
    let len = u16::from_le_bytes([info[2], info[3]]) as usize;
    let mut body = vec![0u8; len];
    if len > 0 {
        drv.read(&mut body)?;
    }
    out_replies.extend_from_slice(&info);
    out_replies.extend_from_slice(&body);
    Ok(body)
}

fn execute_esci_sequence(
    drv: &mut dyn EsciDriver,
    scenario: &ScanScenario,
) -> Result<(Vec<u8>, Vec<u8>, bool), String> {
    let mut replies = Vec::new();

    // 1. Reset scanner (`ESC @`)
    drv.write(&[ESC, b'@'])?;
    expect_ack(drv, "ESC @")?;

    // 2. Query extended identity (`FS I` -> 80 bytes) & extended status (`FS F` -> 16 bytes)
    drv.write(&[FS, b'I'])?;
    let mut fs_i = [0u8; 80];
    drv.read(&mut fs_i)?;
    if &fs_i[0..2] != b"D2" {
        return Err(format!("FS I: expected command level D2, got {:?}", &fs_i[0..2]));
    }
    replies.extend_from_slice(&fs_i);

    drv.write(&[FS, b'F'])?;
    let mut fs_f = [0u8; 16];
    drv.read(&mut fs_f)?;
    replies.extend_from_slice(&fs_f);

    // Optional error/NAK path probing (`ESC C/D/Z/N/g/e` invalid values)
    if scenario.exercise_error_paths {
        // Note: probe `ESC e` / `ESC N` before invalid-setter NAKs (the original `libesintA1`
        // `SYMBOL_567` has a typo writing `this+0x6479` instead of `this+0x6478`).
        let probes: &[(u8, u8)] = &[
            (b'e', 1), // ACK if TPU attached, NAK if detached
            (b'N', 1), // ACK if TPU attached, NAK if detached
            (b'C', 0xFF),
            (b'D', 4),
            (b'Z', 2),
            (b'g', 2),
            (b'N', 2),
            (b'e', 9),
        ];
        for &(cmd, val) in probes {
            drv.write(&[ESC, cmd])?;
            let mut r1 = [0u8; 1];
            drv.read(&mut r1)?;
            replies.push(r1[0]);
            if r1[0] == ACK {
                drv.write(&[val])?;
                let mut r2 = [0u8; 1];
                drv.read(&mut r2)?;
                replies.push(r2[0]);
            }
        }
        // Reset back to clean defaults after NAK probes
        drv.write(&[ESC, b'@'])?;
        expect_ack(drv, "ESC @ post-probe")?;
    }

    if scenario.exercise_service_commands {
        exercise_service_suite(drv, &mut replies)?;
    }

    if let Some(strip_cmd) = scenario.exercise_factory_strip {
        let img = execute_factory_strip_capture(drv, scenario, strip_cmd, &mut replies)?;
        return Ok((img, replies, false));
    }

    if scenario.use_legacy_esci {
        let (img, cancelled) = execute_legacy_esci_scan(drv, scenario, &mut replies)?;
        return Ok((img, replies, cancelled));
    }

    let (mut image, cancelled) = execute_fs_scan(drv, scenario, &mut replies)?;

    // Optional follow-up scan inside the SAME `int_init..int_fini` session (no `ESC @` reset)
    if let Some(ref next) = scenario.follow_up {
        if !cancelled {
            let (img2, cancelled2) = execute_fs_scan(drv, next, &mut replies)?;
            image.extend_from_slice(&img2);
            return Ok((image, replies, cancelled2));
        }
    }

    Ok((image, replies, cancelled))
}

fn execute_fs_scan(
    drv: &mut dyn EsciDriver,
    scenario: &ScanScenario,
    replies: &mut Vec<u8>,
) -> Result<(Vec<u8>, bool), String> {
    // 3. Optional shading disable (`ESC 0xCC`)
    if scenario.disable_shading {
        drv.write(&[ESC, 0xCC])?;
        expect_ack(drv, "ESC 0xCC")?;
        drv.write(&[0x01])?;
        expect_ack(drv, "ESC 0xCC payload")?;
    }

    // 4. Optional user gamma LUT (`ESC z`, 257 bytes: 'M' or per-channel 'R'/'G'/'B' + 256-byte LUT)
    if let Some(lut) = &scenario.user_gamma_lut {
        drv.write(&[ESC, b'z'])?;
        expect_ack(drv, "ESC z")?;
        let mut payload = [0u8; 257];
        payload[0] = b'M';
        payload[1..257].copy_from_slice(lut);
        drv.write(&payload)?;
        expect_ack(drv, "ESC z payload")?;
    }
    if let Some(luts) = &scenario.per_channel_gamma {
        for (idx, tag) in [b'R', b'G', b'B'].into_iter().enumerate() {
            drv.write(&[ESC, b'z'])?;
            expect_ack(drv, "ESC z ch")?;
            let mut payload = [0u8; 257];
            payload[0] = tag;
            payload[1..257].copy_from_slice(&luts[idx]);
            drv.write(&payload)?;
            expect_ack(drv, "ESC z ch payload")?;
        }
    }

    // 4b. If testing `ESC w` lamp warm-up retry, send `ESC w` before `FS W` so `FS W` triggers `1E 77`.
    if scenario.warmup_polls > 0 && !scenario.warmup_on_lamp_a2 {
        drv.write(&[ESC, b'w'])?;
        expect_ack(drv, "ESC w")?;
    }

    // 5. Write 64-byte extended scan parameter block (`FS W`)
    // Note: epkowa sends 64 bytes; libesintA1 inspects bytes 0..39 (0x00..0x26).
    let mut fsw = [0u8; 64];
    fsw[0x00..0x04].copy_from_slice(&scenario.x_dpi.to_le_bytes());
    fsw[0x04..0x08].copy_from_slice(&scenario.y_dpi.to_le_bytes());
    fsw[0x08..0x0C].copy_from_slice(&scenario.x_offset.to_le_bytes());
    fsw[0x0C..0x10].copy_from_slice(&scenario.y_offset.to_le_bytes());
    fsw[0x10..0x14].copy_from_slice(&scenario.width.to_le_bytes());
    fsw[0x14..0x18].copy_from_slice(&scenario.height.to_le_bytes());
    fsw[0x18] = scenario.color_mode.esc_byte();
    fsw[0x19] = scenario.depth;
    fsw[0x1A] = scenario.source.option_byte();
    fsw[0x1B] = scenario.scan_speed_mode; // scan mode
    fsw[0x1C] = scenario.block_lines;
    fsw[0x1D] = scenario.gamma_mode;
    fsw[0x21] = scenario.threshold;
    fsw[0x25] = scenario.source.film_type_byte();
    fsw[0x26] = 0; // PICE disabled

    drv.write(&[FS, b'W'])?;
    expect_ack(drv, "FS W header")?;
    drv.write(&fsw)?;
    expect_ack(drv, "FS W payload")?;

    // 5b. If `ESC w` warm-up scenario: poll `FS F` once (observes FSF_STATUS_WU = 0x02), verify `FS G`
    // rejects with error bit `0x80`, then poll `FS F` until warm-up clears before retrying `FS G`.
    if scenario.warmup_polls > 0 && !scenario.warmup_on_lamp_a2 {
        drv.write(&[FS, b'F'])?;
        let mut st = [0u8; 16];
        drv.read(&mut st)?;
        replies.extend_from_slice(&st);
        if (st[0] & 0x02) == 0 {
            return Err(format!("warmup scenario: expected FSF_STATUS_WU (0x02), got 0x{:02X}", st[0]));
        }

        // First `FS G` while warming up must return error bit 0x80 in byte 1 and zero block counts.
        drv.write(&[FS, b'G'])?;
        let mut wu_hdr = [0u8; 14];
        drv.read(&mut wu_hdr)?;
        replies.extend_from_slice(&wu_hdr);
        if wu_hdr[0] != 0x02 || (wu_hdr[1] & 0x80) == 0 {
            return Err(format!("warmup scenario: expected FS G warmup error 0x80, got {:02X?}", wu_hdr));
        }

        // Poll `FS F` until warm-up finishes
        let mut ready = false;
        for _ in 0..16 {
            drv.write(&[FS, b'F'])?;
            drv.read(&mut st)?;
            replies.extend_from_slice(&st);
            if (st[0] & 0x02) == 0 {
                ready = true;
                break;
            }
        }
        if !ready {
            return Err("warmup scenario: FSF_STATUS_WU never cleared".to_string());
        }
    }

    // 6. Start extended scan (`FS G`), handling `epkowa`-style warm-up retry if `1E A2` triggered warm-up
    let mut hdr = [0u8; 14];
    for attempt in 0..=4 {
        drv.write(&[FS, b'G'])?;
        drv.read(&mut hdr)?;
        replies.extend_from_slice(&hdr);
        if hdr[0] != 0x02 {
            return Err(format!("FS G: expected STX (0x02), got 0x{:02X}", hdr[0]));
        }
        if (hdr[1] & 0x80) == 0 {
            break;
        }
        if !scenario.warmup_on_lamp_a2 || attempt == 4 {
            return Err(format!("FS G: scanner reported fatal/warmup error byte 0x{:02X}", hdr[1]));
        }
        // Poll `FS F` until warm-up bit `0x02` clears, just like `epkowa.c` `check_warmup`
        let mut st = [0u8; 16];
        let mut ready = false;
        for _ in 0..16 {
            drv.write(&[FS, b'F'])?;
            drv.read(&mut st)?;
            replies.extend_from_slice(&st);
            if (st[0] & 0x02) == 0 {
                ready = true;
                break;
            }
        }
        if !ready {
            return Err("warmup_on_lamp_a2: FSF_STATUS_WU never cleared".to_string());
        }
    }

    let block_size = u32::from_le_bytes(hdr[2..6].try_into().unwrap()) as usize;
    let num_full_blocks = u32::from_le_bytes(hdr[6..10].try_into().unwrap()) as usize;
    let last_block_size = u32::from_le_bytes(hdr[10..14].try_into().unwrap()) as usize;

    // Match `epkowa.c` (`block_total` does NOT include the final block; always reads `block_total + 1` blocks).
    let total_blocks = num_full_blocks + 1;
    let mut image = Vec::with_capacity(block_size * num_full_blocks + last_block_size);
    let mut cancelled = false;

    for blk_idx in 0..total_blocks {
        let is_last = blk_idx == num_full_blocks;
        let sz = if is_last { last_block_size } else { block_size };
        // FS G block read = `sz` pixel bytes + 1 trailing status byte
        let mut blk = vec![0u8; sz + 1];
        drv.read(&mut blk)?;
        replies.push(blk[sz]);
        image.extend_from_slice(&blk[..sz]);

        if let Some(cancel_at) = scenario.cancel_after_blocks {
            if blk_idx + 1 == cancel_at && blk_idx + 1 < total_blocks {
                drv.write(&[CAN])?;
                expect_ack(drv, "FS G CAN")?;
                cancelled = true;
                break;
            }
        }

        if blk_idx + 1 < total_blocks {
            drv.write(&[ACK])?;
        }
    }

    Ok((image, cancelled))
}

fn execute_legacy_esci_scan(
    drv: &mut dyn EsciDriver,
    scenario: &ScanScenario,
    replies: &mut Vec<u8>,
) -> Result<(Vec<u8>, bool), String> {
    // Query every legacy ESC/I inquiry command and record full replies for bit-exact diffing:
    let _ = read_two_phase(drv, b'!', replies)?; // Push button
    let _ = read_two_phase(drv, b'?', replies)?; // FW identity (28B)
    let _ = read_two_phase(drv, b'I', replies)?; // Legacy identity (19B)
    let _ = read_two_phase(drv, b'i', replies)?; // FBF hardware info (56B)
    let _ = read_two_phase(drv, b'f', replies)?; // Legacy extended status (42B)
    let _ = read_two_phase(drv, b'S', replies)?; // Legacy scan params (45B)

    // ESC F (4-byte legacy status)
    drv.write(&[ESC, b'F'])?;
    let mut esc_f = [0u8; 4];
    drv.read(&mut esc_f)?;
    replies.extend_from_slice(&esc_f);

    // FS S (38-byte extended scan params)
    drv.write(&[FS, b'S'])?;
    let mut fs_s = [0u8; 38];
    drv.read(&mut fs_s)?;
    replies.extend_from_slice(&fs_s);

    // Test `ESC e 1` -> `ESC i` (TPU hardware info 62B) -> `ESC N 1` -> `ESC w` -> `ESC e 0` -> `ESC N 0`
    if scenario.tpu_attached {
        drv.write(&[ESC, b'e'])?;
        expect_ack(drv, "ESC e(1)")?;
        drv.write(&[0x01])?;
        expect_ack(drv, "ESC e(1) payload")?;

        let _ = read_two_phase(drv, b'i', replies)?; // TPU hardware info (62B)

        drv.write(&[ESC, b'N'])?;
        expect_ack(drv, "ESC N(1)")?;
        drv.write(&[0x01])?;
        expect_ack(drv, "ESC N(1) payload")?;
    }

    drv.write(&[ESC, b'w'])?;
    expect_ack(drv, "ESC w")?;

    drv.write(&[ESC, b'e'])?;
    expect_ack(drv, "ESC e(0)")?;
    drv.write(&[scenario.source.option_byte()])?;
    expect_ack(drv, "ESC e(0) payload")?;

    drv.write(&[ESC, b'N'])?;
    expect_ack(drv, "ESC N(0)")?;
    drv.write(&[scenario.source.film_type_byte()])?;
    expect_ack(drv, "ESC N(0) payload")?;

    // Set scan parameters via legacy ESC setters: C, D, R, A, d, Z, t, g
    drv.write(&[ESC, b'C'])?;
    expect_ack(drv, "ESC C")?;
    drv.write(&[scenario.color_mode.esc_byte()])?;
    expect_ack(drv, "ESC C payload")?;

    drv.write(&[ESC, b'D'])?;
    expect_ack(drv, "ESC D")?;
    drv.write(&[scenario.depth])?;
    expect_ack(drv, "ESC D payload")?;

    drv.write(&[ESC, b'R'])?;
    expect_ack(drv, "ESC R")?;
    let mut r_pay = [0u8; 4];
    r_pay[0..2].copy_from_slice(&(scenario.x_dpi as u16).to_le_bytes());
    r_pay[2..4].copy_from_slice(&(scenario.y_dpi as u16).to_le_bytes());
    drv.write(&r_pay)?;
    expect_ack(drv, "ESC R payload")?;

    drv.write(&[ESC, b'A'])?;
    expect_ack(drv, "ESC A")?;
    let mut a_pay = [0u8; 8];
    a_pay[0..2].copy_from_slice(&(scenario.x_offset as u16).to_le_bytes());
    a_pay[2..4].copy_from_slice(&(scenario.y_offset as u16).to_le_bytes());
    a_pay[4..6].copy_from_slice(&(scenario.width as u16).to_le_bytes());
    a_pay[6..8].copy_from_slice(&(scenario.height as u16).to_le_bytes());
    drv.write(&a_pay)?;
    expect_ack(drv, "ESC A payload")?;

    drv.write(&[ESC, b'd'])?;
    expect_ack(drv, "ESC d")?;
    drv.write(&[scenario.block_lines])?;
    expect_ack(drv, "ESC d payload")?;

    drv.write(&[ESC, b'Z'])?;
    expect_ack(drv, "ESC Z")?;
    drv.write(&[scenario.gamma_mode])?;
    expect_ack(drv, "ESC Z payload")?;

    drv.write(&[ESC, b't'])?;
    expect_ack(drv, "ESC t")?;
    drv.write(&[scenario.threshold])?;
    expect_ack(drv, "ESC t payload")?;

    if !scenario.init_param_speed1 {
        drv.write(&[ESC, b'g'])?;
        expect_ack(drv, "ESC g")?;
        drv.write(&[scenario.scan_speed_mode])?;
        expect_ack(drv, "ESC g payload")?;
    }

    // Start legacy scan (`ESC G`) and read multi-block stream
    drv.write(&[ESC, b'G'])?;
    let mut image = Vec::new();
    loop {
        let mut hdr = [0u8; 6];
        drv.read(&mut hdr)?;
        replies.extend_from_slice(&hdr);
        if hdr[0] != 0x02 {
            return Err(format!("ESC G: expected STX (0x02), got 0x{:02X}", hdr[0]));
        }
        if (hdr[1] & 0x80) != 0 {
            return Err(format!("ESC G: scanner reported error byte 0x{:02X}", hdr[1]));
        }
        let bpl = u16::from_le_bytes([hdr[2], hdr[3]]) as usize;
        let lines = u16::from_le_bytes([hdr[4], hdr[5]]) as usize;
        let mut blk = vec![0u8; bpl * lines];
        drv.read(&mut blk)?;
        image.extend_from_slice(&blk);
        if (hdr[1] & 0x20) != 0 {
            break;
        }
        drv.write(&[ACK])?;
    }

    Ok((image, false))
}

/// Exercise all non-dead service/factory ESC/I commands (`ESC #`, `0xB1`, `0xC9..0xE2`, `0x0C`, `0x19`)
/// plus `SYMBOL_481` legacy `ESC e`/`ESC R`/`ESC A` max-area clamping, recording every reply byte.
fn exercise_service_suite(drv: &mut dyn EsciDriver, replies: &mut Vec<u8>) -> Result<(), String> {
    // 1. Read param block via `FS S` so we can craft an exact valid `ESC #` unlock challenge
    drv.write(&[FS, b'S'])?;
    let mut fss = [0u8; 38];
    drv.read(&mut fss)?;
    replies.extend_from_slice(&fss);

    const KEY8: [u8; 8] = [129, 121, 249, 68, 151, 26, 93, 54];
    const KEY5: [u8; 5] = [198, 48, 184, 83, 156];
    let mut valid_challenge = [0u8; 32];
    for i in 0..32usize {
        // Inverse of: v1 = b.rotate_right(3) ^ KEY8[i & 7]; v2 = v1.rotate_right(5) ^ KEY5[i % 5]
        let v1 = (fss[i] ^ KEY5[i % 5]).rotate_left(5);
        valid_challenge[i] = (v1 ^ KEY8[i & 7]).rotate_left(3);
    }

    // `ESC #` valid unlock -> ACK
    drv.write(&[ESC, b'#'])?;
    expect_ack(drv, "ESC # valid hdr")?;
    drv.write(&valid_challenge)?;
    let mut b1 = [0u8; 1];
    drv.read(&mut b1)?;
    replies.push(b1[0]);

    // `ESC #` invalid unlock -> NAK
    let mut bad_challenge = valid_challenge;
    bad_challenge[0] ^= 0xFF;
    drv.write(&[ESC, b'#'])?;
    expect_ack(drv, "ESC # bad hdr")?;
    drv.write(&bad_challenge)?;
    drv.read(&mut b1)?;
    replies.push(b1[0]);

    // Reset clean option byte after bad `ESC #` (which sets param_block[26]=1)
    drv.write(&[ESC, b'@'])?;
    expect_ack(drv, "ESC @ post-#")?;

    // 2. `ESC 0xB1` (`SYMBOL_727` stub -> int_write returns 0 / Err)
    let b1_ok = drv.write(&[ESC, 0xB1]).is_ok();
    replies.push(u8::from(b1_ok));

    // 3. `ESC 0xCD` (no-op) and `ESC 0xCE` (ACK)
    drv.write(&[ESC, 0xCD])?;
    drv.write(&[ESC, 0xCE])?;
    drv.read(&mut b1)?;
    replies.push(b1[0]);

    // 4. `ESC 0xC9` (24B calibration telemetry) and `ESC 0xCA` (12B calibration telemetry)
    for (cmd, body_len) in [(0xC9u8, 24usize), (0xCAu8, 12usize)] {
        drv.write(&[ESC, cmd])?;
        let mut hdr = [0u8; 4];
        drv.read(&mut hdr)?;
        replies.extend_from_slice(&hdr);
        let mut body = vec![0u8; body_len];
        drv.read(&mut body)?;
        replies.extend_from_slice(&body);
    }

    // 5. `ESC 0xDD` (20B "World Wide          " region string)
    drv.write(&[ESC, 0xDD])?;
    let mut hdr4 = [0u8; 4];
    drv.read(&mut hdr4)?;
    replies.extend_from_slice(&hdr4);
    let mut region = [0u8; 20];
    drv.read(&mut region)?;
    replies.extend_from_slice(&region);

    // 6. `ESC 0xD2` (3-plane 256B user gamma read) & `ESC 0xD3` (3-plane 8192B HW gamma read)
    for (cmd, plen) in [(0xD2u8, 256usize), (0xD3u8, 8192usize)] {
        drv.write(&[ESC, cmd])?;
        for plane in 0..3 {
            let mut ph = [0u8; 4];
            drv.read(&mut ph)?;
            replies.extend_from_slice(&ph);
            let mut pb = vec![0u8; plen];
            drv.read(&mut pb)?;
            // Record first 64 bytes + simple checksum of full plane to keep reply buffer compact yet exact
            replies.extend_from_slice(&pb[..64]);
            let mut crc = 0u32;
            for &x in &pb {
                crc = crc.wrapping_mul(31).wrapping_add(x as u32);
            }
            replies.extend_from_slice(&crc.to_le_bytes());
            if plane < 2 {
                drv.write(&[ACK])?;
            }
        }
    }

    // 7. `ESC 0xD4` & `ESC 0xD5` (10B meta + 192B body)
    for cmd in [0xD4u8, 0xD5u8] {
        drv.write(&[ESC, cmd])?;
        let mut meta = [0u8; 10];
        drv.read(&mut meta)?;
        replies.extend_from_slice(&meta);
        let mut body = vec![0u8; 192];
        drv.read(&mut body)?;
        replies.extend_from_slice(&body);
    }

    // 8. `ESC 0xD6` (6B meta + 36B phase 1 + 72B phase 2)
    drv.write(&[ESC, 0xD6])?;
    let mut meta6 = [0u8; 6];
    drv.read(&mut meta6)?;
    replies.extend_from_slice(&meta6);
    let mut b36 = [0u8; 36];
    drv.read(&mut b36)?;
    replies.extend_from_slice(&b36);
    let mut b72 = [0u8; 72];
    drv.read(&mut b72)?;
    replies.extend_from_slice(&b72);

    // 9. `ESC 0xD7` (1B service flag)
    drv.write(&[ESC, 0xD7])?;
    expect_ack(drv, "ESC 0xD7")?;
    drv.write(&[0x01])?;
    drv.read(&mut b1)?;
    replies.push(b1[0]);

    // 10. `ESC 0xD8` + `ESC 0xD9` (read all 4 address branches: FBF EEPROM, TPU EEPROM+1E89, 1E97, SRAM 0x09)
    for (addr, len) in [
        (0x00FF_FBF0u32, 10u16),
        (0x00FF_FBD0u32, 24u16),
        (0x00FF_FBC0u32, 28u16),
        (0x0010_0000u32, 16u16),
    ] {
        drv.write(&[ESC, 0xD8])?;
        expect_ack(drv, "ESC 0xD8")?;
        let mut d8 = [0u8; 6];
        d8[0..4].copy_from_slice(&addr.to_le_bytes());
        d8[4..6].copy_from_slice(&len.to_le_bytes());
        drv.write(&d8)?;
        expect_ack(drv, "ESC 0xD8 payload")?;

        drv.write(&[ESC, 0xD9])?;
        drv.read(&mut hdr4)?;
        replies.extend_from_slice(&hdr4);
        let mut data = vec![0u8; len as usize];
        drv.read(&mut data)?;
        replies.extend_from_slice(&data);
    }

    // 11. `ESC 0xD8` + `ESC 0xDA` (write `0x00FFFBC0` -> `1E 96` and SRAM `0x00100000` -> `1E 84` type 0x09) + readback
    {
        // Write 16 bytes to SRAM 0x00100000 and read back via `ESC 0xD9`
        drv.write(&[ESC, 0xD8])?;
        expect_ack(drv, "ESC 0xD8 sram w")?;
        let mut d8 = [0u8; 6];
        d8[0..4].copy_from_slice(&0x0010_0000u32.to_le_bytes());
        d8[4..6].copy_from_slice(&16u16.to_le_bytes());
        drv.write(&d8)?;
        expect_ack(drv, "ESC 0xD8 sram w payload")?;

        let pat: Vec<u8> = (0..16).map(|i| 0x50 + i).collect();
        drv.write(&[ESC, 0xDA])?;
        expect_ack(drv, "ESC 0xDA sram")?;
        drv.write(&pat)?;
        drv.read(&mut b1)?;
        replies.push(b1[0]);

        drv.write(&[ESC, 0xD9])?;
        drv.read(&mut hdr4)?;
        replies.extend_from_slice(&hdr4);
        let mut rb = [0u8; 16];
        drv.read(&mut rb)?;
        replies.extend_from_slice(&rb);

        // Write 28 bytes to `0x00FFFBC0` (`1E 96`) and read back via `ESC 0xD9` (`1E 97`)
        drv.write(&[ESC, 0xD8])?;
        expect_ack(drv, "ESC 0xD8 1e96")?;
        d8[0..4].copy_from_slice(&0x00FF_FBC0u32.to_le_bytes());
        d8[4..6].copy_from_slice(&28u16.to_le_bytes());
        drv.write(&d8)?;
        expect_ack(drv, "ESC 0xD8 1e96 payload")?;

        let mut cs28 = [0u8; 28];
        for i in 0..7 {
            cs28[i * 4..i * 4 + 4].copy_from_slice(&4000u32.to_le_bytes());
        }
        drv.write(&[ESC, 0xDA])?;
        expect_ack(drv, "ESC 0xDA 1e96")?;
        drv.write(&cs28)?;
        drv.read(&mut b1)?;
        replies.push(b1[0]);
    }

    // 12. `ESC 0xDE` (1B), `ESC 0xE1` (6B raw RTC), `ESC 0xE2` (2B selector -> 4B counter)
    drv.write(&[ESC, 0xDE])?;
    expect_ack(drv, "ESC 0xDE")?;
    drv.write(&[0x01])?;
    drv.read(&mut b1)?;
    replies.push(b1[0]);

    drv.write(&[ESC, 0xE1])?;
    expect_ack(drv, "ESC 0xE1")?;
    drv.write(&[0x0B, 0x00, 0x10, 0x20, 0x00, 0x00])?;
    drv.read(&mut b1)?;
    replies.push(b1[0]);

    drv.write(&[ESC, 0xE2])?;
    expect_ack(drv, "ESC 0xE2")?;
    drv.write(&0x000Bu16.to_le_bytes())?;
    let mut e2 = [0u8; 4];
    drv.read(&mut e2)?;
    replies.extend_from_slice(&e2);

    // 13. Single-byte `0x0C` (`FF` -> NAK) and `0x19` (`EM` -> int_write returns 0)
    drv.write(&[0x0Cu8])?;
    drv.read(&mut b1)?;
    replies.push(b1[0]);
    let em_ok = drv.write(&[0x19u8]).is_ok();
    replies.push(u8::from(em_ok));

    // 14. Legacy `ESC e` + `ESC R` + `ESC A` (`SYMBOL_481` max-area clamping check)
    drv.write(&[ESC, b'e'])?;
    expect_ack(drv, "ESC e(1)")?;
    drv.write(&[1u8])?;
    expect_ack(drv, "ESC e(1) payload")?;
    drv.write(&[ESC, b'R'])?;
    expect_ack(drv, "ESC R(400)")?;
    let mut r400 = [0u8; 4];
    r400[0..2].copy_from_slice(&400u16.to_le_bytes());
    r400[2..4].copy_from_slice(&400u16.to_le_bytes());
    drv.write(&r400)?;
    expect_ack(drv, "ESC R(400) payload")?;
    // TPU max width at 400 dpi is trunc(400 * 270 / 100) = 1080; requesting 1200 must NAK!
    drv.write(&[ESC, b'A'])?;
    expect_ack(drv, "ESC A oob")?;
    let mut a_oob = [0u8; 8];
    a_oob[4..6].copy_from_slice(&1200u16.to_le_bytes());
    a_oob[6..8].copy_from_slice(&16u16.to_le_bytes());
    drv.write(&a_oob)?;
    drv.read(&mut b1)?;
    replies.push(b1[0]);
    // Requesting 1080 (within TPU bounds) must ACK!
    drv.write(&[ESC, b'A'])?;
    expect_ack(drv, "ESC A ok")?;
    let mut a_ok = [0u8; 8];
    a_ok[4..6].copy_from_slice(&1080u16.to_le_bytes());
    a_ok[6..8].copy_from_slice(&16u16.to_le_bytes());
    drv.write(&a_ok)?;
    drv.read(&mut b1)?;
    replies.push(b1[0]);

    // Reset back to clean defaults for the main scan
    drv.write(&[ESC, b'@'])?;
    expect_ack(drv, "ESC @ post-service")?;
    Ok(())
}

/// Exercise `SYMBOL_706` / `SYMBOL_707` 3-plane factory shading strip capture (`ESC 0xCB/D1/E5/E6`).
fn execute_factory_strip_capture(
    drv: &mut dyn EsciDriver,
    scenario: &ScanScenario,
    strip_cmd: u8,
    replies: &mut Vec<u8>,
) -> Result<Vec<u8>, String> {
    // Select source via `ESC e` so FBF / TPU / TPU IR branches of `SYMBOL_707` are exercised
    drv.write(&[ESC, b'e'])?;
    expect_ack(drv, "ESC e strip")?;
    drv.write(&[scenario.source.option_byte()])?;
    expect_ack(drv, "ESC e strip payload")?;

    drv.write(&[ESC, strip_cmd])?;
    let mut all_planes = Vec::new();
    for plane in 0..3 {
        let mut hdr = [0u8; 4];
        drv.read(&mut hdr)?;
        replies.extend_from_slice(&hdr);
        if hdr[0] != 0x02 {
            return Err(format!("factory strip 0x{:02X} plane {}: bad STX 0x{:02X}", strip_cmd, plane, hdr[0]));
        }
        let plen = u16::from_le_bytes([hdr[2], hdr[3]]) as usize;
        let mut buf = vec![0u8; plen];
        drv.read(&mut buf)?;
        all_planes.extend_from_slice(&buf);
        if plane < 2 {
            drv.write(&[ACK])?;
        }
    }
    Ok(all_planes)
}
