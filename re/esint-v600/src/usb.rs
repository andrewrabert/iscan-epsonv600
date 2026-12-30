//! USB Bulk transport abstraction, ROM bootloader firmware uploader (`esfwA1.bin`),
//! and typed `0x1B` / `0x1E` wire commands for the Epson Perfection V600 (GT-X820).

use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

#[inline]
pub fn debug_enabled() -> bool {
    env::var_os("ESINT_DEBUG").is_some()
}

/// Hardware settling sleep matching `libesintA1`'s `SYMBOL_819(ms)` (`usleep(ms * 1000)`).
/// Enabled by default for physical hardware safety; set `ESINT_NO_SLEEP=1` only for fast mock runs.
pub fn hw_sleep_ms(ms: u64) {
    if ms == 0 {
        return;
    }
    if env::var_os("ESINT_NO_SLEEP").as_deref() == Some(std::ffi::OsStr::new("1")) {
        return;
    }
    thread::sleep(Duration::from_millis(ms));
}

pub const BULK_READ_CHUNK: usize = 0xC800; // 51,200 bytes
pub const SRAM_WRITE_CHUNK: usize = 0xFFF0; // 65,520 bytes

/// Low-level USB bulk transport trait (no USB control transfers are used by GT-X820).
pub trait UsbTransport {
    fn write_bulk(&mut self, data: &[u8]) -> Result<usize, String>;
    fn read_bulk(&mut self, buf: &mut [u8]) -> Result<usize, String>;
}

/// Typed `0x1B` / `0x1E` wire protocol client over a [`UsbTransport`].
pub struct V600Usb {
    transport: Box<dyn UsbTransport>,
    /// Cached `1E 11` CCD mode byte (skip redundant writes like `SYMBOL_779`).
    pub cached_ccd_mode: Option<u8>,
    /// Cached `1E 31` AFE offsets & gains (skip redundant writes like `SYMBOL_894`).
    pub cached_afe: Option<([u16; 3], [u8; 3])>,
    /// Cached `1E 21` CCD time fields (skip redundant writes like `SYMBOL_778`).
    pub cached_ccd_time: Option<[u32; 8]>,
    /// Cached `1E 84` type 7 TG table (skip redundant uploads like `SYMBOL_782`).
    pub cached_tg_table: Option<[u8; 256]>,
    /// Last active AFE state (mirrors `stADC`).
    pub afe_offsets: [u16; 3],
    pub afe_gains: [u8; 3],
    debug_t0: Instant,
    last_cmd: (u8, u8),
}

impl V600Usb {
    pub fn new(transport: Box<dyn UsbTransport>) -> Self {
        Self {
            transport,
            cached_ccd_mode: None,
            cached_afe: None,
            cached_ccd_time: None,
            cached_tg_table: None,
            afe_offsets: [0x0080; 3],
            afe_gains: [0; 3],
            debug_t0: Instant::now(),
            last_cmd: (0, 0),
        }
    }

    pub fn invalidate_caches(&mut self) {
        self.cached_ccd_mode = None;
        self.cached_afe = None;
        self.cached_ccd_time = None;
        self.cached_tg_table = None;
    }

    pub fn write_all(&mut self, data: &[u8]) -> Result<(), String> {
        let mut off = 0;
        while off < data.len() {
            let n = self.transport.write_bulk(&data[off..])?;
            if n == 0 {
                return Err(format!("USB write returned 0 (wrote {}/{})", off, data.len()));
            }
            off += n;
        }
        Ok(())
    }

    pub fn read_exact(&mut self, buf: &mut [u8]) -> Result<(), String> {
        let mut off = 0;
        while off < buf.len() {
            let n = self.transport.read_bulk(&mut buf[off..]).map_err(|e| {
                format!(
                    "{} (after {:02X} {:02X}, read {}/{}B at t={}ms)",
                    e,
                    self.last_cmd.0,
                    self.last_cmd.1,
                    off,
                    buf.len(),
                    self.debug_t0.elapsed().as_millis()
                )
            })?;
            if n == 0 {
                return Err(format!(
                    "USB read returned 0 (after {:02X} {:02X}, read {}/{}B)",
                    self.last_cmd.0,
                    self.last_cmd.1,
                    off,
                    buf.len()
                ));
            }
            off += n;
        }
        Ok(())
    }

    pub fn read_u8(&mut self) -> Result<u8, String> {
        let mut b = [0u8; 1];
        self.read_exact(&mut b)?;
        Ok(b[0])
    }

    /// Read `total_len` bytes in chunks of at most `BULK_READ_CHUNK` (51,200 bytes).
    pub fn read_bulk_chunked(&mut self, dst: &mut [u8]) -> Result<(), String> {
        let mut off = 0;
        while off < dst.len() {
            let take = (dst.len() - off).min(BULK_READ_CHUNK);
            self.read_exact(&mut dst[off..off + take])?;
            off += take;
        }
        Ok(())
    }

    /// Send `[0x1B, opcode]` and optionally read 1-byte header ACK.
    fn send_1b(&mut self, opcode: u8, header_ack: bool) -> Result<(), String> {
        self.last_cmd = (0x1B, opcode);
        if debug_enabled() && opcode != 0x03 {
            eprintln!(
                "[esint-v600 {:>6}ms] USB -> 1B {:02X}",
                self.debug_t0.elapsed().as_millis(),
                opcode
            );
        }
        self.write_all(&[0x1B, opcode])?;
        if header_ack {
            let ack = self.read_u8()?;
            if ack == 0x15 {
                return Err(format!("1B {:02X} returned NAK", opcode));
            }
        }
        Ok(())
    }

    /// Send `[0x1E, opcode]` and optionally read 1-byte header ACK.
    fn send_1e(&mut self, opcode: u8, header_ack: bool) -> Result<(), String> {
        self.last_cmd = (0x1E, opcode);
        if debug_enabled() {
            eprintln!(
                "[esint-v600 {:>6}ms] USB -> 1E {:02X}",
                self.debug_t0.elapsed().as_millis(),
                opcode
            );
        }
        self.write_all(&[0x1E, opcode])?;
        if header_ack {
            let ack = self.read_u8()?;
            if ack == 0x15 {
                return Err(format!("1E {:02X} returned NAK", opcode));
            }
        }
        Ok(())
    }

    // =========================================================================
    // 0x1B commands & ROM Bootloader
    // =========================================================================

    /// `1B 03`: Read 2-byte scanner status `[s0, s1]`.
    pub fn cmd_status(&mut self) -> Result<[u8; 2], String> {
        self.send_1b(0x03, false)?;
        let mut resp = [0u8; 2];
        self.read_exact(&mut resp)?;
        Ok(resp)
    }

    /// Poll `1B 03` until `(s0 & 0x42) == 0`.
    pub fn wait_ready(&mut self) -> Result<[u8; 2], String> {
        for _ in 0..100_000 {
            let st = self.cmd_status()?;
            if (st[0] & 0x42) == 0 {
                return Ok(st);
            }
        }
        Err("wait_ready timed out".to_string())
    }

    /// Check boot status via `1B 03`; if firmware is not running (`(s0 & 0x10) == 0`),
    /// load `esfwA1.bin` from `ISCAN_FW_DIR` (or `/usr/share/iscan`), recompute the 8-bit
    /// wrapping sum, upload via `1B 06`, and start execution via `1B 16 0x80`.
    pub fn ensure_firmware_loaded(&mut self) -> Result<(), String> {
        let st = self.cmd_status()?;
        if (st[0] & 0x10) != 0 {
            return Ok(());
        }

        let fw_path = resolve_firmware_path()?;
        let file_bytes = fs::read(&fw_path)
            .map_err(|e| format!("failed to read firmware {}: {}", fw_path.display(), e))?;
        self.upload_firmware_bytes(&file_bytes)
    }

    /// Check boot status via `1B 03`; if firmware is not running (`(s0 & 0x10) == 0`),
    /// upload the provided `esfwA1.bin` image bytes and start MCU execution.
    /// Returns `Ok(true)` if firmware was uploaded, or `Ok(false)` if it was already running.
    pub fn ensure_firmware_loaded_bytes(&mut self, file_bytes: &[u8]) -> Result<bool, String> {
        let st = self.cmd_status()?;
        if (st[0] & 0x10) != 0 {
            return Ok(false);
        }
        self.upload_firmware_bytes(file_bytes)?;
        Ok(true)
    }

    /// Unconditionally upload an `esfwA1.bin` image (256-byte `EDLA` header + 64 KiB S1C33
    /// SRAM payload + 1-byte trailer overwritten with 8-bit wrapping sum) via `1B 06` and
    /// start execution via `1B 16 0x80`.
    pub fn upload_firmware_bytes(&mut self, file_bytes: &[u8]) -> Result<(), String> {
        if file_bytes.len() <= 0x100 {
            return Err(format!(
                "firmware image too small ({} bytes; expected > 256)",
                file_bytes.len()
            ));
        }

        let upload_len = (file_bytes.len() - 0x100).min(0x10001);
        if upload_len < 2 {
            return Err("firmware payload too small".to_string());
        }
        let payload = &file_bytes[0x100..0x100 + upload_len - 1];
        let checksum: u8 = payload.iter().fold(0u8, |acc, &b| acc.wrapping_add(b));

        // 1. Enter download mode: 1B 06 -> 1B ACK
        self.send_1b(0x06, true)?;
        // 2. Send total upload length (payload + 1 checksum byte) as u32 LE
        self.write_all(&(upload_len as u32).to_le_bytes())?;
        // 3. Send payload (65,536 bytes)
        self.write_all(payload)?;
        // 4. Send checksum byte -> read 1B ACK
        self.write_all(&[checksum])?;
        let ack = self.read_u8()?;
        if ack != 0x06 {
            return Err(format!("firmware upload checksum NAK: 0x{:02X}", ack));
        }
        // 5. Jump to SRAM firmware: 1B 16 -> ACK -> [0x80] -> ACK
        self.send_1b(0x16, true)?;
        self.write_all(&[0x80])?;
        let ack = self.read_u8()?;
        if ack != 0x06 {
            return Err(format!("firmware start (1B 16) NAK: 0x{:02X}", ack));
        }
        // 6. Verify firmware active
        let st2 = self.cmd_status()?;
        if (st2[0] & 0x10) == 0 {
            return Err(format!(
                "firmware did not activate after upload (status={:02X?})",
                st2
            ));
        }
        self.invalidate_caches();
        Ok(())
    }

    /// `1B 13`: Read 28-byte firmware identity string.
    pub fn cmd_read_identity(&mut self) -> Result<[u8; 28], String> {
        self.send_1b(0x13, false)?;
        let mut resp = [0u8; 28];
        self.read_exact(&mut resp)?;
        Ok(resp)
    }

    /// `1B 20`: Write 8-bit value to 24-bit scanner address space.
    pub fn cmd_write_reg8(&mut self, addr: u32, val: u8) -> Result<(), String> {
        self.send_1b(0x20, true)?;
        let a = addr.to_le_bytes();
        self.write_all(&[a[0], a[1], a[2], val])?;
        let st = self.read_u8()?;
        if st == 0x15 {
            return Err(format!("1B 20 addr=0x{:06X} returned NAK", addr));
        }
        Ok(())
    }

    /// `1B 21`: Write 16-bit LE value to 24-bit scanner address space.
    pub fn cmd_write_reg16(&mut self, addr: u32, val: u16) -> Result<(), String> {
        self.send_1b(0x21, true)?;
        let a = addr.to_le_bytes();
        let v = val.to_le_bytes();
        self.write_all(&[a[0], a[1], a[2], v[0], v[1]])?;
        let st = self.read_u8()?;
        if st == 0x15 {
            return Err(format!("1B 21 addr=0x{:06X} returned NAK", addr));
        }
        Ok(())
    }

    /// `1B 22`: Write 32-bit LE value to 24-bit scanner address space.
    pub fn cmd_write_reg32(&mut self, addr: u32, val: u32) -> Result<(), String> {
        self.send_1b(0x22, true)?;
        let a = addr.to_le_bytes();
        let v = val.to_le_bytes();
        self.write_all(&[a[0], a[1], a[2], v[0], v[1], v[2], v[3]])?;
        let st = self.read_u8()?;
        if st == 0x15 {
            return Err(format!("1B 22 addr=0x{:06X} returned NAK", addr));
        }
        Ok(())
    }

    /// `1B 23`: Read 8-bit value from 24-bit scanner address space.
    pub fn cmd_read_reg8(&mut self, addr: u32) -> Result<u8, String> {
        self.send_1b(0x23, true)?;
        let a = addr.to_le_bytes();
        self.write_all(&[a[0], a[1], a[2]])?;
        self.read_u8()
    }

    /// `1B 24`: Read 16-bit LE value from 24-bit scanner address space.
    pub fn cmd_read_reg16(&mut self, addr: u32) -> Result<u16, String> {
        self.send_1b(0x24, true)?;
        let a = addr.to_le_bytes();
        self.write_all(&[a[0], a[1], a[2]])?;
        let mut resp = [0u8; 2];
        self.read_exact(&mut resp)?;
        Ok(u16::from_le_bytes(resp))
    }

    /// `1B 25`: Read 32-bit LE value from 24-bit scanner address space.
    pub fn cmd_read_reg32(&mut self, addr: u32) -> Result<u32, String> {
        self.send_1b(0x25, true)?;
        let a = addr.to_le_bytes();
        self.write_all(&[a[0], a[1], a[2]])?;
        let mut resp = [0u8; 4];
        self.read_exact(&mut resp)?;
        Ok(u32::from_le_bytes(resp))
    }

    /// `1B 40`: Hardware/firmware reset.
    pub fn cmd_reset(&mut self) -> Result<(), String> {
        self.send_1b(0x40, true)?;
        self.invalidate_caches();
        Ok(())
    }

    // =========================================================================
    // 0x1E commands
    // =========================================================================

    /// `1E 01`: Program 12-byte stepper motor motion profile (`stMotor_Control`).
    pub fn cmd_set_motor_ctrl(
        &mut self,
        total_steps: u32,
        lead_in_steps: u16,
        accel_idx_max: u16,
        decel_idx_max: u16,
        flags: u8,
    ) -> Result<(), String> {
        self.send_1e(0x01, true)?;
        let mut pkt = [0u8; 12];
        pkt[0..4].copy_from_slice(&total_steps.to_le_bytes());
        pkt[4..6].copy_from_slice(&lead_in_steps.to_le_bytes());
        pkt[6..8].copy_from_slice(&accel_idx_max.to_le_bytes());
        pkt[8..10].copy_from_slice(&decel_idx_max.to_le_bytes());
        pkt[10] = flags;
        pkt[11] = 0;
        if debug_enabled() {
            eprintln!(
                "[esint-v600 {:>6}ms]   1E 01 motor_ctrl steps={} lead={} accel={} decel={} flags=0x{:02X}",
                self.debug_t0.elapsed().as_millis(),
                total_steps, lead_in_steps, accel_idx_max, decel_idx_max, flags
            );
        }
        self.write_all(&pkt)?;
        let _ = self.read_u8()?;
        Ok(())
    }

    /// `1E 04`: Poll firmware auto-cal / motor status (`0`=done, `1`=retry, `2`=busy, `3`=error).
    pub fn cmd_autocal_poll(&mut self) -> Result<u8, String> {
        self.send_1e(0x04, false)?;
        self.read_u8()
    }

    /// `1E 05`: Execute configured slew move.
    pub fn cmd_exec_slew(&mut self) -> Result<(), String> {
        self.send_1e(0x05, true)
    }

    /// `1E 11`: Select CCD binning mode (cached).
    pub fn cmd_set_ccd_mode(&mut self, ccd_mode_idx: u8, high_speed: bool) -> Result<(), String> {
        let val = if high_speed {
            ccd_mode_idx | 0x80
        } else {
            ccd_mode_idx
        };
        if self.cached_ccd_mode == Some(val) {
            return Ok(());
        }
        self.send_1e(0x11, true)?;
        self.write_all(&[val])?;
        let _ = self.read_u8()?;
        self.cached_ccd_mode = Some(val);
        Ok(())
    }

    /// `1E 18`: Cancel active scan (`SYMBOL_562`: sleeps 1000 ms before reading reply).
    pub fn cmd_cancel_scan(&mut self) -> Result<u8, String> {
        self.send_1e(0x18, false)?;
        hw_sleep_ms(1000);
        self.read_u8()
    }

    /// `1E 21`: Program 26-byte CCD timing (`stCCD_Time`) + upload 256-byte TG table (`1E 84` type 7).
    pub fn cmd_set_ccd_time(
        &mut self,
        time_fields: [u32; 8],
        tg_table: &[u8; 256],
    ) -> Result<(), String> {
        if self.cached_ccd_time == Some(time_fields) {
            return Ok(());
        }
        self.send_1e(0x21, true)?;
        let mut pkt = [0u8; 26];
        for (i, &val) in time_fields[0..4].iter().enumerate() {
            let b = val.to_le_bytes();
            pkt[i * 3] = b[0];
            pkt[i * 3 + 1] = b[1];
            pkt[i * 3 + 2] = b[2];
        }
        self.write_all(&pkt)?;
        let _ = self.read_u8()?;
        self.cached_ccd_time = Some(time_fields);

        if self.cached_tg_table.as_ref() != Some(tg_table) {
            self.cmd_sram_write(0x07, 0x0000_0000, tg_table)?;
            self.cached_tg_table = Some(*tg_table);
        }
        Ok(())
    }

    /// `1E 22`: Program 12-byte lamp/LED PWM on-times.
    pub fn cmd_set_lamp_pwm(
        &mut self,
        lamp1_pwm: u32,
        lamp2_pwm: u32,
        tpu_pwm: u32,
        lamp_mode: u8,
        high_speed: bool,
        pice_flag: u8,
    ) -> Result<(), String> {
        self.send_1e(0x22, true)?;
        let mut pkt = [0u8; 12];
        let l1 = lamp1_pwm.to_le_bytes();
        let l2 = lamp2_pwm.to_le_bytes();
        let lt = tpu_pwm.to_le_bytes();
        pkt[0..3].copy_from_slice(&l1[0..3]);
        pkt[3..6].copy_from_slice(&l2[0..3]);
        pkt[6..9].copy_from_slice(&lt[0..3]);
        pkt[9] = lamp_mode;
        pkt[10] = u8::from(high_speed);
        pkt[11] = pice_flag;
        self.write_all(&pkt)?;
        let _ = self.read_u8()?;
        Ok(())
    }

    /// `1E 25`: Select active stepper motor (`0`=FBF, `2`=TPU, `3`=sync FBF+TPU).
    pub fn cmd_select_motor(&mut self, motor_sel: u8) -> Result<(), String> {
        self.send_1e(0x25, true)?;
        self.write_all(&[motor_sel])?;
        let _ = self.read_u8()?;
        Ok(())
    }

    /// `1E 31`: Program 12-byte AFE offsets and PGA gains (cached unless `force == true`).
    pub fn cmd_set_afe(
        &mut self,
        offsets: [u16; 3],
        gains: [u8; 3],
        force: bool,
    ) -> Result<(), String> {
        self.afe_offsets = offsets;
        self.afe_gains = gains;
        if !force && self.cached_afe == Some((offsets, gains)) {
            return Ok(());
        }
        self.send_1e(0x31, true)?;
        let mut pkt = [0u8; 12];
        pkt[0..2].copy_from_slice(&offsets[0].to_le_bytes());
        pkt[2..4].copy_from_slice(&offsets[1].to_le_bytes());
        pkt[4..6].copy_from_slice(&offsets[2].to_le_bytes());
        pkt[8] = gains[0];
        pkt[9] = gains[1];
        pkt[10] = gains[2];
        self.write_all(&pkt)?;
        let _ = self.read_u8()?;
        self.cached_afe = Some((offsets, gains));
        Ok(())
    }

    /// `1E 41`: Program 22-byte ASIC scan window & mode config.
    pub fn cmd_set_scan_cfg(&mut self, pkt: &[u8; 22]) -> Result<(), String> {
        if debug_enabled() {
            let x0 = u16::from_le_bytes([pkt[0], pkt[1]]);
            let x1 = u16::from_le_bytes([pkt[2], pkt[3]]);
            let lines = u32::from_le_bytes([pkt[4], pkt[5], pkt[6], pkt[7]]);
            let blk = u32::from_le_bytes([pkt[18], pkt[19], pkt[20], pkt[21]]);
            eprintln!(
                "[esint-v600 {:>6}ms]   1E 41 x=[{}..{}] lines={} blk={} fmt=0x{:02X} ratio={}/{} sh=0x{:02X} flg=0x{:02X}",
                self.debug_t0.elapsed().as_millis(),
                x0, x1, lines, blk, pkt[8], pkt[9], pkt[10], pkt[11], pkt[17]
            );
        }
        self.send_1e(0x41, true)?;
        self.write_all(pkt)?;
        let _ = self.read_u8()?;
        Ok(())
    }

    /// `1E 42`: Program 24-byte shading pedestals (`3× white_min`, `6× dark_min`, `3× pice_white_min`).
    pub fn cmd_set_shading_pedestals(
        &mut self,
        white_min: [u16; 3],
        dark_min: [u16; 6],
        pice_white_min: [u16; 3],
    ) -> Result<(), String> {
        self.send_1e(0x42, true)?;
        let mut pkt = [0u8; 24];
        for i in 0..3 {
            pkt[i * 2..i * 2 + 2].copy_from_slice(&white_min[i].to_le_bytes());
        }
        for i in 0..6 {
            pkt[6 + i * 2..8 + i * 2].copy_from_slice(&dark_min[i].to_le_bytes());
        }
        for i in 0..3 {
            pkt[18 + i * 2..20 + i * 2].copy_from_slice(&pice_white_min[i].to_le_bytes());
        }
        self.write_all(&pkt)?;
        let _ = self.read_u8()?;
        Ok(())
    }

    /// `1E 43`: Program 18-byte shading target gain multipliers.
    pub fn cmd_set_shading_targets(
        &mut self,
        gain_set1: [u16; 3],
        gain_set2: [u16; 3],
        gain_pice: [u16; 3],
    ) -> Result<(), String> {
        self.send_1e(0x43, true)?;
        let mut pkt = [0u8; 18];
        for i in 0..3 {
            pkt[i * 2..i * 2 + 2].copy_from_slice(&gain_set1[i].to_le_bytes());
            pkt[6 + i * 2..8 + i * 2].copy_from_slice(&gain_set2[i].to_le_bytes());
            pkt[12 + i * 2..14 + i * 2].copy_from_slice(&gain_pice[i].to_le_bytes());
        }
        self.write_all(&pkt)?;
        let _ = self.read_u8()?;
        Ok(())
    }

    /// `1E 45`: Report host-detected calibration error.
    pub fn cmd_report_cal_error(&mut self, code: u8) -> Result<(), String> {
        self.send_1e(0x45, true)?;
        self.write_all(&[code])?;
        let _ = self.read_u8()?;
        Ok(())
    }

    /// `1E 46`: Trigger firmware-side auto-calibration (`12B` payload; poll with `1E 04`).
    pub fn cmd_autocal_trigger(&mut self, mode: u8, ccd_period_us: u32) -> Result<(), String> {
        self.send_1e(0x46, true)?;
        let p = ccd_period_us.to_le_bytes();
        let mut pkt = [0u8; 12];
        pkt[0] = mode;
        pkt[2] = p[0];
        pkt[3] = p[1];
        pkt[4] = p[2];
        self.write_all(&pkt)?;
        let _ = self.read_u8()?;
        Ok(())
    }

    /// `1E 47`: Trigger image/calibration scan (call `wait_ready()` first).
    pub fn cmd_start_scan(&mut self) -> Result<(), String> {
        self.wait_ready()?;
        self.send_1e(0x47, false)
    }

    /// `1E 48`: Trigger `SYMBOL_496` fast-mode main scan (`SYMBOL_821`, call `wait_ready()` first).
    pub fn cmd_start_scan_fast(&mut self) -> Result<(), String> {
        self.wait_ready()?;
        self.send_1e(0x48, false)
    }

    /// `1E 53`: Read 42-byte firmware-stored `stESC_CMD` block.
    pub fn cmd_read_param_block(&mut self) -> Result<[u8; 42], String> {
        self.send_1e(0x53, false)?;
        let mut buf = [0u8; 42];
        self.read_exact(&mut buf)?;
        Ok(buf)
    }

    /// `1E 57`: Write 42-byte `stESC_CMD` block.
    pub fn cmd_write_param_block(&mut self, buf: &[u8; 42]) -> Result<(), String> {
        self.send_1e(0x57, true)?;
        self.write_all(buf)?;
        let _ = self.read_u8()?;
        Ok(())
    }

    /// `1E 5A`: Program 4-byte hardware gamma/exposure scaling mode.
    pub fn cmd_set_exposure_scale(&mut self, mode: u8, ch_scale: [u8; 3]) -> Result<(), String> {
        self.send_1e(0x5A, true)?;
        self.write_all(&[mode, ch_scale[0], ch_scale[1], ch_scale[2]])?;
        let _ = self.read_u8()?;
        Ok(())
    }

    /// `1E 65`: Read 1-byte extended cover/lock status.
    pub fn cmd_ext_cover_status(&mut self) -> Result<u8, String> {
        self.send_1e(0x65, false)?;
        self.read_u8()
    }

    /// `1E 68`: Fast-mode 200/400 dpi query/toggle (`SYMBOL_496`).
    /// Reads 1-byte current state, writes `1` if `0` (sleeping 2000 ms) else `0`, reads 1-byte ACK.
    pub fn cmd_fast_mode_1e68(&mut self) -> Result<(), String> {
        self.send_1e(0x68, false)?;
        let cur = self.read_u8()?;
        let next = u8::from(cur == 0);
        self.write_all(&[next])?;
        if next == 1 {
            hw_sleep_ms(2000);
        }
        let _ = self.read_u8()?;
        Ok(())
    }

    /// `1E 76`: Read 46-byte extended firmware version info.
    pub fn cmd_ext_version(&mut self) -> Result<[u8; 46], String> {
        self.send_1e(0x76, false)?;
        let mut resp = [0u8; 46];
        self.read_exact(&mut resp)?;
        Ok(resp)
    }

    /// `1E 77`: Trigger lamp warm-up.
    pub fn cmd_lamp_warmup(&mut self) -> Result<(), String> {
        self.send_1e(0x77, true)
    }

    /// `1E 89`: Read 4-byte TPU factory home-offset / calibration word (`SYMBOL_608`).
    pub fn cmd_read_tpu_cal_word(&mut self) -> Result<u32, String> {
        self.send_1e(0x89, false)?;
        let mut resp = [0u8; 4];
        self.read_exact(&mut resp)?;
        Ok(u32::from_le_bytes(resp))
    }

    /// `1E 96`: Write 28-byte factory color line-spacing table (`SYMBOL_544` @ `0xFFFBC0`).
    pub fn cmd_write_color_spacing_raw(&mut self, data: &[u8; 28]) -> Result<(), String> {
        self.send_1e(0x96, true)?;
        self.write_all(data)?;
        let _ = self.read_u8()?;
        Ok(())
    }

    /// `1E 97`: Read raw 28-byte factory color line-spacing table (`SYMBOL_543` @ `0xFFFBC0`).
    pub fn cmd_read_color_spacing_raw(&mut self) -> Result<[u8; 28], String> {
        self.send_1e(0x97, false)?;
        let mut resp = [0u8; 28];
        self.read_exact(&mut resp)?;
        Ok(resp)
    }

    /// `1E B0`: Read 28-byte last calibration telemetry block (`SYMBOL_531` / `SYMBOL_532`).
    pub fn cmd_read_cal_telemetry(&mut self) -> Result<[u8; 28], String> {
        self.send_1e(0xB0, false)?;
        let mut resp = [0u8; 28];
        self.read_exact(&mut resp)?;
        Ok(resp)
    }

    /// `1E CE`: Factory maintenance command (`SYMBOL_739`).
    pub fn cmd_service_ce(&mut self) -> Result<(), String> {
        self.send_1e(0xCE, true)
    }

    /// `1E D4`: Read factory calibration buffer metadata (`sub=0`, 10 B) or data (`sub=1|2`, `len` B).
    pub fn cmd_service_d4(&mut self, sub: u8, read_len: usize) -> Result<Vec<u8>, String> {
        self.send_1e(0xD4, true)?;
        self.write_all(&[sub])?;
        let mut out = vec![0u8; read_len];
        self.read_exact(&mut out)?;
        Ok(out)
    }

    /// `1E D6`: Read factory defect/shading metadata (`sub=0`, 6 B) or payload (`sub=1|2`).
    /// Note: `SYMBOL_540` phase 2 writes 2 bytes (`[0x02, 0x00]`) matching `mov $2, %edx` @ `0x1942c`.
    pub fn cmd_service_d6(&mut self, sub: u8, read_len: usize) -> Result<Vec<u8>, String> {
        self.send_1e(0xD6, true)?;
        if sub == 2 {
            self.write_all(&[0x02, 0x00])?;
        } else {
            self.write_all(&[sub])?;
        }
        let mut out = vec![0u8; read_len];
        self.read_exact(&mut out)?;
        Ok(out)
    }

    /// `1E DE`: Write 1-byte factory transport/power control (`SYMBOL_546`).
    pub fn cmd_service_de(&mut self, val: u8) -> Result<(), String> {
        self.send_1e(0xDE, true)?;
        self.write_all(&[val])?;
        let _ = self.read_u8()?;
        Ok(())
    }

    /// `1E E1`: Write raw 6-byte RTC / counter payload (`SYMBOL_547`).
    pub fn cmd_write_rtc_raw(&mut self, payload: &[u8; 6]) -> Result<(), String> {
        self.wait_ready()?;
        self.send_1e(0xE1, true)?;
        self.write_all(payload)?;
        let _ = self.read_u8()?;
        Ok(())
    }

    /// `1E E2`: Read 4-byte RTC / counter value for 2-byte selector (`SYMBOL_548`).
    pub fn cmd_read_rtc_counter(&mut self, selector: u16) -> Result<[u8; 4], String> {
        self.wait_ready()?;
        self.send_1e(0xE2, true)?;
        self.write_all(&selector.to_le_bytes())?;
        let mut resp = [0u8; 4];
        self.read_exact(&mut resp)?;
        Ok(resp)
    }

    /// `1E 83`: Read `len` bytes from scanner SRAM.
    pub fn cmd_sram_read(&mut self, mem_type: u8, addr: u32, len: usize) -> Result<Vec<u8>, String> {
        self.send_1e(0x83, true)?;
        let a = addr.to_le_bytes();
        let l = (len as u32).to_le_bytes();
        self.write_all(&[mem_type, a[0], a[1], a[2], a[3], l[0], l[1], l[2]])?;
        let mut out = vec![0u8; len];
        self.read_exact(&mut out)?;
        Ok(out)
    }

    /// `1E 84`: Write bytes to scanner SRAM in chunks of at most `0xFFF0` bytes.
    pub fn cmd_sram_write(&mut self, mem_type: u8, addr: u32, data: &[u8]) -> Result<(), String> {
        if debug_enabled() {
            eprintln!(
                "[esint-v600 {:>6}ms]   1E 84 type=0x{:02X} addr=0x{:08X} len={}",
                self.debug_t0.elapsed().as_millis(),
                mem_type, addr, data.len()
            );
        }
        self.send_1e(0x84, true)?;
        let a = addr.to_le_bytes();
        let l = (data.len() as u32).to_le_bytes();
        self.write_all(&[mem_type, a[0], a[1], a[2], a[3], l[0], l[1], l[2]])?;
        let mut off = 0;
        while off < data.len() {
            let take = (data.len() - off).min(SRAM_WRITE_CHUNK);
            self.write_all(&data[off..off + take])?;
            off += take;
        }
        let st = self.read_u8()?;
        if st == 0x15 {
            return Err(format!("1E 84 type={} addr=0x{:08X} NAK", mem_type, addr));
        }
        Ok(())
    }

    /// `1E 84` helper for `u16` slices (encoded little-endian).
    pub fn cmd_sram_write_u16(
        &mut self,
        mem_type: u8,
        addr: u32,
        words: &[u16],
    ) -> Result<(), String> {
        let mut bytes = Vec::with_capacity(words.len() * 2);
        for &w in words {
            bytes.extend_from_slice(&w.to_le_bytes());
        }
        self.cmd_sram_write(mem_type, addr, &bytes)
    }

    /// `1E 85`: Read front-panel button state.
    pub fn cmd_read_button(&mut self) -> Result<u8, String> {
        self.send_1e(0x85, false)?;
        self.read_u8()
    }

    /// `1E 86`: Read FBF and TPU carriage step counters `(fbf_pos, tpu_pos)`.
    pub fn cmd_read_carriage_pos(&mut self) -> Result<(u16, u16), String> {
        self.send_1e(0x86, false)?;
        let mut resp = [0u8; 4];
        self.read_exact(&mut resp)?;
        Ok((
            u16::from_le_bytes([resp[0], resp[1]]),
            u16::from_le_bytes([resp[2], resp[3]]),
        ))
    }

    /// Read FBF carriage step counter matching `SYMBOL_848(this, 0)`:
    /// uses `1E 86` when TPU is attached, or `1B 25 0x37F844` when FBF-only.
    pub fn read_fbf_pos(&mut self, tpu_attached: bool) -> Result<u32, String> {
        if tpu_attached {
            let (fbf, _) = self.cmd_read_carriage_pos()?;
            Ok(fbf as u32)
        } else {
            self.cmd_read_reg32(0x0037_F844)
        }
    }

    /// `1E 87 00`: Read 10-byte FBF EEPROM calibration block.
    pub fn cmd_read_fbf_eeprom(&mut self) -> Result<[u8; 10], String> {
        self.send_1e(0x87, true)?;
        self.write_all(&[0x00])?;
        let mut resp = [0u8; 10];
        self.read_exact(&mut resp)?;
        Ok(resp)
    }

    /// `1E 87 01`: Read 18-byte TPU fiducial calibration block.
    pub fn cmd_read_tpu_fiducial(&mut self) -> Result<[u8; 18], String> {
        self.send_1e(0x87, true)?;
        self.write_all(&[0x01])?;
        let mut resp = [0u8; 18];
        self.read_exact(&mut resp)?;
        Ok(resp)
    }

    /// `1E 88`: Persist 18-byte TPU fiducial marks to device.
    pub fn cmd_write_tpu_fiducial(&mut self, data: &[u8; 18]) -> Result<(), String> {
        self.send_1e(0x88, true)?;
        self.write_all(data)?;
        let _ = self.read_u8()?;
        Ok(())
    }

    /// `1E 89`: Read stored TPU home offset.
    pub fn cmd_read_tpu_home(&mut self) -> Result<u32, String> {
        self.send_1e(0x89, false)?;
        let mut resp = [0u8; 4];
        self.read_exact(&mut resp)?;
        Ok(u32::from_le_bytes(resp))
    }

    /// `1E 8A`: Set stored TPU home offset (u32 LE; firmware reads low u16).
    pub fn cmd_write_tpu_home(&mut self, offset: u32) -> Result<(), String> {
        self.send_1e(0x8A, true)?;
        self.write_all(&offset.to_le_bytes())?;
        let _ = self.read_u8()?;
        Ok(())
    }

    /// `1E 92`: Read current active AFE offsets & gains.
    pub fn cmd_read_active_afe(&mut self) -> Result<([u16; 3], [u8; 3]), String> {
        self.send_1e(0x92, false)?;
        let mut resp = [0u8; 16];
        self.read_exact(&mut resp)?;
        let offsets = [
            u16::from_le_bytes([resp[0], resp[1]]),
            u16::from_le_bytes([resp[2], resp[3]]),
            u16::from_le_bytes([resp[4], resp[5]]),
        ];
        let gains = [resp[8], resp[9], resp[10]];
        self.afe_offsets = offsets;
        self.afe_gains = gains;
        Ok((offsets, gains))
    }

    /// `1E 93`: Read firmware fast-calibration preset cache (`preset_id ∈ {0,2,3,4}`).
    pub fn cmd_read_cal_preset(&mut self, preset_id: u8) -> Result<([u16; 3], [u8; 3], u32), String> {
        self.send_1e(0x93, true)?;
        self.write_all(&[preset_id])?;
        let mut resp = [0u8; 16];
        self.read_exact(&mut resp)?;
        let offsets = [
            u16::from_le_bytes([resp[0], resp[1]]),
            u16::from_le_bytes([resp[2], resp[3]]),
            u16::from_le_bytes([resp[4], resp[5]]),
        ];
        let gains = [resp[8], resp[9], resp[10]];
        let exp = u32::from_le_bytes([resp[11], resp[12], resp[13], resp[14]]);
        Ok((offsets, gains, exp))
    }

    /// `1E 97`: Read 7 × u32 LE factory CCD color line-spacing table.
    pub fn cmd_read_color_spacing(&mut self) -> Result<[u32; 7], String> {
        self.wait_ready()?;
        self.send_1e(0x97, false)?;
        let mut resp = [0u8; 28];
        self.read_exact(&mut resp)?;
        let mut out = [0u32; 7];
        for i in 0..7 {
            out[i] = u32::from_le_bytes(resp[i * 4..i * 4 + 4].try_into().unwrap());
        }
        Ok(out)
    }

    /// `1E A1`: Read lamp & cover status byte.
    pub fn cmd_lamp_status(&mut self) -> Result<u8, String> {
        self.send_1e(0xA1, false)?;
        self.read_u8()
    }

    /// `1E A2`: Control illumination source.
    pub fn cmd_lamp(&mut self, cmd: u8) -> Result<(), String> {
        self.send_1e(0xA2, true)?;
        self.write_all(&[cmd])?;
        let _ = self.read_u8()?;
        Ok(())
    }

    /// `1E A8`: Read 13-byte factory lamp-intensity reference calibration record.
    pub fn cmd_read_factory_lamp_cal(&mut self) -> Result<[u8; 13], String> {
        self.send_1e(0xA8, false)?;
        let mut resp = [0u8; 13];
        self.read_exact(&mut resp)?;
        Ok(resp)
    }

    /// `1E E1`: Set scanner RTC hour counter (epoch 2002-01-01, 4-year wrap).
    pub fn cmd_set_rtc(&mut self) -> Result<(), String> {
        self.wait_ready()?;
        let mut ts = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs() as i64)
            .unwrap_or(0);
        if ts >= 0x03C2_6700 {
            ts -= 0x03C2_6700;
        }
        let hours = ((ts % 0x0786_1F80) / 3600 + 24) as u32;
        let hb = hours.to_le_bytes();
        self.send_1e(0xE1, true)?;
        self.write_all(&[0x0B, 0x00, hb[0], hb[1], hb[2], hb[3]])?;
        let _ = self.read_u8()?;
        Ok(())
    }

    /// `1E FA`: Return FBF carriage to home sensor.
    pub fn cmd_home_fbf(&mut self) -> Result<(), String> {
        self.send_1e(0xFA, true)
    }
}

fn resolve_firmware_path() -> Result<PathBuf, String> {
    let dir = env::var("ISCAN_FW_DIR").unwrap_or_else(|_| "/usr/share/iscan".to_string());
    let candidate = Path::new(&dir).join("esfwA1.bin");
    if candidate.exists() {
        return Ok(candidate);
    }
    Err(format!(
        "firmware file esfwA1.bin not found in '{}'",
        dir
    ))
}
