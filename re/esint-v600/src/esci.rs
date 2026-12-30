//! ESC/I (`ESC`/`FS`) state machine compatible with `epkowa` and `libesintA1.so.2.0.1`.

use crate::calibrate::*;
use crate::pipeline::*;
use crate::service::*;
use crate::tables::*;
use crate::timing::*;
use crate::usb::{UsbTransport, V600Usb};

const ACK: u8 = 0x06;
const NAK: u8 = 0x15;
const CAN: u8 = 0x18;
const ESC: u8 = 0x1B;
const FS: u8 = 0x1C;
const STX: u8 = 0x02;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EsciState {
    Idle,
    SendAckBeforePayload { prefix: u8, cmd: u8 },
    RecvPayload { prefix: u8, cmd: u8 },
    SendReply,
    SendTwoPhaseHeader,
    SendTwoPhaseBody,
    ScanHeader,
    ScanBlockData,
    ScanWaitAck,
    ScanCancelAck,
    // Service / factory sub-protocol states (`ESC 0xCB..0xE6`)
    ServicePlaneHeader,
    ServicePlaneBody,
    ServicePlaneWaitAck,
    ServiceD4Phase0 { is_d5: bool },
    ServiceD4Phase1 { is_d5: bool, data_len: usize },
    ServiceD6Phase0,
    ServiceD6Phase1 { n_times_m: usize },
    ServiceD6Phase2 { n_times_m: usize },
    ServiceE2Read { selector: u16 },
}

/// Complete ESC/I interpreter state machine driving a GT-X820 / V600 over [`V600Usb`].
pub struct EsciInterpreter {
    pub usb: V600Usb,
    state: EsciState,
    reply_buf: Vec<u8>,
    reply_pos: usize,
    two_phase_hdr: [u8; 4],
    two_phase_body: Vec<u8>,

    // Session state
    session_booted: bool,
    tpu_attached: bool,
    param_block: [u8; 42],
    user_gamma_luts: [[u8; 256]; 3],
    gamma_codes: [u8; 3],
    disable_shading: bool,
    flags_28: u8,
    warmup_req: u8,
    warmup_active: bool,
    fatal_error: bool,
    tpu_ir_mode6: bool,
    last_status: [u8; 2],

    // Active scan state
    pipeline: Option<ScanPipeline>,
    blocks_remaining: u32,
    is_fs_scan: bool,
    scan_error: bool,

    // Legacy max-area tracking (`SYMBOL_481`) & factory service state (`SYMBOL_531`–`550`, `706`–`707`)
    max_area_w: u32,
    max_area_h: u32,
    last_streak_thresh: [u32; 3],
    service_unlocked: u8,
    service_flag_2b: u8,
    service_mem_addr: u32,
    service_mem_len: u16,
    service_cmd: u8,
    service_plane_idx: u8,
    service_strip_buf: Vec<u8>,
    service_strip_w: usize,
}

impl EsciInterpreter {
    pub fn new(transport: Box<dyn UsbTransport>) -> Result<Self, String> {
        let mut usb = V600Usb::new(transport);
        // Boot firmware immediately during `int_init` (matches `SYMBOL_643` / `SYMBOL_523`)
        usb.ensure_firmware_loaded()?;

        let mut linear = [0u8; 256];
        for i in 0..256 {
            linear[i] = i as u8;
        }
        let mut param_block = [0u8; 42];
        // Default ESC/I parameters
        param_block[0..4].copy_from_slice(&400u32.to_le_bytes());
        param_block[4..8].copy_from_slice(&400u32.to_le_bytes());
        param_block[24] = 0x13;
        param_block[25] = 8;
        param_block[29] = 3;
        param_block[33] = 0x80;

        Ok(Self {
            usb,
            state: EsciState::Idle,
            reply_buf: Vec::new(),
            reply_pos: 0,
            two_phase_hdr: [0u8; 4],
            two_phase_body: Vec::new(),
            session_booted: false,
            tpu_attached: true,
            param_block,
            user_gamma_luts: [linear; 3],
            gamma_codes: [10, 10, 10],
            disable_shading: false,
            flags_28: 0,
            warmup_req: 0,
            warmup_active: false,
            fatal_error: false,
            tpu_ir_mode6: false,
            last_status: [0x10, 0x00],
            pipeline: None,
            blocks_remaining: 0,
            is_fs_scan: true,
            scan_error: false,
            max_area_w: 0,
            max_area_h: 0,
            last_streak_thresh: [0; 3],
            service_unlocked: 0,
            service_flag_2b: 0,
            service_mem_addr: 0,
            service_mem_len: 0,
            service_cmd: 0,
            service_plane_idx: 0,
            service_strip_buf: Vec::new(),
            service_strip_w: 0,
        })
    }

    fn ensure_session_init(&mut self) -> Result<(), String> {
        if self.session_booted {
            return Ok(());
        }
        self.session_booted = true;
        let st = self.usb.cmd_status()?;
        if (st[0] & 0x10) == 0 {
            return Err("firmware not active".to_string());
        }
        let _ = self.usb.wait_ready()?;
        self.param_block = self.usb.cmd_read_param_block()?;
        let st2 = self.usb.cmd_status()?;
        self.last_status = st2;
        self.tpu_attached = (st2[1] & 0x07) == 1;
        self.usb.cmd_set_rtc()?;
        Ok(())
    }

    /// Compute the 1-byte legacy ESC/I status byte (`SYMBOL_605`).
    /// Never queries `1B 03` while a scan stream is active (`self.pipeline.is_some()`),
    /// matching `DAT_003587bc != 0` in `libesintA1.so`.
    fn query_legacy_status_byte(&mut self) -> Result<u8, String> {
        if self.pipeline.is_none() {
            self.last_status = self.usb.cmd_status()?;
        }
        let st = self.last_status;
        let mut b = 0x02u8;
        if (st[0] & 0x80) != 0 {
            b |= 0x80;
            self.fatal_error = true;
        } else {
            self.fatal_error = false;
        }
        if (st[1] & 0x03) != 0 {
            b |= 0x10;
        }
        Ok(b)
    }

    fn queue_two_phase(&mut self, status_byte: u8, body: Vec<u8>) {
        self.queue_two_phase_len(status_byte, body.len() as u16, body);
    }

    fn queue_two_phase_len(&mut self, status_byte: u8, hdr_len: u16, body: Vec<u8>) {
        let len = hdr_len.to_le_bytes();
        self.two_phase_hdr = [STX, status_byte, len[0], len[1]];
        self.two_phase_body = body;
        self.state = EsciState::SendTwoPhaseHeader;
    }

    /// Recompute default/max scan area (`SYMBOL_481`) when `ESC e` or `ESC R` updates option/DPI.
    fn recompute_max_area(&mut self, caller_prefix: u8) {
        self.param_block[8..12].copy_from_slice(&0u32.to_le_bytes());
        self.param_block[12..16].copy_from_slice(&0u32.to_le_bytes());
        let is_tpu = matches!(self.param_block[26], 1 | 3 | 4);
        let (bed_h, bed_w) = if is_tpu {
            (954.0_f64, 270.0_f64)
        } else {
            (1170.0_f64, 850.0_f64)
        };
        let x_dpi = u32::from_le_bytes(self.param_block[0..4].try_into().unwrap()).max(1);
        let y_dpi = u32::from_le_bytes(self.param_block[4..8].try_into().unwrap()).max(1);
        let raw_w = ((x_dpi as f64 * bed_w) / 100.0).trunc() as u32;
        let depth = self.param_block[25];
        let color = self.param_block[24];

        let w = if caller_prefix == ESC {
            if depth <= 7 {
                let c = if raw_w > 0xFFF8 { 0xFFF8 } else { raw_w & 0xFFF8 };
                c.min(0xE0D0)
            } else if depth <= 15 {
                if color == 0x13 {
                    raw_w.min(0x5550)
                } else {
                    0xE0D0
                }
            } else if color == 0x13 {
                raw_w.min(0x2AA8)
            } else {
                0x7FF8
            }
        } else {
            (raw_w & 0xFFFF).min(0xE0D0)
        };

        let raw_h = ((y_dpi as f64 * bed_h) / 100.0 + 32.0 / (2400.0 / (y_dpi as f64))).trunc() as u32;
        let h = if caller_prefix == ESC {
            raw_h.min(0xFFFF)
        } else {
            raw_h
        };
        self.max_area_w = w;
        self.max_area_h = h;
        self.param_block[16..20].copy_from_slice(&w.to_le_bytes());
        self.param_block[20..24].copy_from_slice(&h.to_le_bytes());
    }

    pub fn write(&mut self, data: &[u8]) -> Result<(), String> {
        self.ensure_session_init()?;
        if data.is_empty() {
            return Ok(());
        }

        match self.state {
            EsciState::Idle => self.handle_command(data),
            EsciState::ScanWaitAck => {
                if data[0] == ACK {
                    self.state = if self.is_fs_scan {
                        EsciState::ScanBlockData
                    } else {
                        EsciState::ScanHeader
                    };
                    Ok(())
                } else if data[0] == CAN {
                    let _ = self.usb.cmd_cancel_scan();
                    self.pipeline = None;
                    self.blocks_remaining = 0;
                    self.state = EsciState::ScanCancelAck;
                    Ok(())
                } else {
                    self.handle_command(data)
                }
            }
            EsciState::ServicePlaneWaitAck => {
                if data[0] == ACK {
                    // `0xD2`/`0xD3` iterate `1 -> 0 -> 2` (G, R, B);
                    // `0xCB`/`0xD1`/`0xE5`/`0xE6` iterate `0 -> 1 -> 2` (R, G, B).
                    self.service_plane_idx = if matches!(self.service_cmd, 0xD2 | 0xD3) {
                        match self.service_plane_idx {
                            1 => 0,
                            0 => 2,
                            _ => 2,
                        }
                    } else {
                        match self.service_plane_idx {
                            0 => 1,
                            1 => 2,
                            _ => 2,
                        }
                    };
                    self.state = EsciState::ServicePlaneHeader;
                    Ok(())
                } else {
                    self.state = EsciState::Idle;
                    self.handle_command(data)
                }
            }
            EsciState::RecvPayload { prefix, cmd } => self.handle_payload(prefix, cmd, data),
            _ => self.handle_command(data),
        }
    }

    pub fn read(&mut self, buf: &mut [u8]) -> Result<(), String> {
        match self.state {
            EsciState::SendAckBeforePayload { prefix, cmd } => {
                if !buf.is_empty() {
                    buf[0] = ACK;
                }
                self.state = EsciState::RecvPayload { prefix, cmd };
                Ok(())
            }
            EsciState::SendReply => {
                let avail = self.reply_buf.len().saturating_sub(self.reply_pos);
                let n = buf.len().min(avail);
                buf[..n].copy_from_slice(&self.reply_buf[self.reply_pos..self.reply_pos + n]);
                if n < buf.len() {
                    buf[n..].fill(0);
                }
                self.reply_pos += n;
                if self.reply_pos >= self.reply_buf.len() {
                    self.reply_buf.clear();
                    self.reply_pos = 0;
                    self.state = EsciState::Idle;
                }
                Ok(())
            }
            EsciState::SendTwoPhaseHeader => {
                let n = buf.len().min(4);
                buf[..n].copy_from_slice(&self.two_phase_hdr[..n]);
                if n < buf.len() {
                    buf[n..].fill(0);
                }
                self.state = EsciState::SendTwoPhaseBody;
                Ok(())
            }
            EsciState::SendTwoPhaseBody => {
                let n = buf.len().min(self.two_phase_body.len());
                buf[..n].copy_from_slice(&self.two_phase_body[..n]);
                if n < buf.len() {
                    buf[n..].fill(0);
                }
                self.two_phase_body.clear();
                self.state = EsciState::Idle;
                Ok(())
            }
            EsciState::ScanCancelAck => {
                if !buf.is_empty() {
                    buf[0] = ACK;
                }
                self.state = EsciState::Idle;
                Ok(())
            }
            EsciState::ScanHeader => {
                let hdr = self.build_scan_header()?;
                let n = buf.len().min(hdr.len());
                buf[..n].copy_from_slice(&hdr[..n]);
                if self.scan_error || self.warmup_active || self.fatal_error || self.blocks_remaining == 0 {
                    self.pipeline = None;
                    self.blocks_remaining = 0;
                    self.state = EsciState::Idle;
                } else {
                    self.state = EsciState::ScanBlockData;
                }
                Ok(())
            }
            EsciState::ScanBlockData => {
                let Some(ref mut pipe) = self.pipeline else {
                    return Err("no active scan pipeline".to_string());
                };
                let is_last = self.blocks_remaining <= 1;
                let lines_to_read = if is_last {
                    pipe.ctx().host_last_block_lines as usize
                } else {
                    pipe.ctx().host_block_lines as usize
                };
                let line_bytes = pipe.ctx().host_out_line_bytes;
                let expected_pixel_bytes = lines_to_read * line_bytes;

                let mut off = 0usize;
                for _ in 0..lines_to_read {
                    if let Some(line) = pipe.next_host_line(&mut self.usb)? {
                        let take = line.len().min(buf.len().saturating_sub(off));
                        buf[off..off + take].copy_from_slice(&line[..take]);
                        off += take;
                    }
                }
                // Trailing 1-byte block status (0x00 = OK) for FS G
                if self.is_fs_scan && expected_pixel_bytes < buf.len() {
                    buf[expected_pixel_bytes] = 0x00;
                }

                self.blocks_remaining = self.blocks_remaining.saturating_sub(1);
                if self.blocks_remaining == 0 {
                    self.pipeline = None;
                    self.state = EsciState::Idle;
                } else {
                    self.state = EsciState::ScanWaitAck;
                }
                Ok(())
            }
            EsciState::ServicePlaneHeader => {
                let st_b = self.query_legacy_status_byte()?;
                let plane_bits = match self.service_plane_idx {
                    0 => 0x08u8,
                    1 => 0x04u8,
                    _ => 0x2Cu8,
                };
                let st = (st_b & 0xF3) | plane_bits;
                let len: u16 = match self.service_cmd {
                    0xD2 => 0x0100,
                    0xD3 => 0x2000,
                    _ => {
                        let opt = self.param_block[26];
                        if opt == 3 {
                            0x21C0
                        } else if matches!(opt, 1 | 4) {
                            0x4380
                        } else {
                            0xD480
                        }
                    }
                };
                let lb = len.to_le_bytes();
                let hdr = [STX, st, lb[0], lb[1]];
                let n = buf.len().min(4);
                buf[..n].copy_from_slice(&hdr[..n]);
                if n < buf.len() {
                    buf[n..].fill(0);
                }
                self.state = EsciState::ServicePlaneBody;
                Ok(())
            }
            EsciState::ServicePlaneBody => {
                let idx = self.service_plane_idx as usize;
                let body = match self.service_cmd {
                    0xD2 => self.usb.cmd_sram_read(0x03, SERVICE_D2_GAMMA_ADDRS[idx], 0x100)?,
                    0xD3 => self.usb.cmd_sram_read(0x02, SERVICE_D3_GAMMA_ADDRS[idx], 0x2000)?,
                    0xCB | 0xD1 | 0xE5 | 0xE6 => {
                        if idx == 0 {
                            let (mode, lamp) = match self.service_cmd {
                                0xCB => (1u8, 0x0Au8),
                                0xD1 => (0u8, 0x0Au8),
                                0xE5 => (1u8, 0x01u8),
                                _ => (1u8, 0x08u8),
                            };
                            let (planar, w) = capture_factory_shading_strip(
                                &mut self.usb,
                                &self.param_block,
                                self.tpu_attached,
                                mode,
                                lamp,
                                self.last_streak_thresh,
                            )?;
                            self.service_strip_buf = planar;
                            self.service_strip_w = w;
                            self.service_strip_buf[..w].to_vec()
                        } else if idx == 1 {
                            let w = self.service_strip_w;
                            self.service_strip_buf[w..2 * w].to_vec()
                        } else {
                            let w = self.service_strip_w;
                            let out = self.service_strip_buf[2 * w..3 * w].to_vec();
                            self.service_strip_buf.clear();
                            self.service_strip_w = 0;
                            out
                        }
                    }
                    _ => Vec::new(),
                };
                let n = buf.len().min(body.len());
                buf[..n].copy_from_slice(&body[..n]);
                if n < buf.len() {
                    buf[n..].fill(0);
                }
                self.state = if self.service_plane_idx == 2 {
                    EsciState::Idle
                } else {
                    EsciState::ServicePlaneWaitAck
                };
                Ok(())
            }
            EsciState::ServiceD4Phase0 { is_d5 } => {
                let hdr = self.usb.cmd_service_d4(0, 10)?;
                let w = u16::from_le_bytes([hdr[0], hdr[1]]) as u32;
                let h = u16::from_le_bytes([hdr[2], hdr[3]]) as u32;
                let bpp = hdr[4] as u32;
                let ch = hdr[5] as u32;
                let data_len = ((w * h * bpp * ch) >> 3) as usize;
                let n = buf.len().min(hdr.len());
                buf[..n].copy_from_slice(&hdr[..n]);
                if n < buf.len() {
                    buf[n..].fill(0);
                }
                self.state = EsciState::ServiceD4Phase1 { is_d5, data_len };
                Ok(())
            }
            EsciState::ServiceD4Phase1 { is_d5, data_len } => {
                let sub = if is_d5 { 2 } else { 1 };
                let body = self.usb.cmd_service_d4(sub, data_len)?;
                let n = buf.len().min(body.len());
                buf[..n].copy_from_slice(&body[..n]);
                if n < buf.len() {
                    buf[n..].fill(0);
                }
                self.state = EsciState::Idle;
                Ok(())
            }
            EsciState::ServiceD6Phase0 => {
                let hdr = self.usb.cmd_service_d6(0, 6)?;
                let n_cnt = u16::from_le_bytes([hdr[0], hdr[1]]) as usize;
                let m_cnt = hdr[2] as usize;
                let n_times_m = n_cnt * m_cnt;
                let n = buf.len().min(hdr.len());
                buf[..n].copy_from_slice(&hdr[..n]);
                if n < buf.len() {
                    buf[n..].fill(0);
                }
                self.state = EsciState::ServiceD6Phase1 { n_times_m };
                Ok(())
            }
            EsciState::ServiceD6Phase1 { n_times_m } => {
                let body = self.usb.cmd_service_d6(1, n_times_m)?;
                let n = buf.len().min(body.len());
                buf[..n].copy_from_slice(&body[..n]);
                if n < buf.len() {
                    buf[n..].fill(0);
                }
                self.state = EsciState::ServiceD6Phase2 { n_times_m };
                Ok(())
            }
            EsciState::ServiceD6Phase2 { n_times_m } => {
                let body = self.usb.cmd_service_d6(2, n_times_m * 2)?;
                let n = buf.len().min(body.len());
                buf[..n].copy_from_slice(&body[..n]);
                if n < buf.len() {
                    buf[n..].fill(0);
                }
                self.state = EsciState::Idle;
                Ok(())
            }
            EsciState::ServiceE2Read { selector } => {
                let resp = self.usb.cmd_read_rtc_counter(selector)?;
                let n = buf.len().min(4);
                buf[..n].copy_from_slice(&resp[..n]);
                if n < buf.len() {
                    buf[n..].fill(0);
                }
                self.state = EsciState::Idle;
                Ok(())
            }
            _ => {
                buf.fill(0);
                Ok(())
            }
        }
    }

    fn queue_reply(&mut self, bytes: Vec<u8>) {
        self.reply_buf = bytes;
        self.reply_pos = 0;
        self.state = EsciState::SendReply;
    }

    fn handle_command(&mut self, data: &[u8]) -> Result<(), String> {
        if data.len() == 1 {
            match data[0] {
                ACK => {
                    self.state = if self.is_fs_scan {
                        EsciState::ScanBlockData
                    } else {
                        EsciState::ScanHeader
                    };
                    return Ok(());
                }
                CAN => {
                    let _ = self.usb.cmd_cancel_scan();
                    self.pipeline = None;
                    self.blocks_remaining = 0;
                    self.state = EsciState::ScanCancelAck;
                    return Ok(());
                }
                0x0C => {
                    self.queue_reply(vec![NAK]);
                    return Ok(());
                }
                _ => return Err(format!("unexpected 1-byte ESC/I cmd 0x{:02X}", data[0])),
            }
        }

        let prefix = data[0];
        let cmd = data[1];

        match (prefix, cmd) {
            // =================================================================
            // ESC commands
            // =================================================================
            (ESC, b'@') => {
                self.usb.wait_ready()?;
                self.usb.cmd_reset()?;
                self.usb.wait_ready()?;
                self.param_block = self.usb.cmd_read_param_block()?;
                self.disable_shading = false;
                self.flags_28 = 0;
                self.gamma_codes = [10, 10, 10];
                self.warmup_active = false;
                self.fatal_error = false;
                self.tpu_ir_mode6 = false;
                self.queue_reply(vec![ACK]);
                Ok(())
            }
            (ESC, b'!') => {
                // Push-button status (`SYMBOL_604`): Phase 1 = 4B info block, Phase 2 = 1B button
                let st_b = self.query_legacy_status_byte()?;
                let raw = self.usb.cmd_read_button()?;
                let mapped = match raw {
                    1..=4 => raw,
                    _ => 0,
                };
                self.queue_two_phase(st_b, vec![mapped]);
                Ok(())
            }
            (ESC, b'?') => {
                // Firmware identity (`SYMBOL_569`): Phase 1 = 4B info block (len=28), Phase 2 = 1B 13
                let st_b = self.query_legacy_status_byte()?;
                let id = self.usb.cmd_read_identity()?;
                self.queue_two_phase(st_b, id.to_vec());
                Ok(())
            }
            (ESC, b'I') => {
                // Identity (`SYMBOL_565`): Phase 1 = 4B info block (len=19), Phase 2 = 19B
                let st_b = self.query_legacy_status_byte()?;
                let mut r = Vec::with_capacity(19);
                r.extend_from_slice(b"D2");
                for dpi in [400u16, 800, 1600, 3200] {
                    r.push(b'R');
                    r.extend_from_slice(&dpi.to_le_bytes());
                }
                r.push(b'A');
                r.extend_from_slice(&27200u16.to_le_bytes());
                r.extend_from_slice(&37440u16.to_le_bytes());
                self.queue_two_phase(st_b, r);
                Ok(())
            }
            (ESC, b'i') => {
                // Hardware info (`SYMBOL_564`): Phase 1 = 4B info block (56B FBF / 62B TPU / 16B no-TPU)
                let st_b = self.query_legacy_status_byte()?;
                let opt = self.param_block[26];
                let mut r = Vec::new();
                r.extend_from_slice(&6400u16.to_le_bytes());
                r.push(0xAA);
                r.extend_from_slice(&[0u8; 11]);
                if opt == 0 {
                    let xs: &[u16] = &[200, 400, 600, 800, 1200, 1600, 3200, 6400, 0];
                    let ys: &[u16] = &[200, 240, 320, 400, 600, 800, 1200, 1600, 3200, 4800, 6400, 0];
                    for &d in xs {
                        r.extend_from_slice(&d.to_le_bytes());
                    }
                    for &d in ys {
                        r.extend_from_slice(&d.to_le_bytes());
                    }
                } else if self.tpu_attached {
                    let xs: &[u16] = &[100, 200, 300, 400, 600, 800, 1200, 1600, 3200, 6400, 0];
                    let ys: &[u16] = &[120, 240, 320, 400, 520, 800, 1200, 1600, 3200, 4800, 6400, 9600, 0];
                    for &d in xs {
                        r.extend_from_slice(&d.to_le_bytes());
                    }
                    for &d in ys {
                        r.extend_from_slice(&d.to_le_bytes());
                    }
                } else {
                    r.extend_from_slice(&[0u8; 2]);
                }
                self.queue_two_phase(st_b, r);
                Ok(())
            }
            (ESC, b'F') => {
                // Legacy status (`SYMBOL_559` + `SYMBOL_605`): 4 bytes
                let st_b = self.query_legacy_status_byte()?;
                self.queue_reply(vec![STX, st_b, 0, 0]);
                Ok(())
            }
            (ESC, b'f') => {
                // Extended legacy status (`SYMBOL_558`): Phase 1 = 4B info block (len=42), Phase 2 = 42B
                self.usb.wait_ready()?;
                let st_b = self.query_legacy_status_byte()?;
                let st = self.usb.cmd_status()?;
                let ext = self.usb.cmd_ext_cover_status()?;
                let id = self.usb.cmd_read_identity()?;
                let mut r = vec![0u8; 42];
                r[0] = 0x01;
                if (st[0] & 0x80) != 0 {
                    r[0] |= 0x80;
                    self.fatal_error = true;
                } else {
                    if (st[0] & 0x01) != 0 {
                        r[0] |= 0x02;
                        self.warmup_active = true;
                    } else {
                        self.warmup_active = false;
                    }
                    self.fatal_error = false;
                }
                if (ext & 0x10) != 0 {
                    r[0] |= 0x80;
                    self.fatal_error = true;
                }
                if self.tpu_attached {
                    if (ext & 0x02) != 0 {
                        r[0] |= 0x80;
                        self.fatal_error = true;
                    }
                    r[0] |= 0x04;
                    r[6] = if matches!(self.param_block[26], 1 | 3 | 4) {
                        0xC0
                    } else {
                        0x80
                    };
                    r[7..9].copy_from_slice(&0x21C0u16.to_le_bytes());
                    r[9..11].copy_from_slice(&0x7740u16.to_le_bytes());
                }
                r[0x1A..0x22].copy_from_slice(&id[8..16]);
                self.queue_two_phase(st_b, r);
                Ok(())
            }
            (ESC, b'S') => {
                // Legacy read params (`SYMBOL_570`): Phase 1 = 4B info block (len=45), Phase 2 = 45B
                let st_b = self.query_legacy_status_byte()?;
                let p = self.usb.cmd_read_param_block()?;
                let mut r = vec![0u8; 45];
                r[0] = b'C';
                r[1] = p[24];
                r[2] = b'R';
                r[3] = p[0];
                r[4] = p[1];
                r[5] = p[4];
                r[6] = p[5];
                r[7] = b'A';
                r[8] = p[8];
                r[9] = p[9];
                r[10] = p[12];
                r[11] = p[13];
                r[12] = p[16];
                r[13] = p[17];
                r[14] = p[20];
                r[15] = p[21];
                r[16] = b'D';
                r[17] = p[25];
                r[18] = b'B';
                r[19] = p[32];
                r[20] = b'L';
                r[21] = p[30];
                r[22] = b'Z';
                r[23] = p[29];
                r[24] = b'H';
                r[25] = p[39];
                r[26] = p[40];
                r[27] = b'M';
                r[28] = p[31];
                r[29] = b'Q';
                r[30] = p[35];
                r[31] = b'g';
                r[32] = p[27];
                r[33] = b'K';
                r[34] = p[36];
                r[35] = b's';
                r[36] = p[34];
                r[37] = b't';
                r[38] = p[33];
                r[39] = b'd';
                r[40] = p[28];
                r[41] = b'e';
                r[42] = p[26];
                r[43] = b'N';
                r[44] = p[37];
                self.queue_two_phase(st_b, r);
                Ok(())
            }
            (ESC, b'w') => {
                // Warm-up request (`SYMBOL_573`): sets flag consumed by next `ESC e` / `FS W`
                self.warmup_req |= 0x80;
                self.queue_reply(vec![ACK]);
                Ok(())
            }
            (ESC, b'#')
            | (ESC, b'A')
            | (ESC, b'C')
            | (ESC, b'D')
            | (ESC, b'R')
            | (ESC, b'Z')
            | (ESC, b'd')
            | (ESC, b'e')
            | (ESC, b'g')
            | (ESC, b'N')
            | (ESC, b't')
            | (ESC, b'z')
            | (ESC, 0xCC)
            | (ESC, 0xD7)
            | (ESC, 0xD8)
            | (ESC, 0xDA)
            | (ESC, 0xDE)
            | (ESC, 0xE1)
            | (ESC, 0xE2) => {
                self.state = EsciState::SendAckBeforePayload { prefix, cmd };
                Ok(())
            }
            (ESC, 0xB1..=0xBB) => {
                // `SYMBOL_727` logging stub always returns 0 (`int_write` failure)
                Err(format!("unsupported ESC 0x{:02X} (SYMBOL_727)", cmd))
            }
            (ESC, 0xC9) => {
                let st_b = self.query_legacy_status_byte()?;
                let body = read_cal_telemetry_24(&mut self.usb)?;
                self.queue_two_phase(st_b, body.to_vec());
                Ok(())
            }
            (ESC, 0xCA) => {
                let st_b = self.query_legacy_status_byte()?;
                let body = read_cal_telemetry_12(&mut self.usb)?;
                self.queue_two_phase(st_b, body.to_vec());
                Ok(())
            }
            (ESC, 0xCB) | (ESC, 0xD1) | (ESC, 0xE5) | (ESC, 0xE6) => {
                self.service_cmd = cmd;
                self.service_plane_idx = 0;
                self.state = EsciState::ServicePlaneHeader;
                Ok(())
            }
            (ESC, 0xCD) => Ok(()),
            (ESC, 0xCE) => {
                // Matches `0x101f6` -> `0x10313` in `SYMBOL_750`: replies with ACK and returns to Idle
                self.queue_reply(vec![ACK]);
                Ok(())
            }
            (ESC, 0xD2) | (ESC, 0xD3) => {
                self.service_cmd = cmd;
                self.service_plane_idx = 1; // G -> R -> B (`1 -> 0 -> 2`)
                self.state = EsciState::ServicePlaneHeader;
                Ok(())
            }
            (ESC, 0xD4) => {
                self.state = EsciState::ServiceD4Phase0 { is_d5: false };
                Ok(())
            }
            (ESC, 0xD5) => {
                self.state = EsciState::ServiceD4Phase0 { is_d5: true };
                Ok(())
            }
            (ESC, 0xD6) => {
                self.state = EsciState::ServiceD6Phase0;
                Ok(())
            }
            (ESC, 0xD9) => {
                let st_b = self.query_legacy_status_byte()?;
                let body = service_mem_read(&mut self.usb, self.service_mem_addr, self.service_mem_len)?;
                self.queue_two_phase_len(st_b, self.service_mem_len, body);
                Ok(())
            }
            (ESC, 0xDD) => {
                let st_b = self.query_legacy_status_byte()?;
                self.queue_two_phase(st_b, b"World Wide          ".to_vec());
                Ok(())
            }
            (ESC, b'G') => {
                self.is_fs_scan = false;
                self.start_scan()?;
                self.state = EsciState::ScanHeader;
                Ok(())
            }

            // =================================================================
            // FS commands
            // =================================================================
            (FS, b'I') => {
                self.usb.wait_ready()?;
                let id = self.usb.cmd_read_identity()?;
                let mut r = vec![0u8; 80];
                r[0..2].copy_from_slice(b"D2");
                r[4..8].copy_from_slice(&6400u32.to_le_bytes());
                r[8..12].copy_from_slice(&200u32.to_le_bytes());
                r[12..16].copy_from_slice(&6400u32.to_le_bytes());
                r[16..20].copy_from_slice(&31200u32.to_le_bytes());
                r[20..24].copy_from_slice(&54400u32.to_le_bytes());
                r[24..28].copy_from_slice(&74880u32.to_le_bytes());
                // ADF = 0x0
                if self.tpu_attached {
                    r[36..40].copy_from_slice(&17280u32.to_le_bytes());
                    r[40..44].copy_from_slice(&61056u32.to_le_bytes());
                    r[44] = 0x87;
                } else {
                    r[44] = 0x81;
                }
                // Model + version (20 bytes from 1B 13 [8..28])
                r[46..66].copy_from_slice(&id[8..28]);
                r[66] = 16; // input depth
                r[67] = 16; // output depth
                self.queue_reply(r);
                Ok(())
            }
            (FS, b'F') => {
                // Extended status (`SYMBOL_587`)
                self.usb.wait_ready()?;
                let _ = self.query_legacy_status_byte()?;
                let st = self.usb.cmd_status()?;
                if (st[0] & 0xC2) == 0 {
                    let lamp_st = self.usb.cmd_lamp_status()?;
                    self.warmup_req |= lamp_st;
                } else {
                    self.warmup_req = 0;
                }
                let mut r = vec![0u8; 16];
                r[0] = 0x01;
                if (st[0] & 0x80) != 0 {
                    r[0] |= 0x80;
                    self.fatal_error = true;
                } else {
                    if (st[0] & 0x01) != 0 {
                        r[0] |= 0x02;
                        self.warmup_active = true;
                    } else {
                        self.warmup_active = false;
                    }
                    self.fatal_error = false;
                }
                let ext = self.usb.cmd_ext_cover_status()?;
                if (ext & 0x02) != 0 || (ext & 0x10) != 0 {
                    r[0] |= 0x80;
                    self.fatal_error = true;
                }
                if self.tpu_attached {
                    let opt = self.param_block[26];
                    r[2] = if opt == 1 || opt > 2 { 0xC0 } else { 0x80 };
                    if (ext & 0x02) != 0 {
                        r[2] |= 0x21;
                    }
                }
                self.queue_reply(r);
                Ok(())
            }
            (FS, b'S') => {
                self.usb.wait_ready()?;
                let p = self.usb.cmd_read_param_block()?;
                self.queue_reply(p[..38].to_vec());
                Ok(())
            }
            (FS, b'W') => {
                self.state = EsciState::SendAckBeforePayload { prefix, cmd };
                Ok(())
            }
            (FS, b'G') => {
                self.is_fs_scan = true;
                self.start_scan()?;
                self.state = EsciState::ScanHeader;
                Ok(())
            }
            _ => Err(format!("unsupported ESC/I command {:02X} {:02X}", prefix, cmd)),
        }
    }

    /// Apply option selection (`ESC e` / `FS W[0x1A]`, `SYMBOL_557`) including deferred `ESC w` warm-up.
    fn apply_option_select(&mut self, opt: u8, reset_dpi: bool) -> Result<u8, String> {
        let mut reply = ACK;
        self.tpu_ir_mode6 = false;
        match opt {
            0 => {
                if reset_dpi {
                    self.param_block[0..4].copy_from_slice(&100u32.to_le_bytes());
                    self.param_block[4..8].copy_from_slice(&120u32.to_le_bytes());
                }
                self.param_block[26] = 0;
            }
            1 => {
                if self.tpu_attached {
                    if reset_dpi {
                        self.param_block[0..4].copy_from_slice(&100u32.to_le_bytes());
                        self.param_block[4..8].copy_from_slice(&120u32.to_le_bytes());
                    }
                    self.param_block[26] = 1;
                } else {
                    reply = NAK;
                    self.param_block[26] = 0;
                }
            }
            3 | 4 => {
                if self.tpu_attached {
                    if reset_dpi {
                        self.param_block[0..4].copy_from_slice(&100u32.to_le_bytes());
                        self.param_block[4..8].copy_from_slice(&120u32.to_le_bytes());
                    }
                    self.param_block[26] = opt;
                } else {
                    reply = NAK;
                    self.param_block[26] = 0;
                }
            }
            6 => {
                if self.tpu_attached {
                    self.tpu_ir_mode6 = true;
                    if reset_dpi {
                        self.param_block[0..4].copy_from_slice(&100u32.to_le_bytes());
                        self.param_block[4..8].copy_from_slice(&120u32.to_le_bytes());
                    }
                    self.param_block[26] = 3;
                } else {
                    reply = NAK;
                    self.param_block[26] = 0;
                }
            }
            _ => {
                reply = NAK;
            }
        }

        // Deferred `ESC w` lamp warm-up (`SYMBOL_557` lines 78-90)
        if (self.warmup_req & 0x80) != 0 {
            let lamp = self.usb.cmd_lamp_status()? & 3;
            let cur_opt = self.param_block[26];
            let mismatch = ((lamp == 1 || lamp == 3) && matches!(cur_opt, 1 | 3 | 4))
                || ((lamp == 0 || lamp == 2) && cur_opt == 0);
            if mismatch {
                self.usb.cmd_lamp_warmup()?;
            }
        }
        self.warmup_req = 0;
        Ok(reply)
    }

    fn handle_payload(&mut self, prefix: u8, cmd: u8, data: &[u8]) -> Result<(), String> {
        match (prefix, cmd) {
            (FS, b'W') => {
                if data.len() < 39 {
                    self.queue_reply(vec![NAK]);
                    return Ok(());
                }
                // Apply option select (including any pending `ESC w` warm-up), then copy fields.
                let opt_reply = self.apply_option_select(data[26], false)?;
                if opt_reply == NAK {
                    self.queue_reply(vec![NAK]);
                    return Ok(());
                }
                let saved_opt = self.param_block[26];
                // Validate speed mode (`SYMBOL_560` called by `SYMBOL_591`): accept 0 or 1, always store 0.
                if data[27] > 1 {
                    self.queue_reply(vec![NAK]);
                    return Ok(());
                }
                // Validate color mode (`SYMBOL_552`), depth (`SYMBOL_556`), gamma (`SYMBOL_575`), film (`SYMBOL_567`)
                let color = data[24];
                if !matches!(color, 0x00 | 0x10 | 0x12 | 0x13 | 0x20 | 0x30) {
                    self.queue_reply(vec![NAK]);
                    return Ok(());
                }
                let depth = data[25];
                if !matches!(depth, 1 | 8 | 16) {
                    self.queue_reply(vec![NAK]);
                    return Ok(());
                }
                if !matches!(data[29], 3 | 4) {
                    self.queue_reply(vec![NAK]);
                    return Ok(());
                }
                if data[37] > 1 || (data[37] == 1 && !self.tpu_attached) {
                    self.queue_reply(vec![NAK]);
                    return Ok(());
                }
                // Validate DPI (`SYMBOL_568` @ 0x18af5 & 0x18ba8):
                // - TPU IR only allows {800, 1600, 3200}
                // - FBF with x_dpi >= 3200 requires y_dpi >= 400 (`0x18d40`)
                let xd = u32::from_le_bytes(data[0..4].try_into().unwrap());
                let yd = u32::from_le_bytes(data[4..8].try_into().unwrap());
                if saved_opt == 3 && (!matches!(xd, 800 | 1600 | 3200) || !matches!(yd, 800 | 1600 | 3200)) {
                    self.queue_reply(vec![NAK]);
                    return Ok(());
                }
                if saved_opt == 0 && xd >= 3200 && (yd < 400 || (yd % 400) != 0) {
                    self.queue_reply(vec![NAK]);
                    return Ok(());
                }
                // Validate 1-bit width alignment (`SYMBOL_551` + `SYMBOL_492`): depth == 1 requires width % 8 == 0
                let w = u32::from_le_bytes(data[16..20].try_into().unwrap());
                let h = u32::from_le_bytes(data[20..24].try_into().unwrap());
                if w == 0 || h == 0 || (depth == 1 && (w % 8) != 0) {
                    self.queue_reply(vec![NAK]);
                    return Ok(());
                }

                self.param_block[..39].copy_from_slice(&data[..39]);
                self.param_block[26] = saved_opt;
                // `SYMBOL_560` (`ESC g`, called from `FS W`) unconditionally forces param_block[27] = 0
                self.param_block[27] = 0;
                // In TPU IR (`option == 3`), force color_mode `0x20` for single-channel modes (`SYMBOL_552`)
                if saved_opt == 3 && matches!(self.param_block[24], 0x00 | 0x10 | 0x20 | 0x30) {
                    self.param_block[24] = 0x20;
                }
                self.queue_reply(vec![ACK]);
                Ok(())
            }
            (ESC, b'#') => {
                if verify_service_unlock(&mut self.usb, data)? {
                    self.service_unlocked = ACK;
                    self.queue_reply(vec![ACK]);
                } else {
                    self.param_block[26] = 1;
                    self.service_unlocked = NAK;
                    self.queue_reply(vec![NAK]);
                }
                Ok(())
            }
            (ESC, 0xD7) => {
                if let Some(&v) = data.first() {
                    self.service_flag_2b = v;
                }
                self.queue_reply(vec![ACK]);
                Ok(())
            }
            (ESC, 0xD8) if data.len() >= 6 => {
                self.service_mem_addr = u32::from_le_bytes(data[0..4].try_into().unwrap());
                self.service_mem_len = u16::from_le_bytes([data[4], data[5]]);
                self.queue_reply(vec![ACK]);
                Ok(())
            }
            (ESC, 0xDA) => {
                service_mem_write(&mut self.usb, self.service_mem_addr, self.service_mem_len, data)?;
                self.queue_reply(vec![ACK]);
                Ok(())
            }
            (ESC, 0xDE) if !data.is_empty() => {
                self.usb.cmd_service_de(data[0])?;
                self.queue_reply(vec![ACK]);
                Ok(())
            }
            (ESC, 0xE1) if data.len() >= 6 => {
                let payload: [u8; 6] = data[0..6].try_into().unwrap();
                self.usb.cmd_write_rtc_raw(&payload)?;
                self.queue_reply(vec![ACK]);
                Ok(())
            }
            (ESC, 0xE2) if data.len() >= 2 => {
                let selector = u16::from_le_bytes([data[0], data[1]]);
                self.state = EsciState::ServiceE2Read { selector };
                Ok(())
            }
            (ESC, 0xCC) => {
                if let Some(&v) = data.first() {
                    self.disable_shading = (v & 1) != 0;
                    self.flags_28 = v;
                }
                self.queue_reply(vec![ACK]);
                Ok(())
            }
            (ESC, b'z') => {
                if data.len() < 257 {
                    self.queue_reply(vec![NAK]);
                    return Ok(());
                }
                let range: Option<std::ops::Range<usize>> = match data[0] {
                    b'M' | b'm' => Some(0..3),
                    b'R' | b'r' => Some(0..1),
                    b'G' | b'g' => Some(1..2),
                    b'B' | b'b' => Some(2..3),
                    _ => None,
                };
                if let Some(r) = range {
                    let mut lut = [0u8; 256];
                    lut.copy_from_slice(&data[1..257]);
                    let gcode = estimate_gamma_code(&lut);
                    for ch in r {
                        self.user_gamma_luts[ch] = lut;
                        self.gamma_codes[ch] = gcode;
                        self.usb
                            .cmd_sram_write(0x03, SRAM_USER_GAMMA_256_ADDRS[ch], &lut)?;
                    }
                    self.queue_reply(vec![ACK]);
                } else {
                    self.queue_reply(vec![NAK]);
                }
                Ok(())
            }
            (ESC, b'R') if data.len() >= 4 => {
                let xd = u16::from_le_bytes([data[0], data[1]]) as u32;
                let yd = u16::from_le_bytes([data[2], data[3]]) as u32;
                self.param_block[0..4].copy_from_slice(&xd.to_le_bytes());
                self.param_block[4..8].copy_from_slice(&yd.to_le_bytes());
                self.recompute_max_area(ESC);
                self.queue_reply(vec![ACK]);
                Ok(())
            }
            (ESC, b'A') if data.len() >= 8 => {
                let xo = u16::from_le_bytes([data[0], data[1]]) as u32;
                let yo = u16::from_le_bytes([data[2], data[3]]) as u32;
                let w = u16::from_le_bytes([data[4], data[5]]) as u32;
                let h = u16::from_le_bytes([data[6], data[7]]) as u32;
                // `SYMBOL_551` legacy `ESC A` branch (`0x19108`) enforces width % 8 == 0 and `SYMBOL_481` max bounds
                if w == 0
                    || h == 0
                    || (w % 8) != 0
                    || (self.max_area_w > 0 && xo.saturating_add(w) > self.max_area_w)
                    || (self.max_area_h > 0 && yo.saturating_add(h) > self.max_area_h)
                {
                    self.queue_reply(vec![NAK]);
                    return Ok(());
                }
                self.param_block[8..12].copy_from_slice(&xo.to_le_bytes());
                self.param_block[12..16].copy_from_slice(&yo.to_le_bytes());
                self.param_block[16..20].copy_from_slice(&w.to_le_bytes());
                self.param_block[20..24].copy_from_slice(&h.to_le_bytes());
                self.queue_reply(vec![ACK]);
                Ok(())
            }
            (ESC, b'C') if !data.is_empty() => {
                let m = data[0];
                if matches!(m, 0x00 | 0x10 | 0x20 | 0x30) {
                    self.param_block[24] = if self.param_block[26] == 3 { 0x20 } else { m };
                    self.queue_reply(vec![ACK]);
                } else if matches!(m, 0x12 | 0x13) {
                    self.param_block[24] = m;
                    self.queue_reply(vec![ACK]);
                } else {
                    self.queue_reply(vec![NAK]);
                }
                Ok(())
            }
            (ESC, b'D') if !data.is_empty() => {
                let d = data[0];
                if matches!(d, 1 | 8 | 16) {
                    self.param_block[25] = d;
                    self.queue_reply(vec![ACK]);
                } else {
                    self.queue_reply(vec![NAK]);
                }
                Ok(())
            }
            (ESC, b'd') if !data.is_empty() => {
                self.param_block[28] = data[0];
                self.queue_reply(vec![ACK]);
                Ok(())
            }
            (ESC, b'e') if !data.is_empty() => {
                let reply = self.apply_option_select(data[0], true)?;
                if reply == ACK {
                    self.recompute_max_area(ESC);
                }
                self.queue_reply(vec![reply]);
                Ok(())
            }
            (ESC, b'Z') if !data.is_empty() => {
                if matches!(data[0], 3 | 4) {
                    self.param_block[29] = data[0];
                    self.queue_reply(vec![ACK]);
                } else {
                    self.queue_reply(vec![NAK]);
                }
                Ok(())
            }
            (ESC, b't') if !data.is_empty() => {
                self.param_block[33] = data[0];
                self.queue_reply(vec![ACK]);
                Ok(())
            }
            (ESC, b'g') if !data.is_empty() => {
                if data[0] < 2 {
                    self.param_block[27] = 0;
                    self.queue_reply(vec![ACK]);
                } else {
                    self.queue_reply(vec![NAK]);
                }
                Ok(())
            }
            (ESC, b'N') if !data.is_empty() => {
                // Film type (`SYMBOL_567`): 0 = positive, 1 = negative (TPU only)
                if data[0] == 0 {
                    self.param_block[37] = 0;
                    self.queue_reply(vec![ACK]);
                } else if data[0] == 1 && self.tpu_attached {
                    self.param_block[37] = 1;
                    self.queue_reply(vec![ACK]);
                } else {
                    self.queue_reply(vec![NAK]);
                }
                Ok(())
            }
            _ => {
                self.queue_reply(vec![ACK]);
                Ok(())
            }
        }
    }

    fn build_scan_context(&self) -> ScanContext {
        let p = &self.param_block;
        let mut ctx = ScanContext::default();
        ctx.req_x_dpi = u32::from_le_bytes(p[0..4].try_into().unwrap());
        ctx.req_y_dpi = u32::from_le_bytes(p[4..8].try_into().unwrap());
        ctx.x_offset = u32::from_le_bytes(p[8..12].try_into().unwrap());
        ctx.y_offset = u32::from_le_bytes(p[12..16].try_into().unwrap());
        ctx.x_width = u32::from_le_bytes(p[16..20].try_into().unwrap());
        ctx.y_lines = u32::from_le_bytes(p[20..24].try_into().unwrap());
        ctx.color_mode = p[24];
        ctx.req_depth = p[25];
        ctx.option = p[26];
        ctx.scan_speed_mode = p[27];
        ctx.block_lines = p[28] as u16;
        ctx.gamma_mode = if p[29] == 0 { 3 } else { p[29] };
        ctx.threshold = p[33];
        ctx.film_type = p[37];
        ctx.disable_shading = self.disable_shading;
        ctx.flags_28 = self.flags_28;
        ctx.tpu_attached = self.tpu_attached;
        ctx.tpu_ir_mode6 = self.tpu_ir_mode6;
        ctx.gamma_codes = self.gamma_codes;
        ctx.service_flag_2b = self.service_flag_2b;
        ctx.fbf_lamp_cmd = if self.service_flag_2b != 0 {
            match self.service_flag_2b & 0x03 {
                1 => 0x01,
                2 => 0x08,
                _ => 0x0A,
            }
        } else {
            0x0A
        };
        ctx
    }

    /// Execute complete scan preparation, calibration, shading, hardware setup, and `1E 47` trigger.
    fn start_scan(&mut self) -> Result<(), String> {
        self.scan_error = false;
        self.pipeline = None;
        self.blocks_remaining = 0;

        // If a prior `FS F` / `ESC f` or lamp-on reported warm-up active (`this[0xC0] == 1`),
        // abort scan preparation immediately so `FS G` / `ESC G` returns the warm-up error header.
        if self.warmup_active {
            return Ok(());
        }

        // Persist active parameter block to scanner firmware (`SYMBOL_882` -> `1E 57`).
        self.usb.cmd_write_param_block(&self.param_block)?;

        let mut ctx = self.build_scan_context();

        // Check `SYMBOL_496` (`1E 68`) fast 200/400 dpi full-width mode (reachable if `param_block[27] == 1`)
        let is_fast_496 = ctx.option == 0
            && ctx.fbf_lamp_cmd == 0x0A
            && self.param_block[27] == 1
            && ctx.req_depth != 16
            && ((ctx.req_x_dpi == 200
                && ctx.x_width == 0x06A4
                && matches!(ctx.req_y_dpi, 200 | 240))
                || (ctx.req_x_dpi == 400
                    && ctx.x_width == 0x0D48
                    && matches!(ctx.req_y_dpi, 240 | 400)));
        if is_fast_496 {
            self.usb.cmd_fast_mode_1e68()?;
            ctx.fast_mode = true;
        }

        // 1. Resolve scan tables (`SYMBOL_797`)
        resolve_scan_tables(&mut ctx);

        // 2. Illumination / TPU pre-scan positioning
        if ctx.is_tpu {
            tpu_prescan(&mut self.usb, &mut ctx)?;
            // Re-resolve tables after TPU pre-scan (especially IR fiducial alignment)
            resolve_scan_tables(&mut ctx);
        } else {
            // Matches `SYMBOL_494`: read status -> read 1E A1 -> send 1E A2 -> read status (check bit 0x01 warmup)
            let _ = self.usb.cmd_status()?;
            let _ = self.usb.cmd_lamp_status()?;
            self.usb.cmd_lamp(ctx.fbf_lamp_cmd)?;
            let st_after = self.usb.cmd_status()?;
            self.last_status = st_after;
            self.warmup_active = (st_after[0] & 0x01) != 0;
            if self.warmup_active {
                // Matches `SYMBOL_650` @ 0x1b734 -> 0x1b4a8: abort immediately before calibration / 1E 47!
                return Ok(());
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

        // 4. Normalize gamma codes (`SYMBOL_518`) & compute X geometry (`SYMBOL_482`)
        normalize_gamma_codes(&mut ctx);
        compute_x_geometry(&mut ctx);
        self.last_streak_thresh = ctx.streak_thresh;

        // 5. Build initial main_shift (`SYMBOL_471`/`469`/`470`)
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

        // 6. Record pre-calibration FBF carriage position (`DAT_003587c0`, `SYMBOL_848`)
        ctx.cal_base_pos = self.usb.read_fbf_pos(ctx.tpu_attached)?;

        // 7. Run source-specific AFE / shutter / offset calibration (or `1E 93 00` preset in `SYMBOL_496` fast mode)
        if ctx.fast_mode {
            let (offsets, gains, exp_pwm) = self.usb.cmd_read_cal_preset(0)?;
            self.usb.afe_offsets = offsets;
            self.usb.afe_gains = gains;
            ctx.lamp1_pwm = exp_pwm;
            ctx.lamp2_pwm = exp_pwm;
        } else if ctx.is_ir {
            calibrate_tpu_ir(&mut self.usb, &mut ctx)?;
        } else if ctx.is_tpu {
            calibrate_tpu_visible(&mut self.usb, &mut ctx)?;
        } else {
            calibrate_fbf(&mut self.usb, &mut ctx)?;
        }

        // 8. Run dark & white shading calibration (`SYMBOL_812`/`880`/`676`), skipped in `SYMBOL_496` fast mode
        if !ctx.disable_shading && !ctx.fast_mode {
            run_shading(&mut self.usb, &mut ctx)?;
        }

        // 9. Apply TPU Positive gamma scaling if shading was skipped
        if ctx.is_tpu && !ctx.is_ir && ctx.film_type == 0 {
            apply_tpu_pos_gamma_scaling(&mut ctx);
        }

        // 10. Record post-calibration FBF carriage position (`DAT_003587c4`, `SYMBOL_848`)
        ctx.post_cal_pos = self.usb.read_fbf_pos(ctx.tpu_attached)?;

        // 11. Compute L2L config (`1E 97` if needed) & Y geometry (`SYMBOL_480` + `484`)
        let l2l_cfg = compute_l2l_config(&mut self.usb, &mut ctx)?;
        compute_y_geometry(&mut ctx);

        // 12. TPU Negative: ensure main scan uses `tpu_lamp_pwm = shutter_r`
        if ctx.is_tpu && !ctx.is_ir && ctx.film_type == 1 {
            ctx.tpu_lamp_pwm = ctx.tpu_neg_shutters[0];
        }

        // 12b. Apply `ESC 0xD7` (`param_block[0x2b]` bits 2..3) FBF lamp PWM attenuation (`SYMBOL_650` @ 0x1bbf5..0x1c9e0)
        if ctx.is_fbf && self.service_flag_2b != 0 && (self.service_flag_2b & 0x0C) != 0 {
            let pct = match self.service_flag_2b & 0x0C {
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

        // 13. Program main scan hardware (`SYMBOL_807`) and start scan (`1E 48` fast mode, `1E 47` normal)
        let main_req = HwScanRequest::for_main_scan(&ctx);
        let _ = program_scan_hardware(&mut self.usb, &main_req)?;
        if ctx.fast_mode {
            self.usb.cmd_start_scan_fast()?;
        } else {
            self.usb.cmd_start_scan()?;
        }

        self.blocks_remaining = ctx.host_num_blocks;
        self.pipeline = Some(ScanPipeline::new(ctx, l2l_cfg));
        Ok(())
    }

    fn build_scan_header(&mut self) -> Result<Vec<u8>, String> {
        let base_st = self.query_legacy_status_byte()?;
        if self.warmup_active || self.fatal_error || self.scan_error || self.pipeline.is_none() {
            let err_st = base_st | 0x80;
            if self.is_fs_scan {
                return Ok(vec![STX, err_st, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
            } else {
                return Ok(vec![STX, err_st, 0, 0, 0, 0]);
            }
        }
        let ctx = self.pipeline.as_ref().unwrap().ctx();
        if self.is_fs_scan {
            // FS G 14-byte header (`SYMBOL_588` @ 0x1e6e0..0x1e7e0):
            // [0]=0x02, [1]=status, [2..6]=block_size, [6..10]=num_blocks - 1, [10..14]=last_block_size
            // Note: `epkowa` always reads `block_total + 1` blocks (final block size is never 0).
            let full_blocks = ctx.host_num_blocks.saturating_sub(1);
            let last_size = ctx.host_last_block_bytes as u32;
            let mut hdr = vec![0u8; 14];
            hdr[0] = STX;
            hdr[1] = base_st;
            hdr[2..6].copy_from_slice(&(ctx.host_block_bytes as u32).to_le_bytes());
            hdr[6..10].copy_from_slice(&full_blocks.to_le_bytes());
            hdr[10..14].copy_from_slice(&last_size.to_le_bytes());
            Ok(hdr)
        } else {
            // Legacy ESC G 6-byte header (`SYMBOL_561`)
            let mut st = base_st;
            match ctx.color_mode {
                0x10 | 0x12 | 0x13 => st |= 0x08,
                0x20 => st |= 0x04,
                0x30 => st |= 0x0C,
                _ => {}
            }
            let is_last = self.blocks_remaining <= 1;
            if is_last {
                st |= 0x20;
            }
            let lines = if is_last {
                ctx.host_last_block_lines
            } else {
                ctx.host_block_lines
            };
            let mut hdr = vec![0u8; 6];
            hdr[0] = STX;
            hdr[1] = st;
            hdr[2..4].copy_from_slice(&(ctx.host_out_line_bytes as u16).to_le_bytes());
            hdr[4..6].copy_from_slice(&lines.to_le_bytes());
            Ok(hdr)
        }
    }
}
