//! Deterministic, byte-stream-accurate Virtual Epson Perfection V600 (GT-X820)
//! USB scanner emulator implementing `esfwA1.bin` + ROM bootloader (`0x1B` / `0x1E`).

use std::collections::{BTreeMap, VecDeque};

use crate::types::{HardwareSnapshot, ScanScenario, SceneKind, TraceEvent, UsbTransport};

/// Exact 64-entry AFE PGA gain LUT (×1000) from `libesintA1.so` (`SYMBOL_595`).
pub const AFE_GAIN_LUT: [u16; 64] = [
    1001, 1015, 1030, 1045, 1060, 1076, 1092, 1109, 1126, 1144, 1163, 1182, 1202, 1222, 1243, 1265,
    1288, 1311, 1335, 1361, 1387, 1414, 1442, 1472, 1503, 1535, 1568, 1603, 1639, 1678, 1718, 1760,
    1804, 1850, 1899, 1950, 2004, 2062, 2123, 2187, 2256, 2329, 2406, 2490, 2579, 2675, 2778, 2889,
    3010, 3141, 3285, 3442, 3614, 3805, 4018, 4255, 4523, 4826, 5172, 5573, 6040, 6593, 7258, 8072,
];

const FW_IDENTITY: &[u8; 28] = b"EPSON   GT-X820         1.10";

#[derive(Debug, Clone)]
enum RxState {
    /// Waiting for 2-byte command header `[prefix, opcode]`.
    ExpectHeader,
    /// Waiting for fixed-length payload of `(prefix, opcode, expected_len)`.
    ExpectPayload { prefix: u8, opcode: u8, len: usize },
    /// `1B 06`: waiting for 4-byte LE firmware length.
    FwUploadLen,
    /// `1B 06`: waiting for `len` bytes of firmware payload + 1-byte checksum.
    FwUploadBody { len: usize },
    /// `1E 84`: waiting for 8-byte header `[type, addr_u32, len_u24]`.
    SramWriteHeader,
    /// `1E 84`: waiting for `len` payload bytes.
    SramWriteBody { mem_type: u8, addr: u32, len: usize },
}

/// Virtual GT-X820 USB scanner with deterministic physics and full wire tracing.
pub struct VirtualV600 {
    pub scene: SceneKind,
    pub tpu_attached: bool,
    pub firmware_running: bool,
    pub firmware_uploaded: bool,
    pub firmware_len: usize,
    pub firmware_checksum_ok: bool,
    pub firmware_started: bool,

    // Transport byte queues & parser state
    rx_buf: Vec<u8>,
    tx_buf: VecDeque<u8>,
    state: RxState,

    // Scanner hardware / firmware state
    pub fbf_pos: u32,
    pub tpu_pos: u32,
    pub motor_sel: u8,
    pub ccd_mode: u8,
    pub lamp_state: u8,
    pub lamp_on: bool,
    pub fast_mode_h: u8,
    pub rtc_set: bool,
    pub cancel_sent: bool,
    pub warmup_polls_init: usize,
    pub warmup_polls_left: usize,
    pub warmup_on_lamp_a2: bool,
    warmup_armed: bool,

    // Parameter / EEPROM blocks
    pub param_block_42: [u8; 42],
    pub eeprom_fbf_10: [u8; 10],
    pub eeprom_tpu_18: [u8; 18],
    pub tpu_home_offset: u16,
    pub color_spacing_28: [u8; 28],
    pub factory_lamp_13: [u8; 13],

    // Programmed scan / AFE / timing registers
    pub afe_1e31: [u8; 12],
    pub ccd_time_1e21: [u8; 26],
    pub lamp_pwm_1e22: [u8; 12],
    pub scan_cfg_1e41: [u8; 22],
    pub shading_pedestals_1e42: [u8; 24],
    pub shading_targets_1e43: [u8; 18],
    pub exposure_scale_1e5a: [u8; 4],
    pub motor_ctrl_1e01: [u8; 12],
    pub scan_start_opcode: Option<u8>,

    // Recorded flags for optional fields
    has_ccd_mode: bool,
    has_afe: bool,
    has_ccd_time: bool,
    has_lamp_pwm: bool,
    has_lamp_cmd: bool,
    has_motor_sel: bool,
    has_scan_cfg: bool,
    has_pedestals: bool,
    has_targets: bool,
    has_exp_scale: bool,
    has_motor_ctrl: bool,
    has_tpu_home: bool,

    // SRAM tables keyed by (mem_type, addr)
    pub sram: BTreeMap<(u8, u32), Vec<u8>>,
    // Arbitrary 24-bit register map for `1B 20..25`
    pub regs: BTreeMap<u32, u8>,

    // Hardware simulation knobs (for exercising non-nominal calibration & transport paths)
    pub lamp_scale_pct: u16,
    pub max_usb_read_chunk: usize,

    // Snapshots & wire trace
    pub main_scan_snapshot: Option<HardwareSnapshot>,
    pub trace: Vec<TraceEvent>,
    seq: usize,
}

impl VirtualV600 {
    pub fn from_scenario(scenario: &ScanScenario) -> Self {
        let mut dev = Self {
            scene: scenario.scene,
            tpu_attached: scenario.tpu_attached,
            firmware_running: !scenario.cold_boot,
            firmware_uploaded: false,
            firmware_len: 0,
            firmware_checksum_ok: false,
            firmware_started: !scenario.cold_boot,
            rx_buf: Vec::new(),
            tx_buf: VecDeque::new(),
            state: RxState::ExpectHeader,
            fbf_pos: 0,
            tpu_pos: 0,
            motor_sel: 0,
            ccd_mode: 0,
            lamp_state: 0,
            lamp_on: false,
            fast_mode_h: 0,
            rtc_set: false,
            cancel_sent: false,
            warmup_polls_init: scenario.warmup_polls,
            warmup_polls_left: 0,
            warmup_on_lamp_a2: scenario.warmup_on_lamp_a2,
            warmup_armed: false,
            param_block_42: [0u8; 42],
            eeprom_fbf_10: [0u8; 10],
            eeprom_tpu_18: [0u8; 18],
            tpu_home_offset: 0,
            color_spacing_28: [0u8; 28],
            factory_lamp_13: [0u8; 13],
            afe_1e31: [0u8; 12],
            ccd_time_1e21: [0u8; 26],
            lamp_pwm_1e22: [0u8; 12],
            scan_cfg_1e41: [0u8; 22],
            shading_pedestals_1e42: [0u8; 24],
            shading_targets_1e43: [0u8; 18],
            exposure_scale_1e5a: [0u8; 4],
            motor_ctrl_1e01: [0u8; 12],
            scan_start_opcode: None,
            has_ccd_mode: false,
            has_afe: false,
            has_ccd_time: false,
            has_lamp_pwm: false,
            has_lamp_cmd: false,
            has_motor_sel: false,
            has_scan_cfg: false,
            has_pedestals: false,
            has_targets: false,
            has_exp_scale: false,
            has_motor_ctrl: false,
            has_tpu_home: false,
            sram: BTreeMap::new(),
            regs: BTreeMap::new(),
            lamp_scale_pct: scenario.lamp_scale_pct,
            max_usb_read_chunk: scenario.max_usb_read_chunk,
            main_scan_snapshot: None,
            trace: Vec::new(),
            seq: 0,
        };

        // Initialize realistic GT-X820 factory defaults:
        // 1) Default 42-byte stESC_CMD parameter block (400 dpi, 8-bit RGB, gamma 3, thresh 0x80)
        if scenario.init_param_speed1 {
            dev.param_block_42[27] = 1;
        }
        // Pre-seed deterministic SRAM gamma/service regions for `1E 83` reads
        for (ch, &addr) in [0x021F_FC00u32, 0x021F_FD00, 0x021F_FE00].iter().enumerate() {
            let lut: Vec<u8> = (0..256).map(|i| ((i + ch * 17) & 0xFF) as u8).collect();
            dev.sram.insert((0x03, addr), lut);
        }
        for (ch, &addr) in [0x0038_0000u32, 0x0038_2000, 0x0038_4000].iter().enumerate() {
            // Realistic monotonic 12-bit hardware gamma LUTs (distinct per channel for `ESC 0xD3` verification)
            let mut lut = Vec::with_capacity(0x2000);
            for i in 0..4096u16 {
                let v = i.saturating_add((ch as u16) * 3).min(0x0FFF);
                lut.extend_from_slice(&v.to_le_bytes());
            }
            dev.sram.insert((0x02, addr), lut);
        }
        let sram09: Vec<u8> = (0..64).map(|i| (0xA0u8).wrapping_add(i as u8)).collect();
        dev.sram.insert((0x09, 0x0010_0000), sram09);
        dev.param_block_42[0..4].copy_from_slice(&400u32.to_le_bytes());
        dev.param_block_42[4..8].copy_from_slice(&400u32.to_le_bytes());
        dev.param_block_42[0x10..0x14].copy_from_slice(&3400u32.to_le_bytes());
        dev.param_block_42[0x14..0x18].copy_from_slice(&4680u32.to_le_bytes());
        dev.param_block_42[0x18] = 0x13; // RGB
        dev.param_block_42[0x19] = 8; // 8-bit
        dev.param_block_42[0x1D] = 3; // linear gamma
        dev.param_block_42[0x21] = 0x80; // threshold

        // 2) Factory FBF EEPROM (1E 87 00): valid flag & x_off (at 6400 dpi)
        dev.eeprom_fbf_10[0] = u8::from(scenario.eeprom_fbf_valid);
        dev.eeprom_fbf_10[2..4].copy_from_slice(&scenario.eeprom_fbf_x_off.to_le_bytes());

        // 3) Factory TPU fiducial EEPROM (1E 87 01): valid=1, nominal left & right marks
        dev.eeprom_tpu_18[0] = 1;
        // Left mark (x, y, w, h) @ 6400 dpi
        dev.eeprom_tpu_18[2..4].copy_from_slice(&680u16.to_le_bytes());
        dev.eeprom_tpu_18[4..6].copy_from_slice(&613u16.to_le_bytes());
        dev.eeprom_tpu_18[6..8].copy_from_slice(&160u16.to_le_bytes());
        dev.eeprom_tpu_18[8..10].copy_from_slice(&160u16.to_le_bytes());
        // Right mark (x, y, w, h) @ 6400 dpi (+0x40F0 = 16624 px nominal separation)
        dev.eeprom_tpu_18[10..12].copy_from_slice(&(680u16 + 16624).to_le_bytes());
        dev.eeprom_tpu_18[12..14].copy_from_slice(&613u16.to_le_bytes());
        dev.eeprom_tpu_18[14..16].copy_from_slice(&160u16.to_le_bytes());
        dev.eeprom_tpu_18[16..18].copy_from_slice(&160u16.to_le_bytes());

        // 4) Factory CCD color line spacing (1E 97): 7 x u32 (nominal 4000 = 40.00 lines @ 1600 dpi)
        for i in 0..7 {
            let val: u32 = scenario.color_spacing_val;
            dev.color_spacing_28[i * 4..(i + 1) * 4].copy_from_slice(&val.to_le_bytes());
        }

        // 5) Factory lamp intensity reference (1E A8, 13 bytes):
        // [3..4] ref_period = 2436, [5] ref_div = 1, [6] ref_duty_pct = 80,
        // [10] ref_lamp_cnt = 2, [11] ref_gain_idx = 26, [12] ref_level = 224
        dev.factory_lamp_13[3..5].copy_from_slice(&2436u16.to_le_bytes());
        dev.factory_lamp_13[5] = 1;
        dev.factory_lamp_13[6] = 80;
        dev.factory_lamp_13[10] = 2;
        dev.factory_lamp_13[11] = 26;
        dev.factory_lamp_13[12] = 224;

        // Default AFE offsets 0x80, gains 0
        dev.afe_1e31[0..2].copy_from_slice(&0x0080u16.to_le_bytes());
        dev.afe_1e31[2..4].copy_from_slice(&0x0080u16.to_le_bytes());
        dev.afe_1e31[4..6].copy_from_slice(&0x0080u16.to_le_bytes());

        dev
    }

    pub fn snapshot(&self) -> HardwareSnapshot {
        HardwareSnapshot {
            firmware_uploaded: self.firmware_uploaded,
            firmware_len: self.firmware_len,
            firmware_checksum_ok: self.firmware_checksum_ok,
            firmware_started: self.firmware_started,
            rtc_set: self.rtc_set,
            ccd_mode_1e11: self.has_ccd_mode.then_some(self.ccd_mode),
            afe_1e31: self.has_afe.then_some(self.afe_1e31),
            ccd_time_1e21: self.has_ccd_time.then_some(self.ccd_time_1e21),
            lamp_pwm_1e22: self.has_lamp_pwm.then_some(self.lamp_pwm_1e22),
            lamp_cmd_1ea2: self.has_lamp_cmd.then_some(self.lamp_state),
            motor_sel_1e25: self.has_motor_sel.then_some(self.motor_sel),
            scan_cfg_1e41: self.has_scan_cfg.then_some(self.scan_cfg_1e41),
            shading_pedestals_1e42: self.has_pedestals.then_some(self.shading_pedestals_1e42),
            shading_targets_1e43: self.has_targets.then_some(self.shading_targets_1e43),
            exposure_scale_1e5a: self.has_exp_scale.then_some(self.exposure_scale_1e5a),
            motor_ctrl_1e01: self.has_motor_ctrl.then_some(self.motor_ctrl_1e01),
            tpu_home_offset_1e8a: self.has_tpu_home.then_some(self.tpu_home_offset),
            cancel_sent_1e18: self.cancel_sent,
            scan_start_opcode: self.scan_start_opcode,
            sram_tables: self
                .sram
                .iter()
                .map(|(&k, v)| (k, v.clone()))
                .collect(),
        }
    }

    fn record_trace(&mut self, prefix: u8, opcode: u8, payload: Vec<u8>, resp_len: usize, note: impl Into<String>) {
        self.seq += 1;
        self.trace.push(TraceEvent {
            seq: self.seq,
            prefix,
            opcode,
            payload_out: payload,
            response_in_len: resp_len,
            note: note.into(),
        });
    }

    fn push_tx(&mut self, bytes: &[u8]) {
        self.tx_buf.extend(bytes);
    }

    fn status_bytes(&self) -> [u8; 2] {
        let mut s0 = if self.firmware_running { 0x10 } else { 0x00 };
        if self.warmup_polls_left > 0 {
            s0 |= 0x01; // lamp warming up
        }
        let s1 = if self.tpu_attached { 0x01 } else { 0x00 };
        [s0, s1]
    }

    fn process_rx(&mut self) -> Result<(), String> {
        loop {
            match self.state.clone() {
                RxState::ExpectHeader => {
                    if self.rx_buf.len() < 2 {
                        return Ok(());
                    }
                    let prefix = self.rx_buf[0];
                    let opcode = self.rx_buf[1];
                    self.rx_buf.drain(..2);
                    self.handle_header(prefix, opcode)?;
                }
                RxState::ExpectPayload { prefix, opcode, len } => {
                    if self.rx_buf.len() < len {
                        return Ok(());
                    }
                    let payload: Vec<u8> = self.rx_buf.drain(..len).collect();
                    self.state = RxState::ExpectHeader;
                    self.handle_payload(prefix, opcode, payload)?;
                }
                RxState::FwUploadLen => {
                    if self.rx_buf.len() < 4 {
                        return Ok(());
                    }
                    let len = u32::from_le_bytes(self.rx_buf[0..4].try_into().unwrap()) as usize;
                    self.rx_buf.drain(..4);
                    self.state = RxState::FwUploadBody { len };
                }
                RxState::FwUploadBody { len } => {
                    if self.rx_buf.len() < len {
                        return Ok(());
                    }
                    let body: Vec<u8> = self.rx_buf.drain(..len).collect();
                    self.state = RxState::ExpectHeader;
                    let sum: u8 = if len > 1 {
                        body[..len - 1].iter().fold(0u8, |acc, &b| acc.wrapping_add(b))
                    } else {
                        0
                    };
                    let ok = len >= 2 && body[len - 1] == sum;
                    self.firmware_uploaded = true;
                    self.firmware_len = len;
                    self.firmware_checksum_ok = ok;
                    let resp = if ok { 0x06 } else { 0x15 };
                    self.push_tx(&[resp]);
                    self.record_trace(
                        0x1B,
                        0x06,
                        vec![],
                        1,
                        format!("FW upload len={} checksum_ok={} (sum=0x{:02X})", len, ok, sum),
                    );
                }
                RxState::SramWriteHeader => {
                    if self.rx_buf.len() < 8 {
                        return Ok(());
                    }
                    let hdr: Vec<u8> = self.rx_buf.drain(..8).collect();
                    let mem_type = hdr[0];
                    let addr = u32::from_le_bytes(hdr[1..5].try_into().unwrap());
                    let len = (hdr[5] as usize) | ((hdr[6] as usize) << 8) | ((hdr[7] as usize) << 16);
                    self.state = RxState::SramWriteBody { mem_type, addr, len };
                }
                RxState::SramWriteBody { mem_type, addr, len } => {
                    if self.rx_buf.len() < len {
                        return Ok(());
                    }
                    let data: Vec<u8> = self.rx_buf.drain(..len).collect();
                    self.state = RxState::ExpectHeader;
                    self.sram.insert((mem_type, addr), data);
                    self.push_tx(&[0x06]);
                    self.record_trace(
                        0x1E,
                        0x84,
                        vec![mem_type],
                        1,
                        format!("SRAM write type=0x{:02X} addr=0x{:08X} len={}", mem_type, addr, len),
                    );
                }
            }
        }
    }

    fn handle_header(&mut self, prefix: u8, opcode: u8) -> Result<(), String> {
        match (prefix, opcode) {
            // ===== 0x1B (ESC) commands =====
            (0x1B, 0x03) => {
                let st = self.status_bytes();
                self.push_tx(&st);
                self.record_trace(prefix, opcode, vec![], 2, format!("status [{:02X}, {:02X}]", st[0], st[1]));
            }
            (0x1B, 0x06) => {
                self.push_tx(&[0x06]);
                self.state = RxState::FwUploadLen;
            }
            (0x1B, 0x13) => {
                self.push_tx(FW_IDENTITY);
                self.record_trace(prefix, opcode, vec![], 28, "FW identity");
            }
            (0x1B, 0x16) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 1 };
            }
            (0x1B, 0x20) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 4 };
            }
            (0x1B, 0x21) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 5 };
            }
            (0x1B, 0x22) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 7 };
            }
            (0x1B, 0x23) | (0x1B, 0x24) | (0x1B, 0x25) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 3 };
            }
            (0x1B, 0x40) => {
                self.push_tx(&[0x06]);
                self.fbf_pos = 0;
                self.tpu_pos = 0;
                self.record_trace(prefix, opcode, vec![], 1, "reset");
            }

            // ===== 0x1E (RS) commands =====
            (0x1E, 0x01) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 12 };
            }
            (0x1E, 0x04) => {
                self.push_tx(&[0x00]); // ready/done
                self.record_trace(prefix, opcode, vec![], 1, "poll cal status -> done");
            }
            (0x1E, 0x05) => {
                self.execute_motor_move();
                self.push_tx(&[0x06]);
                self.record_trace(
                    prefix,
                    opcode,
                    vec![],
                    1,
                    format!("exec slew -> fbf_pos={} tpu_pos={}", self.fbf_pos, self.tpu_pos),
                );
            }
            (0x1E, 0x11) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 1 };
            }
            (0x1E, 0x18) => {
                self.cancel_sent = true;
                self.tx_buf.clear(); // flush remaining scan stream on cancel
                self.push_tx(&[0x06]);
                self.record_trace(prefix, opcode, vec![], 1, "cancel scan");
            }
            (0x1E, 0x21) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 26 };
            }
            (0x1E, 0x22) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 12 };
            }
            (0x1E, 0x25) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 1 };
            }
            (0x1E, 0x31) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 12 };
            }
            (0x1E, 0x41) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 22 };
            }
            (0x1E, 0x42) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 24 };
            }
            (0x1E, 0x43) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 18 };
            }
            (0x1E, 0x45) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 1 };
            }
            (0x1E, 0x46) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 12 };
            }
            (0x1E, 0x47) | (0x1E, 0x48) => {
                self.scan_start_opcode = Some(opcode);
                self.generate_scan_stream(opcode)?;
            }
            (0x1E, 0x53) => {
                let block = self.param_block_42;
                self.push_tx(&block);
                self.record_trace(prefix, opcode, vec![], 42, "read 42B param block");
            }
            (0x1E, 0x57) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 42 };
            }
            (0x1E, 0x5A) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 4 };
            }
            (0x1E, 0x65) => {
                self.push_tx(&[0x00]); // no cover/lock errors
                if self.warmup_polls_left > 0 {
                    self.warmup_polls_left -= 1;
                }
                self.record_trace(
                    prefix,
                    opcode,
                    vec![],
                    1,
                    format!("ext cover status -> 0 (warmup_left={})", self.warmup_polls_left),
                );
            }
            (0x1E, 0x68) => {
                let cur = self.fast_mode_h;
                self.push_tx(&[cur]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 1 };
            }
            (0x1E, 0x76) => {
                let mut v = [0u8; 46];
                v[0..28].copy_from_slice(FW_IDENTITY);
                self.push_tx(&v);
                self.record_trace(prefix, opcode, vec![], 46, "read 46B version");
            }
            (0x1E, 0x77) => {
                if self.warmup_polls_init > 0 && !self.warmup_armed {
                    self.warmup_armed = true;
                    self.warmup_polls_left = self.warmup_polls_init;
                }
                self.push_tx(&[0x06]);
                self.record_trace(
                    prefix,
                    opcode,
                    vec![],
                    1,
                    format!("lamp warmup (armed={})", self.warmup_polls_left),
                );
            }
            (0x1E, 0x83) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 8 };
            }
            (0x1E, 0x84) => {
                self.push_tx(&[0x06]);
                self.state = RxState::SramWriteHeader;
            }
            (0x1E, 0x85) => {
                self.push_tx(&[0x00]); // no button pressed
                self.record_trace(prefix, opcode, vec![], 1, "push button -> 0");
            }
            (0x1E, 0x86) => {
                let mut out = [0u8; 4];
                out[0..2].copy_from_slice(&(self.fbf_pos as u16).to_le_bytes());
                out[2..4].copy_from_slice(&(self.tpu_pos as u16).to_le_bytes());
                self.push_tx(&out);
                self.record_trace(
                    prefix,
                    opcode,
                    vec![],
                    4,
                    format!("carriage pos fbf={} tpu={}", self.fbf_pos, self.tpu_pos),
                );
            }
            (0x1E, 0x87) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 1 };
            }
            (0x1E, 0x88) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 18 };
            }
            (0x1E, 0x89) => {
                let v = (self.tpu_home_offset as u32).to_le_bytes();
                self.push_tx(&v);
                self.record_trace(prefix, opcode, vec![], 4, format!("read tpu_home={}", self.tpu_home_offset));
            }
            (0x1E, 0x8A) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 4 };
            }
            (0x1E, 0x92) => {
                let mut out = [0u8; 16];
                out[0..6].copy_from_slice(&self.afe_1e31[0..6]);
                out[8..11].copy_from_slice(&self.afe_1e31[8..11]);
                self.push_tx(&out);
                self.record_trace(prefix, opcode, vec![], 16, "read active AFE");
            }
            (0x1E, 0x93) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 1 };
            }
            (0x1E, 0x96) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 28 };
            }
            (0x1E, 0x97) => {
                let tbl = self.color_spacing_28;
                self.push_tx(&tbl);
                self.record_trace(prefix, opcode, vec![], 28, "read color spacing (40.00)");
            }
            (0x1E, 0xA1) => {
                self.push_tx(&[self.lamp_state & 0x13]);
                self.record_trace(prefix, opcode, vec![], 1, format!("lamp status -> 0x{:02X}", self.lamp_state & 0x13));
            }
            (0x1E, 0xA2) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 1 };
            }
            (0x1E, 0xA8) => {
                let rec = self.factory_lamp_13;
                self.push_tx(&rec);
                self.record_trace(prefix, opcode, vec![], 13, "read factory lamp cal");
            }
            (0x1E, 0xB0) => {
                let mut out = [0u8; 28];
                out[0..4].copy_from_slice(&0x0011_2233u32.to_le_bytes());
                out[4..8].copy_from_slice(&0x0044_5566u32.to_le_bytes());
                out[8..12].copy_from_slice(&0x0077_8899u32.to_le_bytes());
                out[12..16].copy_from_slice(&0x00AA_BBCCu32.to_le_bytes());
                out[16..18].copy_from_slice(&(self.afe_1e31[8].min(63) as u16).to_le_bytes());
                out[18..20].copy_from_slice(&(self.afe_1e31[9].min(63) as u16).to_le_bytes());
                out[20..22].copy_from_slice(&(self.afe_1e31[10].min(63) as u16).to_le_bytes());
                out[22..28].copy_from_slice(&self.afe_1e31[0..6]);
                self.push_tx(&out);
                self.record_trace(prefix, opcode, vec![], 28, "read AFE telemetry");
            }
            (0x1E, 0xCE) => {
                self.push_tx(&[0x06]);
                self.record_trace(prefix, opcode, vec![], 1, "vendor CE");
            }
            (0x1E, 0xD4) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 1 };
            }
            (0x1E, 0xD6) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 1 };
            }
            (0x1E, 0xDE) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 1 };
            }
            (0x1E, 0xE1) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 6 };
            }
            (0x1E, 0xE2) => {
                self.push_tx(&[0x06]);
                self.state = RxState::ExpectPayload { prefix, opcode, len: 2 };
            }
            (0x1E, 0xFA) => {
                self.fbf_pos = 0;
                self.push_tx(&[0x06]);
                self.record_trace(prefix, opcode, vec![], 1, "home FBF carriage -> pos=0");
            }
            _ => {
                return Err(format!(
                    "VirtualV600: unsupported USB command {:02X} {:02X}",
                    prefix, opcode
                ));
            }
        }
        Ok(())
    }

    fn handle_payload(&mut self, prefix: u8, opcode: u8, payload: Vec<u8>) -> Result<(), String> {
        match (prefix, opcode) {
            (0x1B, 0x16) => {
                let start_ok = payload[0] == 0x80;
                if start_ok {
                    self.firmware_running = true;
                    self.firmware_started = true;
                }
                self.push_tx(&[if start_ok { 0x06 } else { 0x15 }]);
                self.record_trace(prefix, opcode, payload, 1, "start firmware");
            }
            (0x1B, 0x20) => {
                let addr = (payload[0] as u32) | ((payload[1] as u32) << 8) | ((payload[2] as u32) << 16);
                self.regs.insert(addr, payload[3]);
                self.push_tx(&[0x06]);
                self.record_trace(prefix, opcode, payload, 1, format!("reg W8 @ 0x{:06X}", addr));
            }
            (0x1B, 0x21) => {
                let addr = (payload[0] as u32) | ((payload[1] as u32) << 8) | ((payload[2] as u32) << 16);
                self.regs.insert(addr, payload[3]);
                self.regs.insert(addr + 1, payload[4]);
                self.push_tx(&[0x06]);
                self.record_trace(prefix, opcode, payload, 1, format!("reg W16 @ 0x{:06X}", addr));
            }
            (0x1B, 0x22) => {
                let addr = (payload[0] as u32) | ((payload[1] as u32) << 8) | ((payload[2] as u32) << 16);
                for i in 0..4 {
                    self.regs.insert(addr + i as u32, payload[3 + i]);
                }
                self.push_tx(&[0x06]);
                self.record_trace(prefix, opcode, payload, 1, format!("reg W32 @ 0x{:06X}", addr));
            }
            (0x1B, 0x23) => {
                let addr = (payload[0] as u32) | ((payload[1] as u32) << 8) | ((payload[2] as u32) << 16);
                let v = *self.regs.get(&addr).unwrap_or(&0);
                self.push_tx(&[v]);
                self.record_trace(prefix, opcode, payload, 1, format!("reg R8 @ 0x{:06X}", addr));
            }
            (0x1B, 0x24) => {
                let addr = (payload[0] as u32) | ((payload[1] as u32) << 8) | ((payload[2] as u32) << 16);
                let b0 = *self.regs.get(&addr).unwrap_or(&0);
                let b1 = *self.regs.get(&(addr + 1)).unwrap_or(&0);
                self.push_tx(&[b0, b1]);
                self.record_trace(prefix, opcode, payload, 2, format!("reg R16 @ 0x{:06X}", addr));
            }
            (0x1B, 0x25) => {
                let addr = (payload[0] as u32) | ((payload[1] as u32) << 8) | ((payload[2] as u32) << 16);
                let bytes = if addr == 0x0037_F844 {
                    self.fbf_pos.to_le_bytes()
                } else {
                    [
                        *self.regs.get(&addr).unwrap_or(&0),
                        *self.regs.get(&(addr + 1)).unwrap_or(&0),
                        *self.regs.get(&(addr + 2)).unwrap_or(&0),
                        *self.regs.get(&(addr + 3)).unwrap_or(&0),
                    ]
                };
                self.push_tx(&bytes);
                self.record_trace(prefix, opcode, payload, 4, format!("reg R32 @ 0x{:06X}", addr));
            }
            (0x1E, 0x01) => {
                self.motor_ctrl_1e01.copy_from_slice(&payload);
                self.has_motor_ctrl = true;
                let steps = u32::from_le_bytes(payload[0..4].try_into().unwrap());
                let lead = u16::from_le_bytes(payload[4..6].try_into().unwrap());
                let accel = u16::from_le_bytes(payload[6..8].try_into().unwrap());
                let decel = u16::from_le_bytes(payload[8..10].try_into().unwrap());
                let flags = payload[10];
                self.push_tx(&[0x06]);
                self.record_trace(
                    prefix,
                    opcode,
                    payload,
                    1,
                    format!("motor steps={} lead={} accel={} decel={} flags=0x{:02X}", steps, lead, accel, decel, flags),
                );
            }
            (0x1E, 0x11) => {
                self.ccd_mode = payload[0];
                self.has_ccd_mode = true;
                self.push_tx(&[0x06]);
                self.record_trace(prefix, opcode, payload, 1, format!("ccd_mode=0x{:02X}", self.ccd_mode));
            }
            (0x1E, 0x21) => {
                self.ccd_time_1e21.copy_from_slice(&payload);
                self.has_ccd_time = true;
                let period = u24_le(&payload[0..3]);
                let sh_r = u24_le(&payload[3..6]);
                let sh_g = u24_le(&payload[6..9]);
                let sh_b = u24_le(&payload[9..12]);
                self.push_tx(&[0x06]);
                self.record_trace(
                    prefix,
                    opcode,
                    payload,
                    1,
                    format!("ccd_time period={} sh=[{},{},{}]", period, sh_r, sh_g, sh_b),
                );
            }
            (0x1E, 0x22) => {
                self.lamp_pwm_1e22.copy_from_slice(&payload);
                self.has_lamp_pwm = true;
                let l1 = u24_le(&payload[0..3]);
                let l2 = u24_le(&payload[3..6]);
                let tpu = u24_le(&payload[6..9]);
                let mode = self.lamp_pwm_1e22[9];
                self.push_tx(&[0x06]);
                self.record_trace(
                    prefix,
                    opcode,
                    payload,
                    1,
                    format!("lamp_pwm [{},{},{}] mode={}", l1, l2, tpu, mode),
                );
            }
            (0x1E, 0x25) => {
                self.motor_sel = payload[0];
                self.has_motor_sel = true;
                self.push_tx(&[0x06]);
                self.record_trace(prefix, opcode, payload, 1, format!("motor_sel={}", self.motor_sel));
            }
            (0x1E, 0x31) => {
                self.afe_1e31.copy_from_slice(&payload);
                self.has_afe = true;
                let off_r = u16::from_le_bytes(payload[0..2].try_into().unwrap());
                let off_g = u16::from_le_bytes(payload[2..4].try_into().unwrap());
                let off_b = u16::from_le_bytes(payload[4..6].try_into().unwrap());
                self.push_tx(&[0x06]);
                self.record_trace(
                    prefix,
                    opcode,
                    payload,
                    1,
                    format!(
                        "AFE off=[0x{:03X},0x{:03X},0x{:03X}] gain=[{},{},{}]",
                        off_r, off_g, off_b, self.afe_1e31[8], self.afe_1e31[9], self.afe_1e31[10]
                    ),
                );
            }
            (0x1E, 0x41) => {
                self.scan_cfg_1e41.copy_from_slice(&payload);
                self.has_scan_cfg = true;
                let start = u16::from_le_bytes(payload[0..2].try_into().unwrap());
                let end = u16::from_le_bytes(payload[2..4].try_into().unwrap());
                let lines = u32::from_le_bytes(payload[4..8].try_into().unwrap());
                self.push_tx(&[0x06]);
                self.record_trace(
                    prefix,
                    opcode,
                    payload,
                    1,
                    format!(
                        "scan_cfg x=[{}..{}] lines={} fmt=0x{:02X} ratio={}/{} sh=0x{:02X} spd=0x{:02X} flg=0x{:02X}",
                        start, end, lines, self.scan_cfg_1e41[8], self.scan_cfg_1e41[9],
                        self.scan_cfg_1e41[10], self.scan_cfg_1e41[11], self.scan_cfg_1e41[12],
                        self.scan_cfg_1e41[17]
                    ),
                );
            }
            (0x1E, 0x42) => {
                self.shading_pedestals_1e42.copy_from_slice(&payload);
                self.has_pedestals = true;
                self.push_tx(&[0x06]);
                self.record_trace(prefix, opcode, payload, 1, "shading pedestals");
            }
            (0x1E, 0x43) => {
                self.shading_targets_1e43.copy_from_slice(&payload);
                self.has_targets = true;
                self.push_tx(&[0x06]);
                self.record_trace(prefix, opcode, payload, 1, "shading targets");
            }
            (0x1E, 0x45) => {
                let code = payload[0];
                self.push_tx(&[0x06]);
                self.record_trace(prefix, opcode, payload, 1, format!("report cal error 0x{:02X}", code));
            }
            (0x1E, 0x46) => {
                self.push_tx(&[0x06]);
                self.record_trace(prefix, opcode, payload, 1, "fw auto-cal trigger");
            }
            (0x1E, 0x57) => {
                self.param_block_42.copy_from_slice(&payload);
                self.push_tx(&[0x06]);
                self.record_trace(prefix, opcode, payload, 1, "write 42B param block");
            }
            (0x1E, 0x5A) => {
                self.exposure_scale_1e5a.copy_from_slice(&payload);
                self.has_exp_scale = true;
                self.push_tx(&[0x06]);
                self.record_trace(prefix, opcode, payload, 1, format!("exp_scale {:02X?}", self.exposure_scale_1e5a));
            }
            (0x1E, 0x68) => {
                self.fast_mode_h = payload[0];
                self.push_tx(&[0x06]);
                self.record_trace(prefix, opcode, payload, 1, format!("fast_mode_h={}", self.fast_mode_h));
            }
            (0x1E, 0x83) => {
                let mem_type = payload[0];
                let addr = u32::from_le_bytes(payload[1..5].try_into().unwrap());
                let len = (payload[5] as usize) | ((payload[6] as usize) << 8) | ((payload[7] as usize) << 16);
                let data = self
                    .sram
                    .get(&(mem_type, addr))
                    .cloned()
                    .unwrap_or_else(|| vec![0u8; len]);
                let mut out = vec![0u8; len];
                let n = len.min(data.len());
                out[..n].copy_from_slice(&data[..n]);
                self.push_tx(&out);
                self.record_trace(
                    prefix,
                    opcode,
                    payload,
                    len,
                    format!("SRAM read type=0x{:02X} addr=0x{:08X} len={}", mem_type, addr, len),
                );
            }
            (0x1E, 0x87) => {
                let bank = payload[0];
                if bank == 0 {
                    let b = self.eeprom_fbf_10;
                    self.push_tx(&b);
                    self.record_trace(prefix, opcode, payload, 10, "read FBF EEPROM");
                } else {
                    let b = self.eeprom_tpu_18;
                    self.push_tx(&b);
                    self.record_trace(prefix, opcode, payload, 18, "read TPU EEPROM");
                }
            }
            (0x1E, 0x88) => {
                self.eeprom_tpu_18.copy_from_slice(&payload);
                self.push_tx(&[0x06]);
                self.record_trace(prefix, opcode, payload, 1, "write TPU fiducials");
            }
            (0x1E, 0x8A) => {
                // Firmware (0x020059ee) reads only bytes [0..1] as u16 LE!
                self.tpu_home_offset = u16::from_le_bytes(payload[0..2].try_into().unwrap());
                self.has_tpu_home = true;
                self.push_tx(&[0x06]);
                self.record_trace(
                    prefix,
                    opcode,
                    payload,
                    1,
                    format!("set tpu_home={}", self.tpu_home_offset),
                );
            }
            (0x1E, 0x93) => {
                let preset = payload[0];
                let mut out = [0u8; 16];
                // Sensible calibrated preset values: offsets ~0x004A, gains 24, exp 2400
                out[0..2].copy_from_slice(&0x004Au16.to_le_bytes());
                out[2..4].copy_from_slice(&0x0048u16.to_le_bytes());
                out[4..6].copy_from_slice(&0x004Cu16.to_le_bytes());
                out[8] = 24;
                out[9] = 24;
                out[10] = 24;
                out[11..15].copy_from_slice(&2400u32.to_le_bytes());
                self.push_tx(&out);
                self.record_trace(prefix, opcode, payload, 16, format!("read cal preset {}", preset));
            }
            (0x1E, 0x96) => {
                self.color_spacing_28.copy_from_slice(&payload);
                self.push_tx(&[0x06]);
                self.record_trace(prefix, opcode, payload, 1, "write color spacing");
            }
            (0x1E, 0xA2) => {
                let cmd = payload[0];
                self.lamp_state = cmd;
                self.has_lamp_cmd = true;
                self.lamp_on = matches!(cmd, 0x01 | 0x02 | 0x04 | 0x06 | 0x08 | 0x0A);
                if self.lamp_on && self.warmup_on_lamp_a2 && self.warmup_polls_init > 0 && !self.warmup_armed {
                    self.warmup_armed = true;
                    self.warmup_polls_left = self.warmup_polls_init;
                }
                self.push_tx(&[0x06]);
                self.record_trace(
                    prefix,
                    opcode,
                    payload,
                    1,
                    format!("lamp cmd=0x{:02X} (on={})", cmd, self.lamp_on),
                );
            }
            (0x1E, 0xD4) => {
                let sub = payload[0];
                if sub == 0 {
                    // 10-byte header: w=16, h=4, bpp=8, ch=3 -> (16*4*8*3)>>3 = 192 bytes
                    let mut hdr = [0u8; 10];
                    hdr[0..2].copy_from_slice(&16u16.to_le_bytes());
                    hdr[2..4].copy_from_slice(&4u16.to_le_bytes());
                    hdr[4] = 8;
                    hdr[5] = 3;
                    hdr[6] = 1;
                    self.push_tx(&hdr);
                    self.record_trace(prefix, opcode, payload, 10, "service D4 meta");
                } else {
                    let body: Vec<u8> = (0..192).map(|i| ((i * 5 + sub as usize * 31) & 0xFF) as u8).collect();
                    self.push_tx(&body);
                    self.record_trace(prefix, opcode, payload, 192, format!("service D4 sub={}", sub));
                }
            }
            (0x1E, 0xD6) => {
                let sub = payload[0];
                if sub == 0 {
                    // 6-byte header: n=12, m=3 -> n*m=36, 2*n*m=72
                    let mut hdr = [0u8; 6];
                    hdr[0..2].copy_from_slice(&12u16.to_le_bytes());
                    hdr[2] = 3;
                    self.push_tx(&hdr);
                    self.record_trace(prefix, opcode, payload, 6, "service D6 meta");
                } else if sub == 1 {
                    let body: Vec<u8> = (0..36).map(|i| ((i * 7 + 13) & 0xFF) as u8).collect();
                    self.push_tx(&body);
                    self.record_trace(prefix, opcode, payload, 36, "service D6 sub=1");
                } else {
                    // Note: SYMBOL_540 phase 2 sends 2 bytes (`[0x02, 0x00]`); consume the trailing byte
                    self.state = RxState::ExpectPayload { prefix: 0x1E, opcode: 0xD7, len: 1 };
                }
            }
            (0x1E, 0xD7) => {
                // Synthetic continuation for 2nd byte of `1E D6 sub=2`
                let body: Vec<u8> = (0..72).map(|i| ((i * 11 + 5) & 0xFF) as u8).collect();
                self.push_tx(&body);
                self.record_trace(0x1E, 0xD6, vec![2, payload[0]], 72, "service D6 sub=2");
            }
            (0x1E, 0xDE) => {
                self.push_tx(&[0x06]);
                self.record_trace(prefix, opcode, payload, 1, "vendor DE");
            }
            (0x1E, 0xE1) => {
                self.rtc_set = true;
                self.push_tx(&[0x06]);
                self.record_trace(prefix, opcode, payload, 1, "set RTC hours");
            }
            (0x1E, 0xE2) => {
                let sel = u16::from_le_bytes([payload[0], payload[1]]);
                let val = 0x1234_0000u32 | (sel as u32);
                self.push_tx(&val.to_le_bytes());
                self.record_trace(prefix, opcode, payload, 4, format!("query E2 sel=0x{:04X}", sel));
            }
            _ => {
                return Err(format!(
                    "VirtualV600: unhandled payload for {:02X} {:02X}",
                    prefix, opcode
                ));
            }
        }
        Ok(())
    }

    fn execute_motor_move(&mut self) {
        let total = u32::from_le_bytes(self.motor_ctrl_1e01[0..4].try_into().unwrap());
        let accel = u16::from_le_bytes(self.motor_ctrl_1e01[6..8].try_into().unwrap()) as u32;
        let decel = u16::from_le_bytes(self.motor_ctrl_1e01[8..10].try_into().unwrap()) as u32;
        let flags = self.motor_ctrl_1e01[10];
        let ramp_steps = if (flags & 0x08) != 0 {
            0
        } else {
            (accel + 1) + (decel + 1)
        };
        let dist = total + ramp_steps;
        let reverse = (flags & 0x20) != 0;
        let update = |pos: &mut u32| {
            if reverse {
                *pos = pos.saturating_sub(dist);
            } else {
                *pos = pos.saturating_add(dist);
            }
        };
        match self.motor_sel {
            0x00 => update(&mut self.fbf_pos),
            0x02 => update(&mut self.tpu_pos),
            0x03 => {
                update(&mut self.fbf_pos);
                update(&mut self.tpu_pos);
            }
            _ => update(&mut self.fbf_pos),
        }
    }

    /// Computes exact byte count and synthesizes deterministic hardware CCD scanlines
    /// + 8-byte trailer in response to `1E 47` ('G') or `1E 48` ('H').
    fn generate_scan_stream(&mut self, opcode: u8) -> Result<(), String> {
        let start_px = u16::from_le_bytes(self.scan_cfg_1e41[0..2].try_into().unwrap()) as usize;
        let end_px = u16::from_le_bytes(self.scan_cfg_1e41[2..4].try_into().unwrap()) as usize;
        let lines = u32::from_le_bytes(self.scan_cfg_1e41[4..8].try_into().unwrap()) as usize;
        let fmt_scale = self.scan_cfg_1e41[8];
        let sh_ctrl = self.scan_cfg_1e41[11];
        let speed_en = self.scan_cfg_1e41[12];
        let mono_flag = self.scan_cfg_1e41[13];
        let scan_flags = self.scan_cfg_1e41[17];

        let ccd_width = end_px.saturating_sub(start_px);
        let scale_code = (fmt_scale >> 4) & 0x0F;
        let out_px = match scale_code {
            0x0 => ccd_width,
            0x1 => ccd_width / 2,
            0x2 => ccd_width / 4,
            0x3 => ccd_width / 8,
            0x4 => ccd_width / 16,
            0x5 => ccd_width / 32,
            0xA => (ccd_width * 3) / 4,
            0xB => (ccd_width * 3) / 8,
            _ => ccd_width,
        };
        let bpp: usize = match fmt_scale & 0x03 {
            0x0 => 16,
            0x1 => 8,
            0x3 => 1,
            _ => 8,
        };
        let channels: usize = if mono_flag == 1 { 1 } else { 3 };
        let line_bytes = (out_px * channels * bpp) / 8;
        let block_lines_cfg = u16::from_le_bytes(self.scan_cfg_1e41[18..20].try_into().unwrap()) as usize;
        // Hardware appends an 8-byte status trailer after EVERY block of `block_lines` lines
        // (and after the final partial block). When block_lines == 0 or >= lines, there is 1 block.
        let eff_block_lines = if block_lines_cfg == 0 || block_lines_cfg >= lines {
            lines.max(1)
        } else {
            block_lines_cfg
        };
        let num_blocks = if lines == 0 {
            1
        } else {
            (lines + eff_block_lines - 1) / eff_block_lines
        };
        let raw_img_bytes = lines * line_bytes;
        let total_wire_bytes = raw_img_bytes + num_blocks * 8;

        let is_main_scan = speed_en == 0x80;
        if is_main_scan {
            self.main_scan_snapshot = Some(self.snapshot());
        }

        // Update carriage position for moving scans
        if (scan_flags & 0x80) != 0 {
            let total_steps = u32::from_le_bytes(self.motor_ctrl_1e01[0..4].try_into().unwrap());
            match self.motor_sel {
                0x00 => self.fbf_pos = self.fbf_pos.saturating_add(total_steps),
                0x02 => self.tpu_pos = self.tpu_pos.saturating_add(total_steps),
                _ => {
                    self.fbf_pos = self.fbf_pos.saturating_add(total_steps);
                    self.tpu_pos = self.tpu_pos.saturating_add(total_steps);
                }
            }
        }

        let mut buf = vec![0u8; raw_img_bytes];

        // Classify capture kind so every calibration pass converges realistically:
        let is_tpu_edge = !is_main_scan && lines == 150 && out_px == 384 && bpp == 8 && self.motor_sel == 2;
        let is_tpu_lamp_check = !is_main_scan && lines == 4 && out_px == 1616 && bpp == 16;
        let is_tpu_fiducial = !is_main_scan && lines >= 484 && out_px == 0x2480 && bpp == 8;
        let is_white_sh = !is_main_scan && (sh_ctrl & 0x40) != 0;
        let is_ob_or_dark = !is_main_scan
            && !is_tpu_edge
            && !is_tpu_lamp_check
            && !is_tpu_fiducial
            && !is_white_sh
            && (!self.lamp_on || (bpp == 16 && out_px <= 256));

        let off_rgb = [
            u16::from_le_bytes(self.afe_1e31[0..2].try_into().unwrap()) as f64,
            u16::from_le_bytes(self.afe_1e31[2..4].try_into().unwrap()) as f64,
            u16::from_le_bytes(self.afe_1e31[4..6].try_into().unwrap()) as f64,
        ];
        let gain_rgb = [
            AFE_GAIN_LUT[(self.afe_1e31[8] as usize).min(63)] as f64 / 1000.0,
            AFE_GAIN_LUT[(self.afe_1e31[9] as usize).min(63)] as f64 / 1000.0,
            AFE_GAIN_LUT[(self.afe_1e31[10] as usize).min(63)] as f64 / 1000.0,
        ];
        let ccd_period = u24_le(&self.ccd_time_1e21[0..3]).max(1) as f64;
        let sh_rgb = [
            u24_le(&self.ccd_time_1e21[3..6]) as f64,
            u24_le(&self.ccd_time_1e21[6..9]) as f64,
            u24_le(&self.ccd_time_1e21[9..12]) as f64,
        ];
        let lamp1 = u24_le(&self.lamp_pwm_1e22[0..3]) as f64;
        let lamp2 = u24_le(&self.lamp_pwm_1e22[3..6]) as f64;
        let tpu_pwm = u24_le(&self.lamp_pwm_1e22[6..9]) as f64;

        // Per-channel fixed dark pedestals so SAR searches multiple bits and settles near offset ~0x0048..0x0052
        let base_dark = [160.0, 210.0, 120.0];

        if is_tpu_edge {
            // SYMBOL_856: bright lines 0..50 (G=200), dark lines 50..150 (G=10) -> clean edge at 50
            for y in 0..lines {
                let v = if y < 50 { 200u8 } else { 10u8 };
                let row = &mut buf[y * line_bytes..(y + 1) * line_bytes];
                row.fill(v);
            }
        } else if is_tpu_lamp_check {
            // SYMBOL_866: 4 lines x 1616 px x 16-bit RGB; needs mean_G >= 8192 and min20_G >= 20000
            for y in 0..lines {
                let row = &mut buf[y * line_bytes..(y + 1) * line_bytes];
                for x in 0..out_px {
                    let v: u16 = 38_000 + ((x * 7 + y * 13) % 500) as u16;
                    let le = v.to_le_bytes();
                    for c in 0..3 {
                        row[(x * 3 + c) * 2] = le[0];
                        row[(x * 3 + c) * 2 + 1] = le[1];
                    }
                }
            }
        } else if is_tpu_fiducial {
            // SYMBOL_863/862: 2 bright fiducial blobs (w=80, h=60) in left (0..920) & right (8316..9236) windows
            // Note: byte offset +0x616E = 24942 bytes = 8314 RGB pixels!
            let right_px = 0x616E / 3;
            for y in 0..lines {
                let row = &mut buf[y * line_bytes..(y + 1) * line_bytes];
                for x in 0..out_px {
                    let in_y = (200..260).contains(&y);
                    let in_left = (300..380).contains(&x);
                    let in_right = (right_px + 300..right_px + 380).contains(&x);
                    let v = if in_y && (in_left || in_right) { 220u8 } else { 20u8 };
                    row[x * 3] = v;
                    row[x * 3 + 1] = v;
                    row[x * 3 + 2] = v;
                }
            }
        } else if is_ob_or_dark {
            // Dark / optical-black capture (SAR offset cal, OB pedestal, dark shading)
            for y in 0..lines {
                let row = &mut buf[y * line_bytes..(y + 1) * line_bytes];
                for x in 0..out_px {
                    // Small spatial dark-current variation (0..40) + even/odd tap offset (8)
                    let tap = if (x & 1) == 1 { 8.0 } else { 0.0 };
                    let ripple = ((x % 17) as f64) * 1.5;
                    for c in 0..channels {
                        let ch_idx = if channels == 3 { c } else { 1 };
                        let v16 = (base_dark[ch_idx] + off_rgb[ch_idx] * 16.0 + tap + ripple)
                            .clamp(0.0, 65535.0) as u16;
                        write_sample(row, x, c, channels, bpp, v16);
                    }
                }
            }
        } else if !is_main_scan {
            // Illuminated calibration (gain / shutter / lamp PWM / white shading)
            // Compute effective exposure ratio per channel
            let lamp_mode = self.lamp_pwm_1e22[9];
            let active_pwm = if lamp_mode == 4 || tpu_pwm > 0.0 {
                tpu_pwm.max(ccd_period)
            } else if lamp1 > 0.0 && lamp2 > 0.0 {
                (lamp1 + lamp2) * 0.5
            } else {
                lamp1.max(lamp2).max(ccd_period)
            };
            // Nominal strip brightness tuned so gain ~ 25..30 (1.5x..1.7x) hits 8-bit ~224!
            let lamp_mult = (self.lamp_scale_pct.max(10) as f64) / 100.0;
            let base_resp = [125.0 * lamp_mult, 140.0 * lamp_mult, 118.0 * lamp_mult];
            for y in 0..lines {
                let row = &mut buf[y * line_bytes..(y + 1) * line_bytes];
                for x in 0..out_px {
                    // Subtle parabolic illumination falloff across strip (0.94..1.00)
                    let nx = if out_px > 1 {
                        (x as f64 / (out_px - 1) as f64) * 2.0 - 1.0
                    } else {
                        0.0
                    };
                    let vignette = 1.0 - 0.06 * nx * nx;
                    for c in 0..channels {
                        // In calibration captures, libesintA1 expects R=0, G=1, B=2 order
                        let ch_idx = if channels == 3 { c } else { 1 };
                        let exp_factor = if sh_rgb[ch_idx] > 0.0 {
                            (sh_rgb[ch_idx] / 2500.0).clamp(0.05, 8.0)
                        } else if tpu_pwm > 0.0 {
                            (tpu_pwm / 3500.0).clamp(0.05, 8.0)
                        } else {
                            (active_pwm / ccd_period).clamp(0.05, 4.0)
                        };
                        let v8 = (base_resp[ch_idx] * exp_factor * gain_rgb[ch_idx] * vignette
                            + (off_rgb[ch_idx] * 16.0) / 256.0)
                            .clamp(0.0, 255.0);
                        let v16 = (v8 * 257.0).clamp(0.0, 65535.0) as u16;
                        write_sample(row, x, c, channels, bpp, v16);
                    }
                }
            }
        } else {
            // Main image scan (speed_en == 0x80): hardware outputs BGR interleaved!
            // Also incorporate uploaded shading/gamma presence deterministically.
            let shading_en = (sh_ctrl & 0x80) != 0;
            let white_min = [
                u16::from_le_bytes(self.shading_pedestals_1e42[0..2].try_into().unwrap()),
                u16::from_le_bytes(self.shading_pedestals_1e42[2..4].try_into().unwrap()),
                u16::from_le_bytes(self.shading_pedestals_1e42[4..6].try_into().unwrap()),
            ];
            let gamma_luts = [
                self.sram.get(&(0x02, 0x0038_0000)),
                self.sram.get(&(0x02, 0x0038_2000)),
                self.sram.get(&(0x02, 0x0038_4000)),
            ];
            for y in 0..lines {
                let row = &mut buf[y * line_bytes..(y + 1) * line_bytes];
                for x in 0..out_px {
                    let (mut r, mut g, mut b) = synth_scene_rgb(self.scene, x, y, out_px, lines);
                    if shading_en {
                        // Gently modulate by calibrated white_min so shading calibration affects image deterministically
                        let scale = |v: u16, wm: u16| -> u16 {
                            let f = 1.0 - ((wm as f64 / 65535.0) * 0.02);
                            ((v as f64) * f).clamp(0.0, 65535.0) as u16
                        };
                        r = scale(r, white_min[0]);
                        g = scale(g, white_min[1]);
                        b = scale(b, white_min[2]);
                    }
                    // Apply uploaded 4096-entry 12-bit hardware gamma LUTs if present
                    let apply_lut = |v: u16, lut: Option<&Vec<u8>>| -> u16 {
                        if let Some(bytes) = lut {
                            let idx = ((v >> 4) as usize).min(4095);
                            if idx * 2 + 1 < bytes.len() {
                                let g12 = u16::from_le_bytes([bytes[idx * 2], bytes[idx * 2 + 1]]);
                                return (g12 << 4) | (g12 >> 8);
                            }
                        }
                        v
                    };
                    r = apply_lut(r, gamma_luts[0]);
                    g = apply_lut(g, gamma_luts[1]);
                    b = apply_lut(b, gamma_luts[2]);

                    if channels == 3 {
                        // Hardware main-scan wire order is BGR!
                        write_sample(row, x, 0, 3, bpp, b);
                        write_sample(row, x, 1, 3, bpp, g);
                        write_sample(row, x, 2, 3, bpp, r);
                    } else {
                        let lum = ((r as u32 * 20 + g as u32 * 60 + b as u32 * 20) / 100) as u16;
                        write_sample(row, x, 0, 1, bpp, lum);
                    }
                }
            }
        }

        // Emit scanlines into tx_buf with an 8-byte hardware trailer after every `eff_block_lines` lines
        let trailer = [0u8; 8];
        if lines == 0 {
            self.push_tx(&trailer);
        } else {
            let mut y = 0;
            while y < lines {
                let take_lines = (lines - y).min(eff_block_lines);
                let byte_start = y * line_bytes;
                let byte_end = (y + take_lines) * line_bytes;
                self.push_tx(&buf[byte_start..byte_end]);
                self.push_tx(&trailer);
                y += take_lines;
            }
        }
        self.record_trace(
            0x1E,
            opcode,
            vec![],
            total_wire_bytes,
            format!(
                "scan {} ({}x{} {}bpp {}ch, {}B+{}x8B){}",
                if is_main_scan { "MAIN" } else { "CAL" },
                out_px,
                lines,
                bpp,
                channels,
                raw_img_bytes,
                num_blocks,
                if is_tpu_edge {
                    " [TPU_EDGE]"
                } else if is_tpu_lamp_check {
                    " [TPU_LAMP]"
                } else if is_tpu_fiducial {
                    " [TPU_FIDUCIAL]"
                } else if is_white_sh {
                    " [WHITE_SH]"
                } else if is_ob_or_dark {
                    " [DARK/OB]"
                } else {
                    ""
                }
            ),
        );
        Ok(())
    }
}

impl UsbTransport for VirtualV600 {
    fn write_bulk(&mut self, data: &[u8]) -> Result<usize, String> {
        self.rx_buf.extend_from_slice(data);
        self.process_rx()?;
        Ok(data.len())
    }

    fn read_bulk(&mut self, buf: &mut [u8]) -> Result<usize, String> {
        let want = if self.max_usb_read_chunk > 0 {
            buf.len().min(self.max_usb_read_chunk)
        } else {
            buf.len()
        };
        if self.tx_buf.len() < want {
            return Err(format!(
                "VirtualV600: read_bulk underflow (requested {} bytes, only {} queued; last trace={:?})",
                want,
                self.tx_buf.len(),
                self.trace.last().map(|t| t.to_string())
            ));
        }
        for slot in buf[..want].iter_mut() {
            *slot = self.tx_buf.pop_front().unwrap();
        }
        Ok(want)
    }
}

fn u24_le(b: &[u8]) -> u32 {
    (b[0] as u32) | ((b[1] as u32) << 8) | ((b[2] as u32) << 16)
}

fn write_sample(row: &mut [u8], x: usize, c: usize, channels: usize, bpp: usize, v16: u16) {
    match bpp {
        16 => {
            let off = (x * channels + c) * 2;
            let le = v16.to_le_bytes();
            row[off] = le[0];
            row[off + 1] = le[1];
        }
        8 => {
            row[x * channels + c] = (v16 >> 8) as u8;
        }
        1 => {
            let bit_idx = x * channels + c;
            if (v16 >> 8) >= 0x80 {
                row[bit_idx / 8] |= 0x80 >> (bit_idx % 8);
            }
        }
        _ => {}
    }
}

fn synth_scene_rgb(scene: SceneKind, x: usize, y: usize, w: usize, h: usize) -> (u16, u16, u16) {
    match scene {
        SceneKind::FlatMidGray => (32768, 32768, 32768),
        SceneKind::ColorBarsAndGrid | SceneKind::WithDefects => {
            let nx = ((x * 65535) / w.max(1)) as u16;
            let ny = ((y * 65535) / h.max(1)) as u16;
            let mut r = nx;
            let mut g = ny;
            let mut b = ((nx as u32 + 65535 - ny as u32) / 2) as u16;
            // Crisp 16-px grid lines to verify L2L alignment & FIR filters
            if x % 16 == 0 || y % 16 == 0 {
                r = 60000;
                g = 60000;
                b = 60000;
            }
            // Inject single-channel vertical streak & hot pixel for defect filter testing
            if scene == SceneKind::WithDefects {
                if x == (w / 3).max(8) {
                    r = 65000; // bright red vertical streak across all y
                }
                if x == (w * 2 / 3).max(12) && y == (h / 2).max(4) {
                    g = 65000; // isolated green hot pixel
                }
            }
            (r, g, b)
        }
    }
}
