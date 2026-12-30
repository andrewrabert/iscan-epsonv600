//! Core types, traits, and USB transport abstraction for isolated testing
//! of `libesintA1.so.2.0.1` against a Rust rewrite.

use std::fmt;

/// Minimal Bulk-only USB transport matching what `libesintA1.so` and a direct
/// Rust V600 driver use (`04b8:013a` has no control transfers).
pub trait UsbTransport {
    fn write_bulk(&mut self, data: &[u8]) -> Result<usize, String>;
    fn read_bulk(&mut self, buf: &mut [u8]) -> Result<usize, String>;
}

/// Source / optical path selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScanSource {
    /// Flatbed reflective (`option = 0`)
    Flatbed,
    /// TPU positive film (`option = 1`, `film_type = 0`)
    TpuPositive,
    /// TPU negative film (`option = 1`, `film_type = 1`)
    TpuNegative,
    /// TPU area-2 / fiducial-calibrated positive (`option = 4`, `film_type = 0`)
    TpuArea2Positive,
    /// TPU IR / Film Digital ICE (`option = 3`, `film_type = 0`)
    TpuIr,
}

impl ScanSource {
    pub fn option_byte(self) -> u8 {
        match self {
            ScanSource::Flatbed => 0,
            ScanSource::TpuPositive | ScanSource::TpuNegative => 1,
            ScanSource::TpuArea2Positive => 4,
            ScanSource::TpuIr => 3,
        }
    }

    pub fn film_type_byte(self) -> u8 {
        match self {
            ScanSource::TpuNegative => 1,
            _ => 0,
        }
    }

    pub fn is_tpu(self) -> bool {
        !matches!(self, ScanSource::Flatbed)
    }
}

/// ESC/I color mode byte (`ESC C` / `FS W[0x18]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ColorMode {
    /// `0x13` — pixel-interleaved RGB
    Rgb,
    /// `0x12` — line-sequential RGB (`RRR...GGG...BBB...`)
    RgbLineSeq,
    /// `0x00` — monochrome luminance (or hardware mono)
    Gray,
    /// `0x10` — Red dropout mono
    DropoutR,
    /// `0x20` — Green dropout mono
    DropoutG,
    /// `0x30` — Blue dropout mono
    DropoutB,
}

impl ColorMode {
    pub fn esc_byte(self) -> u8 {
        match self {
            ColorMode::Rgb => 0x13,
            ColorMode::RgbLineSeq => 0x12,
            ColorMode::Gray => 0x00,
            ColorMode::DropoutR => 0x10,
            ColorMode::DropoutG => 0x20,
            ColorMode::DropoutB => 0x30,
        }
    }

    pub fn channels(self) -> usize {
        match self {
            ColorMode::Rgb | ColorMode::RgbLineSeq => 3,
            _ => 1,
        }
    }
}

/// Deterministic test scene rendered by `VirtualV600` during main scans.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SceneKind {
    /// Smooth RGB gradient + sharp grid lines + color bars.
    ColorBarsAndGrid,
    /// ColorBarsAndGrid with injected 1-px vertical streak and hot-pixel defects.
    WithDefects,
    /// Flat mid-gray field (useful for verifying shading & gamma linearity).
    FlatMidGray,
}

/// Complete specification of an isolated differential test scenario.
#[derive(Debug, Clone)]
pub struct ScanScenario {
    pub name: String,
    /// If true, scanner starts in ROM bootloader (`(s0 & 0x10) == 0`) so driver must upload `esfwA1.bin`.
    pub cold_boot: bool,
    /// Whether TPU hardware is reported attached in `1B 03` (`s1 & 7 == 1`).
    pub tpu_attached: bool,
    pub source: ScanSource,
    pub x_dpi: u32,
    pub y_dpi: u32,
    /// Scan window in `(x_dpi, y_dpi)` pixel coordinates.
    pub x_offset: u32,
    pub y_offset: u32,
    pub width: u32,
    pub height: u32,
    pub color_mode: ColorMode,
    /// Output bit depth: `1`, `8`, or `16`.
    pub depth: u8,
    /// Gamma table selector: `3` (linear base) or `4` (1.8 power base).
    pub gamma_mode: u8,
    /// Optional 256-byte user gamma LUT (applied to all channels via `ESC z 'M'` if `Some`).
    pub user_gamma_lut: Option<[u8; 256]>,
    /// Optional per-channel 256-byte user gamma LUTs (applied via `ESC z 'R'/'G'/'B'` if `Some`).
    pub per_channel_gamma: Option<[[u8; 256]; 3]>,
    /// 1-bit binarization threshold (`0..=255`, default `0x80`).
    pub threshold: u8,
    /// Scan speed mode (`0` = normal, `1` = fast/preview; `FS W[0x1B]` / `ESC g`).
    pub scan_speed_mode: u8,
    /// If true, send `ESC 0xCC 0x01` to disable shading calibration.
    pub disable_shading: bool,
    /// If `Some(n)`, cancel the scan via `CAN` after receiving `n` blocks.
    pub cancel_after_blocks: Option<usize>,
    /// Synthetic test scene for main image capture.
    pub scene: SceneKind,
    /// Block line count for `FS W[0x1c]` (`0` lets driver choose).
    pub block_lines: u8,
    /// If > 0, simulate lamp warm-up (`1B 03` bit `0x01`) for this many `FS F` polls after `1E 77`.
    pub warmup_polls: usize,
    /// If true, arm lamp warm-up on `1E A2` (lamp ON inside `FS G`, like a cold/sleeping physical V600)
    /// instead of `ESC w` -> `1E 77`, testing immediate abort before calibration / `1E 47`.
    pub warmup_on_lamp_a2: bool,
    /// If true, exercise legacy ESC/I query + setter commands (`ESC !`, `ESC ?`, `ESC I`, `ESC i`,
    /// `ESC F`, `ESC f`, `ESC S`, `FS S`, `ESC w/e/R/A/C/D/d/Z/t/g/N`) and legacy `ESC G` scan.
    pub use_legacy_esci: bool,
    /// Simulated lamp intensity multiplier in percent (default `100`; e.g. `45` = dim, `175` = bright).
    pub lamp_scale_pct: u16,
    /// FBF factory EEPROM valid flag (`1E 87 00` byte 0, default `true`).
    pub eeprom_fbf_valid: bool,
    /// FBF factory EEPROM X offset at 6400 dpi (`1E 87 00` bytes 2..4, default `16`).
    pub eeprom_fbf_x_off: u16,
    /// Factory CCD color line spacing value returned by `1E 97` (default `4000` = 40.00 @ 1600 dpi).
    pub color_spacing_val: u32,
    /// Optional cap on bytes returned per `read_bulk` call (`0` = full requested buffer).
    pub max_usb_read_chunk: usize,
    /// If true, also probe invalid ESC/I setter arguments and record ACK/NAK replies.
    pub exercise_error_paths: bool,
    /// If true, exercise all factory/service ESC/I commands (`ESC #`, `0xB1`, `0xC9..0xE2`, `0x0C`, `0x19`)
    /// and legacy `ESC e`/`ESC R`/`ESC A` (`SYMBOL_481`) bounds clamping, recording all replies.
    pub exercise_service_commands: bool,
    /// If `Some(cmd)` (`0xCB`, `0xD1`, `0xE5`, `0xE6`), run the 3-plane factory strip capture (`SYMBOL_706`/`707`)
    /// instead of a standard scan and return all 3 planes in `image_bytes`.
    pub exercise_factory_strip: Option<u8>,
    /// If true, initialize `VirtualV600`'s `param_block_42[27] = 1` (enabling `SYMBOL_496` `1E 68` fast-mode
    /// when paired with legacy `ESC` commands that do not call `ESC g`).
    pub init_param_speed1: bool,
    /// Optional second scan executed inside the same `int_init..int_fini` session (tests carriage backtrack & state reset).
    pub follow_up: Option<Box<ScanScenario>>,
}

impl ScanScenario {
    pub fn default_fbf(name: &str, dpi: u32, width: u32, height: u32) -> Self {
        Self {
            name: name.to_string(),
            cold_boot: false,
            tpu_attached: true,
            source: ScanSource::Flatbed,
            x_dpi: dpi,
            y_dpi: dpi,
            x_offset: 0,
            y_offset: 0,
            width,
            height,
            color_mode: ColorMode::Rgb,
            depth: 8,
            gamma_mode: 3,
            user_gamma_lut: None,
            per_channel_gamma: None,
            threshold: 0x80,
            scan_speed_mode: 0,
            disable_shading: false,
            cancel_after_blocks: None,
            scene: SceneKind::ColorBarsAndGrid,
            block_lines: 16,
            warmup_polls: 0,
            warmup_on_lamp_a2: false,
            use_legacy_esci: false,
            lamp_scale_pct: 100,
            eeprom_fbf_valid: true,
            eeprom_fbf_x_off: 16,
            color_spacing_val: 4000,
            max_usb_read_chunk: 0,
            exercise_error_paths: false,
            exercise_service_commands: false,
            exercise_factory_strip: None,
            init_param_speed1: false,
            follow_up: None,
        }
    }

    pub fn expected_bytes_per_line(&self) -> usize {
        let bits = self.width as usize * self.color_mode.channels() * self.depth as usize;
        (bits + 7) / 8
    }

    pub fn expected_total_image_bytes(&self) -> usize {
        let mut total = self.expected_bytes_per_line() * self.height as usize;
        if let Some(ref next) = self.follow_up {
            total += next.expected_total_image_bytes();
        }
        total
    }
}

/// Captured snapshot of all hardware registers & SRAM tables programmed before/during the scan.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct HardwareSnapshot {
    pub firmware_uploaded: bool,
    pub firmware_len: usize,
    pub firmware_checksum_ok: bool,
    pub firmware_started: bool,
    pub rtc_set: bool,
    pub ccd_mode_1e11: Option<u8>,
    pub afe_1e31: Option<[u8; 12]>,
    pub ccd_time_1e21: Option<[u8; 26]>,
    pub lamp_pwm_1e22: Option<[u8; 12]>,
    pub lamp_cmd_1ea2: Option<u8>,
    pub motor_sel_1e25: Option<u8>,
    pub scan_cfg_1e41: Option<[u8; 22]>,
    pub shading_pedestals_1e42: Option<[u8; 24]>,
    pub shading_targets_1e43: Option<[u8; 18]>,
    pub exposure_scale_1e5a: Option<[u8; 4]>,
    pub motor_ctrl_1e01: Option<[u8; 12]>,
    pub tpu_home_offset_1e8a: Option<u16>,
    pub cancel_sent_1e18: bool,
    pub scan_start_opcode: Option<u8>,
    /// Uploaded SRAM tables keyed by `(type, addr)`.
    pub sram_tables: Vec<((u8, u32), Vec<u8>)>,
}

/// A single decoded wire command observed by `VirtualV600`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TraceEvent {
    pub seq: usize,
    pub prefix: u8,
    pub opcode: u8,
    pub payload_out: Vec<u8>,
    pub response_in_len: usize,
    pub note: String,
}

impl fmt::Display for TraceEvent {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "#{:04} {:02X} {:02X} out={}B in={}B {}",
            self.seq,
            self.prefix,
            self.opcode,
            self.payload_out.len(),
            self.response_in_len,
            self.note
        )
    }
}

/// Complete output of running a scenario against either the blob or a Rust rewrite.
#[derive(Debug, Clone)]
pub struct RunArtifact {
    pub driver_label: String,
    pub scenario_name: String,
    pub width: u32,
    pub height: u32,
    pub channels: usize,
    pub depth: u8,
    pub bytes_per_line: usize,
    pub image_bytes: Vec<u8>,
    /// Captured ESC/I query/status reply bytes (compared bit-for-bit across drivers).
    pub esci_replies: Vec<u8>,
    pub cancelled: bool,
    /// Snapshot captured right when the final main scan (`1E 47`/`1E 48` with `speed_en == 0x80`) starts.
    pub main_scan_hw: HardwareSnapshot,
    /// Final hardware state at session teardown.
    pub final_hw: HardwareSnapshot,
    /// Ordered list of every `0x1B`/`0x1E` command exchanged over USB.
    pub trace: Vec<TraceEvent>,
}

/// Trait for plugging a **direct-to-USB Rust rewrite** (bypassing ESC/I) into the differential harness.
pub trait DirectDriver {
    fn name(&self) -> &str;
    fn run_scenario(
        &mut self,
        usb: &mut dyn UsbTransport,
        scenario: &ScanScenario,
    ) -> Result<DirectScanOutput, String>;
}

#[derive(Debug, Clone)]
pub struct DirectScanOutput {
    pub image_bytes: Vec<u8>,
    /// Captured ESC/I query/status reply bytes (compared bit-for-bit across drivers).
    pub esci_replies: Vec<u8>,
    pub cancelled: bool,
}

/// Trait for plugging an **ESC/I-compatible driver** (either `BlobDriver` wrapping `libesintA1.so`
/// or a Rust `.so`/struct implementing `int_init`/`int_read`/`int_write`/`int_fini`).
pub trait EsciDriver {
    fn name(&self) -> &str;
    fn init(&mut self, usb: Box<dyn UsbTransport>) -> Result<(), String>;
    fn write(&mut self, data: &[u8]) -> Result<(), String>;
    fn read(&mut self, buf: &mut [u8]) -> Result<(), String>;
    fn fini(&mut self) -> Result<Box<dyn UsbTransport>, String>;
}
