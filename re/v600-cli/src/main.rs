//! Standalone single-binary CLI for the Epson Perfection V600 Photo (GT-X820).
//!
//! Embeds `esfwA1.bin` and talks directly to the scanner over Linux `usbdevfs`
//! (`/dev/bus/usb`) using the clean-room `esint-v600` driver — no SANE, no `epkowa`,
//! no `libesintA1.so`, and no `libusb` required.

mod image;
mod usbfs;

use std::fs::{self, File};
use std::io::{self, Write};
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use clap::{Args, Parser, Subcommand, ValueEnum};
use esint_v600::driver::{
    ColorMode, FbfLamp, GammaConfig, LampCommand, LampPower, ManualExposure, ScanConfig,
    ScanSource, V600Driver, FBF_MAX_HEIGHT_IN, FBF_MAX_WIDTH_IN, TPU_MAX_HEIGHT_IN,
    TPU_MAX_WIDTH_IN,
};
use esint_v600::tables::AFE_GAIN_LUT_X1000;
use image::{ImageFormat, ImageSpec, StreamingImageWriter};
use serde::Serialize;
use usbfs::{discover_v600_devices, select_device, UsbfsTransport};

/// Embedded `esfwA1.bin` S1C33 firmware (65,793 bytes).
pub const EMBEDDED_FIRMWARE: &[u8] = include_bytes!("../../blobs/esfwA1.bin");

#[derive(Parser, Debug)]
#[command(
    name = "v600",
    version,
    about = "Standalone driver & CLI for the Epson Perfection V600 Photo (GT-X820)",
    long_about = "Single-binary Rust driver and CLI for the Epson Perfection V600 Photo (GT-X820, USB 04b8:013a).\n\
                  Embeds esfwA1.bin and speaks 0x1B/0x1E USB Bulk directly via Linux usbdevfs — no SANE or libusb required."
)]
struct Cli {
    /// USB device selector: BUS:ADDR (e.g. 001:008) or /dev/bus/usb/BBB/DDD
    #[arg(long, global = true)]
    device: Option<String>,

    /// USB bulk transfer timeout in seconds
    #[arg(long, global = true, default_value_t = 60)]
    timeout: u64,

    /// Override embedded esfwA1.bin with an external firmware file
    #[arg(long, global = true)]
    firmware: Option<PathBuf>,

    /// Enable timestamped USB command tracing on stderr
    #[arg(long, global = true)]
    debug: bool,

    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand, Debug)]
enum Command {
    /// List connected Epson V600 (04b8:013a) USB devices
    List {
        /// Output machine-readable JSON
        #[arg(long)]
        json: bool,
    },

    /// Display full scanner identity, status, EEPROM, AFE, and calibration info
    Info {
        /// Output machine-readable JSON
        #[arg(long)]
        json: bool,
    },

    /// Display all hardware capabilities, supported DPIs, and bed geometry (offline)
    Capabilities {
        /// Output machine-readable JSON
        #[arg(long)]
        json: bool,
    },

    /// Acquire an image from flatbed, TPU (positive/negative), or Digital ICE (IR)
    Scan(ScanArgs),

    /// Control scanner illumination lamps and warm-up
    Lamp {
        #[command(subcommand)]
        action: LampAction,
    },

    /// Inspect, home, or slew the flatbed / TPU stepper carriages
    Carriage {
        #[command(subcommand)]
        action: CarriageAction,
    },

    /// Read or monitor front-panel scanner buttons (Scan / Copy / Email / PDF)
    Button {
        /// Continuously poll and print button press/release events until Ctrl-C
        #[arg(long)]
        watch: bool,

        /// Poll interval in milliseconds when --watch is active
        #[arg(long, default_value_t = 150)]
        interval_ms: u64,
    },

    /// Reset scanner firmware/hardware (1B 40) and optionally reset USB port
    Reset {
        /// Also issue a kernel USB port reset (USBDEVFS_RESET)
        #[arg(long)]
        usb: bool,
    },

    /// Inspect, upload, or extract the embedded S1C33 firmware (esfwA1.bin)
    Firmware {
        #[command(subcommand)]
        action: FirmwareAction,
    },

    /// Low-level hardware diagnostics, EEPROM, presets, factory shading strips, SRAM/register reads
    Diag {
        #[command(subcommand)]
        action: DiagAction,
    },
}

#[derive(ValueEnum, Debug, Clone, Copy)]
enum CliSource {
    #[value(alias = "fbf")]
    Flatbed,
    #[value(alias = "tpu", alias = "pos")]
    TpuPos,
    #[value(alias = "neg")]
    TpuNeg,
    TpuArea2Pos,
    TpuArea2Neg,
    #[value(alias = "ir")]
    TpuIr,
    #[value(alias = "ir6")]
    TpuIr6,
}

impl From<CliSource> for ScanSource {
    fn from(s: CliSource) -> Self {
        match s {
            CliSource::Flatbed => ScanSource::Flatbed,
            CliSource::TpuPos => ScanSource::TpuPositive,
            CliSource::TpuNeg => ScanSource::TpuNegative,
            CliSource::TpuArea2Pos => ScanSource::TpuArea2Positive,
            CliSource::TpuArea2Neg => ScanSource::TpuArea2Negative,
            CliSource::TpuIr => ScanSource::TpuIr,
            CliSource::TpuIr6 => ScanSource::TpuIrMode6,
        }
    }
}

#[derive(ValueEnum, Debug, Clone, Copy)]
enum CliColorMode {
    Color,
    Gray,
    #[value(alias = "mono", alias = "binary")]
    Lineart,
    DropoutR,
    DropoutG,
    DropoutB,
}

impl From<CliColorMode> for ColorMode {
    fn from(m: CliColorMode) -> Self {
        match m {
            CliColorMode::Color => ColorMode::Color,
            CliColorMode::Gray => ColorMode::Gray,
            CliColorMode::Lineart => ColorMode::Lineart,
            CliColorMode::DropoutR => ColorMode::DropoutRed,
            CliColorMode::DropoutG => ColorMode::DropoutGreen,
            CliColorMode::DropoutB => ColorMode::DropoutBlue,
        }
    }
}

#[derive(ValueEnum, Debug, Clone, Copy)]
enum CliUnit {
    Mm,
    In,
    Px,
}

#[derive(ValueEnum, Debug, Clone, Copy)]
enum CliFormat {
    Tiff,
    Png,
    Pnm,
    Raw,
}

impl From<CliFormat> for ImageFormat {
    fn from(f: CliFormat) -> Self {
        match f {
            CliFormat::Tiff => ImageFormat::Tiff,
            CliFormat::Png => ImageFormat::Png,
            CliFormat::Pnm => ImageFormat::Pnm,
            CliFormat::Raw => ImageFormat::Raw,
        }
    }
}

#[derive(ValueEnum, Debug, Clone, Copy)]
enum CliPreset {
    Full,
    A4,
    A5,
    Letter,
    #[value(name = "4x6")]
    Photo4x6,
    #[value(name = "5x7")]
    Photo5x7,
    #[value(name = "35mm")]
    Film35mm,
    #[value(name = "120")]
    Film120,
}

#[derive(ValueEnum, Debug, Clone, Copy)]
enum CliFbfLamp {
    Dual,
    Main,
    Sub,
}

impl From<CliFbfLamp> for FbfLamp {
    fn from(l: CliFbfLamp) -> Self {
        match l {
            CliFbfLamp::Dual => FbfLamp::Dual,
            CliFbfLamp::Main => FbfLamp::Main,
            CliFbfLamp::Sub => FbfLamp::Sub,
        }
    }
}

#[derive(Args, Debug)]
struct ScanArgs {
    /// Output file path ('-' writes to stdout)
    #[arg(short, long, default_value = "scan.tiff")]
    output: String,

    /// Output image format (inferred from file extension if omitted)
    #[arg(short, long, value_enum)]
    format: Option<CliFormat>,

    /// Optical source / film mode
    #[arg(short, long, value_enum, default_value_t = CliSource::Flatbed)]
    source: CliSource,

    /// Scan resolution in DPI (sets both X and Y unless --x-dpi/--y-dpi given)
    #[arg(short = 'r', long, default_value_t = 400)]
    dpi: u32,

    /// Horizontal (main-scan) DPI override
    #[arg(long)]
    x_dpi: Option<u32>,

    /// Vertical (sub-scan) DPI override
    #[arg(long)]
    y_dpi: Option<u32>,

    /// Color mode
    #[arg(short, long, value_enum, default_value_t = CliColorMode::Color)]
    mode: CliColorMode,

    /// Bits per channel (1 for lineart; 8 or 16 for color/gray/dropout)
    #[arg(short, long)]
    depth: Option<u8>,

    /// 1-bit binarization threshold (0..255)
    #[arg(long, default_value_t = 128)]
    threshold: u8,

    /// Coordinate unit for --left/--top/--width/--height
    #[arg(short, long, value_enum, default_value_t = CliUnit::Mm)]
    unit: CliUnit,

    /// Left offset in --unit
    #[arg(short = 'x', long, default_value_t = 0.0)]
    left: f64,

    /// Top offset in --unit
    #[arg(short = 'y', long, default_value_t = 0.0)]
    top: f64,

    /// Scan width in --unit (defaults to remaining bed width or --preset)
    #[arg(short = 'w', long)]
    width: Option<f64>,

    /// Scan height in --unit (defaults to remaining bed height or --preset)
    #[arg(short = 'H', long)]
    height: Option<f64>,

    /// Named scan area preset (overridden by explicit --width/--height)
    #[arg(long, value_enum)]
    preset: Option<CliPreset>,

    /// Gamma curve: 'linear', 'power' (~1.8 HW curve), or a numeric gamma float (e.g. 2.2)
    #[arg(long, default_value = "linear")]
    gamma: String,

    /// Load custom 256-byte (mono) or 768-byte (R,G,B) raw/text gamma LUT file
    #[arg(long)]
    gamma_lut: Option<PathBuf>,

    /// Flatbed illumination lamp selection
    #[arg(long, value_enum, default_value_t = CliFbfLamp::Dual)]
    lamp: CliFbfLamp,

    /// Flatbed lamp PWM power percentage: 100, 85, 58, or 3
    #[arg(long, default_value_t = 100)]
    lamp_power: u8,

    /// Disable hardware shading correction (raw sensor output)
    #[arg(long)]
    no_shading: bool,

    /// Select high-speed hardware timing tables (faster FBF line periods; auto-enabled for 533 dpi FBF and 960/4000/5600/8000 dpi TPU Y)
    #[arg(long)]
    high_speed: bool,

    /// Enable fast preview preset mode (1E 68 / 1E 93 / 1E 48; requires full-width 200 or 400 dpi FBF, 1/8-bit, dual lamp)
    #[arg(long)]
    fast: bool,

    /// Manual AFE offsets as R,G,B (e.g. 152,156,140)
    #[arg(long, value_parser = parse_rgb_u16)]
    afe_offset: Option<[u16; 3]>,

    /// Manual AFE PGA gain indices (0..=63) as R,G,B (e.g. 41,26,28)
    #[arg(long, value_parser = parse_rgb_u8)]
    afe_gain: Option<[u8; 3]>,

    /// Manual lamp PWM on-time in microseconds (1E 22)
    #[arg(long)]
    exposure_pwm: Option<u32>,

    /// Manual electronic shutters in microseconds as R,G,B (1E 21)
    #[arg(long, value_parser = parse_rgb_u32)]
    shutter: Option<[u32; 3]>,

    /// Skip automatic AFE / shutter calibration loop (use manual or active AFE settings)
    #[arg(long)]
    skip_cal: bool,

    /// Print the final calibrated/locked AFE offsets, gains, PWM, and shutters to stderr
    #[arg(long)]
    print_exposure: bool,

    /// Maximum seconds to wait for lamp warm-up if reported by scanner
    #[arg(long, default_value_t = 60)]
    warmup_timeout: u64,

    /// Suppress progress output on stderr
    #[arg(short, long)]
    quiet: bool,
}

#[derive(Subcommand, Debug)]
enum LampAction {
    /// Query current lamp & warm-up status (1E A1 / 1B 03)
    Status,
    /// Turn a lamp on (1E A2)
    On {
        #[arg(value_enum)]
        target: LampOnTarget,
    },
    /// Turn lamp(s) off (1E A2)
    Off {
        #[arg(value_enum, default_value_t = LampOffTarget::All)]
        target: LampOffTarget,
    },
    /// Trigger lamp warm-up (1E 77)
    Warmup {
        /// Wait until warm-up bit clears
        #[arg(long)]
        wait: bool,
        /// Timeout in seconds when --wait is set
        #[arg(long, default_value_t = 60)]
        timeout: u64,
    },
}

#[derive(ValueEnum, Debug, Clone, Copy)]
enum LampOnTarget {
    FbfDual,
    FbfMain,
    FbfSub,
    Tpu,
    Ir0,
    Ir1,
}

#[derive(ValueEnum, Debug, Clone, Copy)]
enum LampOffTarget {
    All,
    Fbf,
    FbfDual,
    FbfSub,
    Tpu,
    Ir0,
    Ir1,
}

#[derive(Subcommand, Debug)]
enum CarriageAction {
    /// Read current FBF and TPU carriage step counters (1E 86 / 1B 25)
    Pos,
    /// Home the flatbed carriage to its home sensor (1E FA)
    Home,
    /// Slew FBF or TPU carriage to an absolute step or relative delta
    Move {
        #[arg(long, value_enum, default_value_t = MotorTarget::Fbf)]
        motor: MotorTarget,

        /// Absolute target step position
        #[arg(long, conflicts_with = "delta")]
        to: Option<u32>,

        /// Relative step delta (positive = forward, negative = reverse)
        #[arg(long, allow_hyphen_values = true, conflicts_with = "to")]
        delta: Option<i32>,
    },
}

#[derive(ValueEnum, Debug, Clone, Copy)]
enum MotorTarget {
    Fbf,
    Tpu,
}

#[derive(Subcommand, Debug)]
enum FirmwareAction {
    /// Check whether scanner is in ROM bootloader or running SRAM firmware
    Status,
    /// Upload firmware (embedded esfwA1.bin or --firmware)
    Upload {
        /// Upload even if firmware is already active
        #[arg(long)]
        force: bool,
    },
    /// Extract the embedded esfwA1.bin blob to a file on disk
    Extract {
        /// Destination file path
        path: PathBuf,
    },
}

#[derive(Subcommand, Debug)]
enum DiagAction {
    /// Read all 4 fast-calibration preset slots (1E 93: IDs 0, 2, 3, 4)
    Presets {
        #[arg(long)]
        json: bool,
    },
    /// Read FBF EEPROM, TPU fiducials, TPU home offset, color spacing, and factory lamp cal
    Eeprom {
        #[arg(long)]
        json: bool,
    },
    /// Read last calibration telemetry block (1E B0)
    Telemetry {
        #[arg(long)]
        json: bool,
    },
    /// Read and decode the 42-byte firmware stESC_CMD parameter block (1E 53)
    ParamBlock {
        #[arg(long)]
        json: bool,
    },
    /// Read two-phase factory calibration buffer via 1E D4 (or D5 variant)
    ServiceD4 {
        /// Use subcommand 2 (ESC 0xD5) instead of subcommand 1 (ESC 0xD4)
        #[arg(long)]
        d5: bool,
        /// Optional output file for payload bytes (otherwise hex-dumped)
        #[arg(short, long)]
        output: Option<PathBuf>,
    },
    /// Read three-phase factory defect/shading buffer via 1E D6
    ServiceD6 {
        /// Optional output prefix/file for phase 1 & phase 2 bytes (otherwise hex-dumped)
        #[arg(short, long)]
        output: Option<PathBuf>,
    },
    /// Capture a factory 3-plane shading reference strip (ESC 0xCB/D1/E5/E6)
    ShadingStrip {
        /// Output path (.ppm/.png/.raw); if omitted only prints channel statistics
        #[arg(short, long)]
        output: Option<PathBuf>,
        #[arg(long, value_enum, default_value_t = StripSource::Flatbed)]
        source: StripSource,
        /// Turn lamp off before capture (dark reference, ESC 0xD1)
        #[arg(long)]
        dark: bool,
        #[arg(long, value_enum, default_value_t = CliFbfLamp::Dual)]
        lamp: CliFbfLamp,
    },
    /// Read scanner SRAM via 1E 83
    SramRead {
        /// SRAM memory type (e.g. 0x02 gamma4096, 0x03 gamma256, 0x09 generic)
        #[arg(long, value_parser = parse_hex_u8)]
        mem_type: u8,
        /// Start address (hex or decimal, e.g. 0x021FFC00)
        #[arg(long, value_parser = parse_hex_u32)]
        addr: u32,
        /// Number of bytes to read
        #[arg(long)]
        len: usize,
        /// Optional output file (otherwise hex-dumped to stdout)
        #[arg(short, long)]
        output: Option<PathBuf>,
    },
    /// Write bytes from a file into scanner SRAM via 1E 84 (requires --yes)
    SramWrite {
        /// SRAM memory type (e.g. 0x03 user gamma, 0x09 generic)
        #[arg(long, value_parser = parse_hex_u8)]
        mem_type: u8,
        /// Start address (hex or decimal)
        #[arg(long, value_parser = parse_hex_u32)]
        addr: u32,
        /// Input binary file to write
        #[arg(short, long)]
        input: PathBuf,
        /// Confirm hardware write operation
        #[arg(long)]
        yes: bool,
    },
    /// Read 8/16/32-bit register from 24-bit scanner address space (1B 23/24/25)
    RegRead {
        /// 24-bit address (hex or decimal, e.g. 0x0037F844)
        #[arg(long, value_parser = parse_hex_u32)]
        addr: u32,
        /// Width in bytes: 1, 2, or 4
        #[arg(long, default_value_t = 4)]
        size: u8,
    },
    /// Write 8/16/32-bit value to 24-bit scanner address space (1B 20/21/22, requires --yes)
    RegWrite {
        /// 24-bit address (hex or decimal)
        #[arg(long, value_parser = parse_hex_u32)]
        addr: u32,
        /// Value to write (hex or decimal)
        #[arg(long, value_parser = parse_hex_u32)]
        value: u32,
        /// Width in bytes: 1, 2, or 4
        #[arg(long, default_value_t = 4)]
        size: u8,
        /// Confirm hardware write operation
        #[arg(long)]
        yes: bool,
    },
    /// Write persistent scanner calibration fields (1E 8A / 1E 96 / 1E 88, requires --yes)
    EepromWrite {
        /// Set TPU home offset (1E 8A)
        #[arg(long)]
        tpu_home: Option<u32>,
        /// Set 7 CCD color line-spacing u32 values as comma-separated list (1E 96, nominal ~4000)
        #[arg(long)]
        color_spacing: Option<String>,
        /// Set 18-byte TPU fiducial block as 36 hex characters or comma-separated hex bytes (1E 88)
        #[arg(long)]
        tpu_fiducial: Option<String>,
        /// Confirm EEPROM / persistent calibration write
        #[arg(long)]
        yes: bool,
    },
    /// Send vendor control byte 1E DE (requires --yes)
    ServiceDe {
        #[arg(long, value_parser = parse_hex_u8)]
        value: u8,
        #[arg(long)]
        yes: bool,
    },
    /// Send factory maintenance command 1E CE (requires --yes)
    ServiceCe {
        #[arg(long)]
        yes: bool,
    },
    /// Synchronize host RTC (1E E1) or query diagnostic counter (1E E2)
    Rtc {
        /// Sync host wall-clock RTC hour counter (1E E1)
        #[arg(long)]
        sync: bool,
        /// Read 4-byte counter for 16-bit selector via 1E E2 (hex or decimal)
        #[arg(long, value_parser = parse_hex_u16)]
        read: Option<u16>,
    },
    /// Send raw hex bytes over USB Bulk OUT and optionally read N bytes from Bulk IN
    Raw {
        /// Hex bytes to send (e.g. 1B 03)
        #[arg(required = true)]
        bytes: Vec<String>,
        /// Number of response bytes to read from Bulk IN
        #[arg(long, default_value_t = 0)]
        read: usize,
    },
}

#[derive(ValueEnum, Debug, Clone, Copy)]
enum StripSource {
    Flatbed,
    Tpu,
    TpuIr,
}

fn parse_hex_u8(s: &str) -> Result<u8, String> {
    let t = s.trim();
    if let Some(hex) = t.strip_prefix("0x").or_else(|| t.strip_prefix("0X")) {
        u8::from_str_radix(hex, 16).map_err(|e| format!("invalid hex u8 '{}': {}", s, e))
    } else {
        t.parse::<u8>()
            .map_err(|e| format!("invalid u8 '{}': {}", s, e))
    }
}

fn parse_hex_u16(s: &str) -> Result<u16, String> {
    let t = s.trim();
    if let Some(hex) = t.strip_prefix("0x").or_else(|| t.strip_prefix("0X")) {
        u16::from_str_radix(hex, 16).map_err(|e| format!("invalid hex u16 '{}': {}", s, e))
    } else {
        t.parse::<u16>()
            .map_err(|e| format!("invalid u16 '{}': {}", s, e))
    }
}

fn parse_hex_u32(s: &str) -> Result<u32, String> {
    let t = s.trim();
    if let Some(hex) = t.strip_prefix("0x").or_else(|| t.strip_prefix("0X")) {
        u32::from_str_radix(hex, 16).map_err(|e| format!("invalid hex u32 '{}': {}", s, e))
    } else {
        t.parse::<u32>()
            .map_err(|e| format!("invalid u32 '{}': {}", s, e))
    }
}

fn parse_rgb_u8(s: &str) -> Result<[u8; 3], String> {
    let parts: Vec<&str> = s.split(',').map(|x| x.trim()).collect();
    if parts.len() != 3 {
        return Err(format!("expected 3 comma-separated values R,G,B; got '{}'", s));
    }
    Ok([
        parse_hex_u8(parts[0])?,
        parse_hex_u8(parts[1])?,
        parse_hex_u8(parts[2])?,
    ])
}

fn parse_rgb_u16(s: &str) -> Result<[u16; 3], String> {
    let parts: Vec<&str> = s.split(',').map(|x| x.trim()).collect();
    if parts.len() != 3 {
        return Err(format!("expected 3 comma-separated values R,G,B; got '{}'", s));
    }
    Ok([
        parse_hex_u16(parts[0])?,
        parse_hex_u16(parts[1])?,
        parse_hex_u16(parts[2])?,
    ])
}

fn parse_rgb_u32(s: &str) -> Result<[u32; 3], String> {
    let parts: Vec<&str> = s.split(',').map(|x| x.trim()).collect();
    if parts.len() != 3 {
        return Err(format!("expected 3 comma-separated values R,G,B; got '{}'", s));
    }
    Ok([
        parse_hex_u32(parts[0])?,
        parse_hex_u32(parts[1])?,
        parse_hex_u32(parts[2])?,
    ])
}

fn parse_hex_bytes_exact(s: &str, expected: usize) -> Result<Vec<u8>, String> {
    let trimmed = s.trim();
    let bytes = if trimmed.contains(',') || trimmed.contains(' ') {
        trimmed
            .split(|c: char| c == ',' || c.is_whitespace())
            .filter(|t| !t.is_empty())
            .map(|tok| {
                let clean = tok
                    .strip_prefix("0x")
                    .or_else(|| tok.strip_prefix("0X"))
                    .unwrap_or(tok);
                u8::from_str_radix(clean, 16)
                    .map_err(|e| format!("invalid hex byte '{}': {}", tok, e))
            })
            .collect::<Result<Vec<_>, _>>()?
    } else {
        let hex = trimmed
            .strip_prefix("0x")
            .or_else(|| trimmed.strip_prefix("0X"))
            .unwrap_or(trimmed);
        if hex.len() != expected * 2 {
            return Err(format!(
                "expected {} hex chars ({} bytes), got {}",
                expected * 2,
                expected,
                hex.len()
            ));
        }
        (0..expected)
            .map(|i| {
                u8::from_str_radix(&hex[i * 2..i * 2 + 2], 16)
                    .map_err(|e| format!("invalid hex pair '{}': {}", &hex[i * 2..i * 2 + 2], e))
            })
            .collect::<Result<Vec<_>, _>>()?
    };
    if bytes.len() != expected {
        return Err(format!(
            "expected {} bytes, got {}",
            expected,
            bytes.len()
        ));
    }
    Ok(bytes)
}

fn load_firmware_bytes(override_path: Option<&PathBuf>) -> Result<Vec<u8>, String> {
    match override_path {
        Some(p) => {
            fs::read(p).map_err(|e| format!("failed to read firmware '{}': {}", p.display(), e))
        }
        None => Ok(EMBEDDED_FIRMWARE.to_vec()),
    }
}

fn open_driver(cli: &Cli, cancel: Arc<AtomicBool>) -> Result<V600Driver, String> {
    let dev = select_device(cli.device.as_deref())?;
    let transport = UsbfsTransport::open_device(&dev, Duration::from_secs(cli.timeout), Some(cancel))?;
    let fw = load_firmware_bytes(cli.firmware.as_ref())?;
    V600Driver::open(Box::new(transport), &fw)
}

fn open_driver_raw(cli: &Cli, cancel: Arc<AtomicBool>) -> Result<V600Driver, String> {
    let dev = select_device(cli.device.as_deref())?;
    let transport = UsbfsTransport::open_device(&dev, Duration::from_secs(cli.timeout), Some(cancel))?;
    Ok(V600Driver::open_raw(Box::new(transport)))
}

fn button_name(code: u8) -> &'static str {
    match code {
        0 => "none",
        1 => "Scan",
        2 => "Copy",
        3 => "Email",
        4 => "PDF",
        _ => "unknown",
    }
}

fn gain_db_str(idx: u8) -> String {
    let x1000 = AFE_GAIN_LUT_X1000.get(idx as usize).copied().unwrap_or(1000);
    format!("{:.3}x", x1000 as f64 / 1000.0)
}

fn hex_dump(data: &[u8], base_addr: u32) {
    for (i, chunk) in data.chunks(16).enumerate() {
        let addr = base_addr.wrapping_add((i * 16) as u32);
        print!("{:08X}: ", addr);
        for j in 0..16 {
            if let Some(&b) = chunk.get(j) {
                print!("{:02X} ", b);
            } else {
                print!("   ");
            }
            if j == 7 {
                print!(" ");
            }
        }
        print!(" |");
        for &b in chunk {
            let c = if (0x20..=0x7E).contains(&b) {
                b as char
            } else {
                '.'
            };
            print!("{}", c);
        }
        println!("|");
    }
}

fn to_pixels(val: f64, unit: CliUnit, dpi: u32) -> u32 {
    let px = match unit {
        CliUnit::Mm => (val / 25.4) * (dpi as f64),
        CliUnit::In => val * (dpi as f64),
        CliUnit::Px => val,
    };
    px.max(0.0).round() as u32
}

fn preset_size_inches(preset: CliPreset, source: ScanSource) -> (f64, f64) {
    match preset {
        CliPreset::Full => source.max_area_inches(),
        CliPreset::A4 => (210.0 / 25.4, 297.0 / 25.4),
        CliPreset::A5 => (148.0 / 25.4, 210.0 / 25.4),
        CliPreset::Letter => (8.5, 11.0),
        CliPreset::Photo4x6 => (4.0, 6.0),
        CliPreset::Photo5x7 => (5.0, 7.0),
        CliPreset::Film35mm => (36.0 / 25.4, 24.0 / 25.4),
        CliPreset::Film120 => (60.0 / 25.4, 60.0 / 25.4),
    }
}

fn parse_gamma_lut_file(path: &PathBuf) -> Result<[[u8; 256]; 3], String> {
    let raw = fs::read(path)
        .map_err(|e| format!("failed to read gamma LUT '{}': {}", path.display(), e))?;
    if raw.len() == 256 {
        let mut lut = [0u8; 256];
        lut.copy_from_slice(&raw);
        return Ok([lut, lut, lut]);
    }
    if raw.len() == 768 {
        let mut luts = [[0u8; 256]; 3];
        luts[0].copy_from_slice(&raw[0..256]);
        luts[1].copy_from_slice(&raw[256..512]);
        luts[2].copy_from_slice(&raw[512..768]);
        return Ok(luts);
    }
    // Otherwise parse whitespace/comma-separated decimal integers
    let text = std::str::from_utf8(&raw).map_err(|_| {
        format!(
            "gamma LUT '{}' must be 256 or 768 raw bytes, or UTF-8 text of 256/768 integers",
            path.display()
        )
    })?;
    let vals: Vec<u8> = text
        .split(|c: char| c.is_whitespace() || c == ',' || c == ';')
        .filter(|s| !s.is_empty())
        .map(|s| {
            s.parse::<u8>()
                .map_err(|e| format!("invalid LUT entry '{}': {}", s, e))
        })
        .collect::<Result<Vec<_>, _>>()?;
    if vals.len() == 256 {
        let mut lut = [0u8; 256];
        lut.copy_from_slice(&vals);
        Ok([lut, lut, lut])
    } else if vals.len() == 768 {
        let mut luts = [[0u8; 256]; 3];
        luts[0].copy_from_slice(&vals[0..256]);
        luts[1].copy_from_slice(&vals[256..512]);
        luts[2].copy_from_slice(&vals[512..768]);
        Ok(luts)
    } else {
        Err(format!(
            "gamma LUT '{}' contains {} values (expected 256 or 768)",
            path.display(),
            vals.len()
        ))
    }
}

fn build_gamma_config(gamma_str: &str, lut_path: Option<&PathBuf>) -> Result<GammaConfig, String> {
    if let Some(p) = lut_path {
        let luts = parse_gamma_lut_file(p)?;
        return Ok(GammaConfig {
            hw_mode: 3,
            user_luts: Some(luts),
        });
    }
    match gamma_str.to_ascii_lowercase().as_str() {
        "linear" | "1" | "1.0" => Ok(GammaConfig {
            hw_mode: 3,
            user_luts: None,
        }),
        "power" | "hw" => Ok(GammaConfig {
            hw_mode: 4,
            user_luts: None,
        }),
        other => {
            let g: f64 = other.parse().map_err(|_| {
                format!(
                    "invalid --gamma '{}'; expected 'linear', 'power', or a positive float (e.g. 2.2)",
                    gamma_str
                )
            })?;
            if !(0.1..=10.0).contains(&g) {
                return Err(format!("--gamma {} out of range (0.1..=10.0)", g));
            }
            let lut = GammaConfig::power_lut(g);
            Ok(GammaConfig {
                hw_mode: 3,
                user_luts: Some([lut, lut, lut]),
            })
        }
    }
}

fn build_scan_config(args: &ScanArgs) -> Result<ScanConfig, String> {
    let source: ScanSource = args.source.into();
    let x_dpi = args.x_dpi.unwrap_or(args.dpi);
    let y_dpi = args.y_dpi.unwrap_or(args.dpi);
    let color_mode: ColorMode = args.mode.into();
    let bit_depth = args.depth.unwrap_or(match color_mode {
        ColorMode::Lineart => 1,
        _ => 8,
    });

    let (max_w_in, max_h_in) = source.max_area_inches();
    let max_w_px = (max_w_in * x_dpi as f64).floor() as u32;
    let max_h_px = (max_h_in * y_dpi as f64).floor() as u32;

    let x_offset = to_pixels(args.left, args.unit, x_dpi);
    let y_offset = to_pixels(args.top, args.unit, y_dpi);

    let (preset_w_px, preset_h_px) = if let Some(preset) = args.preset {
        let (pw, ph) = preset_size_inches(preset, source);
        (
            ((pw * x_dpi as f64).floor() as u32).min(max_w_px.saturating_sub(x_offset)),
            ((ph * y_dpi as f64).floor() as u32).min(max_h_px.saturating_sub(y_offset)),
        )
    } else {
        (
            max_w_px.saturating_sub(x_offset),
            max_h_px.saturating_sub(y_offset),
        )
    };

    let mut width = match args.width {
        Some(w) => to_pixels(w, args.unit, x_dpi),
        None => preset_w_px,
    };
    let height = match args.height {
        Some(h) => to_pixels(h, args.unit, y_dpi),
        None => preset_h_px,
    };

    // For 1-bit scans, round width to a multiple of 8 when derived from physical units (mm/in) or default area.
    if bit_depth == 1 && (args.width.is_none() || !matches!(args.unit, CliUnit::Px)) {
        width = (width & !7).max(8);
    }

    let lamp_power = match args.lamp_power {
        100 => LampPower::Full100,
        85 => LampPower::Pct85,
        58 => LampPower::Pct58,
        3 => LampPower::Pct3,
        other => {
            return Err(format!(
                "invalid --lamp-power {}; must be 100, 85, 58, or 3",
                other
            ))
        }
    };

    let gamma = build_gamma_config(&args.gamma, args.gamma_lut.as_ref())?;

    Ok(ScanConfig {
        source,
        x_dpi,
        y_dpi,
        x_offset,
        y_offset,
        width,
        height,
        color_mode,
        bit_depth,
        threshold: args.threshold,
        gamma,
        fbf_lamp: args.lamp.into(),
        lamp_power,
        disable_shading: args.no_shading,
        high_speed: args.high_speed,
        fast_mode: args.fast,
        exposure: ManualExposure {
            afe_offsets: args.afe_offset,
            afe_gains: args.afe_gain,
            lamp_pwm_us: args.exposure_pwm,
            shutters_us: args.shutter,
            skip_calibration: args.skip_cal,
        },
        warmup_timeout_secs: args.warmup_timeout,
    })
}

fn cmd_list(json: bool) -> Result<(), String> {
    let devices = discover_v600_devices()?;
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&devices).map_err(|e| e.to_string())?
        );
        return Ok(());
    }
    if devices.is_empty() {
        println!("No Epson Perfection V600 (04b8:013a) USB devices found.");
        return Ok(());
    }
    for d in &devices {
        println!(
            "{}  {}  {:04x}:{:04x}  {}  ({} Mbps)  [{}]",
            d.bus_addr(),
            d.dev_path,
            d.vid,
            d.pid,
            d.product,
            if d.speed_mbps.is_empty() {
                "?"
            } else {
                &d.speed_mbps
            },
            if d.accessible {
                "accessible"
            } else {
                "permission denied"
            }
        );
    }
    if devices.iter().any(|d| !d.accessible) {
        eprintln!(
            "\nHint: grant access via udev rule:\n  \
             SUBSYSTEM==\"usb\", ATTR{{idVendor}}==\"04b8\", ATTR{{idProduct}}==\"013a\", MODE=\"0660\", GROUP=\"scanner\""
        );
    }
    Ok(())
}

#[derive(Serialize)]
struct CapabilitiesJson {
    usb_vid_pid: &'static str,
    model: &'static str,
    flatbed: SourceCapsJson,
    tpu_visible: SourceCapsJson,
    tpu_ir: SourceCapsJson,
    color_modes: Vec<&'static str>,
    bit_depths: Vec<u8>,
    output_formats: Vec<&'static str>,
}

#[derive(Serialize)]
struct SourceCapsJson {
    max_width_in: f64,
    max_height_in: f64,
    max_width_mm: f64,
    max_height_mm: f64,
    x_dpis: Vec<u32>,
    y_dpis: Vec<u32>,
    high_speed_x_dpis: Vec<u32>,
    high_speed_y_dpis: Vec<u32>,
}

fn cmd_capabilities(json: bool) -> Result<(), String> {
    let caps = CapabilitiesJson {
        usb_vid_pid: "04b8:013a",
        model: "Epson Perfection V600 Photo (GT-X820)",
        flatbed: SourceCapsJson {
            max_width_in: FBF_MAX_WIDTH_IN,
            max_height_in: FBF_MAX_HEIGHT_IN,
            max_width_mm: (FBF_MAX_WIDTH_IN * 25.4 * 10.0).round() / 10.0,
            max_height_mm: (FBF_MAX_HEIGHT_IN * 25.4 * 10.0).round() / 10.0,
            x_dpis: ScanSource::Flatbed.supported_x_dpis(false),
            y_dpis: ScanSource::Flatbed.supported_y_dpis(false),
            high_speed_x_dpis: ScanSource::Flatbed.supported_x_dpis(true),
            high_speed_y_dpis: ScanSource::Flatbed.supported_y_dpis(true),
        },
        tpu_visible: SourceCapsJson {
            max_width_in: TPU_MAX_WIDTH_IN,
            max_height_in: TPU_MAX_HEIGHT_IN,
            max_width_mm: (TPU_MAX_WIDTH_IN * 25.4 * 10.0).round() / 10.0,
            max_height_mm: (TPU_MAX_HEIGHT_IN * 25.4 * 10.0).round() / 10.0,
            x_dpis: ScanSource::TpuPositive.supported_x_dpis(false),
            y_dpis: ScanSource::TpuPositive.supported_y_dpis(false),
            high_speed_x_dpis: ScanSource::TpuPositive.supported_x_dpis(true),
            high_speed_y_dpis: ScanSource::TpuPositive.supported_y_dpis(true),
        },
        tpu_ir: SourceCapsJson {
            max_width_in: TPU_MAX_WIDTH_IN,
            max_height_in: TPU_MAX_HEIGHT_IN,
            max_width_mm: (TPU_MAX_WIDTH_IN * 25.4 * 10.0).round() / 10.0,
            max_height_mm: (TPU_MAX_HEIGHT_IN * 25.4 * 10.0).round() / 10.0,
            x_dpis: ScanSource::TpuIr.supported_x_dpis(false),
            y_dpis: ScanSource::TpuIr.supported_y_dpis(false),
            high_speed_x_dpis: ScanSource::TpuIr.supported_x_dpis(true),
            high_speed_y_dpis: ScanSource::TpuIr.supported_y_dpis(true),
        },
        color_modes: vec![
            "color",
            "gray",
            "lineart",
            "dropout-r",
            "dropout-g",
            "dropout-b",
        ],
        bit_depths: vec![1, 8, 16],
        output_formats: vec!["tiff", "png", "pnm", "raw"],
    };

    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&caps).map_err(|e| e.to_string())?
        );
        return Ok(());
    }

    println!("{} (USB {})", caps.model, caps.usb_vid_pid);
    println!(
        "Embedded firmware: esfwA1.bin ({} bytes)\n",
        EMBEDDED_FIRMWARE.len()
    );
    println!(
        "Flatbed (FBF):  {:.2}\" x {:.2}\" ({:.1} x {:.1} mm)",
        caps.flatbed.max_width_in,
        caps.flatbed.max_height_in,
        caps.flatbed.max_width_mm,
        caps.flatbed.max_height_mm
    );
    println!("  X DPIs (normal):     {:?}", caps.flatbed.x_dpis);
    println!("  Y DPIs (normal):     {:?}", caps.flatbed.y_dpis);
    println!("  X DPIs (high-speed): {:?}", caps.flatbed.high_speed_x_dpis);
    println!("  Y DPIs (high-speed): {:?}", caps.flatbed.high_speed_y_dpis);
    println!(
        "\nTPU Visible (Positive / Negative / Area 2):  {:.2}\" x {:.2}\" ({:.1} x {:.1} mm)",
        caps.tpu_visible.max_width_in,
        caps.tpu_visible.max_height_in,
        caps.tpu_visible.max_width_mm,
        caps.tpu_visible.max_height_mm
    );
    println!("  X DPIs:              {:?}", caps.tpu_visible.x_dpis);
    println!("  Y DPIs (normal):     {:?}", caps.tpu_visible.y_dpis);
    println!("  Y DPIs (high-speed): {:?}", caps.tpu_visible.high_speed_y_dpis);
    println!(
        "\nTPU IR / Digital ICE:  {:.2}\" x {:.2}\" ({:.1} x {:.1} mm)",
        caps.tpu_ir.max_width_in,
        caps.tpu_ir.max_height_in,
        caps.tpu_ir.max_width_mm,
        caps.tpu_ir.max_height_mm
    );
    println!("  X DPIs:              {:?}", caps.tpu_ir.x_dpis);
    println!("  Y DPIs:              {:?}", caps.tpu_ir.y_dpis);
    println!("\nColor modes:    {}", caps.color_modes.join(", "));
    println!("Bit depths:     1 (lineart), 8, 16");
    println!("Output formats: tiff (auto BigTIFF >3.5GB), png, pnm (pbm/pgm/ppm), raw");
    println!("Area presets:   full, a4, a5, letter, 4x6, 5x7, 35mm, 120");
    Ok(())
}

#[derive(Serialize)]
struct InfoJson {
    vendor: String,
    model: String,
    firmware_version: String,
    firmware_uploaded_now: bool,
    status_hex: String,
    firmware_active: bool,
    busy: bool,
    motor_busy: bool,
    warming_up: bool,
    fatal_error: bool,
    tpu_attached: bool,
    ext_cover_status: u8,
    lamp_status: u8,
    button: u8,
    button_name: &'static str,
    fbf_pos: u32,
    tpu_pos: Option<u16>,
    fbf_eeprom_valid: bool,
    fbf_eeprom_x_offset: i32,
    tpu_home_offset: Option<u32>,
    color_spacing_0p01_lines: [u32; 7],
    active_afe_offsets: [u16; 3],
    active_afe_gains: [u8; 3],
    factory_lamp_cal: Vec<u8>,
}

fn decode_signed_mag_x_off(raw: u16) -> i32 {
    if (raw & 0x8000) != 0 {
        -((0x8000u32 - (raw as u32 & 0x7FFF)) as i32)
    } else {
        raw as i32
    }
}

fn cmd_info(cli: &Cli, json: bool, cancel: Arc<AtomicBool>) -> Result<(), String> {
    let mut drv = open_driver(cli, cancel)?;
    let info = drv.info()?;

    let x_off_raw = u16::from_le_bytes([info.fbf_eeprom[2], info.fbf_eeprom[3]]);
    let x_off_signed = decode_signed_mag_x_off(x_off_raw);

    if json {
        let j = InfoJson {
            vendor: info.vendor,
            model: info.model,
            firmware_version: info.firmware_version,
            firmware_uploaded_now: drv.firmware_uploaded_on_open,
            status_hex: format!(
                "{:02X} {:02X}",
                info.status.raw_status[0], info.status.raw_status[1]
            ),
            firmware_active: info.status.firmware_active,
            busy: info.status.busy,
            motor_busy: info.status.motor_busy,
            warming_up: info.status.warming_up,
            fatal_error: info.status.fatal_error,
            tpu_attached: info.status.tpu_attached,
            ext_cover_status: info.status.ext_cover_status,
            lamp_status: info.status.lamp_status,
            button: info.status.button,
            button_name: button_name(info.status.button),
            fbf_pos: info.status.fbf_pos,
            tpu_pos: info.status.tpu_pos,
            fbf_eeprom_valid: info.fbf_eeprom[0] == 1,
            fbf_eeprom_x_offset: x_off_signed,
            tpu_home_offset: info.tpu_home_offset,
            color_spacing_0p01_lines: info.color_spacing,
            active_afe_offsets: info.active_afe_offsets,
            active_afe_gains: info.active_afe_gains,
            factory_lamp_cal: info.factory_lamp_cal.to_vec(),
        };
        println!(
            "{}",
            serde_json::to_string_pretty(&j).map_err(|e| e.to_string())?
        );
        return Ok(());
    }

    println!(
        "Scanner:     {} {} (FW {})",
        info.vendor, info.model, info.firmware_version
    );
    if drv.firmware_uploaded_on_open {
        println!("Firmware:    uploaded embedded esfwA1.bin on connect");
    } else {
        println!("Firmware:    running in SRAM (already loaded)");
    }
    println!(
        "Status:      0x{:02X} 0x{:02X} (ready={}, busy={}, motor={}, warmup={}, fatal={})",
        info.status.raw_status[0],
        info.status.raw_status[1],
        !info.status.busy && !info.status.motor_busy && !info.status.fatal_error,
        info.status.busy,
        info.status.motor_busy,
        info.status.warming_up,
        info.status.fatal_error
    );
    println!(
        "Option unit: {}",
        if info.status.tpu_attached {
            "TPU (Transparency Unit attached)"
        } else if info.status.adf_attached {
            "ADF"
        } else {
            "None (Flatbed only)"
        }
    );
    println!(
        "Cover/Lock:  0x{:02X} (lock_or_fatal={}, tpu_cover_err={})",
        info.status.ext_cover_status,
        (info.status.ext_cover_status & 0x10) != 0,
        (info.status.ext_cover_status & 0x02) != 0
    );
    println!("Lamp status: 0x{:02X}", info.status.lamp_status);
    println!(
        "Button:      {} ({})",
        info.status.button,
        button_name(info.status.button)
    );
    match info.status.tpu_pos {
        Some(tp) => println!("Carriage:    FBF={} steps, TPU={} steps", info.status.fbf_pos, tp),
        None => println!("Carriage:    FBF={} steps", info.status.fbf_pos),
    }
    println!(
        "FBF EEPROM:  valid={}, x_offset={} (raw 0x{:04X})",
        info.fbf_eeprom[0] == 1,
        x_off_signed,
        x_off_raw
    );
    if let Some(th) = info.tpu_home_offset {
        println!("TPU Home:    {} steps (0x{:04X})", th & 0xFFFF, th & 0xFFFF);
    }
    if let Some(fid) = info.tpu_fiducial {
        println!("TPU Fiducial: valid={}", fid[0]);
    }
    let spacing_str: Vec<String> = info
        .color_spacing
        .iter()
        .map(|&v| format!("{:.2}", v as f64 / 100.0))
        .collect();
    println!("CCD Spacing: [{}] lines @ 1600 dpi", spacing_str.join(", "));
    println!(
        "Active AFE:  offsets=[{}, {}, {}]  gains=[{} ({}), {} ({}), {} ({})]",
        info.active_afe_offsets[0],
        info.active_afe_offsets[1],
        info.active_afe_offsets[2],
        info.active_afe_gains[0],
        gain_db_str(info.active_afe_gains[0]),
        info.active_afe_gains[1],
        gain_db_str(info.active_afe_gains[1]),
        info.active_afe_gains[2],
        gain_db_str(info.active_afe_gains[2]),
    );
    Ok(())
}

fn cmd_scan(cli: &Cli, args: &ScanArgs, cancel: Arc<AtomicBool>) -> Result<ExitCode, String> {
    let cfg = build_scan_config(args)?;

    let format = match args.format {
        Some(f) => f.into(),
        None if args.output == "-" => ImageFormat::Tiff,
        None => ImageFormat::from_path(&args.output).unwrap_or(ImageFormat::Tiff),
    };

    let t0 = Instant::now();
    if !args.quiet {
        eprintln!(
            "Opening scanner (source={:?}, {}x{} dpi, {}x{} px @ ({},{}), {:?} {}-bit)...",
            cfg.source,
            cfg.x_dpi,
            cfg.y_dpi,
            cfg.width,
            cfg.height,
            cfg.x_offset,
            cfg.y_offset,
            cfg.color_mode,
            cfg.bit_depth
        );
    }

    let mut drv = open_driver(cli, cancel.clone())?;
    if drv.firmware_uploaded_on_open && !args.quiet {
        eprintln!("Uploaded embedded firmware esfwA1.bin.");
    }

    if !args.quiet {
        eprintln!("Calibrating & preparing scan...");
    }
    let mut session = drv.start_scan(&cfg)?;
    if args.print_exposure {
        let ex = session.exposure_summary();
        let pwm = if cfg.source.is_tpu() {
            ex.tpu_lamp_pwm_us
        } else {
            ex.lamp1_pwm_us.max(ex.lamp2_pwm_us)
        };
        eprintln!(
            "Exposure: line_period={}us high_speed={} fast_1e68={} lamp_pwm=[{},{},tpu={}]us shutters={:?}us",
            ex.line_period_us,
            ex.high_speed_table,
            ex.fast_preview_1e68,
            ex.lamp1_pwm_us,
            ex.lamp2_pwm_us,
            ex.tpu_lamp_pwm_us,
            ex.shutters_us
        );
        eprintln!(
            "Reuse:    --skip-cal --afe-offset {},{},{} --afe-gain {},{},{} --exposure-pwm {} --shutter {},{},{}",
            ex.afe_offsets[0],
            ex.afe_offsets[1],
            ex.afe_offsets[2],
            ex.afe_gains[0],
            ex.afe_gains[1],
            ex.afe_gains[2],
            pwm,
            ex.shutters_us[0],
            ex.shutters_us[1],
            ex.shutters_us[2]
        );
    }

    let spec = ImageSpec {
        width: session.width(),
        height: session.height(),
        channels: session.channels(),
        bit_depth: session.bit_depth(),
        x_dpi: session.x_dpi(),
        y_dpi: session.y_dpi(),
    };

    let to_stdout = args.output == "-";
    let out_writer: Box<dyn Write> = if to_stdout {
        Box::new(io::stdout().lock())
    } else {
        let f = File::create(&args.output)
            .map_err(|e| format!("failed to create '{}': {}", args.output, e))?;
        Box::new(f)
    };
    let mut img = StreamingImageWriter::new(format, out_writer, spec)?;

    let total_lines = session.height();
    let total_bytes = (spec.row_bytes() as u64) * (total_lines as u64);
    let scan_t0 = Instant::now();
    let mut last_report = Instant::now();
    let mut lines_done: u32 = 0;

    while let Some(row) = session.next_line()? {
        if cancel.load(Ordering::Relaxed) {
            if !args.quiet {
                eprintln!("\nCtrl-C received — cancelling scan cleanly (1E 18)...");
            }
            let _ = session.cancel();
            drop(img);
            if !to_stdout {
                let _ = fs::remove_file(&args.output);
            }
            return Ok(ExitCode::from(130));
        }

        img.write_row(&row)?;
        lines_done += 1;

        if !args.quiet && (last_report.elapsed() >= Duration::from_millis(250) || lines_done == total_lines) {
            let pct = (lines_done as f64 / total_lines.max(1) as f64) * 100.0;
            let elapsed = scan_t0.elapsed().as_secs_f64().max(0.001);
            let mb_done = (lines_done as f64 * spec.row_bytes() as f64) / (1024.0 * 1024.0);
            let mb_per_s = mb_done / elapsed;
            let eta = if lines_done > 0 {
                elapsed * ((total_lines - lines_done) as f64 / lines_done as f64)
            } else {
                0.0
            };
            eprint!(
                "\rScanning: {:5.1}% ({}/{} lines, {:.1} MB/s, ETA {:.0}s)   ",
                pct, lines_done, total_lines, mb_per_s, eta
            );
            let _ = io::stderr().flush();
            last_report = Instant::now();
        }
    }

    img.finish()?;
    if !args.quiet {
        eprintln!(
            "\nDone: {} ({}x{}, {}ch {}-bit, {:.2} MiB) in {:.2}s",
            if to_stdout { "<stdout>" } else { &args.output },
            spec.width,
            spec.height,
            spec.channels,
            spec.bit_depth,
            total_bytes as f64 / (1024.0 * 1024.0),
            t0.elapsed().as_secs_f64()
        );
    }

    Ok(ExitCode::SUCCESS)
}

fn cmd_lamp(cli: &Cli, action: &LampAction, cancel: Arc<AtomicBool>) -> Result<(), String> {
    let mut drv = open_driver(cli, cancel)?;
    match action {
        LampAction::Status => {
            let st = drv.status()?;
            println!(
                "Lamp status byte (1E A1): 0x{:02X} | warming_up={} | status=[{:02X}, {:02X}]",
                st.lamp_status, st.warming_up, st.raw_status[0], st.raw_status[1]
            );
        }
        LampAction::On { target } => {
            let cmd = match target {
                LampOnTarget::FbfDual => LampCommand::FbfDualOn,
                LampOnTarget::FbfMain => LampCommand::FbfMainOn,
                LampOnTarget::FbfSub => LampCommand::FbfSubOn,
                LampOnTarget::Tpu => LampCommand::TpuOn,
                LampOnTarget::Ir0 => LampCommand::Ir0On,
                LampOnTarget::Ir1 => LampCommand::Ir1On,
            };
            drv.set_lamp(cmd)?;
            println!("Lamp ON: {:?} (1E A2 0x{:02X})", target, cmd as u8);
        }
        LampAction::Off { target } => match target {
            LampOffTarget::All => {
                drv.set_lamp(LampCommand::FbfOff)?;
                drv.set_lamp(LampCommand::FbfDualOff)?;
                if drv.tpu_attached {
                    let _ = drv.set_lamp(LampCommand::TpuOff);
                    let _ = drv.set_lamp(LampCommand::Ir0Off);
                    let _ = drv.set_lamp(LampCommand::Ir1Off);
                }
                println!("All lamps turned OFF.");
            }
            LampOffTarget::Fbf => {
                drv.set_lamp(LampCommand::FbfOff)?;
                println!("FBF lamp OFF.");
            }
            LampOffTarget::FbfDual => {
                drv.set_lamp(LampCommand::FbfDualOff)?;
                println!("FBF dual lamp OFF.");
            }
            LampOffTarget::FbfSub => {
                drv.set_lamp(LampCommand::FbfSubOff)?;
                println!("FBF sub lamp OFF.");
            }
            LampOffTarget::Tpu => {
                drv.set_lamp(LampCommand::TpuOff)?;
                println!("TPU lamp OFF.");
            }
            LampOffTarget::Ir0 => {
                drv.set_lamp(LampCommand::Ir0Off)?;
                println!("TPU IR0 lamp OFF.");
            }
            LampOffTarget::Ir1 => {
                drv.set_lamp(LampCommand::Ir1Off)?;
                println!("TPU IR1 lamp OFF.");
            }
        },
        LampAction::Warmup { wait, timeout } => {
            drv.trigger_warmup()?;
            println!("Triggered lamp warm-up (1E 77).");
            if *wait {
                println!("Waiting for warm-up to complete (timeout {}s)...", timeout);
                drv.wait_warmup(Duration::from_secs(*timeout))?;
                println!("Lamp ready.");
            }
        }
    }
    Ok(())
}

fn cmd_carriage(cli: &Cli, action: &CarriageAction, cancel: Arc<AtomicBool>) -> Result<(), String> {
    let mut drv = open_driver(cli, cancel)?;
    match action {
        CarriageAction::Pos => {
            let st = drv.status()?;
            match st.tpu_pos {
                Some(tp) => println!("FBF: {} steps\nTPU: {} steps", st.fbf_pos, tp),
                None => println!("FBF: {} steps (TPU not attached)", st.fbf_pos),
            }
        }
        CarriageAction::Home => {
            drv.home_fbf()?;
            let st = drv.status()?;
            println!("Homed FBF carriage (position: {} steps).", st.fbf_pos);
        }
        CarriageAction::Move { motor, to, delta } => match (motor, to, delta) {
            (MotorTarget::Fbf, Some(target), None) => {
                let new_pos = drv.move_fbf_to_step(*target)?;
                println!("FBF carriage moved to {} steps.", new_pos);
            }
            (MotorTarget::Tpu, Some(target), None) => {
                let t = u16::try_from(*target)
                    .map_err(|_| format!("TPU step {} exceeds u16::MAX", target))?;
                let new_pos = drv.move_tpu_to_step(t)?;
                println!("TPU carriage moved to {} steps.", new_pos);
            }
            (m, None, Some(d)) => {
                let steps = d.unsigned_abs();
                let rev = *d < 0;
                drv.slew_relative(steps, rev, matches!(m, MotorTarget::Tpu))?;
                let st = drv.status()?;
                match st.tpu_pos {
                    Some(tp) => println!("Moved {:?} by {} steps (FBF={}, TPU={}).", m, d, st.fbf_pos, tp),
                    None => println!("Moved {:?} by {} steps (FBF={}).", m, d, st.fbf_pos),
                }
            }
            _ => return Err("specify either --to <STEP> or --delta <SIGNED_STEPS>".to_string()),
        },
    }
    Ok(())
}

fn cmd_button(
    cli: &Cli,
    watch: bool,
    interval_ms: u64,
    cancel: Arc<AtomicBool>,
) -> Result<(), String> {
    let mut drv = open_driver(cli, cancel.clone())?;
    if !watch {
        let b = drv.usb.cmd_read_button()?;
        println!("{} ({})", b, button_name(b));
        return Ok(());
    }
    eprintln!("Watching front-panel buttons (Ctrl-C to exit)...");
    let mut last: Option<u8> = None;
    while !cancel.load(Ordering::Relaxed) {
        let b = drv.usb.cmd_read_button()?;
        if last != Some(b) {
            if b != 0 {
                println!("pressed: {} ({})", b, button_name(b));
            } else if let Some(prev) = last {
                println!("released: {} ({})", prev, button_name(prev));
            }
            let _ = io::stdout().flush();
            last = Some(b);
        }
        thread::sleep(Duration::from_millis(interval_ms.max(20)));
    }
    Ok(())
}

fn cmd_reset(cli: &Cli, usb_reset: bool, cancel: Arc<AtomicBool>) -> Result<(), String> {
    let dev = select_device(cli.device.as_deref())?;
    let transport = UsbfsTransport::open_device(&dev, Duration::from_secs(cli.timeout), Some(cancel))?;
    if usb_reset {
        transport.usb_port_reset()?;
        println!("Issued USB port reset on {} ({}).", dev.bus_addr(), dev.dev_path);
        return Ok(());
    }
    let fw = load_firmware_bytes(cli.firmware.as_ref())?;
    let mut drv = V600Driver::open(Box::new(transport), &fw)?;
    drv.reset()?;
    println!("Scanner hardware/firmware reset complete (1B 40).");
    Ok(())
}

fn cmd_firmware(cli: &Cli, action: &FirmwareAction, cancel: Arc<AtomicBool>) -> Result<(), String> {
    match action {
        FirmwareAction::Extract { path } => {
            fs::write(path, EMBEDDED_FIRMWARE)
                .map_err(|e| format!("failed to write '{}': {}", path.display(), e))?;
            println!(
                "Extracted embedded esfwA1.bin ({} bytes) to {}",
                EMBEDDED_FIRMWARE.len(),
                path.display()
            );
        }
        FirmwareAction::Status => {
            let fw = load_firmware_bytes(cli.firmware.as_ref())?;
            let payload_sum = if fw.len() > 0x101 {
                let len = (fw.len() - 0x100).min(0x10001);
                fw[0x100..0x100 + len - 1]
                    .iter()
                    .fold(0u8, |a, &b| a.wrapping_add(b))
            } else {
                0
            };
            println!(
                "Firmware image: {} bytes (computed 8-bit sum: 0x{:02X})",
                fw.len(),
                payload_sum
            );
            let mut drv = open_driver_raw(cli, cancel)?;
            let st = drv.usb.cmd_status()?;
            let active = (st[0] & 0x10) != 0;
            println!(
                "Device state:   {} (1B 03 = [{:02X}, {:02X}])",
                if active {
                    "SRAM firmware running"
                } else {
                    "ROM bootloader (firmware not loaded)"
                },
                st[0],
                st[1]
            );
            if active {
                let id = drv.usb.cmd_read_identity()?;
                println!("Identity:       \"{}\"", String::from_utf8_lossy(&id));
            }
        }
        FirmwareAction::Upload { force } => {
            let fw = load_firmware_bytes(cli.firmware.as_ref())?;
            let mut drv = open_driver_raw(cli, cancel)?;
            if *force {
                drv.usb.upload_firmware_bytes(&fw)?;
                println!("Force-uploaded firmware ({} bytes) and started MCU.", fw.len());
            } else {
                let uploaded = drv.usb.ensure_firmware_loaded_bytes(&fw)?;
                if uploaded {
                    println!("Uploaded firmware ({} bytes) and started MCU.", fw.len());
                } else {
                    println!("Firmware is already running in SRAM (use --force to re-upload).");
                }
            }
            let id = drv.usb.cmd_read_identity()?;
            println!("Active identity: \"{}\"", String::from_utf8_lossy(&id));
        }
    }
    Ok(())
}

fn cmd_diag(cli: &Cli, action: &DiagAction, cancel: Arc<AtomicBool>) -> Result<(), String> {
    let mut drv = open_driver(cli, cancel)?;
    match action {
        DiagAction::Presets { json } => {
            let presets = drv.read_cal_presets()?;
            if *json {
                #[derive(Serialize)]
                struct PresetJson {
                    id: u8,
                    offsets: [u16; 3],
                    gains: [u8; 3],
                    exposure_pwm: u32,
                }
                let out: Vec<PresetJson> = presets
                    .into_iter()
                    .map(|p| PresetJson {
                        id: p.id,
                        offsets: p.offsets,
                        gains: p.gains,
                        exposure_pwm: p.exposure_pwm,
                    })
                    .collect();
                println!(
                    "{}",
                    serde_json::to_string_pretty(&out).map_err(|e| e.to_string())?
                );
            } else {
                for p in presets {
                    println!(
                        "Preset {}: offsets={:?}  gains=[{} ({}), {} ({}), {} ({})]  exp_pwm={}",
                        p.id,
                        p.offsets,
                        p.gains[0],
                        gain_db_str(p.gains[0]),
                        p.gains[1],
                        gain_db_str(p.gains[1]),
                        p.gains[2],
                        gain_db_str(p.gains[2]),
                        p.exposure_pwm
                    );
                }
            }
        }
        DiagAction::Eeprom { json } => {
            let fbf = drv.usb.cmd_read_fbf_eeprom()?;
            let tpu_fid = if drv.tpu_attached {
                Some(drv.usb.cmd_read_tpu_fiducial()?)
            } else {
                None
            };
            let tpu_home = if drv.tpu_attached {
                Some(drv.usb.cmd_read_tpu_home()?)
            } else {
                None
            };
            let spacing = drv.usb.cmd_read_color_spacing()?;
            let lamp_cal = drv.usb.cmd_read_factory_lamp_cal()?;

            if *json {
                #[derive(Serialize)]
                struct EepJson {
                    fbf_eeprom: Vec<u8>,
                    tpu_fiducial: Option<Vec<u8>>,
                    tpu_home_offset: Option<u32>,
                    color_spacing: [u32; 7],
                    factory_lamp_cal: Vec<u8>,
                }
                println!(
                    "{}",
                    serde_json::to_string_pretty(&EepJson {
                        fbf_eeprom: fbf.to_vec(),
                        tpu_fiducial: tpu_fid.map(|x| x.to_vec()),
                        tpu_home_offset: tpu_home,
                        color_spacing: spacing,
                        factory_lamp_cal: lamp_cal.to_vec(),
                    })
                    .map_err(|e| e.to_string())?
                );
            } else {
                let x_off = u16::from_le_bytes([fbf[2], fbf[3]]);
                println!(
                    "FBF EEPROM (1E 87 00): valid={} x_off={} (raw {:02X?})",
                    fbf[0] == 1,
                    decode_signed_mag_x_off(x_off),
                    fbf
                );
                if let Some(fid) = tpu_fid {
                    let mut marks = [0u16; 8];
                    for i in 0..8 {
                        marks[i] = u16::from_le_bytes([fid[2 + i * 2], fid[3 + i * 2]]);
                    }
                    println!("TPU Fiducials (1E 87 01): valid={} marks={:?}", fid[0], marks);
                }
                if let Some(th) = tpu_home {
                    println!("TPU Home (1E 89): {} (0x{:08X})", th & 0xFFFF, th);
                }
                println!("Color Spacing (1E 97): {:?}", spacing);
                println!("Factory Lamp Cal (1E A8): {:02X?}", lamp_cal);
            }
        }
        DiagAction::Telemetry { json } => {
            let raw = drv.usb.cmd_read_cal_telemetry()?;
            let exp: [u32; 4] = [
                u32::from_le_bytes(raw[0..4].try_into().unwrap()),
                u32::from_le_bytes(raw[4..8].try_into().unwrap()),
                u32::from_le_bytes(raw[8..12].try_into().unwrap()),
                u32::from_le_bytes(raw[12..16].try_into().unwrap()),
            ];
            let gains = [
                u16::from_le_bytes([raw[16], raw[17]]),
                u16::from_le_bytes([raw[18], raw[19]]),
                u16::from_le_bytes([raw[20], raw[21]]),
            ];
            let offsets = [
                u16::from_le_bytes([raw[22], raw[23]]),
                u16::from_le_bytes([raw[24], raw[25]]),
                u16::from_le_bytes([raw[26], raw[27]]),
            ];
            if *json {
                #[derive(Serialize)]
                struct TelJson {
                    exposures: [u32; 4],
                    gain_indices: [u16; 3],
                    offsets: [u16; 3],
                    raw: Vec<u8>,
                }
                println!(
                    "{}",
                    serde_json::to_string_pretty(&TelJson {
                        exposures: exp,
                        gain_indices: gains,
                        offsets,
                        raw: raw.to_vec(),
                    })
                    .map_err(|e| e.to_string())?
                );
            } else {
                println!("Calibration Telemetry (1E B0):");
                println!("  Exposures: {:?}", exp);
                println!("  Gains:     {:?}", gains);
                println!("  Offsets:   {:?}", offsets);
            }
        }
        DiagAction::ParamBlock { json } => {
            let p = drv.read_param_block()?;
            let x_dpi = u32::from_le_bytes(p[0..4].try_into().unwrap());
            let y_dpi = u32::from_le_bytes(p[4..8].try_into().unwrap());
            let x_off = u32::from_le_bytes(p[8..12].try_into().unwrap());
            let y_off = u32::from_le_bytes(p[12..16].try_into().unwrap());
            let width = u32::from_le_bytes(p[16..20].try_into().unwrap());
            let height = u32::from_le_bytes(p[20..24].try_into().unwrap());
            if *json {
                #[derive(Serialize)]
                struct PbJson {
                    x_dpi: u32,
                    y_dpi: u32,
                    x_offset: u32,
                    y_offset: u32,
                    width: u32,
                    height: u32,
                    color_mode: u8,
                    bit_depth: u8,
                    option: u8,
                    speed_mode: u8,
                    block_lines: u8,
                    gamma_mode: u8,
                    threshold: u8,
                    film_type: u8,
                    raw: Vec<u8>,
                }
                println!(
                    "{}",
                    serde_json::to_string_pretty(&PbJson {
                        x_dpi,
                        y_dpi,
                        x_offset: x_off,
                        y_offset: y_off,
                        width,
                        height,
                        color_mode: p[24],
                        bit_depth: p[25],
                        option: p[26],
                        speed_mode: p[27],
                        block_lines: p[28],
                        gamma_mode: p[29],
                        threshold: p[33],
                        film_type: p[37],
                        raw: p.to_vec(),
                    })
                    .map_err(|e| e.to_string())?
                );
            } else {
                println!("Firmware Parameter Block (1E 53, 42 bytes):");
                println!("  DPI:        {}x{}", x_dpi, y_dpi);
                println!("  Window:     {}x{} @ ({}, {})", width, height, x_off, y_off);
                println!(
                    "  Mode:       color=0x{:02X} depth={} option={} speed={} block_lines={}",
                    p[24], p[25], p[26], p[27], p[28]
                );
                println!(
                    "  Tone/Film:  gamma={} threshold={} film_type={}",
                    p[29], p[33], p[37]
                );
                hex_dump(&p, 0);
            }
        }
        DiagAction::ServiceD4 { d5, output } => {
            let (hdr, body) = drv.read_service_d4(*d5)?;
            println!(
                "1E D4 (sub={}) header (10B): {:02X?} | payload: {} bytes",
                if *d5 { 2 } else { 1 },
                hdr,
                body.len()
            );
            if let Some(path) = output {
                fs::write(path, &body)
                    .map_err(|e| format!("failed to write '{}': {}", path.display(), e))?;
                println!("Wrote {} bytes to {}", body.len(), path.display());
            } else if !body.is_empty() {
                hex_dump(&body, 0);
            }
        }
        DiagAction::ServiceD6 { output } => {
            let (hdr, p1, p2) = drv.read_service_d6()?;
            println!(
                "1E D6 header (6B): {:02X?} | phase1: {} B, phase2: {} B",
                hdr,
                p1.len(),
                p2.len()
            );
            if let Some(path) = output {
                let mut combined = Vec::with_capacity(p1.len() + p2.len());
                combined.extend_from_slice(&p1);
                combined.extend_from_slice(&p2);
                fs::write(path, &combined)
                    .map_err(|e| format!("failed to write '{}': {}", path.display(), e))?;
                println!("Wrote {} bytes (phase1+phase2) to {}", combined.len(), path.display());
            } else {
                if !p1.is_empty() {
                    println!("--- Phase 1 ---");
                    hex_dump(&p1, 0);
                }
                if !p2.is_empty() {
                    println!("--- Phase 2 ---");
                    hex_dump(&p2, 0);
                }
            }
        }
        DiagAction::ShadingStrip {
            output,
            source,
            dark,
            lamp,
        } => {
            let src = match source {
                StripSource::Flatbed => ScanSource::Flatbed,
                StripSource::Tpu => ScanSource::TpuPositive,
                StripSource::TpuIr => ScanSource::TpuIr,
            };
            let (planar, width) = drv.capture_factory_strip(src, *dark, (*lamp).into())?;
            for (ci, name) in ["R", "G", "B"].iter().enumerate() {
                let plane = &planar[ci * width..(ci + 1) * width];
                let min = *plane.iter().min().unwrap_or(&0);
                let max = *plane.iter().max().unwrap_or(&0);
                let mean = plane.iter().map(|&v| v as f64).sum::<f64>() / width.max(1) as f64;
                println!(
                    "Plane {} ({} px): min={} mean={:.2} max={}",
                    name, width, min, mean, max
                );
            }
            if let Some(path) = output {
                let p_str = path.to_string_lossy();
                let fmt = ImageFormat::from_path(&p_str).unwrap_or(ImageFormat::Raw);
                if fmt == ImageFormat::Raw {
                    fs::write(path, &planar)
                        .map_err(|e| format!("failed to write '{}': {}", path.display(), e))?;
                } else {
                    // Save as a 1-row RGB image (interleaved)
                    let mut rgb = vec![0u8; width * 3];
                    for x in 0..width {
                        rgb[x * 3] = planar[x];
                        rgb[x * 3 + 1] = planar[width + x];
                        rgb[x * 3 + 2] = planar[2 * width + x];
                    }
                    let f = File::create(path)
                        .map_err(|e| format!("failed to create '{}': {}", path.display(), e))?;
                    let mut w = StreamingImageWriter::new(
                        fmt,
                        f,
                        ImageSpec {
                            width: width as u32,
                            height: 1,
                            channels: 3,
                            bit_depth: 8,
                            x_dpi: if matches!(source, StripSource::TpuIr) {
                                3200
                            } else {
                                6400
                            },
                            y_dpi: 1600,
                        },
                    )?;
                    w.write_row(&rgb)?;
                    w.finish()?;
                }
                println!("Saved factory shading strip to {}", path.display());
            }
        }
        DiagAction::SramRead {
            mem_type,
            addr,
            len,
            output,
        } => {
            let data = drv.usb.cmd_sram_read(*mem_type, *addr, *len)?;
            if let Some(path) = output {
                fs::write(path, &data)
                    .map_err(|e| format!("failed to write '{}': {}", path.display(), e))?;
                println!(
                    "Wrote {} bytes from SRAM type 0x{:02X} @ 0x{:08X} to {}",
                    data.len(),
                    mem_type,
                    addr,
                    path.display()
                );
            } else {
                hex_dump(&data, *addr);
            }
        }
        DiagAction::SramWrite {
            mem_type,
            addr,
            input,
            yes,
        } => {
            if !*yes {
                return Err("refusing to write scanner SRAM without --yes".to_string());
            }
            let data = fs::read(input)
                .map_err(|e| format!("failed to read '{}': {}", input.display(), e))?;
            drv.usb.cmd_sram_write(*mem_type, *addr, &data)?;
            println!(
                "Wrote {} bytes to SRAM type 0x{:02X} @ 0x{:08X} (1E 84).",
                data.len(),
                mem_type,
                addr
            );
        }
        DiagAction::RegRead { addr, size } => match size {
            1 => {
                let v = drv.usb.cmd_read_reg8(*addr)?;
                println!("0x{:06X} (u8):  0x{:02X} ({})", addr, v, v);
            }
            2 => {
                let v = drv.usb.cmd_read_reg16(*addr)?;
                println!("0x{:06X} (u16): 0x{:04X} ({})", addr, v, v);
            }
            4 => {
                let v = drv.usb.cmd_read_reg32(*addr)?;
                println!("0x{:06X} (u32): 0x{:08X} ({})", addr, v, v);
            }
            _ => return Err("--size must be 1, 2, or 4".to_string()),
        },
        DiagAction::RegWrite {
            addr,
            value,
            size,
            yes,
        } => {
            if !*yes {
                return Err("refusing to write hardware register without --yes".to_string());
            }
            match size {
                1 => {
                    let v = u8::try_from(*value)
                        .map_err(|_| format!("value 0x{:X} does not fit in u8", value))?;
                    drv.usb.cmd_write_reg8(*addr, v)?;
                    println!("Wrote 0x{:02X} to 0x{:06X} (1B 20).", v, addr);
                }
                2 => {
                    let v = u16::try_from(*value)
                        .map_err(|_| format!("value 0x{:X} does not fit in u16", value))?;
                    drv.usb.cmd_write_reg16(*addr, v)?;
                    println!("Wrote 0x{:04X} to 0x{:06X} (1B 21).", v, addr);
                }
                4 => {
                    drv.usb.cmd_write_reg32(*addr, *value)?;
                    println!("Wrote 0x{:08X} to 0x{:06X} (1B 22).", value, addr);
                }
                _ => return Err("--size must be 1, 2, or 4".to_string()),
            }
        }
        DiagAction::EepromWrite {
            tpu_home,
            color_spacing,
            tpu_fiducial,
            yes,
        } => {
            if !*yes {
                return Err(
                    "refusing to write persistent EEPROM/calibration data without --yes".to_string(),
                );
            }
            if tpu_home.is_none() && color_spacing.is_none() && tpu_fiducial.is_none() {
                return Err(
                    "specify at least one of --tpu-home, --color-spacing, or --tpu-fiducial"
                        .to_string(),
                );
            }
            if let Some(h) = tpu_home {
                drv.usb.cmd_write_tpu_home(*h)?;
                println!("Wrote TPU home offset {} (1E 8A).", h);
            }
            if let Some(cs_str) = color_spacing {
                let vals: Vec<u32> = cs_str
                    .split(',')
                    .map(|s| parse_hex_u32(s.trim()))
                    .collect::<Result<Vec<_>, _>>()?;
                if vals.len() != 7 {
                    return Err(format!(
                        "--color-spacing requires exactly 7 values, got {}",
                        vals.len()
                    ));
                }
                let mut raw = [0u8; 28];
                for (i, &v) in vals.iter().enumerate() {
                    raw[i * 4..i * 4 + 4].copy_from_slice(&v.to_le_bytes());
                }
                drv.usb.cmd_write_color_spacing_raw(&raw)?;
                println!("Wrote 7-entry color line-spacing table {:?} (1E 96).", vals);
            }
            if let Some(fid_str) = tpu_fiducial {
                let bytes = parse_hex_bytes_exact(fid_str, 18)?;
                let arr: [u8; 18] = bytes.try_into().unwrap();
                drv.usb.cmd_write_tpu_fiducial(&arr)?;
                println!("Wrote 18-byte TPU fiducial record (1E 88).");
            }
        }
        DiagAction::ServiceDe { value, yes } => {
            if !*yes {
                return Err("refusing to send 1E DE without --yes".to_string());
            }
            drv.usb.cmd_service_de(*value)?;
            println!("Sent 1E DE 0x{:02X}.", value);
        }
        DiagAction::ServiceCe { yes } => {
            if !*yes {
                return Err("refusing to send 1E CE without --yes".to_string());
            }
            drv.usb.cmd_service_ce()?;
            println!("Sent 1E CE.");
        }
        DiagAction::Rtc { sync, read } => {
            if *sync {
                drv.usb.cmd_set_rtc()?;
                println!("Synchronized scanner RTC hour counter (1E E1).");
            }
            if let Some(sel) = read {
                let resp = drv.usb.cmd_read_rtc_counter(*sel)?;
                let val = u32::from_le_bytes(resp);
                println!(
                    "RTC counter [0x{:04X}] (1E E2): {} (0x{:08X}, raw {:02X?})",
                    sel, val, val, resp
                );
            }
            if !*sync && read.is_none() {
                return Err("specify --sync and/or --read <SELECTOR>".to_string());
            }
        }
        DiagAction::Raw { bytes, read } => {
            let mut payload = Vec::with_capacity(bytes.len());
            for tok in bytes {
                let clean = tok
                    .trim()
                    .strip_prefix("0x")
                    .or_else(|| tok.trim().strip_prefix("0X"))
                    .unwrap_or(tok.trim());
                let b = u8::from_str_radix(clean, 16)
                    .map_err(|e| format!("invalid hex byte '{}': {}", tok, e))?;
                payload.push(b);
            }
            drv.usb.write_all(&payload)?;
            if *read > 0 {
                let mut resp = vec![0u8; *read];
                drv.usb.read_exact(&mut resp)?;
                hex_dump(&resp, 0);
            } else {
                println!("Sent {} bytes.", payload.len());
            }
        }
    }
    Ok(())
}

fn run() -> Result<ExitCode, String> {
    let cli = Cli::parse();
    if cli.debug {
        // SAFETY: called once at startup before spawning any worker threads.
        unsafe {
            std::env::set_var("ESINT_DEBUG", "1");
        }
    }

    let cancel = Arc::new(AtomicBool::new(false));
    {
        let flag = cancel.clone();
        let _ = ctrlc::set_handler(move || {
            flag.store(true, Ordering::Relaxed);
        });
    }

    match &cli.command {
        Command::List { json } => {
            cmd_list(*json)?;
            Ok(ExitCode::SUCCESS)
        }
        Command::Capabilities { json } => {
            cmd_capabilities(*json)?;
            Ok(ExitCode::SUCCESS)
        }
        Command::Info { json } => {
            cmd_info(&cli, *json, cancel)?;
            Ok(ExitCode::SUCCESS)
        }
        Command::Scan(args) => cmd_scan(&cli, args, cancel),
        Command::Lamp { action } => {
            cmd_lamp(&cli, action, cancel)?;
            Ok(ExitCode::SUCCESS)
        }
        Command::Carriage { action } => {
            cmd_carriage(&cli, action, cancel)?;
            Ok(ExitCode::SUCCESS)
        }
        Command::Button { watch, interval_ms } => {
            cmd_button(&cli, *watch, *interval_ms, cancel)?;
            Ok(ExitCode::SUCCESS)
        }
        Command::Reset { usb } => {
            cmd_reset(&cli, *usb, cancel)?;
            Ok(ExitCode::SUCCESS)
        }
        Command::Firmware { action } => {
            cmd_firmware(&cli, action, cancel)?;
            Ok(ExitCode::SUCCESS)
        }
        Command::Diag { action } => {
            cmd_diag(&cli, action, cancel)?;
            Ok(ExitCode::SUCCESS)
        }
    }
}

fn main() -> ExitCode {
    match run() {
        Ok(code) => code,
        Err(e) => {
            eprintln!("error: {}", e);
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Mutex;
    use esint_v600::usb::UsbTransport;
    use v600_harness::types::{ScanScenario, UsbTransport as HarnessUsb};
    use v600_harness::virtual_v600::VirtualV600;

    #[derive(Clone, Default)]
    struct SharedBuf(Arc<Mutex<Vec<u8>>>);

    impl Write for SharedBuf {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            self.0.lock().unwrap().extend_from_slice(buf);
            Ok(buf.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    struct MockTransport(VirtualV600);

    impl UsbTransport for MockTransport {
        fn write_bulk(&mut self, data: &[u8]) -> Result<usize, String> {
            HarnessUsb::write_bulk(&mut self.0, data)
        }
        fn read_bulk(&mut self, buf: &mut [u8]) -> Result<usize, String> {
            HarnessUsb::read_bulk(&mut self.0, buf)
        }
    }

    #[test]
    fn embedded_firmware_cold_boot_and_scan_all_formats() {
        // Ensure zero sleeps in mock unit test
        unsafe {
            std::env::set_var("ESINT_NO_SLEEP", "1");
        }
        let mut sc = ScanScenario::default_fbf("cli_test", 400, 64, 16);
        sc.cold_boot = true;
        let vdev = VirtualV600::from_scenario(&sc);
        let mut drv = V600Driver::open(Box::new(MockTransport(vdev)), EMBEDDED_FIRMWARE)
            .expect("open with embedded firmware should succeed");
        assert!(drv.firmware_uploaded_on_open);

        let info = drv.info().expect("info query should succeed");
        assert_eq!(info.vendor, "EPSON");
        assert_eq!(info.model, "GT-X820");
        assert_eq!(info.firmware_version, "1.10");

        // Run a 400 dpi 8-bit RGB scan and encode to TIFF, PNG, PNM, and RAW
        let cfg = ScanConfig {
            source: ScanSource::Flatbed,
            x_dpi: 400,
            y_dpi: 400,
            x_offset: 0,
            y_offset: 0,
            width: 64,
            height: 16,
            color_mode: ColorMode::Color,
            bit_depth: 8,
            ..ScanConfig::default()
        };
        let mut session = drv.start_scan(&cfg).expect("start_scan should succeed");
        let spec = ImageSpec {
            width: session.width(),
            height: session.height(),
            channels: session.channels(),
            bit_depth: session.bit_depth(),
            x_dpi: session.x_dpi(),
            y_dpi: session.y_dpi(),
        };
        let mut rows = Vec::new();
        while let Some(r) = session.next_line().expect("next_line") {
            assert_eq!(r.len(), spec.row_bytes());
            rows.push(r);
        }
        assert_eq!(rows.len(), 16);

        for fmt in [ImageFormat::Tiff, ImageFormat::Png, ImageFormat::Pnm, ImageFormat::Raw] {
            let shared = SharedBuf::default();
            let mut w = StreamingImageWriter::new(fmt, shared.clone(), spec).expect("writer");
            for r in &rows {
                w.write_row(r).expect("write_row");
            }
            w.finish().expect("finish");
            let out = shared.0.lock().unwrap();
            assert!(out.len() > 64 * 16 * 3 || fmt == ImageFormat::Png || fmt == ImageFormat::Raw);
            match fmt {
                ImageFormat::Tiff => assert_eq!(&out[0..4], b"II\x2a\x00"),
                ImageFormat::Png => assert_eq!(&out[0..8], b"\x89PNG\r\n\x1a\n"),
                ImageFormat::Pnm => assert!(out.starts_with(b"P6\n64 16\n255\n")),
                ImageFormat::Raw => assert_eq!(out.len(), 64 * 16 * 3),
            }
        }
    }

    #[test]
    fn tiff_png_pnm_16bit_and_1bit_encoding() {
        // 16-bit RGB
        let spec16 = ImageSpec {
            width: 8,
            height: 4,
            channels: 3,
            bit_depth: 16,
            x_dpi: 1600,
            y_dpi: 1600,
        };
        let row16 = vec![0x34u8, 0x12u8].repeat(8 * 3);
        let png_shared = SharedBuf::default();
        let mut pw = StreamingImageWriter::new(ImageFormat::Png, png_shared.clone(), spec16).unwrap();
        for _ in 0..4 {
            pw.write_row(&row16).unwrap();
        }
        pw.finish().unwrap();
        assert_eq!(&png_shared.0.lock().unwrap()[0..8], b"\x89PNG\r\n\x1a\n");

        let pnm_shared = SharedBuf::default();
        let mut nw = StreamingImageWriter::new(ImageFormat::Pnm, pnm_shared.clone(), spec16).unwrap();
        for _ in 0..4 {
            nw.write_row(&row16).unwrap();
        }
        nw.finish().unwrap();
        let pnm_buf = pnm_shared.0.lock().unwrap();
        let hdr = b"P6\n8 4\n65535\n";
        assert!(pnm_buf.starts_with(hdr));
        // Verify LE -> BE swap in PNM 16-bit
        assert_eq!(&pnm_buf[hdr.len()..hdr.len() + 2], &[0x12, 0x34]);

        // 1-bit lineart (verify PBM bit inversion)
        let spec1 = ImageSpec {
            width: 16,
            height: 2,
            channels: 1,
            bit_depth: 1,
            x_dpi: 600,
            y_dpi: 600,
        };
        let row1 = [0xFFu8, 0x00u8]; // 8 white pixels, 8 black pixels
        let pbm_shared = SharedBuf::default();
        let mut bw = StreamingImageWriter::new(ImageFormat::Pnm, pbm_shared.clone(), spec1).unwrap();
        bw.write_row(&row1).unwrap();
        bw.write_row(&row1).unwrap();
        bw.finish().unwrap();
        let pbm_buf = pbm_shared.0.lock().unwrap();
        let pbm_hdr = b"P4\n16 2\n";
        assert!(pbm_buf.starts_with(pbm_hdr));
        assert_eq!(&pbm_buf[pbm_hdr.len()..pbm_hdr.len() + 2], &[0x00, 0xFF]);
    }

    #[test]
    fn high_speed_dpis_manual_exposure_fast_validation_and_diag() {
        unsafe {
            std::env::set_var("ESINT_NO_SLEEP", "1");
        }
        let sc = ScanScenario::default_fbf("hs_test", 400, 64, 16);
        let vdev = VirtualV600::from_scenario(&sc);
        let mut drv = V600Driver::open(Box::new(MockTransport(vdev)), EMBEDDED_FIRMWARE).unwrap();

        // 1. 533 dpi FBF auto-enables high-speed table group (ccd_mode_idx = 4)
        let cfg_533 = ScanConfig {
            source: ScanSource::Flatbed,
            x_dpi: 533,
            y_dpi: 400,
            width: 64,
            height: 8,
            ..ScanConfig::default()
        };
        assert!(cfg_533.effective_high_speed());
        let mut sess = drv.start_scan(&cfg_533).expect("533 dpi FBF should work");
        assert_eq!(sess.ctx().ccd_mode_idx, 4);
        assert!(sess.exposure_summary().high_speed_table);
        let mut n = 0;
        while sess.next_line().unwrap().is_some() {
            n += 1;
        }
        assert_eq!(n, 8);
        drop(sess);

        // 2. Manual AFE + exposure override with --skip-cal
        let cfg_manual = ScanConfig {
            source: ScanSource::Flatbed,
            x_dpi: 400,
            y_dpi: 400,
            width: 32,
            height: 8,
            exposure: ManualExposure {
                afe_offsets: Some([140, 142, 144]),
                afe_gains: Some([30, 25, 27]),
                lamp_pwm_us: Some(900),
                shutters_us: None,
                skip_calibration: true,
            },
            ..ScanConfig::default()
        };
        let mut sess2 = drv.start_scan(&cfg_manual).expect("manual exposure should work");
        let ex = sess2.exposure_summary();
        assert_eq!(ex.afe_offsets, [140, 142, 144]);
        assert_eq!(ex.afe_gains, [30, 25, 27]);
        assert_eq!(ex.lamp1_pwm_us, 900);
        assert_eq!(ex.lamp2_pwm_us, 900);
        while sess2.next_line().unwrap().is_some() {}
        drop(sess2);

        // 3. TPU high-speed Y DPI (960 dpi)
        let cfg_tpu_960 = ScanConfig {
            source: ScanSource::TpuPositive,
            x_dpi: 400,
            y_dpi: 960,
            width: 32,
            height: 8,
            ..ScanConfig::default()
        };
        assert!(cfg_tpu_960.effective_high_speed());
        let mut sess3 = drv.start_scan(&cfg_tpu_960).expect("TPU 960 dpi Y should work");
        assert!(sess3.exposure_summary().high_speed_table);
        while sess3.next_line().unwrap().is_some() {}
        drop(sess3);

        // 4. --fast validation rejects ineligible crops
        let bad_fast = ScanConfig {
            x_dpi: 400,
            y_dpi: 400,
            width: 64,
            height: 16,
            fast_mode: true,
            ..ScanConfig::default()
        };
        assert!(bad_fast.validate(true).is_err());

        // 5. Param block & service D4/D6 reads
        let pb = drv.read_param_block().expect("1E 53 param_block");
        assert_eq!(pb.len(), 42);
        let (d4_hdr, _d4_body) = drv.read_service_d4(false).expect("1E D4");
        assert_eq!(d4_hdr.len(), 10);
        let (d6_hdr, _p1, _p2) = drv.read_service_d6().expect("1E D6");
        assert_eq!(d6_hdr.len(), 6);
    }
}
