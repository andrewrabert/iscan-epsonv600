//! Execution runners (in-process & subprocess-isolated) plus compact binary
//! codec for passing `RunArtifact` across process boundaries.

use std::io::{Read, Write};
use std::path::Path;
use std::process::{Command, Stdio};

use crate::blob::BlobDriver;
use crate::diff::{compare_artifacts, DiffPolicy, DiffReport};
use crate::esci::run_esci_scenario;
use crate::types::{
    ColorMode, DirectDriver, HardwareSnapshot, RunArtifact, ScanScenario, ScanSource, SceneKind,
    TraceEvent,
};
use crate::virtual_v600::VirtualV600;

/// Run a direct-to-USB Rust rewrite in-process against a fresh `VirtualV600`.
pub fn run_direct_scenario(
    driver: &mut dyn DirectDriver,
    scenario: &ScanScenario,
) -> Result<RunArtifact, String> {
    let mut vdev = VirtualV600::from_scenario(scenario);
    let out = driver.run_scenario(&mut vdev, scenario)?;
    let final_hw = vdev.snapshot();
    let main_scan_hw = vdev
        .main_scan_snapshot
        .clone()
        .unwrap_or_else(|| final_hw.clone());

    Ok(RunArtifact {
        driver_label: driver.name().to_string(),
        scenario_name: scenario.name.clone(),
        width: scenario.width,
        height: scenario.height,
        channels: scenario.color_mode.channels(),
        depth: scenario.depth,
        bytes_per_line: scenario.expected_bytes_per_line(),
        image_bytes: out.image_bytes,
        esci_replies: Vec::new(),
        cancelled: out.cancelled,
        main_scan_hw,
        final_hw,
        trace: vdev.trace,
    })
}

/// Run a `.so` (`libesintA1.so.2.0.1` or candidate C-ABI `.so`) in-process.
/// Note: prefer `run_so_isolated` when executing multiple scenarios against the
/// same `.so` because `libesintA1.so` retains mutable global `.bss` state.
pub fn run_so_in_process(
    so_path: &Path,
    fw_dir: &Path,
    label: &str,
    scenario: &ScanScenario,
) -> Result<RunArtifact, String> {
    let mut drv = BlobDriver::load(so_path, fw_dir, label)?;
    run_esci_scenario(&mut drv, scenario)
}

/// Run a `.so` in a fresh child process (`v600-harness --so-worker ...`) so every
/// scenario starts with a 100% pristine `.bss` segment and zero cross-test leakage.
pub fn run_so_isolated(
    harness_exe: &Path,
    so_path: &Path,
    fw_dir: &Path,
    label: &str,
    scenario_name: &str,
) -> Result<RunArtifact, String> {
    let mut child = Command::new(harness_exe)
        .arg("--so-worker")
        .arg(so_path)
        .arg(fw_dir)
        .arg(label)
        .arg(scenario_name)
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| format!("failed to spawn worker {}: {}", harness_exe.display(), e))?;

    let mut stdout_bytes = Vec::new();
    child
        .stdout
        .take()
        .unwrap()
        .read_to_end(&mut stdout_bytes)
        .map_err(|e| format!("failed reading worker stdout: {}", e))?;

    let mut stderr_bytes = Vec::new();
    child
        .stderr
        .take()
        .unwrap()
        .read_to_end(&mut stderr_bytes)
        .map_err(|e| format!("failed reading worker stderr: {}", e))?;

    let status = child
        .wait()
        .map_err(|e| format!("failed waiting for worker: {}", e))?;

    if !status.success() {
        let stderr = String::from_utf8_lossy(&stderr_bytes);
        return Err(format!(
            "worker failed for '{}' ({}): {}",
            scenario_name,
            status,
            stderr.trim()
        ));
    }

    decode_artifact(&stdout_bytes)
}

/// Run an arbitrary `ScanScenario` (matrix or fuzzed) in a fresh child process
/// (`v600-harness --so-worker-stdin ...`) by serializing the scenario to stdin.
pub fn run_so_isolated_scenario(
    harness_exe: &Path,
    so_path: &Path,
    fw_dir: &Path,
    label: &str,
    scenario: &ScanScenario,
) -> Result<RunArtifact, String> {
    let encoded_scen = encode_scenario(scenario);
    let mut child = Command::new(harness_exe)
        .arg("--so-worker-stdin")
        .arg(so_path)
        .arg(fw_dir)
        .arg(label)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| format!("failed to spawn worker {}: {}", harness_exe.display(), e))?;

    {
        let mut stdin = child.stdin.take().unwrap();
        stdin
            .write_all(&encoded_scen)
            .map_err(|e| format!("failed writing scenario to worker stdin: {}", e))?;
    }

    let mut stdout_bytes = Vec::new();
    child
        .stdout
        .take()
        .unwrap()
        .read_to_end(&mut stdout_bytes)
        .map_err(|e| format!("failed reading worker stdout: {}", e))?;

    let mut stderr_bytes = Vec::new();
    child
        .stderr
        .take()
        .unwrap()
        .read_to_end(&mut stderr_bytes)
        .map_err(|e| format!("failed reading worker stderr: {}", e))?;

    let status = child
        .wait()
        .map_err(|e| format!("failed waiting for worker: {}", e))?;

    if !status.success() {
        let stderr = String::from_utf8_lossy(&stderr_bytes);
        return Err(format!(
            "worker failed for '{}' ({}): {}",
            scenario.name,
            status,
            stderr.trim()
        ));
    }

    decode_artifact(&stdout_bytes)
}

/// Convenience helper: run an arbitrary `ScanScenario` on both isolated oracle blob and candidate `.so`.
pub fn diff_so_scenario_against_blob(
    harness_exe: &Path,
    oracle_so: &Path,
    candidate_so: &Path,
    fw_dir: &Path,
    scenario: &ScanScenario,
    policy: &DiffPolicy,
) -> Result<DiffReport, String> {
    let oracle_art = run_so_isolated_scenario(harness_exe, oracle_so, fw_dir, "oracle:libesintA1", scenario)?;
    let cand_art = run_so_isolated_scenario(harness_exe, candidate_so, fw_dir, "candidate:so", scenario)?;
    Ok(compare_artifacts(&oracle_art, &cand_art, policy))
}

/// Convenience helper: run `scenario` on both the isolated oracle blob and a
/// direct-to-USB Rust rewrite, returning a full `DiffReport`.
pub fn diff_direct_against_blob(
    harness_exe: &Path,
    oracle_so: &Path,
    fw_dir: &Path,
    candidate: &mut dyn DirectDriver,
    scenario: &ScanScenario,
    policy: &DiffPolicy,
) -> Result<DiffReport, String> {
    let oracle_art = run_so_isolated(harness_exe, oracle_so, fw_dir, "oracle:libesintA1", &scenario.name)?;
    let cand_art = run_direct_scenario(candidate, scenario)?;
    Ok(compare_artifacts(&oracle_art, &cand_art, policy))
}

/// Convenience helper: run `scenario` on both the isolated oracle blob and a
/// candidate `.so` rewrite (both in isolated subprocesses).
pub fn diff_so_against_blob(
    harness_exe: &Path,
    oracle_so: &Path,
    candidate_so: &Path,
    fw_dir: &Path,
    scenario_name: &str,
    policy: &DiffPolicy,
) -> Result<DiffReport, String> {
    let oracle_art = run_so_isolated(harness_exe, oracle_so, fw_dir, "oracle:libesintA1", scenario_name)?;
    let cand_art = run_so_isolated(harness_exe, candidate_so, fw_dir, "candidate:so", scenario_name)?;
    Ok(compare_artifacts(&oracle_art, &cand_art, policy))
}

// ============================================================================
// Compact zero-dependency binary codec for `RunArtifact`
// ============================================================================

const MAGIC: &[u8; 4] = b"V6AR";

struct BinWriter(Vec<u8>);
impl BinWriter {
    fn new() -> Self {
        Self(Vec::new())
    }
    fn u8(&mut self, v: u8) {
        self.0.push(v);
    }
    fn bool(&mut self, v: bool) {
        self.u8(u8::from(v));
    }
    fn u32(&mut self, v: u32) {
        self.0.extend_from_slice(&v.to_le_bytes());
    }
    fn u64(&mut self, v: u64) {
        self.0.extend_from_slice(&v.to_le_bytes());
    }
    fn bytes(&mut self, b: &[u8]) {
        self.u32(b.len() as u32);
        self.0.extend_from_slice(b);
    }
    fn str(&mut self, s: &str) {
        self.bytes(s.as_bytes());
    }
    fn opt_fixed<const N: usize>(&mut self, opt: &Option<[u8; N]>) {
        match opt {
            None => self.u8(0),
            Some(arr) => {
                self.u8(1);
                self.0.extend_from_slice(arr);
            }
        }
    }
    fn hw(&mut self, h: &HardwareSnapshot) {
        self.bool(h.firmware_uploaded);
        self.u64(h.firmware_len as u64);
        self.bool(h.firmware_checksum_ok);
        self.bool(h.firmware_started);
        self.bool(h.rtc_set);
        self.opt_fixed(&h.ccd_mode_1e11.map(|x| [x]));
        self.opt_fixed(&h.afe_1e31);
        self.opt_fixed(&h.ccd_time_1e21);
        self.opt_fixed(&h.lamp_pwm_1e22);
        self.opt_fixed(&h.lamp_cmd_1ea2.map(|x| [x]));
        self.opt_fixed(&h.motor_sel_1e25.map(|x| [x]));
        self.opt_fixed(&h.scan_cfg_1e41);
        self.opt_fixed(&h.shading_pedestals_1e42);
        self.opt_fixed(&h.shading_targets_1e43);
        self.opt_fixed(&h.exposure_scale_1e5a);
        self.opt_fixed(&h.motor_ctrl_1e01);
        self.opt_fixed(&h.tpu_home_offset_1e8a.map(|x| x.to_le_bytes()));
        self.bool(h.cancel_sent_1e18);
        self.opt_fixed(&h.scan_start_opcode.map(|x| [x]));
        self.u32(h.sram_tables.len() as u32);
        for ((t, addr), data) in &h.sram_tables {
            self.u8(*t);
            self.u32(*addr);
            self.bytes(data);
        }
    }
}

struct BinReader<'a> {
    buf: &'a [u8],
    pos: usize,
}
impl<'a> BinReader<'a> {
    fn new(buf: &'a [u8]) -> Self {
        Self { buf, pos: 0 }
    }
    fn take(&mut self, n: usize) -> Result<&'a [u8], String> {
        if self.pos + n > self.buf.len() {
            return Err(format!("truncated artifact at offset {} (need {})", self.pos, n));
        }
        let s = &self.buf[self.pos..self.pos + n];
        self.pos += n;
        Ok(s)
    }
    fn u8(&mut self) -> Result<u8, String> {
        Ok(self.take(1)?[0])
    }
    fn bool(&mut self) -> Result<bool, String> {
        Ok(self.u8()? != 0)
    }
    fn u32(&mut self) -> Result<u32, String> {
        Ok(u32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }
    fn u64(&mut self) -> Result<u64, String> {
        Ok(u64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }
    fn bytes(&mut self) -> Result<Vec<u8>, String> {
        let n = self.u32()? as usize;
        Ok(self.take(n)?.to_vec())
    }
    fn str(&mut self) -> Result<String, String> {
        let b = self.bytes()?;
        String::from_utf8(b).map_err(|e| format!("invalid utf8 in artifact: {}", e))
    }
    fn opt_fixed<const N: usize>(&mut self) -> Result<Option<[u8; N]>, String> {
        if self.u8()? == 0 {
            Ok(None)
        } else {
            let mut arr = [0u8; N];
            arr.copy_from_slice(self.take(N)?);
            Ok(Some(arr))
        }
    }
    fn hw(&mut self) -> Result<HardwareSnapshot, String> {
        let firmware_uploaded = self.bool()?;
        let firmware_len = self.u64()? as usize;
        let firmware_checksum_ok = self.bool()?;
        let firmware_started = self.bool()?;
        let rtc_set = self.bool()?;
        let ccd_mode_1e11 = self.opt_fixed::<1>()?.map(|a| a[0]);
        let afe_1e31 = self.opt_fixed::<12>()?;
        let ccd_time_1e21 = self.opt_fixed::<26>()?;
        let lamp_pwm_1e22 = self.opt_fixed::<12>()?;
        let lamp_cmd_1ea2 = self.opt_fixed::<1>()?.map(|a| a[0]);
        let motor_sel_1e25 = self.opt_fixed::<1>()?.map(|a| a[0]);
        let scan_cfg_1e41 = self.opt_fixed::<22>()?;
        let shading_pedestals_1e42 = self.opt_fixed::<24>()?;
        let shading_targets_1e43 = self.opt_fixed::<18>()?;
        let exposure_scale_1e5a = self.opt_fixed::<4>()?;
        let motor_ctrl_1e01 = self.opt_fixed::<12>()?;
        let tpu_home_offset_1e8a = self.opt_fixed::<2>()?.map(u16::from_le_bytes);
        let cancel_sent_1e18 = self.bool()?;
        let scan_start_opcode = self.opt_fixed::<1>()?.map(|a| a[0]);
        let n_sram = self.u32()? as usize;
        let mut sram_tables = Vec::with_capacity(n_sram);
        for _ in 0..n_sram {
            let t = self.u8()?;
            let addr = self.u32()?;
            let data = self.bytes()?;
            sram_tables.push(((t, addr), data));
        }
        Ok(HardwareSnapshot {
            firmware_uploaded,
            firmware_len,
            firmware_checksum_ok,
            firmware_started,
            rtc_set,
            ccd_mode_1e11,
            afe_1e31,
            ccd_time_1e21,
            lamp_pwm_1e22,
            lamp_cmd_1ea2,
            motor_sel_1e25,
            scan_cfg_1e41,
            shading_pedestals_1e42,
            shading_targets_1e43,
            exposure_scale_1e5a,
            motor_ctrl_1e01,
            tpu_home_offset_1e8a,
            cancel_sent_1e18,
            scan_start_opcode,
            sram_tables,
        })
    }
}

pub fn encode_artifact(a: &RunArtifact) -> Vec<u8> {
    let mut w = BinWriter::new();
    w.0.extend_from_slice(MAGIC);
    w.str(&a.driver_label);
    w.str(&a.scenario_name);
    w.u32(a.width);
    w.u32(a.height);
    w.u32(a.channels as u32);
    w.u8(a.depth);
    w.u32(a.bytes_per_line as u32);
    w.bytes(&a.image_bytes);
    w.bytes(&a.esci_replies);
    w.bool(a.cancelled);
    w.hw(&a.main_scan_hw);
    w.hw(&a.final_hw);
    w.u32(a.trace.len() as u32);
    for t in &a.trace {
        w.u32(t.seq as u32);
        w.u8(t.prefix);
        w.u8(t.opcode);
        w.bytes(&t.payload_out);
        w.u32(t.response_in_len as u32);
        w.str(&t.note);
    }
    w.0
}

pub fn decode_artifact(data: &[u8]) -> Result<RunArtifact, String> {
    let mut r = BinReader::new(data);
    let magic = r.take(4)?;
    if magic != MAGIC {
        return Err(format!("bad artifact magic: {:?}", magic));
    }
    let driver_label = r.str()?;
    let scenario_name = r.str()?;
    let width = r.u32()?;
    let height = r.u32()?;
    let channels = r.u32()? as usize;
    let depth = r.u8()?;
    let bytes_per_line = r.u32()? as usize;
    let image_bytes = r.bytes()?;
    let esci_replies = r.bytes()?;
    let cancelled = r.bool()?;
    let main_scan_hw = r.hw()?;
    let final_hw = r.hw()?;
    let n_trace = r.u32()? as usize;
    let mut trace = Vec::with_capacity(n_trace);
    for _ in 0..n_trace {
        let seq = r.u32()? as usize;
        let prefix = r.u8()?;
        let opcode = r.u8()?;
        let payload_out = r.bytes()?;
        let response_in_len = r.u32()? as usize;
        let note = r.str()?;
        trace.push(TraceEvent {
            seq,
            prefix,
            opcode,
            payload_out,
            response_in_len,
            note,
        });
    }
    Ok(RunArtifact {
        driver_label,
        scenario_name,
        width,
        height,
        channels,
        depth,
        bytes_per_line,
        image_bytes,
        esci_replies,
        cancelled,
        main_scan_hw,
        final_hw,
        trace,
    })
}

const SCEN_MAGIC: &[u8; 4] = b"V6SC";

fn write_scenario(w: &mut BinWriter, s: &ScanScenario) {
    w.str(&s.name);
    w.bool(s.cold_boot);
    w.bool(s.tpu_attached);
    w.u8(match s.source {
        ScanSource::Flatbed => 0,
        ScanSource::TpuPositive => 1,
        ScanSource::TpuNegative => 2,
        ScanSource::TpuArea2Positive => 3,
        ScanSource::TpuIr => 4,
    });
    w.u32(s.x_dpi);
    w.u32(s.y_dpi);
    w.u32(s.x_offset);
    w.u32(s.y_offset);
    w.u32(s.width);
    w.u32(s.height);
    w.u8(match s.color_mode {
        ColorMode::Rgb => 0,
        ColorMode::RgbLineSeq => 1,
        ColorMode::Gray => 2,
        ColorMode::DropoutR => 3,
        ColorMode::DropoutG => 4,
        ColorMode::DropoutB => 5,
    });
    w.u8(s.depth);
    w.u8(s.gamma_mode);
    match &s.user_gamma_lut {
        None => w.u8(0),
        Some(lut) => {
            w.u8(1);
            w.0.extend_from_slice(lut);
        }
    }
    match &s.per_channel_gamma {
        None => w.u8(0),
        Some(luts) => {
            w.u8(1);
            for l in luts {
                w.0.extend_from_slice(l);
            }
        }
    }
    w.u8(s.threshold);
    w.u8(s.scan_speed_mode);
    w.bool(s.disable_shading);
    match s.cancel_after_blocks {
        None => w.u8(0),
        Some(n) => {
            w.u8(1);
            w.u32(n as u32);
        }
    }
    w.u8(match s.scene {
        SceneKind::ColorBarsAndGrid => 0,
        SceneKind::WithDefects => 1,
        SceneKind::FlatMidGray => 2,
    });
    w.u8(s.block_lines);
    w.u32(s.warmup_polls as u32);
    w.bool(s.warmup_on_lamp_a2);
    w.bool(s.use_legacy_esci);
    w.u32(s.lamp_scale_pct as u32);
    w.bool(s.eeprom_fbf_valid);
    w.u32(s.eeprom_fbf_x_off as u32);
    w.u32(s.color_spacing_val);
    w.u32(s.max_usb_read_chunk as u32);
    w.bool(s.exercise_error_paths);
    w.bool(s.exercise_service_commands);
    match s.exercise_factory_strip {
        None => w.u8(0),
        Some(c) => {
            w.u8(1);
            w.u8(c);
        }
    }
    w.bool(s.init_param_speed1);
    match &s.follow_up {
        None => w.u8(0),
        Some(next) => {
            w.u8(1);
            write_scenario(w, next);
        }
    }
}

fn read_scenario(r: &mut BinReader<'_>) -> Result<ScanScenario, String> {
    let name = r.str()?;
    let cold_boot = r.bool()?;
    let tpu_attached = r.bool()?;
    let source = match r.u8()? {
        0 => ScanSource::Flatbed,
        1 => ScanSource::TpuPositive,
        2 => ScanSource::TpuNegative,
        3 => ScanSource::TpuArea2Positive,
        4 => ScanSource::TpuIr,
        v => return Err(format!("invalid source tag {}", v)),
    };
    let x_dpi = r.u32()?;
    let y_dpi = r.u32()?;
    let x_offset = r.u32()?;
    let y_offset = r.u32()?;
    let width = r.u32()?;
    let height = r.u32()?;
    let color_mode = match r.u8()? {
        0 => ColorMode::Rgb,
        1 => ColorMode::RgbLineSeq,
        2 => ColorMode::Gray,
        3 => ColorMode::DropoutR,
        4 => ColorMode::DropoutG,
        5 => ColorMode::DropoutB,
        v => return Err(format!("invalid color_mode tag {}", v)),
    };
    let depth = r.u8()?;
    let gamma_mode = r.u8()?;
    let user_gamma_lut = if r.u8()? == 0 {
        None
    } else {
        let mut lut = [0u8; 256];
        lut.copy_from_slice(r.take(256)?);
        Some(lut)
    };
    let per_channel_gamma = if r.u8()? == 0 {
        None
    } else {
        let mut luts = [[0u8; 256]; 3];
        for l in &mut luts {
            l.copy_from_slice(r.take(256)?);
        }
        Some(luts)
    };
    let threshold = r.u8()?;
    let scan_speed_mode = r.u8()?;
    let disable_shading = r.bool()?;
    let cancel_after_blocks = if r.u8()? == 0 {
        None
    } else {
        Some(r.u32()? as usize)
    };
    let scene = match r.u8()? {
        0 => SceneKind::ColorBarsAndGrid,
        1 => SceneKind::WithDefects,
        2 => SceneKind::FlatMidGray,
        v => return Err(format!("invalid scene tag {}", v)),
    };
    let block_lines = r.u8()?;
    let warmup_polls = r.u32()? as usize;
    let warmup_on_lamp_a2 = r.bool()?;
    let use_legacy_esci = r.bool()?;
    let lamp_scale_pct = r.u32()? as u16;
    let eeprom_fbf_valid = r.bool()?;
    let eeprom_fbf_x_off = r.u32()? as u16;
    let color_spacing_val = r.u32()?;
    let max_usb_read_chunk = r.u32()? as usize;
    let exercise_error_paths = r.bool()?;
    let exercise_service_commands = r.bool()?;
    let exercise_factory_strip = if r.u8()? == 0 {
        None
    } else {
        Some(r.u8()?)
    };
    let init_param_speed1 = r.bool()?;
    let follow_up = if r.u8()? == 0 {
        None
    } else {
        Some(Box::new(read_scenario(r)?))
    };
    Ok(ScanScenario {
        name,
        cold_boot,
        tpu_attached,
        source,
        x_dpi,
        y_dpi,
        x_offset,
        y_offset,
        width,
        height,
        color_mode,
        depth,
        gamma_mode,
        user_gamma_lut,
        per_channel_gamma,
        threshold,
        scan_speed_mode,
        disable_shading,
        cancel_after_blocks,
        scene,
        block_lines,
        warmup_polls,
        warmup_on_lamp_a2,
        use_legacy_esci,
        lamp_scale_pct,
        eeprom_fbf_valid,
        eeprom_fbf_x_off,
        color_spacing_val,
        max_usb_read_chunk,
        exercise_error_paths,
        exercise_service_commands,
        exercise_factory_strip,
        init_param_speed1,
        follow_up,
    })
}

pub fn encode_scenario(s: &ScanScenario) -> Vec<u8> {
    let mut w = BinWriter::new();
    w.0.extend_from_slice(SCEN_MAGIC);
    write_scenario(&mut w, s);
    w.0
}

pub fn decode_scenario(data: &[u8]) -> Result<ScanScenario, String> {
    let mut r = BinReader::new(data);
    let magic = r.take(4)?;
    if magic != SCEN_MAGIC {
        return Err(format!("bad scenario magic: {:?}", magic));
    }
    read_scenario(&mut r)
}
