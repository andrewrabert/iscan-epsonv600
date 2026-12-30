//! Differential comparison engine for comparing an oracle `RunArtifact`
//! (from `libesintA1.so.2.0.1`) against a candidate Rust rewrite `RunArtifact`.

use std::collections::BTreeMap;
use std::fmt;

use crate::types::{HardwareSnapshot, RunArtifact};

/// Controls strictness of differential comparison.
#[derive(Debug, Clone)]
pub struct DiffPolicy {
    /// Maximum allowed per-sample absolute error (e.g. `0` for bit-exact, `1` for float rounding).
    pub max_sample_diff: u32,
    /// Require identical `1E 41`, `1E 42`, `1E 43`, `1E 31`, `1E 21`, `1E 22`, `1E 5A`, `1E 01` at main scan start.
    pub check_main_scan_regs: bool,
    /// Require identical SRAM table uploads (gamma, shading, TG, motor ramp).
    pub check_sram_tables: bool,
    /// Max allowed absolute u16 delta in motor ramp / shading / gamma SRAM tables (`0` = bit-exact).
    pub max_sram_u16_diff: u32,
    /// Require identical sequence of `(prefix, opcode)` wire commands (off by default for direct Rust rewrites).
    pub check_exact_trace_opcodes: bool,
}

impl DiffPolicy {
    /// Bit-for-bit strict comparison (ideal for a drop-in ESC/I rewrite).
    pub fn strict() -> Self {
        Self {
            max_sample_diff: 0,
            check_main_scan_regs: true,
            check_sram_tables: true,
            max_sram_u16_diff: 0,
            check_exact_trace_opcodes: true,
        }
    }

    /// Recommended policy for comparing a direct-to-USB Rust rewrite against the blob:
    /// requires exact image dimensions, pixel accuracy within `max_sample_diff`, matching
    /// main-scan ASIC registers, and matching SRAM tables, without forcing identical ESC/I housekeeping.
    pub fn direct_rewrite(max_sample_diff: u32) -> Self {
        Self {
            max_sample_diff,
            check_main_scan_regs: true,
            check_sram_tables: true,
            max_sram_u16_diff: max_sample_diff,
            check_exact_trace_opcodes: false,
        }
    }
}

#[derive(Debug, Clone)]
pub struct SampleMismatch {
    pub x: usize,
    pub y: usize,
    pub ch: usize,
    pub oracle: u16,
    pub candidate: u16,
}

#[derive(Debug, Clone)]
pub struct ImageDiffSummary {
    pub oracle_len: usize,
    pub candidate_len: usize,
    pub total_samples: usize,
    pub differing_samples: usize,
    pub max_abs_diff: u32,
    pub mean_abs_diff: f64,
    pub first_mismatches: Vec<SampleMismatch>,
}

#[derive(Debug, Clone)]
pub struct DiffReport {
    pub scenario_name: String,
    pub passed: bool,
    pub image_diff: ImageDiffSummary,
    pub hw_mismatches: Vec<String>,
    pub sram_mismatches: Vec<String>,
    pub trace_mismatches: Vec<String>,
}

impl fmt::Display for DiffReport {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(
            f,
            "[{}] scenario='{}' | img: {}B vs {}B, diff_samples={}/{}, max_diff={}, mae={:.4}",
            if self.passed { "PASS" } else { "FAIL" },
            self.scenario_name,
            self.image_diff.oracle_len,
            self.image_diff.candidate_len,
            self.image_diff.differing_samples,
            self.image_diff.total_samples,
            self.image_diff.max_abs_diff,
            self.image_diff.mean_abs_diff
        )?;
        for m in &self.image_diff.first_mismatches {
            writeln!(
                f,
                "  img mismatch @ (x={}, y={}, ch={}): oracle={} candidate={}",
                m.x, m.y, m.ch, m.oracle, m.candidate
            )?;
        }
        for s in &self.hw_mismatches {
            writeln!(f, "  hw mismatch: {}", s)?;
        }
        for s in &self.sram_mismatches {
            writeln!(f, "  sram mismatch: {}", s)?;
        }
        for s in &self.trace_mismatches {
            writeln!(f, "  trace mismatch: {}", s)?;
        }
        Ok(())
    }
}

pub fn compare_artifacts(
    oracle: &RunArtifact,
    candidate: &RunArtifact,
    policy: &DiffPolicy,
) -> DiffReport {
    let image_diff = diff_images(oracle, candidate);
    let mut hw_mismatches = Vec::new();
    let mut sram_mismatches = Vec::new();
    let mut trace_mismatches = Vec::new();

    if oracle.cancelled != candidate.cancelled {
        hw_mismatches.push(format!(
            "cancelled flag differs: oracle={} candidate={}",
            oracle.cancelled, candidate.cancelled
        ));
    }

    if !oracle.esci_replies.is_empty() && !candidate.esci_replies.is_empty() && oracle.esci_replies != candidate.esci_replies {
        let first = oracle
            .esci_replies
            .iter()
            .zip(candidate.esci_replies.iter())
            .position(|(a, b)| a != b)
            .unwrap_or_else(|| oracle.esci_replies.len().min(candidate.esci_replies.len()));
        hw_mismatches.push(format!(
            "esci_replies differ (oracle {}B, candidate {}B; first diff @ byte {}: oracle={:02X?} candidate={:02X?})",
            oracle.esci_replies.len(),
            candidate.esci_replies.len(),
            first,
            oracle.esci_replies.get(first..oracle.esci_replies.len().min(first + 8)),
            candidate.esci_replies.get(first..candidate.esci_replies.len().min(first + 8)),
        ));
    }

    if policy.check_main_scan_regs {
        diff_hw_snapshot(&oracle.main_scan_hw, &candidate.main_scan_hw, &mut hw_mismatches);
        if oracle.final_hw.cancel_sent_1e18 != candidate.final_hw.cancel_sent_1e18 {
            hw_mismatches.push(format!(
                "final cancel_sent_1e18: oracle={} candidate={}",
                oracle.final_hw.cancel_sent_1e18, candidate.final_hw.cancel_sent_1e18
            ));
        }
        if oracle.final_hw.tpu_home_offset_1e8a != candidate.final_hw.tpu_home_offset_1e8a {
            hw_mismatches.push(format!(
                "final tpu_home_offset_1e8a: oracle={:?} candidate={:?}",
                oracle.final_hw.tpu_home_offset_1e8a, candidate.final_hw.tpu_home_offset_1e8a
            ));
        }
    }

    if policy.check_sram_tables {
        diff_sram_tables(
            &oracle.main_scan_hw.sram_tables,
            &candidate.main_scan_hw.sram_tables,
            policy.max_sram_u16_diff,
            &mut sram_mismatches,
        );
    }

    if policy.check_exact_trace_opcodes {
        let o_ops: Vec<(u8, u8)> = oracle.trace.iter().map(|t| (t.prefix, t.opcode)).collect();
        let c_ops: Vec<(u8, u8)> = candidate.trace.iter().map(|t| (t.prefix, t.opcode)).collect();
        if o_ops != c_ops {
            let first = o_ops
                .iter()
                .zip(c_ops.iter())
                .position(|(a, b)| a != b)
                .unwrap_or_else(|| o_ops.len().min(c_ops.len()));
            trace_mismatches.push(format!(
                "opcode sequence differs (oracle {} cmds, candidate {} cmds; first diff at #{}: oracle={:?} candidate={:?})",
                o_ops.len(),
                c_ops.len(),
                first + 1,
                o_ops.get(first),
                c_ops.get(first)
            ));
        }
    }

    let img_ok = image_diff.oracle_len == image_diff.candidate_len
        && image_diff.max_abs_diff <= policy.max_sample_diff;
    let passed = img_ok
        && hw_mismatches.is_empty()
        && sram_mismatches.is_empty()
        && trace_mismatches.is_empty();

    DiffReport {
        scenario_name: oracle.scenario_name.clone(),
        passed,
        image_diff,
        hw_mismatches,
        sram_mismatches,
        trace_mismatches,
    }
}

fn diff_images(oracle: &RunArtifact, candidate: &RunArtifact) -> ImageDiffSummary {
    let min_len = oracle.image_bytes.len().min(candidate.image_bytes.len());
    let total_samples;
    let mut differing_samples = 0usize;
    let mut max_abs_diff = 0u32;
    let mut sum_abs_diff = 0u64;
    let mut first_mismatches = Vec::new();

    let w = oracle.width as usize;
    let chs = oracle.channels;

    match oracle.depth {
        16 => {
            let n = min_len / 2;
            total_samples = n;
            for i in 0..n {
                let ov = u16::from_le_bytes([oracle.image_bytes[2 * i], oracle.image_bytes[2 * i + 1]]);
                let cv = u16::from_le_bytes([candidate.image_bytes[2 * i], candidate.image_bytes[2 * i + 1]]);
                let d = ov.abs_diff(cv) as u32;
                if d > 0 {
                    differing_samples += 1;
                    sum_abs_diff += d as u64;
                    if d > max_abs_diff {
                        max_abs_diff = d;
                    }
                    if first_mismatches.len() < 10 {
                        let px = i / chs;
                        first_mismatches.push(SampleMismatch {
                            x: px % w.max(1),
                            y: px / w.max(1),
                            ch: i % chs,
                            oracle: ov,
                            candidate: cv,
                        });
                    }
                }
            }
        }
        8 | 1 | _ => {
            total_samples = min_len;
            for i in 0..min_len {
                let ov = oracle.image_bytes[i] as u16;
                let cv = candidate.image_bytes[i] as u16;
                let d = ov.abs_diff(cv) as u32;
                if d > 0 {
                    differing_samples += 1;
                    sum_abs_diff += d as u64;
                    if d > max_abs_diff {
                        max_abs_diff = d;
                    }
                    if first_mismatches.len() < 10 {
                        let bpl = oracle.bytes_per_line.max(1);
                        first_mismatches.push(SampleMismatch {
                            x: (i % bpl) / chs.max(1),
                            y: i / bpl,
                            ch: (i % bpl) % chs.max(1),
                            oracle: ov,
                            candidate: cv,
                        });
                    }
                }
            }
        }
    }

    let mean_abs_diff = if total_samples > 0 {
        sum_abs_diff as f64 / total_samples as f64
    } else {
        0.0
    };

    ImageDiffSummary {
        oracle_len: oracle.image_bytes.len(),
        candidate_len: candidate.image_bytes.len(),
        total_samples,
        differing_samples,
        max_abs_diff,
        mean_abs_diff,
        first_mismatches,
    }
}

fn diff_hw_snapshot(o: &HardwareSnapshot, c: &HardwareSnapshot, out: &mut Vec<String>) {
    macro_rules! cmp_field {
        ($field:ident, $label:expr) => {
            if o.$field != c.$field {
                out.push(format!("{}: oracle={:02X?} candidate={:02X?}", $label, o.$field, c.$field));
            }
        };
    }
    cmp_field!(firmware_uploaded, "firmware_uploaded");
    cmp_field!(firmware_checksum_ok, "firmware_checksum_ok");
    cmp_field!(firmware_started, "firmware_started");
    cmp_field!(ccd_mode_1e11, "1E 11 ccd_mode");
    cmp_field!(afe_1e31, "1E 31 AFE");
    cmp_field!(ccd_time_1e21, "1E 21 ccd_time");
    cmp_field!(lamp_pwm_1e22, "1E 22 lamp_pwm");
    cmp_field!(motor_sel_1e25, "1E 25 motor_sel");
    cmp_field!(scan_cfg_1e41, "1E 41 scan_cfg");
    cmp_field!(shading_pedestals_1e42, "1E 42 shading_pedestals");
    cmp_field!(shading_targets_1e43, "1E 43 shading_targets");
    cmp_field!(exposure_scale_1e5a, "1E 5A exposure_scale");
    cmp_field!(motor_ctrl_1e01, "1E 01 motor_ctrl");
    cmp_field!(scan_start_opcode, "scan_start_opcode");
}

fn diff_sram_tables(
    o_tables: &[((u8, u32), Vec<u8>)],
    c_tables: &[((u8, u32), Vec<u8>)],
    max_u16_diff: u32,
    out: &mut Vec<String>,
) {
    let om: BTreeMap<(u8, u32), &Vec<u8>> = o_tables.iter().map(|(k, v)| (*k, v)).collect();
    let cm: BTreeMap<(u8, u32), &Vec<u8>> = c_tables.iter().map(|(k, v)| (*k, v)).collect();

    for (&k, ov) in &om {
        match cm.get(&k) {
            None => out.push(format!(
                "missing SRAM table (type=0x{:02X}, addr=0x{:08X}, oracle len={})",
                k.0,
                k.1,
                ov.len()
            )),
            Some(cv) => {
                if ov.len() != cv.len() {
                    out.push(format!(
                        "SRAM (type=0x{:02X}, addr=0x{:08X}) len differs: oracle={} candidate={}",
                        k.0,
                        k.1,
                        ov.len(),
                        cv.len()
                    ));
                } else if ov != cv {
                    // Check u16 tolerance for numeric LUTs (types 0x02, 0x05, 0x06)
                    let mut max_d = 0u32;
                    let mut diffs = 0usize;
                    if matches!(k.0, 0x02 | 0x05 | 0x06) && ov.len() % 2 == 0 {
                        for i in 0..ov.len() / 2 {
                            let a = u16::from_le_bytes([ov[2 * i], ov[2 * i + 1]]);
                            let b = u16::from_le_bytes([cv[2 * i], cv[2 * i + 1]]);
                            let d = a.abs_diff(b) as u32;
                            if d > 0 {
                                diffs += 1;
                                max_d = max_d.max(d);
                            }
                        }
                    } else {
                        for i in 0..ov.len() {
                            let d = ov[i].abs_diff(cv[i]) as u32;
                            if d > 0 {
                                diffs += 1;
                                max_d = max_d.max(d);
                            }
                        }
                    }
                    if max_d > max_u16_diff {
                        out.push(format!(
                            "SRAM (type=0x{:02X}, addr=0x{:08X}, {}B): {} differing entries, max_diff={}",
                            k.0,
                            k.1,
                            ov.len(),
                            diffs,
                            max_d
                        ));
                    }
                }
            }
        }
    }
    for (&k, cv) in &cm {
        if !om.contains_key(&k) {
            out.push(format!(
                "extra SRAM table in candidate (type=0x{:02X}, addr=0x{:08X}, len={})",
                k.0,
                k.1,
                cv.len()
            ));
        }
    }
}
