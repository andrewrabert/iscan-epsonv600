//! CLI frontend for the Epson V600 isolated differential test harness.
//!
//! Usage:
//!   v600-harness list
//!   v600-harness run-blob <scenario|all> [--blob PATH] [--fw-dir DIR]
//!   v600-harness dump-trace <scenario> [--blob PATH] [--fw-dir DIR]
//!   v600-harness diff-so <candidate.so> <scenario|all> [--strict] [--max-diff N] [--blob PATH] [--fw-dir DIR]
//!   v600-harness record-golden <out-dir> <scenario|all> [--blob PATH] [--fw-dir DIR]
//!   v600-harness --so-worker <so_path> <fw_dir> <label> <scenario>   (internal isolated subprocess mode)

use std::env;
use std::fs;
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

use v600_harness::diff::{DiffPolicy, DiffReport};
use v600_harness::runner::{
    decode_scenario, diff_so_scenario_against_blob, encode_artifact, run_so_in_process,
    run_so_isolated_scenario,
};
use v600_harness::scenarios::{builtin_scenarios, find_scenario, fuzz_scenarios, matrix_scenarios};
use v600_harness::types::ScanScenario;

fn default_blobs_dir() -> PathBuf {
    let manifest_blobs = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../blobs");
    if manifest_blobs.exists() {
        manifest_blobs
    } else {
        PathBuf::from("re/blobs")
    }
}

fn default_blob_path() -> PathBuf {
    default_blobs_dir().join("libesintA1.so.2.0.1")
}

fn default_jobs() -> usize {
    std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(4)
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().collect();
    if args.len() < 2 {
        print_usage();
        return ExitCode::FAILURE;
    }

    match args[1].as_str() {
        "--so-worker" => {
            if args.len() < 6 {
                eprintln!("--so-worker requires <so_path> <fw_dir> <label> <scenario>");
                return ExitCode::FAILURE;
            }
            let so_path = Path::new(&args[2]);
            let fw_dir = Path::new(&args[3]);
            let label = &args[4];
            let scen_name = &args[5];
            let Some(scen) = find_scenario(scen_name) else {
                eprintln!("unknown scenario '{}'", scen_name);
                return ExitCode::FAILURE;
            };
            run_worker(so_path, fw_dir, label, &scen)
        }
        "--so-worker-stdin" => {
            if args.len() < 5 {
                eprintln!("--so-worker-stdin requires <so_path> <fw_dir> <label>");
                return ExitCode::FAILURE;
            }
            let so_path = Path::new(&args[2]);
            let fw_dir = Path::new(&args[3]);
            let label = &args[4];
            let mut buf = Vec::new();
            if let Err(e) = std::io::stdin().read_to_end(&mut buf) {
                eprintln!("stdin read error: {}", e);
                return ExitCode::FAILURE;
            }
            let scen = match decode_scenario(&buf) {
                Ok(s) => s,
                Err(e) => {
                    eprintln!("scenario decode error: {}", e);
                    return ExitCode::FAILURE;
                }
            };
            run_worker(so_path, fw_dir, label, &scen)
        }
        "list" => {
            let show_matrix = args.get(2).map(|s| s.as_str()) == Some("matrix");
            let list = if show_matrix {
                matrix_scenarios()
            } else {
                builtin_scenarios()
            };
            for s in list {
                println!(
                    "{:<34} {:?} {}x{}dpi {}x{} {:?} {}bpp blk={} speed={}",
                    s.name, s.source, s.x_dpi, s.y_dpi, s.width, s.height, s.color_mode, s.depth, s.block_lines, s.scan_speed_mode
                );
            }
            ExitCode::SUCCESS
        }
        "run-blob" => cmd_run_blob(&args[2..]),
        "dump-trace" => cmd_dump_trace(&args[2..]),
        "diff-so" => cmd_diff_so(&args[2..]),
        "fuzz" => cmd_fuzz(&args[2..]),
        "record-golden" => cmd_record_golden(&args[2..]),
        _ => {
            print_usage();
            ExitCode::FAILURE
        }
    }
}

fn run_worker(so_path: &Path, fw_dir: &Path, label: &str, scen: &ScanScenario) -> ExitCode {
    match run_so_in_process(so_path, fw_dir, label, scen) {
        Ok(art) => {
            let encoded = encode_artifact(&art);
            let mut out = std::io::stdout().lock();
            if let Err(e) = out.write_all(&encoded) {
                eprintln!("stdout write error: {}", e);
                return ExitCode::FAILURE;
            }
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("{}", e);
            ExitCode::FAILURE
        }
    }
}

fn print_usage() {
    eprintln!(
        "Epson Perfection V600 (GT-X820) Isolated Differential Test Harness\n\
         \n\
         Commands:\n\
           list [matrix]                                          List built-in or matrix scan scenarios\n\
           run-blob <scenario|all|matrix|full> [--jobs N]         Run oracle libesintA1.so against VirtualV600\n\
           dump-trace <scenario> [--blob P] [--fw-dir D]          Print decoded USB wire trace & HW registers\n\
           diff-so <cand.so> <scenario|all|matrix|full> [--strict] [--max-diff N] [--jobs N]\n\
                                                                  Differentially compare candidate .so vs oracle blob\n\
           fuzz <cand.so> [--count N] [--seed S] [--jobs N] [--strict] [--max-diff N]\n\
                                                                  Run deterministic seeded fuzzing vs oracle blob\n\
           record-golden <dir> <scenario|all|matrix>              Save golden artifacts (.v6ar + .ppm/.pgm)"
    );
}

struct CliOpts {
    blob: PathBuf,
    fw_dir: PathBuf,
    strict: bool,
    max_diff: u32,
    jobs: usize,
    count: usize,
    seed: u64,
    pos: Vec<String>,
}

fn parse_opts(args: &[String]) -> CliOpts {
    let mut opts = CliOpts {
        blob: default_blob_path(),
        fw_dir: default_blobs_dir(),
        strict: false,
        max_diff: 0,
        jobs: default_jobs(),
        count: 100,
        seed: 0xC0FF_EE42,
        pos: Vec::new(),
    };
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--blob" if i + 1 < args.len() => {
                opts.blob = PathBuf::from(&args[i + 1]);
                i += 2;
            }
            "--fw-dir" if i + 1 < args.len() => {
                opts.fw_dir = PathBuf::from(&args[i + 1]);
                i += 2;
            }
            "--strict" => {
                opts.strict = true;
                i += 1;
            }
            "--max-diff" if i + 1 < args.len() => {
                opts.max_diff = args[i + 1].parse().unwrap_or(0);
                i += 2;
            }
            "--jobs" | "-j" if i + 1 < args.len() => {
                opts.jobs = args[i + 1].parse().unwrap_or(opts.jobs).max(1);
                i += 2;
            }
            "--count" | "-n" if i + 1 < args.len() => {
                opts.count = args[i + 1].parse().unwrap_or(opts.count);
                i += 2;
            }
            "--seed" if i + 1 < args.len() => {
                let raw = args[i + 1].as_str();
                opts.seed = if let Some(hex) = raw.strip_prefix("0x").or_else(|| raw.strip_prefix("0X")) {
                    u64::from_str_radix(hex, 16).unwrap_or(opts.seed)
                } else {
                    raw.parse().unwrap_or(opts.seed)
                };
                i += 2;
            }
            other => {
                opts.pos.push(other.to_string());
                i += 1;
            }
        }
    }
    opts
}

fn select_scenarios(selector: &str) -> Result<Vec<ScanScenario>, String> {
    match selector {
        "all" => Ok(builtin_scenarios()),
        "matrix" => Ok(matrix_scenarios()),
        "full" => {
            let mut v = builtin_scenarios();
            v.extend(matrix_scenarios());
            Ok(v)
        }
        other => match find_scenario(other) {
            Some(s) => Ok(vec![s]),
            None => Err(format!("unknown scenario '{}' (try 'list' or 'list matrix')", other)),
        },
    }
}

fn run_parallel_diff(
    exe: &Path,
    blob: &Path,
    cand_so: &Path,
    fw_dir: &Path,
    scenarios: &[ScanScenario],
    policy: &DiffPolicy,
    jobs: usize,
) -> (usize, usize) {
    let next_idx = AtomicUsize::new(0);
    let results: Mutex<Vec<(usize, Result<DiffReport, String>)>> =
        Mutex::new(Vec::with_capacity(scenarios.len()));

    let worker_count = jobs.min(scenarios.len().max(1));
    std::thread::scope(|scope| {
        for _ in 0..worker_count {
            scope.spawn(|| loop {
                let idx = next_idx.fetch_add(1, Ordering::Relaxed);
                if idx >= scenarios.len() {
                    break;
                }
                let res = diff_so_scenario_against_blob(
                    exe,
                    blob,
                    cand_so,
                    fw_dir,
                    &scenarios[idx],
                    policy,
                );
                results.lock().unwrap().push((idx, res));
            });
        }
    });

    let mut ordered = results.into_inner().unwrap();
    ordered.sort_by_key(|(idx, _)| *idx);

    let mut passed = 0usize;
    let mut failed = 0usize;
    for (idx, res) in ordered {
        match res {
            Ok(report) => {
                if report.passed {
                    passed += 1;
                } else {
                    failed += 1;
                    let s = &scenarios[idx];
                    eprintln!(
                        "  [SCENARIO] {} ({:?} {}x{}dpi {}x{} off=({},{}) {:?} {}bpp blk={} spd={} g={} nosh={} eep=({},{}) lamp={} sp={} leg={})",
                        s.name, s.source, s.x_dpi, s.y_dpi, s.width, s.height, s.x_offset, s.y_offset,
                        s.color_mode, s.depth, s.block_lines, s.scan_speed_mode, s.gamma_mode,
                        s.disable_shading, s.eeprom_fbf_valid, s.eeprom_fbf_x_off, s.lamp_scale_pct,
                        s.color_spacing_val, s.use_legacy_esci
                    );
                }
                print!("{}", report);
            }
            Err(e) => {
                failed += 1;
                let s = &scenarios[idx];
                eprintln!(
                    "[ERROR] {} ({:?} {}x{}dpi {}x{} off=({},{}) {:?} {}bpp blk={} spd={} g={} nosh={} eep=({},{}) lamp={} sp={} leg={}): {}",
                    s.name, s.source, s.x_dpi, s.y_dpi, s.width, s.height, s.x_offset, s.y_offset,
                    s.color_mode, s.depth, s.block_lines, s.scan_speed_mode, s.gamma_mode,
                    s.disable_shading, s.eeprom_fbf_valid, s.eeprom_fbf_x_off, s.lamp_scale_pct,
                    s.color_spacing_val, s.use_legacy_esci, e
                );
            }
        }
    }
    (passed, failed)
}

fn cmd_run_blob(args: &[String]) -> ExitCode {
    let opts = parse_opts(args);
    let selector = opts.pos.first().map(|s| s.as_str()).unwrap_or("all");
    let scenarios = match select_scenarios(selector) {
        Ok(n) => n,
        Err(e) => {
            eprintln!("{}", e);
            return ExitCode::FAILURE;
        }
    };
    let exe = env::current_exe().unwrap();
    let mut failures = 0usize;
    for scen in &scenarios {
        match run_so_isolated_scenario(&exe, &opts.blob, &opts.fw_dir, "oracle:libesintA1", scen) {
            Ok(art) => {
                let sram_desc: Vec<String> = art
                    .main_scan_hw
                    .sram_tables
                    .iter()
                    .map(|((t, a), d)| format!("t{}:0x{:X}({}B)", t, a, d.len()))
                    .collect();
                println!(
                    "[OK] {:<34} cmds={:3} img={:7}B cancelled={:<5} fw_up={:<5} sram=[{}]",
                    art.scenario_name,
                    art.trace.len(),
                    art.image_bytes.len(),
                    art.cancelled,
                    art.main_scan_hw.firmware_uploaded,
                    sram_desc.join(", ")
                );
            }
            Err(e) => {
                failures += 1;
                eprintln!("[FAIL] {:<34} {}", scen.name, e);
            }
        }
    }
    if failures == 0 {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

fn cmd_dump_trace(args: &[String]) -> ExitCode {
    let opts = parse_opts(args);
    let Some(name) = opts.pos.first() else {
        eprintln!("dump-trace requires <scenario>");
        return ExitCode::FAILURE;
    };
    let Some(scen) = find_scenario(name) else {
        eprintln!("unknown scenario '{}'", name);
        return ExitCode::FAILURE;
    };
    let exe = env::current_exe().unwrap();
    match run_so_isolated_scenario(&exe, &opts.blob, &opts.fw_dir, "oracle:libesintA1", &scen) {
        Ok(art) => {
            println!("=== Scenario: {} ({} commands, {} image bytes) ===", art.scenario_name, art.trace.len(), art.image_bytes.len());
            for ev in &art.trace {
                println!("  {}", ev);
            }
            println!("\n=== Main-Scan Hardware Snapshot ===");
            println!("{:#?}", art.main_scan_hw);
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("ERROR: {}", e);
            ExitCode::FAILURE
        }
    }
}

fn cmd_diff_so(args: &[String]) -> ExitCode {
    let opts = parse_opts(args);
    if opts.pos.is_empty() {
        eprintln!("diff-so requires <candidate.so> [scenario|all|matrix|full]");
        return ExitCode::FAILURE;
    }
    let cand_so = PathBuf::from(&opts.pos[0]);
    let selector = opts.pos.get(1).map(|s| s.as_str()).unwrap_or("all");
    let scenarios = match select_scenarios(selector) {
        Ok(n) => n,
        Err(e) => {
            eprintln!("{}", e);
            return ExitCode::FAILURE;
        }
    };
    let policy = if opts.strict {
        DiffPolicy::strict()
    } else {
        DiffPolicy::direct_rewrite(opts.max_diff)
    };
    let exe = env::current_exe().unwrap();
    let (passed, failed) =
        run_parallel_diff(&exe, &opts.blob, &cand_so, &opts.fw_dir, &scenarios, &policy, opts.jobs);
    println!("Summary: {}/{} passed, {} failed (jobs={})", passed, passed + failed, failed, opts.jobs);
    if failed == 0 {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

fn cmd_fuzz(args: &[String]) -> ExitCode {
    let opts = parse_opts(args);
    if opts.pos.is_empty() {
        eprintln!("fuzz requires <candidate.so> [--count N] [--seed S] [--jobs N]");
        return ExitCode::FAILURE;
    }
    let cand_so = PathBuf::from(&opts.pos[0]);
    let scenarios = fuzz_scenarios(opts.seed, opts.count);
    let policy = if opts.strict {
        DiffPolicy::strict()
    } else {
        DiffPolicy::direct_rewrite(opts.max_diff)
    };
    let exe = env::current_exe().unwrap();
    let (passed, failed) =
        run_parallel_diff(&exe, &opts.blob, &cand_so, &opts.fw_dir, &scenarios, &policy, opts.jobs);
    println!(
        "Fuzz summary (seed=0x{:X}): {}/{} passed, {} failed (jobs={})",
        opts.seed,
        passed,
        passed + failed,
        failed,
        opts.jobs
    );
    if failed == 0 {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

fn cmd_record_golden(args: &[String]) -> ExitCode {
    let opts = parse_opts(args);
    if opts.pos.is_empty() {
        eprintln!("record-golden requires <out-dir> [scenario|all|matrix]");
        return ExitCode::FAILURE;
    }
    let out_dir = PathBuf::from(&opts.pos[0]);
    let selector = opts.pos.get(1).map(|s| s.as_str()).unwrap_or("all");
    let scenarios = match select_scenarios(selector) {
        Ok(n) => n,
        Err(e) => {
            eprintln!("{}", e);
            return ExitCode::FAILURE;
        }
    };
    if let Err(e) = fs::create_dir_all(&out_dir) {
        eprintln!("failed creating {}: {}", out_dir.display(), e);
        return ExitCode::FAILURE;
    }
    let exe = env::current_exe().unwrap();
    for scen in &scenarios {
        match run_so_isolated_scenario(&exe, &opts.blob, &opts.fw_dir, "oracle:libesintA1", scen) {
            Ok(art) => {
                let bin_path = out_dir.join(format!("{}.v6ar", scen.name));
                if let Err(e) = fs::write(&bin_path, encode_artifact(&art)) {
                    eprintln!("write error: {}", e);
                    return ExitCode::FAILURE;
                }
                if !art.cancelled && art.depth == 8 && (art.channels == 3 || art.channels == 1) {
                    let ext = if art.channels == 3 { "ppm" } else { "pgm" };
                    let magic = if art.channels == 3 { "P6" } else { "P5" };
                    let img_path = out_dir.join(format!("{}.{}", scen.name, ext));
                    let mut pnm = format!("{}\n{} {}\n255\n", magic, art.width, art.height).into_bytes();
                    pnm.extend_from_slice(&art.image_bytes);
                    let _ = fs::write(&img_path, pnm);
                }
                println!("recorded {} ({}B artifact, {}B image)", bin_path.display(), encode_artifact(&art).len(), art.image_bytes.len());
            }
            Err(e) => {
                eprintln!("[FAIL] {}: {}", scen.name, e);
                return ExitCode::FAILURE;
            }
        }
    }
    ExitCode::SUCCESS
}
