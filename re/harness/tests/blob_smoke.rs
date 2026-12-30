//! Integration tests verifying:
//! 1. Every built-in scenario runs cleanly against the REAL `libesintA1.so.2.0.1`
//!    in an isolated subprocess with `VirtualV600`.
//! 2. Differential self-consistency: comparing `libesintA1.so.2.0.1` against
//!    `libesintA1_orig.so.2.0.1` passes under `DiffPolicy::strict()` (bit-exact!).
//! 3. `DirectDriver` trait integration: shows how a direct-to-USB Rust rewrite
//!    plugs into `diff_direct_against_blob(...)`.

use std::path::PathBuf;

use v600_harness::diff::DiffPolicy;
use v600_harness::runner::{diff_so_against_blob, run_so_isolated};
use v600_harness::scenarios::builtin_scenarios;

fn blobs_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../blobs")
}

fn harness_exe() -> PathBuf {
    PathBuf::from(env!("CARGO_BIN_EXE_v600-harness"))
}

#[test]
fn all_scenarios_pass_against_real_blob() {
    let dir = blobs_dir();
    let blob = dir.join("libesintA1.so.2.0.1");
    if !blob.exists() {
        eprintln!("Skipping: {} not found", blob.display());
        return;
    }

    let exe = harness_exe();
    for scen in builtin_scenarios() {
        let art = run_so_isolated(&exe, &blob, &dir, "oracle:libesintA1", &scen.name)
            .unwrap_or_else(|e| panic!("scenario '{}' failed: {}", scen.name, e));

        if scen.cold_boot {
            assert!(art.main_scan_hw.firmware_uploaded, "expected firmware upload on cold boot");
            assert!(art.main_scan_hw.firmware_checksum_ok, "firmware checksum should be valid");
            assert!(art.main_scan_hw.firmware_started, "firmware should have been started via 1B 16 80");
        }

        if scen.cancel_after_blocks.is_some() {
            assert!(art.cancelled, "expected scan to be cancelled");
            assert!(art.final_hw.cancel_sent_1e18, "expected 1E 18 cancel command");
        } else {
            let expected_bytes = scen.expected_total_image_bytes();
            assert_eq!(
                art.image_bytes.len(),
                expected_bytes,
                "scenario '{}': unexpected output image size",
                scen.name
            );
            assert!(
                art.main_scan_hw.scan_cfg_1e41.is_some(),
                "scenario '{}': expected 1E 41 scan config",
                scen.name
            );
        }
    }
}

#[test]
fn strict_differential_oracle_vs_orig_blob() {
    let dir = blobs_dir();
    let oracle = dir.join("libesintA1.so.2.0.1");
    let orig = dir.join("libesintA1_orig.so.2.0.1");
    if !oracle.exists() || !orig.exists() {
        return;
    }
    let exe = harness_exe();
    let report = diff_so_against_blob(
        &exe,
        &oracle,
        &orig,
        &dir,
        "cold_boot_fbf_400_rgb8",
        &DiffPolicy::strict(),
    )
    .expect("diff_so_against_blob failed");
    assert!(report.passed, "strict diff failed:\n{}", report);
}

#[test]
fn differential_function_s0_and_s1_vs_orig_blob() {
    use std::ffi::{c_char, c_double, c_int, c_uchar, c_void, CString};

    extern "C" {
        fn dlopen(filename: *const c_char, flag: c_int) -> *mut c_void;
        fn dlsym(handle: *mut c_void, symbol: *const c_char) -> *mut c_void;
        fn dlclose(handle: *mut c_void) -> c_int;
    }
    const RTLD_LAZY: c_int = 1;
    const RTLD_LOCAL: c_int = 0;

    type FnS0 = unsafe extern "C" fn(c_int, c_int, c_int, c_int, *mut c_double) -> c_int;
    type FnS1 = unsafe extern "C" fn(*mut c_uchar, *mut c_uchar, c_int, c_int, *mut c_double);

    let orig_path = blobs_dir().join("libesintA1_orig.so.2.0.1");
    let rust_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../esint-v600/target/release/libesint_v600.so");
    if !orig_path.exists() || !rust_path.exists() {
        return;
    }

    unsafe {
        let c_orig = CString::new(orig_path.to_str().unwrap()).unwrap();
        let c_rust = CString::new(rust_path.to_str().unwrap()).unwrap();
        let h_orig = dlopen(c_orig.as_ptr(), RTLD_LAZY | RTLD_LOCAL);
        let h_rust = dlopen(c_rust.as_ptr(), RTLD_LAZY | RTLD_LOCAL);
        assert!(!h_orig.is_null() && !h_rust.is_null());

        let s0_name = CString::new("function_s_0").unwrap();
        let s1_name = CString::new("function_s_1").unwrap();
        let orig_s0: FnS0 = std::mem::transmute(dlsym(h_orig, s0_name.as_ptr()));
        let rust_s0: FnS0 = std::mem::transmute(dlsym(h_rust, s0_name.as_ptr()));
        let orig_s1: FnS1 = std::mem::transmute(dlsym(h_orig, s1_name.as_ptr()));
        let rust_s1: FnS1 = std::mem::transmute(dlsym(h_rust, s1_name.as_ptr()));

        let mut dummy = [0.0f64; 64];
        assert_eq!(
            orig_s0(0, 64, 400, 6400, dummy.as_mut_ptr()),
            rust_s0(0, 64, 400, 6400, dummy.as_mut_ptr())
        );

        let weights: Vec<f64> = (0..32)
            .map(|i| match i % 5 {
                0 => 0.0,
                1 => 0.25,
                2 => 1.5,
                3 => -0.35,
                _ => 3.75,
            })
            .collect();

        for is_rgb in [0, 1] {
            let ch = if is_rgb == 1 { 3 } else { 1 };
            let src: Vec<u8> = (0..32 * ch).map(|i| ((i * 53 + 17) & 0xFF) as u8).collect();
            let mut out_orig = vec![0u8; src.len()];
            let mut out_rust = vec![0u8; src.len()];
            let mut s_a = src.clone();
            let mut s_b = src.clone();
            let mut w_a = weights.clone();
            let mut w_b = weights.clone();
            orig_s1(s_a.as_mut_ptr(), out_orig.as_mut_ptr(), 32, is_rgb, w_a.as_mut_ptr());
            rust_s1(s_b.as_mut_ptr(), out_rust.as_mut_ptr(), 32, is_rgb, w_b.as_mut_ptr());
            assert_eq!(
                out_orig, out_rust,
                "function_s_1 mismatch for is_rgb={}",
                is_rgb
            );
        }

        dlclose(h_orig);
        dlclose(h_rust);
    }
}
