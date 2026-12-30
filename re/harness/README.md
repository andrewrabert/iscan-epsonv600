# `v600-harness` — Isolated Differential Test Harness for `libesintA1.so.2.0.1`

Zero-dependency Rust harness that loads the proprietary Epson Perfection V600 (`GT-X820`) interpreter blob (`re/blobs/libesintA1.so.2.0.1`) via `dlopen(RTLD_LAZY)` in isolated child processes and runs it against a deterministic, byte-stream-accurate virtual GT-X820 USB scanner (`VirtualV600`, implementing `esfwA1.bin` + ROM bootloader).

Because `libesintA1.so` only performs USB I/O through the `read_cb` / `write_cb` function pointers passed to `int_init()`, the entire driver — including cold-boot firmware upload, AFE/shutter/lamp calibration, TPU edge & fiducial alignment, shading RAM packing, CCD L2L deinterlacing, FIR/streak filters, gamma LUTs, and mid-scan cancellation — runs deterministically offline with no physical scanner attached.

## Quick Start

```bash
cd re/harness

# Build and run all 21 built-in scenarios against the real libesintA1.so.2.0.1
cargo test --release

# List built-in scenarios
cargo run --release -- list

# Run one or all scenarios against the oracle blob
cargo run --release -- run-blob all

# Inspect the decoded USB wire trace & main-scan hardware registers for a scenario
cargo run --release -- dump-trace cold_boot_fbf_400_rgb8

# Record golden artifacts (.v6ar + .ppm/.pgm) from the oracle blob
cargo run --release -- record-golden /tmp/v600-golden all
```

## Testing Your Rust Rewrite

The harness supports both styles of Rust rewrite:

### Mode A — Drop-in C-ABI `.so` (`cdylib` exporting `int_init`/`int_fini`/`int_read`/`int_write`)

```bash
cargo run --release -- diff-so /path/to/libesint_rust.so all --strict
# Or allow small rounding tolerance (e.g. ±1 LSB) without requiring identical ESC/I trace order:
cargo run --release -- diff-so /path/to/libesint_rust.so all --max-diff 1
```

### Mode B — Direct-to-USB Rust Driver (bypassing ESC/I)

Add `v600-harness` as a `[dev-dependencies]` path dependency, implement `v600_harness::types::DirectDriver`, and call `diff_direct_against_blob`:

```rust
use std::path::Path;
use v600_harness::diff::DiffPolicy;
use v600_harness::runner::diff_direct_against_blob;
use v600_harness::scenarios::builtin_scenarios;
use v600_harness::types::{DirectDriver, DirectScanOutput, ScanScenario, UsbTransport};

struct MyRustV600Driver;

impl DirectDriver for MyRustV600Driver {
    fn name(&self) -> &str { "my-rust-v600" }

    fn run_scenario(
        &mut self,
        usb: &mut dyn UsbTransport,
        scenario: &ScanScenario,
    ) -> Result<DirectScanOutput, String> {
        // Speak 0x1B / 0x1E directly to `usb` (a fresh VirtualV600 instance)
        todo!()
    }
}

#[test]
fn differential_against_oracle_blob() {
    let harness_exe = Path::new("../re/harness/target/release/v600-harness");
    let blobs = Path::new("../re/blobs");
    let oracle = blobs.join("libesintA1.so.2.0.1");
    let mut candidate = MyRustV600Driver;

    for scen in builtin_scenarios() {
        let report = diff_direct_against_blob(
            harness_exe,
            &oracle,
            blobs,
            &mut candidate,
            &scen,
            &DiffPolicy::direct_rewrite(1),
        )
        .unwrap();
        assert!(report.passed, "{}", report);
    }
}
```

## What Gets Compared (`DiffReport`)

1. **Output image**: exact byte length, differing sample count, max absolute error (1-bit, 8-bit, 16-bit LE), MAE, and first 10 `(x, y, ch)` mismatches.
2. **Main-scan hardware registers** (captured at `1E 47`/`1E 48` when `speed_en == 0x80`): firmware upload + checksum verification, `1E 11` CCD mode, `1E 31` AFE offsets/gains, `1E 21` CCD times, `1E 22` lamp PWMs, `1E 25` motor select, `1E 41` scan config, `1E 42` shading pedestals, `1E 43` shading targets, `1E 5A` exposure scale, `1E 01` motor move.
3. **Uploaded SRAM tables (`1E 84`)**: `0x02010000` motor ramp, `0x02011000` packed shading LUT, `0x00380000/2000/4000` gamma LUTs, `0x00000000` 64-entry CCD TG schedule, and `0x021FFC00..E00` user gamma tables.
4. **ESC/I query/status replies**: bit-exact comparison of `FS I`, `FS F`, `FS S`, `ESC !`, `ESC ?`, `ESC I`, `ESC i`, `ESC F`, `ESC f`, `ESC S`, warm-up retry responses, and `ESC G` headers (when running an ESC/I driver).
5. **Optional strict wire-trace diff** (`DiffPolicy::strict()`): exact `(prefix, opcode)` command sequence.
