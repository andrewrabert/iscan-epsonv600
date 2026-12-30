# Engineering Log

## 2026-12-30 — Reverse Engineering, Spec, Differential Harness & Rust Reimplementation of Epson V600 (`libesintA1.so.2.0.1`)

### Goal
Reverse engineer the proprietary Epson Perfection V600 Photo (`GT-X820`, USB `04b8:013a`) `iscan` interpreter plugin (`libesintA1.so.2.0.1`) and firmware (`esfwA1.bin`) into a standalone Rust-ready specification, build an isolated offline differential test harness, and produce a clean-room Rust reimplementation verified bit-exact against the original blob.

### What Was Done

1. **Binary Extraction & Analysis (`re/blobs/`)**
   - Retrieved `libesintA1.so.2.0.1`, `libesintA1_orig.so.2.0.1`, and `esfwA1.bin` from `ssh epson-v600` (no physical V600 was attached to either host).
   - Decompiled all 372 non-thunk functions of `libesintA1.so.2.0.1` via Ghidra headless and extracted all static `.rodata` tables (`CCD_MODE_GEOMETRY`, AFE gain LUT, scan X/Y tables, slew ramps, TG seeds, gamma curves, streak thresholds).
   - Analyzed `esfwA1.bin`: 256-byte `EDLA` header + 65,536-byte Seiko Epson S1C33 SRAM image (`0x02000000`) + 1-byte trailer overwritten on upload with `sum(payload) & 0xFF = 0xD8`; mapped `0x1B` (`0x0200D5D8`) and `0x1E` (`0x0200D6D4`) command jump tables.

2. **Rust-Ready Specification (`doc/spec/`)**
   - [`doc/spec/README.md`](../doc/spec/README.md) — overview, capabilities, and architecture.
   - [`doc/spec/01-firmware-and-usb-protocol.md`](../doc/spec/01-firmware-and-usb-protocol.md) — bulk-only USB transport, ROM bootloader upload (`1B 06` / `1B 16 80`), and complete `0x1B`/`0x1E` wire command catalog.
   - [`doc/spec/02-hardware-control-and-timing.md`](../doc/spec/02-hardware-control-and-timing.md) — CCD binning geometry, scan X/Y table lookup, fast-dump `StShift` math, 64-entry TG compiler, stepper ramp kinematics, and `SYMBOL_807`/`808` scan setup.
   - [`doc/spec/03-calibration-and-shading.md`](../doc/spec/03-calibration-and-shading.md) — SAR optical-black offset, FBF/TPU/IR gain & shutter loops, `1E 93` fast-preset verification, TPU edge/lamp/fiducial detection, orange-mask negative balance, and shading RAM packing.
   - [`doc/spec/04-image-pipeline-and-esci.md`](../doc/spec/04-image-pipeline-and-esci.md) — multi-block 8-byte trailers, 1/2/4-stagger CCD L2L deinterlacing, despike, 4/6-tap FIR, 3-line streak filter + 3×3 chroma smoother, software X/Y resampling, gamma handling, and ESC/I compatibility reference.
   - [`doc/spec/05-timing-and-synchronization.md`](../doc/spec/05-timing-and-synchronization.md) — TG clock domains (3.333 MHz vs 2.0 MHz), stepper/CCD lockstep, real-hardware host sleeps (`SYMBOL_511` travel + 401/701 ms, `1E 18` 1000 ms, IR lamp-off 300 ms, `1E 68` 2000 ms), warm-up polling (`1B 03` bit `0x01`), and 30 s USB timeouts.
   - [`doc/spec/tables.json`](../doc/spec/tables.json) — verbatim machine-extracted `.rodata` tables (417 KB).

3. **Isolated Differential Test Harness (`re/harness/`)**
   - Built zero-dependency Rust crate `v600-harness` with a deterministic virtual GT-X820 USB device (`VirtualV600`) and subprocess-isolated `.so` runner (`dlopen(RTLD_LAZY)` to tolerate unresolved PICE symbols and keep `.bss` pristine per scenario).
   - Expanded coverage to **21 scenarios** spanning cold-boot firmware upload, FBF 200/400/600/800/1600/3200/6400 dpi, 1/8/16-bit depth, grayscale, user gamma LUTs (`ESC z`), defects/streak filtering, 2/4-stagger CCD L2L, `sw_x_scale=50000`, `hw_x_scale=75000`, asymmetric DPI & nonzero crops, 2-line/4-line vertical moving averages (`y_dpi = 2400/4800`), FBF-only (`tpu_attached = false`), TPU positive/negative/area-2/IR, mid-scan cancel (`CAN` → `1E 18`), lamp warm-up retry (`ESC w` → `1E 77` → `FS F` WU bit → `FS G` reject & retry), multi-scan sessions without reset, and legacy ESC/I queries + multi-block `ESC G`.
   - Compares output images, main-scan ASIC registers (`1E 11/31/21/22/25/41/42/43/5A/01`), uploaded SRAM tables (`1E 84`), and ESC/I query/status replies.

4. **Clean-Room Rust Reimplementation (`re/esint-v600/`)**
   - Built zero-dependency Rust `cdylib` + `rlib` crate (`libesint_v600.so`) exporting drop-in `int_init`/`int_fini`/`int_read`/`int_write` plus a clean internal `V600Usb` / `EsciInterpreter` architecture.
   - Preserves real-hardware settling sleeps by default (`ESINT_NO_SLEEP=1` opt-out for fast mock runs).

### Key Subtleties Uncovered by Differential Testing
- **Per-block 8-byte trailers**: `1E 47`/`1E 48` appends an 8-byte trailer after every `block_lines` block, not just once at end of scan.
- **Hardware 3-channel RGB capture**: `1E 41` byte 13 (`mono_flag`) stays `0` even for grayscale, 1-bit lineart, and dropout modes; conversion happens host-side.
- **On-device gamma composition**: `SYMBOL_799` (4096-entry host LUT upload via `1E 84` type `0x02`) is dead code; `ESC z` uploads 256-byte tables via `1E 84` type `0x03` (`0x021FFC00..E00`) and `esfwA1.bin` builds the 4096-entry LUT on-device using `1E 5A`.
- **TPU Negative gain/shift split**: SAR offset, OB pedestal, and white shading use pre-equalization gains + expanded negative shutter (`SYMBOL_473`); dark shading and main scan switch to equalized gains (`SYMBOL_855`), `tpu_lamp_pwm = shutter_r`, and unexpanded `main_shift`.
- **`y_dpi = 2400` FBF table quirk**: `SYMBOL_834` (`SCAN_Y_FBF_A`) duplicates `3200` where `2400` should sit and `SYMBOL_797`'s `!= 9600` loop overruns into adjacent `SYMBOL_836` (`SCAN_Y_FBF_B`); Rust handles this cleanly by falling back to `SCAN_Y_FBF_B`.
- **`1E 93` preset cache**: 600×600 FBF 8-bit hits the `1E 93` preset + `SYMBOL_748` 1-line white-strip verification (`180 <= max <= 253 && min > 0`).
- **Cached status during active scans**: `SYMBOL_605` must not send `1B 03` once `1E 47` has started streaming, or it reads pixel bytes from the scan stream as status.
- **FBF-only carriage position**: `SYMBOL_848` uses `1E 86` when TPU is attached and `1B 25 0x0037F844` when FBF-only.

### Verification Results
- `ESINT_NO_SLEEP=1 ./re/harness/target/release/v600-harness diff-so --max-diff 0 ./re/esint-v600/target/release/libesint_v600.so all`: **21/21 PASS** (`diff_samples=0`, `max_diff=0`, `mae=0.0000`, 0 register/SRAM/ESC/I diffs).
- `cargo test --release` in `re/harness/`: **2/2 PASS** across all 21 scenarios.
- `cargo check --all-targets` in both `re/esint-v600` and `re/harness`: **0 warnings**.

### Next Steps (When Physical Hardware Is Available)
- Smoke-test `libesint_v600.so` on a real Epson V600 over USB (`04b8:013a`) via `epkowa` or a direct `nusb`/`rusb` transport (with real sleeps enabled and 30 s bulk timeouts) to validate physical lamp warm-up, carriage homing/backtracking, and real CCD calibration convergence.

---

## 2026-12-30 — Live Hardware Bring-Up, Exhaustive Differential Harness & Bug Fixes

### Goal
Deploy `libesint_v600.so` onto `ssh epson-v600` with a physical Epson Perfection V600 Photo attached, benchmark and pixel-compare full-bed 1600 dpi 16-bit TIFF output against `libesintA1_orig.so.2.0.1`, and expand `v600-harness` into an exhaustive differential + fuzzing suite.

### Live Hardware Testing (`ssh epson-v600`, USB `04b8:013a`)
- **Initial C ABI check**: Verified `epkowa_ip.c` requires 6 exports (`int_init`, `int_fini`, `int_read`, `int_write`, `function_s_0`, `function_s_1`; `int_power_saving_mode` optional). Deployed `libesint_v600.so` to `/usr/lib/iscan/libesintA1.so.2.0.1` while keeping the original backup untouched at `/usr/lib/iscan/libesintA1_orig.so.2.0.1` (`68c6729c2bc59c4cf4cab80429d8bf7a`).
- **Full-bed 1600 dpi 16-bit Color TIFF benchmark**:
  - `libesintA1_orig.so.2.0.1`: `3m26.04s`, `1,527,552,240` bytes (`13600 × 18720` 16-bit RGB TIFF).
  - `libesint_v600.so`: `3m26.09s` / `3m26.11s`, `1,527,552,240` bytes (exact size match; 100k sampled pixels across 100 bands: orig mean `[58078.6, 58937.2, 59578.5]` vs Rust mean `[58089.0, 58961.8, 59596.3]`, mean abs diff `268.1 / 65535 = 0.409%`, median `215`).
- **Cold-boot firmware upload**: Verified after physical power cycle (`esfwA1.bin` upload via `1B 06` + checksum + `1B 16 0x80` + calibration + `1600 dpi` 16-bit crop in `41.7s`).
- **Sustained multi-mode hardware verification**: Completed **27 consecutive physical scans** without error or USB stall (`dmesg` clean), including:
  - Cold-boot + warm back-to-back `1600 dpi` 16-bit crops
  - Full-bed `1600 dpi` 16-bit TIFF (`3m26.11s`)
  - 10 consecutive full-width (`215.9 × 2 mm`, 81,600 B shading RAM upload) `1600 dpi` 16-bit scans (5 with `ESINT_DEBUG=1`, 5 without)
  - 12-case multi-resolution/mode sweep across `200`, `300`, `400`, `600`, `800`, `1200`, `1600`, `3200`, and `6400 dpi`, Color 8/16-bit, Gray 8/16-bit, and Binary 1-bit — all produced valid, well-exposed TIFFs
  - Post-fix validation on deployed build `f4f1b559fa1376cd90fdf4444963ee03` (`400 dpi` RGB8 in `4.1s` + `1600 dpi` RGB16 in `32.2s`).
- **Diagnostics**: Added `ESINT_DEBUG=1` timestamped USB command tracing (`1B`/`1E` opcodes, `1E 01`/`1E 41`/`1E 84` parameters) and always-on failing-opcode/byte-offset error reporting in `re/esint-v600/src/usb.rs` and `c_api.rs` after observing two earlier `sane_start` bulk timeouts (which did not reproduce across the 27 subsequent scans).

### Exhaustive Differential Harness & Fuzzer (`re/harness/`)
- Added parallel worker execution (`--jobs N`, defaulting to CPU count) over a compact binary scenario codec (`--so-worker-stdin`), raw 14-byte `FS G` header + per-block status byte capture, `epkowa.c`-exact `block_total + 1` block-loop framing, and `final_hw` diffs (`cancel_sent_1e18`, `tpu_home_offset_1e8a`).
- Expanded `VirtualV600` and scenario knobs: `ColorMode::RgbLineSeq` (`0x12`), `scan_speed_mode`, per-channel gamma (`ESC z 'R'/'G'/'B'`), `lamp_scale_pct`, `eeprom_fbf_valid`/`x_off`, `color_spacing_val` (`1E 97`), `max_usb_read_chunk`, `exercise_error_paths` (NAK probes), and `warmup_on_lamp_a2`.
- Added **112 matrix scenarios** (`matrix` / `full` = **133 total scenarios**) covering all FBF/TPU DPIs, asymmetric Y DPIs, all color modes/depths, block-divisibility boundaries, wide multi-chunk scanlines (`13600 px` 16-bit & `20000 px` 6400 dpi), odd widths, all 4 stagger phases × fast-dump `x_start >= 501`, far-corner crops, dim/bright lamp `1E 93` preset fallback, EEPROM/color-spacing variations, NAK probes, legacy `ESC G`, and multi-scan source switching.
- Added seeded randomized differential fuzzer: `v600-harness fuzz <cand.so> --count N --seed 0x...`.

### Bugs Found & Fixed (via Live Hardware + Exhaustive Harness/Fuzzer)
1. **`FS G` final-block header when `y_lines % block_lines == 0`** (`re/esint-v600/src/esci.rs`, found on first full-bed 1600 dpi live scan at 100.0%): `epkowa.c` and `SYMBOL_588` always read `block_total + 1` blocks (`final_block_size > 0`). Fixed `FS G` header to always emit `(host_num_blocks - 1, host_last_block_bytes)`.
2. **Streak filter right-edge loop bound** (`re/esint-v600/src/pipeline.rs`, found by `mx_odd_w133_6400dpi_st4`): `SYMBOL_637` runs `x in 4..=(w - 6)`, not `w - 7`.
3. **TPU Area 2 (`option == 4`) streak thresholds & fiducial alignment** (`re/esint-v600/src/{timing.rs,pipeline.rs,calibrate.rs}`, found by `mx_tpu_area2_800_rgb16` + 12 fuzz cases): wired all 9 `STREAK_THRESH` tables (`626..634`), applied `d_c = 0.5` and 16-bit `div = 1 / thresh << 8` when `option == 3 || 4`, and gated `SYMBOL_861` (`x_offset = 0` & IR zoom) strictly to `ctx.is_ir` (`option == 3`).
4. **`FS W` speed byte & parameter validation** (`re/esint-v600/src/esci.rs`, found by `mx_fbf_*_speed1` & NAK probes): matched `SYMBOL_560` (accept speed `0|1`, always store `0` into `param_block[27]`, making `SYMBOL_496` `1E 68` unreachable via `FS W`/`ESC g`) and `SYMBOL_551`/`492`/`568` validation rules.
5. **Cold-lamp `1E A2` warm-up early return** (`re/esint-v600/src/esci.rs`): return early when `1E A2` triggers warm-up before entering calibration / `1E 47`.
6. **Calibration `1E 41` `motor_num/motor_den` wire parity** (`re/esint-v600/src/calibrate.rs`, found via wire trace diff): use `(ctx.motor_num, ctx.motor_den)` in `sar_ob_offset`, `verify_fbf_cal_preset`, and `run_shading` OB capture so calibration `1E 41` sequences match the original blob across `200`–`6400 dpi`.

### Verification Results
- `ESINT_NO_SLEEP=1 ./re/harness/target/release/v600-harness diff-so --max-diff 0 ./re/esint-v600/target/release/libesint_v600.so full`: **133/133 PASS** (`0` pixel, register, SRAM, or ESC/I diffs).
- `ESINT_NO_SLEEP=1 ./re/harness/target/release/v600-harness fuzz --max-diff 0`: **1,000/1,000 PASS** across 4 seeds (`0xC0FFEE42` × 300, `0xDEADBEEF` × 200, `0x12345678` × 200, `0x20261230` × 300).
- `cargo test --release` in `re/harness/`: **2/2 PASS**; `cargo check --all-targets` in both crates: **0 warnings**.
- Physical V600 (`epson-v600`): **27/27 consecutive scans PASS** (`f4f1b559fa1376cd90fdf4444963ee03` installed at `/usr/lib/iscan/libesintA1.so.2.0.1`).

### Next Steps
- Live-test TPU (Positive, Negative, Area 2, and IR dust-removal) modes on physical hardware with a film strip loaded.
- Clean up any local untracked scratch scan files (`test-orig-1600-16bit.tiff`, `test-rust-1600-16bit.tiff`, `test-rust.png`) before committing.

---

## 2026-12-30 — Full Binary Audit & Port of All Remaining Non-Dead Paths

### Goal
Audit every remaining symbol, data table, C export, and `0x1B`/`0x1E` opcode in `libesintA1_orig.so.2.0.1` and port every reachable non-dead feature into `re/esint-v600/` with full `--max-diff 0` differential verification in `re/harness/`.

### Complete Binary Audit Findings
- Accounted for all 377 defined symbols, 46 `.rodata` tables, 7 C exports, and all ESC/I & USB opcodes.
- Confirmed truly dead/unusable code (left unported): unused USB wrappers (`1B 20..24`, `1E 04`, `1E 46`, `1E 76`, `SYMBOL_525`, `SYMBOL_884`), `int_power_saving_mode` (jumps to unresolved external `INTPowerSavingMode`), and `SYMBOL_739` (`1E CE`, unreachable because `ESC 0xCE` transitions directly `state 4 -> ACK -> state 0` in `SYMBOL_750`).

### Non-Dead Features Ported (`re/esint-v600/`)
1. **Factory/Service ESC/I Sub-Protocol (`src/service.rs`, `src/esci.rs`, `src/usb.rs`)**:
   - `ESC #` (`SYMBOL_571` 32-byte XOR/rotate unlock challenge against `1E 53` bytes `0..32`, setting `param_block[26] = 1` + `NAK` on mismatch).
   - `ESC 0xB1..0xBB` (`SYMBOL_727` stub returning `int_write` error), `ESC 0xCD` (no-op), `ESC 0xCE` (`ACK`), `ESC 0xDD` (`"World Wide          "`), single-byte `0x0C` (`FF` → `NAK`) and `0x19` (`int_write` error).
   - `ESC 0xC9` (`SYMBOL_531` 24B calibration telemetry) and `ESC 0xCA` (`SYMBOL_532` 12B calibration telemetry) via `1E B0`.
   - `ESC 0xD2` (`SYMBOL_536` 3-plane 256B user gamma SRAM `0x03`) & `ESC 0xD3` (`SYMBOL_537` 3-plane 8192B HW gamma SRAM `0x02`) in `G -> R -> B` (`1 -> 0 -> 2`) plane order.
   - `ESC 0xD4`/`0xD5` (`SYMBOL_538`/`539` `1E D4` two-phase read) and `ESC 0xD6` (`SYMBOL_540` `1E D6` three-phase read with 2-byte `[0x02, 0x00]` write on phase 2).
   - `ESC 0xD7` (`SYMBOL_541` `param_block[0x2b]`): FBF single/dual lamp selection (`0x01`/`0x08`/`0x0A`), `3%`/`58%`/`85%` post-cal lamp PWM scaling (`SYMBOL_650`), and exact `1E 43` `SYMBOL_802` target behavior.
   - `ESC 0xD8`/`0xD9`/`0xDA` (`SYMBOL_542`/`543`/`544`): address-dispatched service memory read/write covering FBF EEPROM (`0x00FFFBF0` → `1E 87 00`), TPU EEPROM + `1E 89` (`0x00FFFBD0`), color line spacing (`0x00FFFBC0` → `1E 97`/`1E 96`), and raw SRAM `0x09` (`1E 83`/`1E 84`).
   - `ESC 0xDE` (`1E DE`), `ESC 0xE1` (`1E E1` 6B raw RTC write), `ESC 0xE2` (`1E E2` 2B selector → 4B counter read).
2. **Factory 3-Plane Shading Strip Capture (`src/service.rs`: `SYMBOL_706`/`SYMBOL_707`)**:
   - `ESC 0xCB` (normal), `ESC 0xD1` (dark/lamp-off), `ESC 0xE5` (lamp 1), `ESC 0xE6` (lamp 2) across FBF, TPU, and TPU IR: full 34-line capture, `SYMBOL_637` streak filter (`pass2 = false`), 4×8-line peak-average reduction (`SYMBOL_845`/`456`/`725`), and planar `[R, G, B]` deinterleave (`SYMBOL_517`).
3. **`SYMBOL_481` Legacy Max-Area Clamping (`src/esci.rs`)**:
   - Recomputes legacy FBF (`8.5 × 11.7"`) / TPU (`2.7 × 9.54"`) max bounds on `ESC e` / `ESC R` and enforces bounds + 8-pixel alignment in `ESC A`.
4. **`SYMBOL_496` Fast Mode (`src/esci.rs`, `src/timing.rs`, `src/usb.rs`)**:
   - When `1E 53` initializes `param_block[27] == 1` for full-width 200/400 dpi FBF (`0x06A4` / `0x0D48`, 8-bit/1-bit): executes `1E 68` toggle, loads `1E 93 00` preset, skips calibration/shading RAM upload (`1E 31`/`1E 42`/`1E 84` type `0x06`), keeps `1E 41` shading enabled, and triggers scan with `1E 48` (`SYMBOL_821`).
5. **C ABI Export Parity (`src/c_api.rs`)**:
   - Matched `function_s_1` (`SYMBOL_522`) signature (`is_color: c_int`) and exact IEEE-754 expression (`cur * (k + k + 1.0) - left * k - right * k + 0.5`).

### Verification & Deployment
- Expanded `re/harness/` (`VirtualV600`, `esci.rs`, `scenarios.rs`, `tests/blob_smoke.rs`) with **8 new differential scenarios** (`mx_service_commands_all`, `mx_factory_strip_{cb_fbf,d1_fbf_dark,e5_lamp1,e6_lamp2,cb_tpu,cb_tpu_ir}`, `mx_fast_mode_1e68_400dpi`) plus `differential_function_s0_and_s1_vs_orig_blob`.
- `ESINT_NO_SLEEP=1 ./re/harness/target/release/v600-harness diff-so --max-diff 0 ./re/esint-v600/target/release/libesint_v600.so full`: **141/141 PASS** (`0` pixel, register, SRAM, or ESC/I diffs).
- `ESINT_NO_SLEEP=1 ./re/harness/target/release/v600-harness fuzz --max-diff 0 --count 300 --seed 0xABCDEF01 ./re/esint-v600/target/release/libesint_v600.so`: **300/300 PASS** (`1,300/1,300` total across 5 seeds).
- `cargo test --release` in `re/harness/`: **3/3 PASS**; `cargo check --all-targets` in both crates: **0 warnings**.
- Deployed final build (`ceef26d8df517e4cc6b3fee6360ab855`) to `epson-v600:/usr/lib/iscan/libesintA1.so.2.0.1` and verified live hardware sanity scans (`400 dpi` RGB8 `1.2M` in `8.57s`, `1600 dpi` RGB16 `37M` in `45.44s`; `/usr/lib/iscan/libesintA1_orig.so.2.0.1` untouched).

---

## 2026-12-30 — Standalone Single-Binary Rust CLI (`v600`) with Embedded Firmware & Zero SANE/libusb Dependencies

### Goal
Build a self-contained single-binary Rust CLI (`v600`) that embeds `esfwA1.bin`, reuses the verified `esint-v600` driver directly without SANE/`epkowa`/`libusb`, and exposes all hardware capabilities of the Epson Perfection V600 Photo (`GT-X820`, USB `04b8:013a`).

### What Was Built
1. **Direct Rust Driver API & Complete Wire Ops (`re/esint-v600/src/{driver.rs,usb.rs,lib.rs}`)**
   - Added in-memory firmware upload (`ensure_firmware_loaded_bytes`, `upload_firmware_bytes`) plus `1B 20..24` 8/16/32-bit register I/O, `1E 04`/`1E 46` auto-cal helpers, and `1E 76` extended version helper while keeping `libesint_v600.so` ABI and behavior unchanged.
   - Implemented `V600Driver` & streaming `ScanSession` bypassing ESC/I byte-framing: full hardware validation across normal and high-speed (`scan_speed_mode = 1`, group `3..5`) DPI tables (unlocking `533 dpi` FBF `ccd_mode_idx = 4` and `960/4000/5600/8000 dpi` TPU Y), `--fast` (`1E 68`/`1E 48`) validation, warm-up polling (`1B 03` bit `0x01`), manual AFE/PWM/shutter overrides (`ManualExposure` + `--skip-cal`), and clean `1E 18` cancel on drop.

2. **Single-Binary CLI (`re/v600-cli/`)**
   - `src/usbfs.rs`: Pure-Rust Linux `usbdevfs` (`/dev/bus/usb` + `/sys/bus/usb/devices`) bulk transport with descriptor endpoint parsing, `USBDEVFS_DISCONNECT_CLAIM`, 16 KiB-aligned `USBDEVFS_BULK`, `USBDEVFS_CLEAR_HALT`, and `USBDEVFS_RESET` (zero `libusb` / SANE runtime dependency; `ldd` links only `libc`, `libm`, `libgcc_s`).
   - `src/image.rs`: Constant-memory streaming line-by-line encoders for Classic/BigTIFF (auto > 3.5 GiB, DPI tags), PNG (1/8/16-bit with `pHYs` DPI), PNM (`P4`/`P5`/`P6`), and RAW, supporting file output and stdout (`-`).
   - `src/main.rs`: Embeds `re/blobs/esfwA1.bin` via `include_bytes!` (`2.0 MB` stripped release binary) with Ctrl-C safe `1E 18` cancellation and full subcommand suite: `list`, `info`, `capabilities`, `scan`, `lamp`, `carriage`, `button`, `reset`, `firmware`, and `diag` (`presets`, `eeprom`, `telemetry`, `param-block`, `service-d4`, `service-d6`, `shading-strip`, `sram-read/write`, `reg-read/write`, `eeprom-write`, `service-de/ce`, `rtc`, `raw`).

### Verification Results
- `cargo test --manifest-path re/v600-cli/Cargo.toml`: **3/3 PASS** (cold-boot embedded firmware upload, TIFF/PNG/PNM/RAW 1/8/16-bit encoding, `533 dpi` FBF, `960 dpi` TPU Y, manual AFE/PWM + `--skip-cal`, `--fast` validation, and `1E 53`/`1E D4`/`1E D6` against `VirtualV600`).
- `ESINT_NO_SLEEP=1 ./re/harness/target/release/v600-harness diff-so --max-diff 0 ./re/esint-v600/target/release/libesint_v600.so full`: **141/141 PASS** (0 regressions).
- `cargo check --all-targets` across `re/esint-v600`, `re/harness`, and `re/v600-cli`: **0 warnings**.
- **Live physical V600 hardware (`epson-v600`, `04b8:013a`, zero SANE)**:
  - Verified `list`, `firmware status`, `info`, `carriage pos`, `carriage home`, `button`, `lamp off`, and `diag` (`presets`, `eeprom`, `telemetry`, `param-block`, `raw`).
  - Verified live scans across `400 dpi` RGB8 PNG (`4.45s`), `533×400 dpi` high-speed `ccd_mode_idx = 4` PNG (`9.02s`), `400 dpi` locked manual AFE/PWM `--skip-cal` PNG (`7.35s`), `600 dpi` Gray8 TIFF (`8.96s`), `600 dpi` 1-bit Lineart PBM (`5.26s`), `1600 dpi` RGB16 TIFF (`24.37s`), and `1600 dpi` `--high-speed` RGB8 TIFF (`24.32s`).
  - Caught and removed unused `1E 76` from `info()` after real hardware returned USB `EOVERFLOW` on a 46-byte read, and added physical-unit (`mm`/`in`) 8-pixel width alignment for 1-bit lineart scans.
