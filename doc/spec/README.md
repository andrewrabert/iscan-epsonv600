# Epson Perfection V600 Photo (GT-X820) — Rust Driver Specification

This specification documents the complete USB wire protocol, firmware upload format, hardware calibration algorithms, and host-side image reconstruction pipeline for the **Epson Perfection V600 Photo** (internal model **GT-X820**, USB `04b8:013a`), reverse engineered from:

- `libesintA1.so.2.0.1` (`iscan-plugin-gt-x820` 2.2.1, x86-64 ELF, SHA-256 `cd1e5e222282a246185220fe47b4cf1da77ea19bf00fab60914f29926c6d93d5`)
- `esfwA1.bin` (65,793-byte S1C33 device firmware, SHA-256 `3fde1787469c5cc3624743da6be2671ee297d07ba3fa8439d9d9408631cd8bc3`)
- The open-source `epkowa` SANE backend in this repository (`backend/`)

The specification is self-contained and designed for a **clean-room Rust reimplementation** talking directly over USB bulk endpoints (e.g., via `nusb` or `rusb`), completely replacing both `epkowa` and `libesintA1.so`. Only the 64 KiB device firmware blob (`esfwA1.bin`) is still required to boot the scanner's onboard S1C33 microcontroller after power-on.

---

## Document Index

| File | Scope |
|---|---|
| [01-firmware-and-usb-protocol.md](01-firmware-and-usb-protocol.md) | USB identification, `esfwA1.bin` binary structure & S1C33 firmware architecture, ROM bootloader upload protocol, and byte-for-byte `0x1B` / `0x1E` wire command reference |
| [02-hardware-control-and-timing.md](02-hardware-control-and-timing.md) | CCD sensor geometry, scan-mode resolution lookup tables, `stScanning_Param` / `stShift` / `stCCD_Time` / `stMotor_Control` layouts, 64-entry CCD timing sequencer compiler, motor kinematic ramp equations, and scan-start programming sequence |
| [03-calibration-and-shading.md](03-calibration-and-shading.md) | Flatbed (FBF), TPU Positive, TPU Negative (orange-mask balance), and Film Digital ICE (IR) calibration algorithms, AFE gain & SAR offset loops, TPU edge/fiducial alignment, shading capture filters, and dynamic bit-split shading RAM packing |
| [04-image-pipeline-and-esci.md](04-image-pipeline-and-esci.md) | USB bulk scan streaming (`+8` byte per-block trailer), 4-staggered / 2-staggered / 1-line CCD L2L deinterlacing ring buffers, despike, half-pixel FIR, 3-line streak & chroma filter, resampling, gamma LUT composition, and ESC/I compatibility reference |
| [05-timing-and-synchronization.md](05-timing-and-synchronization.md) | Hardware µs synchronization (TG clock ↔ line period ↔ motor step lockstep), exact host settling sleeps (`SYMBOL_511`/`562`/`675`/`496`), lamp warm-up state machine, busy polling, and 30s USB timeout requirements |
| [tables.json](tables.json) | Machine-readable JSON dump of every static `.rodata` lookup table extracted verbatim from `libesintA1.so.2.0.1` (ready for `build.rs` or `include_str!`) |

---

## Architectural Overview

### Legacy Stack vs. Direct Rust Driver

In the original Linux `iscan` stack:
```
SANE frontend -> libsane-epkowa.so (ESC/I commands) -> libesintA1.so (interpreter) -> USB Bulk IN/OUT -> esfwA1.bin (S1C33 MCU)
```

Crucial finding from reverse engineering: **`libesintA1.so` does not bit-bang raw ASIC registers.** Instead, `esfwA1.bin` runs on the scanner's onboard Seiko Epson S1C33 32-bit RISC microcontroller and exposes a compact, high-level **USB Bulk IN/OUT command protocol** (`0x1B <cmd>` and `0x1E <cmd>`). No USB control transfers (`int_init_with_ctrl`) are used at all — **100% of host↔scanner I/O is plain USB Bulk OUT / Bulk IN**.

A Rust reimplementation should bypass the ESC/I translation layer entirely and speak `0x1B`/`0x1E` directly to the scanner:

```
Rust CLI / SANE backend / library
  ├── usb.rs          — libusb/nusb Bulk IN/OUT + firmware upload (esfwA1.bin)
  ├── protocol.rs     — 0x1B / 0x1E wire commands & status polling
  ├── tables.rs       — static lookup tables loaded from tables.json
  ├── timing.rs       — stShift, CCD 64-entry TG compiler, motor kinematic ramps
  ├── calibrate.rs    — FBF, TPU (pos/neg), and IR (ICE) AFE/shutter/fiducial/shading
  └── pipeline.rs     — chunked bulk reader, L2L deinterlacer, FIR, streak filter, gamma
```

If SANE compatibility via `epkowa`'s interpreter plugin interface is ever desired, [04-image-pipeline-and-esci.md](04-image-pipeline-and-esci.md) also documents the complete `ESC`/`FS` state machine and exact `GT-X820` capability descriptors.

---

## Hardware Capabilities Summary (Epson Perfection V600 / GT-X820)

| Property | Value |
|---|---|
| USB VID:PID | `0x04B8:0x013A` (Seiko Epson Corp.) |
| USB Transport | Bulk OUT + Bulk IN only (no control transfers, no interrupt endpoint) |
| Firmware | `esfwA1.bin` (`EPSON   GT-X820         1.10`), 64 KiB S1C33 SRAM image @ `0x02000000` |
| Optical Sensor | 6400 dpi main-scan CCD (4-staggered @ 6400 dpi, 2-staggered @ 3200 dpi, 1-line @ ≤1600 dpi), 57,568 total CCD pixels @ 6400 dpi; BGR hardware readout order |
| Base / Optical Resolution | 6400 dpi main (`X`), 1600 dpi motor base (microstepped up to 9600 dpi sub `Y`) |
| Flatbed (FBF) Area | `8.50" × 11.70"` (`54,400 × 74,880` px @ 6400 dpi) |
| TPU Area | `2.70" × 9.54"` (`17,280 × 61,056` px @ 6400 dpi) |
| Supported Bit Depths | 1-bit (mono/threshold), 8-bit, 16-bit per channel (16-bit LE on wire) |
| Illumination Sources | FBF Main lamp (`0x01`), FBF Sub lamp (`0x08`), FBF Dual (`0x0A`), TPU Visible (`0x02`), TPU IR / Digital ICE (`0x04`/`0x06`) |
| Flatbed Main DPIs | `200, 400, 533, 600, 800, 1200, 1600, 3200, 6400` |
| Flatbed Sub DPIs | `200, 240, 320, 400, 600, 800, 1200, 1600, 3200, 4800, 6400` |
| TPU Visible Main DPIs | `100, 200, 300, 400, 600, 800, 1200, 1600, 3200, 6400` |
| TPU Visible Sub DPIs | `120, 240, 320, 400, 520, 800, 1200, 1600, 3200, 4800, 6400, 9600` |
| TPU IR (ICE) Main DPIs | `800, 1600, 3200` (sub DPI `800, 1600, 2400, 3200`) |

---

## End-to-End Lifecycle (Minimal Rust Driver Sequence)

1. **Open USB device (`04b8:013a`)** and claim bulk IN / bulk OUT endpoints.
2. **Firmware check & upload**:
   - Send `1B 03` → read 2-byte status `[s0, s1]`.
   - If `(s0 & 0x10) == 0`, upload `esfwA1.bin` payload (`file[0x100..0x10100]` + 8-bit sum byte) via `1B 06` and start MCU execution via `1B 16`, `0x80`.
3. **Session initialization**:
   - Poll `1B 03` until `(s0 & 0x42) == 0`.
   - Read current parameter block (`1E 53`, 42 bytes) and option unit type (`s1 & 0x07`: `1` = TPU attached, `2` = ADF, else FBF-only).
   - Send host RTC hour counter (`1E E1`, 6 bytes).
   - Read factory FBF EEPROM calibration (`1E 87 00`, 10 bytes).
4. **Configure scan parameters**:
   - Resolve `req_x_dpi`, `req_y_dpi`, source (FBF / TPU pos / TPU neg / TPU IR), color mode, bit depth against `tables.json` (`scan_x_tables`, `scan_y_tables`, `ccd_mode_geometry`).
   - Compute `stShift`, line widths, padding, motor step ratio `motor_num / motor_den`, and L2L buffer depths (querying `1E 97` for factory CCD color spacing when `y_dpi >= 3200`).
   - Build and upload 3 × 4096-entry 16-bit gamma LUTs (`1E 84` type `0x02` to `0x380000`, `0x382000`, `0x384000`).
5. **Pre-scan positioning & calibration**:
   - Turn on lamp (`1E A2`), wait ready.
   - If TPU: run edge detection (`SYMBOL_856`), lamp uniformity check (`SYMBOL_866`), optional fiducial mark alignment (`SYMBOL_863`/`862`/`861`), and switch to synchronized motor mode (`1E 25 03`).
   - Run AFE gain, electronic shutter / lamp PWM exposure, and 8-bit SAR optical-black offset calibration (`1E 31`, `1E 21`, `1E 22`, `1E 41`, `1E 47`).
   - Capture OB dark pedestal, 32-line peak-of-4-blocks white shading, and 16/64-line lamp-off dark shading (filtered by 49-tap hot-pixel-rejecting moving average); dynamically bit-pack into 16-bit shading RAM words.
6. **Program final scan & acquire image**:
   - Execute the `SYMBOL_807` hardware programming sequence (`1E 5A`, `1E 11`, `1E 31`, `1E 21` + `1E 84` type 7 TG table, `1E 22`, `1E 41`, `1E 42`, `1E 43`, `1E 84` type 6 shading table, `1E 84` type 5 motor ramp, `1E 01` motor move).
   - Send `1E 47` (`'G'`) to start scan.
   - Stream `total_hw_lines * raw_line_bytes + 8` bytes in chunks (`<= 51,200` bytes / `0xC800`), feeding each raw line through L2L deinterlacing → optional despike → half-pixel FIR → vertical streak/chroma filter → optional 2:1 X / IR zoom / 2-or-4-line Y moving average → color dropout/gray/binarization.
   - To cancel mid-scan: send `1E 18`, wait 1000 ms, read 1-byte status.

---

## Important Quirks & Dead Features in `libesintA1.so`

1. **`function_s_0` / `function_s_1` are unused on V600**: `function_s_0` unconditionally returns `0`, so `epkowa` never invokes the `function_s_1` horizontal sharpener.
2. **Print ICE (reflective `PICE`) and `INTPowerSavingMode` are unimplemented**: All `L2L_PICE_*`, `PICE_calibrate`, `Shading_Correction_PICE`, `Set_Subline`, and `INTPowerSavingMode` symbols are unresolved `UND` imports in `libesintA1.so.2.0.1`. Film Digital ICE (TPU IR, `option == 3`) *is* fully implemented.
3. **`0x1E 0x8A` driver bug (harmless)**: `libesintA1` (`SYMBOL_794`) accidentally writes byte 3 over byte 2 and leaves byte 3 uninitialized, but disassembly of `esfwA1.bin` (`0x020059ee`) confirms the firmware only reads bytes `[0..1]` as a `u16 LE` and ignores bytes `[2..3]`. A Rust implementation should simply send a clean `u32 LE` (`[lo, hi, 0, 0]`).
4. **Firmware checksum overwrite**: The trailing byte at offset `0x10100` in `esfwA1.bin` on disk is `0xF7`, whereas the 8-bit sum of the 65,536-byte payload `file[0x100..0x10100]` is `0xD8`. `libesintA1` **always recomputes and overwrites** the 65,537th byte with `sum(payload) & 0xFF` before transmitting. A Rust driver must do the same.
5. **V600-specific fixes from `iscan-epsonv600`**: `epkowa` historically clipped 6400 dpi full-area scans (`scan_width_limit = 31200` in `FS I` vs. `54400` actual max X at 6400 dpi) and filtered out 200/400/800/1600/3200/6400 dpi because it checked `res % 300 == 0`. A direct Rust driver avoids all `epkowa` limitations by using the actual hardware tables in `tables.json`.
