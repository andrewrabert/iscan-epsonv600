# 01 — Firmware (`esfwA1.bin`) & USB Wire Protocol

All multi-byte integer fields on the wire are **little-endian (LE)** unless explicitly stated otherwise.

---

## 1. USB Transport

- **USB Vendor ID**: `0x04B8` (Seiko Epson Corp.)
- **USB Product ID**: `0x013A` (GT-X820 / Perfection V600 Photo)
- **Endpoints**: Single USB Bulk OUT endpoint and single USB Bulk IN endpoint (interface 0).
- **Control transfers**: None. `libesintA1.so` only exports `int_init(fd, read_cb, write_cb)` (no `int_init_with_ctrl`).
- **Bulk read chunking**:
  - Command replies: read exact byte count in one bulk IN call.
  - Image & calibration data streams: read in chunks of at most **`0xC800` (51,200) bytes**.
  - Hardware RAM uploads (`0x1E 0x84`): write in chunks of at most **`0xFFF0` (65,520) bytes**.

---

## 2. Firmware Binary Format (`esfwA1.bin`)

- **Total file size**: `65,793` bytes (`0x10101`)
- **SHA-256**: `3fde1787469c5cc3624743da6be2671ee297d07ba3fa8439d9d9408631cd8bc3`
- **Target MCU**: **Seiko Epson S1C33** (32-bit little-endian RISC core, 16-bit instructions with `ext imm13` prefixes), loaded into scanner SRAM at base address **`0x02000000`**.

### File Layout

| File Offset | Length | Contents |
|---|---|---|
| `0x00000..0x000FF` | 256 (`0x100`) B | **`EDLA` container header** (skipped before USB upload):<br>• `[0x00..0x03]`: ASCII `"EDLA"` (`45 44 4C 41`)<br>• `[0x40..0x41]`: `0x0100` (header length = 256)<br>• `[0x44..0x47]`: `0x00010001` (`01 00 00 01` — payload+checksum length or version fields)<br>• `[0x4A..0x4B]`: `0x04B8` (Epson USB VID)<br>• `[0x4C..0x4F]`: `0x0001, 0x0001`<br>• All other header bytes are `0x00`. |
| `0x00100..0x100FF` | 65,536 (`0x10000`) B | **S1C33 SRAM image** (`0x02000000..0x0200FFFF`):<br>• `0x02000000`: 32-bit vector table (vec[0] reset = `0x02000400`, vec[7] = `0x020004BC`, vec[16..19] = ROM `0x00000700..0x00000748`, vec[20] = `0x020004FA`, default trap = `0x02000560`).<br>• `0x02000400..0x0200F46B`: executable code & read-only tables (`62,572` bytes used; `0x0200F46C..0x0200FFFF` padded with `0xFF`).<br>• `0x0200D5B4`: 28-byte identity string `"EPSON   GT-X820         1.10"`.<br>• `0x0200D5D8`: `0x1B` command jump table (62 entries, opcodes `0x03..0x40`).<br>• `0x0200D6D4`: `0x1E` command jump table (250 entries, opcodes `0x01..0xFA`). |
| `0x10100` | 1 B | File trailer byte (`0xF7` on disk — **overwritten** by uploader with `sum(payload) & 0xFF = 0xD8`). |

---

## 3. ROM Bootloader & Firmware Upload Protocol

Executed on device open (`esintA1_SYMBOL_514::esintA1_SYMBOL_643` + `esintA1_SYMBOL_523`, originally `USD.cpp`):

1. **Query boot status**:
   - Bulk OUT: `[0x1B, 0x03]`
   - Bulk IN (2 bytes): `[s0, s1]`
   - If `(s0 & 0x10) != 0`: **firmware is already running in SRAM** — skip steps 2–8.
2. **Prepare upload buffer** (`N = min(file_size - 0x100, 0x10001) = 0x10001 = 65537` bytes):
   - Copy `file[0x100 .. 0x100 + N - 1]` (65,536 bytes) into `buf[0 .. 0xFFFF]`.
   - Compute 8-bit wrapping sum:
     ```rust
     let sum: u8 = buf[..N - 1].iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
     buf[N - 1] = sum; // 0xD8 for esfwA1.bin
     ```
3. **Enter download mode**:
   - Bulk OUT: `[0x1B, 0x06]`
   - Bulk IN (1 byte): expect `0x06` (`ACK`).
4. **Send total byte count (payload + checksum)**:
   - Bulk OUT (4 bytes): `N.to_le_bytes()` (`[0x01, 0x00, 0x01, 0x00]` for `0x00010001`).
5. **Send firmware payload**:
   - Bulk OUT (`N - 1` = 65,536 bytes): `buf[0 .. 0x10000]`.
6. **Send checksum byte**:
   - Bulk OUT (1 byte): `[buf[N - 1]]` (`[0xD8]`).
   - Bulk IN (1 byte): expect `0x06` (`ACK`).
7. **Jump to SRAM firmware**:
   - Bulk OUT: `[0x1B, 0x16]`
   - Bulk IN (1 byte): expect `0x06` (`ACK`).
   - Bulk OUT: `[0x80]`
   - Bulk IN (1 byte): expect `0x06` (`ACK`).
8. **Verify firmware active**:
   - Bulk OUT: `[0x1B, 0x03]` → Bulk IN (2 bytes): verify `(s0 & 0x10) != 0`.

---

## 4. Wire Protocol Framing

Every command sent to `esfwA1.bin` begins with a 2-byte header:
- **`[0x1B, opcode]`** (`ESC` prefix) — status, identity, reset, and raw 24-bit memory/register I/O.
- **`[0x1E, opcode]`** (`RS` prefix) — all scanner control, motor, CCD, AFE, lamp, RAM table, calibration, and scan commands.

Commands marked **Header ACK = Yes** return a single `0x06` (`ACK`) byte immediately after the 2-byte header before any payload bytes are written. Commands that write a payload also return a final 1-byte status (`0x06` = ACK, `0x15` = NAK) unless noted otherwise.

### Ready Polling Helper (`wait_ready` / `SYMBOL_501`)
```rust
loop {
    let [s0, _s1] = cmd_status()?; // 1B 03 -> 2B
    if (s0 & 0x42) == 0 {
        break;
    }
}
```

### Status Byte Bitmasks (`1B 03` → `[s0, s1]`, verified in `esfwA1.bin @ 0x020044D6`)

- **`s0` (system status)**:
  - `0x80` (bit 7): Fatal / hardware error (OR'd from firmware error flags `0x548 & 0x80` and `0x550 & 0x15`)
  - `0x40` (bit 6): Busy / command executing (polled with `0x42`)
  - `0x10` (bit 4): Firmware running in SRAM (always set by `esfwA1.bin`)
  - `0x02` (bit 1): Motor/mechanical busy (polled with `0x42`)
  - `0x01` (bit 0): Lamp warming up
- **`s1` (option unit status, firmware RAM `0x00000520`)**:
  - `s1 & 0x07`: Attached option type — **`1` = TPU attached**, **`2` = ADF attached**, other = flatbed only
  - `s1 & 0x03`: Non-zero indicates an option unit is installed
  - `s1 & 0x80`: ADF paper empty (ADF only)
  - `s1 & 0x20`: ADF cover closed (inverted; ADF only)
  - `s1 & 0x10`: ADF paper jam (ADF only)

---

## 5. Complete `0x1B` Command Reference

All 10 opcodes in `esfwA1.bin`'s `0x1B` jump table (`0x0200D5D8`, plus ROM-only `0x1B 0x06`):

| Opcode | FW Handler | Header ACK | Host → Device Payload | Device → Host Response | Semantics |
|---|---|---|---|---|---|
| `1B 03` | `0x020044D6` | No | None | 2 B: `[s0, s1]` | Query scanner & option status (see bitmasks above). |
| `1B 06` | *(ROM)* | Yes | `u32 LE len` + `len` bytes | 1 B `0x06` | ROM bootloader firmware upload (see §3). |
| `1B 13` | `0x02004530` | No | None | 28 B (`0x1C`) | Read firmware identity string: `"EPSON   GT-X820         1.10"` (`[0..7]` vendor, `[8..23]` model, `[24..27]` version). |
| `1B 16` | `0x02005DE6` | Yes | 1 B `[0x80]` | 1 B `0x06` | Start/restart uploaded firmware. |
| `1B 20` (`' '`) | `0x020031FC` | Yes | 4 B: `u24 LE addr`, `u8 val` | 1 B status | Write 8-bit value to 24-bit scanner address space. |
| `1B 21` (`'!'`) | `0x0200322A` | Yes | 5 B: `u24 LE addr`, `u16 LE val` | 1 B status | Write 16-bit LE value to 24-bit address. |
| `1B 22` (`'"'`) | `0x02003262` | Yes | 7 B: `u24 LE addr`, `u32 LE val` | 1 B status | Write 32-bit LE value to 24-bit address. |
| `1B 23` (`'#'`) | `0x020032A6` | Yes | 3 B: `u24 LE addr` | 1 B `u8` | Read 8-bit value from 24-bit address. |
| `1B 24` (`'$'`) | `0x020032D4` | Yes | 3 B: `u24 LE addr` | 2 B `u16 LE` | Read 16-bit LE value from 24-bit address. |
| `1B 25` (`'%'`) | `0x02003308` | Yes | 3 B: `u24 LE addr` | 4 B `u32 LE` | Read 32-bit LE value from 24-bit address. Used on `0x37F844` to read carriage position when no TPU (`this[0x648c] != 0`). |
| `1B 40` (`'@'`) | `0x02003348` | Yes | None | None (header ACK only) | Reset scanner hardware & firmware state. |

---

## 6. Complete `0x1E` Command Reference

Every `0x1E` command invoked by `libesintA1.so` (all cross-verified against `esfwA1.bin`'s dispatch table at `0x0200D6D4`):

### 6.1 Motor & Carriage Commands

| Opcode | FW Handler | Header ACK | Host → Device Payload | Device → Host Response | Semantics |
|---|---|---|---|---|---|
| `1E 01` | `0x02003418` | Yes | **12 B** (`stMotor_Control`):<br>`[0..3]` `u32 total_steps`<br>`[4..5]` `u16 lead_in_steps`<br>`[6..7]` `u16 accel_idx_max`<br>`[8..9]` `u16 decel_idx_max`<br>`[10]` `u8 flags`<br>`[11]` `0x00` | 1 B status | Configure stepper motor motion profile (see Doc 02 §5). |
| `1E 04` | `0x020024A0` | No | None | 1 B status | Poll firmware auto-cal/motor status: `0x02`=busy, `0x03`=error, `0x01`=retry, `0x00`=done. |
| `1E 05` | `0x0200453E` | Yes | None | None (ACK only) | Execute configured slew move (`1E 01` + ramp `1E 84` type `0x05`). Sleep move duration + margin, then `wait_ready()`. |
| `1E 25` (`'%'`) | `0x020049A4` | Yes | **1 B** `motor_sel` | 1 B status | Select active stepper motor(s): `0x00`=FBF carriage, `0x02`=TPU carriage, `0x03`=synchronized FBF+TPU. |
| `1E 86` | `0x020059C0` | No | None | **4 B**: `[0..1] u16 fbf_pos`, `[2..3] u16 tpu_pos` | Read current FBF and TPU carriage step counters (used when TPU is installed). |
| `1E 89` | `0x02005A18` | No | None | **4 B**: `u32` (low `u16` from FW `0x61E`) | Read stored TPU carriage home/calibration offset. |
| `1E 8A` | `0x020059EE` | Yes | **4 B**: `u32` (FW reads `[0..1]` as `u16` into `0x61E`, ignores `[2..3]`) | 1 B status | Set TPU carriage home/calibration offset (`SYMBOL_794`). |
| `1E FA` | `0x020030E8` | Yes | None | None (ACK only) | Return FBF main carriage to home sensor. |

### 6.2 CCD, AFE, Lamp & Scan Configuration Commands

| Opcode | FW Handler | Header ACK | Host → Device Payload | Device → Host Response | Semantics |
|---|---|---|---|---|---|
| `1E 11` | `0x020035AA` | Yes | **1 B**: `ccd_mode_idx \| (high_speed ? 0x80 : 0)` | 1 B status | Select CCD optical binning mode (`0..5` or `6..11`). `high_speed = is_fbf && req_x_dpi <= 1600`. |
| `1E 21` (`'!'`) | `0x020035D8` | Yes | **26 B (`0x1A`)**:<br>`[0..2]` `u24 line_period_us`<br>`[3..5]` `u24 sh_r_us`<br>`[6..8]` `u24 sh_g_us`<br>`[9..11]` `u24 sh_b_us`<br>`[12..25]` `14 × 0x00` | 1 B status | Program CCD integration/shutter times. Always followed by `1E 84` type `0x07` (256 B TG table) if changed. |
| `1E 22` (`'"'`) | `0x02003698` | Yes | **12 B (`0x0C`)**:<br>`[0..2]` `u24 lamp1_pwm`<br>`[3..5]` `u24 lamp2_pwm`<br>`[6..8]` `u24 tpu_pwm`<br>`[9]` `u8 lamp_mode` (`0`, `1`, or `4`)<br>`[10]` `u8 high_speed` (`0`/`1`)<br>`[11]` `u8 pice_flag` (`0`/`1`) | 1 B status | Program lamp/LED PWM on-times. |
| `1E 31` (`'1'`) | `0x020038B0` | Yes | **12 B (`0x0C`)**:<br>`[0..1]` `u16 offset_R`<br>`[2..3]` `u16 offset_G`<br>`[4..5]` `u16 offset_B`<br>`[6..7]` `0x00, 0x00`<br>`[8..10]` `u8 gain[R, G, B]` (`0..63`)<br>`[11]` `0x00` | 1 B status | Program AFE (ADC) offsets and PGA gain indices (`stADC`). |
| `1E 41` (`'A'`) | `0x02003B5A` | Yes | **22 B (`0x16`)** (see Doc 02 §6.1) | 1 B status | Master ASIC scan window, line count, bit depth, scaling, motor ratio, and shading register configuration. |
| `1E 42` (`'B'`) | `0x02003DC2` | Yes | **24 B (`0x18`)**:<br>`[0..5]` `3× u16 white_min[R,G,B]`<br>`[6..17]` `6× u16 dark_min[Re,Ro,Ge,Go,Be,Bo]`<br>`[18..23]` `3× u16 pice_white_min[R,G,B]` (0 for non-PICE) | 1 B status | Program hardware shading black/white pedestals (zeroed unless `scan_type ∈ {0x05, 0x16, 0x1B, 0x2D}`). |
| `1E 43` (`'C'`) | `0x02003E72` | Yes | **18 B (`0x12`)**:<br>`[0..5]` `3× u16 gain_set1[R,G,B]`<br>`[6..11]` `3× u16 gain_set2[R,G,B]`<br>`[12..17]` `3× u16 gain_pice[R,G,B]` (0 for non-PICE) | 1 B status | Program hardware shading target gain multipliers (`0x8000` = 1.0×; FBF default `0x7809, 0x79EC, 0x7AF2`). |
| `1E 5A` (`'Z'`) | `0x02003F14` | Yes | **4 B**:<br>`[0]` `0x00` (cal) or `gamma_mode - 2` (`1` or `2` for main scan)<br>`[1..3]` `(gamma_code[R,G,B] - 10) / 5` (`0`, `1`, or `2`) | 1 B status | Program hardware gamma/exposure scaling mode. |

### 6.3 Scan Acquisition & Cancel Commands

| Opcode | FW Handler | Header ACK | Host → Device Payload | Device → Host Response | Semantics |
|---|---|---|---|---|---|
| `1E 47` (`'G'`) | `0x020045CE` | No | None (call `wait_ready()` first) | **Bulk IN stream**: blocks of `block_lines` lines (`1E 41[18..19]`), **each block followed by an 8-byte hardware trailer** (read in `<= 0xC800` chunks) | Start image / calibration scan. Every block (`block_lines` lines, plus the final partial block) ends with an 8-byte hardware status trailer (`rem_len - 4` saved as status). |
| `1E 48` (`'H'`) | `0x0200482C` | No | None (call `wait_ready()` first) | **Bulk IN stream**: same per-block `block_lines * line_bytes + 8` framing | Start fast-mode scan (used only when `SYMBOL_496` fast-preview preset is active). |
| `1E 18` | `0x02004D86` | No | None | 1 B status (after **1000 ms** sleep) | Cancel active scan and stop carriage. |
| `1E 68` (`'h'`) | `0x02004936` | No | After 1 B read `v`: **1 B** `out = (v == 0 ? 1 : 0)` | 1 B `v` before OUT; if `out==1` sleep **2000 ms**, then 1 B final status | Fast-preview hardware mode toggle (used only by `SYMBOL_496`). |

### 6.4 Device SRAM / Table Read & Write (`1E 83` & `1E 84`)

Both commands begin with an **8-byte header**: `[u8 type, u32 LE addr, u24 LE byte_len]`.

- **`1E 83`** (`0x02003F50`, Header ACK = Yes): writes 8-byte header, then reads `byte_len` bytes.
- **`1E 84`** (`0x020040FA`, Header ACK = Yes): writes 8-byte header, then writes `byte_len` bytes in chunks of at most **`0xFFF0` (65,520) bytes**, then reads 1-byte status (`!= 0x15` NAK).

#### Complete SRAM Target Map

| `type` | `addr` | Size | Direction | Contents |
|---|---|---|---|---|
| `0x02` | `0x00380000` (R), `0x00382000` (G), `0x00384000` (B) | `0x2000` B (`4096 × u16`) | W (`SYMBOL_783`), R (`SYMBOL_537`) | 4096-entry 16-bit hardware gamma LUTs |
| `0x03` | `0x021FFC00` (R), `0x021FFD00` (G), `0x021FFE00` (B) | `0x0100` B (`256 × u8`) | W (`SYMBOL_574`), R (`SYMBOL_536`) | 256-entry user gamma tables |
| `0x05` | `0x02010000` | `2 × N` B (`u16[]`) | W (`SYMBOL_511`, `807`) | Stepper motor ramp step-period table (µs) |
| `0x06` | `0x02011000` | `2 × samples` B (`u16[]`) | W (`SYMBOL_791`) | Dynamically bit-packed dark+white shading LUT |
| `0x07` | `0x00000000` | `0x0100` B (`64 × u32`) | W (`SYMBOL_782`) | 64-entry compiled CCD Timing Generator (TG) table |
| `0x09` | arbitrary | arbitrary | R (`SYMBOL_543`), W (`SYMBOL_544`) | Generic EEPROM / diagnostic memory access |

### 6.5 Lamp, Status, Calibration EEPROM & Misc Commands

| Opcode | FW Handler | Header ACK | Host → Device Payload | Device → Host Response | Semantics |
|---|---|---|---|---|---|
| `1E 45` (`'E'`) | `0x02004DAE` | Yes | **1 B** error code (`0x01`=TPU lamp dark, `0x10`=cal/lock err, `0x20`=lamp/obstruction) | 1 B status | Report host-detected calibration error to firmware. |
| `1E 46` (`'F'`) | `0x0200203C` | Yes | **12 B**: `[b0, 0x00, u24 ccd_period, 7×0x00]` | 1 B status (then poll `1E 04`) | Unused firmware-side auto-cal trigger (`SYMBOL_578`). |
| `1E 53` (`'S'`) | `0x0200524E` | No | None | **42 B (`0x2A`)** | Read firmware-stored 42-byte `stESC_CMD` parameter block. |
| `1E 57` (`'W'`) | `0x020053CE` | Yes | **42 B (`0x2A`)** | 1 B status | Write 42-byte `stESC_CMD` parameter block to firmware. |
| `1E 65` (`'e'`) | `0x02004EA4` | No | None | **1 B** flags | Extended cover/lock status (`0x10`=fatal/lock, `0x02`=TPU cover/err). |
| `1E 76` (`'v'`) | `0x02004EB8` | No | None | **46 B (`0x2E`)** | Read 46-byte extended firmware version info. |
| `1E 77` (`'w'`) | `0x02005998` | Yes | None | None (ACK only) | Trigger lamp warm-up. |
| `1E 85` | `0x020049C6` | No | None | **1 B** button code (`0..4`) | Read front-panel push-button state. |
| `1E 87` | `0x02004A18` | Yes | **1 B** bank (`0x00`=FBF, `0x01`=TPU) | Bank `0`: **10 B** (`u8 valid`, `u8 rsv`, `4×u16`: `[0]`=signed-mag X home offset)<br>Bank `1`: **18 B** (`u8 valid`, `u8 pad`, `8×u16` TPU fiducial marks) | Read factory / stored EEPROM geometry calibration. |
| `1E 88` | `0x02004B3C` | Yes | **18 B**: `[u8 valid, 0x00, 4×u16 left_mark, 4×u16 right_mark]` | 1 B (`0x06` ACK) | Persist measured TPU fiducial marks to device. |
| `1E 92` | `0x02003954` | No | None | **16 B**: `[0..5] 3×u16 off`, `[6..7] rsv`, `[8..10] 3×u8 gain`, `[11..15] rsv` | Read current active AFE offset/gain registers. |
| `1E 93` | `0x020039DA` | Yes | **1 B** preset ID (`0, 2, 3, 4`) | **16 B**: `[0..5] 3×u16 off`, `[6..7] rsv`, `[8..10] 3×u8 gain`, `[11..14] u32 exp_time`, `[15] rsv` | Read firmware fast-calibration preset cache. |
| `1E 96` | `0x02005A9C` | Yes | **28 B** (`7× u32`) | 1 B status | Write factory CCD color line-spacing table. |
| `1E 97` | `0x02005BD2` | No | None (call `wait_ready()` first) | **28 B** (`7× u32`) | Read factory CCD color line-spacing table (values in `0.01` lines @ 1600 dpi, nominal `4000` = `40.00`; valid range `[3900, 4100]`). |
| `1E A1` | `0x020044BE` | No | None | **1 B** (mask `& 0x13`) | Query current lamp & cover status. |
| `1E A2` | `0x02004312` | Yes | **1 B** lamp command:<br>`0x00`=FBF off, `0x01`=FBF main on, `0x02`=TPU on, `0x03`=TPU off, `0x04`=IR0 on, `0x05`=IR0 off, `0x06`=IR1 on, `0x07`=IR1 off, `0x08`=FBF sub on, `0x09`=FBF sub off, `0x0A`=FBF dual on, `0x0B`=FBF dual off | 1 B status | Control flatbed, TPU, and IR illumination sources. |
| `1E A8` | `0x02005A3C` | No | None | **13 B (`0x0D`)** (see Doc 03 §2.2) | Read factory lamp-intensity reference calibration record. |
| `1E B0` | `0x02005558` | No | None | **28 B**: `4×u32` exposures + `3×u16` gain_idx + `3×u16` offsets | Read AFE/exposure telemetry. |
| `1E CE` | `0x02003140` | Yes | None | None (ACK only) | Vendor diagnostic control command. |
| `1E D4`/`D6` | `0x02005156` | Yes | 1 B subcmd (`0x00`/`0x01`/`0x02`) | Diagnostic header/data | Diagnostic pass-through (`ESC 0xD4..0xD6`). |
| `1E DE` | `0x020050E4` | Yes | 1 B param | 1 B status | Vendor control byte. |
| `1E E1` | `0x02004BD0` | Yes | **6 B**: `[0x0B, 0x00, u32 LE hours]` | 1 B status | Set scanner RTC hour counter (`hours = ((unix_ts - 0x3C26700) % 0x7861F80) / 3600 + 24`, epoch 2002-01-01, 4-year wrap). |
| `1E E2` | `0x02004CC6` | Yes | **2 B** `u16 LE` | **4 B** response | Query diagnostic counter / telemetry. |
