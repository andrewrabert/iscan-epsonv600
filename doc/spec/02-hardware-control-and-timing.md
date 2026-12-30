# 02 — Hardware Geometry, Timing Compiler & Motor Control

All static lookup tables referenced in this document are extracted verbatim in [tables.json](tables.json).

---

## 1. CCD Sensor Geometry (`ccd_mode_geometry` / `SYMBOL_825`)

The GT-X820 / V600 uses a **6400 dpi optical CCD** with 6 hardware binning modes (`ccd_mode_idx = 0..5` for color, `6..11` identical for mono; sent in `1E 11`). All pixel counts below are in pixels at that mode's optical horizontal DPI (`6400 / divisor`):

| `ccd_mode_idx` | HW X DPI | `divisor` | `ob_start` | `ob_width` | `fbf_start` | `fbf_width` (8.50") | `tpu_start` | `tpu_width` (2.70") | `total_ccd_pixels` | Physical Stagger Topology |
|---|---|---|---|---|---|---|---|---|---|---|
| `0` / `6` | 6400 | 1 | 200 | 192 | 1684 | 54400 | 18932 | 17280 | 57568 | **4-staggered** (`1/80"` + `1/400"`) |
| `1` / `7` | 3200 | 2 | 100 | 96 | 842 | 27200 | 9466 | 8640 | 28784 | **2-staggered** (`1/400"`) |
| `2` / `8` | 1600 | 4 | 61 | 48 | 431 | 13600 | 4743 | 4320 | 14408 | Non-staggered (1-line) |
| `3` / `9` | 800 | 8 | 32 | 16 | 215 | 6800 | 2371 | 2160 | 7208 | Non-staggered (1-line) |
| `4` / `10` | 533 | 12 | 21 | 8 | 144 | 4533 | 1581 | 1440 | 4808 | Non-staggered (1-line) |
| `5` / `11` | 400 | 16 | 16 | 9 | 107 | 3400 | 1185 | 1080 | 3616 | Non-staggered (1-line) |

**High-speed clock predicate (`high_speed` / `SYMBOL_489`)**:
```rust
let high_speed: bool = is_fbf && req_x_dpi <= 1600;
```
When `high_speed == true`, the CCD timing generator runs at **3.333 MHz** (`10/3` ticks/µs) instead of **2.0 MHz** (`2` ticks/µs), and `1E 11` sets bit 7 (`ccd_mode_idx | 0x80`).

---

## 2. Scan Resolution & Mode Table Lookup (`SYMBOL_797`, `SYMBOL_482`, `SYMBOL_480`)

### 2.1 Group Index Selection (`group ∈ 0..5`)
Each `scan_x_tables` and `scan_y_tables` entry in `tables.json` has **6 groups**:
```rust
let base_group = if scan_speed_mode == 1 { 3 } else { 0 };
// Exception for tpu_ir (SYMBOL_715 / 835): base_group = if tpu_ir_mode6 == 0 { 0 } else { 3 };
let color_offset = if hw_bpp == 1 {
    2
} else if esc_color_mode == 0x12 || esc_color_mode == 0x13 {
    0 // RGB color
} else {
    1 // Grayscale / dropout
};
let group = base_group + color_offset; // 0..5
```

### 2.2 Table Selection by Source
| Source | X Table (`scan_x_tables`) | Y Table (`scan_y_tables`) |
|---|---|---|
| Flatbed (FBF) | `fbf_SYMBOL_714` (6 × 9 rows) | `fbf_a_SYMBOL_834` (6 × 12 rows; falls back to `fbf_b_SYMBOL_836` for `2400` dpi — `SYMBOL_834` duplicates `3200` in slot 8 and `SYMBOL_797`'s `!= 9600` loop overruns into adjacent `SYMBOL_836`!) |
| TPU Positive (`film_type == 0`) | `tpu_pos_SYMBOL_717` (6 × 10 rows) | `tpu_pos_SYMBOL_838` (6 × 13 rows) |
| TPU Negative (`film_type == 1`) | `tpu_neg_SYMBOL_716` (6 × 10 rows) | `tpu_neg_SYMBOL_837` (6 × 13 rows) |
| TPU IR / ICE (`option == 3`) | `tpu_ir_SYMBOL_715` (6 × 3 rows) | `tpu_ir_SYMBOL_835` (6 × 4 rows) |

Look up the row matching `req_x_dpi` in the X table and `req_y_dpi` in the Y table:
- From X row:
  - `hw_x_dpi` (`400, 533, 800, 1600, 3200, 6400`) → maps to `ccd_mode_idx` (`5, 4, 3, 2, 1, 0`)
  - `hw_x_scale` (ASIC horizontal scaling ×100,000: `100000, 75000, 50000, 37500, 25000, 12500, 6250, 3125`)
  - `sw_x_scale` (`100000` = 1:1, `50000` = software 2:1 box downsample via `SYMBOL_846`)
  - `tpu_sh_min`, `tpu_sh_max`, `tpu_exp_max` (rounded up to multiple of `period_quantum` for TPU shutter bounds)
  - `gain_default[3]`, `gain_min[3]`, `gain_max[3]` (initial/min/max AFE gain indices `0..63`)
- From Y row:
  - `line_period_us = line_times_ccd_5_to_0[5 - ccd_mode_idx]`
  - `motor_num`, `motor_den` (exact ratio `req_y_dpi / 1600` in lowest terms; see `SYMBOL_805` fallback below)
  - `period_quantum` (`Q = DAT_003587e0`, alignment multiple for all CCD line period updates)

**Arbitrary Y DPI fallback (`SYMBOL_805`)**: For calibration passes or non-table Y DPIs:
```rust
let g = gcd(req_y_dpi, 1600);
let motor_num = (req_y_dpi / g) as u8;
let motor_den = (1600 / g) as u8;
```

### 2.3 Horizontal Window, Pixel Alignment & Byte Strides (`SYMBOL_482`)

1. **Software X expansion**:
   - Let `eff_width = alt_x_width` (if TPU IR with fiducial scaling) else `x_width`.
   - `pre_sw_width = if sw_x_scale == 50000 { eff_width * 2 } else { eff_width }`.
2. **ASIC hardware capture alignment (`aligned_px` / `DAT_003576e8`)**:
   - Alignment quantum `A`:
     - `hw_x_scale == 37500` → `A = 384` (`0x180`)
     - `hw_x_scale == 75000` → `A = 192` (`0xC0`)
     - `hw_bpp == 1` → `A = 128` (`0x80`)
     - otherwise → `A = 16` (`0x10`)
   - `aligned_px = ((pre_sw_width + A - 1) / A) * A`.
3. **CCD optical pixel span (`hw_ccd_px` / `esintA1_SYMBOL_773`)**:
   - If `ccd_mode_idx == 0`: `hw_ccd_px = aligned_px`.
   - Else: `hw_ccd_px = (aligned_px * 100_000) / hw_x_scale`.
4. **CCD optical start pixel (`hw_start_px` / `DAT_00357754`)**:
   - Start from `base = ccd_mode_geometry[ccd_mode_idx].fbf_start` (FBF) or `.tpu_start` (TPU).
   - If factory FBF EEPROM (`1E 87 00`) has `valid == 1`, apply signed-magnitude X offset `eeprom_x_off` (`sign = bit 15`, `mag = eeprom_x_off & 0x7FFF`): add/subtract `mag / divisor` (`divisor ∈ {1, 2, 4, 8, 12, 16}`).
   - If TPU IR: apply signed-magnitude `alt_x_offset_delta` from fiducial alignment (`SYMBOL_861`).
   - Add (or subtract if `flags_28 & 0x04`) scaled scan `x_offset`: `(x_offset * hw_x_dpi) / req_x_dpi`.
5. **Minimum line period clamp (`min_line_time_us` / `DAT_003587e4`)**:
   - `end_px = max(hw_start_px + hw_ccd_px, ccd_mode_geometry[ccd_mode_idx].total_ccd_pixels)`
   - `min_line_time_us = if !is_tpu && high_speed { (end_px * 3) / 10 + 184 } else { (end_px >> 1) + 200 }`
   - In FBF mode, increment `line_period_us` by `period_quantum` until `line_period_us >= min_line_time_us`.
6. **Line byte widths**:
   - `raw_usb_line_bytes` (`DAT_00357710`): `(aligned_px * 3 * hw_bpp) >> 3` (always 3 channels from hardware in color/dropout; 1 channel if hardware mono)
   - `l2l_buf_line_bytes` (`DAT_00357714`): `(pre_sw_width * ch * hw_bpp) >> 3`
   - `post_sw_line_bytes` (`DAT_00357718`): `(eff_width * ch * hw_bpp) >> 3`
   - `host_out_line_bytes` (`DAT_0035771c`): `(x_width * out_ch * out_bpp) >> 3`
7. **FIR & Streak-Filter Enable Flags**:
   - `fir_mode` (`DAT_00357738`): `2` if `hw_x_dpi ∈ {6400, 3200}` or `(hw_x_dpi == 1600 && req_x_dpi == 1600)` or `is_tpu_ir`; else `0`.
   - `pass2_chroma_smooth` (`DAT_00357730`): `1` for TPU `req_x_dpi >= 1600`, or FBF `req_x_dpi >= 400` / `>= 800`.
   - Streak thresholds `thresh_R/G/B` loaded from `streak_filter_thresholds` (`SYMBOL_627..634`) in `tables.json`.

### 2.4 Vertical Line Count & Motor Target Step (`SYMBOL_480`)
- **Total hardware scan lines** (`total_hw_lines` / `DAT_0035775c`):
  - `base_lines = y_lines + l2l_max_depth` (where `l2l_max_depth` is `DAT_00357640` for `ccd_mode==0`, else `DAT_0035758c`; see Doc 04 §2).
  - Pad up to a multiple of `motor_num`:
    ```rust
    let pad = (motor_num as u32 - (base_lines % motor_num as u32)) % motor_num as u32;
    let total_hw_lines = base_lines + pad; // discard `pad` trailing lines at end of scan
    ```
- **Target absolute motor step** (`target_y_step` / `DAT_0035779c`):
  - Base home-to-glass offset: **`0x041C` (`1052`)** for FBF, **`0x01D7` (`471`)** for TPU.
  - `delta = (y_offset * motor_den as u32) / motor_num as u32 + (if option == 3 { ir_y_offset } else { 0 })`.
  - `target_y_step = if flags_28 & 0x08 != 0 { base - delta } else { base + delta }`.

---

## 3. `stShift` Structure & Fast-Dump Clocking (`SYMBOL_469..474`)

`stShift` (68 bytes = `0x44`; 6 slots in `esintA1_SYMBOL_820` — slot `[0]` offset cal, `[1]` gain/shutter cal, `[2]` OB pedestal, `[3]` main scan & white shading, `[5]` TPU white shading):

```rust
#[repr(C)]
struct StShift {
    lamp_on_max: u32,      // +0x00: ccd_period - 200
    min_active_time: u32,  // +0x04: min_line_period - margin (184 or 200)
    min_line_period: u32,  // +0x08: aligned minimum valid CCD line period
    _reserved: u32,        // +0x0C
    start_pixel: u16,      // +0x10: sent in 1E 41 [0..1]
    end_pixel: u16,        // +0x12: sent in 1E 41 [2..3]
    shutter_base: u32,     // +0x14: base offset from SYMBOL_473 (0 otherwise)
    ccd_period: u32,       // +0x18: -> stCCD_Time.line_period_us (1E 21 [0..2])
    shutter_r: u32,        // +0x1C: -> stCCD_Time.sh_r_us (1E 21 [3..5])
    shutter_g: u32,        // +0x20: -> stCCD_Time.sh_g_us (1E 21 [6..8])
    shutter_b: u32,        // +0x24: -> stCCD_Time.sh_b_us (1E 21 [9..11])
    ratio_r: u32,          // +0x28: exposure/gain ratio (default 10)
    ratio_g: u32,          // +0x2C
    ratio_b: u32,          // +0x30
    tg_pulse_start: u32,   // +0x34: -> stCCD_Time.led_t3_us
    tg_pulse_end: u32,     // +0x38: -> stCCD_Time.led_t4_us
    dump_end: u32,         // +0x3C: -> stCCD_Time.led_off_us (fast-dump end)
    dump_start: u32,       // +0x40: -> stCCD_Time.led_on_us  (fast-dump start)
}
```

### Fast-Dump Calculation (`SYMBOL_470` / `471` / `472`)
Let `Q = period_quantum` (default `0x80`), `align_up(x, Q) = ((x + Q - 1) / Q) * Q`, and margin `M = if high_speed { 184 } else { 200 }` (`472` always uses `200`).
- **Low-res modes (`ccd_mode_idx >= 2` and not `6, 7`)**:
  - No fast-dump (`dump_start = 0`, `dump_end = 0`), `start_pixel = x_start`, `end_pixel = x_start + width`.
  - `min_line_period = align_up(((total_ccd_pixels + 1) >> 1) + M, Q)`.
- **High-res modes (`ccd_mode_idx ∈ {0, 6}` → `div = 4`; `ccd_mode_idx ∈ {1, 7}` → `div = 2`)**:
  - If `x_start < 501` (`0x1F5`):
    - `u_lead = 0`, `active = x_start + 80 + width`, `start_pixel = x_start`, `end_pixel = x_start + width`.
  - Else (`x_start >= 501`):
    - `u_lead = (((x_start - 80) / div) / 24) * 24 >> 1`
    - `rem = (x_start - 80) - 2 * div * u_lead`
    - `active = rem + 160 + width`
    - `start_pixel = rem + 80 + 2 * u_lead`, `end_pixel = start_pixel + width`.
  - `mut mid = (active + 1) >> 1`; if `ccd_mode_idx ∈ {0, 6}` and `mid % 2 == 1`, `mid += 1` (rounded up to even).
  - `dump_end = mid + M + u_lead`; `dump_start = if u_lead != 0 { u_lead + M } else { 0 }`.
  - `min_line_period = align_up(M + mid + (((total_ccd_pixels - active) / div) >> 1), Q)`.
- `SYMBOL_470` sets `ccd_period = min_line_period`; `SYMBOL_471`/`472` accept an explicit `ccd_period` argument.
- `SYMBOL_469` sets simple non-fast-dump timing with explicit `ccd_period` (`dump_start = dump_end = 0`).

### TPU Negative Film Shutter Expansion (`SYMBOL_473`)
Given per-channel calibrated shutters `(R, G, B)`:
- `s_max = max(R, G, B)`, `s_min = min(R, G, B)`.
- `(div, pad)` = `(4, 24)` for modes `{0, 6}`, `(2, 24)` for `{1, 7}`, `(1, 1)` otherwise.
- `half_read = ((total_ccd_pixels + pad) / div) >> 1`.
- `span`: starts at `max(s_max, half_read)` (when `s_min <= half_read`); if `s_min < half_read`, extends by `half_read - s_min` (or `(s_max + half_read) - s_min` if `s_max < half_read`).
- `base_t = s_max + stShift.ccd_period`; `tpu_lamp_pwm = base_t`.
- `new_period = align_up(stShift.ccd_period + span + 400, Q)`.
- `stShift.ccd_period = new_period`, `shutter_base = new_period - span - 400`.
- `shutter_r = base_t - R`, `shutter_g = base_t - G`, `shutter_b = base_t - B`.
- `tg_pulse_start = base_t - s_max - 2`, `tg_pulse_end = base_t - s_min + 102` (`0x66`).

---

## 4. 64-Entry CCD Timing Generator (TG) Compiler (`SYMBOL_597` & `SYMBOL_596`)

Every time `stCCD_Time` changes (`1E 21`), the host compiles a **64 × `u32 LE` (256-byte)** event schedule and uploads it via **`1E 84` (`type = 0x07`, `addr = 0`, `len = 0x100`)**.

Each entry packs `event_word = flags | (tick & 0x003FFFFF)` (unused slots = `0xFFFF_FFFF`).

| Parameter | `SYMBOL_597` (`high_speed == true`, 3.333 MHz) | `SYMBOL_596` (`high_speed == false`, 2.0 MHz) |
|---|---|---|
| Time-to-tick `T(us)` | `(us * 10) / 3` | `us * 2` |
| Channel pulse end `T_end(us)` | `(us * 10 + 1000) / 3` (+100 µs) | `us * 2 + 200` (+100 µs) |
| Seed entries `[0..2]` | `{0x00000000, 0}`, `{0x31C00000, 10}`, `{0x31C00000, 280}` | `{0x00000000, 0}`, `{0x31C00000, 40}`, `{0x31C00000, 200}` |
| Base dump/LED tick `B` | `613` (`0x265`) | `400` (`0x190`) |
| Trailing close tick | `T(line_period_us) - 8` | `T(line_period_us) - 8` |

### Compilation Algorithm
1. Start list `ev` with the 3 seed `(flags, tick)` entries.
2. For each channel `(sh_r, 0x0040_0000)`, `(sh_g, 0x0080_0000)`, `(sh_b, 0x0100_0000)`:
   - If `sh != 0`: append `(flag, T(sh))` and `(flag, T_end(sh))`.
3. Fast-dump / TG pulse events (using `dump_start`, `dump_end`, `tg_pulse_start`, `tg_pulse_end`):
   - If `dump_start == 0`: append `(0x1000_0000, B)`.
   - Else: append `(0x2000_0000, B)` and `(0x1000_0000, T(dump_start))`.
   - If `dump_end != 0`:
     - If `tg_pulse_start == 0`: append `(0x2000_0000, T(dump_end))`.
     - Else:
       - Append `(0x3000_0000, T(tg_pulse_start))`.
       - If `tg_pulse_end < dump_end`: append `(0x1000_0000, T(tg_pulse_end))`, `(0x2000_0000, T(dump_end))`.
       - Else if `dump_end < tg_pulse_start`: append `(0x2000_0000, T(dump_end))`, `(0x2000_0000, T(tg_pulse_end))`.
       - Else: append `(0x2000_0000, T(tg_pulse_end))`.
4. **Sort** `ev` ascending by `tick`; **merge** entries with identical `tick` by bitwise-ORing their `flags`.
5. If the last active entry has `(flags & 0x3000_0000) == 0x2000_0000`:
   - Append `(0x1000_0000, T(line_period_us) - 8)`.
6. Emit `flags | tick` for each active entry; fill remaining slots up to 64 with `0xFFFF_FFFF`.

---

## 5. Stepper Motor Control & Ramp Generation

### 5.1 Scan Motor Speed & Profile (`SYMBOL_483`, `SYMBOL_804`, `SYMBOL_808`)
Given `line_period_us`, `motor_num`, `motor_den`:
```rust
let pps = (motor_den as u64 * 1_000_000) / (line_period_us as u64 * motor_num as u64);
let profile = if pps >= 2000 { 0 } else if pps >= 700 { 1 } else { 2 };
```

| Profile | PPS Range | `n_accel` (`accel_idx_max`) | `n_decel` (`decel_idx_max`) | `flags` | `div` |
|---|---|---|---|---|---|
| `0` | `>= 2000` | `512` (`0x01FF`) | `256` (`0x00FF`) | `0x00` | `1` |
| `1` | `700..1999` | `256` (`0x00FF`) | `256` (`0x00FF`) | `0x02` | `2` |
| `2` | `< 700` | `1` (`0x0000`) | `1` (`0x0000`) | `0x08` | const (`T_step >> 4`) |

- `total_steps = (total_hw_lines * motor_den) / motor_num + lead_in_steps`.
- For main scan (`scan_type == 5`): `lead_in_steps = max(0, target_y_step - current_y_step)` (if carriage is past or too close to `target_y_step`, `SYMBOL_808` first slews the carriage back with `SYMBOL_511` or adds `pad_steps` constant-speed padding entries).

### 5.2 Kinematic Constant-Acceleration Ramp Generator (`SYMBOL_475` / `SYMBOL_479`)
Uploads `u16 LE` step-period table to **`1E 84` (`type = 0x05`, `addr = 0x02010000`)**:

```rust
let t_step: u32 = (motor_num as u32 * line_period_us) / motor_den as u32;

// Profile 2: single constant-speed entry
if profile == 2 {
    let shift = (flags >> 1) & 7; // 4 for flags=0x08
    return vec![(t_step >> shift) as u16];
}

// Profiles 0 (div=1) and 1 (div=2): kinematic ramp from f0 = 400.0 PPS to f_end = 1e6 / t_step
fn build_half_ramp(n_steps: usize, t_step: u32, div: u32) -> Vec<u16> {
    let n = n_steps * div as usize;
    let f_end = 1_000_000.0 / (t_step as f64);
    let m = (2 * n) as f64 - 3.0;
    let a = 2.0 * (f_end * f_end - 160_000.0)
        / (m + (m * m + (f_end / 400.0).powi(2) - 1.0).sqrt());
    let v0 = 400.0 - a / 800.0;
    let mut out = Vec::with_capacity(n);
    let mut prev_t = 0.0f64;
    for k in 1..=n {
        let t_k = ((2.0 * k as f64 * a + v0 * v0).sqrt() - v0) / a;
        let dt = t_k - prev_t;
        prev_t = t_k;
        out.push(((dt * 1_000_000.0) / div as f64) as u16);
    }
    out[n - 1] = (t_step / div) as u16;
    out
}
```
`SYMBOL_475` emits:
1. `build_half_ramp(n_accel, t_step, div)` (`512` entries for profile 0; `512` entries for profile 1 since `div=2`).
2. If lead-in padding `pad_steps > 0`: `pad_steps * div` copies of `(t_step / div) as u16`.
3. If `n_accel != n_decel || pad_steps > 0`: `build_half_ramp(n_decel, t_step, div)`.

### 5.3 Static Slew Moves (`SYMBOL_511`)
Used to reposition FBF (`1E 25 00`) or TPU (`1E 25 02`) carriage by `steps` in direction `dir` (`0` = forward, `1` = reverse). All ramp tables are in `tables.json` (`motor_slew_ramps_us`):

| `steps` | Ramp Table (`1E 84` type `5`, `0x02010000`) | `1E 01` Parameters | Sleep Before `wait_ready()` |
|---|---|---|---|
| `< 640` (`0x280`) | `short_const_0x4ab40` (1 entry: `[138]`) | `total=steps`, `accel=0`, `decel=0`, `flags = dir ? 0x38 : 0x18` | `us = steps * 2208`; `ms = us/1000 + (if >799 {701} else {401})` |
| `640..1027` | `medium_256_0x4ab60` (256 entries, `sum=117070`) | `total=steps-512`, `accel=0xFF`, `decel=0xFF`, `flags = dir ? 0x30 : 0x10` | `us = (steps-512)*250 + 2*117070` |
| `>= 1028` (`0x404`) | FBF: `fbf_long_768_0x4b360` (`cruise=160`, `sum512=154700`)<br>TPU: `tpu_long_768_0x4ad60` (`cruise=222`, `sum512=209590`) | `total=steps-768`, `accel=0x1FF`, `decel=0xFF`, `flags = dir ? 0x30 : 0x10` | `us = (steps-768)*cruise + 2*sum512` |

After uploading ramp and sending `1E 01`, send `1E 05` (ACK), sleep `ms`, then call `wait_ready()`.

---

## 6. Complete Scan-Start Hardware Programming Sequence (`SYMBOL_807`)

Every calibration capture and every main image scan programs the ASIC via `SYMBOL_807` in this exact order:

1. **Compute timing & motor profile**: copy `stShift` → `stCCD_Time`; run `SYMBOL_483` (PPS & profile).
2. **Prepare `1E 41` (`'A'`) & send `1E 5A` (`'Z'`)**:
   - Send `1E 5A` (4 B: `[speed_en ? gamma_mode - 2 : 0, (gamma_code[R,G,B] - 10)/5]`).
3. **Prepare motor control** (if `scan_flags & 0x80 != 0`, i.e., moving scan):
   - Compute `stMotor_Control` (`SYMBOL_804`) and pre-position carriage (`SYMBOL_808` → `SYMBOL_511` if needed).
4. **Select CCD mode (`1E 11`)**: send `ccd_mode_idx | (high_speed ? 0x80 : 0)` (skip if unchanged).
5. **Program AFE (`1E 31`)**: send `stADC` offsets + gains (skip if unchanged or fast-preset cached).
6. **Program CCD timing (`1E 21` + `1E 84` type `0x07`)**: send 26-byte `stCCD_Time` and upload 256-byte compiled TG table (skip if unchanged).
7. **Program lamp PWM (`1E 22`)**: send 12-byte lamp duty cycles & mode.
8. **Program ASIC scan config (`1E 41`)** — exact 22-byte payload:
   - `[0..1]`: `u16 start_pixel` (`stShift.start_pixel`)
   - `[2..3]`: `u16 end_pixel` (`stShift.end_pixel`)
   - `[4..7]`: `u32 lines` (`total_hw_lines` for `scan_type==5`, else `y_lines`)
   - `[8]`: `fmt_scale` = `(hw_scale_code << 4) | depth_code`
     - `hw_scale_code` (only for `scan_type ∈ {0,1,2,3,5}`, else `0`): `100000→0x0`, `50000→0x1`, `25000→0x2`, `12500→0x3`, `6250→0x4`, `3125→0x5`, `75000→0xA`, `37500→0xB`
     - `depth_code`: `16bpp→0x0`, `8bpp→0x1`, `1bpp→0x3`
   - `[9]`: `motor_num`
   - `[10]`: `motor_den`
   - `[11]`: `sh_ctrl`:
     - `0x40` for white-shading capture (`scan_type ∈ {0x16, 0x1B, 0x2D}`)
     - `(sh_bit_split & 0xCF) | 0x80` for main scan (`scan_type == 5`) with shading enabled
     - `0x00` otherwise
   - `[12]`: `speed_en`: `0x80` for `scan_type == 5`, else `0x00`
   - `[13]`: `mono_flag`: `1` if hardware mono (`(color_mode & 0x0F) == 0`), else `0`
   - `[14]`: `0x00`
   - `[15]`: `sh_rshifts` (`(white_rshift << 4) | dark_rshift`) if `scan_type == 5` and shading enabled, else `0x00`
   - `[16]`: `threshold` (1-bit threshold byte, default `0x80`)
   - `[17]`: `scan_flags`: `0x80` for `scan_type ∈ {0,1,2,3,0x16,0x1B,0x2D}`; `0xA0` for `scan_type ∈ {5,6,7,8,9,10,11,12}`; `0x00` for stationary captures (`0x13`, `0x14`, `0x1D`, `0x1E`, `0x29`)
   - `[18..19]`: `u16 block_lines` (lines per USB block)
   - `[20]`: `high_speed` (`0` or `1`)
   - `[21]`: `0x00` (PICE only)
9. **Program shading pedestals (`1E 42`)**: 24 bytes (white min `[R,G,B]` + 6 dark mins `[Re,Ro,Ge,Go,Be,Bo]` + 6 zeros for `scan_type ∈ {0x05,0x16,0x1B,0x2D}`, else 24 zeros).
10. **Program shading gain targets (`1E 43`)**: 18 bytes (`gain_set2` = `[0x7809, 0x79EC, 0x7AF2]` for FBF default, `[0x8000, 0x8000, 0x8000]` for TPU or lamp-override; `gain_set1 = gain_set2` for `scan_type == 5` else `0x8000`; last 6 bytes `0x00`).
11. **Upload shading RAM (`1E 84`, `type = 0x06`, `addr = 0x02011000`)**: if `scan_type == 5` and shading enabled.
12. **Upload motor ramp (`1E 84`, `type = 0x05`, `addr = 0x02010000`) & motor move (`1E 01`)**: if `scan_flags & 0x80 != 0`.
13. **Trigger scan**: `wait_ready()`, then send **`1E 47` (`'G'`)** (or `1E 48` `'H'` for fast preset).
