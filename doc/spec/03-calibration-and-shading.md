# 03 — Calibration & Shading Pipeline

The Epson V600 performs **all calibration closed-loop on the host** by issuing short stationary/moving captures via `SYMBOL_807` + `1E 47`, analyzing pixel statistics, updating AFE / shutter / lamp PWM registers, and uploading a dynamically bit-packed shading table to scanner RAM (`0x02011000`).

---

## 1. Core Calibration Primitives

### 1.1 AFE Gain Lookup (`afe_gain_lut_x1000` / `SYMBOL_595`)
The AFE PGA has **64 gain indices (`0..63`)** representing linear gain × 1000 (`1001` = 1.001× through `8072` = 8.072×; exact 64 values in `tables.json`):
- `gain_val(idx) = afe_gain_lut_x1000[idx.min(63)]`
- `find_gain_idx(val)` (`SYMBOL_509`): smallest `idx ∈ 0..=63` with `afe_gain_lut_x1000[idx] >= val` (or `63`).
- Notable indices: `0` = `1001`, `22` = `1442`, **`23` = `1472` (`0x05C0`, nominal gain target)**, `32` = `1804` (saturation backoff), `63` = `8072`.

### 1.2 AFE Gain Closed-Loop Step (`SYMBOL_490` + `SYMBOL_476`)
Given `&mut gain_idx`, measured 8-bit peak `meas` (clamped `>= 1`), window `{min, target, max}`, and gain index bounds `[min_g, max_g]`:
- If `min <= meas <= max`: return `Converged (1)`.
- If `meas < min`: if `gain_idx >= max_g`, return `SaturatedHigh (4)` (too dark — need longer exposure).
- If `meas > max`: if `gain_idx <= min_g`, return `SaturatedLow (3)` (too bright — need shorter exposure).
- Otherwise compute new gain index:
  ```rust
  let desired = if gain_idx == 63 && meas >= 254 {
      1804.0 // SYMBOL_595[32] backoff when clipped at max gain
  } else {
      (target as f64 / meas as f64) * (afe_gain_lut_x1000[gain_idx as usize] as f64)
  };
  let mut next = find_gain_idx(desired as u16).clamp(min_g, max_g);
  if target < meas && next == gain_idx && next > min_g {
      next -= 1; // anti-stall step-down
  }
  gain_idx = next;
  // return Adjusting (5)
  ```

### 1.3 Electronic Shutter Closed-Loop Step (`SYMBOL_859`)
Given `&mut shutter`, measured 8-bit peak `meas`, bounds `[min_sh, max_sh]`, and `{min, target, max}`:
- If `min <= meas <= max`: return `Converged (1)`.
- If `meas < min`: if `shutter >= max_sh`, clamp to `max_sh`, return `SaturatedHigh (4)`; else `shutter = min(max_sh, (shutter * target) / meas)`, return `Adjusting (5)`.
- If `meas > max`: if `shutter <= min_sh`, clamp to `min_sh`, return `SaturatedLow (3)`; else `shutter = max(min_sh, (shutter * target) / meas)`, return `Adjusting (5)`.

### 1.4 8-Bit SAR ADC Offset Calibration (`SYMBOL_478`, `450`, `849`, `667`)
Converges per-channel 16-bit optical-black (OB) mean into **`[0x0400, 0x0600]` (`[1024, 1536]`)**:
1. Capture window: `start = geom.ob_start`, `width = if geom.ob_width < 16 { 16 } else { geom.ob_width & !0xF }`, 4 lines, 16-bit RGB, stationary (`scan_type = 0x13`).
   - FBF (`SYMBOL_450`) & IR (`SYMBOL_667`): lamp stays ON (reading masked OB pixels); initializes via `1E 92` (preserve gains) and sets offsets to `0x0080`.
   - TPU (`SYMBOL_849`): turns lamp OFF (`1E A2 0B` / `05`) before capture, restores ON (`1E A2 0A` / `04`) after.
2. Start with `offset[c] = 0x0080` and `done[c] = false` for active channels (`mask = 0x80, 0x40, 0x20, ..., 0x01`, 8 iterations):
   - For each unconverged active channel: `offset[c] |= mask`.
   - Send `1E 31`, capture 4 lines (`4 * width * 6` bytes), deinterleave 16-bit RGB to planar, compute per-channel mean `avg = sum / (4 * width)`.
   - Update each active channel:
     - If `avg > 0x0600`: `offset[c] &= !mask`, `done[c] = false`.
     - Else if `avg < 0x0400`: keep `mask` set, `done[c] = false`.
     - Else (`0x0400..=0x0600`): keep `mask` set, `done[c] = true`.
   - Stop early if all active channels have `done[c] == true`.

---

## 2. Flatbed (FBF) Calibration (`SYMBOL_486`)

### 2.1 Optional Fast-Preset Cache (`1E 93` + `SYMBOL_748`)
When using dual FBF lamps (`0x0A`) in recognized non-16-bit modes (`SYMBOL_496`: fast full-bed preview preset `0`; `SYMBOL_497`: `600×600` normal preset `2`; `SYMBOL_498`: `533×600` high-speed preset `3`; `SYMBOL_499`: `200/400 × 200/240/320/400` preset `4`), `libesintA1` loads firmware-stored AFE+exposure presets (`1E 93` with preset ID `0, 2, 3, 4`) and (for presets `2..=4`) verifies them with a 1-line 8-bit RGB capture (`SYMBOL_748`, `scan_type = 0x14`, `start = ob_start`, `width = (((fbf_start + fbf_width) - ob_start) >> 4) * 16`: every channel must satisfy `180 <= max <= 253` and `min > 0`). If verification passes, full FBF calibration is skipped; otherwise it falls through to full FBF calibration below.

### 2.2 Full FBF Calibration Sequence
1. Reset `stADC` offsets to `0x80` and gains to `0` (`1E 31`).
2. **High-res CCD modes (`ccd_mode_idx < 2`: 6400 & 3200 dpi)**:
   - **Gain loop (`SYMBOL_453`)**: up to **10 iterations**, capturing 4 lines × 8-bit RGB (`scan_type = 0x14`) over `[fbf_start, fbf_width & !0xF]`. Average 4 lines, take per-channel peak `max` (clamped `>= 1`), run `SYMBOL_490` with `{220, 224, 234}` and `[0, gain_max[c]]`. Stop when all 3 converge OR no channel is `Adjusting` and any channel hits `3` or `4` 3 consecutive times.
     - Flag `over_exp` if any channel hit `3` OR (no `3`/`4` and any `gain_idx < 23`).
     - Flag `under_exp` if any channel hit `4`.
   - **Exposure adjustment (`SYMBOL_455`, up to 5 retries)** if `over_exp` or `under_exp`:
     - Pick priority channel `G → R → B`.
     - If `over_exp`: shrink lamp PWM to `align_up((gain_val(g) * cur_pwm) / 1472, period_quantum)`.
     - If `under_exp`: increase `line_period_us` & lamp PWM to `align_up((gain_val(g) * line_period_us) / gain_val(g - 1), period_quantum)`, rebuild `stShift[3]`.
     - Re-run `SYMBOL_453`.
   - Run **SAR offset calibration (`SYMBOL_450`)**.
   - **White verification & lamp/obstruction check (`SYMBOL_454`)**:
     - Capture 4 lines × 8-bit RGB, average 4 lines.
     - Divide Green channel into non-overlapping 20-pixel windows; compute minimum 20-pixel mean `min20_g`. If **`min20_g < 30` (`0x1E`)**, abort with lamp/obstruction error (`1E 45 10`).
     - Verify RGB peaks are in `[220, 234]` and `gain_idx >= 23`; if not, take 1 adjustment step and re-run `SYMBOL_453` + `SYMBOL_450`.
   - Sync `line_period_us = max(active_lamp_pwm, stShift[3].min_line_period)` and rebuild `stShift[3]` (`SYMBOL_777`).
3. **Low-res CCD modes (`ccd_mode_idx >= 2`: 1600 / 800 / 533 / 400 dpi)**:
   - **Factory-assisted lamp PWM estimate (`SYMBOL_709`)**:
     - Read 13-byte factory record via `1E A8`: `ref_period = u16[3..4]`, `ref_div = u8[5]`, `ref_duty_pct = u8[6]`, `ref_lamp_cnt = u8[10]`, `ref_gain_idx = u8[11]`, `ref_level = u8[12]`.
     - Map `ccd_mode_idx` `{2,3,4,5}` → `div = {1,2,3,4}`; `lamp_cnt = 2` (dual) or `1` (single).
     - For `k` from `10` down to `2`:
       ```rust
       let duty_pct = ((k as f64 / 10.0)
           * (gain_val(ref_gain_idx) as f64 / 1442.0)
           * (ref_div as f64 / div as f64)
           * (ref_period as f64 / line_period_us as f64)
           * ref_duty_pct as f64
           * (226.0 / ref_level as f64)
           * (ref_lamp_cnt as f64 / lamp_cnt as f64)) as u32;
       let lamp_pwm = (duty_pct * line_period_us) / 100;
       ```
       Run `SYMBOL_453`; stop as soon as `gain_val(min(gain_R, gain_G, gain_B)) >= 1443` (`min_gain >= 23`).
   - Run `SYMBOL_450` (SAR offset) → `SYMBOL_453` (gain) → `SYMBOL_450` (SAR offset).

---

## 3. TPU Calibration (Positive Film, Negative Film & IR/ICE)

### 3.1 TPU Pre-Scan Positioning, Lamp Check & Fiducial Alignment (`SYMBOL_651`)
Executed before TPU AFE/shading calibration:

1. **TPU Home / Edge Detection (`SYMBOL_856`)**:
   - If TPU position (`1E 86` word 1) is `0x02C8` (712), slew TPU carriage to `0` (`1E 25 02`, `SYMBOL_511`).
   - Capture `150` lines × `384` px @ 800×200 dpi (8-bit RGB, `start = fbf_start + 3000`, `ccd_period = 0x1680`, offsets `0x80`, gains `0x32` if IR else `0x1E`, TPU motor `1E 25 02`).
   - Compute per-line Green mean `line_avg[0..150]`, build 26-bin histogram `hist[avg / 10]`, find highest non-empty bin `max_bin`, threshold `T = if max_bin > 0 { max_bin * 5 } else { 5 }`.
   - Find first transition where `> 5` lines had `avg > T` and then a line drops `< T` → `edge`.
   - If `edge == 0`: slew TPU to `0x02C8`, offset = `0xB1`. Else: reverse-slew TPU by `steps = (0xB1 - edge) * 8 + 0x100`, offset = `steps`.
   - Store TPU offset via `1E 8A`.
2. **TPU Lamp Brightness & Uniformity Check (`SYMBOL_866`, skipped for IR)**:
   - Capture 4 lines × `1616` px @ 800×800 dpi (16-bit RGB, `start = 0x0A51`, `ccd_period = 0x1F80`, offsets `0x80`, gains `1`). Average 4 lines.
   - On Green channel:
     - If full-line mean `< 8192` (`0x2000`): report `1E 45 01` (TPU lamp dark) and abort.
     - If minimum 20-pixel window average `< 20000` (`0x4E20`): report `1E 45 20` (obstruction/non-uniformity) and abort.
3. **TPU Fiducial Mark Detection (`option ∈ {3, 4}`, `SYMBOL_863` + `862` + `861`)**:
   - Used to spatially register TPU IR (`option == 3`) scans to TPU visible (`option == 4`) scans!
   - Homes FBF (`1E FA`), slews FBF to `0x0596`, runs quick exposure cal (`SYMBOL_869`/`870`), slews FBF reverse to `0x0206`.
   - Captures `484` (+ `y_dpi/400` if 3200 dpi) lines of 8-bit Green across two `920`-pixel fiducial windows (`offset 0` and `offset +8316` px = `+0x616E` bytes) at 3200×2400 dpi.
   - Builds 26-bin histogram of even columns (`val / 10`), finds primary mode `p1` and secondary peak `p2` (`>= p1 + 3`), threshold `thresh = ((p1 + p2) * 5) & 0xFF`.
   - `SYMBOL_862` detects bright blobs (`> thresh`) with width `37..=164` px and height `27..=123` lines; scales `(center_x, center_y, w, h)` to 6400 dpi (`* 6400 / dpi`).
   - Visible (`option == 4`): saves marks via `1E 88`. IR (`option == 3`): reads visible marks via `1E 87 01`, and `SYMBOL_861` computes `alt_x_offset_delta`, `ir_y_offset`, and horizontal magnification ratio `ir_x_zoom` (nominal mark separation `0x40F0`) to align IR pixels to visible pixels in `SYMBOL_703`.
4. Switch to synchronized dual-carriage motor mode: **`1E 25 03`**.

### 3.2 TPU Visible AFE & Shutter Calibration (`SYMBOL_858`)
Initialize offsets to `0x80`, gains to `gain_default[0..3]`, digital shading divisors `div_rgb = [1000, 1000, 1000]`.

- **TPU Positive Film (`film_type == 0`)**:
  1. **`SYMBOL_851(ch_mask = 1)`** (Red channel shutter search, up to 10 iterations):
     - 4 lines × 8-bit RGB (`scan_type = 0x1E`) over `[tpu_start, tpu_width & !0xF]`, initial shutter `min(ccd_period, if mode < 3 { 4000 } else { 1500 })`.
     - Adjusts shared `tpu_lamp_pwm` via `SYMBOL_859` targeting `{222, 226, 234}` within `[0, tpu_exp_max]`.
  2. **`SYMBOL_850(ch_mask = 6)`** (G & B gain search, up to 11 iterations):
     - Adjusts G & B gains via `SYMBOL_490` targeting `{220, 224, 234}` within `[0, 63]`.
     - Flags `under_exp` if `gain[c] > gain_max[c]`, `over_exp` if `gain[c] <= gain_min[c]`.
  3. If flagged, up to **5 retries** of `SYMBOL_853`:
     - `over_exp`: `tpu_lamp_pwm = align_up((gain_val(g) * tpu_lamp_pwm) / 1472, Q)`.
     - `under_exp`: `tpu_lamp_pwm = min(tpu_exp_max, (gain_val(g) * tpu_lamp_pwm) / gain_val(gain_max[c]))`; update `line_period_us` & `stShift[3]`.
     - Re-run `SYMBOL_850(ch_mask = 7)`.
  4. Sync `line_period_us = max(min_line_period, align_up(tpu_lamp_pwm, Q))` (`SYMBOL_877`), then run **TPU SAR offset (`SYMBOL_849`, lamp OFF)**.

- **TPU Negative Film (`film_type == 1`, Orange-Mask Compensation)**:
  1. Run **`SYMBOL_852`** independently for R (`mask=1`), G (`mask=2`), and B (`mask=4`) (`scan_type = 0x1D`, 10 iterations each, targeting `{222, 226, 234}`), finding per-channel electronic shutters `(shutter_R, shutter_G, shutter_B)`.
  2. **Equalize orange-mask channel balance (`SYMBOL_855`)**:
     ```rust
     let target_g = ((shutter_g * 1000 / shutter_r) * 2 * gain_val(gain_g)) / 1000;
     let target_b = ((shutter_b * 1000 / shutter_r) * 3 * gain_val(gain_b)) / 1000;
     // Pick highest gain_idx with gain_val(idx) <= target (clamped >= 0):
     gain_g = highest_gain_le(target_g);
     gain_b = highest_gain_le(target_b);
     // Residual digital white-shading divisors (applied during white shading capture):
     div_rgb = [1000, (target_g * 1000) / gain_val(gain_g), (target_b * 1000) / gain_val(gain_b)];
     ```
  3. Expand `stShift[3]` via `SYMBOL_473` / `SYMBOL_877` and run **TPU SAR offset (`SYMBOL_849`, lamp OFF)**, OB pedestal (`SYMBOL_857`), and white shading (`SYMBOL_881`) using the **pre-equalization gains** and expanded negative shutter timing; then switch to the **equalized gains (`SYMBOL_855`)**, `tpu_lamp_pwm = shutter_r`, and standard unexpanded `main_shift` for dark shading (`SYMBOL_879`) and the final main scan.

### 3.3 TPU IR / Digital ICE Calibration (`SYMBOL_670`)
1. Reset AFE offsets to `0x80`, gains to `0`.
2. **`SYMBOL_668`**: 10-iteration gain calibration (`scan_type = 0x29`, IR lamp `0x04`, 4 lines × 8-bit RGB over TPU strip, `{220, 224, 234}`, `[0, gain_max[c]]`).
3. **`SYMBOL_667`**: 8-bit SAR offset calibration (`[0x0400, 0x0600]`, 4 lines × 16-bit RGB over OB pixels).

---

## 4. Dark & White Shading Calibration & Dynamic RAM Packing

Executed unless shading is explicitly disabled (`flags_28 & 1 != 0`). Orchestrators: `SYMBOL_812` (FBF), `SYMBOL_880` (TPU), `SYMBOL_676` (IR).

### Step 1 — Optical Black Dark Pedestal (`SYMBOL_461` / `857` / `669`)
- Capture `4` lines (FBF) or `8` lines (TPU lamp OFF, IR) of 16-bit RGB over `[ob_start, W_ob]`.
- Deinterleave 16-bit RGB to planar.
- If dual-tap high-res CCD (`ccd_mode < 2` for FBF/IR; `ccd_mode == 1` for TPU): average even and odd pixels separately per channel into `dark_min[Re, Ro, Ge, Go, Be, Bo]`, swapping even/odd if `((ob_start ^ scan_start_px) & 1) != 0`.
- Otherwise average all pixels per channel and duplicate into even & odd slots.

### Step 2 — White Shading Capture (`SYMBOL_814` / `881` / `677`)
- Capture **32 lines** of 16-bit RGB (`y_dpi = 3200`, `y_offset = 4`, `scan_type = 0x16` FBF / `0x1B` TPU / `0x2D` IR) covering `N = aligned_px * 3` samples per line (`32 * 2 * N` bytes).
- **Dust-rejection peak-of-4-blocks**: split the 32 lines into **4 blocks of 8 lines**, average each 8-line block, and take the per-sample maximum across all 4 blocks:
  ```rust
  white_buf[i] = max(avg_blk0[i], avg_blk1[i], avg_blk2[i], avg_blk3[i]);
  ```
- **TPU Negative Film only**: divide each channel sample by `div_rgb[c]`: `white_buf[3*x + c] = (white_buf[3*x + c] * 1000) / div_rgb[c]`.

### Step 3 — Dark Shading Capture & Hot-Pixel Filter (`SYMBOL_810` / `879` / `675` + `SYMBOL_463`)
- Turn lamp(s) OFF (`1E A2 0B` / `05`; IR sleeps **300 ms**).
- Capture `L = 16` lines (FBF) or `L = 64` lines (TPU, IR) of 16-bit RGB. If `L * 2 * N > 1,700,000` (`0x19F0A0`), split into `chunks` back-to-back captures so each transfer is `<= 1,700,000` bytes.
- Turn lamp(s) back ON, average all `L` lines into `dark_buf[0..N]`.
- **Phase-aware 49-tap outlier-rejecting moving average (`SYMBOL_463`)**:
  - Stride `S = 4` (`ccd_mode == 0`), `2` (`ccd_mode == 1`), `1` (`ccd_mode >= 2`).
  - For each channel `c ∈ 0..3`: initialize `prev_avg[0..S] = 0x0600`.
  - For each pixel `i` in `0..width`: average all pixels `j` in `[i - 25*S ..= i + 24*S]` stepping by `S` (clamped to `0..width`) satisfying **`sample < prev_avg[i % S] + 0x3200` (12800)**. Write mean to `dark_buf[3*i + c]` and update `prev_avg[i % S] = mean`.

### Step 4 — Dynamic Bit-Split Compression & Packing (`SYMBOL_811` + `815` + `465`)
Packs both 16-bit `dark_buf[i]` and 16-bit `white_buf[i]` into a single `u16` shading RAM entry (uploaded to `0x02011000` via `1E 84` type `0x06`):

1. **Dark range compression (`SYMBOL_811`)**:
   - Compute per-tap `min[t]` and `max[t]` (`6` taps `[Re,Ge,Be,Ro,Go,Bo]` if `ccd_mode < 2`, else `3` taps `[R,G,B]`), `max_span = max(max[t] - min[t])`.
   - Select `(bit_split, dark_rshift)`:
     | `max_span` | `bit_split` (`DAT_00357744`) | `dark_rshift` | Dark bits | White bits |
     |---|---|---|---|---|
     | `< 0x0020` | `3` | `0` | 5 | 11 |
     | `< 0x0040` | `2` | `0` | 6 | 10 |
     | `< 0x0080` | `1` | `0` | 7 | 9 |
     | `< 0x0100` | `0` | `0` | 8 | 8 |
     | `< 0x0200 .. < 0x8000` | `0` | `1..7` | 8 | 8 |
     | `>= 0x8000` | `0` | `8` | 8 | 8 |
   - Subtract `min[t]` from every `dark_buf[i]` and store the 6 minimums into `dark_min[Re, Ro, Ge, Go, Be, Bo]` (sent in `1E 42`).
2. **White range compression (`SYMBOL_815`)**:
   - Compute per-channel `w_min[c]` and `w_max[c]` (`c ∈ 0..3`), `w_span = max(w_max[c] - w_min[c])`.
   - White capacity `W_cap = 1 << (8 + bit_split)` (`256, 512, 1024, or 2048`).
   - Pick smallest `white_rshift ∈ 0..=8` such that `w_span < (W_cap << white_rshift)`.
   - Store `white_min[0..3] = w_min[0..3]` (sent in `1E 42`).
   - For each sample `i`: `white_buf[i] = (white_buf[i] - w_min[c]) >> white_rshift`.
3. **Final 16-bit word packing (`SYMBOL_465`)**:
   ```rust
   let dark_bits = 8 - bit_split; // 5..=8
   let sh_rshifts = (white_rshift << 4) | dark_rshift; // sent in 1E 41 byte 15
   let sh_ctrl = 0x80 | (bit_split & 0x03);            // sent in 1E 41 byte 11
   for i in 0..n_samples {
       packed[i] = (dark_buf[i] >> dark_rshift) | (white_buf[i] << dark_bits);
   }
   ```
   Upload `packed` via `1E 84` (`type = 0x06`, `addr = 0x02011000`, `byte_len = 2 * n_samples`).
