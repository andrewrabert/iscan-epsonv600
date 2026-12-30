# 04 — Image Acquisition Pipeline, Filters, Gamma & ESC/I Reference

---

## 1. Raw USB Image Streaming (`SYMBOL_763`, `SYMBOL_484`, `SYMBOL_762`)

After `SYMBOL_807` finishes and `1E 47` (`'G'`) is sent:
- The scanner streams **`total_hw_lines` lines grouped into blocks of `block_lines` lines** (programmed in `1E 41` bytes `[18..19]`, chosen so `block_lines * raw_usb_line_bytes <= 0xC800`).
- **Every block** (each full `block_lines` block and the final partial block) is followed by an **8-byte hardware status trailer** (`block_lines * raw_usb_line_bytes + 8` bytes per block, read in chunks of at most `0xC800` = 51,200 bytes; the 8-byte trailer is discarded from pixel data and byte `rem_len - 4` is saved as status).
- Each raw hardware scanline has `raw_usb_line_bytes = (aligned_px * 3 * hw_bpp) >> 3` bytes, in **RGB interleaved** pixel order (`[R0, G0, B0, R1, G1, B1, ...]`, with `u16 LE` samples in 16-bit mode). Note that `1E 41` byte 13 (`mono_flag`) stays `0` (`hw_color_mode = 0x13`) even for grayscale, 1-bit lineart, and dropout modes: hardware always captures 3-channel RGB (8-bit RGB for 1-bit lineart) and converts on the host.
- Compact each line to `l2l_buf_line_bytes` (stripping right-hand alignment padding beyond `pre_sw_width`).
- Discard the final `pad` motor-alignment lines (`DAT_00357764`) at the end of the scan.

---

## 2. CCD Line-to-Line (L2L) Deinterlacing (`SYMBOL_678..702`)

Because the V600's CCD R/G/B sensor rows are physically separated by **`1/40"`** (`40` lines at 1600 dpi) and staggered horizontally in high-resolution modes (`1/400"` and `1/80"`), raw lines must be time-aligned through per-channel/per-phase ring buffers.

### 2.1 Color Row Spacing (`d_color`)
Query factory calibration (`1E 97`, 28 bytes = `7 × u32 LE` in `0.01` lines @ 1600 dpi) when `req_y_dpi >= 3200` and `option < 3`:
- Index `1..7`: FBF `{3200→1, 4800→2, 6400→3}`; TPU `{3200/4000→4, 4800/5600→5, 6400/8000→6, 9600→7}`.
- `spacing_1600 = val as f64 / 100.0`; valid only if `39.0 <= spacing_1600 <= 41.0` (otherwise fall back to exact `40.0`).
- Derived line offsets:
  - `d400 = req_y_dpi / 400`
  - `d80 = req_y_dpi / 80`
  - `d_color = if valid_1e97 { (req_y_dpi as f64 * spacing_1600 / 1600.0) as usize } else { req_y_dpi / 40 }`

### 2.2 Ring-Buffer Topologies

Every ring buffer `k` with depth `D[k]` holds `D[k] + 1` line slots; it begins writing at raw line index `start[k] = max_depth - D[k]`. Once primed (`raw_line >= max_depth`), each raw line pushes into slot `D[k]`, pops slot `0` into the time-aligned RGB output line (converting BGR → RGB), and rotates pointers left by 1.

#### A. 4-Staggered CCD (`ccd_mode == 0` 6400 dpi RGB, or `ccd_mode == 6` 6400 dpi Mono — `SYMBOL_678..689`)
- **RGB (12 ring buffers, 4 phases × 3 channels)**, each slot = `(bpp / 8) * ((width + 3) / 4)` bytes:
  - **B** (`ch 2`, deepest): `[2*d_color + d80 + d400, 2*d_color + d80, 2*d_color + d400, 2*d_color]`
  - **G** (`ch 1`, middle): `[d_color + d80 + d400, d_color + d80, d_color + d400, d_color]`
  - **R** (`ch 0`, shallowest): `[d80 + d400, d80, d400, 0]`
  - `max_depth = 2 * d_color + d80 + d400`.
- **Mono (4 ring buffers)**: depths `[(d80 >> 1) + d400, d80 >> 1, d400, 0]`.
- **Horizontal 4-phase mapping** (`hw_start_px % 4` → `phase_to_xmod4[ring_phase]`, i.e., which `(x & 3)` feeds sub-buffer `ring_phase ∈ 0..4`):
  - `hw_start_px % 4 == 0`: `(2, 0, 3, 1)`
  - `hw_start_px % 4 == 1`: `(1, 3, 2, 0)`
  - `hw_start_px % 4 == 2`: `(0, 2, 1, 3)`
  - `hw_start_px % 4 == 3`: `(3, 1, 0, 2)`
  - Sample `x` with `(x & 3) == phase_to_xmod4[ring_phase]` goes into `sub_buf[ring_phase][x >> 2]`. (1-bit mono uses MSB-first masks `0x88, 0x44, 0x22, 0x11` permuted by the `phase == 0` slot.)

#### B. 2-Staggered CCD (`ccd_mode == 1` 3200 dpi RGB, or `ccd_mode == 7` 3200 dpi Mono — `SYMBOL_690..702`)
- **RGB (6 ring buffers, 2 phases × 3 channels)**, each slot = `(bpp / 8) * ((width + 1) / 2)` bytes:
  - **B** (`ch 2`): `[2*d_color + d400, 2*d_color]`
  - **G** (`ch 1`): `[d_color + d400, d_color]`
  - **R** (`ch 0`): `[d400, 0]`
  - `max_depth = 2 * d_color + d400`.
  - Phase assignment: if `(hw_start_px & 1) == 0`, even `x` → sub 0 (deep, `+d400`), odd `x` → sub 1 (shallow); else reversed.
- **Mono (2 ring buffers)**: depths `[d400, 0]`. (1-bit mono uses masks `0xAA` and `0x55`.)

#### C. Non-Staggered CCD (`ccd_mode ∈ 2..=5`, ≤1600 dpi RGB)
- **RGB (3 ring buffers)**: **B** = `2 * d_color`, **G** = `d_color`, **R** = `0` (`max_depth = 2 * d_color`).
- **Single-channel / Dropout (`DAT_00357731 == 1`)**: no ring buffers; simply discard leading lines: `2 * d_color` (R dropout `0x10`), `d_color` (mono `0x00` or G dropout `0x20`), or `0` (B dropout `0x30`).

---

## 3. Per-Line Post-Processing Chain (`SYMBOL_697` + `SYMBOL_760`)

Each L2L-aligned RGB scanline passes through these stages **in exact order**:

### Stage 1 — Bright-Impulse Despike (`SYMBOL_719`, TPU Positive 6400 dpi Color only)
For each channel independently (`thresh = 8` for 8-bit, `0x0800` for 16-bit LE), iterate `i = 1..width-1`:
```rust
if x[i] > x[i - 1] + thresh && x[i] > x[i + 1] + thresh {
    x[i] = x[i - 1].min(x[i + 1]) + thresh;
    i += 1; // skip next pixel on this channel
}
```

### Stage 2 — Horizontal Half-Pixel Shift FIR Filter (`SYMBOL_735` / `SYMBOL_734`)
Active when `fir_mode != 0` (`hw_x_dpi ∈ {6400, 3200}`, `(hw_x_dpi==1600 && req_x_dpi==1600)`, or `is_tpu_ir`), operating in-place per channel (clamped to `[0, 255]` or `[0, 65535]`):

- **`ccd_mode == 0` (`SYMBOL_735`, 6-tap, `fir_mode == 2`)**:
  - Interior `[i-3, i-2, i-1, i, i+1, i+2]`: **`[-1, +5, +4, +4, +5, -1] / 16`** (`>> 4`)
  - Boundaries: `i=0`: `[+12, +5, -1]/16`; `i=1`: `[+4, +8, +5, -1]/16`; `i=2`: `[+4, +4, +4, +5, -1]/16`; `i=N-2`: `[-1, +5, +4, +4, +4]/16`; `i=N-1`: `[-1, +5, +4, +8]/16`.
- **`ccd_mode != 0` (`SYMBOL_734`, 4-tap)**:
  - `fir_mode == 1`: interior `[i-1, i, i+1, i+2]` = **`[-1, +9, +9, -1] / 16`**; boundaries `i=0`: `[+8,+9,-1]/16`, `i=N-2`: `[-1,+9,+8]/16`, `i=N-1`: `[-1,+17]/16`.
  - `fir_mode == 2`: interior = **`[-1, +5, +5, -1] / 8`**; boundaries `i=0`: `[+4,+5,-1]/8`, `i=N-2`: `[-1,+5,+4]/8`, `i=N-1`: `[-1,+9]/8`.

### Stage 3 — 3-Line Vertical Streak Filter & Optional 3×3 Chroma Smoother (`SYMBOL_635` / `636` / `637`)
Active for RGB 8-bit & 16-bit scans when thresholds `T_R, T_G, T_B` from `streak_filter_thresholds` are non-zero (`5 <= width <= 110000`). Uses a 3-line sliding window `(L[y-2], L[y-1], L[y])` (1-line latency; flushes saved `L_last` at end of image):

1. **Pass 1 — Vertical Streak Detection & 1D Repair**:
   - Compute 3-tap horizontal box average `Avg[3x+c]` on current line (`/ 2` at edges, `/ 3` interior) and residual `Diff[y][k] = line[k] - Avg[k]`.
   - Compute cross-channel score (`diff_div = 256` for 16-bit normal mode, `1` for 8-bit):
     - `dRG = |Diff[R] - Diff[G]| / diff_div`, `dRB = |Diff[R] - Diff[B]| / diff_div`, `dGB = |Diff[G] - Diff[B]| / diff_div`.
     - `S[R] = dRG * dRB`, `S[G] = dRG * dGB`, `S[B] = dGB * dRB`.
   - 3-line persistence product: `Prod[k] = (S[y-2][k] as f64) * (S[y-1][k] as f64) * (S[y][k] as f64)`.
   - For `x = 4..width-4`, channel `c ∈ 0..3`, `k = 3x + c` (`d_h = 4.0/3.0`, `d_c = 0.7`): replace `buf[k] = (buf[k-3] + buf[k+3]) >> 1` iff ALL 5 hold:
     1. `Prod[k] > T[c] as f64`
     2. Horizontal isolation: `|Diff[y-1][k ± 6]| < |Diff[y-1][k] / d_h|` and `|Diff[y-1][k ± 12]| < |Diff[y-1][k] / d_h|`
     3. Single-channel chroma dominance: for `c' != c`, `|Diff[y-1][3x + c'] / d_c| < |Diff[y-1][k]|`
     4. 3-line vertical sign consistency: all three `Diff[y-2, y-1, y][k]` strictly `> 0` or strictly `< 0`
     5. Spike-vs-step check: `|buf[k+3] - ((buf[k] + buf[k+6]) >> 1)| < |buf[k] - ((buf[k-3] + buf[k+3]) >> 1)|`
   - *(On `line_idx == 2`, retroactively cleans `L[0]` and `L[1]` first.)*
2. **Pass 2 — 3×3 Luma-Preserving Chroma Smoother** (when `pass2_chroma_smooth == 1`):
   - Compute 3×3 box average `Avg3x3[k]` over `(L[y-2], L[y-1], L[y])` (`/ 6` at `x=0, width-1`, `/ 9` interior).
   - Center residual `r[k] = L[y-1][k] - Avg3x3[k]`; achromatic detail `dL = (r[R] + r[G] + r[B]) / 3`.
   - Output `clamp(Avg3x3[3x + c] + dL, 0, max_val)` for each `c ∈ 0..3`.

### Stage 4 — Horizontal Resampling & Vertical Moving Average
1. **2:1 Software X Downsample (`SYMBOL_846`, when `sw_x_scale == 50000`)**:
   - 8/16-bit: `(pix[2i] + pix[2i+1]) >> 1` per channel.
   - 1-bit packed: logical AND of adjacent bit pairs `(w << 1) & w`, keeping odd bits `{15,13,11,9,7,5,3,1}`.
2. **IR Horizontal Linear Resampler (`SYMBOL_703`, TPU IR when `ir_x_zoom != 100000`)**:
   - `u = ((ir_x_zoom / 10) * 65530) / 10000`, `step = 65530 - u`, `acc = step`, `src_i = 0`.
   - `out[0] = src[0]`; for `j = 1..out_width`: `out[j] = ((src[src_i+1] * acc + src[src_i] * (65530 - acc)) >> 1) / 32765`; `acc += step`; if `acc >= 65530 { acc %= 65530; src_i += 2; } else { src_i += 1; }`.
3. **Vertical Moving Average** (high Y DPIs):
   - `req_y_dpi ∈ {2400, 3200}` (`DAT_003587fc`): 2-line average `(L[t-1] + L[t]) >> 1` (line 0 verbatim).
   - `req_y_dpi > 3200` (`DAT_003587fd`): 4-line average `(L[t-3] + L[t-2] + L[t-1] + L[t]) >> 2` (lines 0..2 verbatim).

### Stage 5 — Channel Extraction, Grayscale & Binarization (`SYMBOL_760`)
- **Color dropout (`SYMBOL_730`)**: extracts channel `0` (R, `0x10`), `1` (G, `0x20`), or `2` (B, `0x30`) from interleaved 8-bit, 16-bit, or 1-bit RGB.
- **RGB → Grayscale (`SYMBOL_731`)**: `Y = (20 * R + 60 * G + 20 * B) / 100` (exact integer weights 20%/60%/20%).
- **1-Bit Thresholding (`SYMBOL_460`)**: packs MSB-first bits `bit = (gray[k] >= threshold) as u8`.

---

## 4. Gamma Handling (`SYMBOL_574`, `SYMBOL_519`, `SYMBOL_518`, `1E 5A`)

1. **User Gamma Upload (`ESC z` / `SYMBOL_574`)**:
   - The 256-byte user gamma LUT(s) are uploaded **directly** to device SRAM via **`1E 84` (`type = 0x03`, `len = 0x0100`)** at `0x021FFC00` (R), `0x021FFD00` (G), `0x021FFE00` (B).
2. **Gamma Knee Estimation (`SYMBOL_519` & `SYMBOL_518`)**:
   - Find highest index `i` where `host_lut[i] != host_lut[255]`; find largest `g ∈ 10..=30` with `g * i < 2560`; clamp `<= 20`; round down to multiple of 5 (`10` = 1.0, `15` = 1.5, `20` = 2.0).
   - **`SYMBOL_518`**: force `10` for FBF, IR, or negative film; for TPU positive, set all 3 channels to `min(g_R, g_G, g_B)`.
3. **On-Device Gamma Selection (`1E 5A`)**:
   - During `SYMBOL_807`, `1E 5A` sends `[gamma_mode - 2, (g_R - 10)/5, (g_G - 10)/5, (g_B - 10)/5]` (where `gamma_mode == 3` is linear base and `4` is ~1.8 power base). **`esfwA1.bin` composes the 4096-entry hardware LUT on-device** from the 256-byte SRAM tables and `1E 5A`.
   - *(Note: `SYMBOL_799`, `SYMBOL_803`, `SYMBOL_783`, `SYMBOL_828`, and `SYMBOL_829` — host-side 4096-entry LUT composition & upload via `1E 84` type `0x02` to `0x00380000/2000/4000` — exist in `libesintA1.so.2.0.1` as unreferenced dead code from an older scanner generation and are never called.)*

---

## 5. ESC/I Compatibility Reference (`SYMBOL_750`)

*(Only needed if emulating `libesintA1.so` behind `epkowa`; a direct Rust driver does not need this layer.)*

### Key GT-X820 Capability & Query Replies
- **Two-phase legacy ESC queries** (`ESC !`, `ESC ?`, `ESC I`, `ESC i`, `ESC f`, `ESC S`): Phase 1 returns a 4-byte info block `[0x02, status_byte, len_lo, len_hi]`, where `status_byte` (`SYMBOL_605`) is `0x02 | (0x80 if fatal) | (0x10 if option_attached)`. **Critical**: `SYMBOL_605` must NOT issue `1B 03` while a scan stream (`1E 47`) is active — it reuses the cached status bytes (`DAT_00357268/69`). Phase 2 returns the `len`-byte payload:
  - **`ESC !` (1 B, `SYMBOL_604`)**: push-button status from `1E 85` (`1..=4`, else `0`).
  - **`ESC ?` (28 B, `SYMBOL_569`)**: raw `1B 13` firmware identity string.
  - **`ESC I` (19 B, `SYMBOL_565`)**: `"D2"`, `'R'` × `{400, 800, 1600, 3200}`, `'A'` `27200 × 37440` (3200 dpi base).
  - **`ESC i` (56 B FBF / 62 B TPU / 16 B no-TPU, `SYMBOL_564`)**: optical `6400`, sensor `0xAA`, 11 zero bytes, 0-terminated `u16 LE` main & sub DPI lists (FBF X: `{200,400,600,800,1200,1600,3200,6400,0}`, Y: `{200,240,320,400,600,800,1200,1600,3200,4800,6400,0}`; TPU X: `{100,200,300,400,600,800,1200,1600,3200,6400,0}`, Y: `{120,240,320,400,520,800,1200,1600,3200,4800,6400,9600,0}`).
  - **`ESC f` (42 B, `SYMBOL_558`)**: byte 0 = `0x01 | (0x80 fatal) | (0x02 warmup) | (0x04 tpu_attached)`; byte 6 = TPU status (`0x80` installed, `0xC0` enabled); bytes `[7..10]` = TPU area `0x21C0 × 0x7740`; bytes `[0x1A..0x21]` = 8 B model name from `1B 13[8..15]`.
  - **`ESC S` (45 B, `SYMBOL_570`)**: tagged legacy parameter dump (`'C',color,'R',xdpi,ydpi,'A',xo,yo,w,h,'D',depth,'B',ht,'L',br,'Z',gamma,'H',zh,zv,'M',cc,'Q',sharp,'g',spd,'K',mir,'s',aas,'t',thresh,'d',blk,'e',opt,'N',film`) read from `1E 53`.
- **`ESC w` → `ESC e` / `FS W` deferred warm-up (`SYMBOL_573` + `SYMBOL_557`)**: `ESC w` sets a pending flag (`this[0xC8] |= 0x80`) and replies `ACK`. The next `ESC e` or `FS W` queries `1E A1` (`& 3`) and sends `1E 77` (`'w'`) only if the currently active lamp mismatches the selected source, then clears the flag.
- **`ESC N` (`SYMBOL_567`)**: sets film type (`param_block[37]`): `0` = positive (always accepted), `1` = negative (accepted only if TPU attached).
- **`FS I` (80 B, `SYMBOL_589`)**: `"D2"`, base `6400`, min `200`, max `6400`, width limit `31200`, FBF `54400 × 74880`, ADF `0 × 0`, TPU `17280 × 61056` (if attached), caps `0x87` (TPU) / `0x81` (no TPU), 20 B model+version from `1B 13 [8..27]`, input/output depth `16 / 16`.
- **`FS F` (16 B, `SYMBOL_587`)**: byte 0 = `0x01 | (0x80 fatal/cover) | (0x02 warmup)`; byte 1 = ADF (`0x00`); **byte 2** = TPU (`0x80` installed, `0xC0` enabled, `| 0x21` if cover open). Updates internal `warmup_active` (`this+0xC0`) from `1B 03` bit `0x01`.
- **`FS W` (39 B, `SYMBOL_591`) / `FS S` (38 B, `SYMBOL_590`)**: maps to `stESC_CMD` (`1E 53` / `1E 57`; note `libesintA1` persists `1E 57` at scan start in `SYMBOL_650`): `[0..3]` X DPI, `[4..7]` Y DPI, `[8..11]` X off, `[12..15]` Y off, `[16..19]` width, `[20..23]` height, `[24]` color (`0x00, 0x10, 0x12, 0x13, 0x20, 0x30`), `[25]` depth (`1, 8, 16`), `[26]` option (`0`=FBF, `1/4`=TPU, `3`=TPU IR), `[27]` mode (`0`), `[28]` block lines, `[29]` gamma (`3` or `4`), `[33]` threshold, `[37]` film type (`0`=pos, `1`=neg).
- **`FS G` (14 B header + blocks, `SYMBOL_588`)**: `[0]=0x02, [1]=status, [2..5]=block_size, [6..9]=num_full_blocks, [10..13]=last_block_size`; each block ends with a 1-byte `0x00` status byte and waits for `0x06` (`ACK`) or `0x18` (`CAN`). If `warmup_active` is set, returns `[0x02, status | 0x80, 0...]` immediately without calibrating.
- **`ESC G` (6 B per-block header + block, `SYMBOL_561`)**: `[0]=0x02, [1]=status | color_bits | (0x20 if last), [2..3]=bytes_per_line, [4..5]=lines`, followed by `bytes_per_line * lines` bytes (no trailing status byte), waiting for `0x06` (`ACK`) before sending the next 6-byte header.
- **Carriage position read (`SYMBOL_848`)**: uses `1E 86` when TPU is attached, or `1B 25 0x0037F844` (32-bit register read) when FBF-only (`tpu_attached == false`).
