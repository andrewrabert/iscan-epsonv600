# 05 — Timing, Synchronization & Real-Hardware Pacing

Timing on the Epson Perfection V600 (GT-X820) operates across **four coupled layers**: microsecond-level CCD/motor hardware lockstep, millisecond-level mechanical/optical settling sleeps on the host, second-level lamp warm-up polling, and 30-second USB bulk transfer timeouts. Getting any layer wrong will not necessarily fail against an instant-response mock, but **will** cause carriage jitter, dark-current corruption, or USB pipe stalls on physical hardware.

---

## 1. Hardware Microsecond Synchronization (CCD ↔ TG ↔ Motor ↔ Lamp)

During a scan (`1E 47` / `1E 48`), the ASIC runs the **CCD shift clock**, **Timing Generator (TG)**, **lamp PWM**, and **stepper motor timer** off a single line period (`line_period_us`, programmed in `1E 21[0..2]`).

### 1.1 Master TG Clock Domains
| Mode | Condition (`SYMBOL_489`) | TG Clock | Tick Resolution | `T(us)` Formula |
|---|---|---|---|---|
| **High-speed FBF** | `is_fbf && req_x_dpi <= 1600` (`1E 11` bit 7 = `1`) | **3.333 MHz** | `300 ns` | `(us * 10) / 3` |
| **Standard / TPU / 3200–6400 FBF** | otherwise (`1E 11` bit 7 = `0`) | **2.000 MHz** | `500 ns` | `us * 2` |

### 1.2 Line Period Budget & Constraints
Every CCD line period `line_period_us` must satisfy **three hard constraints**:
1. **Quantum alignment**: Must be an exact integer multiple of `period_quantum` (`Q` from `scan_y_tables` in `tables.json`: `16, 32, 40, 64, 80, 128, 320, or 640` µs).
2. **Physical serial readout floor (`min_line_period`)**:
   - The CCD cannot shift out pixels faster than the AFE/pixel clock.
   - Non-fast-dump floor: `align_up(((total_ccd_pixels + 1) >> 1) + M, Q)` where overhead margin **`M = 184 µs`** (3.333 MHz) or **`200 µs`** (2.0 MHz).
   - High-res 3200/6400 dpi sub-window fast-dump (`SYMBOL_470/471/472`): discards unused leading/trailing CCD pixels at 2×/4× speed (`div = 2` @ 3200 dpi, `div = 4` @ 6400 dpi) so `min_line_period` shrinks proportionally to the scanned width rather than all 57,568 pixels.
   - Additional FBF clamp (`SYMBOL_482`): `min_line_time_us = (end_px * 3)/10 + 184` (high-speed) or `(end_px >> 1) + 200` (standard).
3. **Exposure / shutter containment**:
   - In FBF & TPU Positive modes, `lamp_pwm <= line_period_us` (typically `lamp_on_max = line_period_us - 200` µs).
   - In TPU Negative mode (`SYMBOL_473`), per-channel electronic shutters `(sh_r, sh_g, sh_b)` expand `line_period_us` by `span + 400 µs`, aligned up to `Q`.
   - Each electronic shutter pulse in the 64-entry TG schedule (`0x00000000`) has a fixed **100 µs** width (`+333` ticks @ 3.333 MHz, `+200` ticks @ 2.0 MHz), and the TG closes **8 ticks** (`2.4 µs` / `4.0 µs`) before `line_period_us` wraps.

### 1.3 Stepper Motor ↔ CCD Phase Lock
The carriage stepper motor has a **1600 dpi native step base** (`motor_num / motor_den = req_y_dpi / 1600` in lowest terms). During scanning, every line period maps to an exact motor step period:

```
T_step_us = (motor_num * line_period_us) / motor_den
PPS       = 1_000_000 / T_step_us = (motor_den * 1_000_000) / (line_period_us * motor_num)
```

| Profile | Motor Speed (PPS) | Stepping Mode | Ramp Table (`0x02010000`) |
|---|---|---|---|
| **0** | `>= 2000` | Full/fast (`div = 1`) | 512 accel + 256 decel entries in **µs** (`400 PPS` → `PPS`) |
| **1** | `700 .. 1999` | Half-step (`div = 2`) | 512 accel (+ 512 decel if padded) entries in **µs / 2** (`400 PPS` → `PPS`) |
| **2** | `< 700` | Micro-step constant speed | 1 entry: `T_step_us >> 4` (no kinematic ramp; starts directly at cruise) |

- Every kinematic ramp starts from **`400 PPS` (`2500 µs/step`)** so the stepper never loses torque/misses steps on startup, and reaches exact `T_step_us` on its final entry — timed so the carriage finishes `lead_in_steps` right as optical line 0 reaches the scan window.
- **Physical consequence of USB read stalls**: During `1E 47`, the ASIC streams pixels into a finite onboard SDRAM buffer while stepping. If the host pauses Bulk IN reads long enough to fill the scanner's SDRAM buffer, the firmware must decelerate, back-step, and re-accelerate the carriage ("backtracking"), which degrades speed and can trigger timeouts if prolonged. Keep Bulk IN reads draining continuously in `<= 0xC800` (51,200 B) chunks.

---

## 2. Explicit Host Sleeps (`SYMBOL_819` → `usleep(ms * 1000)`)

`libesintA1.so.2.0.1` performs **exactly four** explicit host sleeps across the entire binary. All four exist to match physical mechanical, optical, or firmware-drain latencies:

### 2.1 Post-Slew Motor Travel + Settling Wait (`SYMBOL_511`, after `1E 05`)
`esfwA1.bin` (`0x0200453E`) ACKs `1E 05` **immediately** and drives the stepper asynchronously via hardware timer interrupts while holding `status[0] & 0x42 != 0`.

Before polling `1B 03` (`SYMBOL_501`), the host **must** compute the exact physical travel time `travel_us`, add a mechanical settling margin, and sleep:

| Move Distance (`steps`) | `travel_us` Formula |
|---|---|
| `< 640` (`0x280`) | `steps * 2208` (`0x8A0`, constant speed `138 << 4 = 2208 µs/step`) |
| `640 .. 1027` | `(steps - 512) * 250 + 2 * 117_070` (`250 µs` cruise + 256-step accel/decel) |
| `>= 1028` (`0x404`, FBF) | `(steps - 768) * 160 + 2 * 154_700` (`160 µs` cruise + 512/256 ramps) |
| `>= 1028` (`0x404`, TPU) | `(steps - 768) * 222 + 2 * 209_590` (`222 µs` cruise + 512/256 ramps) |

```rust
let travel_ms = travel_us / 1000;
let sleep_ms = if travel_ms + 1 > 799 {
    travel_ms + 701 // 0x2BD margin for long slews
} else {
    travel_ms + 401 // 0x191 margin for short/medium slews
};
sleep(Duration::from_millis(sleep_ms as u64));
wait_ready()?; // poll 1B 03 until (s0 & 0x42) == 0
```

**Why this matters**: `SYMBOL_501` tight-polls `1B 03` with zero inter-poll delay. Sleeping through the slew avoids flooding the S1C33 USB interrupt handler during high-rate stepper interrupts and gives the carriage belt 400–700 ms to damp mechanical vibration before calibration or imaging starts.

### 2.2 Scan Cancel Drain Wait (`SYMBOL_562`, after `1E 18`)
```rust
write_bulk(&[0x1E, 0x18])?;
sleep(Duration::from_millis(1000));
read_bulk(&mut reply_1b)?;
```
**Why this matters**: Mid-scan `1E 18` interrupts `esfwA1.bin`'s `1E 47` loop. The firmware needs time to decelerate the carriage cleanly, stop the ASIC DMA engine, flush queued USB FIFO packets, and queue the 1-byte cancel reply.

### 2.3 IR Dark Shading Lamp-Off Optical Decay (`SYMBOL_675`)
```rust
// Turn IR lamp OFF (1E A2 0B or 05)
set_lamp_off()?;
sleep(Duration::from_millis(300));
// Capture 64 dark shading lines
```
**Why this matters**: Allows the IR illumination driver/emitter to decay completely to zero output before integrating 64 lines of dark reference. Without the 300 ms wait, residual illumination inflates the dark pedestal and biases IR shading correction.

### 2.4 Fast-Mode Toggle Settling (`SYMBOL_496`, `1E 68` `'h'`)
When writing `1` to `1E 68`, `libesintA1` sleeps **`2000 ms`** before reading the final 1-byte status. (Only relevant if implementing the optional fast-preview preset path.)

---

## 3. Busy Polling vs. Synchronous Commands in `esfwA1.bin`

| Command | Firmware Execution Model | Host Wait Requirement |
|---|---|---|
| `1B 03` | Synchronous (~0.1 ms) | Immediate 2-byte status reply `[s0, s1]`. |
| `1B 40` (`'@'`, reset) | May home/reset hardware | Send `1B 40` (expect ACK within 30s), then call `wait_ready()` (`1B 03` `& 0x42 == 0`). |
| `1E 05` (exec slew) | **Asynchronous** (ACKs immediately; runs on timer IRQ) | **Sleep `travel_ms + 401/701 ms`**, then `wait_ready()`. |
| `1E FA` (home FBF) | Synchronous carriage homing | May take several seconds for full-bed return; rely on 30s USB timeout, then `wait_ready()`. |
| `1E 47` / `1E 48` (scan) | Streaming DMA (no header ACK) | Call `wait_ready()` **before** sending; drain Bulk IN blocks (`block_lines * line_bytes + 8`) until done; call `wait_ready()` after calibration captures. |
| `1E A2` (lamp on/off) | Synchronous ACK, **asynchronous warm-up** | After ACK, check `1B 03` bit `0x01` (warm-up); see §4. |
| `1E 04` (cal poll) | Asynchronous poll (used only with unused `1E 46`) | Poll until byte `!= 0x02` (`0x00`=done, `0x03`=error). |

**Polling note for Rust**: `libesintA1`'s `SYMBOL_501` loops `1B 03` with zero delay. On a real USB bus, adding a tiny `5–10 ms` sleep between `1B 03` retries when `(s0 & 0x42) != 0` reduces USB bus chatter without affecting correctness, while preserving the initial `SYMBOL_511` travel sleep.

---

## 4. Lamp Warm-Up State Machine (`1B 03` Bit `0x01` & `1E 77`)

1. Turning a lamp ON via `1E A2` (or triggering warm-up via `1E 77` `'w'`) may cause `esfwA1.bin` to assert **`status[0] & 0x01`** (warming up) in `1B 03`.
2. **In `libesintA1` + `epkowa` (ESC/I mode)**:
   - `SYMBOL_494` checks `1B 03` immediately after `1E A2`. If `s0 & 0x01 != 0`, it sets `warming_up = true` (`this+0xC0 = 1`) and aborts `FS G` / `ESC G` with status bit `0x80` and zero block sizes.
   - `epkowa` (`backend/epkowa.c`: `check_warmup` & `sane_start`) catches the error, polls `FS F` / `ESC f` (which surfaces `s0 & 0x01` as `FSF_STATUS_WU = 0x02`) **once per second for up to 60 seconds**, and retries `FS G` once `WU` clears.
3. **In a standalone Rust driver (direct-to-USB)**:
   - After `1E A2` (lamp ON), poll `1B 03` every `500–1000 ms` (up to `60 s` timeout) until `(s0 & 0x01) == 0` AND `(s0 & 0x42) == 0` before beginning calibration.
   - Although the V600 uses a ReadyScan LED (warming up much faster than CCFL scanners), handling bit `0x01` cleanly prevents cold-lamp calibration failures after power-on or sleep.

---

## 5. USB Bulk Timeouts & Host RTC (`1E E1`)

- **USB Bulk Timeout**: `sanei/sanei_usb.c` configures **`30,000 ms` (30 seconds)** for all USB Bulk IN and Bulk OUT transfers (`libusb_timeout = 30 * 1000`). Use at least **30 seconds** in a Rust `nusb`/`rusb` driver — slow 6400 dpi / TPU negative exposures, `1E FA` homing from the far end of the bed, and `1B 40` resets can all exceed 5–15 seconds on a single transfer.
- **Host RTC Hour Counter (`1E E1`)**: Sent once during initialization (`SYMBOL_599`, after `wait_ready()`):
  ```rust
  // Epoch: 2002-01-01 00:00:00 UTC (0x3C26700), wraps every 4 years = 1461 days (0x7861F80 s)
  let t = unix_secs.saturating_sub(0x03C2_6700);
  let hours: u32 = ((t % 0x0786_1F80) / 3600 + 24) as u32;
  // Payload: [0x0B, 0x00, hours_le[0], hours_le[1], hours_le[2], hours_le[3]]
  ```
  Used by firmware to track elapsed wall-clock hours between sessions (lamp aging / warm-up heuristic).
