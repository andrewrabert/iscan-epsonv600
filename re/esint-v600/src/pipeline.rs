//! Host-side image acquisition pipeline, CCD L2L deinterlacing, filters,
//! resampling, gamma LUT composition, and output formatting for the V600 (GT-X820).

use crate::tables::*;
use crate::timing::ScanContext;
use crate::usb::V600Usb;

// ============================================================================
// Gamma LUT Estimation, Composition & Hardware Upload (`SYMBOL_519`, `518`, `803`, `799`)
// ============================================================================

/// Estimate gamma code (`10, 15, 20`) from a 256-entry user LUT (`SYMBOL_519`).
pub fn estimate_gamma_code(lut: &[u8; 256]) -> u8 {
    let last = lut[255];
    let mut idx = 255usize;
    loop {
        idx = idx.saturating_sub(1);
        if idx == 0 || lut[idx] != last {
            break;
        }
    }
    let u = idx as i32;
    let mut acc = u * 30;
    let mut g = 30u16;
    loop {
        if acc < 0x0A00 {
            let clamped = g.min(20);
            return ((clamped / 5) * 5) as u8;
        }
        acc -= u;
        if g - 1 == 9 {
            return 10;
        }
        g -= 1;
    }
}

/// Normalize per-channel gamma codes (`SYMBOL_518`).
pub fn normalize_gamma_codes(ctx: &mut ScanContext) {
    if ctx.is_fbf || ctx.is_ir || ctx.film_type == 1 {
        ctx.gamma_codes = [10, 10, 10];
    } else if ctx.film_type == 0 {
        let m = ctx.gamma_codes[0]
            .min(ctx.gamma_codes[1])
            .min(ctx.gamma_codes[2]);
        ctx.gamma_codes = [m, m, m];
    }
}

/// Compose a 4096-entry 16-bit hardware gamma LUT from a 256-byte host LUT (`SYMBOL_803`).
pub fn compose_gamma_lut(host_lut: &[u8; 256], gamma_mode: u8, gamma_code: u8) -> [u16; 4096] {
    let mut h12 = [0u16; 4096];
    let mut dst_idx = 0usize;
    let mut prev: i64 = ((((host_lut[0] as u16) << 8) | host_lut[0] as u16) >> 4) as i64;
    let mut last_val: i32 = 0;

    for i in 0..255usize {
        let next: i64 = ((((host_lut[i + 1] as u16) << 8) | host_lut[i + 1] as u16) >> 4) as i64;
        let steps = (((i as i32 + 1) * 16 - (i as i32 >> 4)) + ((i as i32 + 1) >> 4) - (i as i32) * 16) as usize;
        if steps != 0 {
            let delta = ((next - prev) * 16) / (steps as i64);
            let mut acc: i64 = 0;
            for _ in 0..steps {
                last_val = (prev + (acc >> 4)) as i32;
                h12[dst_idx] = last_val as u16;
                dst_idx += 1;
                acc += delta;
            }
        }
        prev = next;
    }
    let mut final_v = last_val as u16;
    if final_v > 0x0FF0 {
        final_v = 0x0FFF;
    }
    if dst_idx < 4096 {
        h12[dst_idx] = final_v;
    }

    let curve_idx = ((gamma_code.saturating_sub(10)) / 5).min(2) as usize;
    let mut out = [0u16; 4096];

    if gamma_mode == 4 {
        let base = &GAMMA_POWER_4096[curve_idx];
        for i in 0..4096 {
            out[i] = h12[(base[i] >> 4) as usize];
        }
    } else {
        // gamma_mode == 3: interpolate 256-entry base curve 16x to 4096 entries
        let base = &GAMMA_LINEAR_256[curve_idx];
        let mut p = 0usize;
        let mut u_prev = base[0] as i64;
        for i in 0..255usize {
            let u_next = base[i + 1] as i64;
            let step = ((u_next - u_prev) * 16) / 16;
            let mut acc = 0i64;
            for _ in 0..16 {
                let v = ((u_prev + (acc >> 4)) as u16) >> 4;
                out[p] = h12[v as usize];
                p += 1;
                acc += step;
            }
            u_prev = u_next;
        }
        let u_last = base[255] as u16;
        for _ in 0..16 {
            if p < 4096 {
                out[p] = h12[(u_last >> 4) as usize];
                p += 1;
            }
        }
    }

    out
}

/// Compose and upload R/G/B 4096×16-bit gamma LUTs (`SYMBOL_799`).
pub fn upload_gamma_luts(
    usb: &mut V600Usb,
    ctx: &ScanContext,
    user_luts: &[[u8; 256]; 3],
) -> Result<(), String> {
    let mono = (ctx.color_mode & 0x0F) == 0;
    for ch in 0..3 {
        let src_ch = if mono { 0 } else { ch };
        let lut = compose_gamma_lut(&user_luts[src_ch], ctx.gamma_mode, ctx.gamma_codes[src_ch]);
        usb.cmd_sram_write_u16(0x02, SRAM_GAMMA_4096_ADDRS[ch], &lut)?;
    }
    Ok(())
}

// ============================================================================
// CCD Line-to-Line (L2L) Deinterlacer (`SYMBOL_678..702`)
// ============================================================================

#[derive(Debug, Clone)]
pub struct L2LConfig {
    pub ccd_mode_idx: u8,
    pub hw_bpp: u8,
    pub color_mode: u8,
    pub hw_single_ch: bool,
    pub hw_start_px: u32,
    pub width: usize,
    pub d_color: usize,
    pub d80: usize,
    pub d400: usize,
    pub max_depth: usize,
}

/// Query `1E 97` (when `req_y_dpi >= 3200` and `option < 3`) and compute L2L depths (`SYMBOL_679` / `691`).
pub fn compute_l2l_config(usb: &mut V600Usb, ctx: &mut ScanContext) -> Result<L2LConfig, String> {
    let mut spacing_1600 = 40.0f64;
    let mut use_1e97 = false;

    if ctx.req_y_dpi >= 3200 && ctx.option < 3 {
        let idx_1based: Option<usize> = if ctx.is_tpu {
            match ctx.req_y_dpi {
                3200 | 4000 => Some(4),
                4800 | 5600 => Some(5),
                6400 | 8000 => Some(6),
                9600 => Some(7),
                _ => None,
            }
        } else {
            match ctx.req_y_dpi {
                3200 => Some(1),
                4800 => Some(2),
                6400 => Some(3),
                _ => None,
            }
        };
        if let Some(i1) = idx_1based {
            let tbl = usb.cmd_read_color_spacing()?;
            let v = tbl[i1 - 1] as f64 / 100.0;
            if (39.0..=41.0).contains(&v) {
                spacing_1600 = v;
                use_1e97 = true;
            }
        }
    }

    let d400 = (ctx.req_y_dpi / 400) as usize;
    let d80 = (ctx.req_y_dpi / 80) as usize;
    let d_color = if use_1e97 {
        ((ctx.req_y_dpi as f64 * spacing_1600) / 1600.0) as usize
    } else {
        (ctx.req_y_dpi / 40) as usize
    };

    let max_depth = if ctx.hw_single_ch {
        match ctx.color_mode {
            0x10 => 2 * d_color,
            0x30 => 0,
            _ => d_color,
        }
    } else {
        match ctx.ccd_mode_idx {
            0 => 2 * d_color + d80 + d400,
            1 => 2 * d_color + d400,
            _ => 2 * d_color,
        }
    };

    ctx.l2l_max_depth = max_depth as u32;

    Ok(L2LConfig {
        ccd_mode_idx: ctx.ccd_mode_idx,
        hw_bpp: ctx.hw_bpp,
        color_mode: ctx.color_mode,
        hw_single_ch: ctx.hw_single_ch,
        hw_start_px: ctx.hw_start_px,
        width: ctx.pre_sw_width as usize,
        d_color,
        d80,
        d400,
        max_depth,
    })
}

/// Generic ring buffer for one L2L channel/phase sub-stream.
struct RingBuf {
    depth: usize,
    start_at: usize,
    slots: Vec<Vec<u8>>,
    head: usize,
}

impl RingBuf {
    fn new(depth: usize, max_depth: usize, slot_bytes: usize) -> Self {
        Self {
            depth,
            start_at: max_depth - depth,
            slots: vec![vec![0u8; slot_bytes]; depth + 1],
            head: 0,
        }
    }

    fn write_slot(&mut self, raw_line: usize) -> Option<&mut [u8]> {
        if raw_line < self.start_at {
            return None;
        }
        let idx = if raw_line < self.start_at + self.depth {
            (self.head + (raw_line - self.start_at)) % (self.depth + 1)
        } else {
            (self.head + self.depth) % (self.depth + 1)
        };
        Some(&mut self.slots[idx])
    }

    fn read_front(&self) -> &[u8] {
        &self.slots[self.head]
    }

    fn rotate(&mut self) {
        self.head = (self.head + 1) % (self.depth + 1);
    }
}

pub struct L2LDeinterlacer {
    cfg: L2LConfig,
    rings: Vec<RingBuf>,
    raw_lines_pushed: usize,
}

impl L2LDeinterlacer {
    pub fn new(cfg: L2LConfig) -> Self {
        let bps = (cfg.hw_bpp as usize) / 8;
        let mut rings = Vec::new();
        if !cfg.hw_single_ch {
            match cfg.ccd_mode_idx {
                0 => {
                    // 4-staggered RGB: 12 ring buffers (B0..3, G0..3, R0..3)
                    let sub_w = (cfg.width + 3) / 4;
                    let slot_bytes = sub_w * bps;
                    let dc = cfg.d_color;
                    let d80 = cfg.d80;
                    let d400 = cfg.d400;
                    let depths = [
                        2 * dc + d80 + d400,
                        2 * dc + d80,
                        2 * dc + d400,
                        2 * dc,
                        dc + d80 + d400,
                        dc + d80,
                        dc + d400,
                        dc,
                        d80 + d400,
                        d80,
                        d400,
                        0,
                    ];
                    for &d in &depths {
                        rings.push(RingBuf::new(d, cfg.max_depth, slot_bytes));
                    }
                }
                1 => {
                    // 2-staggered RGB: 6 ring buffers (B0..1, G0..1, R0..1)
                    let sub_w = (cfg.width + 1) / 2;
                    let slot_bytes = sub_w * bps;
                    let dc = cfg.d_color;
                    let d400 = cfg.d400;
                    let depths = [2 * dc + d400, 2 * dc, dc + d400, dc, d400, 0];
                    for &d in &depths {
                        rings.push(RingBuf::new(d, cfg.max_depth, slot_bytes));
                    }
                }
                _ => {
                    // 1-line RGB: 3 ring buffers (B, G, R)
                    let slot_bytes = cfg.width * bps;
                    let dc = cfg.d_color;
                    let depths = [2 * dc, dc, 0];
                    for &d in &depths {
                        rings.push(RingBuf::new(d, cfg.max_depth, slot_bytes));
                    }
                }
            }
        }
        Self {
            cfg,
            rings,
            raw_lines_pushed: 0,
        }
    }

    /// Push one compacted raw hardware line (BGR order). Returns `Some(aligned_rgb_line)` once primed.
    pub fn push_line(&mut self, raw_line: &[u8]) -> Option<Vec<u8>> {
        let idx = self.raw_lines_pushed;
        self.raw_lines_pushed += 1;

        if self.cfg.hw_single_ch {
            if idx < self.cfg.max_depth {
                return None;
            }
            return Some(raw_line.to_vec());
        }

        let bps = (self.cfg.hw_bpp as usize) / 8;
        let w = self.cfg.width;

        match self.cfg.ccd_mode_idx {
            0 => {
                // 4-staggered (`SYMBOL_679`): `ring_to_xmod[p]` is the `(x & 3)` routed to ring `p`.
                let ring_to_xmod: [usize; 4] = match self.cfg.hw_start_px & 3 {
                    0 => [2, 0, 3, 1],
                    1 => [1, 3, 2, 0],
                    2 => [0, 2, 1, 3],
                    _ => [3, 1, 0, 2],
                };
                // Invert to map `(x & 3) -> ring p`
                let mut xmod_to_ring = [0usize; 4];
                for p in 0..4 {
                    xmod_to_ring[ring_to_xmod[p]] = p;
                }
                // Wire order is RGB ([0]=R, [1]=G, [2]=B).
                // Rings [0..4]=B (input ch 2, deepest), [4..8]=G (ch 1), [8..12]=R (ch 0, shallowest).
                for (ring_ch, wire_ch) in [(0usize, 2usize), (1, 1), (2, 0)] {
                    for p in 0..4 {
                        let ring_idx = ring_ch * 4 + p;
                        if let Some(dst) = self.rings[ring_idx].write_slot(idx) {
                            let mut x = ring_to_xmod[p];
                            while x < w {
                                let src_off = (x * 3 + wire_ch) * bps;
                                let dst_off = (x >> 2) * bps;
                                dst[dst_off..dst_off + bps]
                                    .copy_from_slice(&raw_line[src_off..src_off + bps]);
                                x += 4;
                            }
                        }
                    }
                }
                if idx < self.cfg.max_depth {
                    return None;
                }
                // Pop aligned RGB: R = ring[8 + p], G = ring[4 + p], B = ring[0 + p]
                let mut out = vec![0u8; w * 3 * bps];
                for x in 0..w {
                    let p = xmod_to_ring[x & 3];
                    let pos = (x >> 2) * bps;
                    let r_src = &self.rings[8 + p].read_front()[pos..pos + bps];
                    let g_src = &self.rings[4 + p].read_front()[pos..pos + bps];
                    let b_src = &self.rings[p].read_front()[pos..pos + bps];
                    let dst_base = x * 3 * bps;
                    out[dst_base..dst_base + bps].copy_from_slice(r_src);
                    out[dst_base + bps..dst_base + 2 * bps].copy_from_slice(g_src);
                    out[dst_base + 2 * bps..dst_base + 3 * bps].copy_from_slice(b_src);
                }
                for r in &mut self.rings {
                    r.rotate();
                }
                Some(out)
            }
            1 => {
                // 2-staggered (`SYMBOL_691`):
                // When `(hw_start_px & 1) == 0`: ring 0 (deep) gets even x (0), ring 1 (shallow) gets odd x (1).
                // When `(hw_start_px & 1) == 1`: ring 0 (deep) gets odd x (1), ring 1 (shallow) gets even x (0).
                let ring_to_xmod: [usize; 2] = if (self.cfg.hw_start_px & 1) == 0 {
                    [0, 1]
                } else {
                    [1, 0]
                };
                let xmod_to_ring: [usize; 2] = ring_to_xmod; // self-inverse for 2 elements
                for (ring_ch, wire_ch) in [(0usize, 2usize), (1, 1), (2, 0)] {
                    for p in 0..2 {
                        let ring_idx = ring_ch * 2 + p;
                        if let Some(dst) = self.rings[ring_idx].write_slot(idx) {
                            let mut x = ring_to_xmod[p];
                            while x < w {
                                let src_off = (x * 3 + wire_ch) * bps;
                                let dst_off = (x >> 1) * bps;
                                dst[dst_off..dst_off + bps]
                                    .copy_from_slice(&raw_line[src_off..src_off + bps]);
                                x += 2;
                            }
                        }
                    }
                }
                if idx < self.cfg.max_depth {
                    return None;
                }
                let mut out = vec![0u8; w * 3 * bps];
                for x in 0..w {
                    let p = xmod_to_ring[x & 1];
                    let pos = (x >> 1) * bps;
                    let r_src = &self.rings[4 + p].read_front()[pos..pos + bps];
                    let g_src = &self.rings[2 + p].read_front()[pos..pos + bps];
                    let b_src = &self.rings[p].read_front()[pos..pos + bps];
                    let dst_base = x * 3 * bps;
                    out[dst_base..dst_base + bps].copy_from_slice(r_src);
                    out[dst_base + bps..dst_base + 2 * bps].copy_from_slice(g_src);
                    out[dst_base + 2 * bps..dst_base + 3 * bps].copy_from_slice(b_src);
                }
                for r in &mut self.rings {
                    r.rotate();
                }
                Some(out)
            }
            _ => {
                // Non-staggered 1-line RGB: rings [0]=B (wire ch 2), [1]=G (ch 1), [2]=R (ch 0)
                for (ring_ch, wire_ch) in [(0usize, 2usize), (1, 1), (2, 0)] {
                    if let Some(dst) = self.rings[ring_ch].write_slot(idx) {
                        for x in 0..w {
                            let src_off = (x * 3 + wire_ch) * bps;
                            let dst_off = x * bps;
                            dst[dst_off..dst_off + bps]
                                .copy_from_slice(&raw_line[src_off..src_off + bps]);
                        }
                    }
                }
                if idx < self.cfg.max_depth {
                    return None;
                }
                let mut out = vec![0u8; w * 3 * bps];
                let r_row = self.rings[2].read_front();
                let g_row = self.rings[1].read_front();
                let b_row = self.rings[0].read_front();
                for x in 0..w {
                    let pos = x * bps;
                    let dst_base = x * 3 * bps;
                    out[dst_base..dst_base + bps].copy_from_slice(&r_row[pos..pos + bps]);
                    out[dst_base + bps..dst_base + 2 * bps].copy_from_slice(&g_row[pos..pos + bps]);
                    out[dst_base + 2 * bps..dst_base + 3 * bps]
                        .copy_from_slice(&b_row[pos..pos + bps]);
                }
                for r in &mut self.rings {
                    r.rotate();
                }
                Some(out)
            }
        }
    }
}

// ============================================================================
// Stage 1: Bright-Impulse Despike (`SYMBOL_719`)
// ============================================================================

pub fn despike_line(line: &mut [u8], width: usize, hw_bpp: u8) {
    if width < 3 {
        return;
    }
    if hw_bpp == 8 {
        for c in 0..3 {
            let mut i = 1usize;
            while i < width - 1 {
                let prev = line[(i - 1) * 3 + c] as u16;
                let cur = line[i * 3 + c] as u16;
                let next = line[(i + 1) * 3 + c] as u16;
                if cur > prev + 8 && cur > next + 8 {
                    line[i * 3 + c] = (prev.min(next) + 8) as u8;
                    i += 2;
                } else {
                    i += 1;
                }
            }
        }
    } else if hw_bpp == 16 {
        let get = |b: &[u8], x: usize, c: usize| -> u32 {
            let off = (x * 3 + c) * 2;
            u16::from_le_bytes([b[off], b[off + 1]]) as u32
        };
        for c in 0..3 {
            let mut i = 1usize;
            while i < width - 1 {
                let prev = get(line, i - 1, c);
                let cur = get(line, i, c);
                let next = get(line, i + 1, c);
                if cur > prev + 0x0800 && cur > next + 0x0800 {
                    let v = (prev.min(next) + 0x0800) as u16;
                    let off = (i * 3 + c) * 2;
                    line[off..off + 2].copy_from_slice(&v.to_le_bytes());
                    i += 2;
                } else {
                    i += 1;
                }
            }
        }
    }
}

// ============================================================================
// Stage 2: Half-Pixel Shift FIR Filter (`SYMBOL_735` 6-tap & `SYMBOL_734` 4-tap)
// ============================================================================

pub fn apply_fir_line(line: &mut [u8], width: usize, hw_bpp: u8, ccd_mode_idx: u8, fir_mode: u8) {
    if fir_mode == 0 || width < 4 {
        return;
    }
    if hw_bpp == 8 {
        let src = line.to_vec();
        let s = |x: usize, c: usize| -> i32 { src[x * 3 + c] as i32 };
        if ccd_mode_idx == 0 {
            if fir_mode != 2 {
                return;
            }
            for x in 0..width {
                for c in 0..3 {
                    let acc: i32 = if x == 0 {
                        12 * s(0, c) + 5 * s(1, c) - s(2, c)
                    } else if x == 1 {
                        4 * s(0, c) + 8 * s(1, c) + 5 * s(2, c) - s(3, c)
                    } else if x == 2 {
                        4 * s(0, c) + 4 * s(1, c) + 4 * s(2, c) + 5 * s(3, c) - s(4, c)
                    } else if x == width - 2 {
                        -s(x - 3, c) + 5 * s(x - 2, c) + 4 * s(x - 1, c) + 4 * s(x, c) + 4 * s(x + 1, c)
                    } else if x == width - 1 {
                        -s(x - 3, c) + 5 * s(x - 2, c) + 4 * s(x - 1, c) + 8 * s(x, c)
                    } else {
                        -s(x - 3, c) + 5 * s(x - 2, c) + 4 * s(x - 1, c) + 4 * s(x, c) + 5 * s(x + 1, c) - s(x + 2, c)
                    };
                    line[x * 3 + c] = if acc <= 0 {
                        0
                    } else {
                        ((acc as u32) >> 4).min(255) as u8
                    };
                }
            }
        } else {
            // 4-tap (`SYMBOL_734`)
            let (w_mid, w_edge0, w_edge1, w_last, div): (i32, i32, i32, i32, i32) = if fir_mode == 1 {
                (9, 8, 8, 17, 16)
            } else {
                (5, 4, 4, 9, 8)
            };
            for x in 0..width {
                for c in 0..3 {
                    let acc: i32 = if x == 0 {
                        w_edge0 * s(0, c) + w_mid * s(1, c) - s(2, c)
                    } else if x == width - 2 {
                        -s(x - 1, c) + w_mid * s(x, c) + w_edge1 * s(x + 1, c)
                    } else if x == width - 1 {
                        -s(x - 1, c) + w_last * s(x, c)
                    } else {
                        -s(x - 1, c) + w_mid * s(x, c) + w_mid * s(x + 1, c) - s(x + 2, c)
                    };
                    line[x * 3 + c] = if acc <= 0 {
                        0
                    } else {
                        (acc / div).min(255) as u8
                    };
                }
            }
        }
    } else if hw_bpp == 16 {
        let src = line.to_vec();
        let s = |x: usize, c: usize| -> i64 {
            let off = (x * 3 + c) * 2;
            u16::from_le_bytes([src[off], src[off + 1]]) as i64
        };
        if ccd_mode_idx == 0 {
            if fir_mode != 2 {
                return;
            }
            for x in 0..width {
                for c in 0..3 {
                    let acc: i64 = if x == 0 {
                        12 * s(0, c) + 5 * s(1, c) - s(2, c)
                    } else if x == 1 {
                        4 * s(0, c) + 8 * s(1, c) + 5 * s(2, c) - s(3, c)
                    } else if x == 2 {
                        4 * s(0, c) + 4 * s(1, c) + 4 * s(2, c) + 5 * s(3, c) - s(4, c)
                    } else if x == width - 2 {
                        -s(x - 3, c) + 5 * s(x - 2, c) + 4 * s(x - 1, c) + 4 * s(x, c) + 4 * s(x + 1, c)
                    } else if x == width - 1 {
                        -s(x - 3, c) + 5 * s(x - 2, c) + 4 * s(x - 1, c) + 8 * s(x, c)
                    } else {
                        -s(x - 3, c) + 5 * s(x - 2, c) + 4 * s(x - 1, c) + 4 * s(x, c) + 5 * s(x + 1, c) - s(x + 2, c)
                    };
                    let v = if acc <= 0 {
                        0u16
                    } else {
                        ((acc as u64) >> 4).min(65535) as u16
                    };
                    let off = (x * 3 + c) * 2;
                    line[off..off + 2].copy_from_slice(&v.to_le_bytes());
                }
            }
        } else {
            let (w_mid, w_edge0, w_edge1, w_last, div): (i64, i64, i64, i64, i64) = if fir_mode == 1 {
                (9, 8, 8, 17, 16)
            } else {
                (5, 4, 4, 9, 8)
            };
            for x in 0..width {
                for c in 0..3 {
                    let acc: i64 = if x == 0 {
                        w_edge0 * s(0, c) + w_mid * s(1, c) - s(2, c)
                    } else if x == width - 2 {
                        -s(x - 1, c) + w_mid * s(x, c) + w_edge1 * s(x + 1, c)
                    } else if x == width - 1 {
                        -s(x - 1, c) + w_last * s(x, c)
                    } else {
                        -s(x - 1, c) + w_mid * s(x, c) + w_mid * s(x + 1, c) - s(x + 2, c)
                    };
                    let v = if acc <= 0 {
                        0u16
                    } else {
                        (acc / div).min(65535) as u16
                    };
                    let off = (x * 3 + c) * 2;
                    line[off..off + 2].copy_from_slice(&v.to_le_bytes());
                }
            }
        }
    }
}

// ============================================================================
// Stage 3: 3-Line Vertical Streak Filter & 3x3 Chroma Smoother (`SYMBOL_635`/`636`/`637`)
// ============================================================================

pub struct StreakFilter {
    width: usize,
    hw_bpp: u8,
    thresh: [f64; 3],
    pass2: bool,
    tpu_area2_flag: bool,
    total_lines: usize,
    line_idx: usize,
    buf_l: [Vec<i32>; 2], // [0]=L[y-2], [1]=L[y-1]
    diff: [Vec<i32>; 2],  // [0]=diff[y-2], [1]=diff[y-1]
    score: [Vec<i64>; 2], // [0]=score[y-2], [1]=score[y-1]
    saved_last: Vec<u8>,
}

impl StreakFilter {
    pub fn new(
        width: usize,
        hw_bpp: u8,
        thresh: [u32; 3],
        pass2: bool,
        tpu_area2_flag: bool,
        total_lines: usize,
    ) -> Self {
        let n = width * 3;
        // `SYMBOL_636` @ 0x2446b: when 16-bit and `flag_1108` (`option == 3 || 4`), shift thresholds << 8
        let thresh_scale = if hw_bpp == 16 && tpu_area2_flag { 256.0 } else { 1.0 };
        Self {
            width,
            hw_bpp,
            thresh: [
                thresh[0] as f64 * thresh_scale,
                thresh[1] as f64 * thresh_scale,
                thresh[2] as f64 * thresh_scale,
            ],
            pass2,
            tpu_area2_flag,
            total_lines,
            line_idx: 0,
            buf_l: [vec![0; n], vec![0; n]],
            diff: [vec![0; n], vec![0; n]],
            score: [vec![0; n], vec![0; n]],
            saved_last: Vec::new(),
        }
    }

    fn compute_diff_and_score(&self, line: &[i32]) -> (Vec<i32>, Vec<i64>) {
        let w = self.width;
        let n = w * 3;
        let mut diff = vec![0i32; n];
        let mut score = vec![0i64; n];
        // `SYMBOL_636` @ 0x236ba & 0x24487: 16-bit uses div=256 when flag_1108==0, div=1 when flag_1108==1
        let div: i64 = if self.hw_bpp == 16 && !self.tpu_area2_flag { 256 } else { 1 };

        for x in 0..w {
            for c in 0..3 {
                let k = x * 3 + c;
                let avg = if x == 0 {
                    (line[k] + line[k + 3]) >> 1
                } else if x == w - 1 {
                    (line[k - 3] + line[k]) >> 1
                } else {
                    (line[k - 3] + line[k] + line[k + 3]) / 3
                };
                diff[k] = line[k] - avg;
            }
            let r = diff[x * 3] as i64;
            let g = diff[x * 3 + 1] as i64;
            let b = diff[x * 3 + 2] as i64;
            let drg = (r - g).abs() / div;
            let drb = (r - b).abs() / div;
            let dgb = (g - b).abs() / div;
            score[x * 3] = drg * drb;
            score[x * 3 + 1] = drg * dgb;
            score[x * 3 + 2] = dgb * drb;
        }
        (diff, score)
    }

    fn repair_line(&self, target: &mut [i32], d0: &[i32], d1: &[i32], d2: &[i32], prod: &[f64]) {
        let w = self.width;
        if w < 10 {
            return;
        }
        let d_h = 4.0f64 / 3.0f64;
        // `SYMBOL_635` @ 0x28022 & 0x280c0: d_c = 5/10 (0.5) when flag_1108==1, 7/10 (0.7) otherwise
        let d_c = if self.tpu_area2_flag { 0.5f64 } else { 0.7f64 };

        // Matches SYMBOL_637 do-while loop: ecx starts at 15 (x=4, 3*x+3=15) and exits when ecx > 3*w - 18,
        // meaning it executes one final iteration at 3*x+3 == 3*w - 15 (x == w - 6).
        for x in 4..=(w - 6) {
            for c in 0..3 {
                let k = x * 3 + c;
                if prod[k] <= self.thresh[c] {
                    continue;
                }
                let dk = d1[k];
                let abs_dk_h = (dk as f64 / d_h).abs();
                if (d1[k - 6].abs() as f64) >= abs_dk_h
                    || (d1[k + 6].abs() as f64) >= abs_dk_h
                    || (d1[k - 12].abs() as f64) >= abs_dk_h
                    || (d1[k + 12].abs() as f64) >= abs_dk_h
                {
                    continue;
                }
                let mut ch_dom = true;
                for c2 in 0..3 {
                    if c2 != c {
                        if ((d1[x * 3 + c2] as f64) / d_c).abs() >= (dk.abs() as f64) {
                            ch_dom = false;
                            break;
                        }
                    }
                }
                if !ch_dom {
                    continue;
                }
                let same_sign = (d0[k] > 0 && d1[k] > 0 && d2[k] > 0)
                    || (d0[k] < 0 && d1[k] < 0 && d2[k] < 0);
                if !same_sign {
                    continue;
                }
                let mid_avg = (target[k - 3] + target[k + 3]) >> 1;
                let cur_dev = (target[k] - mid_avg).abs();
                let next_dev = (target[k + 3] - ((target[k] + target[k + 6]) >> 1)).abs();
                if next_dev < cur_dev {
                    target[k] = mid_avg;
                }
            }
        }
    }

    fn chroma_smooth_3x3(&self, l0: &[i32], l1: &[i32], l2: &[i32]) -> Vec<i32> {
        let w = self.width;
        let n = w * 3;
        let max_val = if self.hw_bpp == 16 { 65535 } else { 255 };
        let mut out = vec![0i32; n];

        for x in 0..w {
            let mut avg = [0i32; 3];
            let mut res = [0i32; 3];
            for c in 0..3 {
                let k = x * 3 + c;
                let a = if x == 0 {
                    (l0[k] + l0[k + 3] + l1[k] + l1[k + 3] + l2[k] + l2[k + 3]) / 6
                } else if x == w - 1 {
                    (l0[k - 3] + l0[k] + l1[k - 3] + l1[k] + l2[k - 3] + l2[k]) / 6
                } else {
                    (l0[k - 3] + l0[k] + l0[k + 3]
                        + l1[k - 3] + l1[k] + l1[k + 3]
                        + l2[k - 3] + l2[k] + l2[k + 3])
                        / 9
                };
                avg[c] = a;
                res[c] = l1[k] - a;
            }
            let dl = (res[0] + res[1] + res[2]) / 3;
            for c in 0..3 {
                out[x * 3 + c] = (avg[c] + dl).clamp(0, max_val);
            }
        }
        out
    }

    fn decode_line(&self, raw: &[u8]) -> Vec<i32> {
        let n = self.width * 3;
        let mut v = Vec::with_capacity(n);
        if self.hw_bpp == 16 {
            for i in 0..n {
                v.push(u16::from_le_bytes([raw[i * 2], raw[i * 2 + 1]]) as i32);
            }
        } else {
            for i in 0..n {
                v.push(raw[i] as i32);
            }
        }
        v
    }

    fn encode_line(&self, v: &[i32]) -> Vec<u8> {
        if self.hw_bpp == 16 {
            let mut out = Vec::with_capacity(v.len() * 2);
            for &x in v {
                out.extend_from_slice(&(x.clamp(0, 65535) as u16).to_le_bytes());
            }
            out
        } else {
            v.iter().map(|&x| x.clamp(0, 255) as u8).collect()
        }
    }

    /// Push one line (`line_idx < total_lines`), returning `Some(output_line)` (1-line latency).
    pub fn push_line(&mut self, raw: &[u8]) -> Option<Vec<u8>> {
        if self.width < 5 || self.width > 110_000 {
            return Some(raw.to_vec());
        }
        let idx = self.line_idx;
        self.line_idx += 1;

        if idx + 1 == self.total_lines {
            self.saved_last = raw.to_vec();
        }

        let mut cur = self.decode_line(raw);
        let (d2, s2) = self.compute_diff_and_score(&cur);

        if idx == 0 {
            self.buf_l[0] = cur;
            self.diff[0] = d2;
            self.score[0] = s2;
            return None; // 1-line latency
        }
        if idx == 1 {
            self.buf_l[1] = cur;
            self.diff[1] = d2;
            self.score[1] = s2;
            return Some(self.encode_line(&self.buf_l[0]));
        }

        // idx >= 2: compute 3-line persistence product
        let n = self.width * 3;
        let mut prod = vec![0.0f64; n];
        for k in 0..n {
            prod[k] = (self.score[0][k] as f64) * (self.score[1][k] as f64) * (s2[k] as f64);
        }

        // Retroactively repair L[0] and L[1] on idx == 2
        if idx == 2 {
            let mut l0_tmp = self.buf_l[0].clone();
            self.repair_line(&mut l0_tmp, &self.diff[0], &self.diff[1], &d2, &prod);
            self.buf_l[0] = l0_tmp;

            let mut l1_tmp = self.buf_l[1].clone();
            self.repair_line(&mut l1_tmp, &self.diff[0], &self.diff[1], &d2, &prod);
            self.buf_l[1] = l1_tmp;
        }

        // Repair current line L[y]
        self.repair_line(&mut cur, &self.diff[0], &self.diff[1], &d2, &prod);

        // Pass 2: 3x3 chroma smoother on (L[y-2], L[y-1], repaired L[y])
        let out_vec = if self.pass2 {
            self.chroma_smooth_3x3(&self.buf_l[0], &self.buf_l[1], &cur)
        } else {
            self.buf_l[1].clone()
        };

        // Shift state forward
        self.buf_l.swap(0, 1);
        self.buf_l[1] = cur;
        self.diff.swap(0, 1);
        self.diff[1] = d2;
        self.score.swap(0, 1);
        self.score[1] = s2;

        Some(self.encode_line(&out_vec))
    }

    /// Flush the final buffered line (`line_idx == total_lines`).
    pub fn flush_last(&mut self) -> Option<Vec<u8>> {
        if self.total_lines == 0 {
            return None;
        }
        Some(self.saved_last.clone())
    }
}

// ============================================================================
// Stage 4: Horizontal Resampling & Vertical Moving Average
// ============================================================================

/// 2:1 software X downsample (`SYMBOL_846`).
pub fn downsample_x2(src: &[u8], out_width: usize, ch: usize, bpp: u8) -> Vec<u8> {
    if bpp == 8 {
        let mut out = vec![0u8; out_width * ch];
        for i in 0..out_width {
            for c in 0..ch {
                let a = src[(2 * i) * ch + c] as u16;
                let b = src[(2 * i + 1) * ch + c] as u16;
                out[i * ch + c] = ((a + b) >> 1) as u8;
            }
        }
        out
    } else if bpp == 16 {
        let mut out = vec![0u8; out_width * ch * 2];
        for i in 0..out_width {
            for c in 0..ch {
                let o1 = ((2 * i) * ch + c) * 2;
                let o2 = ((2 * i + 1) * ch + c) * 2;
                let a = u16::from_le_bytes([src[o1], src[o1 + 1]]) as u32;
                let b = u16::from_le_bytes([src[o2], src[o2 + 1]]) as u32;
                let v = ((a + b) >> 1) as u16;
                let od = (i * ch + c) * 2;
                out[od..od + 2].copy_from_slice(&v.to_le_bytes());
            }
        }
        out
    } else {
        // 1-bit packed
        let n_bytes = (out_width + 7) / 8;
        let mut out = vec![0u8; n_bytes];
        for i in 0..n_bytes {
            let b0 = *src.get(2 * i).unwrap_or(&0) as u16;
            let b1 = *src.get(2 * i + 1).unwrap_or(&0) as u16;
            let w = (b0 << 8) | b1;
            let anded = (w << 1) & w;
            let mut byte = 0u8;
            for bit in 0..8 {
                if ((anded >> (15 - 2 * bit)) & 1) != 0 {
                    byte |= 0x80 >> bit;
                }
            }
            out[i] = byte;
        }
        out
    }
}

/// IR horizontal linear resampler (`SYMBOL_703`).
pub fn resample_ir_x(src: &[u8], out_width: usize, ch: usize, bpp: u8, ir_x_zoom: u32) -> Vec<u8> {
    let u = ((ir_x_zoom / 10) * 65530) / 10_000;
    let step = 65530u32.saturating_sub(u);
    let mut acc = step;
    let mut src_i = 0usize;

    if bpp == 8 {
        let mut out = vec![0u8; out_width * ch];
        let max_src = src.len() / ch;
        if out_width == 0 || max_src == 0 {
            return out;
        }
        out[..ch].copy_from_slice(&src[..ch]);
        for j in 1..out_width {
            let i0 = src_i.min(max_src - 1);
            let i1 = (src_i + 1).min(max_src - 1);
            for c in 0..ch {
                let s0 = src[i0 * ch + c] as u32;
                let s1 = src[i1 * ch + c] as u32;
                let v = ((s1 * acc + s0 * (65530 - acc)) >> 1) / 32765;
                out[j * ch + c] = v.min(255) as u8;
            }
            acc += step;
            if acc >= 65530 {
                acc %= 65530;
                src_i += 2;
            } else {
                src_i += 1;
            }
        }
        out
    } else {
        let mut out = vec![0u8; out_width * ch * 2];
        let max_src = src.len() / (ch * 2);
        if out_width == 0 || max_src == 0 {
            return out;
        }
        out[..ch * 2].copy_from_slice(&src[..ch * 2]);
        for j in 1..out_width {
            let i0 = src_i.min(max_src - 1);
            let i1 = (src_i + 1).min(max_src - 1);
            for c in 0..ch {
                let o0 = (i0 * ch + c) * 2;
                let o1 = (i1 * ch + c) * 2;
                let s0 = u16::from_le_bytes([src[o0], src[o0 + 1]]) as u64;
                let s1 = u16::from_le_bytes([src[o1], src[o1 + 1]]) as u64;
                let v = (((s1 * acc as u64 + s0 * (65530 - acc) as u64) >> 1) / 32765).min(65535) as u16;
                let od = (j * ch + c) * 2;
                out[od..od + 2].copy_from_slice(&v.to_le_bytes());
            }
            acc += step;
            if acc >= 65530 {
                acc %= 65530;
                src_i += 2;
            } else {
                src_i += 1;
            }
        }
        out
    }
}

/// 2-line / 4-line vertical moving average (`DAT_003587fc` / `DAT_003587fd`).
pub struct VerticalAvg {
    mode: u8, // 0=off, 2=2-line, 4=4-line
    bpp: u8,
    history: Vec<Vec<u8>>,
}

impl VerticalAvg {
    pub fn new(y_avg2: bool, y_avg4: bool, bpp: u8) -> Self {
        let mode = if y_avg4 {
            4
        } else if y_avg2 {
            2
        } else {
            0
        };
        Self {
            mode,
            bpp,
            history: Vec::new(),
        }
    }

    pub fn push(&mut self, line: Vec<u8>) -> Vec<u8> {
        if self.mode == 0 {
            return line;
        }
        self.history.push(line);
        let m = self.mode as usize;
        if self.history.len() > m {
            self.history.remove(0);
        }
        if self.history.len() < m {
            return self.history.last().unwrap().clone();
        }
        let n = self.history[0].len();
        let shift = if m == 4 { 2 } else { 1 };
        let mut out = vec![0u8; n];
        if self.bpp == 16 {
            for i in 0..(n / 2) {
                let mut s = 0u32;
                for h in &self.history {
                    s += u16::from_le_bytes([h[i * 2], h[i * 2 + 1]]) as u32;
                }
                let v = (s >> shift) as u16;
                out[i * 2..i * 2 + 2].copy_from_slice(&v.to_le_bytes());
            }
        } else {
            for i in 0..n {
                let mut s = 0u32;
                for h in &self.history {
                    s += h[i] as u32;
                }
                out[i] = (s >> shift) as u8;
            }
        }
        out
    }
}

// ============================================================================
// Stage 5: Dropout, Grayscale (20/60/20), 1-Bit Threshold (`SYMBOL_760`)
// ============================================================================

pub fn finalize_host_line(ctx: &ScanContext, line: &[u8]) -> Vec<u8> {
    let w = ctx.x_width as usize;

    let mut work = if ctx.dropout_mode != 0 {
        // Color dropout (`SYMBOL_730`): extract R(0), G(1), or B(2)
        let ch_idx = match ctx.color_mode {
            0x10 => 0usize,
            0x20 => 1usize,
            _ => 2usize, // 0x30
        };
        if ctx.hw_bpp == 16 {
            let mut out = vec![0u8; w * 2];
            for x in 0..w {
                let off = (x * 3 + ch_idx) * 2;
                out[x * 2..x * 2 + 2].copy_from_slice(&line[off..off + 2]);
            }
            out
        } else {
            let mut out = vec![0u8; w];
            for x in 0..w {
                out[x] = line[x * 3 + ch_idx];
            }
            out
        }
    } else if ctx.to_gray_sw {
        // RGB -> Grayscale (`SYMBOL_731`): (20*R + 60*G + 20*B) / 100
        if ctx.hw_bpp == 16 {
            let mut out = vec![0u8; w * 2];
            for x in 0..w {
                let o = x * 6;
                let r = u16::from_le_bytes([line[o], line[o + 1]]) as u32;
                let g = u16::from_le_bytes([line[o + 2], line[o + 3]]) as u32;
                let b = u16::from_le_bytes([line[o + 4], line[o + 5]]) as u32;
                let y = ((20 * r + 60 * g + 20 * b) / 100) as u16;
                out[x * 2..x * 2 + 2].copy_from_slice(&y.to_le_bytes());
            }
            out
        } else {
            let mut out = vec![0u8; w];
            for x in 0..w {
                let r = line[x * 3] as u32;
                let g = line[x * 3 + 1] as u32;
                let b = line[x * 3 + 2] as u32;
                out[x] = ((20 * r + 60 * g + 20 * b) / 100) as u8;
            }
            out
        }
    } else if ctx.line_seq_rgb {
        // Deinterleave RGB pixel-interleaved -> RRR...GGG...BBB...
        if ctx.out_bpp == 16 {
            let mut out = vec![0u8; w * 6];
            for x in 0..w {
                for c in 0..3 {
                    let s = (x * 3 + c) * 2;
                    let d = (c * w + x) * 2;
                    out[d..d + 2].copy_from_slice(&line[s..s + 2]);
                }
            }
            out
        } else {
            let mut out = vec![0u8; w * 3];
            for x in 0..w {
                out[x] = line[x * 3];
                out[w + x] = line[x * 3 + 1];
                out[2 * w + x] = line[x * 3 + 2];
            }
            out
        }
    } else {
        line[..ctx.host_out_line_bytes].to_vec()
    };

    if ctx.to_mono1_sw {
        // 1-bit thresholding (`SYMBOL_460`): MSB-first packed
        let n_bytes = (w + 7) / 8;
        let mut mono = vec![0u8; n_bytes];
        for x in 0..w {
            if work[x] >= ctx.threshold {
                mono[x >> 3] |= 0x80 >> (x & 7);
            }
        }
        work = mono;
    }

    work
}

// ============================================================================
// Streaming Scan Pipeline (`SYMBOL_484`, `762`, `697`, `760`)
// ============================================================================

pub struct ScanPipeline {
    ctx: ScanContext,
    l2l: L2LDeinterlacer,
    streak: Option<StreakFilter>,
    vavg: VerticalAvg,
    usb_blocks_read: u32,
    raw_line_queue: std::collections::VecDeque<Vec<u8>>,
    lines_emitted: u32,
    streak_flushed: bool,
}

impl ScanPipeline {
    pub fn new(ctx: ScanContext, l2l_cfg: L2LConfig) -> Self {
        let streak = if ctx.streak_enabled && !ctx.hw_single_ch && ctx.hw_bpp >= 8 {
            Some(StreakFilter::new(
                ctx.pre_sw_width as usize,
                ctx.hw_bpp,
                ctx.streak_thresh,
                ctx.pass2_chroma_smooth,
                ctx.option == 3 || ctx.option == 4,
                ctx.y_lines as usize,
            ))
        } else {
            None
        };
        let vavg = VerticalAvg::new(ctx.y_avg2, ctx.y_avg4, ctx.post_sw_bpp);
        Self {
            ctx,
            l2l: L2LDeinterlacer::new(l2l_cfg),
            streak,
            vavg,
            usb_blocks_read: 0,
            raw_line_queue: std::collections::VecDeque::new(),
            lines_emitted: 0,
            streak_flushed: false,
        }
    }

    fn read_next_raw_line(&mut self, usb: &mut V600Usb) -> Result<Option<Vec<u8>>, String> {
        if self.raw_line_queue.is_empty() {
            if self.usb_blocks_read >= self.ctx.usb_num_blocks {
                return Ok(None);
            }
            let is_last = self.usb_blocks_read + 1 == self.ctx.usb_num_blocks;
            let n_lines = if is_last {
                self.ctx.usb_last_block_lines as usize
            } else {
                self.ctx.usb_block_lines as usize
            };
            let raw_stride = self.ctx.raw_usb_line_bytes;
            let compact_stride = self.ctx.l2l_buf_line_bytes;
            let mut blk = vec![0u8; n_lines * raw_stride + 8];
            usb.read_bulk_chunked(&mut blk)?;
            self.usb_blocks_read += 1;

            for i in 0..n_lines {
                let start = i * raw_stride;
                self.raw_line_queue
                    .push_back(blk[start..start + compact_stride].to_vec());
            }
        }
        Ok(self.raw_line_queue.pop_front())
    }

    /// Produce the next final host-formatted scanline.
    pub fn next_host_line(&mut self, usb: &mut V600Usb) -> Result<Option<Vec<u8>>, String> {
        if self.lines_emitted >= self.ctx.y_lines {
            return Ok(None);
        }

        let mut line = loop {
            // If streak filter has received all y_lines, flush its last buffered line
            if let Some(ref mut sf) = self.streak {
                if sf.line_idx >= self.ctx.y_lines as usize {
                    if !self.streak_flushed {
                        self.streak_flushed = true;
                        if let Some(flushed) = sf.flush_last() {
                            break flushed;
                        }
                    }
                    return Ok(None);
                }
            }

            let Some(raw) = self.read_next_raw_line(usb)? else {
                return Ok(None);
            };
            let Some(mut aligned) = self.l2l.push_line(&raw) else {
                continue;
            };

            // Stage 1: Despike
            if self.ctx.despike_enabled {
                despike_line(&mut aligned, self.ctx.pre_sw_width as usize, self.ctx.hw_bpp);
            }
            // Stage 2: Half-pixel FIR
            if self.ctx.fir_mode != 0 {
                apply_fir_line(
                    &mut aligned,
                    self.ctx.pre_sw_width as usize,
                    self.ctx.hw_bpp,
                    self.ctx.ccd_mode_idx,
                    self.ctx.fir_mode,
                );
            }
            // Stage 3: 3-line vertical streak filter & 3x3 chroma smoother
            if let Some(ref mut sf) = self.streak {
                if let Some(out) = sf.push_line(&aligned) {
                    break out;
                }
            } else {
                break aligned;
            }
        };

        let ch = if self.ctx.hw_single_ch { 1 } else { 3 };

        // Stage 4a: 2:1 software X downsample
        if self.ctx.sw_x_scale == 50_000 {
            line = downsample_x2(&line, self.ctx.eff_width as usize, ch, self.ctx.hw_bpp);
        }
        // Stage 4b: IR horizontal linear resampler
        if self.ctx.is_ir && self.ctx.ir_x_zoom != 100_000 {
            line = resample_ir_x(
                &line,
                self.ctx.x_width as usize,
                ch,
                self.ctx.post_sw_bpp,
                self.ctx.ir_x_zoom,
            );
        }
        // Stage 4c: 2/4-line vertical moving average
        line = self.vavg.push(line);

        // Stage 5: Dropout / Grayscale / 1-bit threshold
        let host_line = finalize_host_line(&self.ctx, &line);
        self.lines_emitted += 1;

        // If we finished all y_lines, drain any remaining trailing USB blocks (`trailing_pad_lines`)
        if self.lines_emitted >= self.ctx.y_lines {
            while self.usb_blocks_read < self.ctx.usb_num_blocks {
                let is_last = self.usb_blocks_read + 1 == self.ctx.usb_num_blocks;
                let n_lines = if is_last {
                    self.ctx.usb_last_block_lines as usize
                } else {
                    self.ctx.usb_block_lines as usize
                };
                let mut blk = vec![0u8; n_lines * self.ctx.raw_usb_line_bytes + 8];
                let _ = usb.read_bulk_chunked(&mut blk);
                self.usb_blocks_read += 1;
            }
        }

        Ok(Some(host_line))
    }

    pub fn ctx(&self) -> &ScanContext {
        &self.ctx
    }
}
