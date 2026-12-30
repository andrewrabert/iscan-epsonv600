//! Streaming image writers (TIFF / BigTIFF, PNG, PNM/PBM/PGM/PPM, RAW).
//!
//! All writers operate strictly line-by-line with constant memory overhead, so even
//! multi-gigabyte 16-bit full-bed scans stream cleanly to disk or stdout without
//! buffering the whole image in RAM.

use std::io::{BufWriter, Write};

/// Supported output image formats.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImageFormat {
    Tiff,
    Png,
    Pnm,
    Raw,
}

impl ImageFormat {
    pub fn from_path(path: &str) -> Option<Self> {
        let lower = path.to_ascii_lowercase();
        if lower.ends_with(".tif") || lower.ends_with(".tiff") {
            Some(ImageFormat::Tiff)
        } else if lower.ends_with(".png") {
            Some(ImageFormat::Png)
        } else if lower.ends_with(".pnm")
            || lower.ends_with(".ppm")
            || lower.ends_with(".pgm")
            || lower.ends_with(".pbm")
        {
            Some(ImageFormat::Pnm)
        } else if lower.ends_with(".raw") || lower.ends_with(".bin") {
            Some(ImageFormat::Raw)
        } else {
            None
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct ImageSpec {
    pub width: u32,
    pub height: u32,
    pub channels: u8,
    pub bit_depth: u8,
    pub x_dpi: u32,
    pub y_dpi: u32,
}

impl ImageSpec {
    pub fn row_bytes(&self) -> usize {
        if self.bit_depth == 1 {
            (self.width as usize + 7) / 8
        } else {
            self.width as usize * self.channels as usize * (self.bit_depth as usize / 8)
        }
    }
}

/// Streaming row-by-row image encoder.
pub enum StreamingImageWriter<W: Write + 'static> {
    Tiff(TiffStreamWriter<W>),
    Png(PngStreamWriter<W>),
    Pnm(PnmStreamWriter<W>),
    Raw(BufWriter<W>),
}

impl<W: Write + 'static> StreamingImageWriter<W> {
    pub fn new(format: ImageFormat, writer: W, spec: ImageSpec) -> Result<Self, String> {
        match format {
            ImageFormat::Tiff => Ok(Self::Tiff(TiffStreamWriter::new(writer, spec)?)),
            ImageFormat::Png => Ok(Self::Png(PngStreamWriter::new(writer, spec)?)),
            ImageFormat::Pnm => Ok(Self::Pnm(PnmStreamWriter::new(writer, spec)?)),
            ImageFormat::Raw => Ok(Self::Raw(BufWriter::with_capacity(256 * 1024, writer))),
        }
    }

    pub fn write_row(&mut self, row: &[u8]) -> Result<(), String> {
        match self {
            Self::Tiff(w) => w.write_row(row),
            Self::Png(w) => w.write_row(row),
            Self::Pnm(w) => w.write_row(row),
            Self::Raw(w) => w
                .write_all(row)
                .map_err(|e| format!("failed to write raw row: {}", e)),
        }
    }

    pub fn finish(self) -> Result<(), String> {
        match self {
            Self::Tiff(w) => w.finish(),
            Self::Png(w) => w.finish(),
            Self::Pnm(w) => w.finish(),
            Self::Raw(mut w) => w
                .flush()
                .map_err(|e| format!("failed to flush raw output: {}", e)),
        }
    }
}

// ============================================================================
// Zero-dependency Streaming TIFF / BigTIFF Writer (Little-Endian, Zero-Seek)
// ============================================================================

pub struct TiffStreamWriter<W: Write> {
    out: BufWriter<W>,
    rows_written: u32,
    expected_rows: u32,
    row_bytes: usize,
}

impl<W: Write> TiffStreamWriter<W> {
    pub fn new(writer: W, spec: ImageSpec) -> Result<Self, String> {
        let mut out = BufWriter::with_capacity(256 * 1024, writer);
        let row_bytes = spec.row_bytes();
        let data_bytes = (row_bytes as u64) * (spec.height as u64);

        // Classic TIFF uses 32-bit offsets; switch automatically to BigTIFF if > 3.5 GiB.
        let use_bigtiff = data_bytes > 3_500_000_000;
        let software = b"v600 (esint-v600)\0";
        let photometric: u16 = if spec.channels == 3 { 2 } else { 1 }; // 2=RGB, 1=MinIsBlack

        if !use_bigtiff {
            write_classic_tiff_header(&mut out, spec, row_bytes, data_bytes, photometric, software)?;
        } else {
            write_bigtiff_header(&mut out, spec, row_bytes, data_bytes, photometric, software)?;
        }

        Ok(Self {
            out,
            rows_written: 0,
            expected_rows: spec.height,
            row_bytes,
        })
    }

    pub fn write_row(&mut self, row: &[u8]) -> Result<(), String> {
        if row.len() != self.row_bytes {
            return Err(format!(
                "TIFF row size mismatch: got {} bytes, expected {}",
                row.len(),
                self.row_bytes
            ));
        }
        self.out
            .write_all(row)
            .map_err(|e| format!("failed to write TIFF scanline: {}", e))?;
        self.rows_written += 1;
        Ok(())
    }

    pub fn finish(mut self) -> Result<(), String> {
        if self.rows_written != self.expected_rows {
            return Err(format!(
                "incomplete TIFF image: wrote {}/{} rows",
                self.rows_written, self.expected_rows
            ));
        }
        self.out
            .flush()
            .map_err(|e| format!("failed to flush TIFF output: {}", e))
    }
}

fn write_classic_tiff_header<W: Write>(
    out: &mut W,
    spec: ImageSpec,
    _row_bytes: usize,
    data_bytes: u64,
    photometric: u16,
    software: &[u8],
) -> Result<(), String> {
    // Layout:
    //   0..8:   TIFF LE header ("II", 42, ifd_offset = 8)
    //   8..:    IFD (2 + 12 * 13 + 4 bytes)
    //   extra:  BitsPerSample (6B if RGB), XResolution (8B), YResolution (8B), Software (padded even)
    //   data:   contiguous pixel strip (1 strip of height rows)
    let num_entries: u16 = 13;
    let ifd_offset: u32 = 8;
    let ifd_size: u32 = 2 + 12 * (num_entries as u32) + 4;
    let mut extra_cursor = ifd_offset + ifd_size;

    let bps_offset = if spec.channels == 3 {
        let off = extra_cursor;
        extra_cursor += 6;
        off
    } else {
        0
    };
    let xres_offset = extra_cursor;
    extra_cursor += 8;
    let yres_offset = extra_cursor;
    extra_cursor += 8;
    let sw_offset = extra_cursor;
    let sw_padded_len = (software.len() as u32 + 1) & !1;
    extra_cursor += sw_padded_len;
    let pad = (16 - (extra_cursor % 16)) % 16;
    let data_offset = extra_cursor + pad;

    let mut hdr = Vec::with_capacity(data_offset as usize);
    hdr.extend_from_slice(b"II");
    hdr.extend_from_slice(&42u16.to_le_bytes());
    hdr.extend_from_slice(&ifd_offset.to_le_bytes());
    hdr.extend_from_slice(&num_entries.to_le_bytes());

    let push_tag = |buf: &mut Vec<u8>, tag: u16, ty: u16, count: u32, val: u32| {
        buf.extend_from_slice(&tag.to_le_bytes());
        buf.extend_from_slice(&ty.to_le_bytes());
        buf.extend_from_slice(&count.to_le_bytes());
        buf.extend_from_slice(&val.to_le_bytes());
    };

    // Tags MUST be in strictly ascending tag-ID order per TIFF 6.0 spec:
    push_tag(&mut hdr, 256, 4, 1, spec.width);
    push_tag(&mut hdr, 257, 4, 1, spec.height);
    if spec.channels == 3 {
        push_tag(&mut hdr, 258, 3, 3, bps_offset);
    } else {
        push_tag(&mut hdr, 258, 3, 1, spec.bit_depth as u32);
    }
    push_tag(&mut hdr, 259, 3, 1, 1); // Uncompressed
    push_tag(&mut hdr, 262, 3, 1, photometric as u32);
    push_tag(&mut hdr, 273, 4, 1, data_offset);
    push_tag(&mut hdr, 277, 3, 1, spec.channels as u32);
    push_tag(&mut hdr, 278, 4, 1, spec.height);
    push_tag(&mut hdr, 279, 4, 1, data_bytes as u32);
    push_tag(&mut hdr, 282, 5, 1, xres_offset);
    push_tag(&mut hdr, 283, 5, 1, yres_offset);
    push_tag(&mut hdr, 296, 3, 1, 2); // ResolutionUnit = inches
    push_tag(&mut hdr, 305, 2, software.len() as u32, sw_offset);
    hdr.extend_from_slice(&0u32.to_le_bytes()); // Next IFD = 0

    // Extra values
    if spec.channels == 3 {
        let b = spec.bit_depth as u16;
        hdr.extend_from_slice(&b.to_le_bytes());
        hdr.extend_from_slice(&b.to_le_bytes());
        hdr.extend_from_slice(&b.to_le_bytes());
    }
    hdr.extend_from_slice(&spec.x_dpi.to_le_bytes());
    hdr.extend_from_slice(&1u32.to_le_bytes());
    hdr.extend_from_slice(&spec.y_dpi.to_le_bytes());
    hdr.extend_from_slice(&1u32.to_le_bytes());
    hdr.extend_from_slice(software);
    if software.len() % 2 != 0 {
        hdr.push(0);
    }
    hdr.resize(data_offset as usize, 0);

    out.write_all(&hdr)
        .map_err(|e| format!("failed to write TIFF header: {}", e))
}

fn write_bigtiff_header<W: Write>(
    out: &mut W,
    spec: ImageSpec,
    _row_bytes: usize,
    data_bytes: u64,
    photometric: u16,
    software: &[u8],
) -> Result<(), String> {
    // BigTIFF LE header (16B): "II", 43, offset_bytes=8, 0, first_ifd_offset=16
    let num_entries: u64 = 13;
    let ifd_offset: u64 = 16;
    let ifd_size: u64 = 8 + 20 * num_entries + 8;
    let mut extra_cursor = ifd_offset + ifd_size;

    let sw_offset = extra_cursor;
    let sw_padded_len = (software.len() as u64 + 1) & !1;
    extra_cursor += sw_padded_len;
    let pad = (16 - (extra_cursor % 16)) % 16;
    let data_offset = extra_cursor + pad;

    let mut hdr = Vec::with_capacity(data_offset as usize);
    hdr.extend_from_slice(b"II");
    hdr.extend_from_slice(&43u16.to_le_bytes());
    hdr.extend_from_slice(&8u16.to_le_bytes());
    hdr.extend_from_slice(&0u16.to_le_bytes());
    hdr.extend_from_slice(&ifd_offset.to_le_bytes());
    hdr.extend_from_slice(&num_entries.to_le_bytes());

    let push_tag = |buf: &mut Vec<u8>, tag: u16, ty: u16, count: u64, val: [u8; 8]| {
        buf.extend_from_slice(&tag.to_le_bytes());
        buf.extend_from_slice(&ty.to_le_bytes());
        buf.extend_from_slice(&count.to_le_bytes());
        buf.extend_from_slice(&val);
    };

    push_tag(&mut hdr, 256, 4, 1, (spec.width as u64).to_le_bytes());
    push_tag(&mut hdr, 257, 4, 1, (spec.height as u64).to_le_bytes());
    if spec.channels == 3 {
        let b = (spec.bit_depth as u16).to_le_bytes();
        push_tag(&mut hdr, 258, 3, 3, [b[0], b[1], b[0], b[1], b[0], b[1], 0, 0]);
    } else {
        push_tag(&mut hdr, 258, 3, 1, (spec.bit_depth as u64).to_le_bytes());
    }
    push_tag(&mut hdr, 259, 3, 1, 1u64.to_le_bytes());
    push_tag(&mut hdr, 262, 3, 1, (photometric as u64).to_le_bytes());
    push_tag(&mut hdr, 273, 16, 1, data_offset.to_le_bytes()); // LONG8=16
    push_tag(&mut hdr, 277, 3, 1, (spec.channels as u64).to_le_bytes());
    push_tag(&mut hdr, 278, 4, 1, (spec.height as u64).to_le_bytes());
    push_tag(&mut hdr, 279, 16, 1, data_bytes.to_le_bytes()); // LONG8=16
    let mut xres = [0u8; 8];
    xres[0..4].copy_from_slice(&spec.x_dpi.to_le_bytes());
    xres[4..8].copy_from_slice(&1u32.to_le_bytes());
    push_tag(&mut hdr, 282, 5, 1, xres);
    let mut yres = [0u8; 8];
    yres[0..4].copy_from_slice(&spec.y_dpi.to_le_bytes());
    yres[4..8].copy_from_slice(&1u32.to_le_bytes());
    push_tag(&mut hdr, 283, 5, 1, yres);
    push_tag(&mut hdr, 296, 3, 1, 2u64.to_le_bytes());
    push_tag(
        &mut hdr,
        305,
        2,
        software.len() as u64,
        sw_offset.to_le_bytes(),
    );
    hdr.extend_from_slice(&0u64.to_le_bytes());

    hdr.extend_from_slice(software);
    if software.len() % 2 != 0 {
        hdr.push(0);
    }
    hdr.resize(data_offset as usize, 0);

    out.write_all(&hdr)
        .map_err(|e| format!("failed to write BigTIFF header: {}", e))
}

// ============================================================================
// Streaming PNG Writer (pure-Rust `png` crate)
// ============================================================================

pub struct PngStreamWriter<W: Write + 'static> {
    writer: png::StreamWriter<'static, BufWriter<W>>,
    bit_depth: u8,
    scratch: Vec<u8>,
}

impl<W: Write + 'static> PngStreamWriter<W> {
    pub fn new(writer: W, spec: ImageSpec) -> Result<Self, String> {
        let buf = BufWriter::with_capacity(256 * 1024, writer);
        let mut encoder = png::Encoder::new(buf, spec.width, spec.height);
        encoder.set_color(if spec.channels == 3 {
            png::ColorType::Rgb
        } else {
            png::ColorType::Grayscale
        });
        encoder.set_depth(match spec.bit_depth {
            1 => png::BitDepth::One,
            8 => png::BitDepth::Eight,
            16 => png::BitDepth::Sixteen,
            d => return Err(format!("unsupported PNG bit depth {}", d)),
        });
        encoder.set_pixel_dims(Some(png::PixelDimensions {
            xppu: ((spec.x_dpi as f64) / 0.0254).round() as u32,
            yppu: ((spec.y_dpi as f64) / 0.0254).round() as u32,
            unit: png::Unit::Meter,
        }));
        let png_writer = encoder
            .write_header()
            .map_err(|e| format!("failed to write PNG header: {}", e))?;
        let stream = png_writer
            .into_stream_writer_with_size(256 * 1024)
            .map_err(|e| format!("failed to initialize PNG stream writer: {}", e))?;

        Ok(Self {
            writer: stream,
            bit_depth: spec.bit_depth,
            scratch: Vec::new(),
        })
    }

    pub fn write_row(&mut self, row: &[u8]) -> Result<(), String> {
        if self.bit_depth == 16 {
            // PNG requires big-endian 16-bit samples; scanner outputs little-endian.
            self.scratch.resize(row.len(), 0);
            for (dst, src) in self.scratch.chunks_exact_mut(2).zip(row.chunks_exact(2)) {
                dst[0] = src[1];
                dst[1] = src[0];
            }
            self.writer
                .write_all(&self.scratch)
                .map_err(|e| format!("failed to write PNG 16-bit row: {}", e))
        } else {
            self.writer
                .write_all(row)
                .map_err(|e| format!("failed to write PNG row: {}", e))
        }
    }

    pub fn finish(self) -> Result<(), String> {
        self.writer
            .finish()
            .map_err(|e| format!("failed to finalize PNG stream: {}", e))
    }
}

// ============================================================================
// Streaming PNM (PBM P4 / PGM P5 / PPM P6) Writer
// ============================================================================

pub struct PnmStreamWriter<W: Write> {
    out: BufWriter<W>,
    bit_depth: u8,
    scratch: Vec<u8>,
}

impl<W: Write> PnmStreamWriter<W> {
    pub fn new(writer: W, spec: ImageSpec) -> Result<Self, String> {
        let mut out = BufWriter::with_capacity(256 * 1024, writer);
        let header = match (spec.channels, spec.bit_depth) {
            (1, 1) => format!("P4\n{} {}\n", spec.width, spec.height),
            (1, 8) => format!("P5\n{} {}\n255\n", spec.width, spec.height),
            (1, 16) => format!("P5\n{} {}\n65535\n", spec.width, spec.height),
            (3, 8) => format!("P6\n{} {}\n255\n", spec.width, spec.height),
            (3, 16) => format!("P6\n{} {}\n65535\n", spec.width, spec.height),
            _ => {
                return Err(format!(
                    "unsupported PNM format ({}ch, {}-bit)",
                    spec.channels, spec.bit_depth
                ))
            }
        };
        out.write_all(header.as_bytes())
            .map_err(|e| format!("failed to write PNM header: {}", e))?;
        Ok(Self {
            out,
            bit_depth: spec.bit_depth,
            scratch: Vec::new(),
        })
    }

    pub fn write_row(&mut self, row: &[u8]) -> Result<(), String> {
        if self.bit_depth == 1 {
            // PBM P4 uses 1=black, 0=white; scanner 1-bit uses 1=white, 0=black.
            self.scratch.resize(row.len(), 0);
            for (d, &s) in self.scratch.iter_mut().zip(row.iter()) {
                *d = !s;
            }
            self.out
                .write_all(&self.scratch)
                .map_err(|e| format!("failed to write PBM row: {}", e))
        } else if self.bit_depth == 16 {
            // Netpbm 16-bit is big-endian.
            self.scratch.resize(row.len(), 0);
            for (dst, src) in self.scratch.chunks_exact_mut(2).zip(row.chunks_exact(2)) {
                dst[0] = src[1];
                dst[1] = src[0];
            }
            self.out
                .write_all(&self.scratch)
                .map_err(|e| format!("failed to write 16-bit PNM row: {}", e))
        } else {
            self.out
                .write_all(row)
                .map_err(|e| format!("failed to write PNM row: {}", e))
        }
    }

    pub fn finish(mut self) -> Result<(), String> {
        self.out
            .flush()
            .map_err(|e| format!("failed to flush PNM output: {}", e))
    }
}
