//! Minimal 24-bit uncompressed Windows BMP encoder for RGB888 device screen captures.

use anyhow::{bail, Result};

pub fn encode_rgb888_to_bmp(width: u32, height: u32, rgb888: &[u8]) -> Result<Vec<u8>> {
    let expected = (width as usize) * (height as usize) * 3;
    if rgb888.len() != expected {
        bail!(
            "RGB888 pixel buffer length mismatch: got {}, expected {expected}",
            rgb888.len()
        );
    }

    let row_raw = (width as usize) * 3;
    let row_stride = (row_raw + 3) & !3;
    let pixel_array_size = row_stride * (height as usize);
    let file_size = 54 + pixel_array_size;

    let mut out = Vec::with_capacity(file_size);

    // 14-byte BITMAPFILEHEADER
    out.extend_from_slice(b"BM");
    out.extend_from_slice(&(file_size as u32).to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&54u32.to_le_bytes());

    // 40-byte BITMAPINFOHEADER
    out.extend_from_slice(&40u32.to_le_bytes());
    out.extend_from_slice(&(width as i32).to_le_bytes());
    // Negative height = top-down row order so row 0 is the top of the LCD screen.
    out.extend_from_slice(&(-(height as i32)).to_le_bytes());
    out.extend_from_slice(&1u16.to_le_bytes()); // planes
    out.extend_from_slice(&24u16.to_le_bytes()); // 24 bpp
    out.extend_from_slice(&0u32.to_le_bytes()); // BI_RGB
    out.extend_from_slice(&(pixel_array_size as u32).to_le_bytes());
    out.extend_from_slice(&2835u32.to_le_bytes()); // ~72 DPI X
    out.extend_from_slice(&2835u32.to_le_bytes()); // ~72 DPI Y
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());

    let pad = [0u8; 3];
    let pad_len = row_stride - row_raw;

    for row in rgb888.chunks_exact(row_raw) {
        for px in row.chunks_exact(3) {
            // BMP stores 24-bit pixels in BGR order.
            out.push(px[2]);
            out.push(px[1]);
            out.push(px[0]);
        }
        if pad_len > 0 {
            out.extend_from_slice(&pad[..pad_len]);
        }
    }

    Ok(out)
}
