//! Pure-Rust BMP encoder (RGB888 -> 24-bit BMP) and decoder (16-bit RGB565/RGB555, 24-bit, 32-bit BMP -> RGBA8),
//! supporting TinySA Ultra's native 16-bit `BITMAPV4HEADER` (`BI_BITFIELDS`) MicroSD card screenshots.

use thiserror::Error;

#[derive(Debug, Error)]
pub enum BmpError {
    #[error("RGB888 buffer size mismatch: got {actual}, expected {expected}")]
    BufferMismatch { actual: usize, expected: usize },

    #[error("invalid or unsupported BMP image: {0}")]
    InvalidBmp(String),
}

pub fn encode_rgb888_to_bmp(width: u32, height: u32, rgb888: &[u8]) -> Result<Vec<u8>, BmpError> {
    let expected = (width as usize) * (height as usize) * 3;
    if rgb888.len() != expected {
        return Err(BmpError::BufferMismatch {
            actual: rgb888.len(),
            expected,
        });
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
    // Negative height = top-down row order.
    out.extend_from_slice(&(-(height as i32)).to_le_bytes());
    out.extend_from_slice(&1u16.to_le_bytes());
    out.extend_from_slice(&24u16.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&(pixel_array_size as u32).to_le_bytes());
    out.extend_from_slice(&2835u32.to_le_bytes());
    out.extend_from_slice(&2835u32.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());

    let pad = [0u8; 3];
    let pad_len = row_stride - row_raw;

    for row in rgb888.chunks_exact(row_raw) {
        for px in row.chunks_exact(3) {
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

/// Decode a 16-bit (`BI_RGB` or `BI_BITFIELDS` RGB565), 24-bit, or 32-bit BMP into top-down `(width, height, RGBA8)`.
pub fn decode_bmp_to_rgba8(bmp: &[u8]) -> Result<(u32, u32, Vec<u8>), BmpError> {
    if bmp.len() < 54 || &bmp[0..2] != b"BM" {
        return Err(BmpError::InvalidBmp("missing BM header".into()));
    }

    let pixel_offset = u32::from_le_bytes(bmp[10..14].try_into().unwrap()) as usize;
    let dib_size = u32::from_le_bytes(bmp[14..18].try_into().unwrap()) as usize;
    if dib_size < 40 || bmp.len() < 14 + dib_size {
        return Err(BmpError::InvalidBmp(format!(
            "unsupported DIB header size {dib_size}"
        )));
    }

    let width_i32 = i32::from_le_bytes(bmp[18..22].try_into().unwrap());
    let height_i32 = i32::from_le_bytes(bmp[22..26].try_into().unwrap());
    if width_i32 <= 0 || height_i32 == 0 {
        return Err(BmpError::InvalidBmp(format!(
            "invalid dimensions {width_i32}x{height_i32}"
        )));
    }
    let width = width_i32 as u32;
    let top_down = height_i32 < 0;
    let height = height_i32.unsigned_abs();

    let bpp = u16::from_le_bytes(bmp[28..30].try_into().unwrap());
    let compression = u32::from_le_bytes(bmp[30..34].try_into().unwrap());

    // BI_RGB = 0, BI_BITFIELDS = 3
    if compression != 0 && compression != 3 {
        return Err(BmpError::InvalidBmp(format!(
            "unsupported BMP compression {compression}"
        )));
    }

    // For 16-bit BMP: determine RGB565 vs RGB555 masks.
    let mut is_rgb565 = false;
    if bpp == 16 && compression == 3 && bmp.len() >= 66 {
        let g_mask = u32::from_le_bytes(bmp[58..62].try_into().unwrap());
        is_rgb565 = g_mask == 0x07E0;
    }

    let bytes_per_pixel = match bpp {
        16 => 2usize,
        24 => 3usize,
        32 => 4usize,
        other => {
            return Err(BmpError::InvalidBmp(format!(
                "unsupported bits-per-pixel: {other}"
            )))
        }
    };

    let row_raw = (width as usize) * bytes_per_pixel;
    let row_stride = (row_raw + 3) & !3;
    let needed = pixel_offset
        .checked_add(row_stride * (height as usize))
        .ok_or_else(|| BmpError::InvalidBmp("dimension overflow".into()))?;
    if bmp.len() < needed {
        return Err(BmpError::InvalidBmp(format!(
            "truncated BMP pixel data (len {}, needed {needed})",
            bmp.len()
        )));
    }

    let mut rgba = vec![0u8; (width as usize) * (height as usize) * 4];
    for dst_y in 0..(height as usize) {
        let src_y = if top_down {
            dst_y
        } else {
            (height as usize) - 1 - dst_y
        };
        let src_row = &bmp[pixel_offset + src_y * row_stride..pixel_offset + src_y * row_stride + row_raw];
        let dst_row = &mut rgba[dst_y * (width as usize) * 4..(dst_y + 1) * (width as usize) * 4];

        for x in 0..(width as usize) {
            let (r, g, b) = match bpp {
                16 => {
                    let v = u16::from_le_bytes([src_row[x * 2], src_row[x * 2 + 1]]);
                    if is_rgb565 {
                        let r5 = ((v >> 11) & 0x1F) as u8;
                        let g6 = ((v >> 5) & 0x3F) as u8;
                        let b5 = (v & 0x1F) as u8;
                        ((r5 << 3) | (r5 >> 2), (g6 << 2) | (g6 >> 4), (b5 << 3) | (b5 >> 2))
                    } else {
                        let r5 = ((v >> 10) & 0x1F) as u8;
                        let g5 = ((v >> 5) & 0x1F) as u8;
                        let b5 = (v & 0x1F) as u8;
                        ((r5 << 3) | (r5 >> 2), (g5 << 3) | (g5 >> 2), (b5 << 3) | (b5 >> 2))
                    }
                }
                24 => (src_row[x * 3 + 2], src_row[x * 3 + 1], src_row[x * 3]),
                32 => (src_row[x * 4 + 2], src_row[x * 4 + 1], src_row[x * 4]),
                _ => unreachable!(),
            };
            dst_row[x * 4] = r;
            dst_row[x * 4 + 1] = g;
            dst_row[x * 4 + 2] = b;
            dst_row[x * 4 + 3] = 255;
        }
    }

    Ok((width, height, rgba))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bmp_encode_and_decode_roundtrip() {
        let rgb = vec![
            255, 0, 0,   0, 255, 0,
            0, 0, 255,   255, 255, 255,
        ];
        let bmp = encode_rgb888_to_bmp(2, 2, &rgb).unwrap();
        let (w, h, rgba) = decode_bmp_to_rgba8(&bmp).unwrap();
        assert_eq!((w, h), (2, 2));
        assert_eq!(&rgba[0..4], &[255, 0, 0, 255]);
        assert_eq!(&rgba[4..8], &[0, 255, 0, 255]);
        assert_eq!(&rgba[8..12], &[0, 0, 255, 255]);
        assert_eq!(&rgba[12..16], &[255, 255, 255, 255]);
    }

    #[test]
    fn decodes_tinysa_ultra_16bit_rgb565_bitfields_bmp() {
        // Matches exact 122-byte BITMAPV4HEADER layout written by TinySA Ultra to MicroSD.
        let mut bmp = vec![0u8; 122 + 8];
        bmp[0..2].copy_from_slice(b"BM");
        bmp[2..6].copy_from_slice(&130u32.to_le_bytes());
        bmp[10..14].copy_from_slice(&122u32.to_le_bytes()); // bits offset = 122
        bmp[14..18].copy_from_slice(&108u32.to_le_bytes()); // BITMAPV4HEADER = 108
        bmp[18..22].copy_from_slice(&2i32.to_le_bytes());   // width = 2
        bmp[22..26].copy_from_slice(&1i32.to_le_bytes());   // height = 1 (bottom-up)
        bmp[26..28].copy_from_slice(&1u16.to_le_bytes());   // planes = 1
        bmp[28..30].copy_from_slice(&16u16.to_le_bytes());  // 16 bpp
        bmp[30..34].copy_from_slice(&3u32.to_le_bytes());   // BI_BITFIELDS = 3
        bmp[54..58].copy_from_slice(&0xF800u32.to_le_bytes()); // R mask
        bmp[58..62].copy_from_slice(&0x07E0u32.to_le_bytes()); // G mask
        bmp[62..66].copy_from_slice(&0x001Fu32.to_le_bytes()); // B mask
        // Pixel 0: pure red (0xF800), Pixel 1: pure green (0x07E0)
        bmp[122..124].copy_from_slice(&0xF800u16.to_le_bytes());
        bmp[124..126].copy_from_slice(&0x07E0u16.to_le_bytes());

        let (w, h, rgba) = decode_bmp_to_rgba8(&bmp).unwrap();
        assert_eq!((w, h), (2, 1));
        assert_eq!(&rgba[0..4], &[255, 0, 0, 255]);
        assert_eq!(&rgba[4..8], &[0, 255, 0, 255]);
    }
}
