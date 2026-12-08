//! XP5 native OSD run-length planes, as stock firmware and card painters
//! write them (Fuji Xcape's X-T5 osd.c by xr0ni; BlancRyuuzaki's
//! tools/live_debug/osd_overlay.py and lib/osd-rle on X-H2).
//!
//! Primary: one row every `align16(width) * 4` bytes; a row is a list of
//! 5-byte runs (alpha, blue, green, red, length minus one; at most 256 pixels
//! per run) that covers the row. Secondary: one little-endian u16 per row,
//! the row's byte count (a multiple of 5); 0 is an empty, fully transparent
//! row. Bytes past a row's count are not read.
pub const RUN_BYTES: usize = 5;
pub const MAX_RUN: usize = 256;

pub fn stride(width: u32) -> u32 {
    width.div_ceil(16) * 16 * 4
}

/// Bytes the converter writes to the primary and secondary planes.
pub fn extents(width: u32, height: u32) -> Result<(usize, usize), String> {
    if width == 0 || height == 0 || width > 4095 || height > 4095 {
        return Err("OSD RLE dimensions outside 1..4095".into());
    }
    Ok((
        stride(width) as usize * height as usize,
        height as usize * 2,
    ))
}

fn encode_row(px: &[u8], mask: u8, out: &mut Vec<u8>) {
    let word = |p: &[u8]| {
        if p[3] == 0 {
            [0u8; 4]
        } else {
            [p[3], p[0] & mask, p[1] & mask, p[2] & mask]
        }
    };
    let mut x = 0;
    let n = px.len() / 4;
    while x < n {
        let w = word(&px[x * 4..x * 4 + 4]);
        let mut len = 1;
        while x + len < n && len < MAX_RUN && word(&px[(x + len) * 4..(x + len) * 4 + 4]) == w {
            len += 1;
        }
        out.extend_from_slice(&w);
        out.push((len - 1) as u8);
        x += len;
    }
}

/// Encodes a linear BGRA pixmap (`width * 4` bytes per row). Returns the
/// primary plane (rows at `stride(width)`) and the u16 row table. Transparent
/// pixels encode as color 0; a blank 960-pixel row is 20 bytes of runs, as the
/// camera's converter writes it (research/xt5-431/display.md, camera-verified
/// tables `20, 20, ...`). Painters also accept count 0 as an empty row. A row whose
/// runs would not fit its stride is encoded with coarser color (the hardware
/// result for such rows is unmeasured); the count of such rows is returned.
pub fn encode(width: u32, height: u32, pixels: &[u8]) -> Result<(Vec<u8>, Vec<u8>, u32), String> {
    let (primary_bytes, table_bytes) = extents(width, height)?;
    let row_in = width as usize * 4;
    if pixels.len() != row_in * height as usize {
        return Err("OSD RLE input extent mismatch".into());
    }
    let s = stride(width) as usize;
    let mut primary = vec![0u8; primary_bytes];
    let mut table = vec![0u8; table_bytes];
    let mut coarse = 0;
    let mut row = Vec::with_capacity(s + RUN_BYTES);
    for y in 0..height as usize {
        let px = &pixels[y * row_in..(y + 1) * row_in];
        let mut fitted = false;
        for mask in [0xff, 0xfe, 0xfc, 0xf8, 0xf0, 0xe0, 0xc0, 0x80, 0x00] {
            row.clear();
            encode_row(px, mask, &mut row);
            if row.len() <= s && row.len() <= u16::MAX as usize {
                fitted = true;
                coarse += (mask != 0xff) as u32;
                break;
            }
        }
        if !fitted {
            return Err(format!("OSD RLE row {y} does not fit its {s}-byte stride"));
        }
        primary[y * s..y * s + row.len()].copy_from_slice(&row);
        table[y * 2..y * 2 + 2].copy_from_slice(&(row.len() as u16).to_le_bytes());
    }
    Ok((primary, table, coarse))
}

/// Decodes one row of `count` run bytes into `width` BGRA pixels. Pixels no
/// run covers stay transparent. Returns false when the row is malformed
/// (count not a multiple of 5 or past the stride); it is decoded as far as
/// it parses.
pub fn decode_row(runs: &[u8], width: u32, out: &mut [u8]) -> bool {
    let width = width as usize;
    let mut x = 0;
    for run in runs.chunks_exact(RUN_BYTES) {
        let n = run[4] as usize + 1;
        let end = (x + n).min(width);
        for p in out[x * 4..end * 4].chunks_exact_mut(4) {
            p.copy_from_slice(&[run[1], run[2], run[3], run[0]]);
        }
        x += n;
        if x >= width {
            break;
        }
    }
    runs.len() % RUN_BYTES == 0
}

/// A decoded native plane, served to scanout in place of the guest's run
/// bytes at the same addresses (`base + y * stride + x * 4`, BGRA).
#[derive(Clone, Debug, PartialEq)]
pub struct Decoded {
    pub base: u64,
    pub stride: u32,
    pub width: u32,
    pub rows: Vec<Vec<u8>>,
}
impl Decoded {
    /// Bytes at `address..address + n` as linear BGRA rows at `stride`
    /// (scanout may read many rows in one transfer); padding reads as 0.
    pub fn read(&self, address: u64, n: usize) -> Option<Vec<u8>> {
        let end = self.base + self.stride as u64 * self.rows.len() as u64;
        if address < self.base || address >= end {
            return None;
        }
        let mut out = vec![0u8; n];
        let mut at = (address - self.base) as usize;
        let mut done = 0;
        let stride = self.stride as usize;
        while done < n && at / stride < self.rows.len() {
            let (y, x) = (at / stride, at % stride);
            let take = (stride - x).min(n - done);
            let row = &self.rows[y];
            if x < row.len() {
                let m = take.min(row.len() - x);
                out[done..done + m].copy_from_slice(&row[x..x + m]);
            }
            done += take;
            at += take;
        }
        Some(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn round_trip_empty_rows_and_long_runs() {
        let (w, h) = (600u32, 4u32);
        let mut px = vec![0u8; (w * h * 4) as usize];
        // Row 1: 300 white pixels (two runs), then a red pixel; rows 0, 2, 3 empty.
        for x in 0..300 {
            px[((w + x) * 4) as usize..((w + x) * 4 + 4) as usize].copy_from_slice(&[255, 255, 255, 0xd0]);
        }
        px[((w + 300) * 4) as usize..((w + 300) * 4 + 4) as usize].copy_from_slice(&[0, 0, 255, 255]);
        let (primary, table, coarse) = encode(w, h, &px).unwrap();
        assert_eq!(coarse, 0);
        let counts: Vec<u16> = table.chunks(2).map(|c| u16::from_le_bytes([c[0], c[1]])).collect();
        // Blank rows: 256 + 256 + 88 transparent. Row 1: 256 + 44 white, 1 red,
        // 299 transparent (256 + 43).
        assert_eq!(counts, vec![15, 25, 15, 15]);
        let s = stride(w) as usize;
        assert_eq!(&primary[..15], &[0, 0, 0, 0, 255, 0, 0, 0, 0, 255, 0, 0, 0, 0, 87]);
        assert_eq!(&primary[s..s + 5], &[0xd0, 255, 255, 255, 255]);
        let mut row = vec![0u8; (w * 4) as usize];
        assert!(decode_row(&primary[s..s + 25], w, &mut row));
        assert_eq!(&row[..], &px[(w * 4) as usize..(w * 8) as usize]);
    }
    #[test]
    fn noisy_rows_fall_back_to_coarser_color() {
        let (w, h) = (64u32, 1u32);
        let px: Vec<u8> = (0..w * 4).map(|n| if n % 4 == 3 { 255 } else { (n * 7) as u8 }).collect();
        let (_, table, coarse) = encode(w, h, &px).unwrap();
        assert_eq!(coarse, 1);
        assert!(u16::from_le_bytes([table[0], table[1]]) as u32 <= stride(w));
    }
    #[test]
    fn decoded_reads_by_address() {
        let d = Decoded { base: 0x1000, stride: 64, width: 2, rows: vec![vec![1; 8], vec![2; 8]] };
        assert_eq!(d.read(0x1040, 4).unwrap(), vec![2; 4]);
        assert_eq!(d.read(0x1004, 8).unwrap(), vec![1, 1, 1, 1, 0, 0, 0, 0]);
        assert!(d.read(0x1080, 4).is_none());
        let both = d.read(0x1000, 128).unwrap();
        assert_eq!(&both[..8], &[1; 8]);
        assert_eq!(&both[64..72], &[2; 8]);
    }
}
