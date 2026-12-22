//! Rolling spectrogram (waterfall) image buffer for live RF sweep frames.

use std::collections::VecDeque;

use egui::ColorImage;

pub struct WaterfallBuffer {
    max_rows: usize,
    width: usize,
    start_hz: u64,
    stop_hz: u64,
    rows: VecDeque<Vec<f32>>,
    pub min_dbm: f32,
    pub max_dbm: f32,
    dirty: bool,
}

impl WaterfallBuffer {
    pub fn new(max_rows: usize) -> Self {
        Self {
            max_rows,
            width: 0,
            start_hz: 0,
            stop_hz: 0,
            rows: VecDeque::with_capacity(max_rows),
            min_dbm: -125.0,
            max_dbm: -25.0,
            dirty: false,
        }
    }

    pub fn clear(&mut self) {
        self.rows.clear();
        self.dirty = true;
    }

    pub fn mark_dirty(&mut self) {
        self.dirty = true;
    }

    pub fn push_sweep(&mut self, start_hz: u64, stop_hz: u64, levels_dbm: &[f32]) {
        if levels_dbm.is_empty() {
            return;
        }
        if self.width != levels_dbm.len() || self.start_hz != start_hz || self.stop_hz != stop_hz {
            self.width = levels_dbm.len();
            self.start_hz = start_hz;
            self.stop_hz = stop_hz;
            self.rows.clear();
        }
        if self.rows.len() >= self.max_rows {
            self.rows.pop_back();
        }
        // Newest sweep at the top row (row 0), scrolling downward like classic ham waterfalls.
        self.rows.push_front(levels_dbm.to_vec());
        self.dirty = true;
    }

    pub fn take_color_image_if_dirty(&mut self) -> Option<ColorImage> {
        if !self.dirty || self.width == 0 || self.rows.is_empty() {
            return None;
        }
        self.dirty = false;

        let height = self.max_rows;
        let width = self.width;
        let mut rgba = vec![0u8; width * height * 4];

        let span = (self.max_dbm - self.min_dbm).max(1.0);

        for y in 0..height {
            let dst_row = &mut rgba[y * width * 4..(y + 1) * width * 4];
            if let Some(levels) = self.rows.get(y) {
                for (x, &lvl) in levels.iter().enumerate() {
                    let norm = ((lvl - self.min_dbm) / span).clamp(0.0, 1.0);
                    let [r, g, b] = rf_colormap(norm);
                    dst_row[x * 4] = r;
                    dst_row[x * 4 + 1] = g;
                    dst_row[x * 4 + 2] = b;
                    dst_row[x * 4 + 3] = 255;
                }
            } else {
                // Unfilled history rows: dark navy background.
                for px in dst_row.chunks_exact_mut(4) {
                    px[0] = 8;
                    px[1] = 12;
                    px[2] = 24;
                    px[3] = 255;
                }
            }
        }

        Some(ColorImage::from_rgba_unmultiplied([width, height], &rgba))
    }
}

/// Perceptual 6-stop RF spectrogram gradient:
/// 0.00 Deep Navy -> 0.22 Royal Blue -> 0.45 Cyan -> 0.65 Green -> 0.82 Yellow -> 1.00 Hot Red/White
fn rf_colormap(t: f32) -> [u8; 3] {
    const STOPS: [(f32, [f32; 3]); 6] = [
        (0.00, [8.0, 12.0, 32.0]),
        (0.22, [20.0, 60.0, 170.0]),
        (0.45, [0.0, 195.0, 225.0]),
        (0.65, [40.0, 220.0, 80.0]),
        (0.82, [250.0, 220.0, 35.0]),
        (1.00, [255.0, 50.0, 35.0]),
    ];

    for w in STOPS.windows(2) {
        let (t0, c0) = w[0];
        let (t1, c1) = w[1];
        if t <= t1 {
            let f = ((t - t0) / (t1 - t0)).clamp(0.0, 1.0);
            return [
                (c0[0] + (c1[0] - c0[0]) * f) as u8,
                (c0[1] + (c1[1] - c0[1]) * f) as u8,
                (c0[2] + (c1[2] - c0[2]) * f) as u8,
            ];
        }
    }
    [255, 50, 35]
}
