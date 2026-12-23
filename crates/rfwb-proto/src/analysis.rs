//! Multi-marker evaluation (`M1..M8`) and automated RF spectrum measurements
//! (Harmonics/THD, Channel Power/ACPR, Occupied BW, -N dB Passband & Q, SNR, OIP3/IMD3, AM Depth, Phase Noise).

use crate::units::{dbm_to_watts, watts_to_dbm};

/// Maximum number of simultaneous software/TinySA Ultra markers (`M1..M8`).
pub const MAX_MARKERS: usize = 8;

// ============================================================================
// Multi-Marker Engine (M1 .. M8)
// ============================================================================

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MarkerMode {
    /// Pinned to a target frequency (interpolated/snapped to the current sweep).
    Normal,
    /// Continuously tracks the global peak (or N-th peak when placed via Peak Table).
    PeakTrack,
    /// Continuously tracks the minimum / noise floor bin.
    MinTrack,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MarkerTraceSource {
    Live,
    MaxHold,
    MinHold,
    Ema,
}

#[derive(Debug, Clone)]
pub struct MarkerConfig {
    /// 1-based marker ID (`1..=8`).
    pub id: usize,
    pub enabled: bool,
    pub mode: MarkerMode,
    pub trace: MarkerTraceSource,
    /// Target frequency in Hz when `mode == MarkerMode::Normal`.
    pub target_freq_hz: u64,
    /// Optional 1-based reference marker ID (`1..=8`) for delta (`Δ`) frequency & level readout.
    pub delta_ref_id: Option<usize>,
    /// Compute 1 Hz normalized noise spectral density (`dBm/Hz`) using active RBW.
    pub noise_marker: bool,
}

impl MarkerConfig {
    pub fn new(id: usize) -> Self {
        Self {
            id,
            enabled: id == 1,
            mode: if id == 1 {
                MarkerMode::PeakTrack
            } else {
                MarkerMode::Normal
            },
            trace: MarkerTraceSource::Live,
            target_freq_hz: 100_000_000,
            delta_ref_id: None,
            noise_marker: false,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct EvaluatedMarker {
    pub id: usize,
    pub mode: MarkerMode,
    pub trace: MarkerTraceSource,
    pub bin_index: usize,
    pub frequency_hz: u64,
    pub level_dbm: f64,
    /// Present when `delta_ref_id` refers to another enabled marker: `(ref_id, delta_freq_hz, delta_db)`.
    pub delta: Option<(usize, i64, f64)>,
    /// Present when `noise_marker` is enabled: normalized `dBm/Hz` (`level_dbm - 10*log10(rbw_hz)`).
    pub noise_dbm_per_hz: Option<f64>,
}

pub struct TraceSet<'a> {
    pub start_hz: u64,
    pub stop_hz: u64,
    pub live: &'a [f32],
    pub max_hold: &'a [f32],
    pub min_hold: &'a [f32],
    pub ema: &'a [f32],
    /// Effective resolution bandwidth in Hz (used for noise density & power integration).
    pub rbw_hz: f64,
}

impl<'a> TraceSet<'a> {
    fn slice_for(&self, src: MarkerTraceSource) -> &'a [f32] {
        let candidate = match src {
            MarkerTraceSource::Live => self.live,
            MarkerTraceSource::MaxHold => self.max_hold,
            MarkerTraceSource::MinHold => self.min_hold,
            MarkerTraceSource::Ema => self.ema,
        };
        if candidate.len() == self.live.len() && !candidate.is_empty() {
            candidate
        } else {
            self.live
        }
    }
}

/// Minimum specified RF operating frequency on TinySA / TinySA Ultra (`100 kHz`).
/// Bins below `100 kHz` on wide sweeps starting at `0 Hz` contain the 0 Hz LO feedthrough spike.
pub const MIN_SPEC_FREQ_HZ: u64 = 100_000;

/// Return the first bin index at or above `100 kHz` when a sweep starts below `100 kHz` and extends above it.
/// Returns `0` if the entire sweep is deliberately zoomed inside `< 100 kHz`.
pub fn first_valid_rf_bin(start_hz: u64, stop_hz: u64, len: usize) -> usize {
    if len <= 1 || start_hz >= MIN_SPEC_FREQ_HZ || stop_hz <= MIN_SPEC_FREQ_HZ || stop_hz <= start_hz
    {
        return 0;
    }
    let num = (MIN_SPEC_FREQ_HZ - start_hz) as f64 * ((len - 1) as f64);
    let den = (stop_hz - start_hz) as f64;
    (num / den).ceil().clamp(1.0, (len - 1) as f64) as usize
}

/// Find `(peak_bin_index, peak_dbm, min_dbm)` while ignoring `< 100 kHz` 0 Hz LO feedthrough bins.
pub fn rf_peak_and_floor(
    start_hz: u64,
    stop_hz: u64,
    levels_dbm: &[f32],
) -> Option<(usize, f32, f32)> {
    if levels_dbm.is_empty() {
        return None;
    }
    let first = first_valid_rf_bin(start_hz, stop_hz, levels_dbm.len());
    let mut peak_idx = first;
    let mut peak_dbm = f32::NEG_INFINITY;
    let mut min_dbm = f32::INFINITY;
    for (i, &v) in levels_dbm.iter().enumerate().skip(first) {
        if v > peak_dbm {
            peak_dbm = v;
            peak_idx = i;
        }
        if v < min_dbm {
            min_dbm = v;
        }
    }
    Some((peak_idx, peak_dbm, min_dbm))
}

pub fn bin_to_freq_hz(start_hz: u64, stop_hz: u64, len: usize, idx: usize) -> u64 {
    if len <= 1 || stop_hz <= start_hz {
        start_hz
    } else {
        let idx = idx.min(len - 1);
        start_hz + (((stop_hz - start_hz) as u128 * (idx as u128)) / ((len - 1) as u128)) as u64
    }
}

pub fn freq_to_nearest_bin(start_hz: u64, stop_hz: u64, len: usize, freq_hz: u64) -> usize {
    if len <= 1 || stop_hz <= start_hz || freq_hz <= start_hz {
        0
    } else if freq_hz >= stop_hz {
        len - 1
    } else {
        let num = (freq_hz - start_hz) as f64 * ((len - 1) as f64);
        let den = (stop_hz - start_hz) as f64;
        (num / den).round().clamp(0.0, (len - 1) as f64) as usize
    }
}

/// Evaluate all enabled markers against the provided `TraceSet`, resolving absolute levels,
/// peak/min tracking, delta references (`ΔHz`, `dBc`), and 1 Hz noise density (`dBm/Hz`).
pub fn evaluate_markers(configs: &[MarkerConfig], traces: &TraceSet<'_>) -> Vec<EvaluatedMarker> {
    let n = traces.live.len();
    if n == 0 {
        return Vec::new();
    }

    let rbw_db = if traces.rbw_hz > 1.0 {
        10.0 * traces.rbw_hz.log10()
    } else {
        0.0
    };

    // Pass 1: compute absolute `(bin, freq, level_dbm)` for each enabled marker.
    let mut raw_evals: Vec<(MarkerConfig, usize, u64, f64)> = Vec::new();

    for cfg in configs.iter().filter(|m| m.enabled) {
        let data = traces.slice_for(cfg.trace);
        if data.is_empty() {
            continue;
        }
        let first_rf = first_valid_rf_bin(traces.start_hz, traces.stop_hz, data.len());
        let bin = match cfg.mode {
            MarkerMode::Normal => {
                freq_to_nearest_bin(traces.start_hz, traces.stop_hz, data.len(), cfg.target_freq_hz)
            }
            MarkerMode::PeakTrack => argmax_from(data, first_rf),
            MarkerMode::MinTrack => argmin_from(data, first_rf),
        };
        let freq_hz = bin_to_freq_hz(traces.start_hz, traces.stop_hz, data.len(), bin);
        let level_dbm = data[bin] as f64;
        raw_evals.push((cfg.clone(), bin, freq_hz, level_dbm));
    }

    // Pass 2: resolve delta markers relative to their reference marker.
    let mut out = Vec::with_capacity(raw_evals.len());
    for (cfg, bin, freq_hz, level_dbm) in &raw_evals {
        let delta = cfg.delta_ref_id.and_then(|ref_id| {
            raw_evals
                .iter()
                .find(|(rcfg, _, _, _)| rcfg.id == ref_id)
                .map(|(_, _, ref_freq, ref_lvl)| {
                    let df = (*freq_hz as i64) - (*ref_freq as i64);
                    let dl = *level_dbm - *ref_lvl;
                    (ref_id, df, dl)
                })
        });

        let noise_dbm_per_hz = cfg.noise_marker.then(|| *level_dbm - rbw_db);

        out.push(EvaluatedMarker {
            id: cfg.id,
            mode: cfg.mode,
            trace: cfg.trace,
            bin_index: *bin,
            frequency_hz: *freq_hz,
            level_dbm: *level_dbm,
            delta,
            noise_dbm_per_hz,
        });
    }

    out
}

#[derive(Debug, Clone, Copy)]
pub struct DetectedPeak {
    pub bin_index: usize,
    pub frequency_hz: u64,
    pub level_dbm: f64,
}

/// Find up to `max_peaks` distinct local spectral peaks sorted strongest-first,
/// separated by at least `min_separation_bins` and rising at least `min_prominence_db` above noise floor.
pub fn find_top_peaks(
    start_hz: u64,
    stop_hz: u64,
    levels_dbm: &[f32],
    max_peaks: usize,
    min_separation_bins: usize,
    min_prominence_db: f64,
) -> Vec<DetectedPeak> {
    let n = levels_dbm.len();
    if n == 0 || max_peaks == 0 {
        return Vec::new();
    }

    let first_rf = first_valid_rf_bin(start_hz, stop_hz, n);
    let floor = estimate_noise_floor_dbm(&levels_dbm[first_rf..]);
    let threshold = floor + min_prominence_db;
    let sep = min_separation_bins.max(2);

    // Collect local maxima candidates across the valid RF passband (>= 100 kHz).
    let mut candidates: Vec<(usize, f64)> = Vec::new();
    for i in first_rf..n {
        let v = levels_dbm[i] as f64;
        if v < threshold {
            continue;
        }
        let left_ok = i == first_rf || v >= (levels_dbm[i - 1] as f64);
        let right_ok = i + 1 == n || v > (levels_dbm[i + 1] as f64);
        if left_ok && right_ok {
            candidates.push((i, v));
        }
    }

    // Fallback to global RF maximum if trace is flat / below prominence threshold.
    if candidates.is_empty() {
        let best = argmax_from(levels_dbm, first_rf);
        candidates.push((best, levels_dbm[best] as f64));
    }

    candidates.sort_by(|a, b| b.1.total_cmp(&a.1));

    let mut chosen: Vec<DetectedPeak> = Vec::new();
    for (idx, lvl) in candidates {
        if chosen
            .iter()
            .all(|p| p.bin_index.abs_diff(idx) >= sep)
        {
            chosen.push(DetectedPeak {
                bin_index: idx,
                frequency_hz: bin_to_freq_hz(start_hz, stop_hz, n, idx),
                level_dbm: lvl,
            });
            if chosen.len() >= max_peaks {
                break;
            }
        }
    }

    chosen
}

// ============================================================================
// Automated RF Measurements Suite
// ============================================================================

#[derive(Debug, Clone)]
pub struct HarmonicEntry {
    /// Harmonic number (`1` = fundamental, `2` = 2nd harmonic, etc.).
    pub order: u32,
    pub frequency_hz: u64,
    pub level_dbm: f64,
    /// Level relative to fundamental (`0.0` for order 1, negative `dBc` for harmonics).
    pub dbc: f64,
}

#[derive(Debug, Clone)]
pub struct HarmonicsReport {
    pub fundamental_hz: u64,
    pub fundamental_dbm: f64,
    pub harmonics: Vec<HarmonicEntry>,
    /// Total Harmonic Distortion (`%` RMS voltage ratio = `100 * sqrt(sum(P_h) / P_1)`).
    pub thd_percent: f64,
    /// Worst (strongest) harmonic suppression in dBc (`None` if no harmonics fit in sweep span).
    pub worst_harmonic_dbc: Option<f64>,
}

/// Measure fundamental carrier + harmonics (`2·f0 ..= max_order·f0` within `[start_hz, stop_hz]`) and THD %.
/// If `fundamental_hint_hz` is `None` or `0`, uses the strongest peak in the lower half of the sweep (or global peak).
pub fn measure_harmonics_thd(
    start_hz: u64,
    stop_hz: u64,
    levels_dbm: &[f32],
    fundamental_hint_hz: Option<u64>,
    max_order: u32,
) -> Option<HarmonicsReport> {
    let n = levels_dbm.len();
    if n < 3 || stop_hz <= start_hz {
        return None;
    }

    let search_window_bins = (n / 60).clamp(2, 12);

    let first_rf = first_valid_rf_bin(start_hz, stop_hz, n);
    let f0_bin = match fundamental_hint_hz {
        Some(f) if f >= start_hz && f <= stop_hz => {
            let center = freq_to_nearest_bin(start_hz, stop_hz, n, f);
            local_peak_around(levels_dbm, center, search_window_bins)
        }
        _ => argmax_from(levels_dbm, first_rf),
    };

    let f0_hz = bin_to_freq_hz(start_hz, stop_hz, n, f0_bin);
    if f0_hz == 0 {
        return None;
    }
    let p1_dbm = levels_dbm[f0_bin] as f64;
    let p1_watts = dbm_to_watts(p1_dbm);

    let mut harmonics = vec![HarmonicEntry {
        order: 1,
        frequency_hz: f0_hz,
        level_dbm: p1_dbm,
        dbc: 0.0,
    }];

    let mut sum_harm_watts = 0.0_f64;
    let mut worst_dbc: Option<f64> = None;

    for order in 2..=max_order.max(2) {
        let target_hz = f0_hz.saturating_mul(order as u64);
        if target_hz > stop_hz || target_hz < start_hz {
            break;
        }
        let approx_bin = freq_to_nearest_bin(start_hz, stop_hz, n, target_hz);
        let peak_bin = local_peak_around(levels_dbm, approx_bin, search_window_bins);
        let h_hz = bin_to_freq_hz(start_hz, stop_hz, n, peak_bin);
        let h_dbm = levels_dbm[peak_bin] as f64;
        let dbc = h_dbm - p1_dbm;

        sum_harm_watts += dbm_to_watts(h_dbm);
        worst_dbc = Some(match worst_dbc {
            Some(prev) => prev.max(dbc),
            None => dbc,
        });

        harmonics.push(HarmonicEntry {
            order,
            frequency_hz: h_hz,
            level_dbm: h_dbm,
            dbc,
        });
    }

    let thd_percent = if p1_watts > 0.0 && sum_harm_watts > 0.0 {
        100.0 * (sum_harm_watts / p1_watts).sqrt()
    } else {
        0.0
    };

    Some(HarmonicsReport {
        fundamental_hz: f0_hz,
        fundamental_dbm: p1_dbm,
        harmonics,
        thd_percent,
        worst_harmonic_dbc: worst_dbc,
    })
}

#[derive(Debug, Clone, Copy)]
pub struct ChannelPowerReport {
    pub center_hz: u64,
    pub channel_width_hz: u64,
    pub main_power_dbm: f64,
    pub lower_adj_dbm: f64,
    pub upper_adj_dbm: f64,
    pub main_share_percent: f64,
    /// Lower Adjacent Channel Power Ratio (`lower_adj_dbm - main_power_dbm`, negative dBc).
    pub lower_acpr_dbc: f64,
    /// Upper Adjacent Channel Power Ratio (`upper_adj_dbm - main_power_dbm`, negative dBc).
    pub upper_acpr_dbc: f64,
}

/// Integrate power across Main Channel `[center - width/2, center + width/2]` and Lower/Upper Adjacent Channels.
/// Compensates for RBW overlap (`step_hz / rbw_hz`) when RBW exceeds bin spacing.
pub fn measure_channel_power(
    start_hz: u64,
    stop_hz: u64,
    levels_dbm: &[f32],
    center_hz: Option<u64>,
    channel_width_hz: Option<u64>,
    rbw_hz: f64,
) -> Option<ChannelPowerReport> {
    let n = levels_dbm.len();
    if n < 6 || stop_hz <= start_hz {
        return None;
    }

    let span = stop_hz - start_hz;
    let c_hz = center_hz
        .filter(|&c| c > start_hz && c < stop_hz)
        .unwrap_or(start_hz + span / 2);
    let w_hz = channel_width_hz
        .filter(|&w| w > 0 && w <= span)
        .unwrap_or((span / 3).max(1));

    let half = w_hz / 2;
    let main_lo = c_hz.saturating_sub(half);
    let main_hi = c_hz.saturating_add(half);
    let low_lo = main_lo.saturating_sub(w_hz);
    let low_hi = main_lo;
    let up_lo = main_hi;
    let up_hi = main_hi.saturating_add(w_hz);

    let step_hz = (span as f64) / ((n - 1) as f64);
    let eff_rbw = if rbw_hz > 1.0 { rbw_hz } else { step_hz };
    // Standard spectrum analyzer bin-to-power integration normalization factor.
    let bin_norm = (step_hz / eff_rbw).min(1.0).max(1e-6);

    let mut p_low = 0.0_f64;
    let mut p_main = 0.0_f64;
    let mut p_up = 0.0_f64;

    for (i, &lvl) in levels_dbm.iter().enumerate() {
        let f = bin_to_freq_hz(start_hz, stop_hz, n, i);
        let w = dbm_to_watts(lvl as f64) * bin_norm;
        if f >= low_lo && f < low_hi {
            p_low += w;
        } else if f >= main_lo && f <= main_hi {
            p_main += w;
        } else if f > up_lo && f <= up_hi {
            p_up += w;
        }
    }

    let total = p_low + p_main + p_up;
    let main_dbm = watts_to_dbm(p_main);
    let low_dbm = watts_to_dbm(p_low);
    let up_dbm = watts_to_dbm(p_up);

    Some(ChannelPowerReport {
        center_hz: c_hz,
        channel_width_hz: w_hz,
        main_power_dbm: main_dbm,
        lower_adj_dbm: low_dbm,
        upper_adj_dbm: up_dbm,
        main_share_percent: if total > 0.0 {
            100.0 * p_main / total
        } else {
            0.0
        },
        lower_acpr_dbc: low_dbm - main_dbm,
        upper_acpr_dbc: up_dbm - main_dbm,
    })
}

#[derive(Debug, Clone, Copy)]
pub struct ObwReport {
    pub power_percent: f64,
    pub obw_hz: u64,
    pub center_hz: u64,
    pub low_hz: u64,
    pub high_hz: u64,
    pub total_power_dbm: f64,
}

/// Compute ITU Occupied Bandwidth containing `power_percent` (e.g. `99.0`%) of total integrated sweep power.
pub fn measure_occupied_bw(
    start_hz: u64,
    stop_hz: u64,
    levels_dbm: &[f32],
    power_percent: f64,
    rbw_hz: f64,
) -> Option<ObwReport> {
    let n = levels_dbm.len();
    if n < 3 || stop_hz <= start_hz {
        return None;
    }

    let pct = power_percent.clamp(50.0, 99.99);
    let tail_frac = (1.0 - pct / 100.0) * 0.5;

    let step_hz = ((stop_hz - start_hz) as f64) / ((n - 1) as f64);
    let eff_rbw = if rbw_hz > 1.0 { rbw_hz } else { step_hz };
    let bin_norm = (step_hz / eff_rbw).min(1.0).max(1e-6);

    let first_rf = first_valid_rf_bin(start_hz, stop_hz, n);
    let weights: Vec<f64> = levels_dbm
        .iter()
        .enumerate()
        .map(|(i, &l)| {
            if i < first_rf {
                0.0
            } else {
                dbm_to_watts(l as f64) * bin_norm
            }
        })
        .collect();
    let total_w: f64 = weights.iter().sum();
    if total_w <= 0.0 {
        return None;
    }

    let low_target = total_w * tail_frac;
    let high_target = total_w * (1.0 - tail_frac);

    let mut cum = 0.0;
    let mut low_bin = 0usize;
    for (i, &w) in weights.iter().enumerate() {
        cum += w;
        if cum >= low_target {
            low_bin = i;
            break;
        }
    }

    cum = 0.0;
    let mut high_bin = n - 1;
    for (i, &w) in weights.iter().enumerate() {
        cum += w;
        if cum >= high_target {
            high_bin = i;
            break;
        }
    }

    if high_bin < low_bin {
        high_bin = low_bin;
    }

    let low_hz = bin_to_freq_hz(start_hz, stop_hz, n, low_bin);
    let high_hz = bin_to_freq_hz(start_hz, stop_hz, n, high_bin);
    let obw_hz = high_hz.saturating_sub(low_hz);
    let center_hz = low_hz + obw_hz / 2;

    Some(ObwReport {
        power_percent: pct,
        obw_hz,
        center_hz,
        low_hz,
        high_hz,
        total_power_dbm: watts_to_dbm(total_w),
    })
}

#[derive(Debug, Clone, Copy)]
pub struct BandwidthReport {
    pub drop_db: f64,
    pub peak_freq_hz: u64,
    pub peak_dbm: f64,
    pub bandwidth_hz: u64,
    pub center_hz: u64,
    pub low_hz: u64,
    pub high_hz: u64,
    pub q_factor: f64,
}

/// Measure `-drop_db` (e.g. `3.0` dB, `6.0` dB, `20.0` dB) signal/passband width with linear sub-bin interpolation.
pub fn measure_ndb_bandwidth(
    start_hz: u64,
    stop_hz: u64,
    levels_dbm: &[f32],
    drop_db: f64,
) -> Option<BandwidthReport> {
    let n = levels_dbm.len();
    if n < 3 || stop_hz <= start_hz {
        return None;
    }

    let drop = drop_db.abs().max(0.5);
    let first_rf = first_valid_rf_bin(start_hz, stop_hz, n);
    let peak_bin = argmax_from(levels_dbm, first_rf);
    let peak_dbm = levels_dbm[peak_bin] as f64;
    let target_dbm = peak_dbm - drop;
    let step_hz = ((stop_hz - start_hz) as f64) / ((n - 1) as f64);

    // Walk left from peak_bin until level drops <= target_dbm.
    let mut left_pos = 0.0_f64;
    let mut found_left = false;
    for i in (0..peak_bin).rev() {
        let v_lo = levels_dbm[i] as f64;
        let v_hi = levels_dbm[i + 1] as f64;
        if v_lo <= target_dbm {
            let frac = if (v_hi - v_lo).abs() > 1e-9 {
                ((target_dbm - v_lo) / (v_hi - v_lo)).clamp(0.0, 1.0)
            } else {
                0.5
            };
            left_pos = (i as f64) + frac;
            found_left = true;
            break;
        }
    }
    if !found_left {
        left_pos = 0.0;
    }

    // Walk right from peak_bin until level drops <= target_dbm.
    let mut right_pos = (n - 1) as f64;
    let mut found_right = false;
    for i in (peak_bin + 1)..n {
        let v_hi = levels_dbm[i - 1] as f64;
        let v_lo = levels_dbm[i] as f64;
        if v_lo <= target_dbm {
            let frac = if (v_hi - v_lo).abs() > 1e-9 {
                ((v_hi - target_dbm) / (v_hi - v_lo)).clamp(0.0, 1.0)
            } else {
                0.5
            };
            right_pos = ((i - 1) as f64) + frac;
            found_right = true;
            break;
        }
    }
    if !found_right {
        right_pos = (n - 1) as f64;
    }

    let low_hz = (start_hz as f64 + left_pos * step_hz).round() as u64;
    let high_hz = (start_hz as f64 + right_pos * step_hz).round() as u64;
    let bw_hz = high_hz.saturating_sub(low_hz);
    let center_hz = low_hz + bw_hz / 2;
    let q_factor = if bw_hz > 0 {
        (center_hz as f64) / (bw_hz as f64)
    } else {
        0.0
    };

    Some(BandwidthReport {
        drop_db: drop,
        peak_freq_hz: bin_to_freq_hz(start_hz, stop_hz, n, peak_bin),
        peak_dbm,
        bandwidth_hz: bw_hz,
        center_hz,
        low_hz,
        high_hz,
        q_factor,
    })
}

#[derive(Debug, Clone, Copy)]
pub struct SnrReport {
    pub peak_freq_hz: u64,
    pub peak_dbm: f64,
    pub noise_floor_dbm: f64,
    pub snr_db: f64,
    pub noise_density_dbm_hz: Option<f64>,
}

/// Measure peak carrier Signal-to-Noise Ratio (dB) above robust noise floor estimate (30th percentile).
pub fn measure_snr(
    start_hz: u64,
    stop_hz: u64,
    levels_dbm: &[f32],
    rbw_hz: f64,
) -> Option<SnrReport> {
    if levels_dbm.is_empty() {
        return None;
    }
    let first_rf = first_valid_rf_bin(start_hz, stop_hz, levels_dbm.len());
    let peak_bin = argmax_from(levels_dbm, first_rf);
    let peak_dbm = levels_dbm[peak_bin] as f64;
    let noise_floor_dbm = estimate_noise_floor_dbm(&levels_dbm[first_rf..]);
    let noise_density = (rbw_hz > 1.0).then(|| noise_floor_dbm - 10.0 * rbw_hz.log10());

    Some(SnrReport {
        peak_freq_hz: bin_to_freq_hz(start_hz, stop_hz, levels_dbm.len(), peak_bin),
        peak_dbm,
        noise_floor_dbm,
        snr_db: peak_dbm - noise_floor_dbm,
        noise_density_dbm_hz: noise_density,
    })
}

#[derive(Debug, Clone, Copy)]
pub struct Oip3Report {
    pub f1_hz: u64,
    pub p1_dbm: f64,
    pub f2_hz: u64,
    pub p2_dbm: f64,
    pub im3_low_hz: u64,
    pub im3_low_dbm: f64,
    pub im3_low_dbc: f64,
    pub oip3_low_dbm: f64,
    pub im3_high_hz: u64,
    pub im3_high_dbm: f64,
    pub im3_high_dbc: f64,
    pub oip3_high_dbm: f64,
}

/// Two-tone Third-Order Intercept (`OIP3` & `IMD3`) measurement matching TinySA's `M_OIP3` formula.
pub fn measure_oip3(
    start_hz: u64,
    stop_hz: u64,
    levels_dbm: &[f32],
    tone1_hint_hz: Option<u64>,
    tone2_hint_hz: Option<u64>,
) -> Option<Oip3Report> {
    let n = levels_dbm.len();
    if n < 10 || stop_hz <= start_hz {
        return None;
    }

    let gate = (n / 80).clamp(2, 8);

    let (b1, b2) = match (tone1_hint_hz, tone2_hint_hz) {
        (Some(f1), Some(f2)) if f1 != f2 => {
            let (fa, fb) = if f1 < f2 { (f1, f2) } else { (f2, f1) };
            let i1 = local_peak_around(
                levels_dbm,
                freq_to_nearest_bin(start_hz, stop_hz, n, fa),
                gate,
            );
            let i2 = local_peak_around(
                levels_dbm,
                freq_to_nearest_bin(start_hz, stop_hz, n, fb),
                gate,
            );
            (i1.min(i2), i1.max(i2))
        }
        _ => {
            let peaks = find_top_peaks(start_hz, stop_hz, levels_dbm, 2, gate * 2, 6.0);
            if peaks.len() < 2 {
                return None;
            }
            let a = peaks[0].bin_index;
            let b = peaks[1].bin_index;
            (a.min(b), a.max(b))
        }
    };

    if b1 == b2 {
        return None;
    }

    let f1_hz = bin_to_freq_hz(start_hz, stop_hz, n, b1);
    let f2_hz = bin_to_freq_hz(start_hz, stop_hz, n, b2);
    let spacing = f2_hz.saturating_sub(f1_hz);
    if spacing == 0 || f1_hz < start_hz + spacing || f2_hz + spacing > stop_hz {
        return None;
    }

    let p1_dbm = levels_dbm[b1] as f64;
    let p2_dbm = levels_dbm[b2] as f64;

    let target_im3_low = f1_hz - spacing;
    let target_im3_high = f2_hz + spacing;

    let b_im_low = local_peak_around(
        levels_dbm,
        freq_to_nearest_bin(start_hz, stop_hz, n, target_im3_low),
        gate,
    );
    let b_im_high = local_peak_around(
        levels_dbm,
        freq_to_nearest_bin(start_hz, stop_hz, n, target_im3_high),
        gate,
    );

    let im3_low_dbm = levels_dbm[b_im_low] as f64;
    let im3_high_dbm = levels_dbm[b_im_high] as f64;

    // Matches `plot.c` lines 1995-2003: `oip3_low = sl + (sr - il)/2`, `oip3_high = sr + (sl - ir)/2`
    let oip3_low_dbm = p1_dbm + (p2_dbm - im3_low_dbm) * 0.5;
    let oip3_high_dbm = p2_dbm + (p1_dbm - im3_high_dbm) * 0.5;

    Some(Oip3Report {
        f1_hz,
        p1_dbm,
        f2_hz,
        p2_dbm,
        im3_low_hz: bin_to_freq_hz(start_hz, stop_hz, n, b_im_low),
        im3_low_dbm,
        im3_low_dbc: im3_low_dbm - p1_dbm,
        oip3_low_dbm,
        im3_high_hz: bin_to_freq_hz(start_hz, stop_hz, n, b_im_high),
        im3_high_dbm,
        im3_high_dbc: im3_high_dbm - p2_dbm,
        oip3_high_dbm,
    })
}

#[derive(Debug, Clone, Copy)]
pub struct AmDepthReport {
    pub carrier_hz: u64,
    pub carrier_dbm: f64,
    pub mod_freq_hz: u64,
    pub lsb_dbm: f64,
    pub usb_dbm: f64,
    pub avg_sideband_dbc: f64,
    pub depth_percent: f64,
}

/// Measure AM modulation depth (%) from carrier and `±mod_freq_hz` sidebands (`plot.c` `M_AM`).
pub fn measure_am_depth(
    start_hz: u64,
    stop_hz: u64,
    levels_dbm: &[f32],
    carrier_hint_hz: Option<u64>,
    mod_freq_hz: u64,
) -> Option<AmDepthReport> {
    let n = levels_dbm.len();
    if n < 7 || stop_hz <= start_hz || mod_freq_hz == 0 {
        return None;
    }

    let gate = (n / 100).clamp(1, 5);
    let first_rf = first_valid_rf_bin(start_hz, stop_hz, n);
    let c_bin = match carrier_hint_hz {
        Some(f) if f >= start_hz && f <= stop_hz => local_peak_around(
            levels_dbm,
            freq_to_nearest_bin(start_hz, stop_hz, n, f),
            gate * 2,
        ),
        _ => argmax_from(levels_dbm, first_rf),
    };
    let carrier_hz = bin_to_freq_hz(start_hz, stop_hz, n, c_bin);
    if carrier_hz < start_hz + mod_freq_hz || carrier_hz + mod_freq_hz > stop_hz {
        return None;
    }

    let approx_lsb = freq_to_nearest_bin(start_hz, stop_hz, n, carrier_hz - mod_freq_hz);
    let approx_usb = freq_to_nearest_bin(start_hz, stop_hz, n, carrier_hz + mod_freq_hz);
    let min_sep = c_bin.abs_diff(approx_lsb).min(c_bin.abs_diff(approx_usb));
    if min_sep == 0 {
        // Sweep bin spacing is too wide to separate modulation sidebands from the carrier.
        return None;
    }
    let sb_radius = gate.min((min_sep - 1) / 2);

    let lsb_bin = local_peak_around(levels_dbm, approx_lsb, sb_radius);
    let usb_bin = local_peak_around(levels_dbm, approx_usb, sb_radius);

    let carrier_dbm = levels_dbm[c_bin] as f64;
    let lsb_dbm = levels_dbm[lsb_bin] as f64;
    let usb_dbm = levels_dbm[usb_bin] as f64;

    let avg_sb_dbc = (lsb_dbm + usb_dbm) * 0.5 - carrier_dbm;
    // For sinusoidal AM of modulation index m: each sideband is 20*log10(m/2) dBc => m = 2 * 10^(dBc/20).
    let depth_percent = (200.0 * 10.0_f64.powf(avg_sb_dbc / 20.0)).clamp(0.0, 200.0);

    Some(AmDepthReport {
        carrier_hz,
        carrier_dbm,
        mod_freq_hz,
        lsb_dbm,
        usb_dbm,
        avg_sideband_dbc: avg_sb_dbc,
        depth_percent,
    })
}

#[derive(Debug, Clone, Copy)]
pub struct PhaseNoiseReport {
    pub carrier_hz: u64,
    pub carrier_dbm: f64,
    pub offset_hz: i64,
    pub measure_freq_hz: u64,
    pub offset_level_dbm: f64,
    pub dbc: f64,
    pub dbc_per_hz: Option<f64>,
}

/// Measure carrier-relative Phase Noise (`dBc/Hz`) at `carrier_hz + offset_hz`.
pub fn measure_phase_noise(
    start_hz: u64,
    stop_hz: u64,
    levels_dbm: &[f32],
    carrier_hint_hz: Option<u64>,
    offset_hz: i64,
    rbw_hz: f64,
) -> Option<PhaseNoiseReport> {
    let n = levels_dbm.len();
    if n < 5 || stop_hz <= start_hz || offset_hz == 0 {
        return None;
    }

    let first_rf = first_valid_rf_bin(start_hz, stop_hz, n);
    let c_bin = match carrier_hint_hz {
        Some(f) if f >= start_hz && f <= stop_hz => local_peak_around(
            levels_dbm,
            freq_to_nearest_bin(start_hz, stop_hz, n, f),
            4,
        ),
        _ => argmax_from(levels_dbm, first_rf),
    };
    let carrier_hz = bin_to_freq_hz(start_hz, stop_hz, n, c_bin);
    let target = (carrier_hz as i128) + (offset_hz as i128);
    if target < (start_hz as i128) || target > (stop_hz as i128) {
        return None;
    }

    let target_hz = target as u64;
    let off_bin = freq_to_nearest_bin(start_hz, stop_hz, n, target_hz);
    let carrier_dbm = levels_dbm[c_bin] as f64;
    let offset_level_dbm = levels_dbm[off_bin] as f64;
    let dbc = offset_level_dbm - carrier_dbm;
    let dbc_per_hz = (rbw_hz > 1.0).then(|| dbc - 10.0 * rbw_hz.log10());

    Some(PhaseNoiseReport {
        carrier_hz,
        carrier_dbm,
        offset_hz,
        measure_freq_hz: bin_to_freq_hz(start_hz, stop_hz, n, off_bin),
        offset_level_dbm,
        dbc,
        dbc_per_hz,
    })
}

// ============================================================================
// Internal Helpers
// ============================================================================

pub fn estimate_noise_floor_dbm(levels_dbm: &[f32]) -> f64 {
    if levels_dbm.is_empty() {
        return -120.0;
    }
    let mut sorted: Vec<f32> = levels_dbm.to_vec();
    sorted.sort_by(|a, b| a.total_cmp(b));
    // 30th percentile resists narrowband carriers/harmonics while avoiding single-bin dropouts.
    let idx = ((sorted.len() - 1) * 30) / 100;
    sorted[idx] as f64
}

fn argmax_from(s: &[f32], start_idx: usize) -> usize {
    let start = start_idx.min(s.len().saturating_sub(1));
    let mut best_i = start;
    let mut best_v = f32::NEG_INFINITY;
    for (i, &v) in s.iter().enumerate().skip(start) {
        if v > best_v {
            best_v = v;
            best_i = i;
        }
    }
    best_i
}

fn argmin_from(s: &[f32], start_idx: usize) -> usize {
    let start = start_idx.min(s.len().saturating_sub(1));
    let mut best_i = start;
    let mut best_v = f32::INFINITY;
    for (i, &v) in s.iter().enumerate().skip(start) {
        if v < best_v {
            best_v = v;
            best_i = i;
        }
    }
    best_i
}

fn local_peak_around(s: &[f32], center: usize, radius: usize) -> usize {
    let lo = center.saturating_sub(radius);
    let hi = (center + radius).min(s.len().saturating_sub(1));
    let mut best = center.min(hi);
    let mut best_v = f32::NEG_INFINITY;
    for (i, &v) in s.iter().enumerate().take(hi + 1).skip(lo) {
        if v > best_v {
            best_v = v;
            best = i;
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn evaluates_multi_markers_delta_and_noise_density() {
        let mut trace = vec![-110.0_f32; 101];
        trace[25] = -20.0; // 125 MHz fundamental
        trace[50] = -65.0; // 150 MHz spur (-45 dBc)

        let mut m1 = MarkerConfig::new(1);
        m1.mode = MarkerMode::PeakTrack;

        let mut m2 = MarkerConfig::new(2);
        m2.enabled = true;
        m2.mode = MarkerMode::Normal;
        m2.target_freq_hz = 150_000_000;
        m2.delta_ref_id = Some(1);

        let mut m3 = MarkerConfig::new(3);
        m3.enabled = true;
        m3.mode = MarkerMode::MinTrack;
        m3.noise_marker = true;

        let ts = TraceSet {
            start_hz: 100_000_000,
            stop_hz: 200_000_000,
            live: &trace,
            max_hold: &[],
            min_hold: &[],
            ema: &[],
            rbw_hz: 10_000.0, // 10 kHz -> 40 dB-Hz
        };

        let evals = evaluate_markers(&[m1, m2, m3], &ts);
        assert_eq!(evals.len(), 3);
        assert_eq!(evals[0].frequency_hz, 125_000_000);
        assert_eq!(evals[0].level_dbm, -20.0);

        assert_eq!(evals[1].frequency_hz, 150_000_000);
        let (ref_id, df, dl) = evals[1].delta.unwrap();
        assert_eq!(ref_id, 1);
        assert_eq!(df, 25_000_000);
        assert!((dl - (-45.0)).abs() < 1e-6);

        // -110 dBm in 10 kHz RBW = -150 dBm/Hz
        assert!((evals[2].noise_dbm_per_hz.unwrap() - (-150.0)).abs() < 1e-5);
    }

    #[test]
    fn measures_harmonics_thd_oip3_and_am_depth() {
        // 0 .. 100 MHz in 1 MHz steps (101 points)
        let mut trace = vec![-120.0_f32; 101];
        trace[10] = -10.0; // 10 MHz fundamental
        trace[20] = -30.0; // 20 MHz 2nd harmonic (-20 dBc => 10% voltage THD)
        trace[30] = -50.0; // 30 MHz 3rd harmonic (-40 dBc => 1% voltage THD)

        let harm = measure_harmonics_thd(0, 100_000_000, &trace, Some(10_000_000), 5).unwrap();
        assert_eq!(harm.fundamental_hz, 10_000_000);
        assert_eq!(harm.harmonics.len(), 5);
        assert!((harm.harmonics[1].dbc - (-20.0)).abs() < 1e-4);
        // sqrt(0.01 + 0.0001) * 100 = 10.04987%
        assert!((harm.thd_percent - 10.04987).abs() < 0.02);

        // Two-tone OIP3 test: tones at 40 MHz (-10 dBm) and 45 MHz (-10 dBm), IM3 at 35 & 50 MHz (-70 dBm => -60 dBc => OIP3 = +20 dBm)
        let mut imd_trace = vec![-120.0_f32; 101];
        imd_trace[40] = -10.0;
        imd_trace[45] = -10.0;
        imd_trace[35] = -70.0;
        imd_trace[50] = -70.0;
        let oip3 = measure_oip3(0, 100_000_000, &imd_trace, None, None).unwrap();
        assert_eq!(oip3.f1_hz, 40_000_000);
        assert_eq!(oip3.f2_hz, 45_000_000);
        assert!((oip3.oip3_low_dbm - 20.0).abs() < 1e-4);
        assert!((oip3.oip3_high_dbm - 20.0).abs() < 1e-4);

        // AM 50% modulation depth => each sideband is 20*log10(0.5 / 2) = -12.0412 dBc
        let mut am_trace = vec![-120.0_f32; 101];
        am_trace[50] = -20.0;
        am_trace[49] = -32.0412;
        am_trace[51] = -32.0412;
        let am = measure_am_depth(0, 100_000_000, &am_trace, Some(50_000_000), 1_000_000).unwrap();
        assert!((am.depth_percent - 50.0).abs() < 0.1);
    }

    #[test]
    fn ignores_zero_hz_lo_feedthrough_spur_below_100_khz() {
        // Simulates a 0 .. 127 MHz 450-point sweep where bin 0 (0 Hz) has a +66 dBm LO zero spike
        // and a real -32 dBm 20m signal sits at bin 50.
        let mut trace = vec![-105.0_f32; 450];
        trace[0] = 66.03;
        trace[50] = -32.5;

        let (peak_idx, peak_dbm, min_dbm) =
            rf_peak_and_floor(0, 127_035_000, &trace).unwrap();
        assert_eq!(peak_idx, 50);
        assert!((peak_dbm - (-32.5)).abs() < 1e-4);
        assert!((min_dbm - (-105.0)).abs() < 1e-4);

        let peaks = find_top_peaks(0, 127_035_000, &trace, 4, 3, 6.0);
        assert_eq!(peaks[0].bin_index, 50);

        let snr = measure_snr(0, 127_035_000, &trace, 10_000.0).unwrap();
        assert!((snr.peak_dbm - (-32.5)).abs() < 1e-4);
    }
}
