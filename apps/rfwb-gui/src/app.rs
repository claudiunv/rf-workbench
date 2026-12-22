//! Native `egui` RF Workbench Dashboard (`rfwb-gui`).

use std::fs;
use std::io::Write as _;
use std::path::PathBuf;
use std::time::Instant;

use egui::{Align2, Color32, ColorImage, RichText, TextureHandle, TextureOptions};
use egui_plot::{
    HLine, Legend, Line, LineStyle, MarkerShape, Plot, PlotPoint, PlotPoints, Points, Text, VLine,
};
use rfwb_proto::analysis::{
    evaluate_markers, find_top_peaks, measure_am_depth, measure_channel_power,
    measure_harmonics_thd, measure_ndb_bandwidth, measure_occupied_bw, measure_oip3,
    measure_phase_noise, measure_snr, EvaluatedMarker, MarkerConfig, MarkerMode,
    MarkerTraceSource, TraceSet, MAX_MARKERS,
};
use rfwb_proto::bmp::{decode_bmp_to_rgba8, encode_rgb888_to_bmp};
use rfwb_proto::freq::{format_freq_compact, format_freq_hz, parse_freq_hz};
use rfwb_proto::units::DisplayUnit;
use rfwb_proto::v1::{
    DeviceSummary, LevelUnit, ModulationType, OperatingMode, PortDescriptor, StorageFileEntry,
};

use crate::waterfall::WaterfallBuffer;
use crate::worker::{BackendBridge, GuiCommand, GuiEvent, OverviewSnapshot};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ActiveTab {
    Spectrum,
    SignalGen,
    Storage,
    ScreenAndConsole,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum AutoMeasureMode {
    Off,
    HarmonicsThd,
    ChannelPower,
    OccupiedBw,
    NdbBandwidth,
    Snr,
    Oip3,
    AmDepth,
    PhaseNoise,
}

impl AutoMeasureMode {
    const ALL: [AutoMeasureMode; 9] = [
        Self::Off,
        Self::HarmonicsThd,
        Self::ChannelPower,
        Self::OccupiedBw,
        Self::NdbBandwidth,
        Self::Snr,
        Self::Oip3,
        Self::AmDepth,
        Self::PhaseNoise,
    ];

    fn label(self) -> &'static str {
        match self {
            Self::Off => "Off",
            Self::HarmonicsThd => "Harmonics & THD",
            Self::ChannelPower => "Channel Power & ACPR",
            Self::OccupiedBw => "Occupied Bandwidth (OBW)",
            Self::NdbBandwidth => "-N dB Bandwidth & Q",
            Self::Snr => "SNR & Noise Floor",
            Self::Oip3 => "Two-Tone OIP3 / IMD3",
            Self::AmDepth => "AM Modulation Depth",
            Self::PhaseNoise => "Phase Noise @ Offset",
        }
    }
}

const MARKER_COLORS: [Color32; MAX_MARKERS] = [
    Color32::from_rgb(255, 220, 55),  // M1 Gold
    Color32::from_rgb(65, 225, 255),  // M2 Cyan
    Color32::from_rgb(255, 115, 95),  // M3 Coral
    Color32::from_rgb(195, 130, 255), // M4 Violet
    Color32::from_rgb(145, 245, 85),  // M5 Lime
    Color32::from_rgb(255, 165, 50),  // M6 Orange
    Color32::from_rgb(255, 120, 200), // M7 Pink
    Color32::from_rgb(120, 185, 255), // M8 Sky
];

const HAM_BAND_PRESETS: &[(&str, u64, u64)] = &[
    ("160m", 1_800_000, 2_000_000),
    ("80m", 3_500_000, 3_800_000),
    ("40m", 7_000_000, 7_300_000),
    ("20m", 14_000_000, 14_350_000),
    ("15m", 21_000_000, 21_450_000),
    ("10m", 28_000_000, 29_700_000),
    ("6m", 50_000_000, 54_000_000),
    ("FM BC", 88_000_000, 108_000_000),
    ("2m", 144_000_000, 148_000_000),
    ("70cm", 430_000_000, 440_000_000),
    ("23cm", 1_240_000_000, 1_300_000_000),
    ("2.4G", 2_400_000_000, 2_500_000_000),
];

enum SdPreviewContent {
    None,
    Image {
        filename: String,
        width: u32,
        height: u32,
        texture: TextureHandle,
    },
    Text {
        filename: String,
        preview_text: String,
        csv_trace: Vec<[f64; 2]>,
    },
}

pub struct RfWorkbenchApp {
    bridge: BackendBridge,
    rpc_url: String,
    pub_url: String,

    // Daemon & device connection state
    daemon_online: bool,
    daemon_version: String,
    ports: Vec<PortDescriptor>,
    selected_port: String,
    devices: Vec<DeviceSummary>,
    selected_device_id: String,
    battery_mv: u32,
    raw_device_info: String,
    status_line: String,
    is_error_status: bool,

    active_tab: ActiveTab,

    // Global Level Unit (`dBm`, `dBmV`, `dBµV`, `Vrms`, `Vpp`, `Watt`, `RAW`)
    display_unit: DisplayUnit,
    /// Optional override allowing logarithmic dB Y-axis plotting when viewing linear marker/measurement units.
    keep_log_plot_for_linear_unit: bool,

    // Spectrum Analyzer controls & trace state
    start_freq_input: String,
    stop_freq_input: String,
    sweep_points: u32,
    stream_interval_ms: u32,
    stream_active: bool,
    remote_fast_ui_off: bool,

    lna_enabled: bool,
    atten_auto: bool,
    atten_db: u32,
    rbw_choice: String,
    ext_gain_db: f32,
    ext_gain_draft_db: f32,

    show_max_hold: bool,
    show_min_hold: bool,
    show_ema: bool,
    ema_alpha: f32,

    live_start_hz: u64,
    live_stop_hz: u64,
    live_levels: Vec<f32>,
    live_is_raw: bool,
    max_hold_levels: Vec<f32>,
    min_hold_levels: Vec<f32>,
    ema_levels: Vec<f32>,
    live_seq: u64,
    last_frame_instant: Option<Instant>,
    measured_fps: f32,

    // Multiple Markers (`M1 .. M8`) & Automated Measurements state
    show_analysis_panel: bool,
    markers: [MarkerConfig; MAX_MARKERS],
    marker_freq_inputs: [String; MAX_MARKERS],
    active_marker_idx: usize,
    click_plot_moves_marker: bool,
    show_marker_vlines: bool,

    measure_mode: AutoMeasureMode,
    meas_harm_f0_input: String,
    meas_harm_max_order: u32,
    meas_ch_center_input: String,
    meas_ch_width_input: String,
    meas_obw_percent: f64,
    meas_bw_drop_db: f64,
    meas_oip3_f1_input: String,
    meas_oip3_f2_input: String,
    meas_am_carrier_input: String,
    meas_am_tone_input: String,
    meas_pn_carrier_input: String,
    meas_pn_offset_input: String,

    waterfall: WaterfallBuffer,
    waterfall_tex: Option<TextureHandle>,
    csv_export_dir: String,

    // Signal Generator state
    operating_mode: OperatingMode,
    rf_output_enabled: bool,
    rf_safety_armed: bool,
    gen_freq_input: String,
    gen_level_dbm: f32,
    gen_modulation: ModulationType,
    gen_mod_freq_hz: u32,
    gen_am_depth: u32,
    gen_fm_dev_hz: u32,
    cal_output_mhz: u32,

    // MicroSD Storage browser state
    sd_pattern: String,
    sd_download_dir: String,
    sd_files: Vec<StorageFileEntry>,
    sd_pending_delete: Option<String>,
    sd_preview: SdPreviewContent,

    // Screen Capture & Console state
    screen_tex: Option<TextureHandle>,
    screen_rgb: Option<(u32, u32, Vec<u8>)>,
    console_input: String,
    console_log: String,
}

impl RfWorkbenchApp {
    pub fn new(cc: &eframe::CreationContext<'_>, rpc_url: String, pub_url: String) -> Self {
        cc.egui_ctx.set_visuals(egui::Visuals::dark());

        let bridge = BackendBridge::spawn(rpc_url.clone(), pub_url.clone(), cc.egui_ctx.clone());
        bridge.send(GuiCommand::RefreshOverview {
            selected_device: String::new(),
        });

        let markers = std::array::from_fn(|i| MarkerConfig::new(i + 1));
        let marker_freq_inputs = std::array::from_fn(|_| "98M".to_string());

        Self {
            bridge,
            rpc_url,
            pub_url,
            daemon_online: false,
            daemon_version: String::new(),
            ports: Vec::new(),
            selected_port: String::new(),
            devices: Vec::new(),
            selected_device_id: String::new(),
            battery_mv: 0,
            raw_device_info: String::new(),
            status_line: "Connecting to rfwbd over NNG...".into(),
            is_error_status: false,
            active_tab: ActiveTab::Spectrum,

            display_unit: DisplayUnit::Dbm,
            keep_log_plot_for_linear_unit: false,

            start_freq_input: "88M".into(),
            stop_freq_input: "108M".into(),
            sweep_points: 450,
            stream_interval_ms: 0,
            stream_active: false,
            remote_fast_ui_off: false,

            lna_enabled: false,
            atten_auto: true,
            atten_db: 0,
            rbw_choice: "auto".into(),
            ext_gain_db: 0.0,
            ext_gain_draft_db: 0.0,

            show_max_hold: true,
            show_min_hold: false,
            show_ema: false,
            ema_alpha: 0.25,

            live_start_hz: 88_000_000,
            live_stop_hz: 108_000_000,
            live_levels: Vec::new(),
            live_is_raw: false,
            max_hold_levels: Vec::new(),
            min_hold_levels: Vec::new(),
            ema_levels: Vec::new(),
            live_seq: 0,
            last_frame_instant: None,
            measured_fps: 0.0,

            show_analysis_panel: true,
            markers,
            marker_freq_inputs,
            active_marker_idx: 0,
            click_plot_moves_marker: false,
            show_marker_vlines: false,

            measure_mode: AutoMeasureMode::Off,
            meas_harm_f0_input: String::new(),
            meas_harm_max_order: 5,
            meas_ch_center_input: String::new(),
            meas_ch_width_input: String::new(),
            meas_obw_percent: 99.0,
            meas_bw_drop_db: 3.0,
            meas_oip3_f1_input: String::new(),
            meas_oip3_f2_input: String::new(),
            meas_am_carrier_input: String::new(),
            meas_am_tone_input: "1k".into(),
            meas_pn_carrier_input: String::new(),
            meas_pn_offset_input: "10k".into(),

            waterfall: WaterfallBuffer::new(160),
            waterfall_tex: None,
            csv_export_dir: "sweeps".into(),

            operating_mode: OperatingMode::SpectrumAnalyzer,
            rf_output_enabled: false,
            rf_safety_armed: false,
            gen_freq_input: "145.5M".into(),
            gen_level_dbm: -30.0,
            gen_modulation: ModulationType::Off,
            gen_mod_freq_hz: 1000,
            gen_am_depth: 50,
            gen_fm_dev_hz: 3000,
            cal_output_mhz: 0,

            sd_pattern: String::new(),
            sd_download_dir: "sd_downloads".into(),
            sd_files: Vec::new(),
            sd_pending_delete: None,
            sd_preview: SdPreviewContent::None,

            screen_tex: None,
            screen_rgb: None,
            console_input: String::new(),
            console_log: String::new(),
        }
    }

    fn set_notice(&mut self, msg: impl Into<String>) {
        self.status_line = msg.into();
        self.is_error_status = false;
    }

    fn set_error(&mut self, msg: impl Into<String>) {
        self.status_line = msg.into();
        self.is_error_status = true;
    }

    fn reset_trace_holds(&mut self) {
        self.max_hold_levels.clear();
        self.min_hold_levels.clear();
        self.ema_levels.clear();
    }

    /// Synchronize local UI `ext_gain_db` and shift the waterfall dynamic range window by `-delta_ext_gain`
    /// so external attenuators (e.g. `-40 dB`) or preamps (`+20 dB`) keep waterfall contrast aligned.
    fn sync_local_ext_gain(&mut self, new_ext_gain_db: f32) {
        let delta = new_ext_gain_db - self.ext_gain_db;
        if delta.abs() > 0.05 {
            self.waterfall.min_dbm = (self.waterfall.min_dbm - delta).clamp(-165.0, 95.0);
            self.waterfall.max_dbm = (self.waterfall.max_dbm - delta)
                .clamp(self.waterfall.min_dbm + 5.0, 105.0);
            self.waterfall.mark_dirty();
        }
        self.ext_gain_db = new_ext_gain_db;
        self.ext_gain_draft_db = new_ext_gain_db;
    }

    fn request_set_ext_gain(&mut self, gain_db: f32) {
        let clamped = ((gain_db.clamp(-100.0, 100.0)) * 10.0).round() / 10.0;
        self.ext_gain_draft_db = clamped;
        self.bridge.send(GuiCommand::SetExtGain {
            device_id: self.selected_device_id.clone(),
            ext_gain_db: clamped,
        });
    }

    fn effective_rbw_hz(&self) -> f64 {
        if let Ok(khz) = self.rbw_choice.parse::<f64>() {
            if khz > 0.0 {
                return khz * 1000.0;
            }
        }
        // Estimate TinySA auto-RBW (~span / 150 clamped to 200 Hz .. 850 kHz).
        let span = self.live_stop_hz.saturating_sub(self.live_start_hz) as f64;
        if span > 0.0 {
            (span / 150.0).clamp(200.0, 850_000.0)
        } else {
            10_000.0
        }
    }

    fn ingest_overview(&mut self, snap: OverviewSnapshot) {
        self.daemon_online = true;
        self.daemon_version = snap.daemon_version;
        self.ports = snap.ports;
        if self.selected_port.is_empty() {
            if let Some(first) = self.ports.first() {
                self.selected_port = first.port_path.clone();
            }
        }
        self.devices = snap.devices;
        if self.selected_device_id.is_empty()
            || !self
                .devices
                .iter()
                .any(|d| d.device_id == self.selected_device_id)
        {
            self.selected_device_id = self
                .devices
                .first()
                .map(|d| d.device_id.clone())
                .unwrap_or_default();
        }

        if let Some(info) = snap.active_info {
            self.battery_mv = info.battery_mv;
            self.raw_device_info = info.raw_info;
            if let Some(d) = info.device {
                self.stream_active = d.stream_active;
                self.operating_mode = OperatingMode::try_from(d.operating_mode)
                    .unwrap_or(OperatingMode::SpectrumAnalyzer);
                self.rf_output_enabled = d.rf_output_enabled;
                self.sync_local_ext_gain(d.ext_gain_db);
                if let Ok(lu) = LevelUnit::try_from(d.active_unit) {
                    if lu != LevelUnit::Unspecified {
                        self.display_unit = DisplayUnit::from_proto(lu);
                    }
                }
            }
        }

        if let Some(sw) = snap.sweep {
            self.start_freq_input = format_freq_compact(sw.start_hz);
            self.stop_freq_input = format_freq_compact(sw.stop_hz);
            if sw.points > 0 {
                self.sweep_points = sw.points;
            }
        }

        if let Some(st) = snap.stream {
            self.stream_active = st.active;
            if st.active {
                self.start_freq_input = format_freq_compact(st.start_hz);
                self.stop_freq_input = format_freq_compact(st.stop_hz);
                self.sweep_points = st.points;
                self.stream_interval_ms = st.interval_ms;
            }
        }

        if let Some(sg) = snap.siggen {
            self.apply_siggen_status(sg);
        }

        self.set_notice(format!(
            "Connected to rfwbd v{} ({} instrument(s) active)",
            self.daemon_version,
            self.devices.len()
        ));
    }

    fn apply_siggen_status(&mut self, sg: rfwb_proto::v1::SignalGenStatus) {
        self.operating_mode =
            OperatingMode::try_from(sg.mode).unwrap_or(OperatingMode::SpectrumAnalyzer);
        self.rf_output_enabled = sg.rf_output_enabled;
        if !sg.rf_output_enabled {
            self.rf_safety_armed = false;
        }
        self.gen_freq_input = format_freq_compact(sg.frequency_hz);
        self.gen_level_dbm = sg.level_dbm;
        self.gen_modulation =
            ModulationType::try_from(sg.modulation).unwrap_or(ModulationType::Off);
        self.gen_mod_freq_hz = sg.mod_freq_hz;
        self.gen_am_depth = sg.am_depth_percent;
        self.gen_fm_dev_hz = sg.fm_deviation_hz;
        self.cal_output_mhz = sg.cal_output_mhz;
    }

    fn drain_events(&mut self, ctx: &egui::Context) {
        while let Ok(ev) = self.bridge.evt_rx.try_recv() {
            match ev {
                GuiEvent::DaemonOffline(msg) => {
                    self.daemon_online = false;
                    self.stream_active = false;
                    self.set_error(msg);
                }

                GuiEvent::Overview(snap) => self.ingest_overview(snap),

                GuiEvent::DeviceConnected(dev) => {
                    let id = dev.device_id.clone();
                    self.selected_device_id = id.clone();
                    self.set_notice(format!("Connected {} ({})", id, dev.board_name));
                    self.bridge.send(GuiCommand::RefreshOverview {
                        selected_device: id,
                    });
                }

                GuiEvent::DeviceDisconnected(id) => {
                    self.devices.retain(|d| d.device_id != id);
                    if self.selected_device_id == id {
                        self.selected_device_id = self
                            .devices
                            .first()
                            .map(|d| d.device_id.clone())
                            .unwrap_or_default();
                    }
                    self.stream_active = false;
                    self.rf_output_enabled = false;
                    self.set_notice(format!("Disconnected {id}"));
                }

                GuiEvent::SweepUpdated(sw) => {
                    self.start_freq_input = format_freq_compact(sw.start_hz);
                    self.stop_freq_input = format_freq_compact(sw.stop_hz);
                    self.sweep_points = sw.points;
                    self.reset_trace_holds();
                    self.set_notice(format!(
                        "Sweep set: {} .. {} ({} pts)",
                        format_freq_hz(sw.start_hz),
                        format_freq_hz(sw.stop_hz),
                        sw.points
                    ));
                }

                GuiEvent::StreamStatusUpdated(st) => {
                    self.stream_active = st.active;
                    self.set_notice(if st.active {
                        format!(
                            "Live sweep streaming ACTIVE ({} .. {}, {} pts)",
                            format_freq_hz(st.start_hz),
                            format_freq_hz(st.stop_hz),
                            st.points
                        )
                    } else {
                        "Live sweep streaming stopped".into()
                    });
                }

                GuiEvent::SigGenUpdated(sg) => {
                    let rf_on = sg.rf_output_enabled;
                    let freq = sg.frequency_hz;
                    let lvl = sg.level_dbm;
                    self.apply_siggen_status(sg);
                    if self.operating_mode == OperatingMode::SignalGenerator {
                        self.stream_active = false;
                    }
                    self.set_notice(format!(
                        "Generator: mode={:?}, carrier={} @ {:.1} dBm, RF={}",
                        self.operating_mode,
                        format_freq_hz(freq),
                        lvl,
                        if rf_on { "ON" } else { "OFF" }
                    ));
                }

                GuiEvent::SweepFrameReceived(frame) => {
                    if !self.selected_device_id.is_empty()
                        && !frame.device_id.is_empty()
                        && frame.device_id != self.selected_device_id
                    {
                        continue;
                    }

                    let now = Instant::now();
                    if let Some(prev) = self.last_frame_instant {
                        let dt = now.duration_since(prev).as_secs_f32();
                        if dt > 0.001 && dt < 10.0 {
                            let inst_fps = 1.0 / dt;
                            self.measured_fps = if self.measured_fps <= 0.01 {
                                inst_fps
                            } else {
                                self.measured_fps * 0.7 + inst_fps * 0.3
                            };
                        }
                    }
                    self.last_frame_instant = Some(now);

                    let span_changed = self.live_start_hz != frame.start_hz
                        || self.live_stop_hz != frame.stop_hz
                        || self.live_levels.len() != frame.levels_dbm.len()
                        || self.live_is_raw != frame.is_raw;

                    self.live_start_hz = frame.start_hz;
                    self.live_stop_hz = frame.stop_hz;
                    self.live_seq = frame.sequence;
                    self.live_is_raw = frame.is_raw;

                    if span_changed {
                        self.max_hold_levels = frame.levels_dbm.clone();
                        self.min_hold_levels = frame.levels_dbm.clone();
                        self.ema_levels = frame.levels_dbm.clone();
                    } else {
                        if self.max_hold_levels.len() != frame.levels_dbm.len() {
                            self.max_hold_levels = frame.levels_dbm.clone();
                        } else {
                            for (m, &v) in
                                self.max_hold_levels.iter_mut().zip(frame.levels_dbm.iter())
                            {
                                if v > *m {
                                    *m = v;
                                }
                            }
                        }

                        if self.min_hold_levels.len() != frame.levels_dbm.len() {
                            self.min_hold_levels = frame.levels_dbm.clone();
                        } else {
                            for (m, &v) in
                                self.min_hold_levels.iter_mut().zip(frame.levels_dbm.iter())
                            {
                                if v < *m {
                                    *m = v;
                                }
                            }
                        }

                        let a = self.ema_alpha.clamp(0.02, 1.0);
                        if self.ema_levels.len() != frame.levels_dbm.len() {
                            self.ema_levels = frame.levels_dbm.clone();
                        } else {
                            for (e, &v) in self.ema_levels.iter_mut().zip(frame.levels_dbm.iter()) {
                                *e = *e * (1.0 - a) + v * a;
                            }
                        }
                    }

                    self.waterfall
                        .push_sweep(frame.start_hz, frame.stop_hz, &frame.levels_dbm);
                    self.live_levels = frame.levels_dbm;
                }

                GuiEvent::DeviceStateReceived(st) => {
                    if self.selected_device_id.is_empty() || st.device_id == self.selected_device_id
                    {
                        self.stream_active = st.stream_active;
                        self.rf_output_enabled = st.rf_output_enabled;
                        if st.connected {
                            self.sync_local_ext_gain(st.ext_gain_db);
                        }
                        if let Ok(m) = OperatingMode::try_from(st.operating_mode) {
                            if m != OperatingMode::Unspecified {
                                self.operating_mode = m;
                            }
                        }
                        if let Ok(lu) = LevelUnit::try_from(st.active_unit) {
                            if lu != LevelUnit::Unspecified {
                                self.display_unit = DisplayUnit::from_proto(lu);
                            }
                        }
                        if !st.connected {
                            self.devices.retain(|d| d.device_id != st.device_id);
                        }
                        if st.ui_resumed {
                            self.remote_fast_ui_off = false;
                        }
                        self.set_notice(format!("[{}] {}", st.device_id, st.message));
                    }
                }

                GuiEvent::ExtGainUpdated(applied_db) => {
                    self.sync_local_ext_gain(applied_db);
                    self.reset_trace_holds();
                    self.set_notice(format!(
                        "EXT GAIN set to {:+.1} dB ({})",
                        applied_db,
                        if applied_db < -0.05 {
                            format!("{:.1} dB external attenuator", -applied_db)
                        } else if applied_db > 0.05 {
                            format!("+{:.1} dB external amplifier", applied_db)
                        } else {
                            "direct 0 dB".into()
                        }
                    ));
                }

                GuiEvent::SdFilesListed(files) => {
                    let count = files.len();
                    self.sd_files = files;
                    self.sd_pending_delete = None;
                    self.set_notice(format!("MicroSD card listed ({count} file(s))"));
                }

                GuiEvent::SdFilePreview { filename, data } => {
                    let lower = filename.to_ascii_lowercase();
                    if lower.ends_with(".bmp") {
                        match decode_bmp_to_rgba8(&data) {
                            Ok((w, h, rgba)) => {
                                let img = ColorImage::from_rgba_unmultiplied(
                                    [w as usize, h as usize],
                                    &rgba,
                                );
                                let tex = ctx.load_texture(
                                    format!("sd_bmp_{filename}"),
                                    img,
                                    TextureOptions::LINEAR,
                                );
                                self.sd_preview = SdPreviewContent::Image {
                                    filename: filename.clone(),
                                    width: w,
                                    height: h,
                                    texture: tex,
                                };
                                self.set_notice(format!(
                                    "Loaded SD screenshot '{filename}' ({w}x{h})"
                                ));
                            }
                            Err(e) => {
                                self.set_error(format!("BMP preview decode failed: {e}"));
                            }
                        }
                    } else {
                        let text = String::from_utf8_lossy(&data);
                        let preview_text: String =
                            text.lines().take(200).collect::<Vec<_>>().join("\n");
                        let csv_trace = parse_csv_trace(&text);
                        self.sd_preview = SdPreviewContent::Text {
                            filename: filename.clone(),
                            preview_text,
                            csv_trace,
                        };
                        self.set_notice(format!(
                            "Loaded SD file '{filename}' ({} bytes)",
                            data.len()
                        ));
                    }
                }

                GuiEvent::SdFileSaved {
                    filename,
                    dest_path,
                    bytes,
                } => {
                    self.set_notice(format!(
                        "Saved '{filename}' -> '{}' ({bytes} bytes)",
                        dest_path.display()
                    ));
                }

                GuiEvent::ScreenCaptured {
                    width,
                    height,
                    rgb888,
                } => {
                    let mut rgba = Vec::with_capacity((width as usize) * (height as usize) * 4);
                    for px in rgb888.chunks_exact(3) {
                        rgba.push(px[0]);
                        rgba.push(px[1]);
                        rgba.push(px[2]);
                        rgba.push(255);
                    }
                    let img = ColorImage::from_rgba_unmultiplied(
                        [width as usize, height as usize],
                        &rgba,
                    );
                    if let Some(tex) = &mut self.screen_tex {
                        tex.set(img, TextureOptions::LINEAR);
                    } else {
                        self.screen_tex = Some(ctx.load_texture(
                            "tinysa_live_screen",
                            img,
                            TextureOptions::LINEAR,
                        ));
                    }
                    self.screen_rgb = Some((width, height, rgb888));
                    self.set_notice(format!("Captured {width}x{height} LCD screen"));
                }

                GuiEvent::ConsoleReply {
                    command,
                    output,
                    ui_resumed,
                } => {
                    if ui_resumed {
                        self.remote_fast_ui_off = false;
                        self.console_log
                            .push_str("[notice: local LCD UI resumed on device]\n");
                    }
                    self.console_log.push_str(&format!("ch> {command}\n"));
                    if !output.is_empty() {
                        self.console_log.push_str(&output);
                        self.console_log.push('\n');
                    }
                }

                GuiEvent::StatusNotice(msg) => self.set_notice(msg),

                GuiEvent::Error(err) => self.set_error(err),
            }
        }

        if let Some(img) = self.waterfall.take_color_image_if_dirty() {
            if let Some(tex) = &mut self.waterfall_tex {
                tex.set(img, TextureOptions::LINEAR);
            } else {
                self.waterfall_tex =
                    Some(ctx.load_texture("rfwb_waterfall", img, TextureOptions::LINEAR));
            }
        }
    }

    // ========================================================================
    // Top Bar & Unit Switcher
    // ========================================================================

    fn render_top_bar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.heading(RichText::new("RF Workbench").strong());
            ui.separator();

            let (pill_text, pill_color) = if self.daemon_online {
                (
                    format!("NNG ONLINE (v{})", self.daemon_version),
                    Color32::from_rgb(35, 165, 85),
                )
            } else {
                ("NNG OFFLINE".to_string(), Color32::from_rgb(200, 55, 55))
            };
            ui.label(
                RichText::new(format!(" ● {pill_text} "))
                    .color(Color32::WHITE)
                    .background_color(pill_color)
                    .strong(),
            );

            if ui.button("⟳ Refresh").clicked() {
                self.bridge.send(GuiCommand::RefreshOverview {
                    selected_device: self.selected_device_id.clone(),
                });
            }

            ui.separator();

            egui::ComboBox::from_id_salt("usb_port_combo")
                .selected_text(if self.selected_port.is_empty() {
                    "(auto port)"
                } else {
                    &self.selected_port
                })
                .width(125.0)
                .show_ui(ui, |ui| {
                    ui.selectable_value(
                        &mut self.selected_port,
                        String::new(),
                        "(auto-detect RF port)",
                    );
                    for p in &self.ports {
                        let label = if p.product.is_empty() {
                            p.port_path.clone()
                        } else {
                            format!("{} ({})", p.port_path, p.product)
                        };
                        ui.selectable_value(&mut self.selected_port, p.port_path.clone(), label);
                    }
                });

            if ui.button("Connect USB").clicked() {
                self.bridge.send(GuiCommand::ConnectPort {
                    port_path: self.selected_port.clone(),
                    device_id: String::new(),
                });
            }

            if !self.devices.is_empty() {
                ui.separator();
                let current_label = self
                    .devices
                    .iter()
                    .find(|d| d.device_id == self.selected_device_id)
                    .map(|d| format!("{} — {}", d.device_id, d.board_name))
                    .unwrap_or_else(|| self.selected_device_id.clone());

                let prev_id = self.selected_device_id.clone();
                egui::ComboBox::from_id_salt("active_device_combo")
                    .selected_text(current_label)
                    .width(220.0)
                    .show_ui(ui, |ui| {
                        for d in &self.devices {
                            ui.selectable_value(
                                &mut self.selected_device_id,
                                d.device_id.clone(),
                                format!("{} — {} ({})", d.device_id, d.board_name, d.port_path),
                            );
                        }
                    });
                if self.selected_device_id != prev_id {
                    self.bridge.send(GuiCommand::RefreshOverview {
                        selected_device: self.selected_device_id.clone(),
                    });
                }

                if self.battery_mv > 0 {
                    let v = (self.battery_mv as f32) / 1000.0;
                    let bat_color = if v < 3.55 {
                        Color32::from_rgb(240, 100, 80)
                    } else {
                        Color32::from_rgb(130, 220, 150)
                    };
                    ui.label(
                        RichText::new(format!("🔋 {v:.2} V"))
                            .color(bat_color)
                            .monospace(),
                    );
                }

                if self.stream_active {
                    ui.label(
                        RichText::new(format!(" STREAMING ({:.1} Hz) ", self.measured_fps))
                            .color(Color32::BLACK)
                            .background_color(Color32::from_rgb(80, 220, 130))
                            .strong(),
                    );
                }

                if self.ext_gain_db.abs() > 0.05 {
                    let (badge_txt, badge_bg) = if self.ext_gain_db < 0.0 {
                        (
                            format!(" EXT GAIN {:+.1} dB (Atten) ", self.ext_gain_db),
                            Color32::from_rgb(205, 135, 30),
                        )
                    } else {
                        (
                            format!(" EXT GAIN {:+.1} dB (Amp) ", self.ext_gain_db),
                            Color32::from_rgb(35, 145, 195),
                        )
                    };
                    ui.label(
                        RichText::new(badge_txt)
                            .color(Color32::WHITE)
                            .background_color(badge_bg)
                            .monospace()
                            .strong(),
                    );
                    if ui
                        .small_button("0 dB")
                        .on_hover_text("Reset EXT GAIN compensation to 0.0 dB")
                        .clicked()
                    {
                        self.request_set_ext_gain(0.0);
                    }
                }

                if ui.button("Disconnect").clicked() {
                    self.bridge.send(GuiCommand::DisconnectDevice {
                        device_id: self.selected_device_id.clone(),
                    });
                }
            }
        });

        // Global RF Output safety banner
        if self.rf_output_enabled {
            ui.add_space(4.0);
            egui::Frame::new()
                .fill(Color32::from_rgb(150, 25, 25))
                .inner_margin(6.0)
                .corner_radius(4.0)
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(format!(
                                "⚠ RF GENERATOR OUTPUT ACTIVE — {} @ {:.1} dBm",
                                self.gen_freq_input, self.gen_level_dbm
                            ))
                            .color(Color32::WHITE)
                            .strong(),
                        );
                        if ui
                            .button(
                                RichText::new("  SHUT OFF RF OUTPUT NOW  ")
                                    .color(Color32::WHITE)
                                    .strong(),
                            )
                            .clicked()
                        {
                            self.rf_safety_armed = false;
                            self.bridge.send(GuiCommand::SetRfOutput {
                                device_id: self.selected_device_id.clone(),
                                enabled: false,
                            });
                        }
                    });
                });
        }

        ui.add_space(4.0);
        ui.horizontal_wrapped(|ui| {
            ui.selectable_value(
                &mut self.active_tab,
                ActiveTab::Spectrum,
                "📈 Spectrum & Waterfall",
            );
            ui.selectable_value(
                &mut self.active_tab,
                ActiveTab::SignalGen,
                "📡 Signal Generator & CAL",
            );
            ui.selectable_value(
                &mut self.active_tab,
                ActiveTab::Storage,
                "💾 MicroSD Storage",
            );
            ui.selectable_value(
                &mut self.active_tab,
                ActiveTab::ScreenAndConsole,
                "🖥 Screen Mirror & Console",
            );

            ui.separator();
            ui.label(RichText::new("Unit:").strong());
            for u in DisplayUnit::ALL {
                let selected = self.display_unit == u;
                if ui.selectable_label(selected, u.label()).clicked() && !selected {
                    self.display_unit = u;
                    if !self.devices.is_empty() {
                        self.bridge.send(GuiCommand::SetLevelUnit {
                            device_id: self.selected_device_id.clone(),
                            unit: u,
                        });
                    }
                }
            }

            if self.display_unit.is_linear() {
                ui.checkbox(&mut self.keep_log_plot_for_linear_unit, "Log dB Y-axis")
                    .on_hover_text(
                        "Keep logarithmic dB Y-axis spacing on the graph while displaying all marker & measurement readouts in Vrms/Vpp/Watt",
                    );
            }
        });
    }

    // ========================================================================
    // Tab 1: Spectrum, Waterfall, Multi-Markers (M1..M8) & Automated Measurements
    // ========================================================================

    fn render_spectrum_tab(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        // Left Panel: Acquisition & RF Front-End
        egui::SidePanel::left("spectrum_controls_panel")
            .resizable(true)
            .default_width(265.0)
            .min_width(235.0)
            .show_inside(ui, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    ui.heading("Acquisition");
                    ui.horizontal(|ui| {
                        if !self.stream_active {
                            if ui
                                .button(
                                    RichText::new("▶ Start Live Stream")
                                        .color(Color32::from_rgb(90, 235, 130))
                                        .strong(),
                                )
                                .clicked()
                            {
                                match (
                                    parse_freq_hz(&self.start_freq_input),
                                    parse_freq_hz(&self.stop_freq_input),
                                ) {
                                    (Ok(start_hz), Ok(stop_hz)) => {
                                        self.bridge.send(GuiCommand::StartStream {
                                            device_id: self.selected_device_id.clone(),
                                            start_hz,
                                            stop_hz,
                                            points: self.sweep_points,
                                            interval_ms: self.stream_interval_ms,
                                        });
                                    }
                                    _ => self.set_error("Invalid Start or Stop frequency"),
                                }
                            }
                        } else if ui
                            .button(
                                RichText::new("⏹ Stop Stream")
                                    .color(Color32::from_rgb(250, 120, 100))
                                    .strong(),
                            )
                            .clicked()
                        {
                            self.bridge.send(GuiCommand::StopStream {
                                device_id: self.selected_device_id.clone(),
                            });
                        }

                        if ui.button("Single Scan").clicked() {
                            match (
                                parse_freq_hz(&self.start_freq_input),
                                parse_freq_hz(&self.stop_freq_input),
                            ) {
                                (Ok(start_hz), Ok(stop_hz)) => {
                                    self.bridge.send(GuiCommand::SingleScan {
                                        device_id: self.selected_device_id.clone(),
                                        start_hz,
                                        stop_hz,
                                        points: self.sweep_points,
                                    });
                                }
                                _ => self.set_error("Invalid Start or Stop frequency"),
                            }
                        }
                    });

                    ui.horizontal(|ui| {
                        ui.label("Interval (ms):");
                        ui.add(egui::DragValue::new(&mut self.stream_interval_ms).range(0..=5000));
                    });

                    if ui
                        .checkbox(
                            &mut self.remote_fast_ui_off,
                            "Fast Remote Mode (Device LCD Off)",
                        )
                        .changed()
                    {
                        self.bridge.send(GuiCommand::SetRemoteUi {
                            device_id: self.selected_device_id.clone(),
                            ui_enabled: !self.remote_fast_ui_off,
                            banner: "RF Workbench Live".into(),
                        });
                    }

                    ui.separator();
                    ui.heading("Sweep Span");
                    egui::Grid::new("sweep_freq_grid")
                        .num_columns(2)
                        .spacing([8.0, 6.0])
                        .show(ui, |ui| {
                            ui.label("Start:");
                            ui.text_edit_singleline(&mut self.start_freq_input);
                            ui.end_row();

                            ui.label("Stop:");
                            ui.text_edit_singleline(&mut self.stop_freq_input);
                            ui.end_row();

                            ui.label("Points:");
                            ui.horizontal(|ui| {
                                ui.add(
                                    egui::DragValue::new(&mut self.sweep_points).range(51..=2000),
                                );
                                if ui.small_button("290").clicked() {
                                    self.sweep_points = 290;
                                }
                                if ui.small_button("450").clicked() {
                                    self.sweep_points = 450;
                                }
                                if ui.small_button("900").clicked() {
                                    self.sweep_points = 900;
                                }
                            });
                            ui.end_row();
                        });

                    if ui.button("Apply Sweep Range").clicked() {
                        self.apply_current_sweep_inputs();
                    }

                    ui.add_space(6.0);
                    ui.label(RichText::new("Amateur Radio Band Presets:").strong());
                    egui::Grid::new("ham_presets_grid")
                        .num_columns(4)
                        .spacing([4.0, 4.0])
                        .show(ui, |ui| {
                            for (idx, &(label, start_hz, stop_hz)) in
                                HAM_BAND_PRESETS.iter().enumerate()
                            {
                                if ui.small_button(label).clicked() {
                                    self.start_freq_input = format_freq_compact(start_hz);
                                    self.stop_freq_input = format_freq_compact(stop_hz);
                                    self.apply_current_sweep_inputs();
                                }
                                if (idx + 1) % 4 == 0 {
                                    ui.end_row();
                                }
                            }
                        });

                    ui.separator();
                    ui.heading("RF Front-End");

                    // External Attenuator / Amplifier Compensation (`EXT GAIN`)
                    ui.label(
                        RichText::new(format!(
                            "EXT GAIN (Active: {:+.1} dB):",
                            self.ext_gain_db
                        ))
                        .strong(),
                    );
                    ui.horizontal(|ui| {
                        ui.add(
                            egui::DragValue::new(&mut self.ext_gain_draft_db)
                                .range(-100.0..=100.0)
                                .speed(0.5)
                                .fixed_decimals(1)
                                .suffix(" dB"),
                        )
                        .on_hover_text(
                            "Negative = external attenuator/coupler/loss (e.g. -30 dB); Positive = external LNA/preamp (e.g. +20 dB)",
                        );
                        if ui.button("Apply").clicked() {
                            let val = self.ext_gain_draft_db;
                            self.request_set_ext_gain(val);
                        }
                        if self.ext_gain_db.abs() > 0.05 && ui.small_button("Reset").clicked() {
                            self.request_set_ext_gain(0.0);
                        }
                    });
                    egui::Grid::new("ext_gain_presets_grid")
                        .num_columns(5)
                        .spacing([3.0, 3.0])
                        .show(ui, |ui| {
                            for (idx, &preset_db) in
                                [-50.0_f32, -40.0, -30.0, -20.0, -10.0, -6.0, 0.0, 10.0, 20.0, 30.0]
                                    .iter()
                                    .enumerate()
                            {
                                let lbl = if preset_db == 0.0 {
                                    "0dB".to_string()
                                } else {
                                    format!("{preset_db:+.0}")
                                };
                                let is_cur = (self.ext_gain_db - preset_db).abs() < 0.05;
                                if ui.selectable_label(is_cur, lbl).clicked() {
                                    self.request_set_ext_gain(preset_db);
                                }
                                if (idx + 1) % 5 == 0 {
                                    ui.end_row();
                                }
                            }
                        });
                    ui.add_space(4.0);

                    if ui
                        .checkbox(&mut self.lna_enabled, "20 dB Built-in LNA (Ultra)")
                        .changed()
                    {
                        if self.lna_enabled {
                            self.atten_auto = true;
                            self.atten_db = 0;
                        }
                        self.bridge.send(GuiCommand::SetLna {
                            device_id: self.selected_device_id.clone(),
                            enabled: self.lna_enabled,
                        });
                    }

                    ui.horizontal(|ui| {
                        if ui.checkbox(&mut self.atten_auto, "Auto Atten").changed() {
                            self.bridge.send(GuiCommand::SetAttenuation {
                                device_id: self.selected_device_id.clone(),
                                auto_mode: self.atten_auto,
                                db: self.atten_db,
                            });
                        }
                        if !self.atten_auto
                            && ui
                                .add(egui::Slider::new(&mut self.atten_db, 0..=31).suffix(" dB"))
                                .changed()
                        {
                            self.lna_enabled = false;
                            self.bridge.send(GuiCommand::SetAttenuation {
                                device_id: self.selected_device_id.clone(),
                                auto_mode: false,
                                db: self.atten_db,
                            });
                        }
                    });

                    ui.horizontal(|ui| {
                        ui.label("RBW:");
                        let prev_rbw = self.rbw_choice.clone();
                        egui::ComboBox::from_id_salt("rbw_combo")
                            .selected_text(if self.rbw_choice == "auto" {
                                "Auto".to_string()
                            } else {
                                format!("{} kHz", self.rbw_choice)
                            })
                            .show_ui(ui, |ui| {
                                for opt in
                                    ["auto", "0.2", "1", "3", "10", "30", "100", "300", "600", "850"]
                                {
                                    let lbl = if opt == "auto" {
                                        "Auto".to_string()
                                    } else {
                                        format!("{opt} kHz")
                                    };
                                    ui.selectable_value(
                                        &mut self.rbw_choice,
                                        opt.to_string(),
                                        lbl,
                                    );
                                }
                            });
                        if self.rbw_choice != prev_rbw {
                            let auto_mode = self.rbw_choice == "auto";
                            let rbw_khz = self.rbw_choice.parse::<f32>().unwrap_or(0.0);
                            self.bridge.send(GuiCommand::SetRbw {
                                device_id: self.selected_device_id.clone(),
                                auto_mode,
                                rbw_khz,
                            });
                        }
                    });

                    ui.separator();
                    ui.heading("Traces & Export");
                    ui.checkbox(&mut self.show_max_hold, "Max Hold Trace");
                    ui.checkbox(&mut self.show_min_hold, "Min Hold Trace");
                    ui.horizontal(|ui| {
                        ui.checkbox(&mut self.show_ema, "EMA Average");
                        if self.show_ema {
                            ui.add(egui::Slider::new(&mut self.ema_alpha, 0.05..=0.8).text("α"));
                        }
                    });

                    ui.horizontal(|ui| {
                        if ui.button("Clear Holds").clicked() {
                            self.reset_trace_holds();
                        }
                        if ui.button("Clear Waterfall").clicked() {
                            self.waterfall.clear();
                        }
                    });

                    ui.add_space(4.0);
                    ui.horizontal(|ui| {
                        ui.label("CSV dir:");
                        ui.text_edit_singleline(&mut self.csv_export_dir);
                    });
                    if ui
                        .add_enabled(
                            !self.live_levels.is_empty(),
                            egui::Button::new(format!(
                                "💾 Export CSV ({})",
                                self.display_unit.label()
                            )),
                        )
                        .clicked()
                    {
                        self.export_live_trace_csv();
                    }
                });
            });

        // Evaluate markers M1..M8 against current traces so both the Right Panel and Central Plot share them!
        let rbw_hz = self.effective_rbw_hz();
        let evaluated_markers = {
            let ts = TraceSet {
                start_hz: self.live_start_hz,
                stop_hz: self.live_stop_hz,
                live: &self.live_levels,
                max_hold: &self.max_hold_levels,
                min_hold: &self.min_hold_levels,
                ema: &self.ema_levels,
                rbw_hz,
            };
            evaluate_markers(&self.markers, &ts)
        };

        // Right Dockable Panel: Multiple Markers (M1..M8) & Automated Measurements
        if self.show_analysis_panel {
            egui::SidePanel::right("markers_and_measurements_panel")
                .resizable(true)
                .default_width(370.0)
                .min_width(310.0)
                .show_inside(ui, |ui| {
                    self.render_analysis_sidebar(ui, &evaluated_markers, rbw_hz);
                });
        }

        // Central Panel: HUD + Spectrum Plot (with Marker & Measurement Overlays) + Waterfall
        egui::CentralPanel::default().show_inside(ui, |ui| {
            let n = self.live_levels.len();
            let active_unit = if self.live_is_raw {
                DisplayUnit::Raw
            } else {
                self.display_unit
            };

            let mut peak_idx = 0usize;
            let mut peak_dbm = f32::NEG_INFINITY;
            let mut floor_dbm = f32::INFINITY;
            for (i, &v) in self.live_levels.iter().enumerate() {
                if v > peak_dbm {
                    peak_dbm = v;
                    peak_idx = i;
                }
                if v < floor_dbm {
                    floor_dbm = v;
                }
            }

            let freq_mhz_at = |i: usize| -> f64 {
                if n <= 1 {
                    (self.live_start_hz as f64) / 1e6
                } else {
                    let frac = (i as f64) / ((n - 1) as f64);
                    ((self.live_start_hz as f64)
                        + ((self.live_stop_hz - self.live_start_hz) as f64) * frac)
                        / 1e6
                }
            };

            // HUD Readout Strip
            ui.horizontal_wrapped(|ui| {
                if n > 0 {
                    let peak_mhz = freq_mhz_at(peak_idx);
                    ui.label(
                        RichText::new(format!(
                            "Peak: {} @ {peak_mhz:.6} MHz",
                            active_unit.format_dbm(peak_dbm as f64)
                        ))
                        .color(Color32::from_rgb(255, 215, 70))
                        .monospace()
                        .strong(),
                    );
                    ui.separator();
                    ui.label(
                        RichText::new(format!(
                            "Min: {}",
                            active_unit.format_dbm(floor_dbm as f64)
                        ))
                        .color(Color32::from_rgb(135, 195, 240))
                        .monospace(),
                    );
                    ui.separator();
                    ui.label(
                        RichText::new(format!(
                            "Span: {:.3}..{:.3} MHz ({n} pts) | #{}",
                            (self.live_start_hz as f64) / 1e6,
                            (self.live_stop_hz as f64) / 1e6,
                            self.live_seq
                        ))
                        .monospace(),
                    );

                    // Physical SMA Port Input Power check (`peak_dbm + ext_gain_db`; TinySA damage limit is +10 dBm)
                    let port_in_dbm = peak_dbm + self.ext_gain_db;
                    if self.ext_gain_db.abs() > 0.05 || port_in_dbm > 0.0 {
                        ui.separator();
                        let (port_txt, port_col) = if port_in_dbm >= 6.0 {
                            (
                                format!("⚠ SMA Port In: {port_in_dbm:+.1} dBm (MAX +10 dBm!)"),
                                Color32::from_rgb(255, 85, 85),
                            )
                        } else if port_in_dbm >= 0.0 {
                            (
                                format!("SMA Port In: {port_in_dbm:+.1} dBm (High)"),
                                Color32::from_rgb(255, 195, 70),
                            )
                        } else {
                            (
                                format!("SMA Port In: {port_in_dbm:+.1} dBm"),
                                Color32::from_rgb(150, 215, 165),
                            )
                        };
                        ui.label(RichText::new(port_txt).color(port_col).monospace());
                    }
                } else {
                    ui.label(
                        RichText::new(
                            "No sweep trace yet — click '▶ Start Live Stream' or 'Single Scan'",
                        )
                        .italics(),
                    );
                }

                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.toggle_value(&mut self.show_analysis_panel, "📌 Markers & Measure");
                });
            });

            // Compact live marker summary pills right above the plot when markers are active
            if !evaluated_markers.is_empty() && n > 0 {
                ui.horizontal_wrapped(|ui| {
                    for em in &evaluated_markers {
                        let col = MARKER_COLORS[(em.id - 1) % MAX_MARKERS];
                        let txt = if let Some((ref_id, df, dl)) = em.delta {
                            format!(
                                "M{}ΔM{}: {:+.3} MHz ({:+.2} dBc)",
                                em.id,
                                ref_id,
                                (df as f64) / 1e6,
                                dl
                            )
                        } else if let Some(nd) = em.noise_dbm_per_hz {
                            format!(
                                "M{}: {:.4}M | {nd:.1} dBm/Hz",
                                em.id,
                                (em.frequency_hz as f64) / 1e6
                            )
                        } else {
                            format!(
                                "M{}: {:.4}M | {}",
                                em.id,
                                (em.frequency_hz as f64) / 1e6,
                                active_unit.format_dbm(em.level_dbm)
                            )
                        };
                        ui.label(RichText::new(txt).color(col).monospace().small());
                        ui.separator();
                    }
                });
            }

            ui.add_space(2.0);

            // Determine Y-axis unit mapping for the spectrum plot
            let plot_unit = if active_unit.is_linear() && self.keep_log_plot_for_linear_unit {
                DisplayUnit::Dbm
            } else {
                active_unit
            };
            let ref_peak = if n > 0 && peak_dbm.is_finite() {
                peak_dbm as f64
            } else {
                -30.0
            };
            let (y_mult, y_axis_label) = plot_unit.plot_axis_scaling(ref_peak);
            let map_y = |dbm: f64| -> f64 { plot_unit.convert_from_dbm(dbm) * y_mult };

            let avail = ui.available_size();
            let plot_height = (avail.y * 0.56).max(180.0);

            let mut plot = Plot::new("rfwb_spectrum_plot")
                .height(plot_height)
                .legend(Legend::default())
                .x_axis_label("Frequency (MHz)")
                .y_axis_label(y_axis_label);

            if !plot_unit.is_linear() {
                // Shift default logarithmic view window by `-ext_gain_db` so external attenuators
                // (e.g. -40 dB -> -85..+30 dBm) and preamps (+20 dB -> -145..-30 dBm) fit naturally.
                let base_lo = -125.0 - (self.ext_gain_db as f64);
                let mut base_hi = -10.0 - (self.ext_gain_db as f64);
                if n > 0 && peak_dbm.is_finite() {
                    base_hi = base_hi.max((peak_dbm as f64) + 5.0);
                }
                plot = plot.include_y(map_y(base_lo)).include_y(map_y(base_hi));
            } else {
                plot = plot.include_y(0.0);
            }

            let mut clicked_freq_mhz: Option<f64> = None;

            plot.show(ui, |plot_ui| {
                // Interactive marker placement: Double-click anywhere on plot (or single click when armed)
                let resp = plot_ui.response();
                let place_trigger = resp.double_clicked()
                    || (self.click_plot_moves_marker && resp.clicked());
                if place_trigger {
                    if let Some(coord) = plot_ui.pointer_coordinate() {
                        clicked_freq_mhz = Some(coord.x);
                    }
                }

                if n > 0 {
                    if self.show_min_hold && self.min_hold_levels.len() == n {
                        let pts: PlotPoints = (0..n)
                            .map(|i| [freq_mhz_at(i), map_y(self.min_hold_levels[i] as f64)])
                            .collect();
                        plot_ui.line(
                            Line::new(pts)
                                .name("Min Hold")
                                .color(Color32::from_rgb(70, 150, 200))
                                .width(1.1),
                        );
                    }

                    if self.show_max_hold && self.max_hold_levels.len() == n {
                        let pts: PlotPoints = (0..n)
                            .map(|i| [freq_mhz_at(i), map_y(self.max_hold_levels[i] as f64)])
                            .collect();
                        plot_ui.line(
                            Line::new(pts)
                                .name("Max Hold")
                                .color(Color32::from_rgb(245, 165, 45))
                                .width(1.3),
                        );
                    }

                    let live_pts: PlotPoints = (0..n)
                        .map(|i| [freq_mhz_at(i), map_y(self.live_levels[i] as f64)])
                        .collect();
                    plot_ui.line(
                        Line::new(live_pts)
                            .name("Live")
                            .color(Color32::from_rgb(80, 240, 120))
                            .width(1.7),
                    );

                    if self.show_ema && self.ema_levels.len() == n {
                        let pts: PlotPoints = (0..n)
                            .map(|i| [freq_mhz_at(i), map_y(self.ema_levels[i] as f64)])
                            .collect();
                        plot_ui.line(
                            Line::new(pts)
                                .name("EMA Avg")
                                .color(Color32::from_rgb(215, 115, 255))
                                .width(1.5),
                        );
                    }

                    // Render M1..M8 Marker Pins, Hairlines & Callouts
                    for em in &evaluated_markers {
                        let col = MARKER_COLORS[(em.id - 1) % MAX_MARKERS];
                        let x_mhz = (em.frequency_hz as f64) / 1e6;
                        let y_val = map_y(em.level_dbm);

                        if self.show_marker_vlines {
                            plot_ui.vline(
                                VLine::new(x_mhz)
                                    .color(col.gamma_multiply(0.45))
                                    .style(LineStyle::dashed_loose()),
                            );
                        }

                        plot_ui.points(
                            Points::new(vec![[x_mhz, y_val]])
                                .name(format!("M{}", em.id))
                                .shape(MarkerShape::Diamond)
                                .radius(6.0)
                                .color(col),
                        );

                        let tag = if let Some((ref_id, _df, dl)) = em.delta {
                            format!("M{} (ΔM{} {:+.1}dB)", em.id, ref_id, dl)
                        } else {
                            format!("M{}", em.id)
                        };
                        plot_ui.text(
                            Text::new(PlotPoint::new(x_mhz, y_val), RichText::new(tag).strong())
                                .color(col)
                                .anchor(Align2::CENTER_BOTTOM),
                        );
                    }

                    // Render Automated Measurement Overlays
                    self.render_measurement_plot_overlays(plot_ui, &map_y, rbw_hz);
                }
            });

            if let Some(mhz) = clicked_freq_mhz {
                if mhz > 0.0 {
                    let hz = (mhz * 1e6).round() as u64;
                    let idx = self.active_marker_idx.min(MAX_MARKERS - 1);
                    self.markers[idx].enabled = true;
                    self.markers[idx].mode = MarkerMode::Normal;
                    self.markers[idx].target_freq_hz = hz;
                    self.marker_freq_inputs[idx] = format_freq_compact(hz);
                    self.set_notice(format!(
                        "Placed M{} at {}",
                        idx + 1,
                        format_freq_hz(hz)
                    ));
                }
            }

            ui.add_space(4.0);

            // Waterfall Spectrogram Controls + Canvas
            ui.horizontal(|ui| {
                ui.label(RichText::new("Waterfall Range:").strong());
                let mut changed = false;
                changed |= ui
                    .add(
                        egui::Slider::new(&mut self.waterfall.min_dbm, -165.0..=85.0)
                            .text("Floor dBm"),
                    )
                    .changed();
                changed |= ui
                    .add(
                        egui::Slider::new(&mut self.waterfall.max_dbm, -140.0..=105.0)
                            .text("Ceil dBm"),
                    )
                    .changed();
                if n > 0
                    && floor_dbm.is_finite()
                    && peak_dbm.is_finite()
                    && ui
                        .small_button("Auto-Fit")
                        .on_hover_text("Fit waterfall color floor/ceiling to current sweep dynamic range")
                        .clicked()
                {
                    self.waterfall.min_dbm = (floor_dbm - 2.0).clamp(-165.0, 95.0);
                    self.waterfall.max_dbm =
                        (peak_dbm + 6.0).max(self.waterfall.min_dbm + 15.0).clamp(-140.0, 105.0);
                    changed = true;
                }
                if self.waterfall.max_dbm <= self.waterfall.min_dbm + 5.0 {
                    self.waterfall.max_dbm = self.waterfall.min_dbm + 5.0;
                    changed = true;
                }
                if changed {
                    self.waterfall.mark_dirty();
                    ctx.request_repaint();
                }
            });

            let wf_avail = ui.available_size();
            if let Some(tex) = &self.waterfall_tex {
                let desired = egui::vec2(wf_avail.x.max(100.0), wf_avail.y.max(80.0));
                ui.image((tex.id(), desired));
            } else {
                egui::Frame::new()
                    .fill(Color32::from_rgb(10, 14, 26))
                    .show(ui, |ui| {
                        ui.allocate_space(egui::vec2(
                            wf_avail.x.max(100.0),
                            wf_avail.y.max(80.0),
                        ));
                    });
            }
        });
    }

    fn render_analysis_sidebar(
        &mut self,
        ui: &mut egui::Ui,
        evaluated_markers: &[EvaluatedMarker],
        rbw_hz: f64,
    ) {
        let active_unit = if self.live_is_raw {
            DisplayUnit::Raw
        } else {
            self.display_unit
        };

        egui::ScrollArea::vertical().show(ui, |ui| {
            // ================================================================
            // 1. Multiple Markers (M1 .. M8)
            // ================================================================
            ui.heading("Markers (M1 – M8)");
            ui.horizontal_wrapped(|ui| {
                if ui
                    .small_button("🔍 Top 4 Peaks")
                    .on_hover_text("Place M1..M4 on the 4 strongest distinct peaks")
                    .clicked()
                {
                    self.auto_place_markers_on_peaks(4);
                }
                if ui
                    .small_button("🔍 Top 8 Peaks")
                    .on_hover_text("Place M1..M8 on the 8 strongest distinct peaks")
                    .clicked()
                {
                    self.auto_place_markers_on_peaks(8);
                }
                if ui.small_button("All Off").clicked() {
                    for m in &mut self.markers {
                        m.enabled = false;
                    }
                }
                if ui
                    .small_button("📤 Push to LCD")
                    .on_hover_text("Sync enabled markers M1..M8 to the physical TinySA screen")
                    .clicked()
                {
                    self.bridge.send(GuiCommand::SyncMarkersToDevice {
                        device_id: self.selected_device_id.clone(),
                        markers: self.markers.to_vec(),
                    });
                }
            });

            ui.horizontal(|ui| {
                ui.checkbox(&mut self.click_plot_moves_marker, "Click Plot Places Active M#")
                    .on_hover_text("Tip: Double-clicking on the plot always moves the selected active marker M#");
                ui.checkbox(&mut self.show_marker_vlines, "Guide Lines");
            });

            ui.add_space(4.0);
            egui::Grid::new("markers_config_grid")
                .striped(true)
                .num_columns(6)
                .spacing([4.0, 4.0])
                .show(ui, |ui| {
                    ui.strong("Act");
                    ui.strong("On");
                    ui.strong("Mode");
                    ui.strong("Trace");
                    ui.strong("Freq / Target");
                    ui.strong("Δ / Hz");
                    ui.end_row();

                    for i in 0..MAX_MARKERS {
                        let col = MARKER_COLORS[i];
                        ui.radio_value(&mut self.active_marker_idx, i, "");
                        ui.checkbox(
                            &mut self.markers[i].enabled,
                            RichText::new(format!("M{}", i + 1)).color(col).strong(),
                        );

                        egui::ComboBox::from_id_salt(format!("m_mode_{i}"))
                            .selected_text(match self.markers[i].mode {
                                MarkerMode::Normal => "Freq",
                                MarkerMode::PeakTrack => "Peak",
                                MarkerMode::MinTrack => "Min",
                            })
                            .width(52.0)
                            .show_ui(ui, |ui| {
                                ui.selectable_value(
                                    &mut self.markers[i].mode,
                                    MarkerMode::Normal,
                                    "Freq (Fixed)",
                                );
                                ui.selectable_value(
                                    &mut self.markers[i].mode,
                                    MarkerMode::PeakTrack,
                                    "Peak Track",
                                );
                                ui.selectable_value(
                                    &mut self.markers[i].mode,
                                    MarkerMode::MinTrack,
                                    "Min Track",
                                );
                            });

                        egui::ComboBox::from_id_salt(format!("m_trc_{i}"))
                            .selected_text(match self.markers[i].trace {
                                MarkerTraceSource::Live => "Live",
                                MarkerTraceSource::MaxHold => "MaxH",
                                MarkerTraceSource::MinHold => "MinH",
                                MarkerTraceSource::Ema => "EMA",
                            })
                            .width(52.0)
                            .show_ui(ui, |ui| {
                                ui.selectable_value(
                                    &mut self.markers[i].trace,
                                    MarkerTraceSource::Live,
                                    "Live",
                                );
                                ui.selectable_value(
                                    &mut self.markers[i].trace,
                                    MarkerTraceSource::MaxHold,
                                    "Max Hold",
                                );
                                ui.selectable_value(
                                    &mut self.markers[i].trace,
                                    MarkerTraceSource::MinHold,
                                    "Min Hold",
                                );
                                ui.selectable_value(
                                    &mut self.markers[i].trace,
                                    MarkerTraceSource::Ema,
                                    "EMA Avg",
                                );
                            });

                        if self.markers[i].mode == MarkerMode::Normal {
                            let resp = ui.add(
                                egui::TextEdit::singleline(&mut self.marker_freq_inputs[i])
                                    .desired_width(68.0),
                            );
                            if resp.changed() {
                                if let Ok(hz) = parse_freq_hz(&self.marker_freq_inputs[i]) {
                                    self.markers[i].target_freq_hz = hz;
                                    self.markers[i].enabled = true;
                                }
                            }
                        } else {
                            let tracked = evaluated_markers
                                .iter()
                                .find(|em| em.id == i + 1)
                                .map(|em| format_freq_compact(em.frequency_hz))
                                .unwrap_or_else(|| "—".into());
                            ui.monospace(tracked);
                        }

                        ui.horizontal(|ui| {
                            let delta_lbl = match self.markers[i].delta_ref_id {
                                None => "Δ-".to_string(),
                                Some(r) => format!("ΔM{r}"),
                            };
                            egui::ComboBox::from_id_salt(format!("m_dlt_{i}"))
                                .selected_text(delta_lbl)
                                .width(48.0)
                                .show_ui(ui, |ui| {
                                    ui.selectable_value(
                                        &mut self.markers[i].delta_ref_id,
                                        None,
                                        "Off",
                                    );
                                    for r in 1..=MAX_MARKERS {
                                        if r != i + 1 {
                                            ui.selectable_value(
                                                &mut self.markers[i].delta_ref_id,
                                                Some(r),
                                                format!("Δ M{r}"),
                                            );
                                        }
                                    }
                                });
                            ui.checkbox(&mut self.markers[i].noise_marker, "/Hz")
                                .on_hover_text("1 Hz normalized noise density (dBm/Hz)");
                        });
                        ui.end_row();
                    }
                });

            // Marker Live Readout Table in the selected DisplayUnit
            if !evaluated_markers.is_empty() {
                ui.add_space(6.0);
                ui.label(
                    RichText::new(format!("Marker Readouts ({}):", active_unit.label())).strong(),
                );
                egui::Grid::new("markers_readout_table")
                    .striped(true)
                    .num_columns(4)
                    .spacing([8.0, 4.0])
                    .show(ui, |ui| {
                        ui.strong("M#");
                        ui.strong("Frequency");
                        ui.strong(format!("Level ({})", active_unit.label()));
                        ui.strong("Delta / Noise");
                        ui.end_row();

                        for em in evaluated_markers {
                            let col = MARKER_COLORS[(em.id - 1) % MAX_MARKERS];
                            ui.label(RichText::new(format!("M{}", em.id)).color(col).strong());
                            ui.monospace(format!("{:.6} MHz", (em.frequency_hz as f64) / 1e6));
                            ui.monospace(active_unit.format_dbm(em.level_dbm));

                            let extra = match (em.delta, em.noise_dbm_per_hz) {
                                (Some((r, df, dl)), _) => {
                                    format!(
                                        "ΔM{r}: {:+.3}M, {:+.2} dBc",
                                        (df as f64) / 1e6,
                                        dl
                                    )
                                }
                                (None, Some(nd)) => format!("{nd:.2} dBm/Hz"),
                                (None, None) => "—".into(),
                            };
                            ui.monospace(extra);
                            ui.end_row();
                        }
                    });
            }

            ui.separator();

            // ================================================================
            // 2. Automated RF Measurements Suite
            // ================================================================
            ui.heading("Automated Measurements");
            ui.horizontal(|ui| {
                ui.label("Mode:");
                egui::ComboBox::from_id_salt("auto_measure_combo")
                    .selected_text(self.measure_mode.label())
                    .width(215.0)
                    .show_ui(ui, |ui| {
                        for m in AutoMeasureMode::ALL {
                            ui.selectable_value(&mut self.measure_mode, m, m.label());
                        }
                    });
            });

            if self.measure_mode != AutoMeasureMode::Off {
                ui.add_space(4.0);
                self.render_automated_measurement_card(ui, active_unit, rbw_hz);
            }
        });
    }

    fn auto_place_markers_on_peaks(&mut self, count: usize) {
        if self.live_levels.is_empty() {
            self.set_error("Run a scan or start streaming first before searching peaks");
            return;
        }
        let sep = (self.live_levels.len() / 50).max(3);
        let peaks = find_top_peaks(
            self.live_start_hz,
            self.live_stop_hz,
            &self.live_levels,
            count.min(MAX_MARKERS),
            sep,
            4.0,
        );
        for i in 0..MAX_MARKERS {
            if let Some(p) = peaks.get(i) {
                self.markers[i].enabled = true;
                self.markers[i].mode = MarkerMode::Normal;
                self.markers[i].target_freq_hz = p.frequency_hz;
                self.marker_freq_inputs[i] = format_freq_compact(p.frequency_hz);
                // Automatically set M2..Mn as delta relative to M1 for instant spur/harmonic dBc checks!
                self.markers[i].delta_ref_id = if i == 0 { None } else { Some(1) };
            } else {
                self.markers[i].enabled = false;
            }
        }
        self.set_notice(format!(
            "Placed {} marker(s) on top spectral peaks (M2+ referenced to M1 in dBc)",
            peaks.len()
        ));
    }

    fn render_automated_measurement_card(
        &mut self,
        ui: &mut egui::Ui,
        unit: DisplayUnit,
        rbw_hz: f64,
    ) {
        match self.measure_mode {
            AutoMeasureMode::Off => {}

            AutoMeasureMode::HarmonicsThd => {
                ui.horizontal(|ui| {
                    ui.label("Fund. hint:");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.meas_harm_f0_input)
                            .desired_width(80.0)
                            .hint_text("auto peak"),
                    );
                    ui.label("Max H#:");
                    ui.add(egui::DragValue::new(&mut self.meas_harm_max_order).range(2..=10));
                });

                let hint = parse_freq_hz(&self.meas_harm_f0_input).ok();
                if let Some(rep) = measure_harmonics_thd(
                    self.live_start_hz,
                    self.live_stop_hz,
                    &self.live_levels,
                    hint,
                    self.meas_harm_max_order,
                ) {
                    egui::Frame::group(ui.style()).show(ui, |ui| {
                        ui.label(
                            RichText::new(format!(
                                "THD: {:.3}%   |   Worst Harm: {}",
                                rep.thd_percent,
                                rep.worst_harmonic_dbc
                                    .map(|d| format!("{d:+.2} dBc"))
                                    .unwrap_or_else(|| "out of span".into())
                            ))
                            .color(Color32::from_rgb(255, 210, 80))
                            .strong(),
                        );
                        egui::Grid::new("harm_table")
                            .striped(true)
                            .num_columns(4)
                            .spacing([8.0, 3.0])
                            .show(ui, |ui| {
                                ui.strong("Ord");
                                ui.strong("Frequency");
                                ui.strong(unit.label());
                                ui.strong("Rel");
                                ui.end_row();
                                for h in &rep.harmonics {
                                    ui.monospace(format!("H{}", h.order));
                                    ui.monospace(format_freq_hz(h.frequency_hz));
                                    ui.monospace(unit.format_dbm(h.level_dbm));
                                    ui.monospace(if h.order == 1 {
                                        "0.00 dB (Ref)".into()
                                    } else {
                                        format!("{:+.2} dBc", h.dbc)
                                    });
                                    ui.end_row();
                                }
                            });
                    });
                } else {
                    ui.label("Acquire a sweep spanning fundamental and harmonics (2×f0, 3×f0...).");
                }
            }

            AutoMeasureMode::ChannelPower => {
                ui.horizontal(|ui| {
                    ui.label("Center:");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.meas_ch_center_input)
                            .desired_width(75.0)
                            .hint_text("auto mid"),
                    );
                    ui.label("Ch Width:");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.meas_ch_width_input)
                            .desired_width(75.0)
                            .hint_text("span / 3"),
                    );
                });

                let c_hint = parse_freq_hz(&self.meas_ch_center_input).ok();
                let w_hint = parse_freq_hz(&self.meas_ch_width_input).ok();
                if let Some(rep) = measure_channel_power(
                    self.live_start_hz,
                    self.live_stop_hz,
                    &self.live_levels,
                    c_hint,
                    w_hint,
                    rbw_hz,
                ) {
                    egui::Frame::group(ui.style()).show(ui, |ui| {
                        ui.monospace(format!(
                            "Center : {}\nWidth  : {}\nMain   : {} ({:.1}%)\nLow Adj: {} (ACPR {:+.2} dBc)\nUp  Adj: {} (ACPR {:+.2} dBc)",
                            format_freq_hz(rep.center_hz),
                            format_freq_hz(rep.channel_width_hz),
                            unit.format_dbm(rep.main_power_dbm),
                            rep.main_share_percent,
                            unit.format_dbm(rep.lower_adj_dbm),
                            rep.lower_acpr_dbc,
                            unit.format_dbm(rep.upper_adj_dbm),
                            rep.upper_acpr_dbc,
                        ));
                    });
                }
            }

            AutoMeasureMode::OccupiedBw => {
                ui.horizontal(|ui| {
                    ui.label("Power %:");
                    ui.add(
                        egui::Slider::new(&mut self.meas_obw_percent, 80.0..=99.9).suffix(" %"),
                    );
                    if ui.small_button("99%").clicked() {
                        self.meas_obw_percent = 99.0;
                    }
                });

                if let Some(rep) = measure_occupied_bw(
                    self.live_start_hz,
                    self.live_stop_hz,
                    &self.live_levels,
                    self.meas_obw_percent,
                    rbw_hz,
                ) {
                    egui::Frame::group(ui.style()).show(ui, |ui| {
                        ui.label(
                            RichText::new(format!("OBW: {}", format_freq_hz(rep.obw_hz)))
                                .color(Color32::from_rgb(100, 235, 255))
                                .strong(),
                        );
                        ui.monospace(format!(
                            "Center     : {}\nLower Edge : {}\nUpper Edge : {}\nTotal Power: {}",
                            format_freq_hz(rep.center_hz),
                            format_freq_hz(rep.low_hz),
                            format_freq_hz(rep.high_hz),
                            unit.format_dbm(rep.total_power_dbm),
                        ));
                    });
                }
            }

            AutoMeasureMode::NdbBandwidth => {
                ui.horizontal(|ui| {
                    ui.label("Drop:");
                    ui.add(
                        egui::DragValue::new(&mut self.meas_bw_drop_db)
                            .range(1.0..=80.0)
                            .speed(0.5)
                            .suffix(" dB"),
                    );
                    for &d in &[3.0, 6.0, 20.0, 26.0] {
                        if ui.small_button(format!("-{d:.0}dB")).clicked() {
                            self.meas_bw_drop_db = d;
                        }
                    }
                });

                if let Some(rep) = measure_ndb_bandwidth(
                    self.live_start_hz,
                    self.live_stop_hz,
                    &self.live_levels,
                    self.meas_bw_drop_db,
                ) {
                    egui::Frame::group(ui.style()).show(ui, |ui| {
                        ui.label(
                            RichText::new(format!(
                                "-{:.1} dB Width: {}   (Q = {:.1})",
                                rep.drop_db,
                                format_freq_hz(rep.bandwidth_hz),
                                rep.q_factor
                            ))
                            .color(Color32::from_rgb(130, 245, 160))
                            .strong(),
                        );
                        ui.monospace(format!(
                            "Peak   : {} @ {}\nCenter : {}\nEdges  : {} .. {}",
                            unit.format_dbm(rep.peak_dbm),
                            format_freq_hz(rep.peak_freq_hz),
                            format_freq_hz(rep.center_hz),
                            format_freq_hz(rep.low_hz),
                            format_freq_hz(rep.high_hz),
                        ));
                    });
                }
            }

            AutoMeasureMode::Snr => {
                if let Some(rep) = measure_snr(
                    self.live_start_hz,
                    self.live_stop_hz,
                    &self.live_levels,
                    rbw_hz,
                ) {
                    egui::Frame::group(ui.style()).show(ui, |ui| {
                        ui.label(
                            RichText::new(format!("SNR: {:.2} dB", rep.snr_db))
                                .color(Color32::from_rgb(95, 240, 145))
                                .strong(),
                        );
                        ui.monospace(format!(
                            "Carrier Peak : {} @ {}\nNoise Floor  : {}\nNoise Density: {}",
                            unit.format_dbm(rep.peak_dbm),
                            format_freq_hz(rep.peak_freq_hz),
                            unit.format_dbm(rep.noise_floor_dbm),
                            rep.noise_density_dbm_hz
                                .map(|n| format!("{n:.2} dBm/Hz"))
                                .unwrap_or_else(|| "n/a".into()),
                        ));
                    });
                }
            }

            AutoMeasureMode::Oip3 => {
                ui.horizontal(|ui| {
                    ui.label("F1:");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.meas_oip3_f1_input)
                            .desired_width(72.0)
                            .hint_text("auto"),
                    );
                    ui.label("F2:");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.meas_oip3_f2_input)
                            .desired_width(72.0)
                            .hint_text("auto"),
                    );
                });

                let f1 = parse_freq_hz(&self.meas_oip3_f1_input).ok();
                let f2 = parse_freq_hz(&self.meas_oip3_f2_input).ok();
                if let Some(rep) = measure_oip3(
                    self.live_start_hz,
                    self.live_stop_hz,
                    &self.live_levels,
                    f1,
                    f2,
                ) {
                    egui::Frame::group(ui.style()).show(ui, |ui| {
                        ui.label(
                            RichText::new(format!(
                                "OIP3: {:+.2} dBm (L) / {:+.2} dBm (H)",
                                rep.oip3_low_dbm, rep.oip3_high_dbm
                            ))
                            .color(Color32::from_rgb(255, 195, 85))
                            .strong(),
                        );
                        ui.monospace(format!(
                            "Tone 1 : {} @ {}\nTone 2 : {} @ {}\nIM3 Low: {} ({:+.2} dBc)\nIM3 Hi : {} ({:+.2} dBc)",
                            unit.format_dbm(rep.p1_dbm),
                            format_freq_hz(rep.f1_hz),
                            unit.format_dbm(rep.p2_dbm),
                            format_freq_hz(rep.f2_hz),
                            unit.format_dbm(rep.im3_low_dbm),
                            rep.im3_low_dbc,
                            unit.format_dbm(rep.im3_high_dbm),
                            rep.im3_high_dbc,
                        ));
                    });
                } else {
                    ui.label("Needs two carrier tones F1, F2 with 2·F1−F2 and 2·F2−F1 inside span.");
                }
            }

            AutoMeasureMode::AmDepth => {
                ui.horizontal(|ui| {
                    ui.label("Carrier:");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.meas_am_carrier_input)
                            .desired_width(72.0)
                            .hint_text("auto peak"),
                    );
                    ui.label("Tone:");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.meas_am_tone_input)
                            .desired_width(60.0),
                    );
                });

                let c_hz = parse_freq_hz(&self.meas_am_carrier_input).ok();
                let m_hz = parse_freq_hz(&self.meas_am_tone_input).unwrap_or(1000);
                if let Some(rep) = measure_am_depth(
                    self.live_start_hz,
                    self.live_stop_hz,
                    &self.live_levels,
                    c_hz,
                    m_hz,
                ) {
                    egui::Frame::group(ui.style()).show(ui, |ui| {
                        ui.label(
                            RichText::new(format!("AM Modulation Depth: {:.1}%", rep.depth_percent))
                                .color(Color32::from_rgb(255, 200, 95))
                                .strong(),
                        );
                        ui.monospace(format!(
                            "Carrier  : {} @ {}\nLSB / USB: {} / {}\nAvg SB   : {:+.2} dBc",
                            unit.format_dbm(rep.carrier_dbm),
                            format_freq_hz(rep.carrier_hz),
                            unit.format_dbm(rep.lsb_dbm),
                            unit.format_dbm(rep.usb_dbm),
                            rep.avg_sideband_dbc,
                        ));
                    });
                } else {
                    ui.label("Ensure span is narrow enough to resolve carrier ± modulation tone.");
                }
            }

            AutoMeasureMode::PhaseNoise => {
                ui.horizontal_wrapped(|ui| {
                    ui.label("Carrier:");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.meas_pn_carrier_input)
                            .desired_width(70.0)
                            .hint_text("auto peak"),
                    );
                    ui.label("Offset:");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.meas_pn_offset_input)
                            .desired_width(58.0),
                    );
                    for lbl in ["1k", "10k", "100k", "1M"] {
                        if ui.small_button(lbl).clicked() {
                            self.meas_pn_offset_input = lbl.into();
                        }
                    }
                });

                let c_hz = parse_freq_hz(&self.meas_pn_carrier_input).ok();
                let off_hz = parse_freq_hz(&self.meas_pn_offset_input).unwrap_or(10_000) as i64;
                if let Some(rep) = measure_phase_noise(
                    self.live_start_hz,
                    self.live_stop_hz,
                    &self.live_levels,
                    c_hz,
                    off_hz,
                    rbw_hz,
                ) {
                    egui::Frame::group(ui.style()).show(ui, |ui| {
                        ui.label(
                            RichText::new(
                                rep.dbc_per_hz
                                    .map(|pn| format!("Phase Noise: {pn:.2} dBc/Hz"))
                                    .unwrap_or_else(|| format!("Offset Level: {:+.2} dBc", rep.dbc)),
                            )
                            .color(Color32::from_rgb(165, 215, 255))
                            .strong(),
                        );
                        ui.monospace(format!(
                            "Carrier : {} @ {}\n@ +{} : {} ({:+.2} dBc)\nEst RBW : {:.2} kHz",
                            unit.format_dbm(rep.carrier_dbm),
                            format_freq_hz(rep.carrier_hz),
                            format_freq_hz(off_hz.unsigned_abs()),
                            unit.format_dbm(rep.offset_level_dbm),
                            rep.dbc,
                            rbw_hz / 1000.0,
                        ));
                    });
                } else {
                    ui.label("Carrier + offset falls outside active sweep span.");
                }
            }
        }
    }

    fn render_measurement_plot_overlays(
        &self,
        plot_ui: &mut egui_plot::PlotUi,
        map_y: &dyn Fn(f64) -> f64,
        rbw_hz: f64,
    ) {
        let accent = Color32::from_rgb(255, 110, 120);
        let cyan = Color32::from_rgb(80, 220, 250);

        match self.measure_mode {
            AutoMeasureMode::Off => {}

            AutoMeasureMode::HarmonicsThd => {
                let hint = parse_freq_hz(&self.meas_harm_f0_input).ok();
                if let Some(rep) = measure_harmonics_thd(
                    self.live_start_hz,
                    self.live_stop_hz,
                    &self.live_levels,
                    hint,
                    self.meas_harm_max_order,
                ) {
                    let pts: Vec<[f64; 2]> = rep
                        .harmonics
                        .iter()
                        .map(|h| [(h.frequency_hz as f64) / 1e6, map_y(h.level_dbm)])
                        .collect();
                    plot_ui.points(
                        Points::new(pts)
                            .name("Harmonics")
                            .shape(MarkerShape::Circle)
                            .radius(5.5)
                            .color(accent),
                    );
                    for h in &rep.harmonics {
                        let x = (h.frequency_hz as f64) / 1e6;
                        let y = map_y(h.level_dbm);
                        plot_ui.text(
                            Text::new(PlotPoint::new(x, y), format!("H{}", h.order))
                                .color(accent)
                                .anchor(Align2::CENTER_TOP),
                        );
                    }
                }
            }

            AutoMeasureMode::ChannelPower => {
                let c_hint = parse_freq_hz(&self.meas_ch_center_input).ok();
                let w_hint = parse_freq_hz(&self.meas_ch_width_input).ok();
                if let Some(rep) = measure_channel_power(
                    self.live_start_hz,
                    self.live_stop_hz,
                    &self.live_levels,
                    c_hint,
                    w_hint,
                    rbw_hz,
                ) {
                    let half = (rep.channel_width_hz as f64) * 0.5 / 1e6;
                    let c = (rep.center_hz as f64) / 1e6;
                    let w = (rep.channel_width_hz as f64) / 1e6;
                    for x in [c - half, c + half] {
                        plot_ui.vline(VLine::new(x).color(cyan).width(1.4));
                    }
                    for x in [c - half - w, c + half + w] {
                        plot_ui.vline(
                            VLine::new(x)
                                .color(accent.gamma_multiply(0.7))
                                .style(LineStyle::dashed_dense()),
                        );
                    }
                }
            }

            AutoMeasureMode::OccupiedBw => {
                if let Some(rep) = measure_occupied_bw(
                    self.live_start_hz,
                    self.live_stop_hz,
                    &self.live_levels,
                    self.meas_obw_percent,
                    rbw_hz,
                ) {
                    plot_ui.vline(VLine::new((rep.low_hz as f64) / 1e6).color(cyan).width(1.5));
                    plot_ui.vline(
                        VLine::new((rep.high_hz as f64) / 1e6)
                            .color(cyan)
                            .width(1.5),
                    );
                }
            }

            AutoMeasureMode::NdbBandwidth => {
                if let Some(rep) = measure_ndb_bandwidth(
                    self.live_start_hz,
                    self.live_stop_hz,
                    &self.live_levels,
                    self.meas_bw_drop_db,
                ) {
                    plot_ui.vline(VLine::new((rep.low_hz as f64) / 1e6).color(cyan).width(1.5));
                    plot_ui.vline(
                        VLine::new((rep.high_hz as f64) / 1e6)
                            .color(cyan)
                            .width(1.5),
                    );
                    plot_ui.hline(
                        HLine::new(map_y(rep.peak_dbm - rep.drop_db))
                            .color(cyan.gamma_multiply(0.65))
                            .style(LineStyle::dashed_dense()),
                    );
                }
            }

            AutoMeasureMode::Snr => {
                if let Some(rep) = measure_snr(
                    self.live_start_hz,
                    self.live_stop_hz,
                    &self.live_levels,
                    rbw_hz,
                ) {
                    plot_ui.hline(
                        HLine::new(map_y(rep.noise_floor_dbm))
                            .name("Noise Floor")
                            .color(accent.gamma_multiply(0.75))
                            .style(LineStyle::dashed_dense()),
                    );
                }
            }

            AutoMeasureMode::Oip3 => {
                let f1 = parse_freq_hz(&self.meas_oip3_f1_input).ok();
                let f2 = parse_freq_hz(&self.meas_oip3_f2_input).ok();
                if let Some(rep) = measure_oip3(
                    self.live_start_hz,
                    self.live_stop_hz,
                    &self.live_levels,
                    f1,
                    f2,
                ) {
                    for (lbl, f, l, col) in [
                        ("F1", rep.f1_hz, rep.p1_dbm, cyan),
                        ("F2", rep.f2_hz, rep.p2_dbm, cyan),
                        ("IM3L", rep.im3_low_hz, rep.im3_low_dbm, accent),
                        ("IM3H", rep.im3_high_hz, rep.im3_high_dbm, accent),
                    ] {
                        let x = (f as f64) / 1e6;
                        let y = map_y(l);
                        plot_ui.points(Points::new(vec![[x, y]]).radius(5.5).color(col));
                        plot_ui.text(
                            Text::new(PlotPoint::new(x, y), lbl)
                                .color(col)
                                .anchor(Align2::CENTER_BOTTOM),
                        );
                    }
                }
            }

            AutoMeasureMode::AmDepth => {
                let c_hz = parse_freq_hz(&self.meas_am_carrier_input).ok();
                let m_hz = parse_freq_hz(&self.meas_am_tone_input).unwrap_or(1000);
                if let Some(rep) = measure_am_depth(
                    self.live_start_hz,
                    self.live_stop_hz,
                    &self.live_levels,
                    c_hz,
                    m_hz,
                ) {
                    for (lbl, f, l) in [
                        ("C", rep.carrier_hz, rep.carrier_dbm),
                        ("LSB", rep.carrier_hz - rep.mod_freq_hz, rep.lsb_dbm),
                        ("USB", rep.carrier_hz + rep.mod_freq_hz, rep.usb_dbm),
                    ] {
                        let x = (f as f64) / 1e6;
                        let y = map_y(l);
                        plot_ui.points(Points::new(vec![[x, y]]).radius(5.5).color(cyan));
                        plot_ui.text(
                            Text::new(PlotPoint::new(x, y), lbl)
                                .color(cyan)
                                .anchor(Align2::CENTER_BOTTOM),
                        );
                    }
                }
            }

            AutoMeasureMode::PhaseNoise => {
                let c_hz = parse_freq_hz(&self.meas_pn_carrier_input).ok();
                let off_hz = parse_freq_hz(&self.meas_pn_offset_input).unwrap_or(10_000) as i64;
                if let Some(rep) = measure_phase_noise(
                    self.live_start_hz,
                    self.live_stop_hz,
                    &self.live_levels,
                    c_hz,
                    off_hz,
                    rbw_hz,
                ) {
                    let xc = (rep.carrier_hz as f64) / 1e6;
                    let xo = (rep.measure_freq_hz as f64) / 1e6;
                    plot_ui.points(
                        Points::new(vec![
                            [xc, map_y(rep.carrier_dbm)],
                            [xo, map_y(rep.offset_level_dbm)],
                        ])
                        .radius(5.5)
                        .color(cyan),
                    );
                }
            }
        }
    }

    fn apply_current_sweep_inputs(&mut self) {
        match (
            parse_freq_hz(&self.start_freq_input),
            parse_freq_hz(&self.stop_freq_input),
        ) {
            (Ok(start_hz), Ok(stop_hz)) if start_hz <= stop_hz => {
                self.reset_trace_holds();
                if self.stream_active {
                    self.bridge.send(GuiCommand::StartStream {
                        device_id: self.selected_device_id.clone(),
                        start_hz,
                        stop_hz,
                        points: self.sweep_points,
                        interval_ms: self.stream_interval_ms,
                    });
                } else {
                    self.bridge.send(GuiCommand::SetSweep {
                        device_id: self.selected_device_id.clone(),
                        start_hz,
                        stop_hz,
                        points: self.sweep_points,
                    });
                }
            }
            _ => self.set_error("Invalid sweep range: ensure Start <= Stop (e.g. 144M .. 148M)"),
        }
    }

    fn export_live_trace_csv(&mut self) {
        let n = self.live_levels.len();
        if n == 0 {
            return;
        }
        let dir = PathBuf::from(self.csv_export_dir.trim());
        if let Err(e) = fs::create_dir_all(&dir) {
            self.set_error(format!("Failed creating directory '{}': {e}", dir.display()));
            return;
        }
        let u = if self.live_is_raw {
            DisplayUnit::Raw
        } else {
            self.display_unit
        };
        let path = dir.join(format!("sweep_{}_{}.csv", self.live_seq.max(1), u.tinysa_trace_word()));
        match fs::File::create(&path) {
            Ok(mut f) => {
                let _ = writeln!(f, "frequency_hz,level_{}", u.label());
                for (i, &lvl) in self.live_levels.iter().enumerate() {
                    let hz = if n <= 1 {
                        self.live_start_hz
                    } else {
                        self.live_start_hz
                            + (((self.live_stop_hz - self.live_start_hz) as u128 * (i as u128))
                                / ((n - 1) as u128)) as u64
                    };
                    let val = u.convert_from_dbm(lvl as f64);
                    if u.is_linear() {
                        let _ = writeln!(f, "{hz},{val:.6e}");
                    } else {
                        let _ = writeln!(f, "{hz},{val:.3}");
                    }
                }
                self.set_notice(format!(
                    "Exported {n}-point sweep ({}) -> {}",
                    u.label(),
                    path.display()
                ));
            }
            Err(e) => self.set_error(format!("CSV write failed: {e}")),
        }
    }

    // ========================================================================
    // Tab 2: Signal Generator & CAL Output
    // ========================================================================

    fn render_signal_gen_tab(&mut self, ui: &mut egui::Ui) {
        egui::ScrollArea::vertical().show(ui, |ui| {
            ui.heading("Instrument Operating Mode");
            ui.label(
                "TinySA hardware operates either as a Spectrum Analyzer OR as an RF Signal Generator (never both simultaneously). Switching modes always forces RF output OFF first.",
            );
            ui.add_space(4.0);

            ui.horizontal(|ui| {
                let is_sa = self.operating_mode == OperatingMode::SpectrumAnalyzer;
                if ui
                    .selectable_label(is_sa, "📈 Spectrum Analyzer Mode (RF Input)")
                    .clicked()
                    && !is_sa
                {
                    self.rf_safety_armed = false;
                    self.bridge.send(GuiCommand::SetOperatingMode {
                        device_id: self.selected_device_id.clone(),
                        mode: OperatingMode::SpectrumAnalyzer,
                    });
                }

                let is_gen = self.operating_mode == OperatingMode::SignalGenerator;
                if ui
                    .selectable_label(is_gen, "📡 Signal Generator Mode (RF Output)")
                    .clicked()
                    && !is_gen
                {
                    self.rf_safety_armed = false;
                    self.bridge.send(GuiCommand::SetOperatingMode {
                        device_id: self.selected_device_id.clone(),
                        mode: OperatingMode::SignalGenerator,
                    });
                }
            });

            ui.separator();
            ui.heading("RF Signal Generator Parameters");

            egui::Grid::new("siggen_params_grid")
                .num_columns(2)
                .spacing([12.0, 10.0])
                .show(ui, |ui| {
                    ui.label("Carrier Frequency:");
                    ui.vertical(|ui| {
                        ui.horizontal(|ui| {
                            ui.text_edit_singleline(&mut self.gen_freq_input);
                            if let Ok(hz) = parse_freq_hz(&self.gen_freq_input) {
                                ui.label(
                                    RichText::new(format!("= {}", format_freq_hz(hz))).monospace(),
                                );
                            }
                        });
                        ui.horizontal_wrapped(|ui| {
                            for &(lbl, delta) in &[
                                ("-10M", -10_000_000_i64),
                                ("-1M", -1_000_000),
                                ("-100k", -100_000),
                                ("-10k", -10_000),
                                ("-1k", -1_000),
                                ("+1k", 1_000),
                                ("+10k", 10_000),
                                ("+100k", 100_000),
                                ("+1M", 1_000_000),
                                ("+10M", 10_000_000),
                            ] {
                                if ui.small_button(lbl).clicked() {
                                    if let Ok(cur) = parse_freq_hz(&self.gen_freq_input) {
                                        let next = (cur as i64 + delta).max(100_000) as u64;
                                        self.gen_freq_input = format_freq_compact(next);
                                    }
                                }
                            }
                        });
                    });
                    ui.end_row();

                    ui.label("TinySA Port Level:");
                    ui.vertical(|ui| {
                        ui.horizontal(|ui| {
                            ui.add(
                                egui::Slider::new(&mut self.gen_level_dbm, -76.0..=-6.0)
                                    .step_by(0.5)
                                    .suffix(" dBm"),
                            );
                            ui.monospace(format!(
                                "({}, {})",
                                DisplayUnit::Vrms.format_dbm(self.gen_level_dbm as f64),
                                DisplayUnit::Dbuv.format_dbm(self.gen_level_dbm as f64)
                            ));
                        });
                        if self.ext_gain_db.abs() > 0.05 {
                            let eff_dbm = (self.gen_level_dbm + self.ext_gain_db) as f64;
                            ui.label(
                                RichText::new(format!(
                                    "Effective Level after EXT GAIN ({:+.1} dB):  {eff_dbm:+.1} dBm  |  {}  |  {}",
                                    self.ext_gain_db,
                                    DisplayUnit::Vrms.format_dbm(eff_dbm),
                                    DisplayUnit::Dbuv.format_dbm(eff_dbm),
                                ))
                                .color(Color32::from_rgb(255, 205, 95))
                                .monospace(),
                            );
                        }
                    });
                    ui.end_row();

                    ui.label("Modulation:");
                    ui.horizontal(|ui| {
                        ui.selectable_value(
                            &mut self.gen_modulation,
                            ModulationType::Off,
                            "CW (Unmodulated)",
                        );
                        ui.selectable_value(&mut self.gen_modulation, ModulationType::Am, "AM");
                        ui.selectable_value(&mut self.gen_modulation, ModulationType::Fm, "FM");
                    });
                    ui.end_row();

                    if self.gen_modulation != ModulationType::Off {
                        ui.label("Audio Tone (Hz):");
                        ui.add(
                            egui::Slider::new(&mut self.gen_mod_freq_hz, 100..=6000).suffix(" Hz"),
                        );
                        ui.end_row();
                    }

                    if self.gen_modulation == ModulationType::Am {
                        ui.label("AM Depth (%):");
                        ui.add(egui::Slider::new(&mut self.gen_am_depth, 10..=100).suffix(" %"));
                        ui.end_row();
                    }

                    if self.gen_modulation == ModulationType::Fm {
                        ui.label("FM Deviation:");
                        ui.horizontal(|ui| {
                            ui.add(
                                egui::Slider::new(&mut self.gen_fm_dev_hz, 500..=100_000)
                                    .logarithmic(true)
                                    .suffix(" Hz"),
                            );
                            if ui.small_button("2.5k NFM").clicked() {
                                self.gen_fm_dev_hz = 2500;
                            }
                            if ui.small_button("5k FM").clicked() {
                                self.gen_fm_dev_hz = 5000;
                            }
                            if ui.small_button("75k WFM").clicked() {
                                self.gen_fm_dev_hz = 75_000;
                            }
                        });
                        ui.end_row();
                    }
                });

            ui.add_space(8.0);
            if ui
                .button(RichText::new("⚙ Apply Generator Configuration").strong())
                .clicked()
            {
                match parse_freq_hz(&self.gen_freq_input) {
                    Ok(frequency_hz) => {
                        self.bridge.send(GuiCommand::ConfigureSignalGen {
                            device_id: self.selected_device_id.clone(),
                            frequency_hz,
                            level_dbm: self.gen_level_dbm,
                            modulation: self.gen_modulation,
                            mod_freq_hz: self.gen_mod_freq_hz,
                            am_depth_percent: self.gen_am_depth,
                            fm_deviation_hz: self.gen_fm_dev_hz,
                        });
                    }
                    Err(e) => self.set_error(format!("Invalid carrier frequency: {e}")),
                }
            }

            ui.separator();
            ui.heading("RF Output Control (Safety Interlock)");
            ui.label(
                "Verify an appropriate attenuator, dummy load, or receiver input limit is connected to the RF port before enabling RF output.",
            );

            ui.add_space(4.0);
            ui.horizontal(|ui| {
                ui.checkbox(
                    &mut self.rf_safety_armed,
                    "Arm RF Output (confirm RF port connection is safe)",
                );

                let can_enable = self.rf_safety_armed && !self.rf_output_enabled;
                if ui
                    .add_enabled(
                        can_enable,
                        egui::Button::new(
                            RichText::new("⚡ ENABLE RF OUTPUT")
                                .color(if can_enable {
                                    Color32::from_rgb(255, 190, 80)
                                } else {
                                    Color32::GRAY
                                })
                                .strong(),
                        ),
                    )
                    .clicked()
                {
                    if let Ok(frequency_hz) = parse_freq_hz(&self.gen_freq_input) {
                        self.bridge.send(GuiCommand::ConfigureSignalGen {
                            device_id: self.selected_device_id.clone(),
                            frequency_hz,
                            level_dbm: self.gen_level_dbm,
                            modulation: self.gen_modulation,
                            mod_freq_hz: self.gen_mod_freq_hz,
                            am_depth_percent: self.gen_am_depth,
                            fm_deviation_hz: self.gen_fm_dev_hz,
                        });
                        self.bridge.send(GuiCommand::SetRfOutput {
                            device_id: self.selected_device_id.clone(),
                            enabled: true,
                        });
                    } else {
                        self.set_error("Invalid carrier frequency");
                    }
                }

                if ui
                    .button(
                        RichText::new("⏹ RF OUTPUT OFF")
                            .color(Color32::from_rgb(120, 230, 140))
                            .strong(),
                    )
                    .clicked()
                {
                    self.rf_safety_armed = false;
                    self.bridge.send(GuiCommand::SetRfOutput {
                        device_id: self.selected_device_id.clone(),
                        enabled: false,
                    });
                }
            });

            ui.separator();
            ui.heading("CAL Port Reference Square-Wave Output");
            ui.label("Independent calibration signal on the dedicated CAL SMA connector:");
            ui.horizontal_wrapped(|ui| {
                for &mhz in &[0u32, 1, 2, 3, 4, 10, 15, 30] {
                    let lbl = if mhz == 0 {
                        "OFF".to_string()
                    } else {
                        format!("{mhz} MHz")
                    };
                    let selected = self.cal_output_mhz == mhz;
                    if ui.selectable_label(selected, lbl).clicked() {
                        self.bridge.send(GuiCommand::SetCalOutput {
                            device_id: self.selected_device_id.clone(),
                            frequency_mhz: mhz,
                        });
                    }
                }
            });
        });
    }

    // ========================================================================
    // Tab 3: MicroSD Storage
    // ========================================================================

    fn render_storage_tab(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.label("Pattern:");
            ui.add(
                egui::TextEdit::singleline(&mut self.sd_pattern)
                    .desired_width(110.0)
                    .hint_text("*.* or *.bmp"),
            );
            if ui.button("⟳ List MicroSD Card").clicked() {
                self.bridge.send(GuiCommand::ListSd {
                    device_id: self.selected_device_id.clone(),
                    pattern: self.sd_pattern.clone(),
                });
            }
            ui.separator();
            ui.label("Local save folder:");
            ui.add(egui::TextEdit::singleline(&mut self.sd_download_dir).desired_width(180.0));
        });
        ui.separator();

        egui::SidePanel::left("sd_files_list_panel")
            .resizable(true)
            .default_width(430.0)
            .min_width(320.0)
            .show_inside(ui, |ui| {
                if self.sd_files.is_empty() {
                    ui.label("Click '⟳ List MicroSD Card' to load files from TinySA Ultra.");
                    return;
                }

                egui::ScrollArea::vertical().show(ui, |ui| {
                    let files_snapshot = self.sd_files.clone();
                    egui::Grid::new("sd_files_table")
                        .striped(true)
                        .num_columns(4)
                        .spacing([10.0, 6.0])
                        .show(ui, |ui| {
                            ui.strong("Filename");
                            ui.strong("Size");
                            ui.strong("Actions");
                            ui.strong("");
                            ui.end_row();

                            for entry in files_snapshot {
                                ui.monospace(&entry.name);
                                ui.monospace(format_bytes(entry.size_bytes));

                                ui.horizontal(|ui| {
                                    if ui.small_button("👁 Preview").clicked() {
                                        self.bridge.send(GuiCommand::PreviewSdFile {
                                            device_id: self.selected_device_id.clone(),
                                            filename: entry.name.clone(),
                                        });
                                    }
                                    if ui.small_button("⬇ Save").clicked() {
                                        let dest = PathBuf::from(self.sd_download_dir.trim())
                                            .join(&entry.name);
                                        self.bridge.send(GuiCommand::DownloadSdFile {
                                            device_id: self.selected_device_id.clone(),
                                            filename: entry.name.clone(),
                                            dest_path: dest,
                                        });
                                    }
                                });

                                if self.sd_pending_delete.as_deref() == Some(entry.name.as_str()) {
                                    ui.horizontal(|ui| {
                                        if ui
                                            .small_button(
                                                RichText::new("Confirm!")
                                                    .color(Color32::from_rgb(255, 95, 95)),
                                            )
                                            .clicked()
                                        {
                                            self.sd_pending_delete = None;
                                            self.bridge.send(GuiCommand::DeleteSdFile {
                                                device_id: self.selected_device_id.clone(),
                                                filename: entry.name.clone(),
                                            });
                                        }
                                        if ui.small_button("Cancel").clicked() {
                                            self.sd_pending_delete = None;
                                        }
                                    });
                                } else if ui
                                    .small_button("🗑")
                                    .on_hover_text("Delete from SD")
                                    .clicked()
                                {
                                    self.sd_pending_delete = Some(entry.name);
                                }
                                ui.end_row();
                            }
                        });
                });
            });

        egui::CentralPanel::default().show_inside(ui, |ui| match &self.sd_preview {
            SdPreviewContent::None => {
                ui.centered_and_justified(|ui| {
                    ui.label(
                        "Select '👁 Preview' on any SD card .bmp screenshot or .csv sweep file.",
                    );
                });
            }
            SdPreviewContent::Image {
                filename,
                width,
                height,
                texture,
            } => {
                ui.heading(format!("{filename} ({width}×{height})"));
                ui.add_space(6.0);
                let avail = ui.available_size();
                let scale = (avail.x / (*width as f32))
                    .min(avail.y / (*height as f32))
                    .min(2.0)
                    .max(0.25);
                let size = egui::vec2((*width as f32) * scale, (*height as f32) * scale);
                ui.image((texture.id(), size));
            }
            SdPreviewContent::Text {
                filename,
                preview_text,
                csv_trace,
            } => {
                ui.heading(filename);
                if !csv_trace.is_empty() {
                    Plot::new("sd_csv_preview_plot")
                        .height(260.0)
                        .x_axis_label("Frequency (MHz) / X")
                        .y_axis_label("Level")
                        .show(ui, |plot_ui| {
                            plot_ui.line(
                                Line::new(PlotPoints::from(csv_trace.clone()))
                                    .name(filename.as_str())
                                    .color(Color32::from_rgb(90, 220, 250)),
                            );
                        });
                    ui.separator();
                }
                egui::ScrollArea::vertical().show(ui, |ui| {
                    ui.add(
                        egui::TextEdit::multiline(&mut preview_text.as_str())
                            .font(egui::TextStyle::Monospace)
                            .desired_width(f32::INFINITY),
                    );
                });
            }
        });
    }

    // ========================================================================
    // Tab 4: Screen Mirror & Console
    // ========================================================================

    fn render_screen_and_console_tab(&mut self, ui: &mut egui::Ui) {
        egui::SidePanel::left("screen_mirror_panel")
            .resizable(true)
            .default_width(520.0)
            .show_inside(ui, |ui| {
                ui.heading("TinySA LCD Screen Capture");
                ui.horizontal(|ui| {
                    if ui.button("📷 Capture Screen Now").clicked() {
                        self.bridge.send(GuiCommand::CaptureScreen {
                            device_id: self.selected_device_id.clone(),
                        });
                    }
                    if let Some((w, h, rgb)) = &self.screen_rgb {
                        if ui.button("💾 Save Screen BMP").clicked() {
                            match encode_rgb888_to_bmp(*w, *h, rgb) {
                                Ok(bytes) => {
                                    let path = PathBuf::from("tinysa_screen_capture.bmp");
                                    match fs::write(&path, &bytes) {
                                        Ok(_) => {
                                            self.status_line = format!(
                                                "Saved screenshot -> {} ({} bytes)",
                                                path.display(),
                                                bytes.len()
                                            )
                                        }
                                        Err(e) => {
                                            self.status_line = format!("Save failed: {e}");
                                            self.is_error_status = true;
                                        }
                                    }
                                }
                                Err(e) => {
                                    self.status_line = format!("BMP encode failed: {e}");
                                    self.is_error_status = true;
                                }
                            }
                        }
                    }
                });
                ui.add_space(8.0);

                if let Some(tex) = &self.screen_tex {
                    let avail = ui.available_size();
                    let [tw, th] = tex.size();
                    let scale = (avail.x / (tw as f32))
                        .min((avail.y - 20.0).max(120.0) / (th as f32))
                        .min(2.0)
                        .max(0.4);
                    ui.image((
                        tex.id(),
                        egui::vec2((tw as f32) * scale, (th as f32) * scale),
                    ));
                } else {
                    ui.label(
                        "Click '📷 Capture Screen Now' to fetch the 480×320 RGB565 framebuffer.",
                    );
                }

                if !self.raw_device_info.is_empty() {
                    ui.separator();
                    ui.collapsing("Device Firmware & Hardware Details", |ui| {
                        ui.monospace(&self.raw_device_info);
                    });
                }
            });

        egui::CentralPanel::default().show_inside(ui, |ui| {
            ui.heading("ChibiOS Raw Serial Console (over NNG)");
            ui.horizontal(|ui| {
                ui.label(RichText::new("ch>").monospace().strong());
                let resp = ui.add(
                    egui::TextEdit::singleline(&mut self.console_input)
                        .desired_width(ui.available_width() - 135.0)
                        .font(egui::TextStyle::Monospace)
                        .hint_text("help, status, marker, trace, vbat, threads..."),
                );
                let enter_pressed =
                    resp.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                if (ui.button("Send").clicked() || enter_pressed)
                    && !self.console_input.trim().is_empty()
                {
                    let cmd = self.console_input.trim().to_string();
                    self.console_input.clear();
                    self.bridge.send(GuiCommand::RawConsole {
                        device_id: self.selected_device_id.clone(),
                        command: cmd,
                    });
                    resp.request_focus();
                }
                if ui.button("Clear").clicked() {
                    self.console_log.clear();
                }
            });

            ui.add_space(6.0);
            egui::ScrollArea::vertical()
                .stick_to_bottom(true)
                .show(ui, |ui| {
                    ui.add(
                        egui::TextEdit::multiline(&mut self.console_log.as_str())
                            .font(egui::TextStyle::Monospace)
                            .desired_width(f32::INFINITY)
                            .desired_rows(26),
                    );
                });
        });
    }
}

impl eframe::App for RfWorkbenchApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.drain_events(ctx);

        egui::TopBottomPanel::top("rfwb_top_panel").show(ctx, |ui| {
            self.render_top_bar(ui);
        });

        egui::TopBottomPanel::bottom("rfwb_status_bar").show(ctx, |ui| {
            ui.horizontal(|ui| {
                let color = if self.is_error_status {
                    Color32::from_rgb(255, 110, 110)
                } else {
                    Color32::from_rgb(180, 205, 220)
                };
                ui.label(RichText::new(&self.status_line).color(color));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(
                        RichText::new(format!("RPC: {} | PUB: {}", self.rpc_url, self.pub_url))
                            .weak()
                            .small(),
                    );
                });
            });
        });

        egui::CentralPanel::default().show(ctx, |ui| match self.active_tab {
            ActiveTab::Spectrum => self.render_spectrum_tab(ctx, ui),
            ActiveTab::SignalGen => self.render_signal_gen_tab(ui),
            ActiveTab::Storage => self.render_storage_tab(ui),
            ActiveTab::ScreenAndConsole => self.render_screen_and_console_tab(ui),
        });
    }
}

fn format_bytes(b: u64) -> String {
    if b >= 1024 * 1024 {
        format!("{:.2} MB", (b as f64) / (1024.0 * 1024.0))
    } else if b >= 1024 {
        format!("{:.1} KB", (b as f64) / 1024.0)
    } else {
        format!("{b} B")
    }
}

fn parse_csv_trace(csv_text: &str) -> Vec<[f64; 2]> {
    let mut pts = Vec::new();
    for line in csv_text.lines() {
        let l = line.trim();
        if l.is_empty() {
            continue;
        }
        let mut parts = l.split([',', ';', '\t']);
        let (Some(a), Some(b)) = (parts.next(), parts.next()) else {
            continue;
        };
        if let (Ok(mut x), Ok(y)) = (a.trim().parse::<f64>(), b.trim().parse::<f64>()) {
            if x > 100_000.0 {
                x /= 1e6;
            }
            pts.push([x, y]);
        }
    }
    pts
}
