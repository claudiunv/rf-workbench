//! Native `egui` RF Workbench Dashboard (`rfwb-gui`).

use std::fs;
use std::io::Write as _;
use std::path::PathBuf;
use std::time::Instant;

use egui::{Color32, ColorImage, RichText, TextureHandle, TextureOptions};
use egui_plot::{Legend, Line, MarkerShape, Plot, PlotPoints, Points};
use rfwb_proto::bmp::{decode_bmp_to_rgba8, encode_rgb888_to_bmp};
use rfwb_proto::freq::{format_freq_compact, format_freq_hz, parse_freq_hz};
use rfwb_proto::v1::{
    DeviceSummary, ModulationType, OperatingMode, PortDescriptor, StorageFileEntry,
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

    show_max_hold: bool,
    show_min_hold: bool,
    show_ema: bool,
    ema_alpha: f32,

    live_start_hz: u64,
    live_stop_hz: u64,
    live_levels: Vec<f32>,
    max_hold_levels: Vec<f32>,
    min_hold_levels: Vec<f32>,
    ema_levels: Vec<f32>,
    live_seq: u64,
    last_frame_instant: Option<Instant>,
    measured_fps: f32,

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

            show_max_hold: true,
            show_min_hold: false,
            show_ema: false,
            ema_alpha: 0.25,

            live_start_hz: 88_000_000,
            live_stop_hz: 108_000_000,
            live_levels: Vec::new(),
            max_hold_levels: Vec::new(),
            min_hold_levels: Vec::new(),
            ema_levels: Vec::new(),
            live_seq: 0,
            last_frame_instant: None,
            measured_fps: 0.0,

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
                self.operating_mode =
                    OperatingMode::try_from(d.operating_mode).unwrap_or(OperatingMode::SpectrumAnalyzer);
                self.rf_output_enabled = d.rf_output_enabled;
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
                        || self.live_levels.len() != frame.levels_dbm.len();

                    self.live_start_hz = frame.start_hz;
                    self.live_stop_hz = frame.stop_hz;
                    self.live_seq = frame.sequence;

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
                        if let Ok(m) = OperatingMode::try_from(st.operating_mode) {
                            if m != OperatingMode::Unspecified {
                                self.operating_mode = m;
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

        // Upload dirty waterfall image to GPU texture if updated this frame.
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
    // UI Panels
    // ========================================================================

    fn render_top_bar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.heading(RichText::new("RF Workbench").strong());
            ui.separator();

            // Daemon online pill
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

            // Port discovery & Connect
            egui::ComboBox::from_id_salt("usb_port_combo")
                .selected_text(if self.selected_port.is_empty() {
                    "(auto port)"
                } else {
                    &self.selected_port
                })
                .width(135.0)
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
                    .width(235.0)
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
                    ui.label(RichText::new(format!("🔋 {v:.2} V")).color(bat_color).monospace());
                }

                if self.stream_active {
                    ui.label(
                        RichText::new(format!(" STREAMING ({:.1} Hz) ", self.measured_fps))
                            .color(Color32::BLACK)
                            .background_color(Color32::from_rgb(80, 220, 130))
                            .strong(),
                    );
                }

                if ui.button("Disconnect").clicked() {
                    self.bridge.send(GuiCommand::DisconnectDevice {
                        device_id: self.selected_device_id.clone(),
                    });
                }
            }
        });

        // Global high-visibility RF Output safety banner (visible on EVERY tab when RF is ON)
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
        ui.horizontal(|ui| {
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
        });
    }

    fn render_spectrum_tab(&mut self, ctx: &egui::Context, ui: &mut egui::Ui) {
        egui::SidePanel::left("spectrum_controls_panel")
            .resizable(true)
            .default_width(275.0)
            .min_width(245.0)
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
                        if !self.atten_auto {
                            if ui
                                .add(
                                    egui::Slider::new(&mut self.atten_db, 0..=31).suffix(" dB"),
                                )
                                .on_hover_text("Step attenuator (0..31 dB)")
                                .changed()
                            {
                                self.lna_enabled = false;
                                self.bridge.send(GuiCommand::SetAttenuation {
                                    device_id: self.selected_device_id.clone(),
                                    auto_mode: false,
                                    db: self.atten_db,
                                });
                            }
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
                            ui.add(
                                egui::Slider::new(&mut self.ema_alpha, 0.05..=0.8).text("α"),
                            );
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
                        .add_enabled(!self.live_levels.is_empty(), egui::Button::new("💾 Export Trace CSV"))
                        .clicked()
                    {
                        self.export_live_trace_csv();
                    }
                });
            });

        egui::CentralPanel::default().show_inside(ui, |ui| {
            // Top telemetry readout strip
            let n = self.live_levels.len();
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

            ui.horizontal_wrapped(|ui| {
                if n > 0 {
                    let peak_mhz = freq_mhz_at(peak_idx);
                    ui.label(
                        RichText::new(format!(
                            "Peak: {peak_dbm:6.2} dBm @ {peak_mhz:.6} MHz"
                        ))
                        .color(Color32::from_rgb(255, 215, 70))
                        .monospace()
                        .strong(),
                    );
                    ui.separator();
                    ui.label(
                        RichText::new(format!("Min: {floor_dbm:6.2} dBm"))
                            .color(Color32::from_rgb(135, 195, 240))
                            .monospace(),
                    );
                    ui.separator();
                    ui.label(
                        RichText::new(format!(
                            "Span: {:.4} .. {:.4} MHz ({n} pts)  |  Frame #{}",
                            (self.live_start_hz as f64) / 1e6,
                            (self.live_stop_hz as f64) / 1e6,
                            self.live_seq
                        ))
                        .monospace(),
                    );
                } else {
                    ui.label(
                        RichText::new(
                            "No sweep trace yet — click '▶ Start Live Stream' or 'Single Scan'",
                        )
                        .italics(),
                    );
                }
            });

            ui.add_space(2.0);

            let avail = ui.available_size();
            let plot_height = (avail.y * 0.56).max(180.0);

            // 1. Spectrum Line Plot
            Plot::new("rfwb_spectrum_plot")
                .height(plot_height)
                .legend(Legend::default())
                .x_axis_label("Frequency (MHz)")
                .y_axis_label("Level (dBm)")
                .include_y(-125.0)
                .include_y(-10.0)
                .show(ui, |plot_ui| {
                    if n > 0 {
                        if self.show_min_hold && self.min_hold_levels.len() == n {
                            let pts: PlotPoints = (0..n)
                                .map(|i| [freq_mhz_at(i), self.min_hold_levels[i] as f64])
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
                                .map(|i| [freq_mhz_at(i), self.max_hold_levels[i] as f64])
                                .collect();
                            plot_ui.line(
                                Line::new(pts)
                                    .name("Max Hold")
                                    .color(Color32::from_rgb(245, 165, 45))
                                    .width(1.3),
                            );
                        }

                        let live_pts: PlotPoints = (0..n)
                            .map(|i| [freq_mhz_at(i), self.live_levels[i] as f64])
                            .collect();
                        plot_ui.line(
                            Line::new(live_pts)
                                .name("Live")
                                .color(Color32::from_rgb(80, 240, 120))
                                .width(1.7),
                        );

                        if self.show_ema && self.ema_levels.len() == n {
                            let pts: PlotPoints = (0..n)
                                .map(|i| [freq_mhz_at(i), self.ema_levels[i] as f64])
                                .collect();
                            plot_ui.line(
                                Line::new(pts)
                                    .name("EMA Avg")
                                    .color(Color32::from_rgb(215, 115, 255))
                                    .width(1.5),
                            );
                        }

                        // Peak Marker
                        plot_ui.points(
                            Points::new(vec![[freq_mhz_at(peak_idx), peak_dbm as f64]])
                                .name("Peak")
                                .shape(MarkerShape::Diamond)
                                .radius(5.5)
                                .color(Color32::from_rgb(255, 220, 50)),
                        );
                    }
                });

            ui.add_space(4.0);

            // 2. Waterfall Spectrogram Controls + Canvas
            ui.horizontal(|ui| {
                ui.label(RichText::new("Waterfall Range:").strong());
                let mut changed = false;
                changed |= ui
                    .add(
                        egui::Slider::new(&mut self.waterfall.min_dbm, -140.0..=-40.0)
                            .text("Floor dBm"),
                    )
                    .changed();
                changed |= ui
                    .add(
                        egui::Slider::new(&mut self.waterfall.max_dbm, -100.0..=10.0)
                            .text("Ceil dBm"),
                    )
                    .changed();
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
        let path = dir.join(format!("sweep_{}.csv", self.live_seq.max(1)));
        match fs::File::create(&path) {
            Ok(mut f) => {
                let _ = writeln!(f, "frequency_hz,level_dbm");
                for (i, &lvl) in self.live_levels.iter().enumerate() {
                    let hz = if n <= 1 {
                        self.live_start_hz
                    } else {
                        self.live_start_hz
                            + (((self.live_stop_hz - self.live_start_hz) as u128 * (i as u128))
                                / ((n - 1) as u128)) as u64
                    };
                    let _ = writeln!(f, "{hz},{lvl:.3}");
                }
                self.set_notice(format!("Exported {n}-point sweep -> {}", path.display()));
            }
            Err(e) => self.set_error(format!("CSV write failed: {e}")),
        }
    }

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

                    ui.label("Output Level:");
                    ui.add(
                        egui::Slider::new(&mut self.gen_level_dbm, -76.0..=-6.0)
                            .step_by(0.5)
                            .suffix(" dBm"),
                    );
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
                    // Apply latest input fields first, then enable output.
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
            ui.add(
                egui::TextEdit::singleline(&mut self.sd_download_dir).desired_width(180.0),
            );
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

                                // Two-step delete confirmation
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
                                } else if ui.small_button("🗑").on_hover_text("Delete from SD").clicked()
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
                    ui.label("Select '👁 Preview' on any SD card .bmp screenshot or .csv sweep file.");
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
                        .y_axis_label("Level (dBm)")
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
                                        Ok(_) => self.status_line = format!(
                                            "Saved screenshot -> {} ({} bytes)",
                                            path.display(),
                                            bytes.len()
                                        ),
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
                    ui.label("Click '📷 Capture Screen Now' to fetch the 480×320 RGB565 framebuffer.");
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
                        .hint_text("help, status, marker, vbat, threads..."),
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
            // Convert Hz to MHz if values look like raw Hz (> 100_000).
            if x > 100_000.0 {
                x /= 1e6;
            }
            pts.push([x, y]);
        }
    }
    pts
}
