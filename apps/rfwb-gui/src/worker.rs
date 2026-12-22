//! Background NNG REQ/REP and PUB/SUB worker threads for non-blocking `egui` interaction.

use std::fs;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::Arc;
use std::thread;
use std::time::Duration;

use rfwb_bus::{EventSubscriber, RpcClient};
use rfwb_proto::analysis::{MarkerConfig, MarkerMode};
use rfwb_proto::topics;
use rfwb_proto::units::DisplayUnit;
use rfwb_proto::v1::{
    rpc_request::Command, rpc_response::Result as RpcResult, stream_event, CaptureScreenRequest,
    ClearDeviceMarkersRequest, ConfigureSignalGenRequest, ConnectDeviceRequest,
    DeviceMarkerAction, DeviceStateEvent, DeviceSummary, DisconnectDeviceRequest,
    GetDeviceInfoRequest, GetDeviceInfoResponse, GetSignalGenStatusRequest,
    GetStreamStatusRequest, GetSweepRequest, InstrumentKind, ListDevicesRequest,
    ListPortsRequest, ModulationType, OperatingMode, PingRequest, PortDescriptor,
    RawCommandRequest, ScanRequest, SetAttenuationRequest, SetCalOutputRequest,
    SetDeviceMarkerRequest, SetExtGainRequest, SetLevelUnitRequest, SetLnaRequest,
    SetOperatingModeRequest, SetRbwRequest, SetRemoteUiRequest, SetRfOutputRequest,
    SetSweepRequest, SignalGenStatus, StartStreamRequest, StopStreamRequest, StorageDeleteRequest,
    StorageFileEntry, StorageListRequest, StorageReadRequest, StreamStatus, SweepConfig,
    SweepFrame,
};

#[derive(Debug)]
pub enum GuiCommand {
    RefreshOverview {
        selected_device: String,
    },
    ConnectPort {
        port_path: String,
        device_id: String,
    },
    DisconnectDevice {
        device_id: String,
    },
    SetSweep {
        device_id: String,
        start_hz: u64,
        stop_hz: u64,
        points: u32,
    },
    SingleScan {
        device_id: String,
        start_hz: u64,
        stop_hz: u64,
        points: u32,
    },
    StartStream {
        device_id: String,
        start_hz: u64,
        stop_hz: u64,
        points: u32,
        interval_ms: u32,
    },
    StopStream {
        device_id: String,
    },
    SetLna {
        device_id: String,
        enabled: bool,
    },
    SetAttenuation {
        device_id: String,
        auto_mode: bool,
        db: u32,
    },
    SetRbw {
        device_id: String,
        auto_mode: bool,
        rbw_khz: f32,
    },
    SetRemoteUi {
        device_id: String,
        ui_enabled: bool,
        banner: String,
    },
    SetLevelUnit {
        device_id: String,
        unit: DisplayUnit,
    },
    SetExtGain {
        device_id: String,
        ext_gain_db: f32,
    },
    SyncMarkersToDevice {
        device_id: String,
        markers: Vec<MarkerConfig>,
    },
    SetOperatingMode {
        device_id: String,
        mode: OperatingMode,
    },
    ConfigureSignalGen {
        device_id: String,
        frequency_hz: u64,
        level_dbm: f32,
        modulation: ModulationType,
        mod_freq_hz: u32,
        am_depth_percent: u32,
        fm_deviation_hz: u32,
    },
    SetRfOutput {
        device_id: String,
        enabled: bool,
    },
    SetCalOutput {
        device_id: String,
        frequency_mhz: u32,
    },
    ListSd {
        device_id: String,
        pattern: String,
    },
    PreviewSdFile {
        device_id: String,
        filename: String,
    },
    DownloadSdFile {
        device_id: String,
        filename: String,
        dest_path: PathBuf,
    },
    DeleteSdFile {
        device_id: String,
        filename: String,
    },
    CaptureScreen {
        device_id: String,
    },
    RawConsole {
        device_id: String,
        command: String,
    },
}

#[derive(Debug)]
pub struct OverviewSnapshot {
    pub daemon_version: String,
    pub ports: Vec<PortDescriptor>,
    pub devices: Vec<DeviceSummary>,
    pub active_info: Option<GetDeviceInfoResponse>,
    pub sweep: Option<SweepConfig>,
    pub stream: Option<StreamStatus>,
    pub siggen: Option<SignalGenStatus>,
}

#[derive(Debug)]
pub enum GuiEvent {
    DaemonOffline(String),
    Overview(OverviewSnapshot),
    DeviceConnected(DeviceSummary),
    DeviceDisconnected(String),
    SweepUpdated(SweepConfig),
    StreamStatusUpdated(StreamStatus),
    SigGenUpdated(SignalGenStatus),
    SweepFrameReceived(SweepFrame),
    DeviceStateReceived(DeviceStateEvent),
    ExtGainUpdated(f32),
    SdFilesListed(Vec<StorageFileEntry>),
    SdFilePreview {
        filename: String,
        data: Vec<u8>,
    },
    SdFileSaved {
        filename: String,
        dest_path: PathBuf,
        bytes: usize,
    },
    ScreenCaptured {
        width: u32,
        height: u32,
        rgb888: Vec<u8>,
    },
    ConsoleReply {
        command: String,
        output: String,
        ui_resumed: bool,
    },
    StatusNotice(String),
    Error(String),
}

pub struct BackendBridge {
    pub cmd_tx: Sender<GuiCommand>,
    pub evt_rx: Receiver<GuiEvent>,
    shutdown: Arc<AtomicBool>,
}

impl BackendBridge {
    pub fn spawn(rpc_url: String, pub_url: String, ctx: egui::Context) -> Self {
        let (cmd_tx, cmd_rx) = mpsc::channel::<GuiCommand>();
        let (evt_tx, evt_rx) = mpsc::channel::<GuiEvent>();
        let shutdown = Arc::new(AtomicBool::new(false));

        // 1. Spawn NNG REQ/REP RPC worker thread
        let evt_rpc = evt_tx.clone();
        let ctx_rpc = ctx.clone();
        let shutdown_rpc = shutdown.clone();
        thread::Builder::new()
            .name("rfwb-gui-rpc".into())
            .spawn(move || rpc_worker_loop(rpc_url, cmd_rx, evt_rpc, ctx_rpc, shutdown_rpc))
            .expect("failed spawning GUI RPC thread");

        // 2. Spawn NNG PUB/SUB live telemetry subscriber thread
        let shutdown_sub = shutdown.clone();
        thread::Builder::new()
            .name("rfwb-gui-sub".into())
            .spawn(move || sub_worker_loop(pub_url, evt_tx, ctx, shutdown_sub))
            .expect("failed spawning GUI SUB thread");

        Self {
            cmd_tx,
            evt_rx,
            shutdown,
        }
    }

    pub fn send(&self, cmd: GuiCommand) {
        let _ = self.cmd_tx.send(cmd);
    }
}

impl Drop for BackendBridge {
    fn drop(&mut self) {
        self.shutdown.store(true, Ordering::Relaxed);
    }
}

fn send_event(tx: &Sender<GuiEvent>, ctx: &egui::Context, ev: GuiEvent) {
    if tx.send(ev).is_ok() {
        ctx.request_repaint();
    }
}

fn rpc_worker_loop(
    rpc_url: String,
    cmd_rx: Receiver<GuiCommand>,
    evt_tx: Sender<GuiEvent>,
    ctx: egui::Context,
    shutdown: Arc<AtomicBool>,
) {
    let mut client_opt: Option<RpcClient> = None;

    while !shutdown.load(Ordering::Relaxed) {
        let Ok(cmd) = cmd_rx.recv_timeout(Duration::from_millis(250)) else {
            continue;
        };

        if client_opt.is_none() {
            match RpcClient::connect(&rpc_url, Some(Duration::from_secs(45))) {
                Ok(c) => client_opt = Some(c),
                Err(e) => {
                    send_event(
                        &evt_tx,
                        &ctx,
                        GuiEvent::DaemonOffline(format!(
                            "Cannot reach rfwbd at {rpc_url}: {e}"
                        )),
                    );
                    continue;
                }
            }
        }

        let client = client_opt.as_ref().unwrap();
        if let Err(err_msg) = execute_gui_cmd(client, cmd, &evt_tx, &ctx) {
            // If transport failed, drop cached socket so next request re-dials cleanly.
            if err_msg.contains("NNG transport error") {
                client_opt = None;
                send_event(&evt_tx, &ctx, GuiEvent::DaemonOffline(err_msg));
            } else {
                send_event(&evt_tx, &ctx, GuiEvent::Error(err_msg));
            }
        }
    }
}

fn execute_gui_cmd(
    client: &RpcClient,
    cmd: GuiCommand,
    evt_tx: &Sender<GuiEvent>,
    ctx: &egui::Context,
) -> Result<(), String> {
    match cmd {
        GuiCommand::RefreshOverview { selected_device } => {
            let daemon_version = match client
                .call(Command::Ping(PingRequest {}))
                .map_err(|e| e.to_string())?
            {
                RpcResult::Ping(p) => p.daemon_version,
                _ => String::new(),
            };

            let ports = match client
                .call(Command::ListPorts(ListPortsRequest {
                    include_unknown: false,
                }))
                .map_err(|e| e.to_string())?
            {
                RpcResult::ListPorts(p) => p.ports,
                _ => Vec::new(),
            };

            let devices = match client
                .call(Command::ListDevices(ListDevicesRequest {}))
                .map_err(|e| e.to_string())?
            {
                RpcResult::ListDevices(d) => d.devices,
                _ => Vec::new(),
            };

            let target_id = if !selected_device.is_empty()
                && devices.iter().any(|d| d.device_id == selected_device)
            {
                Some(selected_device)
            } else {
                devices.first().map(|d| d.device_id.clone())
            };

            let mut active_info = None;
            let mut sweep = None;
            let mut stream = None;
            let mut siggen = None;

            if let Some(id) = target_id {
                if let Ok(RpcResult::GetDeviceInfo(inf)) = client.call(Command::GetDeviceInfo(
                    GetDeviceInfoRequest {
                        device_id: id.clone(),
                    },
                )) {
                    active_info = Some(inf);
                }
                if let Ok(RpcResult::GetStreamStatus(st)) = client.call(Command::GetStreamStatus(
                    GetStreamStatusRequest {
                        device_id: id.clone(),
                    },
                )) {
                    stream = st.status;
                }
                if let Ok(RpcResult::GetSignalGenStatus(sg)) = client.call(
                    Command::GetSignalGenStatus(GetSignalGenStatusRequest {
                        device_id: id.clone(),
                    }),
                ) {
                    siggen = sg.status;
                }
                // Only query `sweep` over serial when background stream isn't already busy or RF output isn't active.
                let is_streaming = stream.as_ref().is_some_and(|s| s.active);
                let is_rf_on = siggen.as_ref().is_some_and(|s| s.rf_output_enabled);
                if !is_streaming && !is_rf_on {
                    if let Ok(RpcResult::GetSweep(sw)) =
                        client.call(Command::GetSweep(GetSweepRequest { device_id: id }))
                    {
                        sweep = sw.sweep;
                    }
                }
            }

            send_event(
                evt_tx,
                ctx,
                GuiEvent::Overview(OverviewSnapshot {
                    daemon_version,
                    ports,
                    devices,
                    active_info,
                    sweep,
                    stream,
                    siggen,
                }),
            );
        }

        GuiCommand::ConnectPort {
            port_path,
            device_id,
        } => {
            if let RpcResult::ConnectDevice(resp) = client
                .call(Command::ConnectDevice(ConnectDeviceRequest {
                    device_id,
                    port_path,
                    kind: InstrumentKind::Unspecified as i32,
                }))
                .map_err(|e| e.to_string())?
            {
                if let Some(dev) = resp.device {
                    send_event(evt_tx, ctx, GuiEvent::DeviceConnected(dev));
                }
            }
        }

        GuiCommand::DisconnectDevice { device_id } => {
            if let RpcResult::DisconnectDevice(resp) = client
                .call(Command::DisconnectDevice(DisconnectDeviceRequest {
                    device_id,
                }))
                .map_err(|e| e.to_string())?
            {
                send_event(evt_tx, ctx, GuiEvent::DeviceDisconnected(resp.device_id));
            }
        }

        GuiCommand::SetSweep {
            device_id,
            start_hz,
            stop_hz,
            points,
        } => {
            if let RpcResult::SetSweep(resp) = client
                .call(Command::SetSweep(SetSweepRequest {
                    device_id,
                    start_hz,
                    stop_hz,
                    points,
                }))
                .map_err(|e| e.to_string())?
            {
                if let Some(sw) = resp.sweep {
                    send_event(evt_tx, ctx, GuiEvent::SweepUpdated(sw));
                }
            }
        }

        GuiCommand::SingleScan {
            device_id,
            start_hz,
            stop_hz,
            points,
        } => {
            if let RpcResult::Scan(resp) = client
                .call(Command::Scan(ScanRequest {
                    device_id,
                    start_hz,
                    stop_hz,
                    points,
                    publish_stream: true,
                }))
                .map_err(|e| e.to_string())?
            {
                if let Some(frame) = resp.sweep {
                    send_event(evt_tx, ctx, GuiEvent::SweepFrameReceived(frame));
                }
            }
        }

        GuiCommand::StartStream {
            device_id,
            start_hz,
            stop_hz,
            points,
            interval_ms,
        } => {
            if let RpcResult::StartStream(resp) = client
                .call(Command::StartStream(StartStreamRequest {
                    device_id,
                    start_hz,
                    stop_hz,
                    points,
                    interval_ms,
                }))
                .map_err(|e| e.to_string())?
            {
                if let Some(st) = resp.status {
                    send_event(evt_tx, ctx, GuiEvent::StreamStatusUpdated(st));
                }
            }
        }

        GuiCommand::StopStream { device_id } => {
            if let RpcResult::StopStream(resp) = client
                .call(Command::StopStream(StopStreamRequest { device_id }))
                .map_err(|e| e.to_string())?
            {
                if let Some(st) = resp.status {
                    send_event(evt_tx, ctx, GuiEvent::StreamStatusUpdated(st));
                }
            }
        }

        GuiCommand::SetLna { device_id, enabled } => {
            client
                .call(Command::SetLna(SetLnaRequest { device_id, enabled }))
                .map_err(|e| e.to_string())?;
            send_event(
                evt_tx,
                ctx,
                GuiEvent::StatusNotice(format!(
                    "20 dB LNA {}",
                    if enabled { "enabled" } else { "disabled" }
                )),
            );
        }

        GuiCommand::SetAttenuation {
            device_id,
            auto_mode,
            db,
        } => {
            client
                .call(Command::SetAttenuation(SetAttenuationRequest {
                    device_id,
                    auto_mode,
                    attenuation_db: db,
                }))
                .map_err(|e| e.to_string())?;
            send_event(
                evt_tx,
                ctx,
                GuiEvent::StatusNotice(if auto_mode {
                    "Attenuator set to AUTO".into()
                } else {
                    format!("Attenuator set to {db} dB")
                }),
            );
        }

        GuiCommand::SetRbw {
            device_id,
            auto_mode,
            rbw_khz,
        } => {
            client
                .call(Command::SetRbw(SetRbwRequest {
                    device_id,
                    auto_mode,
                    rbw_khz,
                }))
                .map_err(|e| e.to_string())?;
            send_event(
                evt_tx,
                ctx,
                GuiEvent::StatusNotice(if auto_mode {
                    "RBW set to AUTO".into()
                } else {
                    format!("RBW set to {rbw_khz} kHz")
                }),
            );
        }

        GuiCommand::SetRemoteUi {
            device_id,
            ui_enabled,
            banner,
        } => {
            client
                .call(Command::SetRemoteUi(SetRemoteUiRequest {
                    device_id,
                    ui_enabled,
                    banner_text: banner,
                }))
                .map_err(|e| e.to_string())?;
            send_event(
                evt_tx,
                ctx,
                GuiEvent::StatusNotice(if ui_enabled {
                    "Device LCD screen drawing enabled".into()
                } else {
                    "Fast remote mode enabled (device LCD drawing off)".into()
                }),
            );
        }

        GuiCommand::SetLevelUnit { device_id, unit } => {
            client
                .call(Command::SetLevelUnit(SetLevelUnitRequest {
                    device_id,
                    unit: unit.to_proto() as i32,
                }))
                .map_err(|e| e.to_string())?;
            send_event(
                evt_tx,
                ctx,
                GuiEvent::StatusNotice(format!(
                    "Display unit set to {} (synced `trace {}` to device)",
                    unit,
                    unit.tinysa_trace_word()
                )),
            );
        }

        GuiCommand::SetExtGain {
            device_id,
            ext_gain_db,
        } => {
            if let RpcResult::SetExtGain(resp) = client
                .call(Command::SetExtGain(SetExtGainRequest {
                    device_id,
                    ext_gain_db,
                }))
                .map_err(|e| e.to_string())?
            {
                send_event(evt_tx, ctx, GuiEvent::ExtGainUpdated(resp.ext_gain_db));
            }
        }

        GuiCommand::SyncMarkersToDevice { device_id, markers } => {
            client
                .call(Command::ClearDeviceMarkers(ClearDeviceMarkersRequest {
                    device_id: device_id.clone(),
                }))
                .map_err(|e| e.to_string())?;

            let mut synced = 0usize;
            for m in markers.iter().filter(|m| m.enabled) {
                let id = m.id as u32;
                let (action, freq_hz) = match m.mode {
                    MarkerMode::PeakTrack => (DeviceMarkerAction::Peak, 0),
                    MarkerMode::Normal | MarkerMode::MinTrack => {
                        (DeviceMarkerAction::SetFreq, m.target_freq_hz)
                    }
                };
                client
                    .call(Command::SetDeviceMarker(SetDeviceMarkerRequest {
                        device_id: device_id.clone(),
                        marker_id: id,
                        action: action as i32,
                        frequency_hz: freq_hz,
                        flag_enabled: false,
                        delta_ref_id: 0,
                    }))
                    .map_err(|e| e.to_string())?;

                if m.mode == MarkerMode::PeakTrack {
                    let _ = client.call(Command::SetDeviceMarker(SetDeviceMarkerRequest {
                        device_id: device_id.clone(),
                        marker_id: id,
                        action: DeviceMarkerAction::Tracking as i32,
                        frequency_hz: 0,
                        flag_enabled: true,
                        delta_ref_id: 0,
                    }));
                }
                if m.noise_marker {
                    let _ = client.call(Command::SetDeviceMarker(SetDeviceMarkerRequest {
                        device_id: device_id.clone(),
                        marker_id: id,
                        action: DeviceMarkerAction::Noise as i32,
                        frequency_hz: 0,
                        flag_enabled: true,
                        delta_ref_id: 0,
                    }));
                }
                if let Some(ref_id) = m.delta_ref_id {
                    let _ = client.call(Command::SetDeviceMarker(SetDeviceMarkerRequest {
                        device_id: device_id.clone(),
                        marker_id: id,
                        action: DeviceMarkerAction::Delta as i32,
                        frequency_hz: 0,
                        flag_enabled: false,
                        delta_ref_id: ref_id as u32,
                    }));
                }
                synced += 1;
            }
            send_event(
                evt_tx,
                ctx,
                GuiEvent::StatusNotice(format!(
                    "Synced {synced} marker(s) to TinySA LCD"
                )),
            );
        }

        GuiCommand::SetOperatingMode { device_id, mode } => {
            if let RpcResult::SetOperatingMode(resp) = client
                .call(Command::SetOperatingMode(SetOperatingModeRequest {
                    device_id,
                    mode: mode as i32,
                }))
                .map_err(|e| e.to_string())?
            {
                if let Some(st) = resp.status {
                    send_event(evt_tx, ctx, GuiEvent::SigGenUpdated(st));
                }
            }
        }

        GuiCommand::ConfigureSignalGen {
            device_id,
            frequency_hz,
            level_dbm,
            modulation,
            mod_freq_hz,
            am_depth_percent,
            fm_deviation_hz,
        } => {
            if let RpcResult::ConfigureSignalGen(resp) = client
                .call(Command::ConfigureSignalGen(ConfigureSignalGenRequest {
                    device_id,
                    frequency_hz,
                    level_dbm,
                    modulation: modulation as i32,
                    mod_freq_hz,
                    am_depth_percent,
                    fm_deviation_hz,
                }))
                .map_err(|e| e.to_string())?
            {
                if let Some(st) = resp.status {
                    send_event(evt_tx, ctx, GuiEvent::SigGenUpdated(st));
                }
            }
        }

        GuiCommand::SetRfOutput { device_id, enabled } => {
            if let RpcResult::SetRfOutput(resp) = client
                .call(Command::SetRfOutput(SetRfOutputRequest {
                    device_id,
                    enabled,
                }))
                .map_err(|e| e.to_string())?
            {
                if let Some(st) = resp.status {
                    send_event(evt_tx, ctx, GuiEvent::SigGenUpdated(st));
                }
            }
        }

        GuiCommand::SetCalOutput {
            device_id,
            frequency_mhz,
        } => {
            if let RpcResult::SetCalOutput(resp) = client
                .call(Command::SetCalOutput(SetCalOutputRequest {
                    device_id,
                    frequency_mhz,
                }))
                .map_err(|e| e.to_string())?
            {
                if let Some(st) = resp.status {
                    send_event(evt_tx, ctx, GuiEvent::SigGenUpdated(st));
                }
            }
        }

        GuiCommand::ListSd { device_id, pattern } => {
            if let RpcResult::StorageList(resp) = client
                .call(Command::StorageList(StorageListRequest {
                    device_id,
                    pattern,
                }))
                .map_err(|e| e.to_string())?
            {
                send_event(evt_tx, ctx, GuiEvent::SdFilesListed(resp.files));
            }
        }

        GuiCommand::PreviewSdFile {
            device_id,
            filename,
        } => {
            if let RpcResult::StorageRead(resp) = client
                .call(Command::StorageRead(StorageReadRequest {
                    device_id,
                    filename,
                }))
                .map_err(|e| e.to_string())?
            {
                send_event(
                    evt_tx,
                    ctx,
                    GuiEvent::SdFilePreview {
                        filename: resp.filename,
                        data: resp.data,
                    },
                );
            }
        }

        GuiCommand::DownloadSdFile {
            device_id,
            filename,
            dest_path,
        } => {
            if let RpcResult::StorageRead(resp) = client
                .call(Command::StorageRead(StorageReadRequest {
                    device_id,
                    filename,
                }))
                .map_err(|e| e.to_string())?
            {
                if let Some(parent) = dest_path.parent() {
                    if !parent.as_os_str().is_empty() {
                        fs::create_dir_all(parent).map_err(|e| e.to_string())?;
                    }
                }
                fs::write(&dest_path, &resp.data).map_err(|e| e.to_string())?;
                send_event(
                    evt_tx,
                    ctx,
                    GuiEvent::SdFileSaved {
                        filename: resp.filename,
                        dest_path,
                        bytes: resp.data.len(),
                    },
                );
            }
        }

        GuiCommand::DeleteSdFile {
            device_id,
            filename,
        } => {
            if let RpcResult::StorageDelete(resp) = client
                .call(Command::StorageDelete(StorageDeleteRequest {
                    device_id: device_id.clone(),
                    filename: filename.clone(),
                }))
                .map_err(|e| e.to_string())?
            {
                send_event(
                    evt_tx,
                    ctx,
                    GuiEvent::StatusNotice(format!(
                        "SD delete '{filename}': {}",
                        resp.raw_reply
                    )),
                );
                // Refresh listing immediately after delete.
                if let Ok(RpcResult::StorageList(ls)) =
                    client.call(Command::StorageList(StorageListRequest {
                        device_id,
                        pattern: String::new(),
                    }))
                {
                    send_event(evt_tx, ctx, GuiEvent::SdFilesListed(ls.files));
                }
            }
        }

        GuiCommand::CaptureScreen { device_id } => {
            if let RpcResult::CaptureScreen(cap) = client
                .call(Command::CaptureScreen(CaptureScreenRequest { device_id }))
                .map_err(|e| e.to_string())?
            {
                send_event(
                    evt_tx,
                    ctx,
                    GuiEvent::ScreenCaptured {
                        width: cap.width,
                        height: cap.height,
                        rgb888: cap.pixels,
                    },
                );
            }
        }

        GuiCommand::RawConsole { device_id, command } => {
            if let RpcResult::RawCommand(resp) = client
                .call(Command::RawCommand(RawCommandRequest {
                    device_id,
                    command: command.clone(),
                }))
                .map_err(|e| e.to_string())?
            {
                send_event(
                    evt_tx,
                    ctx,
                    GuiEvent::ConsoleReply {
                        command,
                        output: resp.output,
                        ui_resumed: resp.ui_resumed,
                    },
                );
            }
        }
    }

    Ok(())
}

fn sub_worker_loop(
    pub_url: String,
    evt_tx: Sender<GuiEvent>,
    ctx: egui::Context,
    shutdown: Arc<AtomicBool>,
) {
    let mut sub_opt: Option<EventSubscriber> = None;

    while !shutdown.load(Ordering::Relaxed) {
        if sub_opt.is_none() {
            match EventSubscriber::connect(
                &pub_url,
                topics::ROOT_PREFIX,
                Some(Duration::from_millis(200)),
            ) {
                Ok(s) => sub_opt = Some(s),
                Err(_) => {
                    thread::sleep(Duration::from_millis(500));
                    continue;
                }
            }
        }

        let sub = sub_opt.as_ref().unwrap();
        match sub.recv() {
            Ok(Some((_topic, ev))) => match ev.payload {
                Some(stream_event::Payload::Sweep(frame)) => {
                    send_event(&evt_tx, &ctx, GuiEvent::SweepFrameReceived(frame));
                }
                Some(stream_event::Payload::DeviceState(state)) => {
                    send_event(&evt_tx, &ctx, GuiEvent::DeviceStateReceived(state));
                }
                None => {}
            },
            Ok(None) => {}
            Err(_) => {
                sub_opt = None;
                thread::sleep(Duration::from_millis(300));
            }
        }
    }
}
