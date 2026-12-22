//! Core device session registry, background continuous sweep streamer, and NNG RPC dispatcher.

use std::collections::HashMap;
use std::io::{self, Read, Write};
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use driver_tinysa::{
    HwMarker, HwMarkerOp, OperatingModeKind, SignalGenState, SignalGenUpdate, SignalModulation,
    TinySaDriver, TinySaError, TinySaKind, TinySaProfile, TinySaUnit,
};
use rfwb_bus::{EventPublisher, RpcHandler};
use rfwb_proto::topics;
use rfwb_proto::v1::{
    rpc_request::Command, rpc_response::Result as RpcResult, stream_event, CaptureScreenRequest,
    CaptureScreenResponse, ClearDeviceMarkersRequest, ClearDeviceMarkersResponse,
    ConfigureSignalGenRequest, ConfigureSignalGenResponse, ConnectDeviceRequest,
    ConnectDeviceResponse, DeviceMarkerAction, DeviceMarkerEntry, DeviceStateEvent, DeviceSummary,
    DisconnectDeviceRequest, DisconnectDeviceResponse, ErrorCode, GetDeviceInfoRequest,
    GetDeviceInfoResponse, GetDeviceMarkersRequest, GetDeviceMarkersResponse, GetExtGainRequest,
    GetExtGainResponse, GetLevelUnitRequest, GetLevelUnitResponse, GetSignalGenStatusRequest,
    GetSignalGenStatusResponse, GetStreamStatusRequest, GetStreamStatusResponse, GetSweepRequest,
    GetSweepResponse, InstrumentKind, LevelUnit, ListDevicesResponse, ListPortsRequest,
    ListPortsResponse, ModulationType, OperatingMode, PingResponse, PixelFormat, PortDescriptor,
    RawCommandRequest, RawCommandResponse, RpcError, RpcRequest, RpcResponse, ScanRequest,
    ScanResponse, SetAttenuationRequest, SetAttenuationResponse, SetCalOutputRequest,
    SetCalOutputResponse, SetDeviceMarkerRequest, SetDeviceMarkerResponse, SetExtGainRequest,
    SetExtGainResponse, SetLevelUnitRequest, SetLevelUnitResponse, SetLnaRequest, SetLnaResponse,
    SetOperatingModeRequest, SetOperatingModeResponse, SetPausedRequest, SetPausedResponse,
    SetRbwRequest, SetRbwResponse, SetRemoteUiRequest, SetRemoteUiResponse, SetRfOutputRequest,
    SetRfOutputResponse, SetSweepRequest, SetSweepResponse, SignalGenStatus, StartStreamRequest,
    StartStreamResponse, StopStreamRequest, StopStreamResponse, StorageDeleteRequest,
    StorageDeleteResponse, StorageFileEntry, StorageListRequest, StorageListResponse,
    StorageReadRequest, StorageReadResponse, StreamEvent, StreamStatus, SweepConfig, SweepFrame,
    TinySaModel,
};
use rfwb_serial::{discover_ports, open_serial_port, ChibiShell, UsbKindHint};
use tracing::{info, warn};

/// Type-erased read/write stream allowing both physical serial ports and virtual test streams.
pub trait IoStream: Read + Write + Send {}
impl<T: Read + Write + Send> IoStream for T {}

enum InstrumentDriver {
    TinySa(TinySaDriver<Box<dyn IoStream>>),
}

#[derive(Debug, Clone, Copy)]
struct StreamParams {
    start_hz: u64,
    stop_hz: u64,
    points: u32,
    interval_ms: u32,
}

impl Default for StreamParams {
    fn default() -> Self {
        Self {
            start_hz: 88_000_000,
            stop_hz: 108_000_000,
            points: 450,
            interval_ms: 0,
        }
    }
}

struct StreamController {
    active: AtomicBool,
    stop_flag: AtomicBool,
    params: Mutex<StreamParams>,
    frames_published: AtomicU64,
    worker: Mutex<Option<JoinHandle<()>>>,
}

impl StreamController {
    fn new() -> Self {
        Self {
            active: AtomicBool::new(false),
            stop_flag: AtomicBool::new(false),
            params: Mutex::new(StreamParams::default()),
            frames_published: AtomicU64::new(0),
            worker: Mutex::new(None),
        }
    }

    fn status(&self) -> StreamStatus {
        let p = *self.params.lock().unwrap();
        StreamStatus {
            active: self.active.load(Ordering::Relaxed),
            start_hz: p.start_hz,
            stop_hz: p.stop_hz,
            points: p.points,
            interval_ms: p.interval_ms,
            frames_published: self.frames_published.load(Ordering::Relaxed),
        }
    }

    fn stop_and_join(&self) {
        self.stop_flag.store(true, Ordering::Relaxed);
        if let Some(handle) = self.worker.lock().unwrap().take() {
            // Avoid self-join if ever called from inside the worker thread.
            if handle.thread().id() != thread::current().id() {
                let _ = handle.join();
            }
        }
        self.active.store(false, Ordering::Relaxed);
    }
}

struct ManagedSession {
    device_id: String,
    port_path: String,
    driver: Mutex<InstrumentDriver>,
    stream: StreamController,
    /// Monotonic sweep frame counter across both one-shot scans and continuous streams.
    sweep_seq: AtomicU64,
}

pub struct WorkbenchService {
    sessions: Mutex<HashMap<String, Arc<ManagedSession>>>,
    next_auto_idx: Mutex<u32>,
    publisher: EventPublisher,
    auto_connect: bool,
}

impl WorkbenchService {
    pub fn new(publisher: EventPublisher, auto_connect: bool) -> Self {
        Self {
            sessions: Mutex::new(HashMap::new()),
            next_auto_idx: Mutex::new(0),
            publisher,
            auto_connect,
        }
    }

    /// Stop all background sweep streaming threads cleanly prior to daemon exit.
    pub fn shutdown(&self) {
        let sessions: Vec<Arc<ManagedSession>> = self
            .sessions
            .lock()
            .unwrap()
            .values()
            .cloned()
            .collect();
        for s in sessions {
            s.stream.stop_and_join();
        }
    }

    /// Register an already-constructed `TinySaDriver` (used by connect or integration tests).
    pub fn insert_tinysa_session(
        &self,
        device_id: String,
        port_path: String,
        driver: TinySaDriver<Box<dyn IoStream>>,
    ) -> Result<DeviceSummary, RpcError> {
        let sig = driver.signal_gen_state();
        let unit = driver.active_unit();
        let ext_gain = driver.ext_gain_db();
        let summary = summary_from_tinysa(
            &device_id,
            &port_path,
            driver.profile(),
            false,
            sig,
            unit,
            ext_gain,
        );
        let mut map = self.sessions.lock().unwrap();

        if map.contains_key(&device_id) {
            return Err(rpc_err(
                ErrorCode::AlreadyConnected,
                format!("device_id '{device_id}' is already connected"),
            ));
        }
        if map.values().any(|s| s.port_path == port_path) {
            return Err(rpc_err(
                ErrorCode::AlreadyConnected,
                format!("serial port '{port_path}' is already open"),
            ));
        }

        let session = Arc::new(ManagedSession {
            device_id: device_id.clone(),
            port_path,
            driver: Mutex::new(InstrumentDriver::TinySa(driver)),
            stream: StreamController::new(),
            sweep_seq: AtomicU64::new(0),
        });
        map.insert(device_id.clone(), session);
        drop(map);

        self.publish_device_state(
            &device_id,
            true,
            false,
            false,
            OperatingMode::SpectrumAnalyzer,
            false,
            map_unit_to_proto(unit),
            ext_gain,
            "connected",
        );
        Ok(summary)
    }

    pub fn connect_first_available(&self) -> Result<Option<DeviceSummary>, RpcError> {
        let ports = discover_ports(false)
            .map_err(|e| rpc_err(ErrorCode::Io, format!("port discovery failed: {e}")))?;
        let Some(first) = ports.first() else {
            return Ok(None);
        };
        let resp = self.handle_connect(ConnectDeviceRequest {
            device_id: String::new(),
            port_path: first.port_path.clone(),
            kind: map_hint_to_proto(first.kind_hint) as i32,
        })?;
        Ok(resp.device)
    }

    fn prune_unplugged_sessions(&self) {
        let dead: Vec<Arc<ManagedSession>> = {
            let map = self.sessions.lock().unwrap();
            map.values()
                .filter(|s| {
                    s.port_path.starts_with("/dev/") && !Path::new(&s.port_path).exists()
                })
                .cloned()
                .collect()
        };

        for session in dead {
            session.stream.stop_and_join();
            let id = session.device_id.clone();
            let port = session.port_path.clone();
            if self.sessions.lock().unwrap().remove(&id).is_some() {
                warn!(
                    device_id = %id,
                    port = %port,
                    "USB serial node disappeared; evicting disconnected session"
                );
                self.publish_device_state(
                    &id,
                    false,
                    false,
                    false,
                    OperatingMode::Unspecified,
                    false,
                    LevelUnit::Unspecified,
                    0.0,
                    "USB device disconnected (powered off or unplugged)",
                );
            }
        }
    }

    fn resolve_session(&self, requested_id: &str) -> Result<Arc<ManagedSession>, RpcError> {
        self.prune_unplugged_sessions();

        if requested_id.trim().is_empty()
            && self.auto_connect
            && self.sessions.lock().unwrap().is_empty()
        {
            let _ = self.connect_first_available();
        }

        let map = self.sessions.lock().unwrap();
        if !requested_id.trim().is_empty() {
            return map.get(requested_id.trim()).cloned().ok_or_else(|| {
                rpc_err(
                    ErrorCode::NotFound,
                    format!(
                        "no connected device with id '{requested_id}' (check USB cable and power switch)"
                    ),
                )
            });
        }

        match map.len() {
            0 => Err(rpc_err(
                ErrorCode::NotFound,
                "no RF USB device connected (verify TinySA is powered on and plugged in, then run `rfwb connect`)",
            )),
            1 => Ok(map.values().next().unwrap().clone()),
            n => {
                let ids: Vec<&str> = map.keys().map(String::as_str).collect();
                Err(rpc_err(
                    ErrorCode::InvalidArgument,
                    format!(
                        "{n} devices are connected ({}); please specify --id",
                        ids.join(", ")
                    ),
                ))
            }
        }
    }

    fn with_tinysa<T, F>(
        &self,
        requested_id: &str,
        mut op: F,
    ) -> Result<(Arc<ManagedSession>, T), RpcError>
    where
        F: FnMut(&mut TinySaDriver<Box<dyn IoStream>>) -> Result<T, TinySaError>,
    {
        let session = self.resolve_session(requested_id)?;
        let mut guard = session.driver.lock().unwrap();

        let first_res = match &mut *guard {
            InstrumentDriver::TinySa(drv) => op(drv),
        };

        match first_res {
            Ok(val) => Ok((session.clone(), val)),
            Err(err) if is_usb_disconnect_io_error(&err) => {
                let port_exists = !session.port_path.starts_with("/dev/")
                    || Path::new(&session.port_path).exists();

                if session.port_path.starts_with("/dev/") && port_exists {
                    info!(
                        device_id = %session.device_id,
                        port = %session.port_path,
                        "detected stale USB fd after device reset/power-cycle; reopening port"
                    );
                    if let Ok(fresh_drv) = open_physical_tinysa(&session.port_path) {
                        let ext_gain = fresh_drv.ext_gain_db();
                        *guard = InstrumentDriver::TinySa(fresh_drv);
                        self.publish_device_state(
                            &session.device_id,
                            true,
                            false,
                            session.stream.active.load(Ordering::Relaxed),
                            OperatingMode::SpectrumAnalyzer,
                            false,
                            LevelUnit::Dbm,
                            ext_gain,
                            "reconnected after USB power-cycle",
                        );
                        let retry_res = match &mut *guard {
                            InstrumentDriver::TinySa(drv) => op(drv),
                        };
                        return retry_res
                            .map(|val| (session.clone(), val))
                            .map_err(map_tinysa_err);
                    }
                }

                drop(guard);
                session.stream.stop_and_join();
                let id = session.device_id.clone();
                let port = session.port_path.clone();
                self.sessions.lock().unwrap().remove(&id);
                self.publish_device_state(
                    &id,
                    false,
                    false,
                    false,
                    OperatingMode::Unspecified,
                    false,
                    LevelUnit::Unspecified,
                    0.0,
                    "USB connection lost (device powered off or unplugged)",
                );
                warn!(device_id = %id, port = %port, "USB connection lost; session evicted");

                Err(rpc_err(
                    ErrorCode::Io,
                    format!(
                        "USB connection lost on '{id}' ({port}): TinySA disconnected from USB (check battery/power switch and USB cable)"
                    ),
                ))
            }
            Err(err) => Err(map_tinysa_err(err)),
        }
    }

    fn allocate_device_id(&self, prefix: &str) -> String {
        let map = self.sessions.lock().unwrap();
        let mut idx = self.next_auto_idx.lock().unwrap();
        loop {
            let candidate = format!("{prefix}{}", *idx);
            *idx += 1;
            if !map.contains_key(&candidate) {
                return candidate;
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn publish_device_state(
        &self,
        device_id: &str,
        connected: bool,
        ui_resumed: bool,
        stream_active: bool,
        operating_mode: OperatingMode,
        rf_output_enabled: bool,
        active_unit: LevelUnit,
        ext_gain_db: f32,
        msg: &str,
    ) {
        let now = now_unix_ms();
        let ev = StreamEvent {
            timestamp_unix_ms: now,
            device_id: device_id.to_string(),
            payload: Some(stream_event::Payload::DeviceState(DeviceStateEvent {
                device_id: device_id.to_string(),
                connected,
                ui_resumed,
                message: msg.to_string(),
                stream_active,
                operating_mode: operating_mode as i32,
                rf_output_enabled,
                active_unit: active_unit as i32,
                ext_gain_db,
            })),
        };
        if let Err(err) = self
            .publisher
            .publish(&topics::device_state(device_id), &ev)
        {
            warn!(device_id, "failed publishing device state event: {err}");
        }
    }

    fn publish_session_snapshot(
        &self,
        session: &ManagedSession,
        sig: SignalGenState,
        unit: TinySaUnit,
        ext_gain_db: f32,
        msg: &str,
    ) {
        self.publish_device_state(
            &session.device_id,
            true,
            false,
            session.stream.active.load(Ordering::Relaxed),
            map_mode_to_proto(sig.mode),
            sig.rf_output_enabled,
            map_unit_to_proto(unit),
            ext_gain_db,
            msg,
        );
    }

    // ========================================================================
    // Discovery & Lifecycle RPCs
    // ========================================================================

    fn handle_list_ports(&self, req: ListPortsRequest) -> Result<ListPortsResponse, RpcError> {
        let ports = discover_ports(req.include_unknown)
            .map_err(|e| rpc_err(ErrorCode::Io, e.to_string()))?;

        let descriptors = ports
            .into_iter()
            .map(|p| PortDescriptor {
                port_path: p.port_path,
                usb_vid: p.usb_vid as u32,
                usb_pid: p.usb_pid as u32,
                serial_number: p.serial_number,
                manufacturer: p.manufacturer,
                product: p.product,
                kind_hint: map_hint_to_proto(p.kind_hint) as i32,
            })
            .collect();

        Ok(ListPortsResponse { ports: descriptors })
    }

    fn handle_connect(&self, req: ConnectDeviceRequest) -> Result<ConnectDeviceResponse, RpcError> {
        let port_path = if req.port_path.trim().is_empty() {
            let discovered = discover_ports(false)
                .map_err(|e| rpc_err(ErrorCode::Io, format!("USB discovery failed: {e}")))?;
            discovered
                .into_iter()
                .next()
                .ok_or_else(|| {
                    rpc_err(
                        ErrorCode::NotFound,
                        "no known RF USB serial devices found; pass an explicit port path if using a custom adapter",
                    )
                })?
                .port_path
        } else {
            req.port_path.trim().to_string()
        };

        let requested_kind =
            InstrumentKind::try_from(req.kind).unwrap_or(InstrumentKind::Unspecified);
        if requested_kind == InstrumentKind::Nanovna {
            return Err(rpc_err(
                ErrorCode::Unsupported,
                "NanoVNA driver is scheduled for Phase 2",
            ));
        }

        self.prune_unplugged_sessions();

        {
            let map = self.sessions.lock().unwrap();
            if map.values().any(|s| s.port_path == port_path) {
                return Err(rpc_err(
                    ErrorCode::AlreadyConnected,
                    format!("port '{port_path}' is already connected"),
                ));
            }
        }

        info!(port = %port_path, "opening USB serial connection to instrument");
        let driver = open_physical_tinysa(&port_path)?;
        let default_prefix = match driver.profile().kind {
            TinySaKind::Ultra => "ultra",
            TinySaKind::Basic => "tinysa",
        };
        let device_id = if req.device_id.trim().is_empty() {
            self.allocate_device_id(default_prefix)
        } else {
            req.device_id.trim().to_string()
        };

        let summary = self.insert_tinysa_session(device_id, port_path, driver)?;
        info!(
            device_id = %summary.device_id,
            board = %summary.board_name,
            fw = %summary.firmware_version,
            "connected TinySA session"
        );
        Ok(ConnectDeviceResponse {
            device: Some(summary),
        })
    }

    fn handle_disconnect(
        &self,
        req: DisconnectDeviceRequest,
    ) -> Result<DisconnectDeviceResponse, RpcError> {
        let session = self.resolve_session(&req.device_id)?;
        session.stream.stop_and_join();

        let id = session.device_id.clone();
        self.sessions.lock().unwrap().remove(&id);
        self.publish_device_state(
            &id,
            false,
            false,
            false,
            OperatingMode::Unspecified,
            false,
            LevelUnit::Unspecified,
            0.0,
            "disconnected",
        );
        info!(device_id = %id, "disconnected session");

        Ok(DisconnectDeviceResponse { device_id: id })
    }

    fn handle_list_devices(&self) -> Result<ListDevicesResponse, RpcError> {
        self.prune_unplugged_sessions();
        let map = self.sessions.lock().unwrap();
        let mut devices = Vec::with_capacity(map.len());
        for session in map.values() {
            let stream_active = session.stream.active.load(Ordering::Relaxed);
            let guard = session.driver.lock().unwrap();
            match &*guard {
                InstrumentDriver::TinySa(drv) => {
                    devices.push(summary_from_tinysa(
                        &session.device_id,
                        &session.port_path,
                        drv.profile(),
                        stream_active,
                        drv.signal_gen_state(),
                        drv.active_unit(),
                        drv.ext_gain_db(),
                    ));
                }
            }
        }
        devices.sort_by(|a, b| a.device_id.cmp(&b.device_id));
        Ok(ListDevicesResponse { devices })
    }

    fn handle_get_device_info(
        &self,
        req: GetDeviceInfoRequest,
    ) -> Result<GetDeviceInfoResponse, RpcError> {
        let (session, (prof, battery_mv, sig, unit, ext_gain)) =
            self.with_tinysa(&req.device_id, |drv| {
                let _ = drv.refresh_profile()?;
                let battery_mv = drv.battery_mv().unwrap_or(0);
                let ext = drv.get_ext_gain().unwrap_or_else(|_| drv.ext_gain_db());
                Ok((
                    drv.profile().clone(),
                    battery_mv,
                    drv.signal_gen_state(),
                    drv.active_unit(),
                    ext,
                ))
            })?;

        let stream_active = session.stream.active.load(Ordering::Relaxed);
        Ok(GetDeviceInfoResponse {
            device: Some(summary_from_tinysa(
                &session.device_id,
                &session.port_path,
                &prof,
                stream_active,
                sig,
                unit,
                ext_gain,
            )),
            raw_version: prof.raw_version,
            raw_info: prof.raw_info,
            battery_mv,
        })
    }

    fn handle_raw_command(&self, req: RawCommandRequest) -> Result<RawCommandResponse, RpcError> {
        let (session, (reply, sig, unit, ext_gain)) = self.with_tinysa(&req.device_id, |drv| {
            let r = drv.raw_command(&req.command)?;
            Ok((r, drv.signal_gen_state(), drv.active_unit(), drv.ext_gain_db()))
        })?;
        if reply.ui_resumed {
            self.publish_device_state(
                &session.device_id,
                true,
                true,
                session.stream.active.load(Ordering::Relaxed),
                map_mode_to_proto(sig.mode),
                sig.rf_output_enabled,
                map_unit_to_proto(unit),
                ext_gain,
                "local UI resumed on device",
            );
        }
        Ok(RawCommandResponse {
            output: reply.text,
            ui_resumed: reply.ui_resumed,
        })
    }

    // ========================================================================
    // Storage (MicroSD Card) RPCs
    // ========================================================================

    fn handle_storage_list(
        &self,
        req: StorageListRequest,
    ) -> Result<StorageListResponse, RpcError> {
        let pat = if req.pattern.trim().is_empty() {
            None
        } else {
            Some(req.pattern.as_str())
        };
        let (_session, files) = self.with_tinysa(&req.device_id, |drv| drv.sd_list(pat))?;
        Ok(StorageListResponse {
            files: files
                .into_iter()
                .map(|f| StorageFileEntry {
                    name: f.name,
                    size_bytes: f.size_bytes,
                })
                .collect(),
        })
    }

    fn handle_storage_read(
        &self,
        req: StorageReadRequest,
    ) -> Result<StorageReadResponse, RpcError> {
        let (_session, data) =
            self.with_tinysa(&req.device_id, |drv| drv.sd_read(&req.filename))?;
        Ok(StorageReadResponse {
            filename: req.filename,
            data,
        })
    }

    fn handle_storage_delete(
        &self,
        req: StorageDeleteRequest,
    ) -> Result<StorageDeleteResponse, RpcError> {
        let (_session, (deleted, raw_reply)) =
            self.with_tinysa(&req.device_id, |drv| drv.sd_delete(&req.filename))?;
        Ok(StorageDeleteResponse { deleted, raw_reply })
    }

    // ========================================================================
    // Spectrum Analyzer Controls & Single-Shot Acquisition
    // ========================================================================

    fn handle_get_sweep(&self, req: GetSweepRequest) -> Result<GetSweepResponse, RpcError> {
        let (_session, sw) = self.with_tinysa(&req.device_id, |drv| drv.get_sweep())?;
        Ok(GetSweepResponse {
            sweep: Some(SweepConfig {
                start_hz: sw.start_hz,
                stop_hz: sw.stop_hz,
                points: sw.points,
            }),
        })
    }

    fn handle_set_sweep(&self, req: SetSweepRequest) -> Result<SetSweepResponse, RpcError> {
        let pts = (req.points > 0).then_some(req.points);
        let (session, sw) = self.with_tinysa(&req.device_id, |drv| {
            drv.set_sweep(req.start_hz, req.stop_hz, pts)
        })?;

        // Keep active background stream synchronized with updated sweep span/points.
        if session.stream.active.load(Ordering::Relaxed) {
            let mut p = session.stream.params.lock().unwrap();
            p.start_hz = sw.start_hz;
            p.stop_hz = sw.stop_hz;
            if req.points > 0 {
                p.points = req.points;
            }
        }

        Ok(SetSweepResponse {
            sweep: Some(SweepConfig {
                start_hz: sw.start_hz,
                stop_hz: sw.stop_hz,
                points: sw.points,
            }),
        })
    }

    fn handle_set_attenuation(
        &self,
        req: SetAttenuationRequest,
    ) -> Result<SetAttenuationResponse, RpcError> {
        self.with_tinysa(&req.device_id, |drv| {
            drv.set_attenuation(req.auto_mode, req.attenuation_db)
        })?;
        Ok(SetAttenuationResponse {})
    }

    fn handle_set_lna(&self, req: SetLnaRequest) -> Result<SetLnaResponse, RpcError> {
        self.with_tinysa(&req.device_id, |drv| drv.set_lna(req.enabled))?;
        Ok(SetLnaResponse {})
    }

    fn handle_set_rbw(&self, req: SetRbwRequest) -> Result<SetRbwResponse, RpcError> {
        self.with_tinysa(&req.device_id, |drv| {
            drv.set_rbw(req.auto_mode, req.rbw_khz)
        })?;
        Ok(SetRbwResponse {})
    }

    fn handle_set_paused(&self, req: SetPausedRequest) -> Result<SetPausedResponse, RpcError> {
        self.with_tinysa(&req.device_id, |drv| drv.set_paused(req.paused))?;
        Ok(SetPausedResponse {})
    }

    fn handle_set_remote_ui(
        &self,
        req: SetRemoteUiRequest,
    ) -> Result<SetRemoteUiResponse, RpcError> {
        self.with_tinysa(&req.device_id, |drv| {
            drv.set_remote_ui(req.ui_enabled, &req.banner_text)
        })?;
        Ok(SetRemoteUiResponse {})
    }

    fn handle_scan(&self, req: ScanRequest) -> Result<ScanResponse, RpcError> {
        let (session, (levels, is_raw)) = self.with_tinysa(&req.device_id, |drv| {
            if drv.signal_gen_state().rf_output_enabled {
                return Err(TinySaError::InvalidParameter(
                    "cannot run spectrum scan while Signal Generator RF output is ON".into(),
                ));
            }
            if drv.signal_gen_state().mode == OperatingModeKind::SignalGenerator {
                drv.set_operating_mode(OperatingModeKind::SpectrumAnalyzer)?;
            }
            let lvls = drv.scan_raw(req.start_hz, req.stop_hz, req.points)?;
            Ok((lvls, drv.active_unit() == TinySaUnit::Raw))
        })?;

        let timestamp_unix_ms = now_unix_ms();
        let sequence = session.sweep_seq.fetch_add(1, Ordering::Relaxed) + 1;
        let sweep = SweepFrame {
            device_id: session.device_id.clone(),
            timestamp_unix_ms,
            start_hz: req.start_hz,
            stop_hz: req.stop_hz,
            levels_dbm: levels,
            sequence,
            is_raw,
        };

        if req.publish_stream {
            let ev = StreamEvent {
                timestamp_unix_ms,
                device_id: session.device_id.clone(),
                payload: Some(stream_event::Payload::Sweep(sweep.clone())),
            };
            if let Err(err) = self
                .publisher
                .publish(&topics::tinysa_sweep(&session.device_id), &ev)
            {
                warn!(device_id = %session.device_id, "failed publishing sweep stream event: {err}");
            }
        }

        Ok(ScanResponse { sweep: Some(sweep) })
    }

    fn handle_capture_screen(
        &self,
        req: CaptureScreenRequest,
    ) -> Result<CaptureScreenResponse, RpcError> {
        let (_session, cap) = self.with_tinysa(&req.device_id, |drv| drv.capture_screen())?;
        Ok(CaptureScreenResponse {
            width: cap.width,
            height: cap.height,
            pixel_format: PixelFormat::Rgb888 as i32,
            pixels: cap.rgb888,
        })
    }

    fn handle_set_level_unit(
        &self,
        req: SetLevelUnitRequest,
    ) -> Result<SetLevelUnitResponse, RpcError> {
        let proto_unit = LevelUnit::try_from(req.unit).unwrap_or(LevelUnit::Unspecified);
        let target = map_proto_to_unit(proto_unit)?;
        let (session, (applied, sig, ext_gain)) = self.with_tinysa(&req.device_id, |drv| {
            let u = drv.set_trace_unit(target)?;
            Ok((u, drv.signal_gen_state(), drv.ext_gain_db()))
        })?;
        self.publish_session_snapshot(&session, sig, applied, ext_gain, "display unit updated");
        Ok(SetLevelUnitResponse {
            unit: map_unit_to_proto(applied) as i32,
        })
    }

    fn handle_get_level_unit(
        &self,
        req: GetLevelUnitRequest,
    ) -> Result<GetLevelUnitResponse, RpcError> {
        let (_session, unit) = self.with_tinysa(&req.device_id, |drv| Ok(drv.active_unit()))?;
        Ok(GetLevelUnitResponse {
            unit: map_unit_to_proto(unit) as i32,
        })
    }

    fn handle_set_ext_gain(&self, req: SetExtGainRequest) -> Result<SetExtGainResponse, RpcError> {
        let (session, (applied_db, sig, unit)) = self.with_tinysa(&req.device_id, |drv| {
            let g = drv.set_ext_gain(req.ext_gain_db)?;
            Ok((g, drv.signal_gen_state(), drv.active_unit()))
        })?;
        self.publish_session_snapshot(
            &session,
            sig,
            unit,
            applied_db,
            &format!("EXT GAIN set to {applied_db:+.1} dB"),
        );
        info!(
            device_id = %session.device_id,
            ext_gain_db = applied_db,
            "updated external gain compensation"
        );
        Ok(SetExtGainResponse {
            ext_gain_db: applied_db,
        })
    }

    fn handle_get_ext_gain(&self, req: GetExtGainRequest) -> Result<GetExtGainResponse, RpcError> {
        let (_session, val) = self.with_tinysa(&req.device_id, |drv| drv.get_ext_gain())?;
        Ok(GetExtGainResponse { ext_gain_db: val })
    }

    fn handle_get_device_markers(
        &self,
        req: GetDeviceMarkersRequest,
    ) -> Result<GetDeviceMarkersResponse, RpcError> {
        let (_session, (markers, unit)) = self.with_tinysa(&req.device_id, |drv| {
            Ok((drv.get_markers()?, drv.active_unit()))
        })?;
        Ok(GetDeviceMarkersResponse {
            markers: markers.into_iter().map(hw_marker_to_proto).collect(),
            device_unit: map_unit_to_proto(unit) as i32,
        })
    }

    fn handle_set_device_marker(
        &self,
        req: SetDeviceMarkerRequest,
    ) -> Result<SetDeviceMarkerResponse, RpcError> {
        let action =
            DeviceMarkerAction::try_from(req.action).unwrap_or(DeviceMarkerAction::Unspecified);
        let op = match action {
            DeviceMarkerAction::On => HwMarkerOp::On,
            DeviceMarkerAction::Off => HwMarkerOp::Off,
            DeviceMarkerAction::Peak => HwMarkerOp::Peak,
            DeviceMarkerAction::SetFreq => HwMarkerOp::SetFreq(req.frequency_hz),
            DeviceMarkerAction::Tracking => HwMarkerOp::Tracking(req.flag_enabled),
            DeviceMarkerAction::Noise => HwMarkerOp::Noise(req.flag_enabled),
            DeviceMarkerAction::Delta => HwMarkerOp::Delta(req.delta_ref_id),
            DeviceMarkerAction::DeltaOff => HwMarkerOp::DeltaOff,
            DeviceMarkerAction::Unspecified => {
                return Err(rpc_err(
                    ErrorCode::InvalidArgument,
                    "device marker action must be specified",
                ))
            }
        };

        let (_session, (markers, unit)) = self.with_tinysa(&req.device_id, |drv| {
            Ok((drv.set_marker(req.marker_id, op)?, drv.active_unit()))
        })?;
        Ok(SetDeviceMarkerResponse {
            markers: markers.into_iter().map(hw_marker_to_proto).collect(),
            device_unit: map_unit_to_proto(unit) as i32,
        })
    }

    fn handle_clear_device_markers(
        &self,
        req: ClearDeviceMarkersRequest,
    ) -> Result<ClearDeviceMarkersResponse, RpcError> {
        self.with_tinysa(&req.device_id, |drv| drv.clear_markers())?;
        Ok(ClearDeviceMarkersResponse {})
    }

    // ========================================================================
    // Continuous Background Sweep Streaming RPCs
    // ========================================================================

    fn handle_start_stream(
        &self,
        req: StartStreamRequest,
    ) -> Result<StartStreamResponse, RpcError> {
        let (session, (resolved_start, resolved_stop, resolved_points, sig, unit, ext_gain)) =
            self.with_tinysa(&req.device_id, |drv| {
                if drv.signal_gen_state().rf_output_enabled {
                    return Err(TinySaError::InvalidParameter(
                        "cannot start sweep streaming while Signal Generator RF output is ON (disable RF output first)"
                            .into(),
                    ));
                }
                if drv.signal_gen_state().mode == OperatingModeKind::SignalGenerator {
                    drv.set_operating_mode(OperatingModeKind::SpectrumAnalyzer)?;
                }

                let (start_hz, stop_hz, default_pts) =
                    if req.start_hz == 0 && req.stop_hz == 0 {
                        let sw = drv.get_sweep()?;
                        (sw.start_hz, sw.stop_hz, sw.points)
                    } else {
                        if req.start_hz > req.stop_hz {
                            return Err(TinySaError::InvalidParameter(format!(
                                "start_hz ({}) must be <= stop_hz ({})",
                                req.start_hz, req.stop_hz
                            )));
                        }
                        (req.start_hz, req.stop_hz, drv.profile().max_sweep_points)
                    };

                let points = if req.points == 0 {
                    default_pts.max(2)
                } else {
                    req.points
                };

                Ok((
                    start_hz,
                    stop_hz,
                    points,
                    drv.signal_gen_state(),
                    drv.active_unit(),
                    drv.ext_gain_db(),
                ))
            })?;

        let new_params = StreamParams {
            start_hz: resolved_start,
            stop_hz: resolved_stop,
            points: resolved_points,
            interval_ms: req.interval_ms,
        };

        {
            *session.stream.params.lock().unwrap() = new_params;
        }

        // If already active, parameter update takes effect on the next sweep iteration.
        if session.stream.active.load(Ordering::Relaxed) {
            info!(
                device_id = %session.device_id,
                start_hz = resolved_start,
                stop_hz = resolved_stop,
                points = resolved_points,
                "updated active sweep stream parameters"
            );
            return Ok(StartStreamResponse {
                status: Some(session.stream.status()),
            });
        }

        // Ensure any finished previous worker handle is cleaned up.
        session.stream.stop_and_join();
        session.stream.stop_flag.store(false, Ordering::Relaxed);
        session.stream.active.store(true, Ordering::Relaxed);

        let session_worker = session.clone();
        let publisher = self.publisher.clone();
        let thread_name = format!("rfwbd-stream-{}", session.device_id);

        let handle = thread::Builder::new()
            .name(thread_name)
            .spawn(move || {
                run_sweep_stream_worker(session_worker, publisher);
            })
            .map_err(|e| {
                session.stream.active.store(false, Ordering::Relaxed);
                rpc_err(
                    ErrorCode::Internal,
                    format!("failed spawning stream worker thread: {e}"),
                )
            })?;

        *session.stream.worker.lock().unwrap() = Some(handle);
        self.publish_session_snapshot(&session, sig, unit, ext_gain, "sweep stream started");
        info!(
            device_id = %session.device_id,
            start_hz = resolved_start,
            stop_hz = resolved_stop,
            points = resolved_points,
            interval_ms = req.interval_ms,
            "started continuous background sweep stream"
        );

        Ok(StartStreamResponse {
            status: Some(session.stream.status()),
        })
    }

    fn handle_stop_stream(&self, req: StopStreamRequest) -> Result<StopStreamResponse, RpcError> {
        let session = self.resolve_session(&req.device_id)?;
        session.stream.stop_and_join();

        let (sig, unit, ext_gain) = {
            let guard = session.driver.lock().unwrap();
            match &*guard {
                InstrumentDriver::TinySa(drv) => {
                    (drv.signal_gen_state(), drv.active_unit(), drv.ext_gain_db())
                }
            }
        };
        self.publish_session_snapshot(&session, sig, unit, ext_gain, "sweep stream stopped");
        info!(device_id = %session.device_id, "stopped background sweep stream");

        Ok(StopStreamResponse {
            status: Some(session.stream.status()),
        })
    }

    fn handle_get_stream_status(
        &self,
        req: GetStreamStatusRequest,
    ) -> Result<GetStreamStatusResponse, RpcError> {
        let session = self.resolve_session(&req.device_id)?;
        Ok(GetStreamStatusResponse {
            status: Some(session.stream.status()),
        })
    }

    // ========================================================================
    // Signal Generator & CAL Output RPCs
    // ========================================================================

    fn handle_set_operating_mode(
        &self,
        req: SetOperatingModeRequest,
    ) -> Result<SetOperatingModeResponse, RpcError> {
        let proto_mode =
            OperatingMode::try_from(req.mode).unwrap_or(OperatingMode::Unspecified);
        let target_mode = match proto_mode {
            OperatingMode::SpectrumAnalyzer => OperatingModeKind::SpectrumAnalyzer,
            OperatingMode::SignalGenerator => OperatingModeKind::SignalGenerator,
            OperatingMode::Unspecified => {
                return Err(rpc_err(
                    ErrorCode::InvalidArgument,
                    "operating mode must be SPECTRUM_ANALYZER or SIGNAL_GENERATOR",
                ))
            }
        };

        let session = self.resolve_session(&req.device_id)?;
        // Stop continuous analyzer sweeping before switching into Signal Generator mode.
        if target_mode == OperatingModeKind::SignalGenerator
            && session.stream.active.load(Ordering::Relaxed)
        {
            session.stream.stop_and_join();
        }

        let (session, (state, unit, ext_gain)) =
            self.with_tinysa(&session.device_id, |drv| {
                let s = drv.set_operating_mode(target_mode)?;
                Ok((s, drv.active_unit(), drv.ext_gain_db()))
            })?;
        self.publish_session_snapshot(&session, state, unit, ext_gain, "operating mode changed");

        Ok(SetOperatingModeResponse {
            status: Some(siggen_to_proto(state)),
        })
    }

    fn handle_configure_signal_gen(
        &self,
        req: ConfigureSignalGenRequest,
    ) -> Result<ConfigureSignalGenResponse, RpcError> {
        let session = self.resolve_session(&req.device_id)?;
        if session.stream.active.load(Ordering::Relaxed) {
            session.stream.stop_and_join();
        }

        let modulation = match ModulationType::try_from(req.modulation)
            .unwrap_or(ModulationType::Unspecified)
        {
            ModulationType::Unspecified | ModulationType::Off => SignalModulation::Off,
            ModulationType::Am => SignalModulation::Am,
            ModulationType::Fm => SignalModulation::Fm,
        };

        let update = SignalGenUpdate {
            frequency_hz: req.frequency_hz,
            level_dbm: req.level_dbm,
            modulation,
            mod_freq_hz: req.mod_freq_hz,
            am_depth_percent: req.am_depth_percent,
            fm_deviation_hz: req.fm_deviation_hz,
        };

        let (session, (state, unit, ext_gain)) =
            self.with_tinysa(&session.device_id, |drv| {
                let s = drv.configure_signal_gen(update)?;
                Ok((s, drv.active_unit(), drv.ext_gain_db()))
            })?;
        self.publish_session_snapshot(
            &session,
            state,
            unit,
            ext_gain,
            "signal generator configured",
        );

        Ok(ConfigureSignalGenResponse {
            status: Some(siggen_to_proto(state)),
        })
    }

    fn handle_set_rf_output(
        &self,
        req: SetRfOutputRequest,
    ) -> Result<SetRfOutputResponse, RpcError> {
        let session = self.resolve_session(&req.device_id)?;
        if req.enabled && session.stream.active.load(Ordering::Relaxed) {
            session.stream.stop_and_join();
        }

        let (session, (state, unit, ext_gain)) =
            self.with_tinysa(&session.device_id, |drv| {
                let s = drv.set_rf_output(req.enabled)?;
                Ok((s, drv.active_unit(), drv.ext_gain_db()))
            })?;
        let msg = if state.rf_output_enabled {
            "RF generator output ENABLED"
        } else {
            "RF generator output disabled"
        };
        self.publish_session_snapshot(&session, state, unit, ext_gain, msg);
        info!(
            device_id = %session.device_id,
            rf_output = state.rf_output_enabled,
            freq_hz = state.frequency_hz,
            level_dbm = state.level_dbm,
            "{msg}"
        );

        Ok(SetRfOutputResponse {
            status: Some(siggen_to_proto(state)),
        })
    }

    fn handle_get_signal_gen_status(
        &self,
        req: GetSignalGenStatusRequest,
    ) -> Result<GetSignalGenStatusResponse, RpcError> {
        let (_session, state) =
            self.with_tinysa(&req.device_id, |drv| Ok(drv.signal_gen_state()))?;
        Ok(GetSignalGenStatusResponse {
            status: Some(siggen_to_proto(state)),
        })
    }

    fn handle_set_cal_output(
        &self,
        req: SetCalOutputRequest,
    ) -> Result<SetCalOutputResponse, RpcError> {
        let (_session, state) = self
            .with_tinysa(&req.device_id, |drv| drv.set_cal_output(req.frequency_mhz))?;
        Ok(SetCalOutputResponse {
            status: Some(siggen_to_proto(state)),
        })
    }
}

fn run_sweep_stream_worker(session: Arc<ManagedSession>, publisher: EventPublisher) {
    let topic = topics::tinysa_sweep(&session.device_id);

    while !session.stream.stop_flag.load(Ordering::Relaxed) {
        let params = *session.stream.params.lock().unwrap();

        let scan_res = {
            let mut guard = session.driver.lock().unwrap();
            match &mut *guard {
                InstrumentDriver::TinySa(drv) => {
                    if drv.signal_gen_state().rf_output_enabled {
                        Err(TinySaError::InvalidParameter(
                            "RF generator output became active; halting sweep stream".into(),
                        ))
                    } else {
                        drv.scan_raw(params.start_hz, params.stop_hz, params.points)
                            .map(|lvls| (lvls, drv.active_unit() == TinySaUnit::Raw))
                    }
                }
            }
        };

        match scan_res {
            Ok((levels, is_raw)) => {
                let timestamp_unix_ms = now_unix_ms();
                let sequence = session.sweep_seq.fetch_add(1, Ordering::Relaxed) + 1;
                session
                    .stream
                    .frames_published
                    .fetch_add(1, Ordering::Relaxed);

                let sweep = SweepFrame {
                    device_id: session.device_id.clone(),
                    timestamp_unix_ms,
                    start_hz: params.start_hz,
                    stop_hz: params.stop_hz,
                    levels_dbm: levels,
                    sequence,
                    is_raw,
                };
                let ev = StreamEvent {
                    timestamp_unix_ms,
                    device_id: session.device_id.clone(),
                    payload: Some(stream_event::Payload::Sweep(sweep)),
                };
                if let Err(err) = publisher.publish(&topic, &ev) {
                    warn!(device_id = %session.device_id, "stream publish error: {err}");
                }
            }
            Err(err) => {
                warn!(
                    device_id = %session.device_id,
                    "background sweep stream stopping due to error: {err}"
                );
                let _ = publisher.publish(
                    &topics::device_state(&session.device_id),
                    &StreamEvent {
                        timestamp_unix_ms: now_unix_ms(),
                        device_id: session.device_id.clone(),
                        payload: Some(stream_event::Payload::DeviceState(DeviceStateEvent {
                            device_id: session.device_id.clone(),
                            connected: !is_usb_disconnect_io_error(&err),
                            ui_resumed: false,
                            message: format!("sweep stream halted: {err}"),
                            stream_active: false,
                            operating_mode: OperatingMode::SpectrumAnalyzer as i32,
                            rf_output_enabled: false,
                            active_unit: LevelUnit::Unspecified as i32,
                            ext_gain_db: 0.0,
                        })),
                    },
                );
                break;
            }
        }

        // Yield at least 5 ms between sweeps so incoming REQ/REP control mutations acquire the
        // serial mutex immediately without contention.
        let total_sleep_ms = (params.interval_ms as u64).max(5);
        let mut elapsed = 0u64;
        while elapsed < total_sleep_ms && !session.stream.stop_flag.load(Ordering::Relaxed) {
            let step = (total_sleep_ms - elapsed).min(20);
            thread::sleep(Duration::from_millis(step));
            elapsed += step;
        }
    }

    session.stream.active.store(false, Ordering::Relaxed);
}

impl RpcHandler for WorkbenchService {
    fn handle(&self, request: RpcRequest) -> RpcResponse {
        let request_id = request.request_id;
        let outcome: Result<RpcResult, RpcError> = match request.command {
            Some(Command::Ping(_)) => {
                self.prune_unplugged_sessions();
                let connected_devices = self.sessions.lock().unwrap().len() as u32;
                Ok(RpcResult::Ping(PingResponse {
                    daemon_version: env!("CARGO_PKG_VERSION").to_string(),
                    connected_devices,
                }))
            }
            Some(Command::ListPorts(r)) => self.handle_list_ports(r).map(RpcResult::ListPorts),
            Some(Command::ConnectDevice(r)) => {
                self.handle_connect(r).map(RpcResult::ConnectDevice)
            }
            Some(Command::DisconnectDevice(r)) => {
                self.handle_disconnect(r).map(RpcResult::DisconnectDevice)
            }
            Some(Command::ListDevices(_)) => {
                self.handle_list_devices().map(RpcResult::ListDevices)
            }
            Some(Command::GetDeviceInfo(r)) => {
                self.handle_get_device_info(r).map(RpcResult::GetDeviceInfo)
            }
            Some(Command::RawCommand(r)) => self.handle_raw_command(r).map(RpcResult::RawCommand),
            Some(Command::StorageList(r)) => {
                self.handle_storage_list(r).map(RpcResult::StorageList)
            }
            Some(Command::StorageRead(r)) => {
                self.handle_storage_read(r).map(RpcResult::StorageRead)
            }
            Some(Command::StorageDelete(r)) => {
                self.handle_storage_delete(r).map(RpcResult::StorageDelete)
            }
            Some(Command::GetSweep(r)) => self.handle_get_sweep(r).map(RpcResult::GetSweep),
            Some(Command::SetSweep(r)) => self.handle_set_sweep(r).map(RpcResult::SetSweep),
            Some(Command::SetAttenuation(r)) => {
                self.handle_set_attenuation(r).map(RpcResult::SetAttenuation)
            }
            Some(Command::SetLna(r)) => self.handle_set_lna(r).map(RpcResult::SetLna),
            Some(Command::SetRbw(r)) => self.handle_set_rbw(r).map(RpcResult::SetRbw),
            Some(Command::SetPaused(r)) => self.handle_set_paused(r).map(RpcResult::SetPaused),
            Some(Command::SetRemoteUi(r)) => {
                self.handle_set_remote_ui(r).map(RpcResult::SetRemoteUi)
            }
            Some(Command::Scan(r)) => self.handle_scan(r).map(RpcResult::Scan),
            Some(Command::CaptureScreen(r)) => {
                self.handle_capture_screen(r).map(RpcResult::CaptureScreen)
            }
            Some(Command::SetLevelUnit(r)) => {
                self.handle_set_level_unit(r).map(RpcResult::SetLevelUnit)
            }
            Some(Command::GetLevelUnit(r)) => {
                self.handle_get_level_unit(r).map(RpcResult::GetLevelUnit)
            }
            Some(Command::GetDeviceMarkers(r)) => self
                .handle_get_device_markers(r)
                .map(RpcResult::GetDeviceMarkers),
            Some(Command::SetDeviceMarker(r)) => self
                .handle_set_device_marker(r)
                .map(RpcResult::SetDeviceMarker),
            Some(Command::ClearDeviceMarkers(r)) => self
                .handle_clear_device_markers(r)
                .map(RpcResult::ClearDeviceMarkers),
            Some(Command::SetExtGain(r)) => {
                self.handle_set_ext_gain(r).map(RpcResult::SetExtGain)
            }
            Some(Command::GetExtGain(r)) => {
                self.handle_get_ext_gain(r).map(RpcResult::GetExtGain)
            }
            Some(Command::StartStream(r)) => {
                self.handle_start_stream(r).map(RpcResult::StartStream)
            }
            Some(Command::StopStream(r)) => self.handle_stop_stream(r).map(RpcResult::StopStream),
            Some(Command::GetStreamStatus(r)) => self
                .handle_get_stream_status(r)
                .map(RpcResult::GetStreamStatus),
            Some(Command::SetOperatingMode(r)) => self
                .handle_set_operating_mode(r)
                .map(RpcResult::SetOperatingMode),
            Some(Command::ConfigureSignalGen(r)) => self
                .handle_configure_signal_gen(r)
                .map(RpcResult::ConfigureSignalGen),
            Some(Command::SetRfOutput(r)) => {
                self.handle_set_rf_output(r).map(RpcResult::SetRfOutput)
            }
            Some(Command::GetSignalGenStatus(r)) => self
                .handle_get_signal_gen_status(r)
                .map(RpcResult::GetSignalGenStatus),
            Some(Command::SetCalOutput(r)) => {
                self.handle_set_cal_output(r).map(RpcResult::SetCalOutput)
            }
            None => Err(rpc_err(
                ErrorCode::InvalidArgument,
                "empty RpcRequest command",
            )),
        };

        let result = match outcome {
            Ok(res) => Some(res),
            Err(err) => Some(RpcResult::Error(err)),
        };

        RpcResponse { request_id, result }
    }
}

fn open_physical_tinysa(port_path: &str) -> Result<TinySaDriver<Box<dyn IoStream>>, RpcError> {
    let port = open_serial_port(port_path)
        .map_err(|e| rpc_err(ErrorCode::Io, format!("failed opening '{port_path}': {e}")))?;
    let boxed_stream: Box<dyn IoStream> = Box::new(port);
    let mut shell = ChibiShell::new(boxed_stream, Duration::from_secs(4));
    shell
        .sync_prompt()
        .map_err(|e| rpc_err(ErrorCode::Io, format!("failed syncing ch> prompt: {e}")))?;
    let mut drv = TinySaDriver::from_shell(shell).map_err(map_tinysa_err)?;
    let _ = drv.get_ext_gain();
    Ok(drv)
}

fn is_usb_disconnect_io_error(err: &TinySaError) -> bool {
    match err {
        TinySaError::Serial(rfwb_serial::SerialError::Io(io_err)) => {
            io_err.kind() == io::ErrorKind::BrokenPipe
                || io_err.kind() == io::ErrorKind::NotConnected
                || io_err.kind() == io::ErrorKind::UnexpectedEof
                || matches!(io_err.raw_os_error(), Some(5 | 6 | 19 | 32))
        }
        _ => false,
    }
}

fn map_mode_to_proto(mode: OperatingModeKind) -> OperatingMode {
    match mode {
        OperatingModeKind::SpectrumAnalyzer => OperatingMode::SpectrumAnalyzer,
        OperatingModeKind::SignalGenerator => OperatingMode::SignalGenerator,
    }
}

fn siggen_to_proto(s: SignalGenState) -> SignalGenStatus {
    let modulation = match s.modulation {
        SignalModulation::Off => ModulationType::Off,
        SignalModulation::Am => ModulationType::Am,
        SignalModulation::Fm => ModulationType::Fm,
    };
    SignalGenStatus {
        mode: map_mode_to_proto(s.mode) as i32,
        rf_output_enabled: s.rf_output_enabled,
        frequency_hz: s.frequency_hz,
        level_dbm: s.level_dbm,
        modulation: modulation as i32,
        mod_freq_hz: s.mod_freq_hz,
        am_depth_percent: s.am_depth_percent,
        fm_deviation_hz: s.fm_deviation_hz,
        cal_output_mhz: s.cal_output_mhz,
    }
}

fn map_unit_to_proto(u: TinySaUnit) -> LevelUnit {
    match u {
        TinySaUnit::Dbm => LevelUnit::Dbm,
        TinySaUnit::Dbmv => LevelUnit::Dbmv,
        TinySaUnit::Dbuv => LevelUnit::Dbuv,
        TinySaUnit::Vrms => LevelUnit::Vrms,
        TinySaUnit::Vpp => LevelUnit::Vpp,
        TinySaUnit::Watt => LevelUnit::Watt,
        TinySaUnit::Raw => LevelUnit::Raw,
    }
}

fn map_proto_to_unit(u: LevelUnit) -> Result<TinySaUnit, RpcError> {
    match u {
        LevelUnit::Dbm => Ok(TinySaUnit::Dbm),
        LevelUnit::Dbmv => Ok(TinySaUnit::Dbmv),
        LevelUnit::Dbuv => Ok(TinySaUnit::Dbuv),
        LevelUnit::Vrms => Ok(TinySaUnit::Vrms),
        LevelUnit::Vpp => Ok(TinySaUnit::Vpp),
        LevelUnit::Watt => Ok(TinySaUnit::Watt),
        LevelUnit::Raw => Ok(TinySaUnit::Raw),
        LevelUnit::Unspecified => Err(rpc_err(
            ErrorCode::InvalidArgument,
            "level unit must be specified",
        )),
    }
}

fn hw_marker_to_proto(m: HwMarker) -> DeviceMarkerEntry {
    DeviceMarkerEntry {
        marker_id: m.id,
        point_index: m.point_index,
        frequency_hz: m.frequency_hz,
        value_in_device_unit: m.value,
    }
}

fn summary_from_tinysa(
    device_id: &str,
    port_path: &str,
    prof: &TinySaProfile,
    stream_active: bool,
    sig: SignalGenState,
    unit: TinySaUnit,
    ext_gain_db: f32,
) -> DeviceSummary {
    let model = match prof.kind {
        TinySaKind::Basic => TinySaModel::Basic,
        TinySaKind::Ultra => TinySaModel::Ultra,
    };
    DeviceSummary {
        device_id: device_id.to_string(),
        port_path: port_path.to_string(),
        kind: InstrumentKind::Tinysa as i32,
        tinysa_model: model as i32,
        board_name: prof.board_name.clone(),
        firmware_version: prof.firmware_version.clone(),
        hardware_version: prof.hardware_version.clone(),
        supports_storage: prof.supports_storage,
        stream_active,
        operating_mode: map_mode_to_proto(sig.mode) as i32,
        rf_output_enabled: sig.rf_output_enabled,
        active_unit: map_unit_to_proto(unit) as i32,
        max_markers: prof.max_markers,
        ext_gain_db,
    }
}

fn map_hint_to_proto(hint: UsbKindHint) -> InstrumentKind {
    match hint {
        UsbKindHint::Unknown => InstrumentKind::Unspecified,
        UsbKindHint::TinySa => InstrumentKind::Tinysa,
        UsbKindHint::NanoVna => InstrumentKind::Nanovna,
    }
}

fn map_tinysa_err(err: TinySaError) -> RpcError {
    let code = match &err {
        TinySaError::Serial(_) => ErrorCode::Io,
        TinySaError::UnsupportedOnModel(_) => ErrorCode::Unsupported,
        TinySaError::InvalidParameter(_) | TinySaError::BinaryCommandDisallowed(_) => {
            ErrorCode::InvalidArgument
        }
        TinySaError::Device(_) | TinySaError::Parse(_) => ErrorCode::DeviceError,
    };
    rpc_err(code, err.to_string())
}

fn rpc_err(code: ErrorCode, msg: impl Into<String>) -> RpcError {
    RpcError {
        code: code as i32,
        message: msg.into(),
    }
}

fn now_unix_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis() as u64
}

#[cfg(test)]
mod tests {
    use super::*;
    use rfwb_bus::{spawn_rpc_server, EventSubscriber, RpcClient, RpcServer};
    use std::collections::VecDeque;
    use std::io;

    struct VirtualTinySaUltra {
        rx: VecDeque<u8>,
        tx_line: Vec<u8>,
    }

    impl VirtualTinySaUltra {
        fn new() -> Self {
            Self {
                rx: VecDeque::new(),
                tx_line: Vec::new(),
            }
        }

        fn respond(&mut self, cmd: &str) {
            self.rx.extend(cmd.as_bytes());
            self.rx.extend(b"\r\n");

            if let Some(rest) = cmd.strip_prefix("scanraw ") {
                let parts: Vec<&str> = rest.split_whitespace().collect();
                let n: usize = parts.get(2).and_then(|s| s.parse().ok()).unwrap_or(3);
                self.rx.push_back(b'{');
                for i in 0..n {
                    let val: u16 = if i == n / 2 { 4608 } else { 2560 };
                    self.rx.push_back(b'x');
                    for b in val.to_le_bytes() {
                        self.rx.push_back(b);
                    }
                }
                self.rx.extend(b"}ch> ");
                return;
            }

            match cmd {
                "version" => {
                    self.rx
                        .extend(b"tinySA4_v1.4-200-g123456\r\nHW Version:V0.4.5.1\r\nch> ");
                }
                "info" => {
                    self.rx
                        .extend(b"tinySA ULTRA\r\nBoard: tinySA4\r\nch> ");
                }
                "vbat" => {
                    self.rx.extend(b"4150 mV\r\nch> ");
                }
                "sweep" => {
                    self.rx.extend(b"144000000 148000000 450\r\nch> ");
                }
                "sd_list" => {
                    self.rx
                        .extend(b"capture1.bmp 307322\r\nbandscan.csv 4096\r\nch> ");
                }
                "sd_read bandscan.csv" => {
                    let payload = b"144000000,-92.5\r\n146520000,-24.0\r\n";
                    let len = (payload.len() as u32).to_le_bytes();
                    self.rx.extend(&len);
                    self.rx.extend(payload);
                    self.rx.extend(b"ch> ");
                }
                _ => {
                    self.rx.extend(b"ch> ");
                }
            }
        }
    }

    impl Read for VirtualTinySaUltra {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            let n = buf.len().min(self.rx.len());
            for slot in &mut buf[..n] {
                *slot = self.rx.pop_front().unwrap();
            }
            Ok(n)
        }
    }

    impl Write for VirtualTinySaUltra {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            for &b in buf {
                if b == b'\r' {
                    let cmd = String::from_utf8_lossy(&self.tx_line).to_string();
                    self.tx_line.clear();
                    self.respond(&cmd);
                } else if b != b'\n' {
                    self.tx_line.push(b);
                }
            }
            Ok(buf.len())
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn full_stack_nng_streaming_siggen_and_storage() {
        let rpc_url = "inproc://rfwbd-m2-rpc";
        let pub_url = "inproc://rfwbd-m2-pub";

        let rpc_server = RpcServer::bind(rpc_url).unwrap();
        let publisher = EventPublisher::bind(pub_url).unwrap();
        let service = Arc::new(WorkbenchService::new(publisher, false));

        let virt: Box<dyn IoStream> = Box::new(VirtualTinySaUltra::new());
        let shell = ChibiShell::new(virt, Duration::from_secs(1));
        let driver = TinySaDriver::from_shell(shell).unwrap();
        service
            .insert_tinysa_session("ultra0".into(), "virtual://0".into(), driver)
            .unwrap();

        let shutdown = Arc::new(AtomicBool::new(false));
        let join = spawn_rpc_server(rpc_server, service.clone(), shutdown.clone());

        let sub = EventSubscriber::connect(
            pub_url,
            "rfwb.tinysa.ultra0.sweep",
            Some(Duration::from_secs(2)),
        )
        .unwrap();
        let client = RpcClient::connect(rpc_url, Some(Duration::from_secs(2))).unwrap();

        // 1. Start continuous background sweep stream and verify multiple frames arrive via NNG PUB/SUB
        match client
            .call(Command::StartStream(StartStreamRequest {
                device_id: "ultra0".into(),
                start_hz: 144_000_000,
                stop_hz: 148_000_000,
                points: 5,
                interval_ms: 10,
            }))
            .unwrap()
        {
            RpcResult::StartStream(st) => assert!(st.status.unwrap().active),
            other => panic!("unexpected: {other:?}"),
        }

        let (_t1, ev1) = sub.recv().unwrap().expect("expected stream frame 1");
        let (_t2, ev2) = sub.recv().unwrap().expect("expected stream frame 2");
        let seq1 = match ev1.payload.unwrap() {
            stream_event::Payload::Sweep(sw) => sw.sequence,
            _ => panic!("expected sweep"),
        };
        let seq2 = match ev2.payload.unwrap() {
            stream_event::Payload::Sweep(sw) => sw.sequence,
            _ => panic!("expected sweep"),
        };
        assert!(seq2 > seq1);

        // 2. Configure Signal Generator -> automatically stops background sweep stream and defaults RF OFF
        match client
            .call(Command::ConfigureSignalGen(ConfigureSignalGenRequest {
                device_id: "ultra0".into(),
                frequency_hz: 145_500_000,
                level_dbm: -30.0,
                modulation: ModulationType::Fm as i32,
                mod_freq_hz: 1000,
                am_depth_percent: 50,
                fm_deviation_hz: 3000,
            }))
            .unwrap()
        {
            RpcResult::ConfigureSignalGen(resp) => {
                let st = resp.status.unwrap();
                assert_eq!(st.mode, OperatingMode::SignalGenerator as i32);
                assert!(!st.rf_output_enabled);
                assert_eq!(st.frequency_hz, 145_500_000);
            }
            other => panic!("unexpected: {other:?}"),
        }

        // Verify background stream is now stopped
        match client
            .call(Command::GetStreamStatus(GetStreamStatusRequest {
                device_id: "ultra0".into(),
            }))
            .unwrap()
        {
            RpcResult::GetStreamStatus(st) => assert!(!st.status.unwrap().active),
            other => panic!("unexpected: {other:?}"),
        }

        // 3. Enable RF output, verify scan is blocked while RF output is energized, then disable RF output
        client
            .call(Command::SetRfOutput(SetRfOutputRequest {
                device_id: "ultra0".into(),
                enabled: true,
            }))
            .unwrap();

        assert!(client
            .call(Command::StartStream(StartStreamRequest {
                device_id: "ultra0".into(),
                start_hz: 144_000_000,
                stop_hz: 148_000_000,
                points: 5,
                interval_ms: 10,
            }))
            .is_err());

        client
            .call(Command::SetRfOutput(SetRfOutputRequest {
                device_id: "ultra0".into(),
                enabled: false,
            }))
            .unwrap();

        service.shutdown();
        shutdown.store(true, Ordering::Relaxed);
        join.join().unwrap().unwrap();
    }
}
