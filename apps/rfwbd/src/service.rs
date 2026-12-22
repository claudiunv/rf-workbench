//! Core device session registry and NNG RPC request dispatcher for `rfwbd`.

use std::collections::HashMap;
use std::io::{self, Read, Write};
use std::path::Path;
use std::sync::{Arc, Mutex};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use driver_tinysa::{TinySaDriver, TinySaError, TinySaKind, TinySaProfile};
use rfwb_bus::{EventPublisher, RpcHandler};
use rfwb_proto::topics;
use rfwb_proto::v1::{
    rpc_request::Command, rpc_response::Result as RpcResult, stream_event, CaptureScreenRequest,
    CaptureScreenResponse, ConnectDeviceRequest, ConnectDeviceResponse, DeviceStateEvent,
    DeviceSummary, DisconnectDeviceRequest, DisconnectDeviceResponse, ErrorCode,
    GetDeviceInfoRequest, GetDeviceInfoResponse, GetSweepRequest, GetSweepResponse, InstrumentKind,
    ListDevicesResponse, ListPortsRequest, ListPortsResponse, PingResponse, PixelFormat,
    PortDescriptor, RawCommandRequest, RawCommandResponse, RpcError, RpcRequest, RpcResponse,
    ScanRequest, ScanResponse, SetAttenuationRequest, SetAttenuationResponse, SetLnaRequest,
    SetLnaResponse, SetPausedRequest, SetPausedResponse, SetRbwRequest, SetRbwResponse,
    SetRemoteUiRequest, SetRemoteUiResponse, SetSweepRequest, SetSweepResponse,
    StorageDeleteRequest, StorageDeleteResponse, StorageFileEntry, StorageListRequest,
    StorageListResponse, StorageReadRequest, StorageReadResponse, StreamEvent, SweepConfig,
    SweepFrame, TinySaModel,
};
use rfwb_serial::{discover_ports, open_serial_port, ChibiShell, UsbKindHint};
use tracing::{info, warn};

/// Type-erased read/write stream allowing both physical serial ports and virtual test streams.
pub trait IoStream: Read + Write + Send {}
impl<T: Read + Write + Send> IoStream for T {}

enum InstrumentDriver {
    TinySa(TinySaDriver<Box<dyn IoStream>>),
}

struct ManagedSession {
    device_id: String,
    port_path: String,
    driver: Mutex<InstrumentDriver>,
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

    /// Register an already-constructed `TinySaDriver` (used by auto-connect or integration tests).
    pub fn insert_tinysa_session(
        &self,
        device_id: String,
        port_path: String,
        driver: TinySaDriver<Box<dyn IoStream>>,
    ) -> Result<DeviceSummary, RpcError> {
        let summary = summary_from_tinysa(&device_id, &port_path, driver.profile());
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

        map.insert(
            device_id.clone(),
            Arc::new(ManagedSession {
                device_id: device_id.clone(),
                port_path,
                driver: Mutex::new(InstrumentDriver::TinySa(driver)),
            }),
        );
        drop(map);

        self.publish_device_state(&device_id, true, false, "connected");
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
        let dead_ids: Vec<(String, String)> = {
            let map = self.sessions.lock().unwrap();
            map.values()
                .filter(|s| {
                    s.port_path.starts_with("/dev/") && !Path::new(&s.port_path).exists()
                })
                .map(|s| (s.device_id.clone(), s.port_path.clone()))
                .collect()
        };

        for (id, port) in dead_ids {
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
                    "USB device disconnected (powered off or unplugged)",
                );
            }
        }
    }

    fn resolve_session(&self, requested_id: &str) -> Result<Arc<ManagedSession>, RpcError> {
        self.prune_unplugged_sessions();

        // If auto-connect is enabled and no devices are currently active, try reconnecting automatically.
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

    /// Execute an operation against a TinySA session, transparently recovering if the device
    /// was power-cycled on the same `/dev/ttyACM*` node, or evicting the session if unplugged.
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
                        *guard = InstrumentDriver::TinySa(fresh_drv);
                        self.publish_device_state(
                            &session.device_id,
                            true,
                            false,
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
                let id = session.device_id.clone();
                let port = session.port_path.clone();
                self.sessions.lock().unwrap().remove(&id);
                self.publish_device_state(
                    &id,
                    false,
                    false,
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

    fn publish_device_state(&self, device_id: &str, connected: bool, ui_resumed: bool, msg: &str) {
        let now = now_unix_ms();
        let ev = StreamEvent {
            timestamp_unix_ms: now,
            device_id: device_id.to_string(),
            payload: Some(stream_event::Payload::DeviceState(DeviceStateEvent {
                device_id: device_id.to_string(),
                connected,
                ui_resumed,
                message: msg.to_string(),
            })),
        };
        if let Err(err) = self
            .publisher
            .publish(&topics::device_state(device_id), &ev)
        {
            warn!(device_id, "failed publishing device state event: {err}");
        }
    }

    // ========================================================================
    // RPC Handlers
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

        // Evict any unplugged `/dev/...` sessions before checking duplicates.
        self.prune_unplugged_sessions();

        // Guard against reopening an already-managed port before touching hardware.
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
        let id = session.device_id.clone();

        self.sessions.lock().unwrap().remove(&id);
        self.publish_device_state(&id, false, false, "disconnected");
        info!(device_id = %id, "disconnected session");

        Ok(DisconnectDeviceResponse { device_id: id })
    }

    fn handle_list_devices(&self) -> Result<ListDevicesResponse, RpcError> {
        self.prune_unplugged_sessions();
        let map = self.sessions.lock().unwrap();
        let mut devices = Vec::with_capacity(map.len());
        for session in map.values() {
            let guard = session.driver.lock().unwrap();
            match &*guard {
                InstrumentDriver::TinySa(drv) => {
                    devices.push(summary_from_tinysa(
                        &session.device_id,
                        &session.port_path,
                        drv.profile(),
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
        let (session, (prof, battery_mv)) = self.with_tinysa(&req.device_id, |drv| {
            let _ = drv.refresh_profile()?;
            let battery_mv = drv.battery_mv().unwrap_or(0);
            Ok((drv.profile().clone(), battery_mv))
        })?;

        Ok(GetDeviceInfoResponse {
            device: Some(summary_from_tinysa(
                &session.device_id,
                &session.port_path,
                &prof,
            )),
            raw_version: prof.raw_version,
            raw_info: prof.raw_info,
            battery_mv,
        })
    }

    fn handle_raw_command(&self, req: RawCommandRequest) -> Result<RawCommandResponse, RpcError> {
        let (session, reply) =
            self.with_tinysa(&req.device_id, |drv| drv.raw_command(&req.command))?;
        if reply.ui_resumed {
            self.publish_device_state(
                &session.device_id,
                true,
                true,
                "local UI resumed on device",
            );
        }
        Ok(RawCommandResponse {
            output: reply.text,
            ui_resumed: reply.ui_resumed,
        })
    }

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
        let (_session, sw) = self.with_tinysa(&req.device_id, |drv| {
            drv.set_sweep(req.start_hz, req.stop_hz, pts)
        })?;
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
        let (session, levels) = self.with_tinysa(&req.device_id, |drv| {
            drv.scan_raw(req.start_hz, req.stop_hz, req.points)
        })?;

        let timestamp_unix_ms = now_unix_ms();
        let sweep = SweepFrame {
            device_id: session.device_id.clone(),
            timestamp_unix_ms,
            start_hz: req.start_hz,
            stop_hz: req.stop_hz,
            levels_dbm: levels,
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
}

impl RpcHandler for WorkbenchService {
    fn handle(&self, request: RpcRequest) -> RpcResponse {
        let request_id = request.request_id;
        let outcome: Result<RpcResult, RpcError> = match request.command {
            Some(Command::Ping(_)) => {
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
    TinySaDriver::from_shell(shell).map_err(map_tinysa_err)
}

fn is_usb_disconnect_io_error(err: &TinySaError) -> bool {
    match err {
        TinySaError::Serial(rfwb_serial::SerialError::Io(io_err)) => {
            io_err.kind() == io::ErrorKind::BrokenPipe
                || io_err.kind() == io::ErrorKind::NotConnected
                || io_err.kind() == io::ErrorKind::UnexpectedEof
                // Linux EIO (5), ENXIO (6), ENODEV (19), EPIPE (32)
                || matches!(io_err.raw_os_error(), Some(5 | 6 | 19 | 32))
        }
        _ => false,
    }
}

fn summary_from_tinysa(device_id: &str, port_path: &str, prof: &TinySaProfile) -> DeviceSummary {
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
    use std::sync::atomic::{AtomicBool, Ordering};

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
            // Echo command line first, matching ChibiOS VNA shell behavior.
            self.rx.extend(cmd.as_bytes());
            self.rx.extend(b"\r\n");

            match cmd {
                "version" => {
                    self.rx.extend(
                        b"tinySA4_v1.4-200-g123456\r\nHW Version:V0.4.5.1\r\nch> ",
                    );
                }
                "info" => {
                    self.rx
                        .extend(b"tinySA ULTRA\r\nBoard: tinySA4\r\nch> ");
                }
                "vbat" => {
                    self.rx.extend(b"4150 mV\r\nch> ");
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
                "scanraw 144000000 148000000 3" => {
                    // Ultra offset = 174.0 -> (-94.0 + 174)*32 = 2560; (-30.0 + 174)*32 = 4608
                    let pts: [u16; 3] = [2560, 4608, 2560];
                    self.rx.push_back(b'{');
                    for p in pts {
                        self.rx.push_back(b'x');
                        for b in p.to_le_bytes() {
                            self.rx.push_back(b);
                        }
                    }
                    self.rx.extend(b"}ch> ");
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
    fn full_stack_nng_storage_and_scan_with_virtual_tinysa_ultra() {
        let rpc_url = "inproc://rfwbd-e2e-rpc";
        let pub_url = "inproc://rfwbd-e2e-pub";

        let rpc_server = RpcServer::bind(rpc_url).unwrap();
        let publisher = EventPublisher::bind(pub_url).unwrap();
        let service = Arc::new(WorkbenchService::new(publisher, false));

        // Attach virtual TinySA Ultra session.
        let virt: Box<dyn IoStream> = Box::new(VirtualTinySaUltra::new());
        let shell = ChibiShell::new(virt, Duration::from_secs(1));
        let driver = TinySaDriver::from_shell(shell).unwrap();
        service
            .insert_tinysa_session("ultra0".into(), "virtual://0".into(), driver)
            .unwrap();

        let shutdown = Arc::new(AtomicBool::new(false));
        let join = spawn_rpc_server(rpc_server, service.clone(), shutdown.clone());

        let sub =
            EventSubscriber::connect(pub_url, "rfwb.tinysa.ultra0.", Some(Duration::from_secs(2)))
                .unwrap();
        let client = RpcClient::connect(rpc_url, Some(Duration::from_secs(2))).unwrap();

        // 1. Query device info + battery over NNG
        match client
            .call(Command::GetDeviceInfo(GetDeviceInfoRequest {
                device_id: String::new(),
            }))
            .unwrap()
        {
            RpcResult::GetDeviceInfo(info) => {
                assert_eq!(info.battery_mv, 4150);
                assert_eq!(info.device.unwrap().board_name, "tinySA Ultra (ZS405)");
            }
            other => panic!("unexpected: {other:?}"),
        }

        // 2. List SD card over NNG
        match client
            .call(Command::StorageList(StorageListRequest {
                device_id: "ultra0".into(),
                pattern: String::new(),
            }))
            .unwrap()
        {
            RpcResult::StorageList(ls) => {
                assert_eq!(ls.files.len(), 2);
                assert_eq!(ls.files[0].name, "capture1.bmp");
                assert_eq!(ls.files[1].name, "bandscan.csv");
            }
            other => panic!("unexpected: {other:?}"),
        }

        // 3. Read binary file from SD card over NNG
        match client
            .call(Command::StorageRead(StorageReadRequest {
                device_id: "ultra0".into(),
                filename: "bandscan.csv".into(),
            }))
            .unwrap()
        {
            RpcResult::StorageRead(rd) => {
                assert_eq!(rd.data, b"144000000,-92.5\r\n146520000,-24.0\r\n");
            }
            other => panic!("unexpected: {other:?}"),
        }

        // 4. Perform scanraw & receive both RPC reply and PUB/SUB telemetry event
        match client
            .call(Command::Scan(ScanRequest {
                device_id: "ultra0".into(),
                start_hz: 144_000_000,
                stop_hz: 148_000_000,
                points: 3,
                publish_stream: true,
            }))
            .unwrap()
        {
            RpcResult::Scan(sc) => {
                let sw = sc.sweep.unwrap();
                assert_eq!(sw.levels_dbm, vec![-94.0, -30.0, -94.0]);
            }
            other => panic!("unexpected: {other:?}"),
        }

        let (topic, ev) = sub.recv().unwrap().expect("expected published sweep");
        assert_eq!(topic, "rfwb.tinysa.ultra0.sweep");
        match ev.payload.unwrap() {
            stream_event::Payload::Sweep(sw) => {
                assert_eq!(sw.levels_dbm, vec![-94.0, -30.0, -94.0]);
            }
            other => panic!("unexpected event: {other:?}"),
        }

        shutdown.store(true, Ordering::Relaxed);
        join.join().unwrap().unwrap();
    }
}
