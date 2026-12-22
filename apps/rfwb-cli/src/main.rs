use std::fs;
use std::io::Write as _;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use anyhow::{bail, Context, Result};
use clap::{Parser, Subcommand, ValueEnum};
use rfwb_bus::{EventSubscriber, RpcClient};
use rfwb_proto::analysis::{
    find_top_peaks, measure_am_depth, measure_channel_power, measure_harmonics_thd,
    measure_ndb_bandwidth, measure_occupied_bw, measure_oip3, measure_phase_noise, measure_snr,
};
use rfwb_proto::bmp::encode_rgb888_to_bmp;
use rfwb_proto::freq::{format_freq_hz, parse_freq_hz};
use rfwb_proto::units::DisplayUnit;
use rfwb_proto::v1::{
    rpc_request::Command, rpc_response::Result as RpcResult, stream_event, CaptureScreenRequest,
    ClearDeviceMarkersRequest, ConfigureSignalGenRequest, ConnectDeviceRequest,
    DeviceMarkerAction, DisconnectDeviceRequest, GetDeviceInfoRequest, GetDeviceMarkersRequest,
    GetExtGainRequest, GetLevelUnitRequest, GetSignalGenStatusRequest, GetStreamStatusRequest,
    GetSweepRequest, InstrumentKind, LevelUnit, ListDevicesRequest, ListPortsRequest,
    ModulationType, OperatingMode, PingRequest, PixelFormat, RawCommandRequest, ScanRequest,
    SetAttenuationRequest, SetCalOutputRequest, SetDeviceMarkerRequest, SetExtGainRequest,
    SetLevelUnitRequest, SetLnaRequest, SetOperatingModeRequest, SetPausedRequest, SetRbwRequest,
    SetRemoteUiRequest, SetRfOutputRequest, SetSweepRequest, SignalGenStatus, StartStreamRequest,
    StopStreamRequest, StorageDeleteRequest, StorageListRequest, StorageReadRequest,
};
use rfwb_proto::{topics, DEFAULT_PUB_URL, DEFAULT_RPC_URL};

/// RF Workbench CLI (`rfwb`) — talks to `rfwbd` over nanomsg NNG.
#[derive(Debug, Parser)]
#[command(name = "rfwb", version, about)]
struct Cli {
    /// NNG REQ/REP daemon endpoint
    #[arg(long, global = true, env = "RFWB_RPC_URL", default_value = DEFAULT_RPC_URL)]
    rpc_url: String,

    /// NNG PUB/SUB daemon endpoint
    #[arg(long, global = true, env = "RFWB_PUB_URL", default_value = DEFAULT_PUB_URL)]
    pub_url: String,

    /// RPC timeout in seconds
    #[arg(long, global = true, default_value_t = 60)]
    timeout_secs: u64,

    #[command(subcommand)]
    cmd: TopCommand,
}

#[derive(Debug, Subcommand)]
enum TopCommand {
    /// Check connectivity with the `rfwbd` NNG daemon
    Ping,

    /// Discover attached USB serial RF instruments on the daemon host
    Ports {
        #[arg(long)]
        all: bool,
    },

    /// Connect the daemon to a USB instrument
    Connect {
        #[arg(short, long)]
        port: Option<String>,

        #[arg(long)]
        id: Option<String>,
    },

    /// Close an active instrument connection in the daemon
    Disconnect {
        #[arg(long)]
        id: Option<String>,
    },

    /// List instruments currently connected in `rfwbd`
    Devices,

    /// Display model, firmware, hardware version, active unit, and battery voltage
    Info {
        #[arg(long)]
        id: Option<String>,
    },

    /// Execute a raw ASCII console command (e.g. `rfwb cmd help` or `rfwb cmd marker`)
    Cmd {
        #[arg(long)]
        id: Option<String>,

        #[arg(required = true, trailing_var_arg = true)]
        words: Vec<String>,
    },

    /// Internal MicroSD card operations (TinySA Ultra)
    Sd {
        #[command(subcommand)]
        action: SdAction,
    },

    /// TinySA control, units, markers, automated measurements, streaming, and signal generator
    Tinysa {
        #[command(subcommand)]
        action: TinySaAction,
    },

    /// Subscribe to the live NNG PUB/SUB stream and print events in real time
    Monitor {
        #[arg(long, default_value = topics::ROOT_PREFIX)]
        topic: String,

        /// Display unit for peak readouts (`dBm`, `dBmV`, `dBmuV`, `Vrms`, `Vpp`, `Watt`, `RAW`)
        #[arg(long, default_value = "dBm")]
        unit: DisplayUnit,
    },
}

#[derive(Debug, Subcommand)]
enum SdAction {
    /// List files and byte sizes on the device SD card (`sd_list`)
    Ls {
        #[arg(long)]
        id: Option<String>,

        pattern: Option<String>,
    },

    /// Download a file from the device SD card to the local PC (`sd_read`)
    Pull {
        #[arg(long)]
        id: Option<String>,

        remote_file: String,

        local_path: Option<PathBuf>,
    },

    /// Delete a file on the device SD card (`sd_delete`)
    Rm {
        #[arg(long)]
        id: Option<String>,

        remote_file: String,
    },
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum OnOff {
    On,
    Off,
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum ModeArg {
    Sa,
    Gen,
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum ModArg {
    Off,
    Am,
    Fm,
}

#[derive(Debug, Subcommand)]
enum TinySaAction {
    /// Query or set the active level unit (`dBm`, `dBmV`, `dBmuV`, `Vrms`, `Vpp`, `Watt`, `RAW`)
    Unit {
        #[arg(long)]
        id: Option<String>,

        /// Unit to apply on the device (`dBm`, `dBmV`, `dBmuV`/`dBuV`, `Vrms`, `Vpp`, `Watt`, `RAW`). Omit to query.
        unit: Option<DisplayUnit>,
    },

    /// Read or configure sweep start/stop frequency (e.g. `--start 144M --stop 148M`)
    Sweep {
        #[arg(long)]
        id: Option<String>,

        #[arg(long)]
        start: Option<String>,

        #[arg(long)]
        stop: Option<String>,

        #[arg(long)]
        points: Option<u32>,
    },

    /// Query or set external gain/attenuation compensation in dB (`-100..+100`; negative = external attenuator, positive = external LNA/preamp)
    ExtGain {
        #[arg(long)]
        id: Option<String>,

        /// External gain in dB (e.g. `-30` for a 30 dB attenuator, `+20` for a 20 dB preamp, `0` to clear). Omit to query.
        #[arg(allow_hyphen_values = true)]
        gain_db: Option<f32>,
    },

    /// Set input attenuator (`auto` or `0..31` dB)
    Atten {
        #[arg(long)]
        id: Option<String>,

        value: String,
    },

    /// Enable or disable the built-in 20 dB LNA (TinySA Ultra)
    Lna {
        #[arg(long)]
        id: Option<String>,

        state: OnOff,
    },

    /// Set resolution bandwidth (`auto` or target kHz such as `10`, `100`, `0.2`)
    Rbw {
        #[arg(long)]
        id: Option<String>,

        value: String,
    },

    /// Pause sweeping
    Pause {
        #[arg(long)]
        id: Option<String>,
    },

    /// Resume sweeping
    Resume {
        #[arg(long)]
        id: Option<String>,
    },

    /// Toggle local device LCD drawing (`off` enables fast remote-only mode on TinySA Ultra)
    Ui {
        #[arg(long)]
        id: Option<String>,

        state: OnOff,

        #[arg(long, default_value = "RF Workbench")]
        banner: String,
    },

    /// Run a single binary `scanraw` sweep, print summary in the chosen unit, and optionally save CSV
    Scan {
        #[arg(long)]
        id: Option<String>,

        #[arg(long)]
        start: String,

        #[arg(long)]
        stop: String,

        #[arg(long, default_value_t = 0)]
        points: u32,

        /// Display & CSV output unit (`dBm`, `dBmV`, `dBmuV`, `Vrms`, `Vpp`, `Watt`, `RAW`)
        #[arg(long, default_value = "dBm")]
        unit: DisplayUnit,

        #[arg(long)]
        csv: Option<PathBuf>,

        #[arg(long)]
        no_publish: bool,
    },

    /// Control hardware markers (`1..8` on TinySA Ultra, `1..4` on Basic)
    Marker {
        #[command(subcommand)]
        cmd: MarkerAction,
    },

    /// Run automated RF spectrum measurements (Harmonics/THD, Channel Power/ACPR, OBW, -N dB BW, SNR, OIP3, AM Depth, Phase Noise, Peaks)
    Measure {
        #[arg(long)]
        id: Option<String>,

        /// Sweep start frequency (uses current device sweep if omitted)
        #[arg(long)]
        start: Option<String>,

        /// Sweep stop frequency (uses current device sweep if omitted)
        #[arg(long)]
        stop: Option<String>,

        /// Sweep points (defaults to 450)
        #[arg(long, default_value_t = 450)]
        points: u32,

        /// Assumed RBW in kHz for noise-density & integrated power normalization (0 = bin width)
        #[arg(long, default_value_t = 0.0)]
        rbw_khz: f64,

        /// Display unit for absolute level readouts (`dBm`, `dBmV`, `dBmuV`, `Vrms`, `Vpp`, `Watt`, `RAW`)
        #[arg(long, default_value = "dBm")]
        unit: DisplayUnit,

        #[command(subcommand)]
        kind: MeasureAction,
    },

    /// Manage continuous background sweep streaming published on NNG PUB0
    Stream {
        #[command(subcommand)]
        cmd: StreamAction,
    },

    /// Switch operating mode between Spectrum Analyzer (`sa`) and Signal Generator (`gen`)
    Mode {
        #[arg(long)]
        id: Option<String>,

        mode: ModeArg,
    },

    /// Signal Generator configuration & RF output controls
    Gen {
        #[command(subcommand)]
        cmd: GenAction,
    },

    /// Control CAL SMA port reference square-wave output (`off`, `1`, `2`, `3`, `4`, `10`, `15`, `30` MHz)
    Cal {
        #[arg(long)]
        id: Option<String>,

        freq_mhz: String,
    },

    /// Capture the TinySA screen over USB and save as a 24-bit `.bmp` image
    Capture {
        #[arg(long)]
        id: Option<String>,

        output: PathBuf,
    },
}

#[derive(Debug, Subcommand)]
enum MarkerAction {
    /// List active hardware markers on the TinySA
    Ls {
        #[arg(long)]
        id: Option<String>,
    },

    /// Position or toggle a hardware marker (`on`, `off`, `peak`, or a frequency like `145.5M`)
    Set {
        #[arg(long)]
        id: Option<String>,

        /// 1-based marker number (1..8 on Ultra, 1..4 on Basic)
        marker_id: u32,

        /// "on", "off", "peak", or a frequency (e.g. "145.5M")
        target: String,
    },

    /// Configure delta marker relative to another marker (`1..8` or `off`)
    Delta {
        #[arg(long)]
        id: Option<String>,

        marker_id: u32,

        /// Reference marker number (1..8) or "off"
        reference: String,
    },

    /// Toggle peak tracking on a hardware marker
    Tracking {
        #[arg(long)]
        id: Option<String>,

        marker_id: u32,

        state: OnOff,
    },

    /// Toggle 1 Hz noise density normalization on a hardware marker
    Noise {
        #[arg(long)]
        id: Option<String>,

        marker_id: u32,

        state: OnOff,
    },

    /// Disable all hardware markers (`marker off`)
    Clear {
        #[arg(long)]
        id: Option<String>,
    },
}

#[derive(Debug, Subcommand)]
enum MeasureAction {
    /// Multi-peak table (up to N distinct peaks sorted strongest-first)
    Peaks {
        #[arg(long, default_value_t = 6)]
        count: usize,

        #[arg(long, default_value_t = 6.0)]
        prominence_db: f64,
    },

    /// Fundamental + harmonics suppression (dBc) and Total Harmonic Distortion (THD %)
    Harmonics {
        /// Optional fundamental carrier frequency hint (e.g. 14.2M)
        #[arg(long)]
        fundamental: Option<String>,

        #[arg(long, default_value_t = 5)]
        orders: u32,
    },

    /// Main & Lower/Upper Adjacent Channel Power and ACPR (dBc)
    ChannelPower {
        #[arg(long)]
        center: Option<String>,

        #[arg(long)]
        width: Option<String>,
    },

    /// ITU Occupied Bandwidth containing X% (default 99%) of total power
    Obw {
        #[arg(long, default_value_t = 99.0)]
        percent: f64,
    },

    /// -N dB passband / signal bandwidth and loaded Q-factor (default -3 dB)
    Bandwidth {
        #[arg(long, default_value_t = 3.0)]
        drop_db: f64,
    },

    /// Carrier Signal-to-Noise Ratio (dB) and Noise Floor
    Snr,

    /// Two-Tone Third-Order Intercept (OIP3 & IMD3 dBc)
    Oip3 {
        #[arg(long)]
        f1: Option<String>,

        #[arg(long)]
        f2: Option<String>,
    },

    /// AM Modulation Depth (%) from carrier and ±mod_freq sidebands
    AmDepth {
        #[arg(long)]
        carrier: Option<String>,

        /// Modulation audio frequency (e.g. 1k or 1000)
        #[arg(long, default_value = "1k")]
        mod_freq: String,
    },

    /// Phase Noise (dBc and dBc/Hz) at carrier + offset
    PhaseNoise {
        #[arg(long)]
        carrier: Option<String>,

        /// Offset frequency from carrier (e.g. 10k, 100k)
        #[arg(long, default_value = "10k")]
        offset: String,
    },
}

#[derive(Debug, Subcommand)]
enum StreamAction {
    Start {
        #[arg(long)]
        id: Option<String>,

        #[arg(long)]
        start: Option<String>,

        #[arg(long)]
        stop: Option<String>,

        #[arg(long, default_value_t = 0)]
        points: u32,

        #[arg(long, default_value_t = 0)]
        interval_ms: u32,
    },

    Stop {
        #[arg(long)]
        id: Option<String>,
    },

    Status {
        #[arg(long)]
        id: Option<String>,
    },
}

#[derive(Debug, Subcommand)]
enum GenAction {
    Status {
        #[arg(long)]
        id: Option<String>,
    },

    Config {
        #[arg(long)]
        id: Option<String>,

        #[arg(long)]
        freq: String,

        #[arg(long, allow_hyphen_values = true)]
        level: f32,

        #[arg(long, value_enum, default_value_t = ModArg::Off)]
        r#mod: ModArg,

        #[arg(long, default_value_t = 1000)]
        mod_freq: u32,

        #[arg(long, default_value_t = 50)]
        am_depth: u32,

        #[arg(long, default_value_t = 3000)]
        fm_dev: u32,
    },

    Output {
        #[arg(long)]
        id: Option<String>,

        state: OnOff,
    },
}

fn main() -> Result<()> {
    let cli = Cli::parse();

    if let TopCommand::Monitor { topic, unit } = cli.cmd {
        return run_monitor(&cli.pub_url, &topic, unit);
    }

    let timeout = Some(Duration::from_secs(cli.timeout_secs));
    let client = RpcClient::connect(&cli.rpc_url, timeout).with_context(|| {
        format!(
            "failed connecting to rfwbd at {} (is `rfwbd` running?)",
            cli.rpc_url
        )
    })?;

    match cli.cmd {
        TopCommand::Ping => {
            if let RpcResult::Ping(p) = client.call(Command::Ping(PingRequest {}))? {
                println!(
                    "rfwbd v{} online ({} connected device(s))",
                    p.daemon_version, p.connected_devices
                );
            }
        }

        TopCommand::Ports { all } => {
            if let RpcResult::ListPorts(resp) = client.call(Command::ListPorts(ListPortsRequest {
                include_unknown: all,
            }))? {
                if resp.ports.is_empty() {
                    println!("No matching USB RF serial ports detected.");
                } else {
                    for p in resp.ports {
                        let hint = InstrumentKind::try_from(p.kind_hint)
                            .unwrap_or(InstrumentKind::Unspecified);
                        println!(
                            "{:<16} VID:PID {:04X}:{:04X}  hint={:?}  product='{}'  serial='{}'",
                            p.port_path, p.usb_vid, p.usb_pid, hint, p.product, p.serial_number
                        );
                    }
                }
            }
        }

        TopCommand::Connect { port, id } => {
            if let RpcResult::ConnectDevice(resp) =
                client.call(Command::ConnectDevice(ConnectDeviceRequest {
                    device_id: id.unwrap_or_default(),
                    port_path: port.unwrap_or_default(),
                    kind: InstrumentKind::Unspecified as i32,
                }))?
            {
                if let Some(d) = resp.device {
                    println!(
                        "Connected [{}] on {} — {} (FW: {}, HW: {})",
                        d.device_id,
                        d.port_path,
                        d.board_name,
                        d.firmware_version,
                        if d.hardware_version.is_empty() {
                            "n/a"
                        } else {
                            &d.hardware_version
                        }
                    );
                }
            }
        }

        TopCommand::Disconnect { id } => {
            if let RpcResult::DisconnectDevice(resp) =
                client.call(Command::DisconnectDevice(DisconnectDeviceRequest {
                    device_id: id.unwrap_or_default(),
                }))?
            {
                println!("Disconnected [{}]", resp.device_id);
            }
        }

        TopCommand::Devices => {
            if let RpcResult::ListDevices(resp) =
                client.call(Command::ListDevices(ListDevicesRequest {}))?
            {
                if resp.devices.is_empty() {
                    println!("No devices currently connected in rfwbd.");
                } else {
                    for d in resp.devices {
                        let mode = OperatingMode::try_from(d.operating_mode)
                            .unwrap_or(OperatingMode::Unspecified);
                        let u = DisplayUnit::from_proto(
                            LevelUnit::try_from(d.active_unit).unwrap_or(LevelUnit::Dbm),
                        );
                        println!(
                            "{:<10} {:<14} {:<23} FW={}  unit={}  ext_gain={:+.1}dB  mode={:?}  stream={}  rf_out={}",
                            d.device_id,
                            d.port_path,
                            d.board_name,
                            d.firmware_version,
                            u,
                            d.ext_gain_db,
                            mode,
                            if d.stream_active { "ON" } else { "off" },
                            if d.rf_output_enabled { "ON" } else { "off" }
                        );
                    }
                }
            }
        }

        TopCommand::Info { id } => {
            if let RpcResult::GetDeviceInfo(info) =
                client.call(Command::GetDeviceInfo(GetDeviceInfoRequest {
                    device_id: id.unwrap_or_default(),
                }))?
            {
                if let Some(d) = info.device {
                    let mode = OperatingMode::try_from(d.operating_mode)
                        .unwrap_or(OperatingMode::Unspecified);
                    let u = DisplayUnit::from_proto(
                        LevelUnit::try_from(d.active_unit).unwrap_or(LevelUnit::Dbm),
                    );
                    println!("Device ID   : {}", d.device_id);
                    println!("Serial Port : {}", d.port_path);
                    println!("Model       : {}", d.board_name);
                    println!("Firmware    : {}", d.firmware_version);
                    if !d.hardware_version.is_empty() {
                        println!("Hardware    : {}", d.hardware_version);
                    }
                    if info.battery_mv > 0 {
                        println!(
                            "Battery     : {:.3} V ({} mV)",
                            (info.battery_mv as f64) / 1000.0,
                            info.battery_mv
                        );
                    }
                    println!("Mode        : {:?}", mode);
                    println!("Active Unit : {}", u);
                    println!(
                        "Ext Gain    : {:+.1} dB ({})",
                        d.ext_gain_db,
                        describe_ext_gain(d.ext_gain_db)
                    );
                    println!("Max Markers : {}", d.max_markers);
                    println!(
                        "RF Output   : {}",
                        if d.rf_output_enabled { "ON" } else { "OFF" }
                    );
                    println!(
                        "Streaming   : {}",
                        if d.stream_active { "ACTIVE" } else { "idle" }
                    );
                    println!("SD Storage  : {}", d.supports_storage);
                    if !info.raw_info.is_empty() {
                        println!("\n--- Device Info ---\n{}", info.raw_info);
                    }
                }
            }
        }

        TopCommand::Cmd { id, words } => {
            let command = words.join(" ");
            if let RpcResult::RawCommand(resp) =
                client.call(Command::RawCommand(RawCommandRequest {
                    device_id: id.unwrap_or_default(),
                    command,
                }))?
            {
                if resp.ui_resumed {
                    eprintln!("[notice] Local UI was re-enabled on the device");
                }
                if !resp.output.is_empty() {
                    println!("{}", resp.output);
                }
            }
        }

        TopCommand::Sd { action } => handle_sd(&client, action)?,

        TopCommand::Tinysa { action } => handle_tinysa(&client, action)?,

        TopCommand::Monitor { .. } => unreachable!(),
    }

    Ok(())
}

fn handle_sd(client: &RpcClient, action: SdAction) -> Result<()> {
    match action {
        SdAction::Ls { id, pattern } => {
            if let RpcResult::StorageList(resp) =
                client.call(Command::StorageList(StorageListRequest {
                    device_id: id.unwrap_or_default(),
                    pattern: pattern.unwrap_or_default(),
                }))?
            {
                if resp.files.is_empty() {
                    println!("SD card is empty (or no files matched pattern).");
                } else {
                    let mut total: u64 = 0;
                    println!("{:<32} {:>12}", "FILENAME", "SIZE (BYTES)");
                    println!("{}", "-".repeat(46));
                    for f in &resp.files {
                        total += f.size_bytes;
                        println!("{:<32} {:>12}", f.name, f.size_bytes);
                    }
                    println!("{}", "-".repeat(46));
                    println!("{} file(s), {} bytes total", resp.files.len(), total);
                }
            }
        }

        SdAction::Pull {
            id,
            remote_file,
            local_path,
        } => {
            let out_path = local_path.unwrap_or_else(|| PathBuf::from(&remote_file));

            if let RpcResult::StorageRead(resp) =
                client.call(Command::StorageRead(StorageReadRequest {
                    device_id: id.unwrap_or_default(),
                    filename: remote_file,
                }))?
            {
                fs::write(&out_path, &resp.data)
                    .with_context(|| format!("failed writing '{}'", out_path.display()))?;
                println!(
                    "Downloaded '{}' -> '{}' ({} bytes)",
                    resp.filename,
                    out_path.display(),
                    resp.data.len()
                );
            }
        }

        SdAction::Rm { id, remote_file } => {
            if let RpcResult::StorageDelete(resp) =
                client.call(Command::StorageDelete(StorageDeleteRequest {
                    device_id: id.unwrap_or_default(),
                    filename: remote_file.clone(),
                }))?
            {
                if resp.deleted {
                    println!("Deleted '{}': {}", remote_file, resp.raw_reply);
                } else {
                    println!(
                        "Device did not confirm deletion of '{}' (reply: '{}')",
                        remote_file, resp.raw_reply
                    );
                }
            }
        }
    }
    Ok(())
}

fn handle_tinysa(client: &RpcClient, action: TinySaAction) -> Result<()> {
    match action {
        TinySaAction::Unit { id, unit } => {
            let device_id = id.unwrap_or_default();
            match unit {
                Some(u) => {
                    if let RpcResult::SetLevelUnit(resp) =
                        client.call(Command::SetLevelUnit(SetLevelUnitRequest {
                            device_id,
                            unit: u.to_proto() as i32,
                        }))?
                    {
                        let applied = DisplayUnit::from_proto(
                            LevelUnit::try_from(resp.unit).unwrap_or(LevelUnit::Dbm),
                        );
                        println!(
                            "Active level unit set to {} (TinySA `trace {}`)",
                            applied,
                            applied.tinysa_trace_word()
                        );
                    }
                }
                None => {
                    if let RpcResult::GetLevelUnit(resp) =
                        client.call(Command::GetLevelUnit(GetLevelUnitRequest { device_id }))?
                    {
                        let cur = DisplayUnit::from_proto(
                            LevelUnit::try_from(resp.unit).unwrap_or(LevelUnit::Dbm),
                        );
                        println!("Active level unit: {}", cur);
                    }
                }
            }
        }

        TinySaAction::Sweep {
            id,
            start,
            stop,
            points,
        } => {
            let device_id = id.unwrap_or_default();
            match (start, stop) {
                (None, None) => {
                    if let RpcResult::GetSweep(resp) =
                        client.call(Command::GetSweep(GetSweepRequest { device_id }))?
                    {
                        if let Some(sw) = resp.sweep {
                            println!(
                                "Sweep: {} .. {} ({} points)",
                                format_freq_hz(sw.start_hz),
                                format_freq_hz(sw.stop_hz),
                                sw.points
                            );
                        }
                    }
                }
                (Some(s), Some(e)) => {
                    let start_hz = parse_freq_hz(&s)?;
                    let stop_hz = parse_freq_hz(&e)?;
                    if let RpcResult::SetSweep(resp) =
                        client.call(Command::SetSweep(SetSweepRequest {
                            device_id,
                            start_hz,
                            stop_hz,
                            points: points.unwrap_or(0),
                        }))?
                    {
                        if let Some(sw) = resp.sweep {
                            println!(
                                "Sweep updated: {} .. {} ({} points)",
                                format_freq_hz(sw.start_hz),
                                format_freq_hz(sw.stop_hz),
                                sw.points
                            );
                        }
                    }
                }
                _ => bail!("provide both --start and --stop to update sweep, or neither to query"),
            }
        }

        TinySaAction::ExtGain { id, gain_db } => {
            let device_id = id.unwrap_or_default();
            match gain_db {
                Some(val) => {
                    if let RpcResult::SetExtGain(resp) =
                        client.call(Command::SetExtGain(SetExtGainRequest {
                            device_id,
                            ext_gain_db: val,
                        }))?
                    {
                        println!(
                            "EXT GAIN set to {:+.1} dB ({})",
                            resp.ext_gain_db,
                            describe_ext_gain(resp.ext_gain_db)
                        );
                    }
                }
                None => {
                    if let RpcResult::GetExtGain(resp) =
                        client.call(Command::GetExtGain(GetExtGainRequest { device_id }))?
                    {
                        println!(
                            "EXT GAIN: {:+.1} dB ({})",
                            resp.ext_gain_db,
                            describe_ext_gain(resp.ext_gain_db)
                        );
                    }
                }
            }
        }

        TinySaAction::Atten { id, value } => {
            let (auto_mode, attenuation_db) = if value.eq_ignore_ascii_case("auto") {
                (true, 0)
            } else {
                let db: u32 = value
                    .parse()
                    .with_context(|| format!("expected 'auto' or 0..31 dB, got '{value}'"))?;
                (false, db)
            };
            client.call(Command::SetAttenuation(SetAttenuationRequest {
                device_id: id.unwrap_or_default(),
                auto_mode,
                attenuation_db,
            }))?;
            println!("Attenuation set to {value}");
        }

        TinySaAction::Lna { id, state } => {
            let enabled = matches!(state, OnOff::On);
            client.call(Command::SetLna(SetLnaRequest {
                device_id: id.unwrap_or_default(),
                enabled,
            }))?;
            println!("LNA {}", if enabled { "enabled" } else { "disabled" });
        }

        TinySaAction::Rbw { id, value } => {
            let (auto_mode, rbw_khz) = if value.eq_ignore_ascii_case("auto") {
                (true, 0.0)
            } else {
                let khz: f32 = value
                    .parse()
                    .with_context(|| format!("expected 'auto' or RBW in kHz, got '{value}'"))?;
                (false, khz)
            };
            client.call(Command::SetRbw(SetRbwRequest {
                device_id: id.unwrap_or_default(),
                auto_mode,
                rbw_khz,
            }))?;
            println!("RBW set to {value}");
        }

        TinySaAction::Pause { id } => {
            client.call(Command::SetPaused(SetPausedRequest {
                device_id: id.unwrap_or_default(),
                paused: true,
            }))?;
            println!("Sweep paused");
        }

        TinySaAction::Resume { id } => {
            client.call(Command::SetPaused(SetPausedRequest {
                device_id: id.unwrap_or_default(),
                paused: false,
            }))?;
            println!("Sweep resumed");
        }

        TinySaAction::Ui { id, state, banner } => {
            let ui_enabled = matches!(state, OnOff::On);
            client.call(Command::SetRemoteUi(SetRemoteUiRequest {
                device_id: id.unwrap_or_default(),
                ui_enabled,
                banner_text: banner,
            }))?;
            println!(
                "Device UI {}",
                if ui_enabled {
                    "enabled (local screen active)"
                } else {
                    "disabled (fast remote-only mode)"
                }
            );
        }

        TinySaAction::Scan {
            id,
            start,
            stop,
            points,
            unit,
            csv,
            no_publish,
        } => {
            let device_id = id.unwrap_or_default();
            if unit == DisplayUnit::Raw {
                let _ = client.call(Command::SetLevelUnit(SetLevelUnitRequest {
                    device_id: device_id.clone(),
                    unit: LevelUnit::Raw as i32,
                }));
            }
            let start_hz = parse_freq_hz(&start)?;
            let stop_hz = parse_freq_hz(&stop)?;
            if let RpcResult::Scan(resp) = client.call(Command::Scan(ScanRequest {
                device_id,
                start_hz,
                stop_hz,
                points,
                publish_stream: !no_publish,
            }))? {
                if let Some(sw) = resp.sweep {
                    let n = sw.levels_dbm.len();
                    if n == 0 {
                        println!("Received empty sweep.");
                        return Ok(());
                    }

                    let mut peak_idx = 0usize;
                    let mut peak_dbm = f32::NEG_INFINITY;
                    let mut min_dbm = f32::INFINITY;

                    for (i, &lvl) in sw.levels_dbm.iter().enumerate() {
                        if lvl > peak_dbm {
                            peak_dbm = lvl;
                            peak_idx = i;
                        }
                        if lvl < min_dbm {
                            min_dbm = lvl;
                        }
                    }

                    let freq_at = |i: usize| -> u64 {
                        if n <= 1 {
                            sw.start_hz
                        } else {
                            sw.start_hz
                                + (((sw.stop_hz - sw.start_hz) as u128 * (i as u128))
                                    / ((n - 1) as u128)) as u64
                        }
                    };

                    println!(
                        "Scan [{}]: {} .. {} ({} pts, unit={})",
                        sw.device_id,
                        format_freq_hz(sw.start_hz),
                        format_freq_hz(sw.stop_hz),
                        n,
                        unit
                    );
                    println!(
                        "  Peak : {:>14} @ {}",
                        unit.format_dbm(peak_dbm as f64),
                        format_freq_hz(freq_at(peak_idx))
                    );
                    println!("  Min  : {:>14}", unit.format_dbm(min_dbm as f64));

                    if let Some(csv_path) = csv {
                        let mut file = fs::File::create(&csv_path).with_context(|| {
                            format!("failed creating CSV '{}'", csv_path.display())
                        })?;
                        writeln!(file, "frequency_hz,level_{}", unit.label())?;
                        for (i, &lvl) in sw.levels_dbm.iter().enumerate() {
                            let val = unit.convert_from_dbm(lvl as f64);
                            if unit.is_linear() {
                                writeln!(file, "{},{:.6e}", freq_at(i), val)?;
                            } else {
                                writeln!(file, "{},{:.3}", freq_at(i), val)?;
                            }
                        }
                        println!("  Saved CSV -> {}", csv_path.display());
                    }
                }
            }
        }

        TinySaAction::Marker { cmd } => handle_marker_cmd(client, cmd)?,

        TinySaAction::Measure {
            id,
            start,
            stop,
            points,
            rbw_khz,
            unit,
            kind,
        } => handle_measure_cmd(client, id, start, stop, points, rbw_khz, unit, kind)?,

        TinySaAction::Stream { cmd } => match cmd {
            StreamAction::Start {
                id,
                start,
                stop,
                points,
                interval_ms,
            } => {
                let (start_hz, stop_hz) = match (start, stop) {
                    (None, None) => (0, 0),
                    (Some(s), Some(e)) => (parse_freq_hz(&s)?, parse_freq_hz(&e)?),
                    _ => bail!(
                        "provide both --start and --stop, or omit both to stream current sweep"
                    ),
                };
                if let RpcResult::StartStream(resp) =
                    client.call(Command::StartStream(StartStreamRequest {
                        device_id: id.unwrap_or_default(),
                        start_hz,
                        stop_hz,
                        points,
                        interval_ms,
                    }))?
                {
                    if let Some(st) = resp.status {
                        println!(
                            "Background sweep stream ACTIVE: {} .. {} ({} pts, interval={} ms)",
                            format_freq_hz(st.start_hz),
                            format_freq_hz(st.stop_hz),
                            st.points,
                            st.interval_ms
                        );
                    }
                }
            }

            StreamAction::Stop { id } => {
                if let RpcResult::StopStream(resp) =
                    client.call(Command::StopStream(StopStreamRequest {
                        device_id: id.unwrap_or_default(),
                    }))?
                {
                    let frames = resp.status.map(|s| s.frames_published).unwrap_or(0);
                    println!("Background sweep stream STOPPED (total frames published: {frames})");
                }
            }

            StreamAction::Status { id } => {
                if let RpcResult::GetStreamStatus(resp) =
                    client.call(Command::GetStreamStatus(GetStreamStatusRequest {
                        device_id: id.unwrap_or_default(),
                    }))?
                {
                    if let Some(st) = resp.status {
                        println!(
                            "Stream: {} | {} .. {} | {} pts | interval={} ms | frames={}",
                            if st.active { "ACTIVE" } else { "STOPPED" },
                            format_freq_hz(st.start_hz),
                            format_freq_hz(st.stop_hz),
                            st.points,
                            st.interval_ms,
                            st.frames_published
                        );
                    }
                }
            }
        },

        TinySaAction::Mode { id, mode } => {
            let proto_mode = match mode {
                ModeArg::Sa => OperatingMode::SpectrumAnalyzer,
                ModeArg::Gen => OperatingMode::SignalGenerator,
            };
            if let RpcResult::SetOperatingMode(resp) =
                client.call(Command::SetOperatingMode(SetOperatingModeRequest {
                    device_id: id.unwrap_or_default(),
                    mode: proto_mode as i32,
                }))?
            {
                if let Some(st) = resp.status {
                    print_siggen_status(&st);
                }
            }
        }

        TinySaAction::Gen { cmd } => match cmd {
            GenAction::Status { id } => {
                if let RpcResult::GetSignalGenStatus(resp) =
                    client.call(Command::GetSignalGenStatus(GetSignalGenStatusRequest {
                        device_id: id.unwrap_or_default(),
                    }))?
                {
                    if let Some(st) = resp.status {
                        print_siggen_status(&st);
                    }
                }
            }

            GenAction::Config {
                id,
                freq,
                level,
                r#mod,
                mod_freq,
                am_depth,
                fm_dev,
            } => {
                let frequency_hz = parse_freq_hz(&freq)?;
                let modulation = match r#mod {
                    ModArg::Off => ModulationType::Off,
                    ModArg::Am => ModulationType::Am,
                    ModArg::Fm => ModulationType::Fm,
                };
                if let RpcResult::ConfigureSignalGen(resp) =
                    client.call(Command::ConfigureSignalGen(ConfigureSignalGenRequest {
                        device_id: id.unwrap_or_default(),
                        frequency_hz,
                        level_dbm: level,
                        modulation: modulation as i32,
                        mod_freq_hz: mod_freq,
                        am_depth_percent: am_depth,
                        fm_deviation_hz: fm_dev,
                    }))?
                {
                    if let Some(st) = resp.status {
                        print_siggen_status(&st);
                    }
                }
            }

            GenAction::Output { id, state } => {
                let enabled = matches!(state, OnOff::On);
                if let RpcResult::SetRfOutput(resp) =
                    client.call(Command::SetRfOutput(SetRfOutputRequest {
                        device_id: id.unwrap_or_default(),
                        enabled,
                    }))?
                {
                    if let Some(st) = resp.status {
                        print_siggen_status(&st);
                    }
                }
            }
        },

        TinySaAction::Cal { id, freq_mhz } => {
            let mhz = if freq_mhz.eq_ignore_ascii_case("off") {
                0
            } else {
                freq_mhz.parse::<u32>().with_context(|| {
                    format!("expected 'off' or MHz integer (1,2,3,4,10,15,30), got '{freq_mhz}'")
                })?
            };
            if let RpcResult::SetCalOutput(resp) =
                client.call(Command::SetCalOutput(SetCalOutputRequest {
                    device_id: id.unwrap_or_default(),
                    frequency_mhz: mhz,
                }))?
            {
                if let Some(st) = resp.status {
                    if st.cal_output_mhz == 0 {
                        println!("CAL output disabled");
                    } else {
                        println!("CAL output set to {} MHz", st.cal_output_mhz);
                    }
                }
            }
        }

        TinySaAction::Capture { id, output } => {
            if let RpcResult::CaptureScreen(cap) =
                client.call(Command::CaptureScreen(CaptureScreenRequest {
                    device_id: id.unwrap_or_default(),
                }))?
            {
                let fmt =
                    PixelFormat::try_from(cap.pixel_format).unwrap_or(PixelFormat::Unspecified);
                if fmt != PixelFormat::Rgb888 {
                    bail!("unexpected capture pixel format: {fmt:?}");
                }
                let bmp_bytes = encode_rgb888_to_bmp(cap.width, cap.height, &cap.pixels)?;
                fs::write(&output, &bmp_bytes)
                    .with_context(|| format!("failed writing '{}'", output.display()))?;
                println!(
                    "Saved {}x{} screenshot -> {} ({} bytes)",
                    cap.width,
                    cap.height,
                    output.display(),
                    bmp_bytes.len()
                );
            }
        }
    }
    Ok(())
}

fn handle_marker_cmd(client: &RpcClient, cmd: MarkerAction) -> Result<()> {
    match cmd {
        MarkerAction::Ls { id } => {
            if let RpcResult::GetDeviceMarkers(resp) =
                client.call(Command::GetDeviceMarkers(GetDeviceMarkersRequest {
                    device_id: id.unwrap_or_default(),
                }))?
            {
                let u = DisplayUnit::from_proto(
                    LevelUnit::try_from(resp.device_unit).unwrap_or(LevelUnit::Dbm),
                );
                print_hw_markers(&resp.markers, u);
            }
        }

        MarkerAction::Set {
            id,
            marker_id,
            target,
        } => {
            let (action, frequency_hz) = if target.eq_ignore_ascii_case("on") {
                (DeviceMarkerAction::On, 0)
            } else if target.eq_ignore_ascii_case("off") {
                (DeviceMarkerAction::Off, 0)
            } else if target.eq_ignore_ascii_case("peak") {
                (DeviceMarkerAction::Peak, 0)
            } else {
                (DeviceMarkerAction::SetFreq, parse_freq_hz(&target)?)
            };

            if let RpcResult::SetDeviceMarker(resp) =
                client.call(Command::SetDeviceMarker(SetDeviceMarkerRequest {
                    device_id: id.unwrap_or_default(),
                    marker_id,
                    action: action as i32,
                    frequency_hz,
                    flag_enabled: false,
                    delta_ref_id: 0,
                }))?
            {
                let u = DisplayUnit::from_proto(
                    LevelUnit::try_from(resp.device_unit).unwrap_or(LevelUnit::Dbm),
                );
                print_hw_markers(&resp.markers, u);
            }
        }

        MarkerAction::Delta {
            id,
            marker_id,
            reference,
        } => {
            let (action, delta_ref_id) = if reference.eq_ignore_ascii_case("off") {
                (DeviceMarkerAction::DeltaOff, 0)
            } else {
                let ref_id: u32 = reference
                    .parse()
                    .with_context(|| format!("expected marker ID or 'off', got '{reference}'"))?;
                (DeviceMarkerAction::Delta, ref_id)
            };

            if let RpcResult::SetDeviceMarker(resp) =
                client.call(Command::SetDeviceMarker(SetDeviceMarkerRequest {
                    device_id: id.unwrap_or_default(),
                    marker_id,
                    action: action as i32,
                    frequency_hz: 0,
                    flag_enabled: false,
                    delta_ref_id,
                }))?
            {
                let u = DisplayUnit::from_proto(
                    LevelUnit::try_from(resp.device_unit).unwrap_or(LevelUnit::Dbm),
                );
                print_hw_markers(&resp.markers, u);
            }
        }

        MarkerAction::Tracking {
            id,
            marker_id,
            state,
        } => {
            if let RpcResult::SetDeviceMarker(resp) =
                client.call(Command::SetDeviceMarker(SetDeviceMarkerRequest {
                    device_id: id.unwrap_or_default(),
                    marker_id,
                    action: DeviceMarkerAction::Tracking as i32,
                    frequency_hz: 0,
                    flag_enabled: matches!(state, OnOff::On),
                    delta_ref_id: 0,
                }))?
            {
                let u = DisplayUnit::from_proto(
                    LevelUnit::try_from(resp.device_unit).unwrap_or(LevelUnit::Dbm),
                );
                print_hw_markers(&resp.markers, u);
            }
        }

        MarkerAction::Noise {
            id,
            marker_id,
            state,
        } => {
            if let RpcResult::SetDeviceMarker(resp) =
                client.call(Command::SetDeviceMarker(SetDeviceMarkerRequest {
                    device_id: id.unwrap_or_default(),
                    marker_id,
                    action: DeviceMarkerAction::Noise as i32,
                    frequency_hz: 0,
                    flag_enabled: matches!(state, OnOff::On),
                    delta_ref_id: 0,
                }))?
            {
                let u = DisplayUnit::from_proto(
                    LevelUnit::try_from(resp.device_unit).unwrap_or(LevelUnit::Dbm),
                );
                print_hw_markers(&resp.markers, u);
            }
        }

        MarkerAction::Clear { id } => {
            client.call(Command::ClearDeviceMarkers(ClearDeviceMarkersRequest {
                device_id: id.unwrap_or_default(),
            }))?;
            println!("All device markers turned off.");
        }
    }
    Ok(())
}

fn print_hw_markers(markers: &[rfwb_proto::v1::DeviceMarkerEntry], device_unit: DisplayUnit) {
    if markers.is_empty() {
        println!("No active hardware markers on device.");
        return;
    }
    println!(
        "{:<8} {:<8} {:<18} {:>16}",
        "MARKER", "INDEX", "FREQUENCY", "VALUE"
    );
    println!("{}", "-".repeat(54));
    for m in markers {
        // `value_in_device_unit` is already converted by TinySA firmware into `device_unit`;
        // convert back to dBm so we can display all SI prefixes uniformly!
        let dbm = device_unit.convert_to_dbm(m.value_in_device_unit as f64);
        println!(
            "M{:<7} {:<8} {:<18} {:>16}",
            m.marker_id,
            m.point_index,
            format_freq_hz(m.frequency_hz),
            device_unit.format_dbm(dbm)
        );
    }
}

#[allow(clippy::too_many_arguments)]
fn handle_measure_cmd(
    client: &RpcClient,
    id: Option<String>,
    start: Option<String>,
    stop: Option<String>,
    points: u32,
    rbw_khz: f64,
    unit: DisplayUnit,
    kind: MeasureAction,
) -> Result<()> {
    let device_id = id.unwrap_or_default();
    if unit == DisplayUnit::Raw {
        let _ = client.call(Command::SetLevelUnit(SetLevelUnitRequest {
            device_id: device_id.clone(),
            unit: LevelUnit::Raw as i32,
        }));
    }

    let (start_hz, stop_hz) = match (start, stop) {
        (Some(s), Some(e)) => (parse_freq_hz(&s)?, parse_freq_hz(&e)?),
        (None, None) => {
            if let RpcResult::GetSweep(resp) = client.call(Command::GetSweep(GetSweepRequest {
                device_id: device_id.clone(),
            }))? {
                let sw = resp.sweep.context("empty sweep response")?;
                (sw.start_hz, sw.stop_hz)
            } else {
                bail!("failed reading current sweep boundaries");
            }
        }
        _ => bail!("specify both --start and --stop, or omit both to use current device sweep"),
    };

    let RpcResult::Scan(scan_resp) = client.call(Command::Scan(ScanRequest {
        device_id,
        start_hz,
        stop_hz,
        points,
        publish_stream: true,
    }))?
    else {
        bail!("unexpected scan response");
    };
    let sw = scan_resp.sweep.context("missing sweep payload")?;
    let rbw_hz = rbw_khz * 1000.0;

    match kind {
        MeasureAction::Peaks {
            count,
            prominence_db,
        } => {
            let peaks = find_top_peaks(
                sw.start_hz,
                sw.stop_hz,
                &sw.levels_dbm,
                count,
                (sw.levels_dbm.len() / 50).max(3),
                prominence_db,
            );
            let p1 = peaks.first().map(|p| p.level_dbm).unwrap_or(0.0);
            println!(
                "Top {} Peak(s) across {} .. {} (unit={}):",
                peaks.len(),
                format_freq_hz(sw.start_hz),
                format_freq_hz(sw.stop_hz),
                unit
            );
            for (idx, p) in peaks.iter().enumerate() {
                println!(
                    "  M{:<2} {:<18} {:>16}   ({:+.2} dBc)",
                    idx + 1,
                    format_freq_hz(p.frequency_hz),
                    unit.format_dbm(p.level_dbm),
                    p.level_dbm - p1
                );
            }
        }

        MeasureAction::Harmonics {
            fundamental,
            orders,
        } => {
            let f_hint = fundamental.as_deref().map(parse_freq_hz).transpose()?;
            let rep = measure_harmonics_thd(
                sw.start_hz,
                sw.stop_hz,
                &sw.levels_dbm,
                f_hint,
                orders,
            )
            .context("could not evaluate harmonics on sweep")?;

            println!(
                "Harmonics & THD (Fundamental: {} @ {}, THD: {:.3}%):",
                format_freq_hz(rep.fundamental_hz),
                unit.format_dbm(rep.fundamental_dbm),
                rep.thd_percent
            );
            for h in &rep.harmonics {
                println!(
                    "  H{:<2} {:<18} {:>16}   {:+.2} dBc",
                    h.order,
                    format_freq_hz(h.frequency_hz),
                    unit.format_dbm(h.level_dbm),
                    h.dbc
                );
            }
            if let Some(worst) = rep.worst_harmonic_dbc {
                println!("  Worst harmonic suppression: {:.2} dBc", worst);
            }
        }

        MeasureAction::ChannelPower { center, width } => {
            let c_hz = center.as_deref().map(parse_freq_hz).transpose()?;
            let w_hz = width.as_deref().map(parse_freq_hz).transpose()?;
            let rep = measure_channel_power(
                sw.start_hz,
                sw.stop_hz,
                &sw.levels_dbm,
                c_hz,
                w_hz,
                rbw_hz,
            )
            .context("could not evaluate channel power")?;

            println!(
                "Channel Power & ACPR (Center: {}, Width: {}):",
                format_freq_hz(rep.center_hz),
                format_freq_hz(rep.channel_width_hz)
            );
            println!(
                "  Main Channel   : {:>16}  ({:.1}% of 3-ch power)",
                unit.format_dbm(rep.main_power_dbm),
                rep.main_share_percent
            );
            println!(
                "  Lower Adjacent : {:>16}  (ACPR: {:+.2} dBc)",
                unit.format_dbm(rep.lower_adj_dbm),
                rep.lower_acpr_dbc
            );
            println!(
                "  Upper Adjacent : {:>16}  (ACPR: {:+.2} dBc)",
                unit.format_dbm(rep.upper_adj_dbm),
                rep.upper_acpr_dbc
            );
        }

        MeasureAction::Obw { percent } => {
            let rep = measure_occupied_bw(
                sw.start_hz,
                sw.stop_hz,
                &sw.levels_dbm,
                percent,
                rbw_hz,
            )
            .context("could not compute Occupied Bandwidth")?;

            println!("Occupied Bandwidth ({:.2}% power):", rep.power_percent);
            println!("  OBW         : {}", format_freq_hz(rep.obw_hz));
            println!("  Center      : {}", format_freq_hz(rep.center_hz));
            println!(
                "  Band Edges  : {} .. {}",
                format_freq_hz(rep.low_hz),
                format_freq_hz(rep.high_hz)
            );
            println!(
                "  Total Power : {}",
                unit.format_dbm(rep.total_power_dbm)
            );
        }

        MeasureAction::Bandwidth { drop_db } => {
            let rep =
                measure_ndb_bandwidth(sw.start_hz, sw.stop_hz, &sw.levels_dbm, drop_db)
                    .context("could not compute -N dB bandwidth")?;

            println!("-{:.1} dB Bandwidth & Q-Factor:", rep.drop_db);
            println!(
                "  Peak   : {} @ {}",
                unit.format_dbm(rep.peak_dbm),
                format_freq_hz(rep.peak_freq_hz)
            );
            println!("  Width  : {}", format_freq_hz(rep.bandwidth_hz));
            println!("  Center : {}", format_freq_hz(rep.center_hz));
            println!(
                "  Edges  : {} .. {}",
                format_freq_hz(rep.low_hz),
                format_freq_hz(rep.high_hz)
            );
            println!("  Q      : {:.2}", rep.q_factor);
        }

        MeasureAction::Snr => {
            let rep = measure_snr(sw.start_hz, sw.stop_hz, &sw.levels_dbm, rbw_hz)
                .context("could not compute SNR")?;
            println!("Signal-to-Noise Ratio:");
            println!(
                "  Carrier Peak : {} @ {}",
                unit.format_dbm(rep.peak_dbm),
                format_freq_hz(rep.peak_freq_hz)
            );
            println!("  Noise Floor  : {}", unit.format_dbm(rep.noise_floor_dbm));
            println!("  SNR          : {:.2} dB", rep.snr_db);
            if let Some(nd) = rep.noise_density_dbm_hz {
                println!("  Noise Density: {:.2} dBm/Hz", nd);
            }
        }

        MeasureAction::Oip3 { f1, f2 } => {
            let h1 = f1.as_deref().map(parse_freq_hz).transpose()?;
            let h2 = f2.as_deref().map(parse_freq_hz).transpose()?;
            let rep = measure_oip3(sw.start_hz, sw.stop_hz, &sw.levels_dbm, h1, h2)
                .context("could not locate two tones and IM3 products within sweep span")?;

            println!("Two-Tone OIP3 / IMD3:");
            println!(
                "  Tone 1     : {} @ {}",
                unit.format_dbm(rep.p1_dbm),
                format_freq_hz(rep.f1_hz)
            );
            println!(
                "  Tone 2     : {} @ {}",
                unit.format_dbm(rep.p2_dbm),
                format_freq_hz(rep.f2_hz)
            );
            println!(
                "  IM3 Lower  : {} @ {} ({:+.2} dBc)  => OIP3 Low  = {:+.2} dBm",
                unit.format_dbm(rep.im3_low_dbm),
                format_freq_hz(rep.im3_low_hz),
                rep.im3_low_dbc,
                rep.oip3_low_dbm
            );
            println!(
                "  IM3 Upper  : {} @ {} ({:+.2} dBc)  => OIP3 High = {:+.2} dBm",
                unit.format_dbm(rep.im3_high_dbm),
                format_freq_hz(rep.im3_high_hz),
                rep.im3_high_dbc,
                rep.oip3_high_dbm
            );
        }

        MeasureAction::AmDepth { carrier, mod_freq } => {
            let c_hz = carrier.as_deref().map(parse_freq_hz).transpose()?;
            let m_hz = parse_freq_hz(&mod_freq)?;
            let rep = measure_am_depth(sw.start_hz, sw.stop_hz, &sw.levels_dbm, c_hz, m_hz)
                .context("carrier ± mod_freq sidebands do not fit inside sweep span")?;

            println!("AM Modulation Depth:");
            println!(
                "  Carrier    : {} @ {}",
                unit.format_dbm(rep.carrier_dbm),
                format_freq_hz(rep.carrier_hz)
            );
            println!(
                "  LSB / USB  : {} / {}",
                unit.format_dbm(rep.lsb_dbm),
                unit.format_dbm(rep.usb_dbm)
            );
            println!("  Sidebands  : {:+.2} dBc (avg)", rep.avg_sideband_dbc);
            println!("  AM Depth   : {:.1}%", rep.depth_percent);
        }

        MeasureAction::PhaseNoise { carrier, offset } => {
            let c_hz = carrier.as_deref().map(parse_freq_hz).transpose()?;
            let off_hz = parse_freq_hz(&offset)? as i64;
            let rep =
                measure_phase_noise(sw.start_hz, sw.stop_hz, &sw.levels_dbm, c_hz, off_hz, rbw_hz)
                    .context("carrier + offset falls outside sweep span")?;

            println!("Phase Noise @ +{} offset:", format_freq_hz(off_hz as u64));
            println!(
                "  Carrier      : {} @ {}",
                unit.format_dbm(rep.carrier_dbm),
                format_freq_hz(rep.carrier_hz)
            );
            println!(
                "  Offset Level : {} @ {} ({:+.2} dBc)",
                unit.format_dbm(rep.offset_level_dbm),
                format_freq_hz(rep.measure_freq_hz),
                rep.dbc
            );
            if let Some(pn) = rep.dbc_per_hz {
                println!("  Phase Noise  : {:.2} dBc/Hz", pn);
            } else {
                println!("  (Pass --rbw-khz <khz> to compute normalized dBc/Hz)");
            }
        }
    }

    Ok(())
}

fn print_siggen_status(st: &SignalGenStatus) {
    let mode = OperatingMode::try_from(st.mode).unwrap_or(OperatingMode::Unspecified);
    let m = ModulationType::try_from(st.modulation).unwrap_or(ModulationType::Unspecified);
    println!(
        "Mode: {:?} | RF Output: {} | Carrier: {} @ {:.1} dBm | Mod: {:?} (tone={} Hz, AM={}% / FM dev={} Hz) | CAL: {}",
        mode,
        if st.rf_output_enabled { "ON" } else { "OFF" },
        format_freq_hz(st.frequency_hz),
        st.level_dbm,
        m,
        st.mod_freq_hz,
        st.am_depth_percent,
        st.fm_deviation_hz,
        if st.cal_output_mhz == 0 {
            "OFF".to_string()
        } else {
            format!("{} MHz", st.cal_output_mhz)
        }
    );
}

fn run_monitor(pub_url: &str, topic_prefix: &str, unit: DisplayUnit) -> Result<()> {
    let sub = EventSubscriber::connect(pub_url, topic_prefix, Some(Duration::from_millis(250)))
        .with_context(|| format!("failed subscribing to NNG PUB endpoint {pub_url}"))?;

    let stop = Arc::new(AtomicBool::new(false));
    let stop_sig = stop.clone();
    ctrlc::set_handler(move || {
        stop_sig.store(true, Ordering::Relaxed);
    })
    .context("failed installing Ctrl-C handler")?;

    println!(
        "Subscribed to {pub_url} (prefix='{topic_prefix}', unit={unit}). Press Ctrl-C to exit."
    );

    while !stop.load(Ordering::Relaxed) {
        if let Some((topic, ev)) = sub.recv()? {
            match ev.payload {
                Some(stream_event::Payload::Sweep(sw)) => {
                    let peak = sw
                        .levels_dbm
                        .iter()
                        .copied()
                        .fold(f32::NEG_INFINITY, f32::max);
                    let u = if sw.is_raw { DisplayUnit::Raw } else { unit };
                    println!(
                        "[{topic} #{}] sweep {}..{} ({} pts, peak={})",
                        sw.sequence,
                        format_freq_hz(sw.start_hz),
                        format_freq_hz(sw.stop_hz),
                        sw.levels_dbm.len(),
                        u.format_dbm(peak as f64)
                    );
                }
                Some(stream_event::Payload::DeviceState(st)) => {
                    let u = DisplayUnit::from_proto(
                        LevelUnit::try_from(st.active_unit).unwrap_or(LevelUnit::Dbm),
                    );
                    println!(
                        "[{topic}] connected={} stream={} unit={} ext_gain={:+.1}dB rf_out={} ui_resumed={} msg='{}'",
                        st.connected,
                        st.stream_active,
                        u,
                        st.ext_gain_db,
                        st.rf_output_enabled,
                        st.ui_resumed,
                        st.message
                    );
                }
                None => {
                    println!("[{topic}] (empty event)");
                }
            }
        }
    }
    Ok(())
}

fn describe_ext_gain(ext_gain_db: f32) -> String {
    if ext_gain_db < -0.05 {
        format!("{:.1} dB external attenuator / loss", -ext_gain_db)
    } else if ext_gain_db > 0.05 {
        format!("+{:.1} dB external amplifier / LNA", ext_gain_db)
    } else {
        "none (0 dB direct)".to_string()
    }
}
