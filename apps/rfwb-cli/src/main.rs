use std::fs;
use std::io::Write as _;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use anyhow::{bail, Context, Result};
use clap::{Parser, Subcommand, ValueEnum};
use rfwb_bus::{EventSubscriber, RpcClient};
use rfwb_proto::bmp::encode_rgb888_to_bmp;
use rfwb_proto::freq::{format_freq_hz, parse_freq_hz};
use rfwb_proto::v1::{
    rpc_request::Command, rpc_response::Result as RpcResult, stream_event, CaptureScreenRequest,
    ConfigureSignalGenRequest, ConnectDeviceRequest, DisconnectDeviceRequest, GetDeviceInfoRequest,
    GetSignalGenStatusRequest, GetStreamStatusRequest, GetSweepRequest, InstrumentKind,
    ListDevicesRequest, ListPortsRequest, ModulationType, OperatingMode, PingRequest, PixelFormat,
    RawCommandRequest, ScanRequest, SetAttenuationRequest, SetCalOutputRequest, SetLnaRequest,
    SetOperatingModeRequest, SetPausedRequest, SetRbwRequest, SetRemoteUiRequest,
    SetRfOutputRequest, SetSweepRequest, SignalGenStatus, StartStreamRequest, StopStreamRequest,
    StorageDeleteRequest, StorageListRequest, StorageReadRequest,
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
        /// Include non-RF / unknown serial ports
        #[arg(long)]
        all: bool,
    },

    /// Connect the daemon to a USB instrument
    Connect {
        /// Serial port path (e.g. /dev/ttyACM0). Auto-selects first RF port if omitted.
        #[arg(short, long)]
        port: Option<String>,

        /// Logical device ID to assign (e.g. ultra0)
        #[arg(long)]
        id: Option<String>,
    },

    /// Close an active instrument connection in the daemon
    Disconnect {
        /// Logical device ID (uses the sole connected device if omitted)
        #[arg(long)]
        id: Option<String>,
    },

    /// List instruments currently connected in `rfwbd`
    Devices,

    /// Display model, firmware, hardware version, and battery voltage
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

    /// TinySA control, streaming, signal generator, and screen capture
    Tinysa {
        #[command(subcommand)]
        action: TinySaAction,
    },

    /// Subscribe to the live NNG PUB/SUB stream and print events in real time
    Monitor {
        /// Topic prefix filter (defaults to "rfwb." for all events)
        #[arg(long, default_value = topics::ROOT_PREFIX)]
        topic: String,
    },
}

#[derive(Debug, Subcommand)]
enum SdAction {
    /// List files and byte sizes on the device SD card (`sd_list`)
    Ls {
        #[arg(long)]
        id: Option<String>,

        /// Optional filename glob pattern (e.g. "*.bmp" or "*.csv")
        pattern: Option<String>,
    },

    /// Download a file from the device SD card to the local PC (`sd_read`)
    Pull {
        #[arg(long)]
        id: Option<String>,

        /// Filename on the SD card (e.g. "-0.bmp")
        remote_file: String,

        /// Destination path on the PC (defaults to `./<remote_file>`)
        local_path: Option<PathBuf>,
    },

    /// Delete a file on the device SD card (`sd_delete`)
    Rm {
        #[arg(long)]
        id: Option<String>,

        /// Filename on the SD card to delete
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
    /// Spectrum Analyzer (`mode low input`, RF output forced OFF)
    Sa,
    /// Signal Generator (`mode low output`, RF output defaults OFF)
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

    /// Set input attenuator (`auto` or `0..31` dB)
    Atten {
        #[arg(long)]
        id: Option<String>,

        /// Either "auto" or an integer 0..=31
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

        /// Optional banner text displayed on the TinySA Ultra screen while `ui off`
        #[arg(long, default_value = "RF Workbench")]
        banner: String,
    },

    /// Run a single binary `scanraw` sweep, print peak/floor summary, optionally save CSV
    Scan {
        #[arg(long)]
        id: Option<String>,

        #[arg(long)]
        start: String,

        #[arg(long)]
        stop: String,

        #[arg(long, default_value_t = 0)]
        points: u32,

        #[arg(long)]
        csv: Option<PathBuf>,

        #[arg(long)]
        no_publish: bool,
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

        /// "off" or frequency in MHz (1, 2, 3, 4, 10, 15, 30)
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
enum StreamAction {
    /// Start (or update) continuous background sweep streaming on `rfwbd`
    Start {
        #[arg(long)]
        id: Option<String>,

        /// Optional start frequency (uses device's current sweep if omitted)
        #[arg(long)]
        start: Option<String>,

        /// Optional stop frequency (uses device's current sweep if omitted)
        #[arg(long)]
        stop: Option<String>,

        /// Sweep points (0 = model default: 450 on Ultra, 290 on Basic)
        #[arg(long, default_value_t = 0)]
        points: u32,

        /// Extra delay between sweeps in milliseconds (0 = back-to-back)
        #[arg(long, default_value_t = 0)]
        interval_ms: u32,
    },

    /// Stop continuous background sweep streaming
    Stop {
        #[arg(long)]
        id: Option<String>,
    },

    /// Query background sweep stream status and frame count
    Status {
        #[arg(long)]
        id: Option<String>,
    },
}

#[derive(Debug, Subcommand)]
enum GenAction {
    /// Show current Signal Generator & CAL output status
    Status {
        #[arg(long)]
        id: Option<String>,
    },

    /// Configure CW frequency, output level (dBm), and optional AM/FM modulation
    Config {
        #[arg(long)]
        id: Option<String>,

        /// Carrier frequency (e.g. 145.5M, 10M, 433.92MHz)
        #[arg(long)]
        freq: String,

        /// Output level in dBm (e.g. -30.0; range -76..-6 on Ultra)
        #[arg(long, allow_hyphen_values = true)]
        level: f32,

        /// Modulation mode (`off`, `am`, `fm`)
        #[arg(long, value_enum, default_value_t = ModArg::Off)]
        r#mod: ModArg,

        /// Modulation audio tone frequency in Hz (100..6000)
        #[arg(long, default_value_t = 1000)]
        mod_freq: u32,

        /// AM modulation depth in % (10..100, Ultra)
        #[arg(long, default_value_t = 50)]
        am_depth: u32,

        /// FM frequency deviation in Hz (e.g. 3000 for NFM, 75000 for WFM, Ultra)
        #[arg(long, default_value_t = 3000)]
        fm_dev: u32,
    },

    /// Explicitly enable or disable Signal Generator RF output (`on` / `off`)
    Output {
        #[arg(long)]
        id: Option<String>,

        state: OnOff,
    },
}

fn main() -> Result<()> {
    let cli = Cli::parse();

    if let TopCommand::Monitor { topic } = cli.cmd {
        return run_monitor(&cli.pub_url, &topic);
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
                        println!(
                            "{:<10} {:<14} {:<23} FW={}  mode={:?}  stream={}  rf_out={}",
                            d.device_id,
                            d.port_path,
                            d.board_name,
                            d.firmware_version,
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
                    println!("RF Output   : {}", if d.rf_output_enabled { "ON" } else { "OFF" });
                    println!("Streaming   : {}", if d.stream_active { "ACTIVE" } else { "idle" });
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
            csv,
            no_publish,
        } => {
            let start_hz = parse_freq_hz(&start)?;
            let stop_hz = parse_freq_hz(&stop)?;
            if let RpcResult::Scan(resp) = client.call(Command::Scan(ScanRequest {
                device_id: id.unwrap_or_default(),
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
                        "Scan [{}]: {} .. {} ({} pts)",
                        sw.device_id,
                        format_freq_hz(sw.start_hz),
                        format_freq_hz(sw.stop_hz),
                        n
                    );
                    println!(
                        "  Peak : {:6.2} dBm @ {}",
                        peak_dbm,
                        format_freq_hz(freq_at(peak_idx))
                    );
                    println!("  Min  : {:6.2} dBm", min_dbm);

                    if let Some(csv_path) = csv {
                        let mut file = fs::File::create(&csv_path).with_context(|| {
                            format!("failed creating CSV '{}'", csv_path.display())
                        })?;
                        writeln!(file, "frequency_hz,level_dbm")?;
                        for (i, &lvl) in sw.levels_dbm.iter().enumerate() {
                            writeln!(file, "{},{:.3}", freq_at(i), lvl)?;
                        }
                        println!("  Saved CSV -> {}", csv_path.display());
                    }
                }
            }
        }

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
                    _ => bail!("provide both --start and --stop, or omit both to stream current sweep"),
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
                    format!(
                        "expected 'off' or MHz integer (1,2,3,4,10,15,30), got '{freq_mhz}'"
                    )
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

fn run_monitor(pub_url: &str, topic_prefix: &str) -> Result<()> {
    let sub = EventSubscriber::connect(pub_url, topic_prefix, Some(Duration::from_millis(250)))
        .with_context(|| format!("failed subscribing to NNG PUB endpoint {pub_url}"))?;

    let stop = Arc::new(AtomicBool::new(false));
    let stop_sig = stop.clone();
    ctrlc::set_handler(move || {
        stop_sig.store(true, Ordering::Relaxed);
    })
    .context("failed installing Ctrl-C handler")?;

    println!("Subscribed to {pub_url} (prefix='{topic_prefix}'). Press Ctrl-C to exit.");

    while !stop.load(Ordering::Relaxed) {
        if let Some((topic, ev)) = sub.recv()? {
            match ev.payload {
                Some(stream_event::Payload::Sweep(sw)) => {
                    let peak = sw
                        .levels_dbm
                        .iter()
                        .copied()
                        .fold(f32::NEG_INFINITY, f32::max);
                    println!(
                        "[{topic} #{}] sweep {}..{} ({} pts, peak={peak:.2} dBm)",
                        sw.sequence,
                        format_freq_hz(sw.start_hz),
                        format_freq_hz(sw.stop_hz),
                        sw.levels_dbm.len()
                    );
                }
                Some(stream_event::Payload::DeviceState(st)) => {
                    println!(
                        "[{topic}] connected={} stream={} rf_out={} ui_resumed={} msg='{}'",
                        st.connected,
                        st.stream_active,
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
