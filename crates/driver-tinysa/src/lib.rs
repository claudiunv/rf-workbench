//! TinySA (Basic, Ultra, Ultra+) instrument driver built on `rfwb-serial::ChibiShell`.

use std::io::{Read, Write};
use std::time::Duration;

use rfwb_serial::{ChibiShell, SerialError, TextReply};
use serialport::SerialPort;
use thiserror::Error;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TinySaKind {
    Basic,
    Ultra,
}

#[derive(Debug, Clone)]
pub struct TinySaProfile {
    pub kind: TinySaKind,
    pub board_name: String,
    pub firmware_version: String,
    pub hardware_version: String,
    pub raw_version: String,
    pub raw_info: String,
    pub max_sweep_points: u32,
    pub max_markers: u32,
    pub screen_width: u32,
    pub screen_height: u32,
    pub scanraw_dbm_offset: f32,
    pub supports_storage: bool,
    pub supports_lna: bool,
    pub supports_remote_ui: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TinySaUnit {
    #[default]
    Dbm,
    Dbmv,
    Dbuv,
    Vrms,
    Vpp,
    Watt,
    Raw,
}

impl TinySaUnit {
    pub fn trace_word(self) -> &'static str {
        match self {
            Self::Dbm => "dBm",
            Self::Dbmv => "dBmV",
            Self::Dbuv => "dBuV",
            Self::Vrms => "V",
            Self::Vpp => "Vpp",
            Self::Watt => "W",
            Self::Raw => "RAW",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HwMarker {
    pub id: u32,
    pub point_index: u32,
    pub frequency_hz: u64,
    pub value: f32,
}

#[derive(Debug, Clone, Copy)]
pub enum HwMarkerOp {
    On,
    Off,
    Peak,
    SetFreq(u64),
    Tracking(bool),
    Noise(bool),
    Delta(u32),
    DeltaOff,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SweepSettings {
    pub start_hz: u64,
    pub stop_hz: u64,
    pub points: u32,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SdFile {
    pub name: String,
    pub size_bytes: u64,
}

#[derive(Debug, Clone)]
pub struct ScreenCapture {
    pub width: u32,
    pub height: u32,
    /// Packed RGB888 pixels (`width * height * 3` bytes, row-major top-to-bottom).
    pub rgb888: Vec<u8>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OperatingModeKind {
    SpectrumAnalyzer,
    SignalGenerator,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SignalModulation {
    Off,
    Am,
    Fm,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SignalGenState {
    pub mode: OperatingModeKind,
    pub rf_output_enabled: bool,
    pub frequency_hz: u64,
    pub level_dbm: f32,
    pub modulation: SignalModulation,
    pub mod_freq_hz: u32,
    pub am_depth_percent: u32,
    pub fm_deviation_hz: u32,
    /// CAL port reference frequency in MHz (`0` = off, or `1, 2, 3, 4, 10, 15, 30`).
    pub cal_output_mhz: u32,
}

impl Default for SignalGenState {
    fn default() -> Self {
        Self {
            mode: OperatingModeKind::SpectrumAnalyzer,
            rf_output_enabled: false,
            frequency_hz: 10_000_000,
            level_dbm: -30.0,
            modulation: SignalModulation::Off,
            mod_freq_hz: 1000,
            am_depth_percent: 50,
            fm_deviation_hz: 3000,
            cal_output_mhz: 0,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct SignalGenUpdate {
    pub frequency_hz: u64,
    pub level_dbm: f32,
    pub modulation: SignalModulation,
    pub mod_freq_hz: u32,
    pub am_depth_percent: u32,
    pub fm_deviation_hz: u32,
}

#[derive(Debug, Error)]
pub enum TinySaError {
    #[error("serial transport error: {0}")]
    Serial(#[from] SerialError),

    #[error("feature '{0}' is only supported on TinySA Ultra models")]
    UnsupportedOnModel(&'static str),

    #[error("invalid parameter: {0}")]
    InvalidParameter(String),

    #[error("binary command '{0}' cannot be executed as raw ASCII text; use its dedicated RPC")]
    BinaryCommandDisallowed(String),

    #[error("TinySA device reported error: {0}")]
    Device(String),

    #[error("unexpected response from TinySA: {0}")]
    Parse(String),
}

pub struct TinySaDriver<S: Read + Write> {
    shell: ChibiShell<S>,
    profile: TinySaProfile,
    siggen: SignalGenState,
    active_unit: TinySaUnit,
    ext_gain_db: f32,
}

impl TinySaDriver<Box<dyn SerialPort>> {
    /// Open a physical serial port, synchronize with `ch> `, and probe the TinySA model/firmware.
    pub fn open(port_path: &str) -> Result<Self, TinySaError> {
        let shell = ChibiShell::open(port_path, Duration::from_secs(4))?;
        let mut drv = Self::from_shell(shell)?;
        let _ = drv.get_ext_gain();
        Ok(drv)
    }
}

impl<S: Read + Write> TinySaDriver<S> {
    /// Construct a `TinySaDriver` from an already-synchronized `ChibiShell` and probe device identity.
    pub fn from_shell(mut shell: ChibiShell<S>) -> Result<Self, TinySaError> {
        let ver_reply = shell.exec_text("version")?;
        let info_reply = shell.exec_text("info")?;

        let profile = parse_profile(&ver_reply.text, &info_reply.text)?;
        Ok(Self {
            shell,
            profile,
            siggen: SignalGenState::default(),
            active_unit: TinySaUnit::Dbm,
            ext_gain_db: 0.0,
        })
    }

    pub fn profile(&self) -> &TinySaProfile {
        &self.profile
    }

    pub fn signal_gen_state(&self) -> SignalGenState {
        self.siggen
    }

    pub fn active_unit(&self) -> TinySaUnit {
        self.active_unit
    }

    pub fn ext_gain_db(&self) -> f32 {
        self.ext_gain_db
    }

    /// Refresh `version` and `info` metadata from the device.
    pub fn refresh_profile(&mut self) -> Result<&TinySaProfile, TinySaError> {
        let ver_reply = self.shell.exec_text("version")?;
        let info_reply = self.shell.exec_text("info")?;
        self.profile = parse_profile(&ver_reply.text, &info_reply.text)?;
        Ok(&self.profile)
    }

    /// Execute an arbitrary text command while guarding against binary commands that would desync the shell.
    pub fn raw_command(&mut self, command: &str) -> Result<TextReply, TinySaError> {
        let trimmed = command.trim();
        let verb = trimmed
            .split_whitespace()
            .next()
            .unwrap_or_default()
            .to_ascii_lowercase();

        if matches!(verb.as_str(), "capture" | "scanraw" | "sd_read")
            || (verb == "refresh" && !trimmed.to_ascii_lowercase().ends_with("off"))
        {
            return Err(TinySaError::BinaryCommandDisallowed(verb));
        }

        let reply = self.shell.exec_text(trimmed)?;
        Ok(reply)
    }

    /// Read battery voltage in millivolts (`vbat` -> e.g. `"4128 mV"`).
    pub fn battery_mv(&mut self) -> Result<u32, TinySaError> {
        let reply = self.shell.exec_text("vbat")?;
        check_device_status_error(&reply.text)?;

        let token = reply
            .text
            .split_whitespace()
            .next()
            .ok_or_else(|| TinySaError::Parse(format!("empty vbat response: '{}'", reply.text)))?;

        token
            .parse::<u32>()
            .map_err(|_| TinySaError::Parse(format!("failed parsing vbat from '{}'", reply.text)))
    }

    /// Query current sweep start, stop, and point count (`sweep`).
    pub fn get_sweep(&mut self) -> Result<SweepSettings, TinySaError> {
        let reply = self.shell.exec_text("sweep")?;
        check_device_status_error(&reply.text)?;

        let nums: Vec<u64> = reply
            .text
            .split_whitespace()
            .filter_map(|tok| tok.parse::<u64>().ok())
            .collect();

        if nums.len() < 2 {
            return Err(TinySaError::Parse(format!(
                "could not parse sweep boundaries from '{}'",
                reply.text
            )));
        }

        let points = nums
            .get(2)
            .copied()
            .unwrap_or(self.profile.max_sweep_points as u64) as u32;

        Ok(SweepSettings {
            start_hz: nums[0],
            stop_hz: nums[1],
            points,
        })
    }

    /// Configure sweep start/stop frequency (Hz) and optional point count.
    pub fn set_sweep(
        &mut self,
        start_hz: u64,
        stop_hz: u64,
        points: Option<u32>,
    ) -> Result<SweepSettings, TinySaError> {
        if start_hz > stop_hz {
            return Err(TinySaError::InvalidParameter(format!(
                "start_hz ({start_hz}) must be <= stop_hz ({stop_hz})"
            )));
        }
        if let Some(pts) = points {
            if pts > self.profile.max_sweep_points {
                return Err(TinySaError::InvalidParameter(format!(
                    "sweep points {pts} exceeds model display limit {} (use scan_raw for unlimited points)",
                    self.profile.max_sweep_points
                )));
            }
        }

        let cmd = match points {
            Some(pts) if pts > 0 => format!("sweep {start_hz} {stop_hz} {pts}"),
            _ => format!("sweep {start_hz} {stop_hz}"),
        };
        let reply = self.shell.exec_text(&cmd)?;
        check_device_status_error(&reply.text)?;

        self.get_sweep()
    }

    /// Configure input step attenuator (`attenuate auto` or `attenuate 0..31`).
    pub fn set_attenuation(&mut self, auto_mode: bool, db: u32) -> Result<(), TinySaError> {
        let cmd = if auto_mode {
            "attenuate auto".to_string()
        } else {
            if db > 31 {
                return Err(TinySaError::InvalidParameter(format!(
                    "attenuation {db} dB out of range (0..=31)"
                )));
            }
            format!("attenuate {db}")
        };
        let reply = self.shell.exec_text(&cmd)?;
        check_device_status_error(&reply.text)
    }

    /// Enable or disable the built-in 20 dB LNA on TinySA Ultra (`lna on|off`).
    pub fn set_lna(&mut self, enabled: bool) -> Result<(), TinySaError> {
        if !self.profile.supports_lna {
            return Err(TinySaError::UnsupportedOnModel("lna"));
        }
        let cmd = if enabled { "lna on" } else { "lna off" };
        let reply = self.shell.exec_text(cmd)?;
        check_device_status_error(&reply.text)
    }

    /// Set resolution bandwidth (`rbw auto` or `rbw <khz>`).
    pub fn set_rbw(&mut self, auto_mode: bool, rbw_khz: f32) -> Result<(), TinySaError> {
        let cmd = if auto_mode {
            "rbw auto".to_string()
        } else {
            if rbw_khz <= 0.0 {
                return Err(TinySaError::InvalidParameter(
                    "rbw_khz must be > 0".to_string(),
                ));
            }
            // Format cleanly without trailing zeros if integer-like.
            if (rbw_khz - rbw_khz.round()).abs() < 1e-4 {
                format!("rbw {}", rbw_khz.round() as u32)
            } else {
                format!("rbw {rbw_khz:.2}")
            }
        };
        let reply = self.shell.exec_text(&cmd)?;
        check_device_status_error(&reply.text)
    }

    /// Pause or resume sweeping (`pause` / `resume`).
    pub fn set_paused(&mut self, paused: bool) -> Result<(), TinySaError> {
        let cmd = if paused { "pause" } else { "resume" };
        let reply = self.shell.exec_text(cmd)?;
        check_device_status_error(&reply.text)
    }

    /// Toggle local LCD UI drawing on TinySA Ultra (`ui on` or `ui off ["banner"]`).
    pub fn set_remote_ui(&mut self, ui_enabled: bool, banner: &str) -> Result<(), TinySaError> {
        if !self.profile.supports_remote_ui {
            return Err(TinySaError::UnsupportedOnModel("ui"));
        }
        let cmd = if ui_enabled {
            "ui on".to_string()
        } else if banner.trim().is_empty() {
            "ui off".to_string()
        } else {
            let clean: String = banner
                .chars()
                .filter(|&c| c != '"' && c != '\r' && c != '\n')
                .collect();
            format!("ui off \"{clean}\"")
        };
        let reply = self.shell.exec_text(&cmd)?;
        check_device_status_error(&reply.text)
    }

    /// Perform a binary `scanraw` across `[start_hz, stop_hz]` with `points` samples, returning dBm values.
    pub fn scan_raw(
        &mut self,
        start_hz: u64,
        stop_hz: u64,
        points: u32,
    ) -> Result<Vec<f32>, TinySaError> {
        if start_hz > stop_hz {
            return Err(TinySaError::InvalidParameter(format!(
                "start_hz ({start_hz}) must be <= stop_hz ({stop_hz})"
            )));
        }
        let pts = if points == 0 {
            self.profile.max_sweep_points
        } else {
            points
        } as usize;

        // Scale timeout for large point counts or narrow RBWs.
        let timeout = Duration::from_secs(10) + Duration::from_millis((pts as u64) * 20);
        let raw_samples = self.shell.exec_scanraw(start_hz, stop_hz, pts, timeout)?;

        let offset = self.profile.scanraw_dbm_offset;
        let levels = raw_samples
            .into_iter()
            .map(|raw| (raw as f32) / 32.0 - offset)
            .collect();
        Ok(levels)
    }

    /// Capture the current LCD framebuffer (`capture`) and convert big-endian RGB565 into RGB888.
    pub fn capture_screen(&mut self) -> Result<ScreenCapture, TinySaError> {
        let width = self.profile.screen_width;
        let height = self.profile.screen_height;
        let expected_bytes = (width as usize) * (height as usize) * 2;

        let raw_rgb565 = self
            .shell
            .exec_capture_raw(expected_bytes, Duration::from_secs(10))?;

        let mut rgb888 = Vec::with_capacity((width as usize) * (height as usize) * 3);
        for px in raw_rgb565.chunks_exact(2) {
            let val = u16::from_be_bytes([px[0], px[1]]);
            let r5 = ((val >> 11) & 0x1F) as u8;
            let g6 = ((val >> 5) & 0x3F) as u8;
            let b5 = (val & 0x1F) as u8;

            rgb888.push((r5 << 3) | (r5 >> 2));
            rgb888.push((g6 << 2) | (g6 >> 4));
            rgb888.push((b5 << 3) | (b5 >> 2));
        }

        Ok(ScreenCapture {
            width,
            height,
            rgb888,
        })
    }

    // ========================================================================
    // Internal Storage (MicroSD Card on TinySA Ultra / Ultra+)
    // ========================================================================

    /// List files and byte sizes on the TinySA Ultra MicroSD card (`sd_list [pattern]`).
    pub fn sd_list(&mut self, pattern: Option<&str>) -> Result<Vec<SdFile>, TinySaError> {
        if !self.profile.supports_storage {
            return Err(TinySaError::UnsupportedOnModel("sd_list"));
        }

        let pat = pattern.map(str::trim).unwrap_or("");
        let cmd = if pat.is_empty() || pat == "*.*" {
            "sd_list".to_string()
        } else {
            format!("sd_list {pat}")
        };

        let reply = self
            .shell
            .exec_text_with_timeout(&cmd, Duration::from_secs(10))?;
        check_device_status_error(&reply.text)?;

        let mut files = Vec::new();
        for line in reply.text.lines() {
            let line = line.trim();
            if line.is_empty() {
                continue;
            }
            if line.starts_with("err:") {
                return Err(TinySaError::Device(line.to_string()));
            }
            if let Some((name, size_str)) = line.rsplit_once(' ') {
                if let Ok(size_bytes) = size_str.trim().parse::<u64>() {
                    files.push(SdFile {
                        name: name.trim().to_string(),
                        size_bytes,
                    });
                    continue;
                }
            }
            return Err(TinySaError::Parse(format!(
                "unrecognized sd_list entry: '{line}'"
            )));
        }

        Ok(files)
    }

    /// Read the exact binary contents of `filename` from the TinySA Ultra MicroSD card (`sd_read`).
    pub fn sd_read(&mut self, filename: &str) -> Result<Vec<u8>, TinySaError> {
        if !self.profile.supports_storage {
            return Err(TinySaError::UnsupportedOnModel("sd_read"));
        }
        let bytes = self
            .shell
            .exec_sd_read(filename, Duration::from_secs(45))?;
        Ok(bytes)
    }

    /// Delete `filename` (or pattern) from the TinySA Ultra MicroSD card (`sd_delete`).
    pub fn sd_delete(&mut self, filename: &str) -> Result<(bool, String), TinySaError> {
        if !self.profile.supports_storage {
            return Err(TinySaError::UnsupportedOnModel("sd_delete"));
        }
        let filename = filename.trim();
        if filename.is_empty() {
            return Err(TinySaError::InvalidParameter(
                "filename must not be empty".into(),
            ));
        }
        let cmd = format!("sd_delete {filename}");
        let reply = self
            .shell
            .exec_text_with_timeout(&cmd, Duration::from_secs(10))?;
        check_device_status_error(&reply.text)?;

        let deleted = reply.text.contains(" OK");
        Ok((deleted, reply.text))
    }

    // ========================================================================
    // Signal Generator & Calibration Output Controls
    // ========================================================================

    /// Switch between Spectrum Analyzer (`input`) and Signal Generator (`output`) modes.
    ///
    /// **Firmware Timing & RF Safety (`tinySA4`):**
    /// 1. In output mode, the firmware only services `CMD_WAIT_MUTEX` commands (`mode`, `sweep`,
    ///    `level`, `pause`) between ~20 s generator sweeps unless `pause` is active.
    /// 2. Immediate non-mutex setters (`output`, `modulation`, `caloutput`, `leveloffset`) set
    ///    `dirty = true`; sending a mutex-waited command within a few ms causes the firmware to
    ///    drop/stall it for ~20 s, so we wait `IMMEDIATE_SETTER_SETTLE` (420 ms) after them.
    pub fn set_operating_mode(
        &mut self,
        mode: OperatingModeKind,
    ) -> Result<SignalGenState, TinySaError> {
        let mode_timeout = Duration::from_secs(25);

        match mode {
            OperatingModeKind::SpectrumAnalyzer => {
                if self.siggen.mode == OperatingModeKind::SignalGenerator
                    || self.siggen.rf_output_enabled
                {
                    let _ = self.shell.exec_text("output off")?;
                    settle_immediate_setter();
                }
                self.siggen.rf_output_enabled = false;
                let _ = self.shell.exec_text_with_timeout("pause", mode_timeout)?;
                let reply = self
                    .shell
                    .exec_text_with_timeout("mode low input", mode_timeout)?;
                check_device_status_error(&reply.text)?;
                let _ = self.shell.exec_text("resume")?;
            }
            OperatingModeKind::SignalGenerator => {
                // Pause current analyzer sweep first so `mode` acquires the firmware sweep mutex immediately.
                let _ = self.shell.exec_text_with_timeout("pause", mode_timeout)?;

                let cmd = match self.profile.kind {
                    TinySaKind::Ultra => "mode low output",
                    TinySaKind::Basic => {
                        if self.siggen.frequency_hz > 350_000_000 {
                            "mode high output"
                        } else {
                            "mode low output"
                        }
                    }
                };
                let reply = self.shell.exec_text_with_timeout(cmd, mode_timeout)?;
                check_device_status_error(&reply.text)?;

                // Pause output sweep immediately so subsequent `sweep cw` / `level` calls execute instantaneously,
                // then ensure RF output is muted (`output off`) and let the immediate setter settle.
                let _ = self.shell.exec_text_with_timeout("pause", mode_timeout)?;
                let _ = self.shell.exec_text("output off")?;
                settle_immediate_setter();
                self.siggen.rf_output_enabled = false;
            }
        }

        self.siggen.mode = mode;
        Ok(self.siggen)
    }

    /// Configure Signal Generator frequency, level (dBm), and optional AM/FM modulation.
    ///
    /// Automatically switches into Signal Generator mode (with `output off`) if currently in
    /// Spectrum Analyzer mode. If RF output was already enabled by the user, it remains enabled.
    pub fn configure_signal_gen(
        &mut self,
        cfg: SignalGenUpdate,
    ) -> Result<SignalGenState, TinySaError> {
        let max_freq_hz = match self.profile.kind {
            TinySaKind::Ultra => 7_500_000_000,
            TinySaKind::Basic => 960_000_000,
        };
        if cfg.frequency_hz < 100_000 || cfg.frequency_hz > max_freq_hz {
            return Err(TinySaError::InvalidParameter(format!(
                "generator frequency {} Hz out of range (100 kHz .. {} MHz)",
                cfg.frequency_hz,
                max_freq_hz / 1_000_000
            )));
        }

        let (min_lvl, max_lvl) = match self.profile.kind {
            TinySaKind::Ultra => (-76.0_f32, -6.0_f32),
            TinySaKind::Basic => (-76.0_f32, 13.0_f32),
        };
        if cfg.level_dbm < min_lvl || cfg.level_dbm > max_lvl {
            return Err(TinySaError::InvalidParameter(format!(
                "output level {:.1} dBm out of range ({min_lvl:.1} .. {max_lvl:.1} dBm)",
                cfg.level_dbm
            )));
        }

        let mod_freq = if cfg.mod_freq_hz == 0 {
            1000
        } else {
            cfg.mod_freq_hz
        };
        if cfg.modulation != SignalModulation::Off && !(100..=6000).contains(&mod_freq) {
            return Err(TinySaError::InvalidParameter(format!(
                "modulation audio frequency {mod_freq} Hz out of range (100..=6000 Hz)"
            )));
        }

        let am_depth = if cfg.am_depth_percent == 0 {
            50
        } else {
            cfg.am_depth_percent.clamp(10, 100)
        };
        let fm_dev = if cfg.fm_deviation_hz == 0 {
            3000
        } else {
            cfg.fm_deviation_hz.clamp(100, 200_000)
        };

        let was_rf_on = self.siggen.rf_output_enabled;
        let mode_timeout = Duration::from_secs(25);

        // Enter output mode (paused + muted) or pause active output sweep before modifying settings.
        if self.siggen.mode != OperatingModeKind::SignalGenerator {
            self.siggen.frequency_hz = cfg.frequency_hz;
            self.set_operating_mode(OperatingModeKind::SignalGenerator)?;
        } else {
            let _ = self.shell.exec_text_with_timeout("pause", mode_timeout)?;
            if self.profile.kind == TinySaKind::Basic {
                let was_high = self.siggen.frequency_hz > 350_000_000;
                let now_high = cfg.frequency_hz > 350_000_000;
                if was_high != now_high {
                    let mode_cmd = if now_high {
                        "mode high output"
                    } else {
                        "mode low output"
                    };
                    let r = self.shell.exec_text_with_timeout(mode_cmd, mode_timeout)?;
                    check_device_status_error(&r.text)?;
                    let _ = self.shell.exec_text_with_timeout("pause", mode_timeout)?;
                }
            }
        }

        // 1. Set CW carrier frequency (`sweep cw <hz>` executes immediately while paused).
        let freq_cmd = format!("sweep cw {}", cfg.frequency_hz);
        let r = self.shell.exec_text_with_timeout(&freq_cmd, mode_timeout)?;
        check_device_status_error(&r.text)?;
        self.siggen.frequency_hz = cfg.frequency_hz;

        // 2. Set output level in dBm (`level <val>` executes immediately while paused).
        let lvl_cmd = if (cfg.level_dbm - cfg.level_dbm.round()).abs() < 1e-3 {
            format!("level {}", cfg.level_dbm.round() as i32)
        } else {
            format!("level {:.1}", cfg.level_dbm)
        };
        let r = self.shell.exec_text_with_timeout(&lvl_cmd, mode_timeout)?;
        check_device_status_error(&r.text)?;
        self.siggen.level_dbm = cfg.level_dbm;

        // 3. Configure modulation (`modulation` is an immediate setter -> settle afterwards).
        match cfg.modulation {
            SignalModulation::Off => {
                let r = self.shell.exec_text("modulation off")?;
                check_device_status_error(&r.text)?;
            }
            SignalModulation::Am => {
                let r = self.shell.exec_text("modulation am")?;
                check_device_status_error(&r.text)?;
                let r = self.shell.exec_text(&format!("modulation freq {mod_freq}"))?;
                check_device_status_error(&r.text)?;
                if self.profile.kind == TinySaKind::Ultra {
                    let r = self
                        .shell
                        .exec_text(&format!("modulation depth {am_depth}"))?;
                    check_device_status_error(&r.text)?;
                }
            }
            SignalModulation::Fm => match self.profile.kind {
                TinySaKind::Ultra => {
                    let r = self.shell.exec_text("modulation fm")?;
                    check_device_status_error(&r.text)?;
                    let r = self.shell.exec_text(&format!("modulation freq {mod_freq}"))?;
                    check_device_status_error(&r.text)?;
                    let r = self
                        .shell
                        .exec_text(&format!("modulation deviation {fm_dev}"))?;
                    check_device_status_error(&r.text)?;
                }
                TinySaKind::Basic => {
                    let fm_kind = if fm_dev <= 10_000 { "nfm" } else { "wfm" };
                    let r = self.shell.exec_text(&format!("modulation {fm_kind}"))?;
                    check_device_status_error(&r.text)?;
                    let r = self.shell.exec_text(&format!("modulation freq {mod_freq}"))?;
                    check_device_status_error(&r.text)?;
                }
            },
        }
        settle_immediate_setter();

        self.siggen.modulation = cfg.modulation;
        self.siggen.mod_freq_hz = mod_freq;
        self.siggen.am_depth_percent = am_depth;
        self.siggen.fm_deviation_hz = fm_dev;

        // 4. Preserve explicit output state (`off` unless user already turned RF on).
        let out_cmd = if was_rf_on { "output on" } else { "output off" };
        let r = self.shell.exec_text(out_cmd)?;
        check_device_status_error(&r.text)?;
        settle_immediate_setter();
        self.siggen.rf_output_enabled = was_rf_on;

        if was_rf_on {
            let _ = self.shell.exec_text_with_timeout("resume", mode_timeout)?;
        }

        Ok(self.siggen)
    }

    /// Explicitly enable or disable RF generator output (`output on` / `output off`).
    pub fn set_rf_output(&mut self, enabled: bool) -> Result<SignalGenState, TinySaError> {
        let mode_timeout = Duration::from_secs(25);
        if enabled && self.siggen.mode != OperatingModeKind::SignalGenerator {
            let current = self.siggen;
            self.configure_signal_gen(SignalGenUpdate {
                frequency_hz: current.frequency_hz,
                level_dbm: current.level_dbm,
                modulation: current.modulation,
                mod_freq_hz: current.mod_freq_hz,
                am_depth_percent: current.am_depth_percent,
                fm_deviation_hz: current.fm_deviation_hz,
            })?;
        }

        let cmd = if enabled { "output on" } else { "output off" };
        let reply = self.shell.exec_text(cmd)?;
        check_device_status_error(&reply.text)?;
        settle_immediate_setter();
        self.siggen.rf_output_enabled = enabled;

        if self.siggen.mode == OperatingModeKind::SignalGenerator {
            let sweep_state = if enabled { "resume" } else { "pause" };
            let _ = self
                .shell
                .exec_text_with_timeout(sweep_state, mode_timeout)?;
        }

        Ok(self.siggen)
    }

    /// Configure the CAL SMA port reference square-wave output (`caloutput off|30|15|10|4|3|2|1`).
    /// Pass `0` to turn calibration output off.
    pub fn set_cal_output(&mut self, frequency_mhz: u32) -> Result<SignalGenState, TinySaError> {
        let cmd = match frequency_mhz {
            0 => "caloutput off".to_string(),
            1 | 2 | 3 | 4 | 10 | 15 | 30 => format!("caloutput {frequency_mhz}"),
            other => {
                return Err(TinySaError::InvalidParameter(format!(
                    "unsupported caloutput frequency {other} MHz (allowed: 0=off, 1, 2, 3, 4, 10, 15, 30)"
                )))
            }
        };

        let reply = self.shell.exec_text(&cmd)?;
        check_device_status_error(&reply.text)?;
        settle_immediate_setter();
        self.siggen.cal_output_mhz = frequency_mhz;
        Ok(self.siggen)
    }

    // ========================================================================
    // Display Level Units & Hardware Device Markers (`trace <unit>`, `marker`)
    // ========================================================================

    /// Select the active measurement unit on the TinySA (`trace dBm|dBmV|dBuV|V|Vpp|W|RAW`).
    ///
    /// Selecting `TinySaUnit::Raw` instructs the TinySA firmware to skip calibration and level-offset
    /// corrections during `scanraw` so raw detector RSSI values are returned; selecting any other
    /// unit restores calibrated `scanraw` acquisition and sets the TinySA LCD display unit.
    pub fn set_trace_unit(&mut self, unit: TinySaUnit) -> Result<TinySaUnit, TinySaError> {
        let cmd = format!("trace {}", unit.trace_word());
        let reply = self.shell.exec_text(&cmd)?;
        check_device_status_error(&reply.text)?;
        self.active_unit = unit;
        Ok(self.active_unit)
    }

    /// Query all enabled hardware markers on the TinySA (`marker`).
    pub fn get_markers(&mut self) -> Result<Vec<HwMarker>, TinySaError> {
        let reply = self.shell.exec_text("marker")?;
        check_device_status_error(&reply.text)?;

        let mut markers = Vec::new();
        for line in reply.text.lines() {
            let line = line.trim();
            if line.is_empty() {
                continue;
            }
            let parts: Vec<&str> = line.split_whitespace().collect();
            if parts.len() >= 4 {
                if let (Ok(id), Ok(point_index), Ok(frequency_hz), Ok(value)) = (
                    parts[0].parse::<u32>(),
                    parts[1].parse::<u32>(),
                    parts[2].parse::<u64>(),
                    parts[3].parse::<f32>(),
                ) {
                    markers.push(HwMarker {
                        id,
                        point_index,
                        frequency_hz,
                        value,
                    });
                }
            }
        }
        Ok(markers)
    }

    /// Turn off all hardware markers on the TinySA (`marker off`).
    pub fn clear_markers(&mut self) -> Result<(), TinySaError> {
        let reply = self.shell.exec_text("marker off")?;
        check_device_status_error(&reply.text)
    }

    /// Configure an individual hardware marker (`1..=4` on Basic, `1..=8` on Ultra) and return updated markers.
    pub fn set_marker(
        &mut self,
        marker_id: u32,
        op: HwMarkerOp,
    ) -> Result<Vec<HwMarker>, TinySaError> {
        if marker_id == 0 || marker_id > self.profile.max_markers {
            return Err(TinySaError::InvalidParameter(format!(
                "marker_id {marker_id} out of range (1..={})",
                self.profile.max_markers
            )));
        }

        match op {
            HwMarkerOp::On => {
                let r = self.shell.exec_text(&format!("marker {marker_id} on"))?;
                check_device_status_error(&r.text)?;
            }
            HwMarkerOp::Off => {
                let r = self.shell.exec_text(&format!("marker {marker_id} off"))?;
                check_device_status_error(&r.text)?;
            }
            HwMarkerOp::Peak => {
                let r = self.shell.exec_text(&format!("marker {marker_id} peak"))?;
                check_device_status_error(&r.text)?;
            }
            HwMarkerOp::SetFreq(freq_hz) => {
                let r = self
                    .shell
                    .exec_text(&format!("marker {marker_id} {freq_hz}"))?;
                check_device_status_error(&r.text)?;
            }
            HwMarkerOp::Tracking(on) => {
                let _ = self.shell.exec_text(&format!("marker {marker_id} on"))?;
                let r = self.shell.exec_text(&format!(
                    "marker {marker_id} tracking {}",
                    if on { "on" } else { "off" }
                ))?;
                check_device_status_error(&r.text)?;
            }
            HwMarkerOp::Noise(on) => {
                let _ = self.shell.exec_text(&format!("marker {marker_id} on"))?;
                let r = self.shell.exec_text(&format!(
                    "marker {marker_id} noise {}",
                    if on { "on" } else { "off" }
                ))?;
                check_device_status_error(&r.text)?;
            }
            HwMarkerOp::Delta(ref_id) => {
                if ref_id == 0 || ref_id > self.profile.max_markers {
                    return Err(TinySaError::InvalidParameter(format!(
                        "delta reference marker {ref_id} out of range (1..={})",
                        self.profile.max_markers
                    )));
                }
                let _ = self.shell.exec_text(&format!("marker {marker_id} on"))?;
                let r = self
                    .shell
                    .exec_text(&format!("marker {marker_id} delta {ref_id}"))?;
                check_device_status_error(&r.text)?;
            }
            HwMarkerOp::DeltaOff => {
                let r = self
                    .shell
                    .exec_text(&format!("marker {marker_id} delta off"))?;
                check_device_status_error(&r.text)?;
            }
        }

        self.get_markers()
    }

    // ========================================================================
    // External Attenuation / Amplification Compensation (`ext_gain`)
    // ========================================================================

    /// Query the current external gain/attenuation (`ext_gain`) configured on the TinySA.
    ///
    /// Firmware reply format (`sa_cmd.c`):
    /// ```text
    /// usage: ext_gain -100.0..+100.0
    /// -30.0
    /// ```
    pub fn get_ext_gain(&mut self) -> Result<f32, TinySaError> {
        let reply = self.shell.exec_text("ext_gain")?;
        check_device_status_error(&reply.text)?;

        for line in reply.text.lines().rev() {
            let trimmed = line.trim().trim_end_matches("dB").trim();
            if let Ok(val) = trimmed.parse::<f32>() {
                if (-100.0..=100.0).contains(&val) {
                    self.ext_gain_db = val;
                    return Ok(val);
                }
            }
        }

        Ok(self.ext_gain_db)
    }

    /// Set external gain/attenuation compensation in dB (`ext_gain -100.0..+100.0`).
    ///
    /// - **Negative values** (e.g. `-30.0`) compensate an external attenuator, directional coupler,
    ///   or cable loss (adding `+30.0 dB` to measured spectrum readings inside firmware `perform()`).
    /// - **Positive values** (e.g. `+20.0`) compensate an external preamp / LNA (subtracting `20.0 dB`
    ///   from measured spectrum readings while preserving mixer overload protection).
    pub fn set_ext_gain(&mut self, ext_gain_db: f32) -> Result<f32, TinySaError> {
        if !ext_gain_db.is_finite() || !(-100.0..=100.0).contains(&ext_gain_db) {
            return Err(TinySaError::InvalidParameter(format!(
                "ext_gain {ext_gain_db:.1} dB out of range (-100.0 ..= +100.0 dB)"
            )));
        }

        // Round to 0.1 dB resolution matching firmware `%.1f` display and 0.5 dB backup storage.
        let rounded = (ext_gain_db * 10.0).round() / 10.0;
        let cmd = format!("ext_gain {rounded:.1}");
        let reply = self.shell.exec_text(&cmd)?;
        check_device_status_error(&reply.text)?;
        // `cmd_ext_gain` is `CMD_RUN_IN_LOAD` and sets `dirty = true`, so settle afterwards.
        settle_immediate_setter();
        self.ext_gain_db = rounded;
        Ok(self.ext_gain_db)
    }
}

fn settle_immediate_setter() {
    #[cfg(not(test))]
    std::thread::sleep(Duration::from_millis(420));
}

fn check_device_status_error(reply: &str) -> Result<(), TinySaError> {
    let trimmed = reply.trim();
    let lower = trimmed.to_ascii_lowercase();
    if lower.starts_with("err:")
        || lower == "keypad active"
        || lower == "usb disk mode active"
        || lower.ends_with('?')
    {
        return Err(TinySaError::Device(trimmed.to_string()));
    }
    Ok(())
}

fn parse_profile(raw_version: &str, raw_info: &str) -> Result<TinySaProfile, TinySaError> {
    let combined_lower = format!("{raw_version}\n{raw_info}").to_ascii_lowercase();

    if !combined_lower.contains("tinysa") && !combined_lower.contains("zs40") {
        return Err(TinySaError::Parse(format!(
            "connected device does not appear to be a TinySA (version='{raw_version}')"
        )));
    }

    let is_ultra = combined_lower.contains("tinysa4")
        || combined_lower.contains("ultra")
        || combined_lower.contains("zs405")
        || combined_lower.contains("zs406")
        || combined_lower.contains("zs407");

    let firmware_version = raw_version
        .lines()
        .next()
        .unwrap_or_default()
        .trim()
        .to_string();

    let hardware_version = raw_version
        .lines()
        .chain(raw_info.lines())
        .find_map(|line| {
            let l = line.trim();
            l.strip_prefix("HW Version:")
                .or_else(|| l.strip_prefix("Version:"))
                .map(|s| s.trim().to_string())
        })
        .unwrap_or_default();

    let board_name = if combined_lower.contains("zs407") || hardware_version.starts_with("V0.5") {
        "tinySA Ultra+ (ZS407)".to_string()
    } else if combined_lower.contains("zs406") || hardware_version.starts_with("V0.4.6") {
        "tinySA Ultra+ (ZS406)".to_string()
    } else if is_ultra {
        "tinySA Ultra (ZS405)".to_string()
    } else {
        "tinySA Basic (ZS304)".to_string()
    };

    if is_ultra {
        Ok(TinySaProfile {
            kind: TinySaKind::Ultra,
            board_name,
            firmware_version,
            hardware_version,
            raw_version: raw_version.trim().to_string(),
            raw_info: raw_info.trim().to_string(),
            max_sweep_points: 450,
            max_markers: 8,
            screen_width: 480,
            screen_height: 320,
            scanraw_dbm_offset: 174.0,
            supports_storage: true,
            supports_lna: true,
            supports_remote_ui: true,
        })
    } else {
        Ok(TinySaProfile {
            kind: TinySaKind::Basic,
            board_name,
            firmware_version,
            hardware_version,
            raw_version: raw_version.trim().to_string(),
            raw_info: raw_info.trim().to_string(),
            max_sweep_points: 290,
            max_markers: 4,
            screen_width: 320,
            screen_height: 240,
            scanraw_dbm_offset: 128.0,
            supports_storage: false,
            supports_lna: false,
            supports_remote_ui: false,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;
    use std::io;

    struct MockDevice {
        rx: VecDeque<u8>,
    }

    impl MockDevice {
        fn push_reply(&mut self, bytes: &[u8]) {
            self.rx.extend(bytes);
        }
    }

    impl Read for MockDevice {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            let n = buf.len().min(self.rx.len());
            for b in &mut buf[..n] {
                *b = self.rx.pop_front().unwrap();
            }
            Ok(n)
        }
    }

    impl Write for MockDevice {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            Ok(buf.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn ultra_profile_and_sd_list_parse_correctly() {
        let mut dev = MockDevice {
            rx: VecDeque::new(),
        };
        dev.push_reply(b"version\r\ntinySA4_v1.4-199-gabcdef\r\nHW Version:V0.4.5.1\r\nch> ");
        dev.push_reply(b"info\r\ntinySA ULTRA\r\nKernel: ChibiOS\r\nch> ");
        dev.push_reply(b"sd_list\r\n-0.bmp 307322\r\nsweep_2m.csv 14205\r\nfw_dump.bin 262144\r\nch> ");

        let shell = ChibiShell::new(dev, Duration::from_secs(1));
        let mut driver = TinySaDriver::from_shell(shell).unwrap();

        assert_eq!(driver.profile().kind, TinySaKind::Ultra);
        assert_eq!(driver.profile().board_name, "tinySA Ultra (ZS405)");
        assert_eq!(driver.profile().firmware_version, "tinySA4_v1.4-199-gabcdef");
        assert_eq!(driver.profile().hardware_version, "V0.4.5.1");
        assert!(driver.profile().supports_storage);

        let files = driver.sd_list(None).unwrap();
        assert_eq!(
            files,
            vec![
                SdFile {
                    name: "-0.bmp".into(),
                    size_bytes: 307_322
                },
                SdFile {
                    name: "sweep_2m.csv".into(),
                    size_bytes: 14_205
                },
                SdFile {
                    name: "fw_dump.bin".into(),
                    size_bytes: 262_144
                },
            ]
        );
    }

    #[test]
    fn disallows_binary_commands_in_raw_text_mode() {
        let mut dev = MockDevice {
            rx: VecDeque::new(),
        };
        dev.push_reply(b"version\r\ntinySA4_v1.4-200\r\nHW Version:V0.4.5.1\r\nch> ");
        dev.push_reply(b"info\r\ntinySA ULTRA\r\nch> ");

        let shell = ChibiShell::new(dev, Duration::from_secs(1));
        let mut driver = TinySaDriver::from_shell(shell).unwrap();

        assert!(matches!(
            driver.raw_command("sd_read foo.bmp"),
            Err(TinySaError::BinaryCommandDisallowed(_))
        ));
        assert!(matches!(
            driver.raw_command("scanraw 1000000 2000000 10"),
            Err(TinySaError::BinaryCommandDisallowed(_))
        ));
    }

    #[test]
    fn signal_generator_enforces_rf_off_safety_transitions() {
        use std::sync::{Arc, Mutex};

        struct RecordingDevice {
            rx: VecDeque<u8>,
            line_buf: Vec<u8>,
            sent: Arc<Mutex<Vec<String>>>,
        }

        impl Read for RecordingDevice {
            fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
                let n = buf.len().min(self.rx.len());
                for slot in &mut buf[..n] {
                    *slot = self.rx.pop_front().unwrap();
                }
                Ok(n)
            }
        }

        impl Write for RecordingDevice {
            fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
                for &b in buf {
                    if b == b'\r' {
                        let cmd = String::from_utf8_lossy(&self.line_buf).to_string();
                        self.line_buf.clear();
                        self.sent.lock().unwrap().push(cmd.clone());
                        self.rx.extend(cmd.as_bytes());
                        self.rx.extend(b"\r\n");
                        match cmd.as_str() {
                            "version" => {
                                self.rx
                                    .extend(b"tinySA4_v1.4-202\r\nHW Version:V0.4.5.1.1\r\nch> ");
                            }
                            "info" => {
                                self.rx.extend(b"tinySA ULTRA ZS405\r\nch> ");
                            }
                            _ => {
                                self.rx.extend(b"ch> ");
                            }
                        }
                    } else if b != b'\n' {
                        self.line_buf.push(b);
                    }
                }
                Ok(buf.len())
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }

        let sent = Arc::new(Mutex::new(Vec::new()));
        let dev = RecordingDevice {
            rx: VecDeque::new(),
            line_buf: Vec::new(),
            sent: sent.clone(),
        };

        let shell = ChibiShell::new(dev, Duration::from_secs(1));
        let mut driver = TinySaDriver::from_shell(shell).unwrap();
        sent.lock().unwrap().clear();

        // Configure 145.5 MHz FM generator -> must enter generator mode with output OFF!
        let st = driver
            .configure_signal_gen(SignalGenUpdate {
                frequency_hz: 145_500_000,
                level_dbm: -35.0,
                modulation: SignalModulation::Fm,
                mod_freq_hz: 1000,
                am_depth_percent: 50,
                fm_deviation_hz: 3000,
            })
            .unwrap();
        assert_eq!(st.mode, OperatingModeKind::SignalGenerator);
        assert!(!st.rf_output_enabled);

        // Explicitly enable RF output, then return to Spectrum Analyzer -> must send `output off` first!
        let st = driver.set_rf_output(true).unwrap();
        assert!(st.rf_output_enabled);

        let st = driver
            .set_operating_mode(OperatingModeKind::SpectrumAnalyzer)
            .unwrap();
        assert_eq!(st.mode, OperatingModeKind::SpectrumAnalyzer);
        assert!(!st.rf_output_enabled);

        let cmds = sent.lock().unwrap().clone();
        assert_eq!(
            cmds,
            vec![
                "pause",
                "mode low output",
                "pause",
                "output off",
                "sweep cw 145500000",
                "level -35",
                "modulation fm",
                "modulation freq 1000",
                "modulation deviation 3000",
                "output off",
                "output on",
                "resume",
                "output off",
                "pause",
                "mode low input",
                "resume",
            ]
        );
    }

    #[test]
    fn parses_and_sets_external_gain_compensation() {
        let mut dev = MockDevice {
            rx: VecDeque::new(),
        };
        dev.push_reply(b"version\r\ntinySA4_v1.4-202\r\nHW Version:V0.4.5.1.1\r\nch> ");
        dev.push_reply(b"info\r\ntinySA ULTRA ZS405\r\nch> ");
        dev.push_reply(b"ext_gain\r\nusage: ext_gain -100.0..+100.0\r\n-30.0\r\nch> ");
        dev.push_reply(b"ext_gain -40.0\r\nch> ");

        let shell = ChibiShell::new(dev, Duration::from_secs(1));
        let mut driver = TinySaDriver::from_shell(shell).unwrap();

        assert_eq!(driver.get_ext_gain().unwrap(), -30.0);
        assert_eq!(driver.ext_gain_db(), -30.0);

        assert_eq!(driver.set_ext_gain(-40.0).unwrap(), -40.0);
        assert_eq!(driver.ext_gain_db(), -40.0);
        assert!(driver.set_ext_gain(-120.0).is_err());
        assert!(driver.set_ext_gain(105.0).is_err());
    }
}
