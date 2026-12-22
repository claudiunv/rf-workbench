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
    pub screen_width: u32,
    pub screen_height: u32,
    pub scanraw_dbm_offset: f32,
    pub supports_storage: bool,
    pub supports_lna: bool,
    pub supports_remote_ui: bool,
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
}

impl TinySaDriver<Box<dyn SerialPort>> {
    /// Open a physical serial port, synchronize with `ch> `, and probe the TinySA model/firmware.
    pub fn open(port_path: &str) -> Result<Self, TinySaError> {
        let shell = ChibiShell::open(port_path, Duration::from_secs(4))?;
        Self::from_shell(shell)
    }
}

impl<S: Read + Write> TinySaDriver<S> {
    /// Construct a `TinySaDriver` from an already-synchronized `ChibiShell` and probe device identity.
    pub fn from_shell(mut shell: ChibiShell<S>) -> Result<Self, TinySaError> {
        let ver_reply = shell.exec_text("version")?;
        let info_reply = shell.exec_text("info")?;

        let profile = parse_profile(&ver_reply.text, &info_reply.text)?;
        Ok(Self { shell, profile })
    }

    pub fn profile(&self) -> &TinySaProfile {
        &self.profile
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
}
