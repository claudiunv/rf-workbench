//! USB serial discovery and ChibiOS `ch> ` mixed text/binary shell framing
//! shared by TinySA (Basic / Ultra / Ultra+) and NanoVNA (H / H4) instruments.

use std::collections::VecDeque;
use std::io::{self, Read, Write};
use std::time::{Duration, Instant};

use serialport::{SerialPort, SerialPortType};
use thiserror::Error;
use tracing::debug;

/// Modern TinySA Ultra / Ultra+ USB IDs (firmware >= V1.4273).
pub const USB_VID_TINYSA_ULTRA: u16 = 0x1781;
pub const USB_PID_TINYSA_ULTRA: u16 = 0x0A44;

/// STMicroelectronics CDC-ACM Virtual COM Port (TinySA Basic, older TinySA Ultra, NanoVNA-H/H4).
pub const USB_VID_STM: u16 = 0x0483;
pub const USB_PID_STM_VCP: u16 = 0x5740;

/// Cypress / NanoVNA V2 (SAA-2) USB IDs.
pub const USB_VID_NANOVNA_V2: u16 = 0x04B4;
pub const USB_PID_NANOVNA_V2: u16 = 0x0008;

/// Standard ChibiOS shell prompt bytes.
pub const CHIBI_PROMPT: &[u8] = b"ch> ";

/// Maximum allowed SD file transfer size (64 MiB safety cap).
const MAX_SD_FILE_BYTES: usize = 64 * 1024 * 1024;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UsbKindHint {
    Unknown,
    TinySa,
    NanoVna,
}

#[derive(Debug, Clone)]
pub struct DiscoveredPort {
    pub port_path: String,
    pub usb_vid: u16,
    pub usb_pid: u16,
    pub serial_number: String,
    pub manufacturer: String,
    pub product: String,
    pub kind_hint: UsbKindHint,
}

#[derive(Debug, Error)]
pub enum SerialError {
    #[error("serial port error: {0}")]
    Port(#[from] serialport::Error),

    #[error("I/O error: {0}")]
    Io(#[from] io::Error),

    #[error("timed out waiting for device response ({context})")]
    Timeout { context: &'static str },

    #[error("invalid command string (must not contain CR/LF)")]
    InvalidCommand,

    #[error("device error: {0}")]
    DeviceReply(String),

    #[error("protocol framing error: {0}")]
    Framing(String),
}

/// Enumerate USB serial ports matching known RF instruments (or all ports if `include_unknown` is true).
pub fn discover_ports(include_unknown: bool) -> Result<Vec<DiscoveredPort>, SerialError> {
    let ports = serialport::available_ports()?;
    let mut out = Vec::new();

    for p in ports {
        match p.port_type {
            SerialPortType::UsbPort(usb) => {
                let prod_lower = usb
                    .product
                    .as_deref()
                    .unwrap_or_default()
                    .to_ascii_lowercase();

                let kind_hint = if usb.vid == USB_VID_TINYSA_ULTRA
                    && usb.pid == USB_PID_TINYSA_ULTRA
                {
                    UsbKindHint::TinySa
                } else if usb.vid == USB_VID_NANOVNA_V2 && usb.pid == USB_PID_NANOVNA_V2 {
                    UsbKindHint::NanoVna
                } else if usb.vid == USB_VID_STM && usb.pid == USB_PID_STM_VCP {
                    if prod_lower.contains("nanovna") {
                        UsbKindHint::NanoVna
                    } else {
                        // ST VCP is used by TinySA Basic, older TinySA Ultra, and NanoVNA-H/H4.
                        // Default hint to TinySa; connect probing checks `version`/`info`.
                        UsbKindHint::TinySa
                    }
                } else if prod_lower.contains("tinysa") {
                    UsbKindHint::TinySa
                } else if prod_lower.contains("nanovna") {
                    UsbKindHint::NanoVna
                } else {
                    UsbKindHint::Unknown
                };

                if include_unknown || kind_hint != UsbKindHint::Unknown {
                    out.push(DiscoveredPort {
                        port_path: p.port_name,
                        usb_vid: usb.vid,
                        usb_pid: usb.pid,
                        serial_number: usb.serial_number.unwrap_or_default(),
                        manufacturer: usb.manufacturer.unwrap_or_default(),
                        product: usb.product.unwrap_or_default(),
                        kind_hint,
                    });
                }
            }
            _ => {
                if include_unknown {
                    out.push(DiscoveredPort {
                        port_path: p.port_name,
                        usb_vid: 0,
                        usb_pid: 0,
                        serial_number: String::new(),
                        manufacturer: String::new(),
                        product: String::new(),
                        kind_hint: UsbKindHint::Unknown,
                    });
                }
            }
        }
    }

    out.sort_by(|a, b| a.port_path.cmp(&b.port_path));
    Ok(out)
}

/// Open a physical USB CDC-ACM serial port configured for ChibiOS instruments.
pub fn open_serial_port(path: &str) -> Result<Box<dyn SerialPort>, SerialError> {
    let mut port = serialport::new(path, 115_200)
        .timeout(Duration::from_millis(100))
        .open()?;
    // Assert DTR so STM32 USB CDC firmware enables console output immediately.
    let _ = port.write_data_terminal_ready(true);
    let _ = port.write_request_to_send(true);
    Ok(port)
}

/// Result of an ASCII console command executed against a ChibiOS `ch> ` shell.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TextReply {
    pub text: String,
    /// True if TinySA Ultra prepended `"ui on"` because the user touched the screen/jog during remote mode.
    pub ui_resumed: bool,
}

/// Buffered ChibiOS `ch> ` shell transport supporting both ASCII commands and exact-length binary transfers.
pub struct ChibiShell<S: Read + Write> {
    stream: S,
    rx_buf: VecDeque<u8>,
    default_timeout: Duration,
}

impl ChibiShell<Box<dyn SerialPort>> {
    pub fn open(path: &str, default_timeout: Duration) -> Result<Self, SerialError> {
        let port = open_serial_port(path)?;
        let mut shell = Self::new(port, default_timeout);
        shell.sync_prompt()?;
        Ok(shell)
    }
}

impl<S: Read + Write> ChibiShell<S> {
    pub fn new(stream: S, default_timeout: Duration) -> Self {
        Self {
            stream,
            rx_buf: VecDeque::with_capacity(8192),
            default_timeout,
        }
    }

    /// Synchronize with the `ch> ` prompt by sending an empty carriage return and draining stale output.
    pub fn sync_prompt(&mut self) -> Result<(), SerialError> {
        self.rx_buf.clear();
        // Note: Do NOT call `stream.flush()` here — on Linux `serialport::TTYPort`, `write_all`
        // already issues a direct unbuffered `write(2)` syscall, whereas `flush()` calls POSIX
        // `tcdrain(3)` which blocks indefinitely with no timeout if a USB CDC endpoint stalls.
        self.stream.write_all(b"\r")?;
        match self.read_until_prompt(Duration::from_secs(2)) {
            Ok(_) => Ok(()),
            Err(SerialError::Timeout { .. }) => {
                // Retry once in case a previous partial line was sitting in firmware RX.
                self.stream.write_all(b"\r")?;
                let _ = self.read_until_prompt(self.default_timeout)?;
                Ok(())
            }
            Err(e) => Err(e),
        }
    }

    /// Execute a line-oriented text command and return the normalized response lines up to `ch> `.
    pub fn exec_text(&mut self, cmd: &str) -> Result<TextReply, SerialError> {
        self.exec_text_with_timeout(cmd, self.default_timeout)
    }

    /// Execute a line-oriented text command with a custom timeout (useful for `waitscan` / `selftest`).
    pub fn exec_text_with_timeout(
        &mut self,
        cmd: &str,
        timeout: Duration,
    ) -> Result<TextReply, SerialError> {
        let trimmed = cmd.trim();
        if trimmed.contains('\r') || trimmed.contains('\n') {
            return Err(SerialError::InvalidCommand);
        }

        debug!(command = trimmed, "sending ChibiOS text command");
        self.stream.write_all(trimmed.as_bytes())?;
        self.stream.write_all(b"\r")?;

        let raw = self.read_until_prompt(timeout)?;
        let text_lossy = String::from_utf8_lossy(&raw);

        let mut ui_resumed = false;
        let mut lines: Vec<&str> = text_lossy
            .lines()
            .map(|l| l.trim_end_matches('\r'))
            .collect();

        // Strip echoed command line if present at the top.
        if let Some(first) = lines.first() {
            if first.trim() == trimmed {
                lines.remove(0);
            }
        }

        // TinySA Ultra sends `"ui on"` before the reply when local UI is re-enabled by touch/jog.
        if let Some(first) = lines.first() {
            if first.trim() == "ui on" {
                ui_resumed = true;
                lines.remove(0);
            }
        }
        // Handle case where `"ui on"` appeared before the echoed command line.
        if ui_resumed {
            if let Some(first) = lines.first() {
                if first.trim() == trimmed {
                    lines.remove(0);
                }
            }
        }

        let cleaned = lines.join("\n").trim_end().to_string();
        Ok(TextReply {
            text: cleaned,
            ui_resumed,
        })
    }

    /// Execute `sd_read <filename>` and decode the 4-byte little-endian size header + exact file bytes.
    ///
    /// Safely handles arbitrary binary file contents (including embedded `>` or `ch> ` sequences)
    /// as well as firmware ASCII error replies such as `err: (4) no file` or `err: (3) no card`.
    pub fn exec_sd_read(&mut self, filename: &str, timeout: Duration) -> Result<Vec<u8>, SerialError> {
        let filename = filename.trim();
        if filename.is_empty() || filename.contains('\r') || filename.contains('\n') {
            return Err(SerialError::InvalidCommand);
        }

        let cmd = format!("sd_read {filename}");
        debug!(command = %cmd, "starting binary SD file read");
        self.stream.write_all(cmd.as_bytes())?;
        self.stream.write_all(b"\r")?;

        // Consume echoed command line (`sd_read <filename>\r\n`).
        let _echo = self.read_line(timeout)?;

        // Read the 4-byte header: either little-endian uint32 filesize OR start of an ASCII error line.
        let mut hdr = [0u8; 4];
        self.read_exact_bytes(&mut hdr, timeout)?;

        if is_ascii_error_prefix(&hdr) {
            let mut rest = self.read_until_prompt(timeout)?;
            let mut full = hdr.to_vec();
            full.append(&mut rest);
            let msg = String::from_utf8_lossy(&full).trim().to_string();
            return Err(SerialError::DeviceReply(msg));
        }

        let file_size = u32::from_le_bytes(hdr) as usize;
        if file_size > MAX_SD_FILE_BYTES {
            // Drain to prompt if possible before reporting framing error.
            let _ = self.read_until_prompt(Duration::from_millis(500));
            return Err(SerialError::Framing(format!(
                "sd_read reported implausible size {file_size} bytes (header 0x{:02X?})",
                hdr
            )));
        }

        let mut data = vec![0u8; file_size];
        self.read_exact_bytes(&mut data, timeout)?;

        // Consume trailing `ch> ` prompt printed when `cmd_sd_read` returns.
        let _ = self.read_until_prompt(timeout)?;
        Ok(data)
    }

    /// Execute `scanraw <start_hz> <stop_hz> <points>` and parse exact `points` 16-bit LE samples.
    ///
    /// Wire format: `'{' + ('x' + LSB + MSB) * points + '}'` followed by `ch> `.
    /// Counting exact records avoids premature termination when sample bytes equal `'}'` (0x7D).
    pub fn exec_scanraw(
        &mut self,
        start_hz: u64,
        stop_hz: u64,
        points: usize,
        timeout: Duration,
    ) -> Result<Vec<u16>, SerialError> {
        if points == 0 {
            return Err(SerialError::InvalidCommand);
        }

        let cmd = format!("scanraw {start_hz} {stop_hz} {points}");
        debug!(command = %cmd, "starting binary scanraw");
        self.stream.write_all(cmd.as_bytes())?;
        self.stream.write_all(b"\r")?;

        let _echo = self.read_line(timeout)?;

        let mut start_marker = [0u8; 1];
        self.read_exact_bytes(&mut start_marker, timeout)?;
        if start_marker[0] != b'{' {
            let mut rest = self.read_until_prompt(timeout)?;
            let mut full = vec![start_marker[0]];
            full.append(&mut rest);
            let msg = String::from_utf8_lossy(&full).trim().to_string();
            return Err(SerialError::DeviceReply(msg));
        }

        let mut payload = vec![0u8; points * 3];
        self.read_exact_bytes(&mut payload, timeout)?;

        let mut end_marker = [0u8; 1];
        self.read_exact_bytes(&mut end_marker, timeout)?;
        if end_marker[0] != b'}' {
            let _ = self.read_until_prompt(Duration::from_millis(500));
            return Err(SerialError::Framing(format!(
                "expected closing '}}' after {points} scanraw samples, got 0x{:02X}",
                end_marker[0]
            )));
        }

        let _ = self.read_until_prompt(timeout)?;

        let mut samples = Vec::with_capacity(points);
        for (idx, rec) in payload.chunks_exact(3).enumerate() {
            if rec[0] != b'x' {
                return Err(SerialError::Framing(format!(
                    "expected 'x' sample tag at point {idx}, got 0x{:02X}",
                    rec[0]
                )));
            }
            samples.push(u16::from_le_bytes([rec[1], rec[2]]));
        }

        Ok(samples)
    }

    /// Execute `capture` and read exact `expected_bytes` (`width * height * 2` RGB565 pixels).
    pub fn exec_capture_raw(
        &mut self,
        expected_bytes: usize,
        timeout: Duration,
    ) -> Result<Vec<u8>, SerialError> {
        debug!(expected_bytes, "starting binary screen capture");
        self.stream.write_all(b"capture\r")?;

        let _echo = self.read_line(timeout)?;

        let prefix_len = expected_bytes.min(14);
        let mut prefix = vec![0u8; prefix_len];
        self.read_exact_bytes(&mut prefix, timeout)?;

        if prefix.starts_with(b"usb disk mode") || prefix.starts_with(b"keypad active") {
            let mut rest = self.read_until_prompt(timeout)?;
            prefix.append(&mut rest);
            let msg = String::from_utf8_lossy(&prefix).trim().to_string();
            return Err(SerialError::DeviceReply(msg));
        }

        let mut pixels = Vec::with_capacity(expected_bytes);
        pixels.extend_from_slice(&prefix);
        if expected_bytes > prefix_len {
            let start = pixels.len();
            pixels.resize(expected_bytes, 0);
            self.read_exact_bytes(&mut pixels[start..], timeout)?;
        }

        let _ = self.read_until_prompt(timeout)?;
        Ok(pixels)
    }

    // ========================================================================
    // Internal Buffered Stream Readers
    // ========================================================================

    fn fill_buffer(&mut self, deadline: Instant, context: &'static str) -> Result<(), SerialError> {
        let mut tmp = [0u8; 4096];
        loop {
            if Instant::now() >= deadline {
                return Err(SerialError::Timeout { context });
            }
            match self.stream.read(&mut tmp) {
                Ok(0) => {
                    std::thread::sleep(Duration::from_millis(2));
                }
                Ok(n) => {
                    self.rx_buf.extend(&tmp[..n]);
                    return Ok(());
                }
                Err(ref e)
                    if e.kind() == io::ErrorKind::TimedOut
                        || e.kind() == io::ErrorKind::WouldBlock =>
                {
                    continue;
                }
                Err(ref e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(e) => return Err(SerialError::Io(e)),
            }
        }
    }

    fn read_line(&mut self, timeout: Duration) -> Result<Vec<u8>, SerialError> {
        let deadline = Instant::now() + timeout;
        loop {
            if let Some(pos) = self.rx_buf.iter().position(|&b| b == b'\n') {
                let mut line = Vec::with_capacity(pos + 1);
                for _ in 0..=pos {
                    line.push(self.rx_buf.pop_front().unwrap());
                }
                return Ok(line);
            }
            self.fill_buffer(deadline, "waiting for newline")?;
        }
    }

    fn read_exact_bytes(&mut self, dst: &mut [u8], timeout: Duration) -> Result<(), SerialError> {
        let deadline = Instant::now() + timeout;
        let mut written = 0;
        while written < dst.len() {
            while written < dst.len() {
                if let Some(b) = self.rx_buf.pop_front() {
                    dst[written] = b;
                    written += 1;
                } else {
                    break;
                }
            }
            if written < dst.len() {
                self.fill_buffer(deadline, "reading binary payload")?;
            }
        }
        Ok(())
    }

    fn read_until_prompt(&mut self, timeout: Duration) -> Result<Vec<u8>, SerialError> {
        let deadline = Instant::now() + timeout;
        let mut collected = Vec::new();
        let prompt = CHIBI_PROMPT;

        loop {
            while let Some(b) = self.rx_buf.pop_front() {
                collected.push(b);
                if collected.ends_with(prompt) {
                    collected.truncate(collected.len() - prompt.len());
                    return Ok(collected);
                }
            }
            self.fill_buffer(deadline, "waiting for ch> prompt")?;
        }
    }
}

fn is_ascii_error_prefix(hdr: &[u8; 4]) -> bool {
    matches!(
        hdr,
        b"err:" | b"usag" | b"usb " | b"keyp" | b"sd_r"
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Simple scripted duplex stream for deterministic testing of binary edge cases.
    struct ScriptedStream {
        rx: VecDeque<u8>,
        tx: Vec<u8>,
    }

    impl ScriptedStream {
        fn new(rx_bytes: Vec<u8>) -> Self {
            Self {
                rx: VecDeque::from(rx_bytes),
                tx: Vec::new(),
            }
        }
    }

    impl Read for ScriptedStream {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            // Deliberately return small chunks (11 bytes) to exercise packet-boundary buffering.
            let n = buf.len().min(11).min(self.rx.len());
            for slot in &mut buf[..n] {
                *slot = self.rx.pop_front().unwrap();
            }
            Ok(n)
        }
    }

    impl Write for ScriptedStream {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            self.tx.extend_from_slice(buf);
            Ok(buf.len())
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn text_command_handles_echo_and_ui_on_prefix() {
        let mut rx = Vec::new();
        rx.extend_from_slice(b"vbat\r\nui on\r\n4135 mV\r\nch> ");
        let mut shell = ChibiShell::new(ScriptedStream::new(rx), Duration::from_secs(1));

        let reply = shell.exec_text("vbat").unwrap();
        assert!(reply.ui_resumed);
        assert_eq!(reply.text, "4135 mV");
    }

    #[test]
    fn sd_read_handles_embedded_prompt_bytes_inside_binary_file() {
        // File payload deliberately contains `>` and `ch> ` bytes!
        let file_data = b"BM\x00\x01>fake bmp with ch> prompt inside\xFF\x00ch> end".to_vec();
        let size_le = (file_data.len() as u32).to_le_bytes();

        let mut rx = Vec::new();
        rx.extend_from_slice(b"sd_read -0.bmp\r\n");
        rx.extend_from_slice(&size_le);
        rx.extend_from_slice(&file_data);
        rx.extend_from_slice(b"ch> ");

        let mut shell = ChibiShell::new(ScriptedStream::new(rx), Duration::from_secs(1));
        let got = shell.exec_sd_read("-0.bmp", Duration::from_secs(1)).unwrap();
        assert_eq!(got, file_data);
    }

    #[test]
    fn sd_read_detects_firmware_missing_file_error() {
        let mut rx = Vec::new();
        rx.extend_from_slice(b"sd_read missing.bmp\r\nerr: (4) no file\r\nch> ");

        let mut shell = ChibiShell::new(ScriptedStream::new(rx), Duration::from_secs(1));
        let err = shell
            .exec_sd_read("missing.bmp", Duration::from_secs(1))
            .unwrap_err();
        match err {
            SerialError::DeviceReply(msg) => assert_eq!(msg, "err: (4) no file"),
            other => panic!("unexpected error variant: {other:?}"),
        }
    }

    #[test]
    fn scanraw_handles_closing_brace_byte_inside_sample_values() {
        // 0x0C7D has LSB = 0x7D ('}')! Naive delimiter scanning would break here.
        let s0: u16 = 0x0C7D;
        let s1: u16 = 0x7D20;

        let mut rx = Vec::new();
        rx.extend_from_slice(b"scanraw 144000000 148000000 2\r\n{");
        rx.push(b'x');
        rx.extend_from_slice(&s0.to_le_bytes());
        rx.push(b'x');
        rx.extend_from_slice(&s1.to_le_bytes());
        rx.extend_from_slice(b"}ch> ");

        let mut shell = ChibiShell::new(ScriptedStream::new(rx), Duration::from_secs(1));
        let samples = shell
            .exec_scanraw(144_000_000, 148_000_000, 2, Duration::from_secs(1))
            .unwrap();
        assert_eq!(samples, vec![s0, s1]);
    }
}
