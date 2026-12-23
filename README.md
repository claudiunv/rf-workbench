# RF Workbench (`rf-workbench`)

[![License: MPL 2.0](https://img.shields.io/badge/License-MPL_2.0-brightgreen.svg)](https://opensource.org/licenses/MPL-2.0)

Modular Amateur Radio & RF instrument control suite (starting with **TinySA Ultra / Basic**, designed to expand to **NanoVNA** and other bench gear) built in **Rust** around **nanomsg NNG** and **Thin-Envelope Protobuf** framing.

Because `rfwbd` owns the USB CDC-ACM serial link and exposes language-agnostic NNG sockets (`REQ/REP` + `PUB/SUB`), you can control instruments and subscribe to live RF sweeps simultaneously from the native Rust GUI (`rfwb-gui`), the CLI (`rfwb`), or external Python/C++/Go scripts.

---

## Screenshots

### Live Spectrum Analyzer, Multi-Markers (`M1`–`M8`), Automated Measurements & Waterfall
![Spectrum Analyzer & Waterfall](docs/screenshots/spectrum-waterfall.png)

### RF Signal Generator & CAL Output (with Safety Interlock Banner)
![Signal Generator & CAL](docs/screenshots/signal-generator.png)

### TinySA Ultra MicroSD Card Browser & Native 16-bit Screenshot Preview
![MicroSD Storage Browser](docs/screenshots/microsd-storage.png)

---

## Architecture

```text
[ TinySA Ultra / NanoVNA ]
         │  USB CDC-ACM (/dev/ttyACM*)
         ▼
┌─────────────────────────┐
│     rfwbd (Daemon)      │  Serial mutex, background sweep streamer, USB reconnects
└────────┬───────────┬────┘
         │           │
    NNG REP0     NNG PUB0     Default: ipc:///tmp/rfwb-rpc.ipc & ipc:///tmp/rfwb-pub.ipc
    (Control)    (Streams)    Remote : tcp://0.0.0.0:5555      & tcp://0.0.0.0:5556
         │           │
         ▼           ▼
┌────────────┬────────────────┬───────────────────────────┐
│ rfwb (CLI) │ rfwb-gui (egui)│ Python / C++ / Go Scripts │
└────────────┴────────────────┴───────────────────────────┘
```

### Workspace Layout

- `proto/rfwb/v1/rfwb.proto` — Canonical Protobuf v3 schema for all RPC commands and telemetry stream events.
- `crates/rfwb-proto` — Pure-Rust Protobuf codegen (`prost` + `protox`, no external `protoc` required), thin binary envelope codecs, RF frequency parser/formatter, and 16/24/32-bit BMP codecs.
- `crates/rfwb-bus` — NNG `REQ/REP` server/client and topic-prefixed `PUB/SUB` broadcaster/subscriber.
- `crates/rfwb-serial` — USB VID/PID instrument discovery (`0x1781:0x0A44`, `0x0483:0x5740`, `0x04B4:0x0008`) and buffered ChibiOS `ch> ` mixed text/binary shell framing.
- `crates/driver-tinysa` — TinySA Basic, Ultra, and Ultra+ driver:
  - Spectrum Analyzer controls (`sweep`, `rbw`, `attenuate`, `lna`, `ui`, `scanraw`, RGB565 `capture`)
  - Signal Generator & CAL controls (`mode`, `output`, CW `frequency`, `level`, `AM`/`FM` modulation, `caloutput`) with firmware-verified settle/pause discipline and RF-off safety transitions
  - Internal MicroSD storage (`sd_list`, `sd_read`, `sd_delete`)
- `crates/driver-nanovna` — NanoVNA driver crate placeholder for next phase.
- `apps/rfwbd` — Hardware bridge daemon with per-device continuous background sweep streaming.
- `apps/rfwb-cli` (`rfwb`) — Command-line client over NNG.
- `apps/rfwb-gui` (`rfwb-gui`) — Native Rust desktop dashboard (`eframe` / `egui` / `egui_plot`) over NNG.

---

## Wire Envelope Specification (Foreign Language Clients)

Any language with an NNG library (`pynng`, `libnng`, Go `mangos/v3`, etc.) and Protobuf support (`proto/rfwb/v1/rfwb.proto`) can talk to `rfwbd`:

1. **`REQ0` / `REP0` (Control & Storage RPC)**
   ```text
   [ 'R' (0x52) | 'F' (0x46) | version (0x01) | flags (0x00) | Protobuf RpcRequest / RpcResponse ]
   ```
2. **`PUB0` / `SUB0` (Telemetry & State Streams)**
   ```text
   [ ASCII topic | 0x00 | 'R' (0x52) | 'F' (0x46) | version (0x01) | flags (0x00) | Protobuf StreamEvent ]
   ```
   - `rfwb.tinysa.<device_id>.sweep` — `SweepFrame`
   - `rfwb.device.<device_id>.state` — `DeviceStateEvent`

---

## Quick Start

### 1. Build & Test
```bash
cargo test
cargo build --release
```

### 2. Start the Daemon (`rfwbd`)
```bash
# Local IPC (auto-connects if a TinySA is plugged in):
cargo run -p rfwbd -- --auto-connect

# Or expose over TCP on your LAN / shack Raspberry Pi:
cargo run -p rfwbd -- --rpc-url tcp://0.0.0.0:5555 --pub-url tcp://0.0.0.0:5556 --auto-connect
```

### 3. Launch the Native GUI Dashboard (`rfwb-gui`)
```bash
cargo run -p rfwb-gui
```
Dashboard tabs:
- **Spectrum & Waterfall**:
  - **Level Units**: Instant switching across **`dBm`**, **`dBmV`**, **`dBµV`**, **`Vrms`**, **`Vpp`**, **`Watt`**, and **`RAW`** (synchronized to the TinySA's `trace <unit>` setting, including hardware uncalibrated `RAW` detector mode and auto-scaled SI Y-axis labels).
  - **Multiple Markers (`M1`–`M8`)**: Independent `Normal`, `Peak Track`, and `Min Track` markers across `Live` / `Max Hold` / `Min Hold` / `EMA Avg` traces, `Δ` delta reference markers (`ΔHz` & `dBc`), 1 Hz noise density (`dBm/Hz`), double-click-on-plot placement, 1-click **Top 4 / Top 8 Peaks** auto-placement, and **Push to LCD** hardware marker sync.
  - **Automated RF Measurements**: Real-time **Harmonics & THD (%)**, **Channel Power & ACPR (dBc)**, **Occupied Bandwidth (99% OBW)**, **-N dB Passband Width & Loaded Q**, **SNR & Noise Floor**, **Two-Tone OIP3 / IMD3**, **AM Modulation Depth (%)**, and **Phase Noise (dBc/Hz)** with visual plot overlays.
  - **Waterfall & Controls**: Scrolling color spectrogram (with dynamic range **Auto-Fit**), Amateur Radio band presets (`160m`–`2.4G`), **`EXT GAIN` external attenuator/amplifier compensation (`-100..+100 dB`)** with physical SMA port overload monitoring (`+10 dBm` max), LNA/Attenuator/RBW front-end controls, and unit-aware CSV export.
- **Signal Generator & CAL**: Mode switcher, carrier frequency step buttons, output level (`-76` to `-6 dBm`), CW/AM/FM modulation, two-step **Arm RF Output** safety interlock + global **SHUT OFF RF OUTPUT** banner, and CAL port reference output (`1`–`30 MHz`).
- **MicroSD Storage**: Browse files on the TinySA Ultra SD card, preview 16-bit `.bmp` screenshots and `.csv` sweeps directly inside the GUI, download to PC, or delete with confirmation.
- **Screen Mirror & Console**: Capture the `480×320` TinySA LCD screen to BMP and run interactive `ch> ` commands.

### 4. CLI Usage (`rfwb`)
```bash
# Device discovery & health
cargo run -p rfwb-cli -- ports
cargo run -p rfwb-cli -- info

# Display & hardware level units + external attenuator/preamp compensation (EXT GAIN)
cargo run -p rfwb-cli -- tinysa ext-gain -40
cargo run -p rfwb-cli -- tinysa unit Watt
cargo run -p rfwb-cli -- tinysa scan --start 144M --stop 148M --unit Watt
cargo run -p rfwb-cli -- tinysa ext-gain 0

# Hardware markers (M1..M8 on Ultra) & automated RF measurements
cargo run -p rfwb-cli -- tinysa marker set 1 peak
cargo run -p rfwb-cli -- tinysa marker set 2 145.5M
cargo run -p rfwb-cli -- tinysa marker delta 2 1
cargo run -p rfwb-cli -- tinysa marker ls
cargo run -p rfwb-cli -- tinysa measure --start 10M --stop 100M --unit dBm harmonics --orders 5
cargo run -p rfwb-cli -- tinysa measure --start 145.4M --stop 145.6M --unit dBmuV obw --percent 99
cargo run -p rfwb-cli -- tinysa measure --start 14M --stop 14.35M --unit Vrms peaks --count 6

# Continuous background sweep streaming + live monitor
cargo run -p rfwb-cli -- tinysa stream start --start 144M --stop 148M --points 450
cargo run -p rfwb-cli -- tinysa stream status
cargo run -p rfwb-cli -- monitor
cargo run -p rfwb-cli -- tinysa stream stop

# Signal Generator & CAL port (RF output defaults OFF until explicitly enabled)
cargo run -p rfwb-cli -- tinysa gen config --freq 145.5M --level -35 --mod fm --mod-freq 1000 --fm-dev 3000
cargo run -p rfwb-cli -- tinysa gen output on
cargo run -p rfwb-cli -- tinysa gen output off
cargo run -p rfwb-cli -- tinysa mode sa
cargo run -p rfwb-cli -- tinysa cal 10
cargo run -p rfwb-cli -- tinysa cal off

# Internal MicroSD card operations (TinySA Ultra)
cargo run -p rfwb-cli -- sd ls
cargo run -p rfwb-cli -- sd pull 145_2_TYT.bmp ./145_2_TYT.bmp
```

---

## License

This project is licensed under the **Mozilla Public License 2.0 (`MPL-2.0`)** — see [`LICENSE`](LICENSE) for details.
