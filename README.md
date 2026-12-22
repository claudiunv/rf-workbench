# RF Workbench (`rf-workbench`)

Modular Amateur Radio & RF instrument control suite (starting with **TinySA Ultra / Basic**, designed to expand to **NanoVNA** and other bench gear) built in **Rust** around **nanomsg NNG** and **Thin-Envelope Protobuf** framing.

Because `rfwbd` owns the USB CDC-ACM serial link and exposes language-agnostic NNG sockets (`REQ/REP` + `PUB/SUB`), you can control instruments and subscribe to live RF sweeps simultaneously from the Rust CLI, a future GUI dashboard, or external Python/C++/Go scripts.

---

## Architecture

```text
[ TinySA Ultra / NanoVNA ]
         │  USB CDC-ACM (/dev/ttyACM0)
         ▼
┌─────────────────────────┐
│     rfwbd (Daemon)      │  Serial mutex, ChibiOS `ch> ` mixed text/binary framing
└────────┬───────────┬────┘
         │           │
    NNG REP0     NNG PUB0     Default: ipc:///tmp/rfwb-rpc.ipc & ipc:///tmp/rfwb-pub.ipc
    (Control)    (Streams)    Remote : tcp://0.0.0.0:5555      & tcp://0.0.0.0:5556
         │           │
         ▼           ▼
┌────────────┬────────────────┬───────────────────────────┐
│ rfwb (CLI) │ rfwb-gui (TBD) │ Python / C++ / Go Scripts │
└────────────┴────────────────┴───────────────────────────┘
```

### Workspace Layout

- `proto/rfwb/v1/rfwb.proto` — Canonical Protobuf v3 schema for all RPC commands and telemetry stream events.
- `crates/rfwb-proto` — Pure-Rust Protobuf codegen (`prost` + `protox`, no external `protoc` required) + thin binary envelope codecs.
- `crates/rfwb-bus` — NNG `REQ/REP` server/client and topic-prefixed `PUB/SUB` broadcaster/subscriber.
- `crates/rfwb-serial` — USB VID/PID instrument discovery (`0x1781:0x0A44`, `0x0483:0x5740`, `0x04B4:0x0008`) and buffered ChibiOS `ch> ` mixed text/binary shell framing.
- `crates/driver-tinysa` — TinySA Basic, Ultra, and Ultra+ driver (auto-profiling, sweep/RBW/LNA/attenuator control, `scanraw`, RGB565 screen `capture`, and MicroSD `sd_list` / `sd_read` / `sd_delete`).
- `crates/driver-nanovna` — NanoVNA driver crate placeholder for Phase 2.
- `apps/rfwbd` — Hardware bridge daemon.
- `apps/rfwb-cli` (`rfwb`) — Command-line client communicating with `rfwbd` over NNG.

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

### 2. Start the Daemon
```bash
# Local IPC (auto-connects if a TinySA is plugged in):
cargo run -p rfwbd -- --auto-connect

# Or expose over TCP on your LAN / shack Raspberry Pi:
cargo run -p rfwbd -- --rpc-url tcp://0.0.0.0:5555 --pub-url tcp://0.0.0.0:5556 --auto-connect
```

### 3. Control & Read TinySA Ultra Storage with `rfwb`
```bash
# Discover USB ports & connect
cargo run -p rfwb-cli -- ports
cargo run -p rfwb-cli -- connect
cargo run -p rfwb-cli -- info

# Internal MicroSD card operations (TinySA Ultra)
cargo run -p rfwb-cli -- sd ls
cargo run -p rfwb-cli -- sd ls "*.bmp"
cargo run -p rfwb-cli -- sd pull -- "-0.bmp" screenshot_0.bmp
cargo run -p rfwb-cli -- sd rm -- "-0.bmp"

# RF sweep control & fast binary scanraw (2m Amateur band example)
cargo run -p rfwb-cli -- tinysa sweep --start 144M --stop 148M --points 450
cargo run -p rfwb-cli -- tinysa lna on
cargo run -p rfwb-cli -- tinysa rbw 10
cargo run -p rfwb-cli -- tinysa scan --start 144M --stop 148M --points 900 --csv band_2m.csv

# Capture live LCD screen to a 24-bit BMP image
cargo run -p rfwb-cli -- tinysa capture screen.bmp

# Run any raw TinySA console command
cargo run -p rfwb-cli -- cmd help

# Monitor live NNG PUB/SUB sweeps & device events in another terminal
cargo run -p rfwb-cli -- monitor
```
