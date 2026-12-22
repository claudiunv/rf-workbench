//! Shared wire protocol definitions and thin NNG binary envelope framing for RF Workbench.
//!
//! ## Wire Framing
//! - **RPC (`REQ/REP`)**: `[ 'R', 'F', version (0x01), flags (0x00), Protobuf payload... ]`
//! - **Stream (`PUB/SUB`)**: `[ ASCII topic..., 0x00, 'R', 'F', version (0x01), flags (0x00), Protobuf StreamEvent... ]`

use prost::Message;
use thiserror::Error;

pub mod analysis;
pub mod bmp;
pub mod freq;
pub mod units;

pub mod v1 {
    include!(concat!(env!("OUT_DIR"), "/rfwb.v1.rs"));
}

/// Default local IPC endpoint for NNG REQ/REP control & storage RPCs.
pub const DEFAULT_RPC_URL: &str = "ipc:///tmp/rfwb-rpc.ipc";

/// Default local IPC endpoint for NNG PUB/SUB telemetry streams.
pub const DEFAULT_PUB_URL: &str = "ipc:///tmp/rfwb-pub.ipc";

/// 2-byte frame magic (`"RF"`).
pub const ENVELOPE_MAGIC: [u8; 2] = [b'R', b'F'];

/// Current wire envelope protocol version.
pub const PROTOCOL_VERSION: u8 = 1;

/// Fixed binary header size (`magic[2] + version[1] + flags[1]`).
pub const HEADER_LEN: usize = 4;

/// Standard topic hierarchy helpers for NNG PUB/SUB prefix filtering.
pub mod topics {
    pub const ROOT_PREFIX: &str = "rfwb.";

    pub fn tinysa_sweep(device_id: &str) -> String {
        format!("rfwb.tinysa.{device_id}.sweep")
    }

    pub fn device_state(device_id: &str) -> String {
        format!("rfwb.device.{device_id}.state")
    }
}

#[derive(Debug, Error)]
pub enum EnvelopeError {
    #[error("frame too short ({actual} bytes, expected at least {min})")]
    FrameTooShort { actual: usize, min: usize },

    #[error("invalid envelope magic: expected 'RF' (0x52 0x46), got 0x{0:02X} 0x{1:02X}")]
    InvalidMagic(u8, u8),

    #[error("unsupported protocol version {0} (supported: {PROTOCOL_VERSION})")]
    UnsupportedVersion(u8),

    #[error("stream frame is missing NUL (0x00) topic separator")]
    MissingTopicSeparator,

    #[error("invalid stream topic '{0}' (must be non-empty ASCII without NUL bytes)")]
    InvalidTopic(String),

    #[error("topic is not valid UTF-8: {0}")]
    InvalidTopicUtf8(#[from] std::str::Utf8Error),

    #[error("protobuf decode error: {0}")]
    ProtobufDecode(#[from] prost::DecodeError),
}

/// Encode a Protobuf RPC message (`RpcRequest` or `RpcResponse`) with the 4-byte thin header.
pub fn encode_rpc_frame<M: Message>(msg: &M, flags: u8) -> Vec<u8> {
    let payload_len = msg.encoded_len();
    let mut buf = Vec::with_capacity(HEADER_LEN + payload_len);
    buf.extend_from_slice(&ENVELOPE_MAGIC);
    buf.push(PROTOCOL_VERSION);
    buf.push(flags);
    msg.encode(&mut buf)
        .expect("encoding into pre-allocated Vec cannot fail");
    buf
}

/// Decode a 4-byte thin header + Protobuf RPC message, returning `(flags, message)`.
pub fn decode_rpc_frame<M: Message + Default>(frame: &[u8]) -> Result<(u8, M), EnvelopeError> {
    if frame.len() < HEADER_LEN {
        return Err(EnvelopeError::FrameTooShort {
            actual: frame.len(),
            min: HEADER_LEN,
        });
    }
    if [frame[0], frame[1]] != ENVELOPE_MAGIC {
        return Err(EnvelopeError::InvalidMagic(frame[0], frame[1]));
    }
    let version = frame[2];
    if version != PROTOCOL_VERSION {
        return Err(EnvelopeError::UnsupportedVersion(version));
    }
    let flags = frame[3];
    let msg = M::decode(&frame[HEADER_LEN..])?;
    Ok((flags, msg))
}

/// Encode a topic-prefixed NNG PUB/SUB stream frame:
/// `[topic_bytes, 0x00, 'R', 'F', version, flags, Protobuf StreamEvent]`
pub fn encode_stream_frame(
    topic: &str,
    event: &v1::StreamEvent,
    flags: u8,
) -> Result<Vec<u8>, EnvelopeError> {
    if topic.is_empty() || topic.as_bytes().contains(&0) || !topic.is_ascii() {
        return Err(EnvelopeError::InvalidTopic(topic.to_string()));
    }
    let payload_len = event.encoded_len();
    let mut buf = Vec::with_capacity(topic.len() + 1 + HEADER_LEN + payload_len);
    buf.extend_from_slice(topic.as_bytes());
    buf.push(0x00);
    buf.extend_from_slice(&ENVELOPE_MAGIC);
    buf.push(PROTOCOL_VERSION);
    buf.push(flags);
    event
        .encode(&mut buf)
        .expect("encoding into pre-allocated Vec cannot fail");
    Ok(buf)
}

/// Decode a topic-prefixed NNG PUB/SUB stream frame, returning `(topic, flags, StreamEvent)`.
pub fn decode_stream_frame(frame: &[u8]) -> Result<(String, u8, v1::StreamEvent), EnvelopeError> {
    let nul_idx = frame
        .iter()
        .position(|&b| b == 0x00)
        .ok_or(EnvelopeError::MissingTopicSeparator)?;

    if nul_idx == 0 {
        return Err(EnvelopeError::InvalidTopic(String::new()));
    }

    let topic = std::str::from_utf8(&frame[..nul_idx])?.to_string();
    let rest = &frame[nul_idx + 1..];
    let (flags, event) = decode_rpc_frame::<v1::StreamEvent>(rest)?;
    Ok((topic, flags, event))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rpc_envelope_roundtrip() {
        let req = v1::RpcRequest {
            request_id: 42,
            command: Some(v1::rpc_request::Command::Ping(v1::PingRequest {})),
        };
        let bytes = encode_rpc_frame(&req, 0);
        assert_eq!(&bytes[..4], b"RF\x01\x00");

        let (flags, decoded): (u8, v1::RpcRequest) = decode_rpc_frame(&bytes).unwrap();
        assert_eq!(flags, 0);
        assert_eq!(decoded.request_id, 42);
        assert!(matches!(
            decoded.command,
            Some(v1::rpc_request::Command::Ping(_))
        ));
    }

    #[test]
    fn stream_envelope_roundtrip() {
        let topic = topics::tinysa_sweep("ultra0");
        let ev = v1::StreamEvent {
            timestamp_unix_ms: 1_700_000_000_000,
            device_id: "ultra0".into(),
            payload: Some(v1::stream_event::Payload::Sweep(v1::SweepFrame {
                device_id: "ultra0".into(),
                timestamp_unix_ms: 1_700_000_000_000,
                start_hz: 144_000_000,
                stop_hz: 148_000_000,
                levels_dbm: vec![-95.5, -80.0, -22.25],
                sequence: 1,
                is_raw: false,
            })),
        };

        let frame = encode_stream_frame(&topic, &ev, 0x02).unwrap();
        assert!(frame.starts_with(b"rfwb.tinysa.ultra0.sweep\0RF\x01\x02"));

        let (decoded_topic, flags, decoded_ev) = decode_stream_frame(&frame).unwrap();
        assert_eq!(decoded_topic, topic);
        assert_eq!(flags, 0x02);
        assert_eq!(decoded_ev.device_id, "ultra0");
    }
}
