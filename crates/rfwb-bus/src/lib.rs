//! NNG transport layer for RF Workbench (`REQ/REP` RPC + `PUB/SUB` live stream).

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::Duration;

use nng::options::protocol::pubsub::Subscribe;
use nng::options::{Options, RecvTimeout, SendTimeout};
use nng::{Message, Protocol, Socket};
use rfwb_proto::v1::{
    rpc_request, rpc_response, ErrorCode, RpcError, RpcRequest, RpcResponse, StreamEvent,
};
use rfwb_proto::{
    decode_rpc_frame, decode_stream_frame, encode_rpc_frame, encode_stream_frame, EnvelopeError,
};
use thiserror::Error;
use tracing::{debug, warn};

#[derive(Debug, Error)]
pub enum BusError {
    #[error("NNG transport error: {0}")]
    Nng(#[from] nng::Error),

    #[error("wire envelope error: {0}")]
    Envelope(#[from] EnvelopeError),

    #[error("remote error ({code:?}): {message}")]
    Remote { code: ErrorCode, message: String },

    #[error("unexpected or empty RPC response payload")]
    UnexpectedResponse,
}

/// Trait implemented by the daemon to service incoming NNG `REQ/REP` requests.
pub trait RpcHandler: Send + Sync {
    fn handle(&self, request: RpcRequest) -> RpcResponse;
}

impl<F> RpcHandler for F
where
    F: Fn(RpcRequest) -> RpcResponse + Send + Sync,
{
    fn handle(&self, request: RpcRequest) -> RpcResponse {
        (self)(request)
    }
}

/// Thread-safe NNG `PUB0` broadcaster for live sweep frames and device state events.
#[derive(Clone)]
pub struct EventPublisher {
    socket: Socket,
}

impl EventPublisher {
    /// Bind a new NNG `Pub0` socket at `pub_url` (e.g. `ipc:///tmp/rfwb-pub.ipc` or `tcp://0.0.0.0:5556`).
    pub fn bind(pub_url: &str) -> Result<Self, BusError> {
        let socket = Socket::new(Protocol::Pub0)?;
        socket.listen(pub_url)?;
        Ok(Self { socket })
    }

    /// Broadcast a `StreamEvent` under `topic`. Subscribers filter on leading topic bytes.
    pub fn publish(&self, topic: &str, event: &StreamEvent) -> Result<(), BusError> {
        let frame = encode_stream_frame(topic, event, 0)?;
        let msg = Message::from(frame.as_slice());
        self.socket.send(msg).map_err(|(_, err)| BusError::Nng(err))
    }
}

/// Blocking NNG `REP0` RPC loop. Periodically wakes up on `RecvTimeout` to check `shutdown`.
pub struct RpcServer {
    socket: Socket,
}

impl RpcServer {
    pub fn bind(rpc_url: &str) -> Result<Self, BusError> {
        let socket = Socket::new(Protocol::Rep0)?;
        socket.set_opt::<RecvTimeout>(Some(Duration::from_millis(250)))?;
        socket.listen(rpc_url)?;
        Ok(Self { socket })
    }

    pub fn serve<H: RpcHandler>(&self, handler: &H, shutdown: &AtomicBool) -> Result<(), BusError> {
        while !shutdown.load(Ordering::Relaxed) {
            let msg = match self.socket.recv() {
                Ok(m) => m,
                Err(nng::Error::TimedOut) => continue,
                Err(nng::Error::Closed) => break,
                Err(err) => return Err(BusError::Nng(err)),
            };

            let response = match decode_rpc_frame::<RpcRequest>(msg.as_slice()) {
                Ok((_flags, req)) => {
                    debug!(request_id = req.request_id, "handling RPC request");
                    handler.handle(req)
                }
                Err(err) => {
                    warn!("malformed RPC envelope: {err}");
                    RpcResponse {
                        request_id: 0,
                        result: Some(rpc_response::Result::Error(RpcError {
                            code: ErrorCode::InvalidArgument as i32,
                            message: format!("envelope decode failure: {err}"),
                        })),
                    }
                }
            };

            let encoded = encode_rpc_frame(&response, 0);
            let reply_msg = Message::from(encoded.as_slice());
            if let Err((_, err)) = self.socket.send(reply_msg) {
                warn!("failed sending RPC response: {err}");
            }
        }
        Ok(())
    }
}

/// NNG `REQ0` RPC client for communicating with `rfwbd`.
pub struct RpcClient {
    socket: Socket,
    next_id: AtomicU64,
}

impl RpcClient {
    pub fn connect(rpc_url: &str, timeout: Option<Duration>) -> Result<Self, BusError> {
        let socket = Socket::new(Protocol::Req0)?;
        socket.set_opt::<SendTimeout>(timeout)?;
        socket.set_opt::<RecvTimeout>(timeout)?;
        socket.dial(rpc_url)?;
        Ok(Self {
            socket,
            next_id: AtomicU64::new(1),
        })
    }

    /// Send a typed command variant and return the decoded `rpc_response::Result`.
    pub fn call(&self, command: rpc_request::Command) -> Result<rpc_response::Result, BusError> {
        let request_id = self.next_id.fetch_add(1, Ordering::Relaxed);
        let req = RpcRequest {
            request_id,
            command: Some(command),
        };
        let frame = encode_rpc_frame(&req, 0);
        self.socket
            .send(Message::from(frame.as_slice()))
            .map_err(|(_, err)| BusError::Nng(err))?;

        let reply = self.socket.recv()?;
        let (_flags, resp) = decode_rpc_frame::<RpcResponse>(reply.as_slice())?;

        match resp.result {
            Some(rpc_response::Result::Error(err)) => {
                let code = ErrorCode::try_from(err.code).unwrap_or(ErrorCode::Unspecified);
                Err(BusError::Remote {
                    code,
                    message: err.message,
                })
            }
            Some(other) => Ok(other),
            None => Err(BusError::UnexpectedResponse),
        }
    }
}

/// NNG `SUB0` stream subscriber with C-level topic prefix filtering.
pub struct EventSubscriber {
    socket: Socket,
}

impl EventSubscriber {
    pub fn connect(
        pub_url: &str,
        topic_prefix: &str,
        recv_timeout: Option<Duration>,
    ) -> Result<Self, BusError> {
        let socket = Socket::new(Protocol::Sub0)?;
        socket.set_opt::<RecvTimeout>(recv_timeout)?;
        socket.set_opt::<Subscribe>(topic_prefix.as_bytes().to_vec())?;
        socket.dial(pub_url)?;
        Ok(Self { socket })
    }

    /// Receive the next `(topic, StreamEvent)` matching the subscribed prefix.
    /// Returns `Ok(None)` if `recv_timeout` elapses without an event.
    pub fn recv(&self) -> Result<Option<(String, StreamEvent)>, BusError> {
        match self.socket.recv() {
            Ok(msg) => {
                let (topic, _flags, event) = decode_stream_frame(msg.as_slice())?;
                Ok(Some((topic, event)))
            }
            Err(nng::Error::TimedOut) => Ok(None),
            Err(err) => Err(BusError::Nng(err)),
        }
    }
}

/// Helper to spawn an `RpcServer` on a background thread during tests or embedded runs.
pub fn spawn_rpc_server<H>(
    server: RpcServer,
    handler: Arc<H>,
    shutdown: Arc<AtomicBool>,
) -> std::thread::JoinHandle<Result<(), BusError>>
where
    H: RpcHandler + 'static,
{
    std::thread::spawn(move || server.serve(handler.as_ref(), shutdown.as_ref()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use rfwb_proto::topics;
    use rfwb_proto::v1::{stream_event, PingRequest, PingResponse, SweepFrame};

    #[test]
    fn nng_rpc_and_pubsub_roundtrip_inproc() {
        let rpc_url = "inproc://rfwb-test-rpc";
        let pub_url = "inproc://rfwb-test-pub";

        let server = RpcServer::bind(rpc_url).unwrap();
        let publisher = EventPublisher::bind(pub_url).unwrap();
        let shutdown = Arc::new(AtomicBool::new(false));

        let pub_clone = publisher.clone();
        let handler = Arc::new(move |req: RpcRequest| -> RpcResponse {
            match req.command {
                Some(rpc_request::Command::Ping(_)) => {
                    let _ = pub_clone.publish(
                        &topics::tinysa_sweep("ultra0"),
                        &StreamEvent {
                            timestamp_unix_ms: 1234,
                            device_id: "ultra0".into(),
                            payload: Some(stream_event::Payload::Sweep(SweepFrame {
                                device_id: "ultra0".into(),
                                timestamp_unix_ms: 1234,
                                start_hz: 88_000_000,
                                stop_hz: 108_000_000,
                                levels_dbm: vec![-90.0, -45.5],
                                sequence: 1,
                                is_raw: false,
                            })),
                        },
                    );
                    RpcResponse {
                        request_id: req.request_id,
                        result: Some(rpc_response::Result::Ping(PingResponse {
                            daemon_version: "0.1.0-test".into(),
                            connected_devices: 1,
                        })),
                    }
                }
                _ => unreachable!(),
            }
        });

        let join = spawn_rpc_server(server, handler, shutdown.clone());

        let subscriber =
            EventSubscriber::connect(pub_url, "rfwb.tinysa.", Some(Duration::from_secs(2)))
                .unwrap();
        let client = RpcClient::connect(rpc_url, Some(Duration::from_secs(2))).unwrap();

        let res = client
            .call(rpc_request::Command::Ping(PingRequest {}))
            .unwrap();
        match res {
            rpc_response::Result::Ping(p) => {
                assert_eq!(p.daemon_version, "0.1.0-test");
                assert_eq!(p.connected_devices, 1);
            }
            _ => panic!("expected Ping response"),
        }

        let (topic, ev) = subscriber.recv().unwrap().expect("expected stream event");
        assert_eq!(topic, "rfwb.tinysa.ultra0.sweep");
        assert_eq!(ev.device_id, "ultra0");

        shutdown.store(true, Ordering::Relaxed);
        join.join().unwrap().unwrap();
    }
}
