mod service;

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

use anyhow::{Context, Result};
use clap::Parser;
use rfwb_bus::{EventPublisher, RpcServer};
use rfwb_proto::{DEFAULT_PUB_URL, DEFAULT_RPC_URL};
use tracing::{info, warn};
use tracing_subscriber::EnvFilter;

use crate::service::WorkbenchService;

/// RF Workbench Hardware Daemon (`rfwbd`)
///
/// Multiplexes USB RF instruments (TinySA, NanoVNA) over NNG REQ/REP and PUB/SUB sockets.
#[derive(Debug, Parser)]
#[command(name = "rfwbd", version, about)]
struct Args {
    /// NNG REQ/REP listen URL for control & storage commands (e.g. ipc:///tmp/rfwb-rpc.ipc or tcp://0.0.0.0:5555)
    #[arg(long, env = "RFWB_RPC_URL", default_value = DEFAULT_RPC_URL)]
    rpc_url: String,

    /// NNG PUB/SUB listen URL for live sweep & state telemetry (e.g. ipc:///tmp/rfwb-pub.ipc or tcp://0.0.0.0:5556)
    #[arg(long, env = "RFWB_PUB_URL", default_value = DEFAULT_PUB_URL)]
    pub_url: String,

    /// Automatically connect to the first discovered RF USB instrument on startup
    #[arg(long)]
    auto_connect: bool,
}

fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            EnvFilter::try_from_default_env().unwrap_or_else(|_| EnvFilter::new("info")),
        )
        .init();

    let args = Args::parse();

    cleanup_stale_ipc(&args.rpc_url);
    cleanup_stale_ipc(&args.pub_url);

    let publisher = EventPublisher::bind(&args.pub_url)
        .with_context(|| format!("failed binding NNG PUB0 socket on {}", args.pub_url))?;
    let rpc_server = RpcServer::bind(&args.rpc_url)
        .with_context(|| format!("failed binding NNG REP0 socket on {}", args.rpc_url))?;

    let service = Arc::new(WorkbenchService::new(publisher, args.auto_connect));

    info!(
        rpc_url = %args.rpc_url,
        pub_url = %args.pub_url,
        "rfwbd listening on NNG endpoints"
    );

    if args.auto_connect {
        let svc_probe = service.clone();
        std::thread::Builder::new()
            .name("rfwbd-autoconnect".into())
            .spawn(move || match svc_probe.connect_first_available() {
                Ok(Some(dev)) => info!(
                    device_id = %dev.device_id,
                    port = %dev.port_path,
                    board = %dev.board_name,
                    "auto-connected instrument"
                ),
                Ok(None) => {
                    info!("--auto-connect: no matching USB RF instruments currently attached")
                }
                Err(err) => warn!("--auto-connect initial probe failed: {}", err.message),
            })
            .context("failed spawning auto-connect thread")?;
    }

    let shutdown = Arc::new(AtomicBool::new(false));
    let shutdown_signal = shutdown.clone();
    ctrlc::set_handler(move || {
        info!("received interrupt signal, shutting down rfwbd...");
        shutdown_signal.store(true, Ordering::Relaxed);
    })
    .context("failed installing Ctrl-C handler")?;

    rpc_server.serve(service.as_ref(), &shutdown)?;
    service.shutdown();

    cleanup_stale_ipc(&args.rpc_url);
    cleanup_stale_ipc(&args.pub_url);
    info!("rfwbd stopped cleanly");
    Ok(())
}

fn cleanup_stale_ipc(url: &str) {
    if let Some(path) = url.strip_prefix("ipc://") {
        let _ = std::fs::remove_file(path);
    }
}
