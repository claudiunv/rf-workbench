mod app;
mod waterfall;
mod worker;

use anyhow::Result;
use clap::Parser;
use rfwb_proto::{DEFAULT_PUB_URL, DEFAULT_RPC_URL};
use tracing_subscriber::EnvFilter;

use crate::app::RfWorkbenchApp;

/// RF Workbench Native GUI Dashboard (`rfwb-gui`) — communicates with `rfwbd` over NNG.
#[derive(Debug, Parser)]
#[command(name = "rfwb-gui", version, about)]
struct Args {
    /// NNG REQ/REP daemon endpoint
    #[arg(long, env = "RFWB_RPC_URL", default_value = DEFAULT_RPC_URL)]
    rpc_url: String,

    /// NNG PUB/SUB daemon endpoint
    #[arg(long, env = "RFWB_PUB_URL", default_value = DEFAULT_PUB_URL)]
    pub_url: String,
}

fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            EnvFilter::try_from_default_env().unwrap_or_else(|_| EnvFilter::new("info")),
        )
        .init();

    let args = Args::parse();

    let native_options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("RF Workbench — Spectrum Analyzer & Signal Generator")
            .with_inner_size([1360.0, 860.0])
            .with_min_inner_size([960.0, 620.0]),
        ..Default::default()
    };

    eframe::run_native(
        "RF Workbench",
        native_options,
        Box::new(move |cc| Ok(Box::new(RfWorkbenchApp::new(cc, args.rpc_url, args.pub_url)))),
    )
    .map_err(|e| anyhow::anyhow!("eframe failed: {e}"))?;

    Ok(())
}
