//! NanoVNA (H / H4 / V2) driver placeholder for RF Workbench Phase 2.
//!
//! NanoVNA-H and H4 share `rfwb_serial::ChibiShell` (`ch> ` console, `frequencies`, `data`,
//! `capture`, and `sd_list` / `sd_read` on H4), while V2 / LiteVNA use a binary register protocol.

use thiserror::Error;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NanoVnaVariant {
    H,
    H4,
    V2,
}

#[derive(Debug, Error)]
pub enum NanoVnaError {
    #[error("NanoVNA driver support is scheduled for Phase 2")]
    NotImplementedYet,
}
