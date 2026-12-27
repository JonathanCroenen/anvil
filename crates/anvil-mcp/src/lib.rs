//! MCP server that lets AI agents design, render, measure, print-check, simulate and export
//! parametric CAD models.
//!
//! [`serve_stdio`] runs [`AnvilMcpServer`] on standard input and output. The server works on its
//! own, and mirrors every change to an `anvil` GUI window when one is open.

pub mod bridge;
mod images;
pub mod requests;
mod server;
mod sheet;
mod skills;
mod summary;
mod window;

pub use server::{AnvilMcpServer, ToolError, ToolResult};

use anvil_core::DEFAULT_BRIDGE_PORT;
use anyhow::Result;
use rmcp::ServiceExt;
use rmcp::service::ServerInitializeError;
use std::path::PathBuf;

/// Configuration for the Anvil MCP server.
#[derive(Debug, Clone)]
pub struct McpConfig {
    /// Port of a locally running `anvil` GUI HTTP bridge, or `None` to force headless mode.
    pub bridge_port: Option<u16>,
    /// Optional JS parametric script to load at startup.
    pub initial_script_path: Option<PathBuf>,
}

impl Default for McpConfig {
    fn default() -> Self {
        Self {
            bridge_port: Some(DEFAULT_BRIDGE_PORT),
            initial_script_path: None,
        }
    }
}

/// Runs the Anvil MCP server over stdio until EOF or error.
///
/// All diagnostic logging must go to stderr because stdout carries MCP JSON-RPC frames. An initial
/// script that cannot be loaded is logged, and the server starts without a design.
pub async fn serve_stdio(config: McpConfig) -> Result<()> {
    let server = AnvilMcpServer::new(&config);
    if let Some(path) = &config.initial_script_path
        && let Err(error) = server.load_initial_script(path).await
    {
        tracing::error!("could not load the initial script: {error:#}");
    }
    let service = match server.serve(rmcp::transport::stdio()).await {
        Ok(service) => service,
        // The client left before the handshake.
        Err(ServerInitializeError::ConnectionClosed(_)) => return Ok(()),
        Err(error) => return Err(error.into()),
    };
    let reason = service.waiting().await?;
    tracing::debug!(?reason, "MCP session ended");
    Ok(())
}
