use anvil_core::DEFAULT_BRIDGE_PORT;
use anyhow::Result;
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
/// All diagnostic logging must go to stderr because stdout carries MCP JSON-RPC frames.
pub async fn serve_stdio(_config: McpConfig) -> Result<()> {
    anyhow::bail!("anvil-mcp serve_stdio not yet implemented")
}
