use crate::types::{Annotation, ParamOverrides, SimResult};
use serde::{Deserialize, Serialize};

pub const DEFAULT_BRIDGE_PORT: u16 = 27842;

/// Localhost HTTP/JSON bridge commands sent from `anvil mcp` to a running `anvil` GUI window.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "cmd", rename_all = "snake_case")]
pub enum BridgeCommand {
    Ping,
    SetScript {
        script: String,
        #[serde(default)]
        params: ParamOverrides,
    },
    UpdateParams {
        params: ParamOverrides,
    },
    GetState,
    SetSimResult {
        result: SimResult,
    },
    ClearAnnotations,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BridgeStateSnapshot {
    pub script: String,
    pub params: ParamOverrides,
    pub annotations: Vec<Annotation>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "status", rename_all = "snake_case")]
pub enum BridgeResponse {
    Ok {
        #[serde(default)]
        message: Option<String>,
        #[serde(default)]
        state: Option<BridgeStateSnapshot>,
    },
    Error {
        message: String,
    },
}
