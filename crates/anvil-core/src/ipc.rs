use crate::types::{Annotation, LoadCase, ParamOverrides, SimResult, StepCameraView};
use serde::{Deserialize, Deserializer, Serialize};
use std::collections::BTreeMap;

fn deserialize_double_option<'de, T, D>(deserializer: D) -> Result<Option<Option<T>>, D::Error>
where
    T: Deserialize<'de>,
    D: Deserializer<'de>,
{
    Option::<T>::deserialize(deserializer).map(Some)
}

pub const DEFAULT_BRIDGE_PORT: u16 = 27842;

/// Shared printability/heatmap tolerances so `anvil-sim` and `anvil-render` agree exactly.
pub const BED_CONTACT_TOLERANCE_MM: f32 = 0.15;
pub const OVERHANG_ANGLE_TOLERANCE_DEG: f32 = 0.25;

/// Deterministic 64-bit FNV-1a hex fingerprint of a script text.
pub fn script_fingerprint(script: &str) -> String {
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for byte in script.as_bytes() {
        hash ^= u64::from(*byte);
        hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
    format!("{hash:016x}")
}

/// Deterministic 64-bit FNV-1a hex fingerprint of a script text plus its parameter overrides.
pub fn design_fingerprint(script: &str, params: &ParamOverrides) -> String {
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    let mut feed = |bytes: &[u8]| {
        for &byte in bytes {
            hash ^= u64::from(byte);
            hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    feed(script.as_bytes());
    feed(&[0xff]);
    for (key, &val) in params {
        feed(key.as_bytes());
        feed(&[0xfe]);
        // Canonicalize -0.0 to +0.0.
        let bits = if val == 0.0 { 0.0_f64.to_bits() } else { val.to_bits() };
        feed(&bits.to_le_bytes());
        feed(&[0xfd]);
    }
    format!("{hash:016x}")
}

/// Viewport & inspection state sent by `anvil mcp` so a GUI window with Follow enabled tracks
/// what the agent is looking at.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct BridgeViewSync {
    /// Target workspace mode: `"cad"`, `"print"`, `"physics"`, `"stress"`, or `"assembly"`.
    #[serde(default)]
    pub mode: Option<String>,
    /// Camera preset or explicit eye/target to transition the viewport toward.
    #[serde(default)]
    pub view: Option<StepCameraView>,
    #[serde(default)]
    pub orthographic: Option<bool>,
    #[serde(default)]
    pub section_enabled: Option<bool>,
    #[serde(default)]
    pub section_axis: Option<String>,
    #[serde(default)]
    pub section_offset: Option<f32>,
    #[serde(default)]
    pub section_flip: Option<bool>,
    #[serde(default)]
    pub explode_factor: Option<f32>,
    #[serde(default)]
    pub show_grid: Option<bool>,
    #[serde(default)]
    pub show_payloads: Option<bool>,
    #[serde(default)]
    pub overhang_heatmap: Option<bool>,
    #[serde(default)]
    pub overhang_angle_deg: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub auto_orient: Option<bool>,
    #[serde(default)]
    pub hidden_parts: Option<Vec<String>>,
    #[serde(default)]
    pub part_opacity: Option<BTreeMap<String, f32>>,
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        deserialize_with = "deserialize_double_option"
    )]
    pub highlight_part: Option<Option<String>>,
    #[serde(default)]
    pub build_step: Option<usize>,
    #[serde(default)]
    pub expected_design_hash: Option<String>,
}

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
        /// Optional script fingerprint guard so stale parameter updates are rejected if the GUI
        /// switched to a different script.
        #[serde(default)]
        expected_script_hash: Option<String>,
    },
    GetState,
    SetSimResult {
        result: SimResult,
        /// Optional design fingerprint guard so simulation results are never applied to a
        /// different design open in the GUI.
        #[serde(default)]
        expected_design_hash: Option<String>,
    },
    SetStressResult {
        #[serde(default)]
        label: Option<String>,
        load: LoadCase,
        /// Optional parts to render translucent so internal stress hot-spots stay visible.
        #[serde(default)]
        ghost_parts: Vec<String>,
        /// Optional parts to hide completely during this stress view.
        #[serde(default)]
        hide_parts: Vec<String>,
        /// Optional design fingerprint guard so stress results are never applied to a
        /// different design open in the GUI.
        #[serde(default)]
        expected_design_hash: Option<String>,
    },
    SetView(BridgeViewSync),
    ClearAnnotations,
    /// Requests that the GUI window close cleanly (used by MCP `close_window`).
    CloseWindow,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BridgeStateSnapshot {
    pub script: String,
    pub params: ParamOverrides,
    pub annotations: Vec<Annotation>,
    /// Unique identifier of the running GUI window instance serving this bridge.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub window_id: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "status", rename_all = "snake_case")]
pub enum BridgeResponse {
    Ok {
        #[serde(default)]
        message: Option<String>,
        #[serde(default)]
        state: Option<BridgeStateSnapshot>,
        /// Active user annotations currently pinned in the GUI, returned on every successful
        /// command so agents never miss user feedback during an active session.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        annotations: Vec<Annotation>,
    },
    Error {
        message: String,
    },
}
