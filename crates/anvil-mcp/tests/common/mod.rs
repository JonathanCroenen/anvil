//! Helpers shared by the integration tests.
#![allow(dead_code, reason = "each test binary uses a part of this module")]

use anvil_mcp::{AnvilMcpServer, McpConfig, ToolResult};
use base64::Engine;
use base64::prelude::BASE64_STANDARD;
use rmcp::handler::server::wrapper::Parameters;
use rmcp::model::CallToolResult;
use serde_json::Value;
use std::path::PathBuf;

pub const PHONE_STAND: &str = include_str!("../../../../examples/phone_stand.js");
pub const MESHING_GEARS: &str = include_str!("../../../../examples/meshing_gears.js");

/// A free plate that evaluates and simulates quickly.
pub const PLATE: &str = r##"
const w = param("width", 40, { min: 20, max: 80, unit: "mm" });
const h = param("height", 5);
assembly("plate")
  .part("plate", box(w, 30, h, { centered: true }), { color: "#ff0000" })
  .test("rest", { duration_s: 0.2, sweep_forces_n: [] });
"##;

pub fn server(bridge_port: Option<u16>) -> AnvilMcpServer {
    AnvilMcpServer::new(&McpConfig {
        bridge_port,
        initial_script_path: None,
    })
}

pub fn example_path(name: &str) -> String {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    path.join(name).to_str().unwrap().to_owned()
}

/// Path for a test's output that does not exist yet.
pub fn output_path(name: &str) -> PathBuf {
    let path = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(name);
    let _ = std::fs::remove_file(&path);
    path
}

/// The JSON text and decoded images of a successful call.
pub fn unpack(result: ToolResult) -> (Value, Vec<Png>) {
    let result = result.unwrap_or_else(|error| panic!("the tool failed: {error}"));
    unpack_content(&result)
}

pub fn unpack_content(result: &CallToolResult) -> (Value, Vec<Png>) {
    assert_ne!(result.is_error, Some(true), "{result:?}");
    let text = result.content[0].as_text().expect("JSON text comes first");
    let images = result.content[1..].iter().map(|content| {
        let image = content.as_image().expect("only images follow the text");
        assert_eq!(image.mime_type, "image/png");
        Png::decode(&BASE64_STANDARD.decode(&image.data).unwrap())
    });
    (serde_json::from_str(&text.text).unwrap(), images.collect())
}

pub fn json(result: ToolResult) -> Value {
    let (json, images) = unpack(result);
    assert!(images.is_empty());
    json
}

pub fn error(result: ToolResult) -> String {
    result.expect_err("the call should fail").to_string()
}

pub struct Png {
    pub size: [u32; 2],
    pub pixels: Vec<u8>,
}

impl Png {
    pub fn decode(bytes: &[u8]) -> Self {
        let mut reader = png::Decoder::new(bytes).read_info().expect("a PNG header");
        let mut pixels = vec![0; reader.output_buffer_size()];
        let info = reader.next_frame(&mut pixels).expect("PNG pixels");
        assert_eq!(info.color_type, png::ColorType::Rgb);
        Self {
            size: [info.width, info.height],
            pixels,
        }
    }

    /// Number of pixels for which `matches(r, g, b)` holds.
    pub fn count(&self, matches: impl Fn(i32, i32, i32) -> bool) -> usize {
        let pixels = self.pixels.as_chunks::<3>().0.iter();
        pixels
            .filter(|p| matches(p[0].into(), p[1].into(), p[2].into()))
            .count()
    }

    /// Pixels of a rectangle, row by row.
    pub fn crop(&self, [x, y]: [u32; 2], [width, height]: [u32; 2]) -> Vec<[u8; 3]> {
        let pixels = self.pixels.as_chunks::<3>().0;
        (y..y + height)
            .flat_map(|row| {
                let start = (row * self.size[0] + x) as usize;
                pixels[start..start + width as usize].iter().copied()
            })
            .collect()
    }
}

/// Arguments of a call that gives none.
pub fn defaults<T: Default>() -> Parameters<T> {
    Parameters(T::default())
}
