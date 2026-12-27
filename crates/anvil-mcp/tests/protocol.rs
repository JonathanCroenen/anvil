//! Speaks JSON-RPC to the server over an in-memory stream, as an MCP client would over stdio.

mod common;

use common::*;
use rmcp::ServiceExt;
use rmcp::model::CallToolResult;
use serde_json::{Value, json};
use tokio::io::{
    AsyncBufReadExt, AsyncWriteExt, BufReader, DuplexStream, Lines, ReadHalf, WriteHalf, split,
};
use tokio::task::JoinHandle;

struct Client {
    lines: Lines<BufReader<ReadHalf<DuplexStream>>>,
    writer: WriteHalf<DuplexStream>,
    next_id: u64,
    session: JoinHandle<()>,
}

impl Client {
    /// Connects to a new server and completes the handshake.
    async fn connect() -> (Self, Value) {
        let (ours, theirs) = tokio::io::duplex(64 * 1024);
        let session = tokio::spawn(async move {
            let service = server(None).serve(split(theirs)).await.unwrap();
            service.waiting().await.unwrap();
        });
        let (reader, writer) = split(ours);
        let mut client = Self {
            lines: BufReader::new(reader).lines(),
            writer,
            next_id: 1,
            session,
        };
        let params = json!({
            "protocolVersion": "2025-06-18",
            "capabilities": {},
            "clientInfo": { "name": "test", "version": "0" },
        });
        let info = client.request("initialize", params).await;
        let initialized = json!({ "jsonrpc": "2.0", "method": "notifications/initialized" });
        client.send(initialized).await;
        (client, info["result"].clone())
    }

    async fn send(&mut self, message: Value) {
        let line = format!("{message}\n");
        self.writer.write_all(line.as_bytes()).await.unwrap();
    }

    /// Sends a request and returns the whole response message.
    async fn request(&mut self, method: &str, params: Value) -> Value {
        let id = self.next_id;
        self.next_id += 1;
        let request = json!({ "jsonrpc": "2.0", "id": id, "method": method, "params": params });
        self.send(request).await;
        loop {
            let line = self.lines.next_line().await.unwrap();
            let message: Value = serde_json::from_str(&line.expect("a response")).unwrap();
            if message["id"] == id {
                return message;
            }
        }
    }

    async fn call(&mut self, tool: &str, arguments: Value) -> CallToolResult {
        let params = json!({ "name": tool, "arguments": arguments });
        let mut response = self.request("tools/call", params).await;
        assert!(response.get("error").is_none(), "{response}");
        serde_json::from_value(response["result"].take()).unwrap()
    }
}

#[tokio::test]
async fn handshake_introduces_the_server() {
    let (client, info) = Client::connect().await;
    assert_eq!(info["serverInfo"]["name"], "anvil");
    let icons = info["serverInfo"]["icons"].as_array().unwrap();
    assert_eq!(icons.len(), 2);
    assert!(
        icons[0]["src"]
            .as_str()
            .unwrap()
            .starts_with("data:image/svg+xml;base64,")
    );
    assert!(
        icons[1]["src"]
            .as_str()
            .unwrap()
            .starts_with("data:image/png;base64,")
    );
    assert!(info["capabilities"]["tools"].is_object());
    assert!(info["capabilities"]["resources"].is_object());
    assert_eq!(
        info["capabilities"]["extensions"]["io.modelcontextprotocol/skills"]["directoryRead"],
        true
    );
    let instructions = info["instructions"].as_str().unwrap();
    assert!(instructions.contains("get_api_reference"));

    // Closing the stream ends the session.
    let Client {
        writer,
        lines,
        session,
        ..
    } = client;
    drop(lines.into_inner().into_inner().unsplit(writer));
    session.await.unwrap();
}

#[tokio::test]
async fn every_tool_is_listed_with_a_schema() {
    let (mut client, _) = Client::connect().await;
    let response = client.request("tools/list", json!({})).await;
    let tools = response["result"]["tools"].as_array().unwrap();
    let mut names: Vec<&str> = tools.iter().map(|t| t["name"].as_str().unwrap()).collect();
    names.sort_unstable();
    let expected = [
        "analyze_printability",
        "analyze_stress",
        "clear_annotations",
        "close_window",
        "export_model",
        "get_api_reference",
        "get_build_guide",
        "get_state",
        "load_script_file",
        "measure",
        "open_window",
        "render_views",
        "run_simulation",
        "set_script",
        "update_params",
    ];
    assert_eq!(names, expected);
    for tool in tools {
        assert!(tool["description"].as_str().unwrap().len() > 40, "{tool}");
        assert_eq!(tool["inputSchema"]["type"], "object", "{tool}");
        let properties = tool["inputSchema"]["properties"].as_object();
        for (name, schema) in properties.into_iter().flatten() {
            assert!(schema["description"].is_string(), "{} {name}", tool["name"]);
        }
    }
    let tool = |name: &str| tools.iter().find(|t| t["name"] == name).unwrap();
    assert_eq!(
        tool("set_script")["inputSchema"]["required"],
        json!(["script"])
    );
    assert!(
        tool("render_views")["inputSchema"]
            .get("required")
            .is_none()
    );
}

#[tokio::test]
async fn tools_are_called_with_plain_json() {
    let (mut client, _) = Client::connect().await;
    let result = client
        .call(
            "set_script",
            json!({ "script": PLATE, "params": { "width": 60 } }),
        )
        .await;
    let (design, _) = unpack_content(&result);
    assert_eq!(design["parts"][0]["stats"]["size_mm"][0], 60.0);

    let arguments = json!({
        "views": ["iso", "bottom"],
        "width": 400,
        "orthographic": true,
        "section_plane": { "axis": [1, 0, 0], "offset_mm": 0 },
    });
    let result = client.call("render_views", arguments).await;
    let (_, images) = unpack_content(&result);
    assert_eq!(images[0].size, [400, 150]);

    let arguments = json!({
        "override_test": { "name": "quick", "duration_s": 0.1 },
        "render_keyframes": false,
    });
    let (sim, _) = unpack_content(&client.call("run_simulation", arguments).await);
    assert_eq!(sim["test_name"], "quick");

    let export_path = output_path("protocol_print.stl");
    let arguments = json!({
        "path": export_path.to_str().unwrap(),
        "layout": "print",
        "part_spacing_mm": 4.0,
    });
    let (exported, _) = unpack_content(&client.call("export_model", arguments).await);
    assert_eq!(exported["layout"], "print");

    let stress_args = json!({
        "part": "plate",
        "force_n": [0.0, 0.0, -5.0],
        "render_heatmap": false,
    });
    let (stress, _) = unpack_content(&client.call("analyze_stress", stress_args).await);
    assert_eq!(stress["part"], "plate");

    let guide_args = json!({ "render_steps": false });
    let (guide, _) = unpack_content(&client.call("get_build_guide", guide_args).await);
    assert_eq!(guide["printed_parts"].as_array().unwrap().len(), 1);
}

#[tokio::test]
async fn mistakes_come_back_as_tool_errors() {
    let (mut client, _) = Client::connect().await;
    for (tool, arguments, hint) in [
        ("measure", json!({}), "set_script"),
        ("set_script", json!({ "script": "nope()" }), "nope"),
        ("set_script", json!({ "code": PLATE }), "code"),
        ("render_views", json!({ "views": "iso" }), "sequence"),
        ("clear_annotations", json!({ "id": 7 }), "id"),
        ("open_window", json!({}), "--no-bridge"),
        ("get_api_reference", json!({ "topic": "gears" }), "topic"),
    ] {
        let result = client.call(tool, arguments).await;
        assert_eq!(result.is_error, Some(true));
        let text = &result.content[0].as_text().unwrap().text;
        assert!(text.contains(hint), "{text}");
    }

    // Empty arguments succeed for parameterless tools.
    let cleared = client.call("clear_annotations", json!({})).await;
    assert_ne!(cleared.is_error, Some(true));
    let reference = client.call("get_api_reference", json!({})).await;
    assert_ne!(reference.is_error, Some(true));
}

#[tokio::test]
async fn embedded_skill_is_discoverable_and_readable() {
    let (mut client, _) = Client::connect().await;

    let listed = client.request("skills/list", json!({})).await;
    let skills = listed["result"]["skills"].as_array().unwrap();
    assert_eq!(skills.len(), 1);
    let skill = &skills[0];
    assert_eq!(skill["uri"], "skill://anvil-cad/SKILL.md");
    assert_eq!(skill["frontmatter"]["name"], "anvil-cad");
    assert_eq!(skill["resources"].as_array().unwrap().len(), 3);

    let fetched = client
        .request("skills/get", json!({ "uri": "skill://anvil-cad/SKILL.md" }))
        .await;
    assert_eq!(
        fetched["result"]["skill"]["uri"],
        "skill://anvil-cad/SKILL.md"
    );

    let missing = client
        .request("skills/get", json!({ "uri": "skill://nope/SKILL.md" }))
        .await;
    assert_eq!(missing["error"]["code"], -32602);

    let resources = client.request("resources/list", json!({})).await;
    assert_eq!(
        resources["result"]["resources"][0]["uri"],
        "skill://anvil-cad/SKILL.md"
    );

    let skill_md = client
        .request(
            "resources/read",
            json!({ "uri": "skill://anvil-cad/SKILL.md" }),
        )
        .await;
    let text = skill_md["result"]["contents"][0]["text"].as_str().unwrap();
    assert!(text.contains("name: anvil-cad"));

    let api_ref = client
        .request(
            "resources/read",
            json!({ "uri": "skill://anvil-cad/references/api_reference.md" }),
        )
        .await;
    let ref_text = api_ref["result"]["contents"][0]["text"].as_str().unwrap();
    assert!(ref_text.contains("Assembly"));

    let root_dir = client
        .request(
            "resources/directory/read",
            json!({ "uri": "skill://anvil-cad" }),
        )
        .await;
    let entries = root_dir["result"]["resources"].as_array().unwrap();
    assert_eq!(entries.len(), 2);
}
