//! Client of the localhost HTTP bridge that a running `anvil` GUI window serves.

use anvil_core::ipc::BridgeStateSnapshot;
use anvil_core::{Annotation, BridgeCommand, BridgeResponse};
use serde_json::{Map, Value};
use std::net::Ipv4Addr;
use std::sync::{Arc, PoisonError, RwLock};
use std::time::Duration;

const CONNECT_TIMEOUT: Duration = Duration::from_millis(500);
const FAST_TIMEOUT: Duration = Duration::from_secs(2);
const EVAL_TIMEOUT: Duration = Duration::from_secs(15);

/// Why a command did not take effect in the GUI.
#[derive(Debug, thiserror::Error)]
pub enum BridgeError {
    #[error("the GUI bridge is disabled")]
    Disabled,
    /// Nothing usable answers on the bridge port, which is the normal case without a GUI.
    #[error("no GUI is reachable: {0}")]
    Unreachable(String),
    #[error("the GUI rejected the command: {0}")]
    Rejected(String),
    /// The user or another session works in the window, so its content stays untouched.
    #[error(
        "the connected window shows a design from outside this session and was left unchanged; \
         call open_window for a window of this session, or get_state with pull_from_gui=true to \
         adopt the design it shows"
    )]
    NotOwned,
}

/// What a window tells about itself on `/health`.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct HealthInfo {
    /// Identifies the running window. Windows that do not report one have `None`.
    pub window_id: Option<String>,
    /// The `--token` that the window was started with. Windows opened by the user have none.
    pub token: Option<String>,
}

impl BridgeError {
    /// Message of a GUI that answered but refused the command.
    pub fn rejection(&self) -> Option<&str> {
        match self {
            Self::Rejected(message) => Some(message),
            Self::Disabled | Self::Unreachable(_) | Self::NotOwned => None,
        }
    }
}

/// Sends [`BridgeCommand`]s to the GUI. Connection attempts fail within 500 ms when no GUI is
/// running; fast commands time out after 2 s, while commands that evaluate a script allow 15 s.
/// Clones share the port they target.
#[derive(Debug, Clone)]
pub struct BridgeClient {
    fast_agent: ureq::Agent,
    eval_agent: ureq::Agent,
    port: Arc<RwLock<Option<u16>>>,
    disabled: bool,
}

fn build_agent(connect_timeout: Duration, total_timeout: Duration) -> ureq::Agent {
    ureq::Agent::config_builder()
        // The bridge is on this machine, so HTTP_PROXY and friends do not apply to it.
        .proxy(None)
        .timeout_connect(Some(connect_timeout))
        .timeout_global(Some(total_timeout))
        // Errors carry a `BridgeResponse` body as well.
        .http_status_as_error(false)
        // A GUI restart would leave dead connections in a pool.
        .max_idle_connections(0)
        .build()
        .into()
}

/// Successful reply from the GUI bridge, including any user annotations currently pinned.
#[derive(Debug, Clone, Default)]
pub struct BridgeReply {
    pub state: Option<BridgeStateSnapshot>,
    pub annotations: Vec<Annotation>,
}

fn command_timeout(command: &BridgeCommand) -> Duration {
    match command {
        BridgeCommand::SetScript { .. }
        | BridgeCommand::UpdateParams { .. }
        | BridgeCommand::SetStressResult { .. } => EVAL_TIMEOUT,
        BridgeCommand::Ping
        | BridgeCommand::GetState
        | BridgeCommand::SetSimResult { .. }
        | BridgeCommand::SetView(_)
        | BridgeCommand::ClearAnnotations
        | BridgeCommand::CloseWindow => FAST_TIMEOUT,
    }
}

impl BridgeClient {
    /// Client for the GUI on `port`, or one that never connects for `None`.
    pub fn new(port: Option<u16>) -> Self {
        Self::with_timeouts(port, CONNECT_TIMEOUT, FAST_TIMEOUT, EVAL_TIMEOUT)
    }

    fn with_timeouts(
        port: Option<u16>,
        connect_timeout: Duration,
        fast_timeout: Duration,
        eval_timeout: Duration,
    ) -> Self {
        Self {
            fast_agent: build_agent(connect_timeout, fast_timeout),
            eval_agent: build_agent(connect_timeout, eval_timeout),
            port: Arc::new(RwLock::new(port)),
            disabled: port.is_none(),
        }
    }

    /// Localhost port of the window that commands go to.
    pub fn port(&self) -> Option<u16> {
        *self.port.read().unwrap_or_else(PoisonError::into_inner)
    }

    /// Directs this client and its clones to the window on `port`.
    pub fn set_port(&self, port: Option<u16>) {
        *self.port.write().unwrap_or_else(PoisonError::into_inner) = port;
    }

    /// Whether the client was created without a port, which keeps the server headless.
    pub fn is_disabled(&self) -> bool {
        self.disabled
    }

    /// Identity of the window whose bridge answers on `port`, if there is one.
    pub async fn check_health_info(&self, port: u16) -> Option<HealthInfo> {
        let agent = self.fast_agent.clone();
        let url = format!("http://{}:{port}/health", Ipv4Addr::LOCALHOST);
        tokio::task::spawn_blocking(move || {
            let mut response = agent.get(&url).call().ok()?;
            if response.status() != 200 {
                return None;
            }
            let body: Map<String, Value> = response.body_mut().read_json().ok()?;
            let text = |key: &str| body.get(key).and_then(Value::as_str).map(str::to_owned);
            Some(HealthInfo {
                window_id: text("window_id"),
                token: text("token"),
            })
        })
        .await
        .ok()?
    }

    fn agent_for(&self, command: &BridgeCommand) -> &ureq::Agent {
        if command_timeout(command) == EVAL_TIMEOUT {
            &self.eval_agent
        } else {
            &self.fast_agent
        }
    }

    /// Runs `command` in the GUI and returns the state it answered with, if any.
    pub async fn send(
        &self,
        command: BridgeCommand,
    ) -> Result<Option<BridgeStateSnapshot>, BridgeError> {
        self.send_full(command).await.map(|reply| reply.state)
    }

    /// Runs `command` in the GUI and returns both any snapshot state and active GUI annotations.
    pub async fn send_full(&self, command: BridgeCommand) -> Result<BridgeReply, BridgeError> {
        let port = self.port().ok_or(BridgeError::Disabled)?;
        self.send_to_port(port, command).await
    }

    /// Runs `command` in the GUI on `port`, whichever window this client targets.
    pub async fn send_to_port(
        &self,
        port: u16,
        command: BridgeCommand,
    ) -> Result<BridgeReply, BridgeError> {
        let url = format!("http://{}:{port}/command", Ipv4Addr::LOCALHOST);
        let agent = self.agent_for(&command).clone();
        let response =
            tokio::task::spawn_blocking(move || -> Result<BridgeResponse, ureq::Error> {
                agent.post(&url).send_json(&command)?.body_mut().read_json()
            })
            .await;
        let result = match response {
            Ok(Ok(BridgeResponse::Ok {
                state, annotations, ..
            })) => {
                let annotations = if annotations.is_empty() {
                    state
                        .as_ref()
                        .map(|s| s.annotations.clone())
                        .unwrap_or_default()
                } else {
                    annotations
                };
                Ok(BridgeReply { state, annotations })
            }
            Ok(Ok(BridgeResponse::Error { message })) => Err(BridgeError::Rejected(message)),
            Ok(Err(error)) => Err(BridgeError::Unreachable(error.to_string())),
            Err(error) => Err(BridgeError::Unreachable(error.to_string())),
        };
        if let Err(error) = &result {
            tracing::debug!("{error}");
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use anvil_core::{ContactMode, ParamOverrides, SimResult};
    use std::io::Write;
    use std::net::TcpListener;
    use std::time::Instant;

    async fn ping(port: Option<u16>) -> Result<Option<BridgeStateSnapshot>, BridgeError> {
        BridgeClient::new(port).send(BridgeCommand::Ping).await
    }

    #[test]
    fn command_timeouts_give_eval_commands_more_time() {
        assert_eq!(CONNECT_TIMEOUT, Duration::from_millis(500));
        assert_eq!(
            command_timeout(&BridgeCommand::Ping),
            Duration::from_secs(2)
        );
        assert_eq!(
            command_timeout(&BridgeCommand::GetState),
            Duration::from_secs(2)
        );
        assert_eq!(
            command_timeout(&BridgeCommand::ClearAnnotations),
            Duration::from_secs(2)
        );
        assert_eq!(
            command_timeout(&BridgeCommand::SetSimResult {
                result: SimResult {
                    test_name: "t".into(),
                    duration_s: 0.1,
                    contact_mode: ContactMode::Hybrid,
                    status: anvil_core::SimStatus::Passed,
                    diverged: false,
                    summary: String::new(),
                    part_summaries: Vec::new(),
                    force_sweep: Vec::new(),
                    interference_events: Vec::new(),
                    min_observed_clearance_mm: None,
                    pair_clearances: Vec::new(),
                    clearance_snapshots: 0,
                    resolved: anvil_core::SimResolvedInfo::default(),
                    warnings: Vec::new(),
                    failures: Vec::new(),
                    keyframes: Vec::new(),
                },
                expected_design_hash: None,
            }),
            Duration::from_secs(2)
        );
        assert_eq!(
            command_timeout(&BridgeCommand::SetScript {
                script: String::new(),
                params: ParamOverrides::new(),
            }),
            Duration::from_secs(15)
        );
        assert_eq!(
            command_timeout(&BridgeCommand::UpdateParams {
                params: ParamOverrides::new(),
                expected_script_hash: None,
            }),
            Duration::from_secs(15)
        );
    }

    #[tokio::test]
    async fn eval_commands_wait_longer_than_fast_commands() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        std::thread::spawn(move || {
            for _ in 0..3 {
                let Ok((mut stream, _)) = listener.accept() else {
                    break;
                };
                std::thread::spawn(move || {
                    let _ = std::io::Read::read(&mut stream, &mut [0; 4096]);
                    std::thread::sleep(Duration::from_millis(300));
                    let body = r#"{"status":"ok"}"#;
                    let response = format!(
                        "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
                        body.len(),
                        body
                    );
                    let _ = stream.write_all(response.as_bytes());
                });
            }
        });

        let client = BridgeClient::with_timeouts(
            Some(port),
            CONNECT_TIMEOUT,
            Duration::from_millis(100),
            Duration::from_millis(1500),
        );
        assert!(matches!(
            client.send(BridgeCommand::Ping).await,
            Err(BridgeError::Unreachable(_))
        ));
        assert!(
            client
                .send(BridgeCommand::SetScript {
                    script: String::new(),
                    params: ParamOverrides::new(),
                })
                .await
                .is_ok()
        );
        assert!(
            client
                .send(BridgeCommand::UpdateParams {
                    params: ParamOverrides::new(),
                    expected_script_hash: None,
                })
                .await
                .is_ok()
        );
    }

    #[tokio::test]
    async fn health_info_tolerates_missing_fields() {
        let named = HealthInfo {
            window_id: Some("w1".into()),
            token: Some("t1".into()),
        };
        for (status, body, expected) in [
            (200, r#"{"status":"ok"}"#, Some(HealthInfo::default())),
            (
                200,
                r#"{"status":"ok","window_id":"w1","token":null}"#,
                Some(HealthInfo {
                    token: None,
                    ..named.clone()
                }),
            ),
            (
                200,
                r#"{"status":"ok","window_id":"w1","token":"t1"}"#,
                Some(named.clone()),
            ),
            (200, "<html></html>", None),
            (503, r#"{"status":"ok"}"#, None),
        ] {
            let http = tiny_http::Server::http("127.0.0.1:0").unwrap();
            let port = http.server_addr().to_ip().unwrap().port();
            let answer = std::thread::spawn(move || {
                let request = http.recv().unwrap();
                assert_eq!(request.url(), "/health");
                let response = tiny_http::Response::from_string(body).with_status_code(status);
                request.respond(response).unwrap();
            });
            let health = BridgeClient::new(None).check_health_info(port).await;
            assert_eq!(health, expected, "{status} {body}");
            answer.join().unwrap();
        }
    }

    #[tokio::test]
    async fn disabled_bridge_never_connects() {
        assert!(matches!(ping(None).await, Err(BridgeError::Disabled)));
    }

    #[tokio::test]
    async fn clones_follow_a_port_change() {
        let client = BridgeClient::new(Some(1));
        let clone = client.clone();
        client.set_port(Some(2));
        assert_eq!(clone.port(), Some(2));
        client.set_port(None);
        assert_eq!(clone.port(), None);
        assert!(!clone.is_disabled());
        assert!(BridgeClient::new(None).is_disabled());
    }

    #[tokio::test]
    async fn closed_port_fails_fast() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        drop(listener);
        let start = Instant::now();
        let result = ping(Some(port)).await;
        assert!(matches!(result, Err(BridgeError::Unreachable(_))));
        assert_eq!(BridgeClient::new(None).check_health_info(port).await, None);
        assert!(start.elapsed() < Duration::from_secs(1));
    }

    #[tokio::test]
    async fn silent_server_times_out() {
        // The listener's backlog accepts the connection, but nothing ever answers.
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let start = Instant::now();
        let result = ping(Some(port)).await;
        assert!(matches!(result, Err(BridgeError::Unreachable(_))));
        assert!(start.elapsed() < Duration::from_secs(4));
    }

    #[tokio::test]
    async fn foreign_server_counts_as_unreachable() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        std::thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let _ = std::io::Read::read(&mut stream, &mut [0; 4096]);
            let _ = stream.write_all(
                b"HTTP/1.1 404 Not Found\r\nContent-Length: 9\r\nConnection: close\r\n\r\nnot found",
            );
        });
        let result = ping(Some(port)).await;
        assert!(matches!(result, Err(BridgeError::Unreachable(_))));
    }
}
