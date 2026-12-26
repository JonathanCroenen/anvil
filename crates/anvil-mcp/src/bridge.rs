//! Client of the localhost HTTP bridge that a running `anvil` GUI window serves.

use anvil_core::ipc::BridgeStateSnapshot;
use anvil_core::{BridgeCommand, BridgeResponse};
use std::net::Ipv4Addr;
use std::time::Duration;

const CONNECT_TIMEOUT: Duration = Duration::from_millis(500);
const TOTAL_TIMEOUT: Duration = Duration::from_millis(1500);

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
}

impl BridgeError {
    /// Message of a GUI that answered but refused the command.
    pub fn rejection(&self) -> Option<&str> {
        match self {
            Self::Rejected(message) => Some(message),
            Self::Disabled | Self::Unreachable(_) => None,
        }
    }
}

/// Sends [`BridgeCommand`]s to the GUI. Every call finishes within about 1.5 s, also when no GUI
/// is running.
#[derive(Debug, Clone)]
pub struct BridgeClient {
    agent: ureq::Agent,
    url: Option<String>,
}

impl BridgeClient {
    /// Client for the GUI on `port`, or one that never connects for `None`.
    pub fn new(port: Option<u16>) -> Self {
        let config = ureq::Agent::config_builder()
            // The bridge is on this machine, so HTTP_PROXY and friends do not apply to it.
            .proxy(None)
            .timeout_connect(Some(CONNECT_TIMEOUT))
            .timeout_global(Some(TOTAL_TIMEOUT))
            // Errors carry a `BridgeResponse` body as well.
            .http_status_as_error(false)
            // A GUI restart would leave dead connections in a pool.
            .max_idle_connections(0)
            .build();
        Self {
            agent: config.into(),
            url: port.map(|port| format!("http://{}:{port}/command", Ipv4Addr::LOCALHOST)),
        }
    }

    /// Runs `command` in the GUI and returns the state it answered with, if any.
    pub async fn send(
        &self,
        command: BridgeCommand,
    ) -> Result<Option<BridgeStateSnapshot>, BridgeError> {
        let Some(url) = self.url.clone() else {
            return Err(BridgeError::Disabled);
        };
        let agent = self.agent.clone();
        let response =
            tokio::task::spawn_blocking(move || -> Result<BridgeResponse, ureq::Error> {
                agent.post(&url).send_json(&command)?.body_mut().read_json()
            })
            .await;
        let result = match response {
            Ok(Ok(BridgeResponse::Ok { state, .. })) => Ok(state),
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
    use std::io::Write;
    use std::net::TcpListener;
    use std::time::Instant;

    async fn ping(port: Option<u16>) -> Result<Option<BridgeStateSnapshot>, BridgeError> {
        BridgeClient::new(port).send(BridgeCommand::Ping).await
    }

    #[tokio::test]
    async fn disabled_bridge_never_connects() {
        assert!(matches!(ping(None).await, Err(BridgeError::Disabled)));
    }

    #[tokio::test]
    async fn closed_port_fails_fast() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        drop(listener);
        let start = Instant::now();
        let result = ping(Some(port)).await;
        assert!(matches!(result, Err(BridgeError::Unreachable(_))));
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
