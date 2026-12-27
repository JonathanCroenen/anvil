//! Starts `anvil` GUI windows for the MCP server.

use crate::bridge::BridgeClient;
use anyhow::{Context, Result, bail};
use std::net::{Ipv4Addr, TcpListener};
use std::process::{Child, Command, Stdio};
use std::sync::Arc;
use std::time::{Duration, Instant};

const READY_TIMEOUT: Duration = Duration::from_secs(5);
const POLL_INTERVAL: Duration = Duration::from_millis(50);

/// Starts a window whose bridge listens on the given localhost port. The returned process, if any,
/// is watched for an early exit until the bridge answers.
pub(crate) type WindowLauncher = Arc<dyn Fn(u16) -> Result<Option<Child>> + Send + Sync>;

/// Runs this executable as a GUI. The window is independent of the MCP server: it does not share
/// the stdio pipes that carry the protocol, and stays open when the server exits.
pub(crate) fn launch_this_executable(port: u16) -> Result<Option<Child>> {
    let executable = std::env::current_exe().context("could not find the anvil executable")?;
    let mut command = Command::new(&executable);
    command
        .args(["open", "--port", &port.to_string(), "--waiting"])
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    // Signals sent to the process group of the MCP server do not reach the window.
    #[cfg(unix)]
    std::os::unix::process::CommandExt::process_group(&mut command, 0);
    let child = command
        .spawn()
        .with_context(|| format!("could not start {}", executable.display()))?;
    Ok(Some(child))
}

/// `preferred` if nothing listens on it, otherwise another free localhost port.
pub(crate) fn free_port(preferred: u16) -> Result<u16> {
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, preferred))
        .or_else(|_| TcpListener::bind((Ipv4Addr::LOCALHOST, 0)))
        .context("could not find a free localhost port")?;
    Ok(listener.local_addr()?.port())
}

/// Launches a window and waits until its bridge answers on `port`. A window that does not get
/// that far is closed again.
pub(crate) async fn open(
    launcher: &WindowLauncher,
    bridge: &BridgeClient,
    port: u16,
) -> Result<()> {
    let mut child = launcher(port).context("could not open an Anvil window")?;
    let ready = wait_until_ready(&mut child, bridge, port).await;
    if let Some(mut child) = child {
        if ready.is_err() {
            let _ = child.kill();
        }
        // Reaps the process once the window closes.
        std::thread::spawn(move || child.wait());
    }
    ready
}

async fn wait_until_ready(
    child: &mut Option<Child>,
    bridge: &BridgeClient,
    port: u16,
) -> Result<()> {
    let deadline = Instant::now() + READY_TIMEOUT;
    loop {
        if let Some(child) = child
            && let Some(status) = child.try_wait()?
        {
            bail!("the Anvil window exited while starting ({status}); is a display available?");
        }
        if bridge.check_health(port).await {
            return Ok(());
        }
        if Instant::now() >= deadline {
            bail!(
                "the Anvil window did not answer on port {port} within {} s",
                READY_TIMEOUT.as_secs()
            );
        }
        tokio::time::sleep(POLL_INTERVAL).await;
    }
}

#[cfg(all(test, unix))]
mod tests {
    use super::*;

    #[tokio::test]
    async fn early_exit_of_the_window_is_reported() {
        let launcher: WindowLauncher =
            Arc::new(|_| Ok(Some(Command::new("sh").args(["-c", "exit 3"]).spawn()?)));
        let port = free_port(0).unwrap();
        let start = Instant::now();
        let error = open(&launcher, &BridgeClient::new(None), port)
            .await
            .unwrap_err();
        assert!(format!("{error:#}").contains("exit status: 3"), "{error:#}");
        assert!(start.elapsed() < READY_TIMEOUT);
    }

    #[test]
    fn busy_preferred_port_is_avoided() {
        let taken = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        let port = taken.local_addr().unwrap().port();
        assert_ne!(free_port(port).unwrap(), port);
        drop(taken);
        assert_eq!(free_port(port).unwrap(), port);
    }
}
