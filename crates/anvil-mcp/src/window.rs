//! Starts `anvil` GUI windows for the MCP server.

use crate::bridge::BridgeClient;
use anyhow::{Context, Result, bail};
use std::net::{Ipv4Addr, TcpListener};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant, SystemTime};

const READY_TIMEOUT: Duration = Duration::from_secs(5);
const POLL_INTERVAL: Duration = Duration::from_millis(50);
/// How many ports are tried when other processes keep taking the chosen one.
const LAUNCH_ATTEMPTS: usize = 3;
/// What Linux appends to the path of a running executable whose file was replaced or removed.
const DELETED_SUFFIX: &str = " (deleted)";

/// Starts a window whose bridge listens on the given localhost port and reports the given token on
/// `/health`. The returned process, if any, is watched for an early exit until the bridge answers.
pub(crate) type WindowLauncher = Arc<dyn Fn(u16, &str) -> Result<Option<Child>> + Send + Sync>;

/// A window that was started by [`launch_window`].
#[derive(Debug)]
pub(crate) struct LaunchedWindow {
    pub port: u16,
    pub window_id: Option<String>,
}

/// Runs this executable as a GUI. The window is independent of the MCP server: it does not share
/// the stdio pipes that carry the protocol, and stays open when the server exits.
pub(crate) fn launch_this_executable(port: u16, token: &str) -> Result<Option<Child>> {
    let executable = std::env::current_exe().map_or_else(|_| fallback(), |p| on_disk(&p));
    let mut command = window_command(&executable, port, token);
    let child = command
        .spawn()
        .with_context(|| format!("could not start {}", executable.display()))?;
    Ok(Some(child))
}

fn window_command(executable: &Path, port: u16, token: &str) -> Command {
    let mut command = Command::new(executable);
    command
        .args(["open", "--port", &port.to_string(), "--waiting"])
        .args(["--token", token])
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    // Signals sent to the process group of the MCP server do not reach the window.
    #[cfg(unix)]
    std::os::unix::process::CommandExt::process_group(&mut command, 0);
    command
}

/// The `anvil` found through `PATH`.
fn fallback() -> PathBuf {
    PathBuf::from("anvil")
}

/// The file to run for the executable path `current`. A rebuild while the server runs leaves
/// `current` marked as deleted, with the new build at the original path.
fn on_disk(current: &Path) -> PathBuf {
    if current.is_file() {
        return current.to_owned();
    }
    current
        .to_str()
        .and_then(|path| path.strip_suffix(DELETED_SUFFIX))
        .map(PathBuf::from)
        .filter(|path| path.is_file())
        .unwrap_or_else(fallback)
}

/// Token that no other launch on this machine uses.
fn new_token() -> String {
    static LAUNCHES: AtomicU64 = AtomicU64::new(0);
    let nanos = SystemTime::now()
        .duration_since(SystemTime::UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    let launch = LAUNCHES.fetch_add(1, Ordering::Relaxed);
    format!("{}-{launch}-{nanos}", std::process::id())
}

/// `preferred` if nothing listens on it, otherwise another free localhost port.
pub(crate) fn free_port(preferred: u16) -> Result<u16> {
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, preferred))
        .or_else(|_| TcpListener::bind((Ipv4Addr::LOCALHOST, 0)))
        .context("could not find a free localhost port")?;
    Ok(listener.local_addr()?.port())
}

/// How a launch ended that did not fail.
enum Launch {
    Ready {
        window_id: Option<String>,
    },
    /// Another process got hold of the port first.
    PortTaken,
}

/// Launches a window, on `preferred_port` if that is free, and waits until its bridge answers.
/// Another port is used if a different process takes the chosen one first. A window that does not
/// get as far as answering is closed again.
pub(crate) async fn launch_window(
    launcher: &WindowLauncher,
    bridge: &BridgeClient,
    preferred_port: u16,
) -> Result<LaunchedWindow> {
    for attempt in 0..LAUNCH_ATTEMPTS {
        let port = free_port(if attempt == 0 { preferred_port } else { 0 })?;
        let token = new_token();
        let mut child = launcher(port, &token).context("could not open an Anvil window")?;
        let launch = wait_until_ready(&mut child, bridge, port, &token).await;
        if let Some(mut child) = child {
            if !matches!(launch, Ok(Launch::Ready { .. })) {
                let _ = child.kill();
            }
            // Reaps the process once the window closes.
            std::thread::spawn(move || child.wait());
        }
        match launch? {
            Launch::Ready { window_id } => return Ok(LaunchedWindow { port, window_id }),
            Launch::PortTaken => tracing::debug!("another process took port {port}"),
        }
    }
    bail!(
        "could not open an Anvil window: other processes took the port in {LAUNCH_ATTEMPTS} attempts"
    )
}

async fn wait_until_ready(
    child: &mut Option<Child>,
    bridge: &BridgeClient,
    port: u16,
    token: &str,
) -> Result<Launch> {
    let deadline = Instant::now() + READY_TIMEOUT;
    loop {
        if let Some(health) = bridge.check_health_info(port).await {
            return Ok(if health.token.as_deref() == Some(token) {
                Launch::Ready {
                    window_id: health.window_id,
                }
            } else {
                Launch::PortTaken
            });
        }
        if let Some(child) = child
            && let Some(status) = child.try_wait()?
        {
            // The port of a window that is gone is free unless someone else has it.
            if TcpListener::bind((Ipv4Addr::LOCALHOST, port)).is_err() {
                return Ok(Launch::PortTaken);
            }
            bail!("the Anvil window exited while starting ({status}); is a display available?");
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
    use std::sync::Mutex;

    #[tokio::test]
    async fn early_exit_of_the_window_is_reported() {
        let launcher: WindowLauncher =
            Arc::new(|_, _| Ok(Some(Command::new("sh").args(["-c", "exit 3"]).spawn()?)));
        let port = free_port(0).unwrap();
        let start = Instant::now();
        let error = launch_window(&launcher, &BridgeClient::new(None), port)
            .await
            .unwrap_err();
        assert!(format!("{error:#}").contains("exit status: 3"), "{error:#}");
        assert!(start.elapsed() < READY_TIMEOUT);
    }

    /// Answers `/health` on `port` with `token` for as long as the process runs.
    fn serve_health(port: u16, token: &str) {
        let http = tiny_http::Server::http(("127.0.0.1", port)).unwrap();
        let body = format!(r#"{{"status":"ok","window_id":"w-{port}","token":"{token}"}}"#);
        std::thread::spawn(move || {
            for request in http.incoming_requests() {
                let _ = request.respond(tiny_http::Response::from_string(body.clone()));
            }
        });
    }

    fn is_running(pid: u32) -> bool {
        let mut probe = Command::new("kill");
        probe.args(["-0", &pid.to_string()]).stderr(Stdio::null());
        probe.status().unwrap().success()
    }

    #[tokio::test]
    async fn window_that_lost_its_port_is_closed_and_launched_on_another() {
        let launches = Arc::new(Mutex::new(Vec::new()));
        let seen = launches.clone();
        let launcher: WindowLauncher = Arc::new(move |port, token| {
            let mut seen = seen.lock().unwrap();
            serve_health(
                port,
                if seen.is_empty() {
                    "someone-else"
                } else {
                    token
                },
            );
            let child = Command::new("sleep").arg("30").spawn()?;
            seen.push((port, token.to_owned(), child.id()));
            Ok(Some(child))
        });
        let preferred = free_port(0).unwrap();
        let window = launch_window(&launcher, &BridgeClient::new(None), preferred)
            .await
            .unwrap();
        let launches = launches.lock().unwrap().clone();
        let [(lost_port, lost_token, lost_pid), (port, token, pid)] = &launches[..] else {
            panic!("{launches:?}");
        };
        assert_eq!(*lost_port, preferred);
        assert_ne!(lost_port, port);
        assert_ne!(lost_token, token);
        assert_eq!(window.port, *port);
        assert_eq!(window.window_id, Some(format!("w-{port}")));
        let deadline = Instant::now() + Duration::from_secs(5);
        while is_running(*lost_pid) {
            assert!(Instant::now() < deadline, "the first process still runs");
            std::thread::sleep(Duration::from_millis(20));
        }
        assert!(is_running(*pid));
        let _ = Command::new("kill").arg(pid.to_string()).status();
    }

    #[tokio::test]
    async fn launch_gives_up_when_every_port_is_taken() {
        let ports = Arc::new(Mutex::new(Vec::new()));
        let seen = ports.clone();
        let launcher: WindowLauncher = Arc::new(move |port, _| {
            seen.lock().unwrap().push(port);
            serve_health(port, "someone-else");
            Ok(None)
        });
        let preferred = free_port(0).unwrap();
        let error = launch_window(&launcher, &BridgeClient::new(None), preferred)
            .await
            .unwrap_err();
        assert!(format!("{error:#}").contains("3 attempts"), "{error:#}");
        assert_eq!(ports.lock().unwrap().len(), LAUNCH_ATTEMPTS);
    }

    #[test]
    fn window_command_passes_the_port_and_token() {
        let command = window_command(Path::new("anvil"), 1234, "t1");
        let args: Vec<_> = command.get_args().collect();
        assert_eq!(
            args,
            ["open", "--port", "1234", "--waiting", "--token", "t1"]
        );
        assert_ne!(new_token(), new_token());
    }

    #[test]
    fn executable_replaced_by_a_rebuild_is_found_again() {
        let dir = std::env::temp_dir().join(format!("anvil-exe-{}", new_token()));
        std::fs::create_dir(&dir).unwrap();
        let built = dir.join("anvil");
        let deleted = dir.join("anvil (deleted)");
        assert_eq!(on_disk(&deleted), Path::new("anvil"));
        assert_eq!(on_disk(&built), Path::new("anvil"));
        std::fs::write(&built, "").unwrap();
        assert_eq!(on_disk(&deleted), built);
        assert_eq!(on_disk(&built), built);
        // A file that really has this name is not mistaken for a deleted one.
        std::fs::write(&deleted, "").unwrap();
        assert_eq!(on_disk(&deleted), deleted);
        std::fs::remove_dir_all(&dir).unwrap();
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
