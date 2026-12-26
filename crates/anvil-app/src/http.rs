//! Minimal HTTP/1.1 server for small JSON requests on the loopback interface.
//!
//! Every connection carries one request and closes after the response. Reading a request is bounded
//! in size and time, so a client that stalls only occupies one of a limited number of connection
//! threads, and only until its deadline.

use std::io::{self, BufRead, BufReader, ErrorKind, Read, Write};
use std::net::{Ipv4Addr, Shutdown, SocketAddr, TcpListener, TcpStream};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

pub const MAX_BODY_BYTES: u64 = 2 * 1024 * 1024;
const MAX_HEAD_BYTES: u64 = 16 * 1024;
/// How long a closing connection waits for the client to stop sending.
const LINGER: Duration = Duration::from_millis(500);
const ACCEPT_RETRY_DELAY: Duration = Duration::from_millis(50);

#[derive(Debug, Clone, Copy)]
pub struct Limits {
    /// Time a client has to deliver its complete request.
    pub request_timeout: Duration,
    /// Connections served at the same time. Others are answered with 503.
    pub max_connections: usize,
}

impl Default for Limits {
    fn default() -> Self {
        Self {
            request_timeout: Duration::from_secs(5),
            max_connections: 16,
        }
    }
}

/// A JSON response.
#[derive(Debug)]
pub struct Response {
    status: u16,
    body: String,
}

impl Response {
    pub fn json(status: u16, body: impl Into<String>) -> Self {
        Self {
            status,
            body: body.into(),
        }
    }

    /// An error in the format of [`anvil_core::BridgeResponse::Error`].
    pub fn error(status: u16, message: impl Into<String>) -> Self {
        let message: String = message.into();
        let body = serde_json::json!({ "status": "error", "message": message });
        Self::json(status, body.to_string())
    }

    fn write_to(&self, mut stream: &TcpStream) -> io::Result<()> {
        let head = format!(
            "HTTP/1.1 {} {}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
            self.status,
            reason(self.status),
            self.body.len()
        );
        stream.write_all(&[head.as_bytes(), self.body.as_bytes()].concat())
    }
}

fn reason(status: u16) -> &'static str {
    match status {
        200 => "OK",
        400 => "Bad Request",
        403 => "Forbidden",
        404 => "Not Found",
        408 => "Request Timeout",
        413 => "Payload Too Large",
        415 => "Unsupported Media Type",
        431 => "Request Header Fields Too Large",
        500 => "Internal Server Error",
        503 => "Service Unavailable",
        _ => "",
    }
}

/// A request whose body is still unread.
pub struct Request<'a> {
    head: Head,
    reader: &'a mut dyn BufRead,
    stream: &'a TcpStream,
}

#[derive(Debug)]
struct Head {
    method: String,
    /// Path without the query.
    path: String,
    headers: Vec<(String, String)>,
}

impl Request<'_> {
    pub fn method(&self) -> &str {
        &self.head.method
    }

    pub fn path(&self) -> &str {
        &self.head.path
    }

    /// Values of every header called `name`.
    pub fn headers<'s>(&'s self, name: &'s str) -> impl Iterator<Item = &'s str> {
        self.head
            .headers
            .iter()
            .filter(move |(key, _)| key.eq_ignore_ascii_case(name))
            .map(|(_, value)| value.as_str())
    }

    /// Reads the whole body, which must announce a length of at most [`MAX_BODY_BYTES`].
    pub fn read_body(&mut self) -> Result<Vec<u8>, Response> {
        let length = self.content_length()?;
        let client_waits = self
            .headers("Expect")
            .any(|v| v.eq_ignore_ascii_case("100-continue"));
        if client_waits {
            let mut stream = self.stream;
            stream
                .write_all(b"HTTP/1.1 100 Continue\r\n\r\n")
                .map_err(|err| read_failure(&err))?;
        }
        let mut body = Vec::new();
        (&mut *self.reader)
            .take(length)
            .read_to_end(&mut body)
            .map_err(|err| read_failure(&err))?;
        if body.len() as u64 != length {
            return Err(Response::error(400, "the request body is incomplete"));
        }
        Ok(body)
    }

    fn content_length(&self) -> Result<u64, Response> {
        let too_large = || {
            Response::error(
                413,
                format!("a Content-Length of at most {MAX_BODY_BYTES} bytes is required"),
            )
        };
        let mut lengths = self.headers("Content-Length");
        let length = lengths.next().ok_or_else(too_large)?;
        if self.headers("Transfer-Encoding").next().is_some() {
            return Err(too_large());
        }
        if lengths.any(|other| other != length)
            || length.is_empty()
            || !length.bytes().all(|b| b.is_ascii_digit())
        {
            return Err(Response::error(400, "invalid Content-Length"));
        }
        // Digits that do not fit the integer are a length beyond the limit too.
        length
            .parse()
            .ok()
            .filter(|&length| length <= MAX_BODY_BYTES)
            .ok_or_else(too_large)
    }
}

/// Reads from a socket until a fixed instant, however slowly the data trickles in.
struct DeadlineReader<'a> {
    stream: &'a TcpStream,
    deadline: Instant,
}

impl Read for DeadlineReader<'_> {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let left = self.deadline.saturating_duration_since(Instant::now());
        if left.is_zero() {
            return Err(ErrorKind::TimedOut.into());
        }
        self.stream.set_read_timeout(Some(left))?;
        self.stream.read(buf)
    }
}

/// Listens on `127.0.0.1` until dropped.
pub struct HttpServer {
    addr: SocketAddr,
    shutdown: Arc<AtomicBool>,
    acceptor: Option<JoinHandle<()>>,
}

impl HttpServer {
    /// Starts a server on `port`, or on a free port for `0`. `handler` runs on a thread of its own
    /// for every request.
    pub fn start<H>(port: u16, limits: Limits, handler: H) -> io::Result<Self>
    where
        H: Fn(&mut Request<'_>) -> Response + Send + Sync + 'static,
    {
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, port))?;
        let addr = listener.local_addr()?;
        let shutdown = Arc::new(AtomicBool::new(false));
        let stop = Arc::clone(&shutdown);
        let acceptor = thread::Builder::new()
            .name(format!("anvil-http-{}", addr.port()))
            .spawn(move || accept_loop(&listener, &stop, limits, &Arc::new(handler)))?;
        Ok(Self {
            addr,
            shutdown,
            acceptor: Some(acceptor),
        })
    }

    pub fn port(&self) -> u16 {
        self.addr.port()
    }
}

impl Drop for HttpServer {
    /// Stops listening. Connections that are still open finish on their own threads.
    fn drop(&mut self) {
        self.shutdown.store(true, Ordering::Release);
        // Any connection wakes the acceptor, which then sees the flag.
        let _ = TcpStream::connect_timeout(&self.addr, Duration::from_secs(1));
        if let Some(acceptor) = self.acceptor.take() {
            let _ = acceptor.join();
        }
    }
}

fn accept_loop<H>(listener: &TcpListener, shutdown: &AtomicBool, limits: Limits, handler: &Arc<H>)
where
    H: Fn(&mut Request<'_>) -> Response + Send + Sync + 'static,
{
    // Every open connection holds a clone, so the reference count tells how many there are.
    let connections = Arc::new(());
    loop {
        let accepted = listener.accept();
        if shutdown.load(Ordering::Acquire) {
            return;
        }
        let stream = match accepted {
            Ok((stream, _)) => stream,
            Err(err) => {
                tracing::warn!("failed to accept a connection: {err}");
                thread::sleep(ACCEPT_RETRY_DELAY);
                continue;
            }
        };
        if Arc::strong_count(&connections) > limits.max_connections {
            let _ = Response::error(503, "too many open connections").write_to(&stream);
            continue;
        }
        let connection = Arc::clone(&connections);
        let handler = Arc::clone(handler);
        let spawned = thread::Builder::new()
            .name("anvil-http-connection".into())
            .spawn(move || {
                let _connection = connection;
                serve_connection(&stream, limits.request_timeout, &*handler);
            });
        if let Err(err) = spawned {
            tracing::warn!("failed to spawn a connection thread: {err}");
        }
    }
}

fn serve_connection(
    stream: &TcpStream,
    timeout: Duration,
    handler: &dyn Fn(&mut Request<'_>) -> Response,
) {
    let _ = stream.set_write_timeout(Some(timeout));
    let mut reader = BufReader::new(DeadlineReader {
        stream,
        deadline: Instant::now() + timeout,
    });
    let response = match read_head(&mut reader) {
        Ok(Some(head)) => handler(&mut Request {
            head,
            reader: &mut reader,
            stream,
        }),
        Ok(None) => return,
        Err(response) => response,
    };
    if response.write_to(stream).is_err() || stream.shutdown(Shutdown::Write).is_err() {
        return;
    }
    // Closing a socket with unread input resets the connection, which can take the response along.
    let rest = DeadlineReader {
        stream,
        deadline: Instant::now() + LINGER,
    };
    let _ = io::copy(&mut rest.take(MAX_BODY_BYTES), &mut io::sink());
}

/// Reads the request line and headers. `None` when the client closed without sending anything.
fn read_head(reader: &mut impl BufRead) -> Result<Option<Head>, Response> {
    let mut reader = reader.take(MAX_HEAD_BYTES);
    let mut lines: Vec<String> = Vec::new();
    loop {
        let mut line = Vec::new();
        reader
            .read_until(b'\n', &mut line)
            .map_err(|err| read_failure(&err))?;
        if line.last() != Some(&b'\n') {
            return if reader.limit() == 0 {
                Err(Response::error(431, "the request headers are too large"))
            } else if lines.is_empty() && line.is_empty() {
                Ok(None)
            } else {
                Err(Response::error(400, "the request headers are incomplete"))
            };
        }
        line.pop();
        if line.last() == Some(&b'\r') {
            line.pop();
        }
        if line.is_empty() {
            break;
        }
        let line = String::from_utf8(line)
            .map_err(|_| Response::error(400, "the request headers are not valid text"))?;
        lines.push(line);
    }
    parse_head(&lines)
        .map(Some)
        .ok_or_else(|| Response::error(400, "malformed HTTP request"))
}

fn parse_head(lines: &[String]) -> Option<Head> {
    let (request_line, header_lines) = lines.split_first()?;
    let mut words = request_line.split(' ');
    let (method, target, version) = (words.next()?, words.next()?, words.next()?);
    if words.next().is_some() || !version.starts_with("HTTP/1.") {
        return None;
    }
    let headers = header_lines
        .iter()
        .map(|line| {
            let (name, value) = line.split_once(':')?;
            let valid = !name.is_empty() && !name.contains(char::is_whitespace);
            valid.then(|| (name.to_owned(), value.trim().to_owned()))
        })
        .collect::<Option<Vec<_>>>()?;
    Some(Head {
        method: method.to_owned(),
        path: target.split('?').next().unwrap_or_default().to_owned(),
        headers,
    })
}

fn read_failure(err: &io::Error) -> Response {
    match err.kind() {
        // Unix reports an expired socket timeout as `WouldBlock`.
        ErrorKind::TimedOut | ErrorKind::WouldBlock => {
            Response::error(408, "the request took too long to arrive")
        }
        _ => Response::error(400, format!("failed to read the request: {err}")),
    }
}
