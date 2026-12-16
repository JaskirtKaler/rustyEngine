//! Private, one-controller transport between a local MCP relay and the viewer.
//! Only owned JSON crosses the thread boundary. Pairing authenticates the local
//! process. The viewer still decides whether to grant it control.
use super::session::Profile;
use serde::{Serialize, de::DeserializeOwned};
use serde_json::Value;
use std::{
    fs::{self, File, OpenOptions},
    io::{self, ErrorKind, Write},
    path::PathBuf,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::Duration,
};
use tokio::{
    io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt},
    runtime::{Builder, Runtime},
    sync::{Notify, mpsc},
    time::timeout,
};

// Only the wire revision and effective profile are public before approval.
// Older relays and viewers must fail closed instead of exchanging a seed.
const VERSION: &str = "rover-link-3";
const MAX_REQUEST: usize = 64 * 1024;
const MAX_REPLY: usize = 6 * 1024 * 1024;
const HANDSHAKE: Duration = Duration::from_secs(2);
const REPLY_TIMEOUT: Duration = Duration::from_secs(18);
type Reply = Result<Value, Value>;

#[derive(Debug)]
pub enum Event {
    Connected(u64, Profile),
    Disconnected(u64),
    Request(u64, Value),
}

/// A fresh, unguessable credential per viewer launch. A persistent empty lock
/// file arbitrates restarts, so a crash cannot orphan a live endpoint name.
struct Endpoint {
    key: PathBuf,
    _lock: File,
}

fn endpoint(name: &str) -> io::Result<PathBuf> {
    if !(1..=32).contains(&name.len())
        || !name
            .bytes()
            .all(|c| c.is_ascii_alphanumeric() || c == b'-' || c == b'_')
    {
        return Err(io::Error::new(
            ErrorKind::InvalidInput,
            "Use 1–32 ASCII letters, digits, hyphens or underscores for the viewer endpoint.",
        ));
    }
    Ok(local::directory()?.join(format!("rover-{name}.key")))
}

impl Endpoint {
    fn bind(name: &str) -> io::Result<(Self, local::Listener, String)> {
        let key = endpoint(name)?;
        let mut opts = OpenOptions::new();
        opts.read(true).write(true).create(true);
        #[cfg(unix)]
        {
            use std::os::unix::fs::OpenOptionsExt;
            opts.mode(0o600).custom_flags(libc::O_NOFOLLOW);
        }
        let lock = opts.open(key.with_extension("lock"))?;
        lock.try_lock().map_err(|err| match err {
            fs::TryLockError::WouldBlock => {
                io::Error::new(ErrorKind::AddrInUse, "Another viewer owns this endpoint.")
            }
            fs::TryLockError::Error(err) => err,
        })?;
        let endpoint = Self { key, _lock: lock };
        let token = format!("{:032x}", rand::random::<u128>());
        let listener = local::bind(&endpoint.key, &token)?;
        remove_stale(&endpoint.key)?;
        // Publish only after the listener is ready. A client never accepts
        // a partially written or malformed key.
        opts.create_new(true)
            .open(&endpoint.key)?
            .write_all(token.as_bytes())?;
        Ok((endpoint, listener, token))
    }
}

fn remove_stale(path: &std::path::Path) -> io::Result<()> {
    match fs::remove_file(path) {
        Err(e) if e.kind() == ErrorKind::NotFound => Ok(()),
        result => result,
    }
}

impl Drop for Endpoint {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.key);
        #[cfg(unix)]
        let _ = fs::remove_file(self.key.with_extension("sock"));
    }
}

#[cfg(unix)]
mod local {
    use super::*;
    use std::{
        os::unix::fs::{DirBuilderExt, MetadataExt},
        path::Path,
    };
    pub use tokio::net::{UnixListener as Listener, UnixStream as Stream};

    pub fn directory() -> io::Result<PathBuf> {
        // SAFETY: geteuid has no preconditions or pointer arguments.
        let uid = unsafe { libc::geteuid() };
        // Short even on macOS, where a per-process TMPDIR can exceed sun_path.
        let path = PathBuf::from(format!("/tmp/rusty-engine-{uid}"));
        match fs::DirBuilder::new().mode(0o700).create(&path) {
            Err(e) if e.kind() == ErrorKind::AlreadyExists => {}
            other => other?,
        }
        let info = fs::symlink_metadata(&path)?;
        if !info.is_dir() || info.uid() != uid || info.mode() & 0o077 != 0 {
            return Err(io::Error::new(
                ErrorKind::PermissionDenied,
                "Viewer runtime directory must be private and owned by this user.",
            ));
        }
        Ok(path)
    }

    pub fn bind(key: &Path, _: &str) -> io::Result<Listener> {
        let path = key.with_extension("sock");
        remove_stale(&path)?;
        Listener::bind(path)
    }

    pub async fn accept(listener: &mut Listener) -> io::Result<Stream> {
        Ok(listener.accept().await?.0)
    }

    pub async fn connect(key: &Path, _: &str) -> io::Result<Stream> {
        Stream::connect(key.with_extension("sock")).await
    }
}

#[cfg(windows)]
mod local {
    use super::*;
    use std::{path::Path, ptr};
    use tokio::net::windows::named_pipe::{
        ClientOptions, NamedPipeClient, NamedPipeServer, ServerOptions,
    };
    use windows_sys::Win32::{
        Foundation::LocalFree,
        Security::{
            Authorization::{
                ConvertStringSecurityDescriptorToSecurityDescriptorW, SDDL_REVISION_1,
            },
            SECURITY_ATTRIBUTES,
        },
    };
    pub type Stream = NamedPipeClient;
    pub struct Listener {
        server: NamedPipeServer,
        name: String,
    }

    pub fn directory() -> io::Result<PathBuf> {
        let base = std::env::var_os("LOCALAPPDATA")
            .ok_or_else(|| io::Error::other("LOCALAPPDATA is required to pair the viewer."))?;
        let path = PathBuf::from(base).join("RustyEngine").join("run");
        fs::create_dir_all(&path)?;
        Ok(path)
    }

    // The path uses half of a random identifier. The full credential is
    // disclosed only through the user's private application data directory.
    fn pipe_name(token: &str) -> String {
        format!(r"\\.\pipe\rusty-engine-{}", &token[..16])
    }

    fn create(name: &str, first: bool) -> io::Result<NamedPipeServer> {
        let sddl = windows_sys::w!("D:P(A;;GA;;;OW)");
        let mut descriptor = ptr::null_mut();
        // SAFETY: SDDL is static and NUL-terminated. The validated owner-only
        // DACL remains allocated until CreateNamedPipe returns and copies it.
        unsafe {
            if ConvertStringSecurityDescriptorToSecurityDescriptorW(
                sddl,
                SDDL_REVISION_1,
                &mut descriptor,
                ptr::null_mut(),
            ) == 0
            {
                return Err(io::Error::last_os_error());
            }
            let mut attrs = SECURITY_ATTRIBUTES {
                nLength: size_of::<SECURITY_ATTRIBUTES>() as u32,
                lpSecurityDescriptor: descriptor,
                bInheritHandle: 0,
            };
            let result = ServerOptions::new()
                .first_pipe_instance(first)
                .reject_remote_clients(true)
                .create_with_security_attributes_raw(name, ptr::from_mut(&mut attrs).cast());
            LocalFree(descriptor);
            result
        }
    }

    pub fn bind(_: &Path, token: &str) -> io::Result<Listener> {
        let name = pipe_name(token);
        Ok(Listener {
            server: create(&name, true)?,
            name,
        })
    }

    pub async fn accept(listener: &mut Listener) -> io::Result<NamedPipeServer> {
        listener.server.connect().await?;
        Ok(std::mem::replace(
            &mut listener.server,
            create(&listener.name, false)?,
        ))
    }

    pub async fn connect(_: &Path, token: &str) -> io::Result<Stream> {
        ClientOptions::new().open(pipe_name(token))
    }
}

async fn send<W: AsyncWrite + Unpin>(
    to: &mut W,
    packet: &impl Serialize,
    limit: usize,
) -> io::Result<()> {
    let bytes = serde_json::to_vec(packet)?;
    if bytes.len() > limit {
        return Err(io::Error::new(
            ErrorKind::InvalidInput,
            "Oversized viewer message.",
        ));
    }
    to.write_u32(bytes.len() as u32).await?;
    to.write_all(&bytes).await
}

async fn receive<T: DeserializeOwned>(
    from: &mut (impl AsyncRead + Unpin),
    limit: usize,
) -> io::Result<T> {
    let len = from.read_u32().await? as usize;
    if len == 0 || len > limit {
        return Err(io::Error::new(
            ErrorKind::InvalidData,
            "Invalid viewer message size.",
        ));
    }
    let mut bytes = vec![0; len];
    from.read_exact(&mut bytes).await?;
    serde_json::from_slice(&bytes)
        .map_err(|_| io::Error::new(ErrorKind::InvalidData, "Invalid viewer message."))
}

type Outbox = mpsc::Receiver<(u64, Option<Reply>)>;

/// Wait for the current lease's reply or revocation, ignoring stale messages.
async fn next_reply(rx: &mut Outbox, id: u64) -> Option<Reply> {
    while let Some((lease, result)) = rx.recv().await {
        if lease == id {
            return result;
        }
    }
    None
}

async fn paired(
    stream: &mut (impl AsyncRead + AsyncWrite + Unpin),
    id: u64,
    tx: &mpsc::Sender<Event>,
    rx: &mut Outbox,
) -> io::Result<()> {
    loop {
        let input = tokio::select! {
            biased;
            _ = next_reply(rx, id) => return Ok(()),
            value = receive(stream, MAX_REQUEST) => value?,
        };
        if tx.send(Event::Request(id, input)).await.is_err() {
            return Ok(());
        }
        // No pipelining. Readability here means disconnect or protocol error.
        // Either must revoke the lease even mid-drive or during GPU readback.
        let result = tokio::select! {
            biased;
            _ = stream.read_u8() => return Ok(()),
            reply = next_reply(rx, id) => reply,
        };
        let Some(reply) = result else { return Ok(()) };
        timeout(REPLY_TIMEOUT, send(stream, &reply, MAX_REPLY)).await??;
    }
}

async fn serve(
    mut listener: local::Listener,
    token: String,
    sensors_only: Arc<AtomicBool>,
    tx: mpsc::Sender<Event>,
    mut rx: Outbox,
) -> io::Result<()> {
    let mut id = 0;
    loop {
        let mut stream = local::accept(&mut listener).await?;
        let hello = timeout(
            HANDSHAKE,
            receive::<(String, String, Profile)>(&mut stream, 256),
        )
        .await;
        let Ok(Ok((version, key, requested))) = hello else {
            continue;
        };
        if version != VERSION || key != token {
            continue;
        }
        let profile = if sensors_only.load(Ordering::Relaxed) {
            Profile::SensorsOnly
        } else {
            requested
        };
        if send(&mut stream, &(VERSION, profile), 256).await.is_err() {
            continue;
        }
        id += 1;
        if tx.send(Event::Connected(id, profile)).await.is_err() {
            break;
        }
        let accept_result = {
            let session = paired(&mut stream, id, &tx, &mut rx);
            tokio::pin!(session);
            loop {
                tokio::select! {
                    biased;
                    _ = &mut session => break Ok(()),
                    // Drop any second connection before it can authenticate.
                    other = local::accept(&mut listener) => if let Err(error) = other {
                        break Err(error);
                    },
                }
            }
        };
        // Revoke control even if the listener itself failed.
        drop(stream);
        if tx.send(Event::Disconnected(id)).await.is_err() {
            break;
        }
        accept_result?;
    }
    Ok(())
}

fn runtime() -> io::Result<Runtime> {
    Builder::new_current_thread().enable_all().build()
}

/// The ECS polls this bounded inbox each frame. Transport work runs off-thread.
pub struct Host {
    sensors_only: Arc<AtomicBool>,
    events: Mutex<mpsc::Receiver<Event>>,
    replies: mpsc::Sender<(u64, Option<Reply>)>,
    stop: Arc<Notify>,
    worker: Option<thread::JoinHandle<()>>,
    _endpoint: Endpoint,
}

impl Host {
    pub fn bind(name: &str) -> io::Result<Self> {
        let rt = runtime()?;
        let (endpoint, listener, token) = {
            let _entered = rt.enter();
            Endpoint::bind(name)?
        };
        let (tx, events) = mpsc::channel(8);
        let (replies, rx) = mpsc::channel(8);
        let stop = Arc::new(Notify::new());
        let shutdown = stop.clone();
        let sensors_only = Arc::new(AtomicBool::new(false));
        let limit = sensors_only.clone();
        let worker = thread::Builder::new()
            .name("rover-viewer-link".into())
            .spawn(move || {
                rt.block_on(async {
                    tokio::select! {
                        _ = shutdown.notified() => {},
                        result = serve(listener, token, limit, tx, rx) => {
                            if let Err(error) = result {
                                eprintln!("Viewer endpoint stopped: {error}");
                            }
                        },
                    }
                });
            })?;
        Ok(Self {
            sensors_only,
            events: Mutex::new(events),
            replies,
            stop,
            worker: Some(worker),
            _endpoint: endpoint,
        })
    }

    /// Changes only future handshakes, never an existing lease.
    pub fn restrict_to_sensors(&self, enabled: bool) {
        self.sensors_only.store(enabled, Ordering::Relaxed);
    }

    pub fn poll(&self) -> Option<Event> {
        self.events.lock().expect("viewer inbox").try_recv().ok()
    }

    pub fn reply(&self, id: u64, result: Reply) {
        let _ = self.replies.try_send((id, Some(result)));
    }

    pub fn disconnect(&self, id: u64) {
        let _ = self.replies.try_send((id, None));
    }
}

impl Drop for Host {
    fn drop(&mut self) {
        self.stop.notify_one();
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }
}

#[derive(Clone)]
pub struct CancelHandle(Arc<Notify>);

impl CancelHandle {
    pub fn cancel(&self) {
        self.0.notify_one();
    }
}

/// Blocking client for the relay's worker thread. A failed exchange consumes
/// the connection; never replay a mutation against a newly started viewer.
pub struct Client {
    stream: Option<local::Stream>,
    rt: Runtime,
    cancel: Arc<Notify>,
    profile: Profile,
}

impl Client {
    pub fn connect(name: &str) -> io::Result<Self> {
        Self::connect_with_profile(name, Profile::Developer)
    }

    pub fn connect_with_profile(name: &str, requested: Profile) -> io::Result<Self> {
        let path = endpoint(name)?;
        let key = fs::read_to_string(&path).map_err(|e| {
            io::Error::new(
                e.kind(),
                "Viewer unavailable. Start the forest viewer with this agent endpoint first.",
            )
        })?;
        if key.len() != 32 || !key.bytes().all(|b| b.is_ascii_hexdigit()) {
            return Err(io::Error::new(
                ErrorKind::InvalidData,
                "Invalid viewer credential.",
            ));
        }
        let rt = runtime()?;
        let handshake = async {
            let mut stream = local::connect(&path, &key).await?;
            send(&mut stream, &(VERSION, &key, requested), 256).await?;
            let (version, profile) = receive::<(String, Profile)>(&mut stream, 256).await?;
            if version != VERSION || (requested == Profile::SensorsOnly && profile != requested) {
                return Err(io::Error::other("Viewer protocol mismatch."));
            }
            Ok((stream, profile))
        };
        let (stream, profile) = rt
            .block_on(async { timeout(HANDSHAKE, handshake).await })?
            .map_err(|e| {
                io::Error::new(
                    e.kind(),
                    "Viewer refused connection. Check for another controller or a build mismatch.",
                )
            })?;
        Ok(Self {
            stream: Some(stream),
            rt,
            cancel: Arc::new(Notify::new()),
            profile,
        })
    }

    pub fn profile(&self) -> Profile {
        self.profile
    }

    pub fn cancel_handle(&self) -> CancelHandle {
        CancelHandle(self.cancel.clone())
    }

    pub fn request(&mut self, command: Value) -> io::Result<Reply> {
        let stream = self
            .stream
            .as_mut()
            .ok_or_else(|| io::Error::new(ErrorKind::NotConnected, "Viewer disconnected."))?;
        let result = self.rt.block_on(async {
            tokio::select! {
                biased;
                _ = self.cancel.notified() => Err(io::Error::new(ErrorKind::Interrupted, "Relay closed.")),
                result = timeout(REPLY_TIMEOUT, async {
                    send(stream, &command, MAX_REQUEST).await?;
                    receive::<Reply>(stream, MAX_REPLY).await
                }) => result?,
            }
        });
        if result.is_err() {
            self.stream = None;
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;
    use std::time::Instant;

    fn name() -> String {
        format!("test-{:016x}", rand::random::<u64>())
    }

    fn event(host: &Host) -> Event {
        let start = Instant::now();
        loop {
            if let Some(ev) = host.poll() {
                return ev;
            }
            assert!(start.elapsed() < Duration::from_secs(3), "no viewer event");
            thread::sleep(Duration::from_millis(1));
        }
    }

    #[test]
    fn endpoint_is_private_exclusive_and_renewed_after_restart() {
        for invalid in [
            "",
            "../test",
            "demo.sock",
            "/tmp/file",
            "rover name",
            &"x".repeat(33),
        ] {
            assert!(endpoint(invalid).is_err());
        }
        let name = name();
        let key = endpoint(&name).unwrap();
        let host = Host::bind(&name).unwrap();
        let original = fs::read_to_string(&key).unwrap();
        #[cfg(unix)]
        {
            use std::os::unix::fs::MetadataExt;
            assert_eq!(fs::metadata(&key).unwrap().mode() & 0o777, 0o600);
            assert_eq!(
                fs::metadata(key.parent().unwrap()).unwrap().mode() & 0o777,
                0o700
            );
        }
        assert!(Host::bind(&name).is_err());
        drop(host);
        assert!(!key.exists());
        let host = Host::bind(&name).unwrap();
        assert_ne!(fs::read_to_string(&key).unwrap(), original);
        fs::write(key, original).unwrap();
        assert!(Client::connect(&name).is_err());
        assert!(host.poll().is_none());
    }

    #[test]
    fn handshake_returns_only_a_wire_version_and_the_operator_limited_profile() {
        let name = name();
        let host = Host::bind(&name).unwrap();
        host.restrict_to_sensors(true);
        let path = endpoint(&name).unwrap();
        let key = fs::read_to_string(&path).unwrap();
        runtime().unwrap().block_on(async {
            let mut stream = local::connect(&path, &key).await.unwrap();
            send(&mut stream, &(VERSION, &key, Profile::Developer), 256)
                .await
                .unwrap();
            let reply = timeout(HANDSHAKE, receive::<Value>(&mut stream, 256))
                .await
                .unwrap()
                .unwrap();
            assert_eq!(reply, json!(["rover-link-3", "sensors_only"]));
        });
        assert!(matches!(
            event(&host),
            Event::Connected(_, Profile::SensorsOnly)
        ));
        assert!(matches!(event(&host), Event::Disconnected(_)));
    }

    #[test]
    fn single_relay_carries_errors_and_large_images_and_releases_on_eof() {
        let name = name();
        let host = Host::bind(&name).unwrap();
        let mut client = Client::connect(&name).unwrap();
        assert_eq!(client.profile(), Profile::Developer);
        let Event::Connected(id, Profile::Developer) = event(&host) else {
            panic!()
        };
        assert!(Client::connect(&name).is_err());
        let worker = thread::spawn(move || {
            let err = client.request(json!("step")).unwrap().unwrap_err();
            assert_eq!(err["code"], "approval_required");
            let image = client.request(json!("capture")).unwrap().unwrap();
            assert_eq!(image["_png"].as_str().unwrap().len(), 512 * 1024);
        });
        assert!(matches!(event(&host), Event::Request(i,v) if i==id && v=="step"));
        host.reply(id, Err(json!({"code":"approval_required"})));
        assert!(matches!(event(&host), Event::Request(i,v) if i==id && v=="capture"));
        host.reply(id, Ok(json!({"_png":"x".repeat(512 * 1024)})));
        worker.join().unwrap();
        assert!(matches!(event(&host), Event::Disconnected(i) if i==id));
    }

    #[test]
    fn oversized_request_cannot_reach_the_viewer() {
        let name = name();
        let host = Host::bind(&name).unwrap();
        let mut client = Client::connect(&name).unwrap();
        let Event::Connected(id, Profile::Developer) = event(&host) else {
            panic!()
        };
        let error = client.request(json!("x".repeat(MAX_REQUEST))).unwrap_err();
        assert_eq!(error.kind(), ErrorKind::InvalidInput);
        assert!(matches!(event(&host), Event::Disconnected(i) if i == id));
        assert!(client.request(json!("step")).is_err());
    }

    #[test]
    fn cancellation_and_takeover_release_even_while_a_request_is_in_flight() {
        let name = name();
        let host = Host::bind(&name).unwrap();
        for takeover in [false, true] {
            let mut client = Client::connect(&name).unwrap();
            let Event::Connected(id, Profile::Developer) = event(&host) else {
                panic!()
            };
            let cancel = client.cancel_handle();
            let worker = thread::spawn(move || client.request(json!("step")));
            assert!(matches!(event(&host), Event::Request(i,_) if i==id));
            if takeover {
                host.disconnect(id);
            } else {
                cancel.cancel();
            }
            assert!(matches!(event(&host), Event::Disconnected(i) if i==id));
            assert!(worker.join().unwrap().is_err());
            host.reply(id, Ok(json!("late_rejected_reply")));
        }
    }
}
