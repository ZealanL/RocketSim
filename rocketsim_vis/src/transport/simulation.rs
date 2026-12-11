//! Send simulation frames to a detached viewer through [`NetVis`].
//!
//! [`NetVis`] implements [`rocketsim::Vis`]. It copies the latest update into
//! shared storage. A background thread handles network writes and retries.
//! The simulation does not wait for those writes. Intermediate frames can
//! be lost when a viewer is slow or disconnected.
//!
//! Prefer [`crate::ArenaVisExt::try_set_net_vis`] for normal applications.
//! It validates the address, reserves the viewer, and supplies arena metadata.
//! Construct [`NetVis`] directly only for custom visualizer integration.
//!
//! Frames and viewer controls share one connection. Use
//! [`crate::transport::viewer::ViewerListener`] to implement a viewer.

use std::{
    io::Read,
    net::{SocketAddr, TcpStream},
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicU8, AtomicU64, Ordering},
    },
    thread::JoinHandle,
    time::Duration,
};

use rocketsim::{ArenaState, Vis};

use crate::{
    debug::{DebugRenderer, DebugScene},
    proto::{
        CarNameDecl, ControlMsg, CustomActionDecl, CustomActionDef, DebugFull, DebugSyncMsg,
        SceneMetadata, SimMsg, ViewerCamera, ViewerOptions, VisFrame, decode_control, encode_sim,
    },
    sync::{SentDebug, mark_debug_sent, next_debug_sync},
    transport::OutgoingBuffer,
};

/// Cause of a sender error reported in [`SenderDiagnostics`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SenderErrorKind {
    /// The sender could not open, read, or write the viewer connection.
    Connection,
    /// The sender could not encode a message for the wire.
    Encode,
}

/// Last connection or encode error reported by a sender.
///
/// Read it from [`SenderDiagnostics::last_error`]. The message text is for
/// display and logging. Do not parse it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SenderError {
    /// Operation that failed.
    pub kind: SenderErrorKind,
    /// Detail about the failure.
    pub message: String,
}

impl std::fmt::Display for SenderError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(&self.message)
    }
}

impl std::error::Error for SenderError {}

/// Diagnostics for frame delivery and errors in one [`NetVis`] sender.
///
/// Read a copy with [`NetVis::diagnostics`] or
/// [`crate::ArenaVisExt::vis_diagnostics`]. Counters start at zero when the
/// sender is created and never decrease. Each value is loaded separately, so a
/// simulation tick that runs during the read can change the result. Use
/// [`Self::connected`] for the current connection state.
///
/// # Frame counters
///
/// Frames are latest-only. The sender keeps at most one pending frame.
/// [`Vis::update`] publishes one frame for each simulation tick:
///
/// - [`Self::frames_published`] counts every call to [`Vis::update`].
/// - [`Self::frames_coalesced`] counts a published frame that the sender
///   replaced with a newer frame before it took the older frame for sending.
///   This is intentional sampling. The newer frame has the newer state.
/// - [`Self::frames_dropped`] counts a published frame that never became a frame
///   message. [`Vis::update`] does not wait for the sender. A frame is dropped
///   when the sender holds the pending frame during the call, or when an encode
///   error cancels that frame.
/// - [`Self::frames_sent`] counts complete frame messages written to a connected
///   viewer. A reconnect sends the newest frame again, so this count can include
///   a repeated frame.
///
/// If the connection ends while a frame message is only partly written, the
/// sender does not count that frame as dropped. The next connection sends the
/// newest available frame. A partly written frame can be superseded by a newer
/// frame at that point. It then appears in no counter.
///
/// # Errors
///
/// [`Self::last_error`] holds the most recent error that stopped the sender
/// connection. It stays until a newer error replaces it or you call
/// [`NetVis::clear_last_error`]. It is a history value. Check
/// [`Self::connected`] for the current state. A clean close by the viewer is
/// not an error. A debug delta that fails to encode, but falls back to a full
/// scene, is a warning on standard error and does not set this value.
/// [`Self::connect_failures`] counts failed connection attempts.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SenderDiagnostics {
    /// The sender currently holds a viewer connection.
    pub connected: bool,
    /// Frames published by [`Vis::update`].
    pub frames_published: u64,
    /// Complete frame messages written to a connected viewer.
    pub frames_sent: u64,
    /// Published frames replaced by a newer frame before sending.
    pub frames_coalesced: u64,
    /// Published frames that never became a frame message.
    pub frames_dropped: u64,
    /// Connection attempts that failed.
    pub connect_failures: u64,
    /// Most recent connection or encode error that stopped the sender.
    pub last_error: Option<SenderError>,
}

#[derive(Default)]
struct SharedDiagnostics {
    published: AtomicU64,
    sent: AtomicU64,
    coalesced: AtomicU64,
    dropped: AtomicU64,
    connect_failures: AtomicU64,
    last_error: Mutex<Option<SenderError>>,
}

impl SharedDiagnostics {
    fn snapshot(&self, connected: bool) -> SenderDiagnostics {
        SenderDiagnostics {
            connected,
            frames_published: self.published.load(Ordering::Relaxed),
            frames_sent: self.sent.load(Ordering::Relaxed),
            frames_coalesced: self.coalesced.load(Ordering::Relaxed),
            frames_dropped: self.dropped.load(Ordering::Relaxed),
            connect_failures: self.connect_failures.load(Ordering::Relaxed),
            last_error: self.last_error.lock().ok().and_then(|slot| slot.clone()),
        }
    }

    fn record_error(&self, kind: SenderErrorKind, message: impl Into<String>) {
        if let Ok(mut slot) = self.last_error.lock() {
            *slot = Some(SenderError {
                kind,
                message: message.into(),
            });
        }
    }

    fn clear_error(&self) {
        if let Ok(mut slot) = self.last_error.lock() {
            *slot = None;
        }
    }
}

/// Cloneable, nonblocking publisher for the newest physics frame.
///
/// Install a clone in an arena as `Box<dyn Vis>` and keep the owning
/// [`NetVis`] separate. Publishing uses a `try_lock`. It never waits for the
/// sender or joins a thread. After [`Self::stop`], [`Vis::update`] skips new
/// snapshots.
#[derive(Clone)]
pub struct FramePublisher {
    slot: Arc<Mutex<Option<VisFrame>>>,
    debug_tick: Arc<AtomicU64>,
    diagnostics: Arc<SharedDiagnostics>,
    stop: Arc<AtomicBool>,
    address: Arc<str>,
}

impl FramePublisher {
    pub(crate) fn new(address: &str) -> Self {
        Self {
            slot: Arc::new(Mutex::new(None)),
            debug_tick: Arc::new(AtomicU64::new(0)),
            diagnostics: Arc::new(SharedDiagnostics::default()),
            stop: Arc::new(AtomicBool::new(false)),
            address: Arc::from(address),
        }
    }

    /// Publish the newest frame without waiting for the sender.
    ///
    /// The method drops or coalesces the frame according to the sender
    /// counters. It does not check [`Self::is_active`]. Use [`Vis::update`] for
    /// the active-checking arena hook.
    pub fn publish(&self, arena_state: &ArenaState, dt: f32) {
        // Tick first (atomic, never blocks): drives retained TTL expiry.
        // Retained tables are never touched here, so persistent drawings are
        // never cloned into ticks.
        let debug_tick = self
            .debug_tick
            .fetch_add(1, Ordering::Relaxed)
            .wrapping_add(1);
        self.diagnostics.published.fetch_add(1, Ordering::Relaxed);
        // Latest-only overwrite via try_lock: drop the tick rather than stall
        // the simulation when the sender holds the slot.
        if let Ok(mut slot) = self.slot.try_lock() {
            // A stored frame was not sent yet. The new frame replaces it, so
            // the reader gets newer state instead of the older frame.
            if slot.is_some() {
                self.diagnostics.coalesced.fetch_add(1, Ordering::Relaxed);
            }
            let mut frame = VisFrame::new(arena_state.clone(), dt);
            frame.debug_tick = debug_tick;
            *slot = Some(frame);
        } else {
            self.diagnostics.dropped.fetch_add(1, Ordering::Relaxed);
        }
    }

    /// Return whether this attachment accepts new snapshots.
    pub fn is_active(&self) -> bool {
        !self.stop.load(Ordering::Acquire)
    }

    /// Stop snapshots and the associated sender worker.
    ///
    /// This method returns immediately. It does not join a thread.
    pub fn stop(&self) {
        self.stop.store(true, Ordering::Release);
    }

    /// Return the numeric viewer address for this attachment.
    pub fn address(&self) -> &str {
        &self.address
    }

    /// Return whether two handles belong to the same attachment.
    pub fn same_attachment(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.slot, &other.slot)
    }
}

impl Vis for FramePublisher {
    fn update(&mut self, arena_state: &ArenaState, dt: f32) {
        if self.is_active() {
            self.publish(arena_state, dt);
        }
    }

    fn is_active(&self) -> bool {
        FramePublisher::is_active(self)
    }
}

/// [`rocketsim::Vis`] implementation that streams `(ArenaState, dt)` to a
/// viewer process listening on `addr` (e.g. `"127.0.0.1:39201"`).
///
/// Construct with [`NetVis::connect`], or attach it to an arena with
/// [`crate::ArenaVisExt::set_net_vis_enabled`]. The sender retries after a
/// disconnect. It sends only the newest pending frame. A new connection also
/// receives the latest frame if the simulation has not stepped again.
/// Dropping this value stops the sender thread.
pub struct NetVis {
    publisher: FramePublisher,
    controls: Arc<Mutex<Option<(ControlMsg, std::time::Instant)>>>,
    actions: Arc<AtomicU8>,
    /// Simulation-defined custom actions, republished on every connection.
    custom_actions: Arc<Mutex<CustomActionDecl>>,
    /// Custom action press bits accumulated between `take_*` calls.
    custom_presses: Arc<AtomicU64>,
    /// Optional car name tags, republished on every connection.
    car_names: Arc<Mutex<CarNameDecl>>,
    /// Combined viewer options, retained for every connection.
    viewer_options: Arc<Mutex<ViewerOptions>>,

    scene: Arc<Mutex<Option<SceneMetadata>>>,
    retained: DebugRenderer,
    connected: Arc<AtomicBool>,
    sender: Option<JoinHandle<()>>,
    pub(crate) lease: Option<crate::launcher::ViewerLease>,
}

impl NetVis {
    /// Start a background sender without starting a viewer process.
    ///
    /// Supply a numeric `IP:port` address. The worker retries an absent viewer
    /// or invalid address instead of returning an error. This raw constructor
    /// does not reserve an address or populate scene metadata. Prefer
    /// [`crate::ArenaVisExt::try_set_net_vis`] for validated arena attachment.
    ///
    /// # Panics
    ///
    /// Panic if the operating system cannot create the sender thread.
    pub fn connect(addr: &str) -> Self {
        let publisher = FramePublisher::new(addr);
        let controls = Arc::new(Mutex::new(None));
        let actions = Arc::new(AtomicU8::new(0));
        let custom_actions = Arc::new(Mutex::new(CustomActionDecl::empty()));
        let custom_presses = Arc::new(AtomicU64::new(0));
        let car_names = Arc::new(Mutex::new(CarNameDecl::empty()));
        let viewer_options = Arc::new(Mutex::new(ViewerOptions::default()));
        let connected = Arc::new(AtomicBool::new(false));

        let scene = Arc::new(Mutex::new(None));
        let retained = DebugRenderer::new_shared(publisher.debug_tick.clone());
        let address = addr.to_string();
        let sender = {
            let addr = address.clone();
            let shared = SenderState {
                publisher: publisher.clone(),
                controls: controls.clone(),
                actions: actions.clone(),
                custom_actions: custom_actions.clone(),
                custom_presses: custom_presses.clone(),
                car_names: car_names.clone(),
                viewer_options: viewer_options.clone(),
                connected: connected.clone(),
                scene: scene.clone(),
                retained: retained.clone(),
            };
            std::thread::spawn(move || sender_loop(&addr, shared))
        };
        Self {
            publisher,
            controls,
            actions,
            custom_actions,
            custom_presses,
            car_names,
            viewer_options,

            scene,
            retained,
            connected,
            sender: Some(sender),
            lease: None,
        }
    }

    /// Start a background sender and reserve `addr` for one arena attachment.
    ///
    /// This method does not start a viewer. It returns [`std::io::ErrorKind::AddrInUse`]
    /// when another arena in this process has already attached to `addr`.
    /// Dropping the returned value releases the address.
    ///
    /// # Errors
    ///
    /// Return an error for a non-numeric address, an address already attached
    /// to another arena, or an unavailable viewer registry.
    ///
    /// # Panics
    ///
    /// Panic if the operating system cannot create the sender thread.
    pub fn connect_attached(addr: &str) -> std::io::Result<Self> {
        let parsed: SocketAddr = addr.parse().map_err(|error| {
            std::io::Error::new(
                std::io::ErrorKind::InvalidInput,
                format!("invalid numeric viewer address: {error}"),
            )
        })?;
        let lease = crate::launcher::attach(parsed, false)?;
        let mut vis = Self::connect(addr);
        vis.lease = Some(lease);
        Ok(vis)
    }

    /// Return a cloneable frame publisher for this attachment.
    ///
    /// Install the clone in an arena as `Box<dyn Vis>`. The clone and this
    /// [`NetVis`] share the frame slot, retained tick, diagnostics, and stop
    /// flag. Dropping the clone does not stop the sender.
    pub fn publisher(&self) -> FramePublisher {
        self.publisher.clone()
    }

    /// Returns the configured viewer socket address.
    pub fn address(&self) -> &str {
        self.publisher.address()
    }
    /// Returns whether the sender currently holds a viewer connection.
    pub fn connected(&self) -> bool {
        self.connected.load(Ordering::Acquire)
    }

    /// Return whether this attachment still accepts snapshots.
    ///
    /// This is false after [`FramePublisher::stop`] or after this `NetVis` is
    /// dropped.
    pub fn is_active(&self) -> bool {
        self.publisher.is_active()
    }

    /// Return a copy of the latest sender diagnostics.
    ///
    /// See [`SenderDiagnostics`] for the frame counters and error lifetime.
    /// This method does not change any value. It can wait briefly while the
    /// sender records an error. Publishing a physics tick does not use that lock.
    pub fn diagnostics(&self) -> SenderDiagnostics {
        self.publisher
            .diagnostics
            .snapshot(self.connected.load(Ordering::Acquire))
    }

    /// Clear [`SenderDiagnostics::last_error`].
    ///
    /// The other diagnostics stay unchanged. A later connection or encode
    /// error sets a new value. This method does not change the connection.
    pub fn clear_last_error(&self) {
        self.publisher.diagnostics.clear_error();
    }
    /// Returns the latest received control message if it arrived within the
    /// last 250 milliseconds. This does not consume the message. In
    /// spectate-only mode the return value has no driving target. The other
    /// fields still report the viewer state.
    pub fn latest_controls(&self) -> Option<ControlMsg> {
        let (mut message, received_at) = self.controls.lock().ok().and_then(|guard| *guard)?;
        if received_at.elapsed() > Duration::from_millis(250) {
            return None;
        }
        if self
            .viewer_options
            .lock()
            .map_or(true, |options| options.spectate_only)
        {
            // Mask input sent before the viewer received the driving lock.
            message.car_index = u32::MAX;
            message.controls = rocketsim::CarControls::default();
        }
        Some(message)
    }
    /// Return and clear accumulated action requests.
    ///
    /// Bit 0 requests reset, bit 1 requests a dribble, and bit 2 requests a
    /// ball launch. Return `0` if no action is pending. This does not perform
    /// the requested actions.
    pub fn take_actions(&self) -> u8 {
        self.actions.swap(0, Ordering::AcqRel)
    }

    /// Publish custom actions to the viewer.
    ///
    /// Replaces the previous declaration and increases its revision. The
    /// sender sends the newest declaration on the current connection and on
    /// every reconnect. Invalid declarations are ignored. Call this before the
    /// first frame when possible so the viewer has the names before presses.
    pub fn set_custom_actions(
        &self,
        actions: Vec<CustomActionDef>,
    ) -> Result<(), crate::proto::ProtocolError> {
        let mut next = CustomActionDecl { rev: 0, actions };
        next.validate()?;
        if let Ok(mut current) = self.custom_actions.lock() {
            next.rev = current.rev.wrapping_add(1).max(1);
            *current = next;
        }
        Ok(())
    }

    /// Publish optional name tags for cars.
    ///
    /// Replace the previous names and increase the revision. The sender
    /// republishes the current names on the current connection and on every
    /// reconnect. Invalid declarations are ignored.
    pub fn set_car_names(
        &self,
        names: Vec<(u32, String)>,
    ) -> Result<(), crate::proto::ProtocolError> {
        let mut next = CarNameDecl { rev: 0, names };
        next.validate()?;
        if let Ok(mut current) = self.car_names.lock() {
            next.rev = current.rev.wrapping_add(1).max(1);
            *current = next;
        }
        Ok(())
    }

    /// Set or clear spectate-only mode for the attached viewer.
    ///
    /// The sender keeps the latest value across skipped physics frames and
    /// reconnects. It sends the value before the first physics frame when the
    /// value is already set. Changing this value does not change
    /// [`ViewerOptions::camera_revision`].
    pub fn set_spectate_only(&self, spectate_only: bool) {
        if let Ok(mut options) = self.viewer_options.lock() {
            options.spectate_only = spectate_only;
        }
    }

    /// Request a camera for the attached viewer.
    ///
    /// Each call increases [`ViewerOptions::camera_revision`], including a call
    /// with the current camera. A viewer applies the camera once for each
    /// revision on one connection. A reconnect receives the current camera
    /// again. This does not change [`ViewerOptions::spectate_only`].
    ///
    /// [`ViewerCamera::Follow`] and [`ViewerCamera::Auto`] use a zero-based
    /// arena roster index, as in [`ControlMsg::spectated_car`](crate::proto::ControlMsg::spectated_car).
    pub fn set_camera(&self, camera: ViewerCamera) {
        if let Ok(mut options) = self.viewer_options.lock() {
            options.camera = Some(camera);
            options.camera_revision = options.camera_revision.wrapping_add(1).max(1);
        }
    }

    /// Return and clear the pressed custom action bitmask.
    ///
    /// Bit `i` maps to action `i` in the declaration passed to
    /// [`Self::set_custom_actions`].
    pub fn take_custom_presses(&self) -> u64 {
        self.custom_presses.swap(0, Ordering::AcqRel)
    }

    /// Return and clear pressed custom actions as declared names.
    ///
    /// Bits without a declared action are skipped. Return an empty vector
    /// without reading the declaration when no press is pending.
    pub fn take_named_custom_presses(&self) -> Vec<String> {
        let presses = self.take_custom_presses();
        if presses == 0 {
            return Vec::new();
        }
        let Ok(decl) = self.custom_actions.lock() else {
            return Vec::new();
        };
        (0..crate::proto::MAX_CUSTOM_ACTIONS)
            .filter(|index| presses & (1u64 << index) != 0)
            .filter_map(|index| decl.actions.get(index).map(|action| action.name.clone()))
            .collect()
    }

    /// Cloneable retained-scene handle. Accepted updates coalesce in bounded
    /// pending tables even while disconnected or paused; the sender thread
    /// serializes off the sim tick. Returns a handle even when disconnected.
    pub fn debug_renderer(&self) -> DebugRenderer {
        self.retained.clone()
    }
    /// Store valid scene metadata for the first frame of a connection.
    ///
    /// Ignore invalid metadata. Set this before sending the first frame.
    /// Changes after metadata was sent reach the viewer only on a subsequent
    /// connection. This does not modify the arena or check its game mode.
    pub fn set_scene_metadata(&self, scene: SceneMetadata) {
        if scene.validate()
            && let Ok(mut s) = self.scene.lock()
        {
            *s = Some(scene);
        }
    }
}

impl Drop for NetVis {
    fn drop(&mut self) {
        self.publisher.stop();
        if let Some(handle) = self.sender.take() {
            let _ = handle.join();
        }
    }
}

impl Vis for NetVis {
    fn update(&mut self, arena_state: &ArenaState, dt: f32) {
        self.publisher.publish(arena_state, dt);
    }

    fn is_active(&self) -> bool {
        NetVis::is_active(self)
    }
}

struct SenderState {
    publisher: FramePublisher,
    controls: Arc<Mutex<Option<(ControlMsg, std::time::Instant)>>>,
    actions: Arc<AtomicU8>,
    custom_actions: Arc<Mutex<CustomActionDecl>>,
    custom_presses: Arc<AtomicU64>,
    car_names: Arc<Mutex<CarNameDecl>>,
    viewer_options: Arc<Mutex<ViewerOptions>>,
    connected: Arc<AtomicBool>,
    scene: Arc<Mutex<Option<SceneMetadata>>>,
    retained: DebugRenderer,
}

fn sender_loop(addr: &str, shared: SenderState) {
    let mut backoff = Duration::from_millis(500);
    let max_backoff = Duration::from_secs(5);
    let mut latest_frame = None;
    loop {
        if shared.publisher.stop.load(Ordering::Relaxed) {
            return;
        }
        match connect_bounded(addr) {
            Ok(stream) => {
                backoff = Duration::from_millis(500);
                let _ = stream.set_nodelay(true);
                shared.connected.store(true, Ordering::Release);
                pump(stream, &shared, &mut latest_frame);
                shared.connected.store(false, Ordering::Release);
                if let Ok(mut c) = shared.controls.lock() {
                    *c = None;
                }
                shared.actions.store(0, Ordering::Release);
                shared.custom_presses.store(0, Ordering::Release);
                // pump returned = connection lost; reconnect with backoff.
            }
            Err(error) => {
                shared
                    .publisher
                    .diagnostics
                    .connect_failures
                    .fetch_add(1, Ordering::Relaxed);
                shared.publisher.diagnostics.record_error(
                    SenderErrorKind::Connection,
                    format!("connect {addr}: {error}"),
                );
                sleep_interruptible(&shared.publisher.stop, backoff);
                backoff = (backoff * 2).min(max_backoff);
                continue;
            }
        }
    }
}

fn connect_bounded(addr: &str) -> std::io::Result<TcpStream> {
    let socket_addr: SocketAddr = addr.parse().map_err(|e| {
        std::io::Error::new(
            std::io::ErrorKind::InvalidInput,
            format!("address must be a numeric socket address: {e}"),
        )
    })?;
    TcpStream::connect_timeout(&socket_addr, Duration::from_millis(250))
}
fn sleep_interruptible(stop: &AtomicBool, d: Duration) {
    let end = std::time::Instant::now() + d;
    while !stop.load(Ordering::Acquire) && std::time::Instant::now() < end {
        std::thread::sleep(Duration::from_millis(20));
    }
}

/// Sends latest frames plus reliable retained-debug deltas, and receives
/// controls on the same accepted stream.
///
/// Frames stay latest-only (overwritten slot); debug deltas are reliable
/// per-group deltas split into `16 KiB` chunks interleaved with frames so a
/// large mesh upload never starves physics or controls. Serialization
/// happens here (off the sim tick). A reconnect resets `SentDebug` and
/// opens with a `Full`, so old deletes are never replayed. Keep the latest
/// frame on the worker to send it to a new peer even while physics is paused.
fn pump(mut stream: TcpStream, shared: &SenderState, latest_frame: &mut Option<VisFrame>) {
    let peer = stream
        .peer_addr()
        .map(|a| a.to_string())
        .unwrap_or_default();
    if let Err(error) = stream.set_nonblocking(true) {
        shared.publisher.diagnostics.record_error(
            SenderErrorKind::Connection,
            format!("cannot make the viewer socket nonblocking for {peer}: {error}"),
        );
        return;
    }
    let _ = stream.set_write_timeout(Some(crate::transport::socket::WRITE_STALL_TIMEOUT));
    let mut input = Vec::new();
    let mut chunk = [0u8; 2048];
    let mut metadata_sent = false;
    let mut queued_scene = false;
    let mut queued_first_frame = false;
    // Per-connection declaration state: the first loop sends the current set
    // and a later replacement is sent when its revision changes.
    let mut sent_custom_rev = 0u64;
    let mut queued_custom_rev: Option<u64> = None;
    let mut sent_names_rev = 0u64;
    let mut queued_names_rev: Option<u64> = None;
    let mut sent_options = ViewerOptions::default();
    let mut queued_options = None;
    let mut allow_options = true;
    let mut output = OutgoingBuffer::default();
    let mut sent = SentDebug::default();
    let mut debug_queue = std::collections::VecDeque::<Vec<u8>>::new();
    let mut last_was_debug = false;
    let mut queued_frame = false;
    loop {
        if shared.publisher.stop.load(Ordering::Acquire) {
            let _ = stream.shutdown(std::net::Shutdown::Both);
            return;
        }
        if !output.is_empty() {
            match output.flush(&mut stream) {
                Ok(true) => {
                    metadata_sent |= queued_scene;
                    queued_scene = false;
                    if let Some(rev) = queued_custom_rev.take() {
                        sent_custom_rev = rev;
                    }
                    if let Some(rev) = queued_names_rev.take() {
                        sent_names_rev = rev;
                    }
                    if let Some(options) = queued_options.take() {
                        sent_options = options;
                    }
                    if queued_frame {
                        queued_frame = false;
                        shared
                            .publisher
                            .diagnostics
                            .sent
                            .fetch_add(1, Ordering::Relaxed);
                    }
                }
                Ok(false) => {}
                Err(error) => {
                    shared.publisher.diagnostics.record_error(
                        SenderErrorKind::Connection,
                        format!("write to {peer} failed: {error}"),
                    );
                    return;
                }
            }
        }
        match stream.read(&mut chunk) {
            Ok(0) => return,
            Ok(n) => {
                input.extend_from_slice(&chunk[..n]);
                loop {
                    match decode_control(&input) {
                        Ok(Some((mut msg, used))) => {
                            shared.actions.fetch_or(msg.buttons & 7, Ordering::AcqRel);
                            msg.buttons = 0;
                            shared
                                .custom_presses
                                .fetch_or(msg.custom_presses, Ordering::AcqRel);
                            if let Ok(mut c) = shared.controls.lock() {
                                *c = Some((msg, std::time::Instant::now()));
                            }
                            input.drain(..used);
                        }
                        Ok(None) => break,
                        Err(error) => {
                            eprintln!(
                                "rocketsim_vis: closing invalid control stream from {peer}: {error}"
                            );
                            shared.publisher.diagnostics.record_error(
                                SenderErrorKind::Connection,
                                format!("invalid control stream from {peer}: {error}"),
                            );
                            return;
                        }
                    }
                }
                if input.len() > crate::proto::MAX_CONTROL_BYTES + 4 {
                    shared.publisher.diagnostics.record_error(
                        SenderErrorKind::Connection,
                        format!(
                            "control stream from {peer} exceeded {} bytes",
                            crate::proto::MAX_CONTROL_BYTES + 4
                        ),
                    );
                    return;
                }
            }
            Err(e)
                if e.kind() == std::io::ErrorKind::WouldBlock
                    || e.kind() == std::io::ErrorKind::Interrupted => {}
            Err(error) => {
                shared.publisher.diagnostics.record_error(
                    SenderErrorKind::Connection,
                    format!("read from {peer} failed: {error}"),
                );
                return;
            }
        }
        if !output.is_empty() {
            std::thread::sleep(Duration::from_millis(1));
            continue;
        }
        // Publish viewer options before the first frame and whenever the value
        // changes. The initial value is the default, so an untouched simulation
        // sends no options message. `sent_options` is per connection, so a
        // reconnect reapplies the retained camera. Polling here also publishes
        // while physics is paused, and the single queued message keeps changes
        // latest-only.
        let options = shared
            .viewer_options
            .lock()
            .map(|options| *options)
            .unwrap_or_default();
        if allow_options && sent_options != options {
            let bytes = encode_sim(&SimMsg::ViewerOptions(options));
            if bytes.len() > crate::proto::MAX_SIM_MSG_BYTES + 4 {
                shared.publisher.diagnostics.record_error(
                    SenderErrorKind::Encode,
                    "viewer options exceed the simulation message cap",
                );
                return;
            }
            output.queue(bytes);
            queued_options = Some(options);
            allow_options = false;
            continue;
        }
        // Give the frame and debug scheduler a pass between options messages,
        // even if the application writes new camera requests on every tick.
        allow_options = true;
        // Publish custom actions before frames and debug data. This runs once
        // per connection and again whenever the simulation replaces the set.
        let declared_rev = shared
            .custom_actions
            .lock()
            .map(|decl| decl.rev)
            .unwrap_or(0);
        if declared_rev != sent_custom_rev && queued_custom_rev.is_none() {
            let declared = shared
                .custom_actions
                .lock()
                .map(|decl| decl.clone())
                .unwrap_or_default();
            let bytes = encode_sim(&SimMsg::CustomActions(declared));
            if bytes.len() > crate::proto::MAX_SIM_MSG_BYTES + 4 {
                shared.publisher.diagnostics.record_error(
                    SenderErrorKind::Encode,
                    "custom action declaration exceeds the simulation message cap",
                );
                return;
            }
            output.queue(bytes);
            queued_custom_rev = Some(declared_rev);
            continue;
        }
        // Publish car names before frames and debug data on each connection.
        let names_rev = shared.car_names.lock().map(|decl| decl.rev).unwrap_or(0);
        if names_rev != sent_names_rev && queued_names_rev.is_none() {
            let names = shared
                .car_names
                .lock()
                .map(|decl| decl.clone())
                .unwrap_or_default();
            let bytes = encode_sim(&SimMsg::CarNames(names));
            if bytes.len() > crate::proto::MAX_SIM_MSG_BYTES + 4 {
                shared.publisher.diagnostics.record_error(
                    SenderErrorKind::Encode,
                    "car name declaration exceeds the simulation message cap",
                );
                return;
            }
            output.queue(bytes);
            queued_names_rev = Some(names_rev);
            continue;
        }
        // Taking a snapshot prunes expired groups, even when physics is paused.
        if let Some(pending) = debug_queue
            .is_empty()
            .then(|| shared.retained.snapshot())
            .filter(|pending| sent.should_scan(pending))
        {
            if !sent.full_sent && pending.is_empty() {
                sent.full_sent = true;
            } else if let Some(sync) = next_debug_sync(&pending, &sent) {
                let encoded = match crate::proto::encode_debug_sync(&sync) {
                    Ok(encoded) => encoded,
                    Err(delta_error) if matches!(&sync, DebugSyncMsg::Delta(_)) => {
                        eprintln!(
                            "rocketsim_vis: debug delta encoding failed; retrying as full scene: {delta_error}"
                        );
                        let full = full_debug_sync(&pending);
                        match crate::proto::encode_debug_sync(&full) {
                            Ok(encoded) => encoded,
                            Err(error) => {
                                eprintln!(
                                    "rocketsim_vis: full debug scene could not be encoded; reconnecting without acknowledging it: {error}"
                                );
                                shared.publisher.diagnostics.record_error(
                                    SenderErrorKind::Encode,
                                    format!(
                                        "debug delta and full scene encoding failed: {delta_error}; {error}"
                                    ),
                                );
                                return;
                            }
                        }
                    }
                    Err(error) => {
                        eprintln!(
                            "rocketsim_vis: debug scene could not be encoded; reconnecting without acknowledging it: {error}"
                        );
                        shared.publisher.diagnostics.record_error(
                            SenderErrorKind::Encode,
                            format!("debug scene encoding failed: {error}"),
                        );
                        return;
                    }
                };
                let transfer = sent.transfer_id.wrapping_add(1).max(1);
                let chunks = crate::proto::split_debug_sync(&encoded, transfer);
                if chunks.is_empty() {
                    eprintln!(
                        "rocketsim_vis: encoded debug scene produced no chunks; reconnecting without acknowledging it"
                    );
                    shared
                        .publisher
                        .diagnostics
                        .record_error(SenderErrorKind::Encode, "debug transfer produced no chunks");
                    return;
                }
                for msg in chunks {
                    debug_queue.push_back(encode_sim(&msg));
                }
                mark_debug_sent(&mut sent, &pending);
            }
        }
        let frame_pending = (!queued_first_frame && latest_frame.is_some())
            || shared
                .publisher
                .slot
                .lock()
                .map(|s| s.is_some())
                .unwrap_or(false);
        // Alternate only when both kinds wait. After debug, send physics; after
        // physics, send debug. This keeps both streams moving under steady load.
        let send_debug_next = !debug_queue.is_empty() && (!frame_pending || !last_was_debug);
        if send_debug_next && let Some(bytes) = debug_queue.pop_front() {
            if bytes.len() > crate::proto::MAX_SIM_MSG_BYTES + 4 {
                shared.publisher.diagnostics.record_error(
                    SenderErrorKind::Encode,
                    "debug chunk exceeds the simulation message cap",
                );
                return;
            }
            output.queue(bytes);
            last_was_debug = true;
            continue;
        }
        let stored = shared
            .publisher
            .slot
            .lock()
            .ok()
            .and_then(|mut slot| slot.take());
        let frame_from_slot = stored.is_some();
        let frame = stored.or_else(|| (!queued_first_frame).then(|| latest_frame.take()).flatten());
        match frame {
            Some(mut frame) => {
                if metadata_sent {
                    frame.scene = None;
                } else if let Ok(s) = shared.scene.lock()
                    && let Some(meta) = s.as_ref()
                {
                    frame.scene = Some(meta.clone());
                }
                queued_scene = frame.scene.is_some();
                let tick = frame.state.tick_count;
                let message = SimMsg::Frame(frame);
                let bytes = encode_sim(&message);
                if bytes.len() > crate::proto::MAX_SIM_MSG_BYTES + 4 {
                    // The frame left the slot but no message was queued or retained.
                    if frame_from_slot {
                        shared
                            .publisher
                            .diagnostics
                            .dropped
                            .fetch_add(1, Ordering::Relaxed);
                    }
                    shared.publisher.diagnostics.record_error(
                        SenderErrorKind::Encode,
                        format!("frame {tick} exceeds the simulation message cap"),
                    );
                    return;
                }
                let SimMsg::Frame(mut frame) = message else {
                    unreachable!();
                };
                frame.scene = None;
                *latest_frame = Some(frame);
                output.queue(bytes);
                queued_frame = true;
                queued_first_frame = true;
                last_was_debug = false;
            }
            None => {
                if let Some(bytes) = debug_queue.pop_front() {
                    if bytes.len() > crate::proto::MAX_SIM_MSG_BYTES + 4 {
                        shared.publisher.diagnostics.record_error(
                            SenderErrorKind::Encode,
                            "debug chunk exceeds the simulation message cap",
                        );
                        return;
                    }
                    output.queue(bytes);
                    last_was_debug = true;
                } else {
                    std::thread::sleep(Duration::from_millis(1));
                }
            }
        }
    }
}

fn full_debug_sync(scene: &DebugScene) -> DebugSyncMsg {
    DebugSyncMsg::Full(DebugFull {
        groups: scene
            .groups
            .values()
            .map(|group| (**group).clone())
            .collect(),
        meshes: scene.meshes.values().map(|mesh| (**mesh).clone()).collect(),
        textures: scene
            .textures
            .values()
            .map(|texture| (**texture).clone())
            .collect(),
        rev: scene.revision,
    })
}

#[cfg(test)]
mod tests {
    use std::{io::Read, net::TcpListener, time::Instant};

    use super::*;
    use crate::{
        debug::{
            Color, DebugError, DepthMode, DrawList, GroupOptions, GroupTransform, Lifetime,
            MAX_DEBUG_BYTES, MAX_GROUPS, MAX_MESH_INDICES, MAX_MESH_VERTICES, MeshResource,
            TextureResource, Width,
        },
        proto::{ControlMsg, DebugSyncMsg, MAX_DEBUG_SYNC_BYTES, decode_sim, encode_debug_sync},
        transport::viewer::ViewerListener,
    };

    fn wait_for_tick(mut stream: TcpStream, target: u64, deadline: Instant) -> Option<u64> {
        stream
            .set_read_timeout(Some(Duration::from_millis(200)))
            .unwrap();
        let mut input = Vec::new();
        let mut chunk = [0u8; 65536];
        let mut latest = None;
        while Instant::now() < deadline {
            match stream.read(&mut chunk) {
                Ok(0) => return latest,
                Ok(count) => {
                    input.extend_from_slice(&chunk[..count]);
                    while let Some((message, consumed)) = decode_sim(&input).expect("valid stream")
                    {
                        if let SimMsg::Frame(frame) = message {
                            latest = Some(frame.state.tick_count);
                            if latest == Some(target) {
                                return latest;
                            }
                        }
                        input.drain(..consumed);
                    }
                }
                Err(error)
                    if error.kind() == std::io::ErrorKind::TimedOut
                        || error.kind() == std::io::ErrorKind::WouldBlock => {}
                Err(_) => return latest,
            }
        }
        latest
    }

    #[test]
    fn sender_keeps_the_latest_physics_frame() {
        use rocketsim::{Arena, GameMode, Vis};

        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let mut vis = NetVis::connect(&listener.local_addr().unwrap().to_string());
        let (tx, rx) = std::sync::mpsc::channel();
        let server = std::thread::spawn(move || {
            let (stream, _) = listener.accept().unwrap();
            let _ = tx.send(wait_for_tick(
                stream,
                2,
                Instant::now() + Duration::from_secs(5),
            ));
        });
        let mut arena = Arena::new(GameMode::TheVoid);
        for _ in 0..2 {
            arena.step_tick();
            vis.update(&arena.get_arena_state(), 1.0 / 120.0);
        }
        assert_eq!(rx.recv_timeout(Duration::from_secs(6)).unwrap(), Some(2));
        drop(vis);
        server.join().unwrap();
    }

    #[test]
    fn publisher_skips_snapshots_after_stop_without_joining() {
        let mut publisher = FramePublisher::new("127.0.0.1:0");
        let state = rocketsim::Arena::new(rocketsim::GameMode::TheVoid).get_arena_state();
        assert!(publisher.is_active());
        publisher.update(&state, 1.0 / 120.0);
        assert!(publisher.slot.lock().unwrap().take().is_some());
        publisher.stop();
        assert!(!publisher.is_active());
        publisher.update(&state, 1.0 / 120.0);
        assert!(publisher.slot.lock().unwrap().is_none());
    }

    #[test]
    fn viewer_reconnects_while_physics_is_paused() {
        use rocketsim::{Arena, GameMode};

        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        listener.set_nonblocking(true).unwrap();
        let vis = NetVis::connect(&listener.local_addr().unwrap().to_string());
        let mut metadata = SceneMetadata::empty(GameMode::TheVoid);
        metadata.ball_radius = 100.0;
        vis.set_scene_metadata(metadata);
        let mut arena = Arena::new(GameMode::TheVoid);
        arena.step_tick();
        // Seed the slot without racing the physics hook's intentional try_lock drop.
        *vis.publisher.slot.lock().unwrap() =
            Some(VisFrame::new(arena.get_arena_state(), 1.0 / 120.0));

        let renderer = vis.debug_renderer();
        let mut draw = DrawList::new();
        draw.point([0.0; 3], Color::RED, Width::pixels(3.0), DepthMode::Test);
        renderer
            .replace_group("paused", draw, GroupOptions::default())
            .unwrap();

        for connection in 1..=2 {
            let deadline = Instant::now() + Duration::from_secs(3);
            let mut stream = loop {
                match listener.accept() {
                    Ok((stream, _)) => break stream,
                    Err(error) if error.kind() == std::io::ErrorKind::WouldBlock => {
                        assert!(Instant::now() < deadline, "no connection {connection}");
                        std::thread::sleep(Duration::from_millis(2));
                    }
                    Err(error) => panic!("accept failed: {error}"),
                }
            };
            // macOS can inherit nonblocking mode from the listener.
            // Use blocking reads with a timeout for the test stream.
            stream.set_nonblocking(false).unwrap();
            stream
                .set_read_timeout(Some(Duration::from_secs(3)))
                .unwrap();
            let mut received_frame = false;
            let mut received_debug = false;
            for _ in 0..2 {
                let mut length = [0; 4];
                stream.read_exact(&mut length).unwrap_or_else(|error| {
                    panic!("missing frame or debug data on connection {connection}: {error}")
                });
                let size = u32::from_le_bytes(length) as usize;
                assert!(size <= crate::proto::MAX_SIM_MSG_BYTES);
                let mut bytes = vec![0; size + 4];
                bytes[..4].copy_from_slice(&length);
                stream.read_exact(&mut bytes[4..]).unwrap();
                match decode_sim(&bytes).unwrap().unwrap().0 {
                    SimMsg::Frame(frame) => {
                        assert_eq!(frame.state.tick_count, 1);
                        assert_eq!(frame.scene.unwrap().ball_radius, 100.0);
                        received_frame = true;
                    }
                    SimMsg::DebugChunk(chunk) => {
                        assert_eq!(chunk.total, 1);
                        let groups = match crate::proto::decode_debug_sync(&chunk.bytes).unwrap() {
                            DebugSyncMsg::Full(full) => full.groups,
                            DebugSyncMsg::Delta(delta) if connection == 1 => delta.upsert_groups,
                            _ => panic!("expected a full debug scene on reconnect"),
                        };
                        assert_eq!(groups[0].name, "paused");
                        received_debug = true;
                    }
                    _ => panic!("expected a frame or debug chunk"),
                }
            }
            assert!(received_frame && received_debug);
        }
    }

    #[test]
    fn large_scene_and_debug_chunks_interleave_with_live_frames() {
        use std::sync::{
            Arc,
            atomic::{AtomicBool, Ordering},
        };

        use rocketsim::Vis;

        let viewer = ViewerListener::try_bind("127.0.0.1:0").unwrap();
        let mut vis = NetVis::connect(&viewer.local_addr().to_string());
        let mut scene = SceneMetadata::empty(rocketsim::GameMode::TheVoid);
        scene.meshes.push(crate::proto::MeshData {
            vertices: (0..6000).map(|index| [index as f32, 0.0, 0.0]).collect(),
            indices: Vec::new(),
        });
        vis.set_scene_metadata(scene);
        let arena = rocketsim::Arena::new(rocketsim::GameMode::TheVoid);
        let state = arena.get_arena_state();
        rocketsim::Vis::update(&mut vis, &state, 1.0 / 120.0);
        let renderer = vis.debug_renderer();

        let old_group_names: Vec<_> = (0..MAX_GROUPS)
            .map(|index| format!("old/group_{index:03}_padding_for_full_removal_test"))
            .collect();
        for name in &old_group_names {
            let mut draw = DrawList::new();
            draw.point(
                [1.0, 2.0, 3.0],
                Color::WHITE,
                Width::pixels(2.0),
                DepthMode::Test,
            );
            renderer
                .replace_group(name, draw, GroupOptions::default())
                .unwrap();
        }
        renderer
            .insert_texture(
                TextureResource::new("bulk", 1024, 1024, vec![0; 1024 * 1024 * 4]).unwrap(),
            )
            .unwrap();

        let rich_index_count = MAX_MESH_INDICES - MAX_MESH_INDICES % 3;
        let mut rich_mesh = MeshResource::new(
            "rich",
            vec![[0.0; 3]; MAX_MESH_VERTICES],
            vec![Color::WHITE; MAX_MESH_VERTICES],
            Some(vec![[0.0, 0.0, 1.0]; MAX_MESH_VERTICES]),
            Some(vec![[0.0, 0.0]; MAX_MESH_VERTICES]),
            vec![(MAX_MESH_VERTICES - 1) as u32; rich_index_count],
        )
        .unwrap();
        assert!(matches!(
            renderer.insert_mesh(rich_mesh.clone()),
            Err(DebugError::PayloadTooLarge { .. })
        ));
        assert!(!renderer.snapshot().meshes.contains_key("rich"));
        rich_mesh.indices.truncate(3);

        let first_deadline = Instant::now() + Duration::from_secs(10);
        let first_transfer = loop {
            let snapshot = viewer.snapshot();
            if snapshot.debug_transfers > 0
                && snapshot.debug.groups.len() == old_group_names.len()
                && snapshot.debug.textures.contains_key("bulk")
            {
                break snapshot;
            }
            assert!(
                Instant::now() < first_deadline,
                "initial retained scene did not arrive"
            );
            std::thread::sleep(Duration::from_millis(2));
        };

        let stop = Arc::new(AtomicBool::new(false));
        let producer = {
            let stop = stop.clone();
            let mut vis = vis;
            std::thread::spawn(move || {
                while !stop.load(Ordering::Acquire) {
                    vis.update(&state, 1.0 / 120.0);
                    std::hint::spin_loop();
                }
            })
        };
        let frame_deadline = Instant::now() + Duration::from_secs(3);
        let frames_before_completion = loop {
            let snapshot = viewer.snapshot();
            if snapshot.received > first_transfer.received {
                break snapshot.received;
            }
            assert!(
                Instant::now() < frame_deadline,
                "physics frames did not resume"
            );
            std::thread::sleep(Duration::from_millis(1));
        };

        renderer.clear_all();
        renderer.insert_mesh(rich_mesh).unwrap();
        renderer
            .insert_texture(
                TextureResource::new("large_tex", 1024, 1023, vec![0; 1024 * 1023 * 4]).unwrap(),
            )
            .unwrap();
        renderer
            .insert_texture(
                TextureResource::new("fill", 1024, 256, vec![0; 1024 * 256 * 4]).unwrap(),
            )
            .unwrap();
        let mut draw = DrawList::new();
        draw.instance(
            "rich",
            [0.0; 3],
            GroupTransform::identity().rotation,
            [1.0; 3],
            Color::WHITE,
            Some("large_tex".into()),
            DepthMode::Test,
        );
        renderer
            .replace_group("rich_instance", draw, GroupOptions::default())
            .unwrap();
        let pending = renderer.snapshot();
        assert!(pending.estimated_bytes() <= MAX_DEBUG_BYTES);
        let mut sent = SentDebug::default();
        mark_debug_sent(&mut sent, &first_transfer.debug);
        let delta = next_debug_sync(&pending, &sent).expect("retained changes need a delta");
        assert!(matches!(&delta, DebugSyncMsg::Delta(_)));
        assert!(
            encode_debug_sync(&delta).is_err(),
            "many removals must push the near-limit delta over the wire cap"
        );
        let encoded_full = encode_debug_sync(&full_debug_sync(&pending))
            .expect("accepted near-limit scene must encode as a full publication");
        assert!(encoded_full.len() <= MAX_DEBUG_SYNC_BYTES);
        assert!(encoded_full.len() > MAX_DEBUG_SYNC_BYTES - 12 * 1024);

        let deadline = Instant::now() + Duration::from_secs(20);
        let mut completed = None;
        while Instant::now() < deadline {
            let snapshot = viewer.snapshot();
            if snapshot.debug_transfers > first_transfer.debug_transfers
                && snapshot.debug.groups.contains_key("rich_instance")
                && snapshot.debug.meshes.contains_key("rich")
                && snapshot.debug.textures.contains_key("large_tex")
                && snapshot.debug.textures.contains_key("fill")
                && old_group_names
                    .iter()
                    .all(|name| !snapshot.debug.groups.contains_key(name))
            {
                completed = Some(snapshot);
                break;
            }
            std::thread::sleep(Duration::from_millis(1));
        }
        stop.store(true, Ordering::Release);
        producer.join().unwrap();
        let completed = completed.expect("near-limit retained transfer did not arrive");
        assert_eq!(
            completed
                .scene
                .as_ref()
                .map(|scene| scene.meshes[0].vertices.len()),
            Some(6000)
        );
        assert!(
            completed.received > frames_before_completion,
            "physics did not advance while retained chunks were in flight"
        );
    }

    #[test]
    fn retained_diff_sends_mesh_once_then_transform_only() {
        let retained = DebugRenderer::new_detached();
        retained
            .insert_mesh(
                MeshResource::new(
                    "tri",
                    vec![[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [0.0, 100.0, 0.0]],
                    vec![Color::WHITE; 3],
                    None,
                    None,
                    vec![0, 1, 2],
                )
                .unwrap(),
            )
            .unwrap();
        let mut draw = DrawList::new();
        draw.instance(
            "tri",
            [0.0; 3],
            GroupTransform::identity().rotation,
            [1.0; 3],
            Color::WHITE,
            None,
            DepthMode::Test,
        );
        retained
            .replace_group("instance", draw, GroupOptions::default())
            .unwrap();
        let mut sent = SentDebug::default();
        let pending = retained.snapshot();
        let first = next_debug_sync(&pending, &sent).expect("full publication");
        assert!(matches!(first, DebugSyncMsg::Full(_)));
        mark_debug_sent(&mut sent, &pending);
        retained
            .set_group_transform("instance", GroupTransform::from_position([50.0, 0.0, 0.0]))
            .unwrap();
        let second = next_debug_sync(&retained.snapshot(), &sent).expect("delta publication");
        let DebugSyncMsg::Delta(delta) = second else {
            panic!("expected a delta")
        };
        assert!(delta.upsert_groups.is_empty());
        assert_eq!(delta.group_patches.len(), 1);
        assert!(delta.upsert_meshes.is_empty());
        assert!(delta.removed_groups.is_empty());

        // Changes coalesce and removals are kept.
        let retained = DebugRenderer::new_detached();
        for name in ["a", "b"] {
            let mut draw = DrawList::new();
            draw.point([0.0; 3], Color::RED, Width::pixels(3.0), DepthMode::Test);
            retained
                .replace_group(name, draw, GroupOptions::default())
                .unwrap();
        }
        let mut sent = SentDebug::default();
        mark_debug_sent(&mut sent, &retained.snapshot());
        for x in [2.0, 3.0] {
            let mut draw = DrawList::new();
            draw.point(
                [x, 0.0, 0.0],
                Color::BLUE,
                Width::pixels(3.0),
                DepthMode::Test,
            );
            retained
                .replace_group("a", draw, GroupOptions::default())
                .unwrap();
        }
        assert!(retained.clear_group("b").unwrap());
        let result = next_debug_sync(&retained.snapshot(), &sent).expect("delta");
        let DebugSyncMsg::Delta(delta) = result else {
            panic!("expected a delta")
        };
        assert_eq!(delta.upsert_groups.len(), 1);
        assert_eq!(delta.upsert_groups[0].name, "a");
        assert_eq!(delta.removed_groups, vec!["b"]);
    }

    #[test]
    fn paused_sender_expires_retained_group_by_wall_clock() {
        let viewer = ViewerListener::try_bind("127.0.0.1:0").unwrap();
        let vis = NetVis::connect(&viewer.local_addr().to_string());
        let renderer = vis.debug_renderer();
        let mut draw = DrawList::new();
        draw.point([0.0; 3], Color::RED, Width::pixels(3.0), DepthMode::Test);
        renderer
            .replace_group(
                "brief",
                draw,
                GroupOptions::new().lifetime(Lifetime::Seconds(1.0)),
            )
            .unwrap();

        // Physics never steps. The sender must still publish, then prune the
        // group when its wall-clock deadline passes.
        let deadline = Instant::now() + Duration::from_secs(6);
        while viewer.snapshot().debug.get_group("brief").is_none() {
            assert!(Instant::now() < deadline, "brief group did not arrive");
            std::thread::sleep(Duration::from_millis(2));
        }
        while viewer.snapshot().debug.get_group("brief").is_some() {
            assert!(
                Instant::now() < deadline,
                "expired group was not removed while paused"
            );
            std::thread::sleep(Duration::from_millis(2));
        }
    }

    #[test]
    fn frame_counters_separate_coalescing_from_locked_drops() {
        use rocketsim::{Arena, GameMode, Vis};

        // Stop the sender, so only this test thread touches the pending slot.
        let mut vis = NetVis::connect("127.0.0.1:0");
        vis.publisher.stop.store(true, Ordering::Relaxed);
        vis.sender.take().unwrap().join().unwrap();
        let state = Arena::new(GameMode::TheVoid).get_arena_state();

        let slot = vis.publisher.slot.clone();
        {
            let _held = slot.lock().unwrap();
            vis.update(&state, 1.0 / 120.0);
        }
        // The next tick fills the slot. Each later tick replaces it unsent.
        for _ in 0..3 {
            vis.update(&state, 1.0 / 120.0);
        }

        let diagnostics = vis.diagnostics();
        assert!(!diagnostics.connected);
        assert_eq!(diagnostics.frames_published, 4);
        assert_eq!(diagnostics.frames_dropped, 1);
        assert_eq!(diagnostics.frames_coalesced, 2);
        assert_eq!(diagnostics.frames_sent, 0);
        assert!(vis.publisher.slot.lock().unwrap().is_some());
    }

    #[test]
    fn diagnostics_report_connection_errors_and_frame_delivery() {
        use rocketsim::{Arena, GameMode, Vis};

        // Reserve and release a port, so the first sender attempts are refused.
        let probe = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = probe.local_addr().unwrap();
        drop(probe);
        let mut vis = NetVis::connect(&addr.to_string());

        let error_deadline = Instant::now() + Duration::from_secs(3);
        loop {
            let diagnostics = vis.diagnostics();
            if diagnostics.connect_failures > 0 {
                let error = diagnostics.last_error.expect("connect error");
                assert_eq!(error.kind, SenderErrorKind::Connection);
                assert!(error.message.contains(&addr.to_string()));
                break;
            }
            assert!(Instant::now() < error_deadline, "no connect error reported");
            std::thread::sleep(Duration::from_millis(5));
        }

        // The sender recovers, but the error is history until it is cleared.
        let viewer = ViewerListener::try_bind(&addr.to_string()).unwrap();
        let state = Arena::new(GameMode::TheVoid).get_arena_state();
        let send_deadline = Instant::now() + Duration::from_secs(8);
        loop {
            vis.update(&state, 1.0 / 120.0);
            let diagnostics = vis.diagnostics();
            if diagnostics.frames_sent > 0 {
                assert!(diagnostics.last_error.is_some(), "error cleared too early");
                assert!(diagnostics.frames_published >= diagnostics.frames_sent);
                break;
            }
            assert!(Instant::now() < send_deadline, "no frame was delivered");
            std::thread::sleep(Duration::from_millis(1));
        }
        vis.clear_last_error();
        assert!(vis.diagnostics().last_error.is_none());
        let deadline = Instant::now() + Duration::from_secs(2);
        while !viewer.send_controls(ControlMsg::new(0, rocketsim::CarControls::default(), 0, 1)) {
            assert!(Instant::now() < deadline, "viewer did not accept controls");
            std::thread::sleep(Duration::from_millis(2));
        }
        let deadline = Instant::now() + Duration::from_secs(2);
        while vis.latest_controls().is_none() {
            assert!(Instant::now() < deadline, "controls did not arrive");
            std::thread::sleep(Duration::from_millis(2));
        }
        drop(viewer);
        let deadline = Instant::now() + Duration::from_secs(2);
        while vis.connected() || vis.latest_controls().is_some() {
            assert!(
                Instant::now() < deadline,
                "disconnect did not clear controls"
            );
            std::thread::sleep(Duration::from_millis(2));
        }
        assert!(vis.latest_controls().is_none());
        assert_eq!(vis.take_actions(), 0);
    }
}
