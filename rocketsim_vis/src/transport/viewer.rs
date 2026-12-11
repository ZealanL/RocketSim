//! Accept simulation connections and retain their latest viewer state.
//!
//! A listener accepts one simulation at a time. It stores the latest frame,
//! canonical scene metadata, and retained debug scene. A slow viewer can miss
//! physics frames. Retained scene transfers are applied atomically. A new
//! connection starts a new generation and resets its session state.
//!
//! Use this module to build a viewer. Simulation applications normally use
//! [`crate::ArenaVisExt`] instead.
//!
//! # Receive frames and return controls on one connection
//!
//! Bind a listener, attach an arena to its address, and use the generation from
//! [`ViewerListener::snapshot`] when you send controls.
//!
//! ```
//! use std::{
//!     thread,
//!     time::{Duration, Instant},
//! };
//!
//! use rocketsim::{Arena, CarBodyConfig, CarControls, GameMode, Team};
//! use rocketsim_vis::{ArenaVisExt, proto::ControlMsg, transport::viewer::ViewerListener};
//!
//! let listener = ViewerListener::try_bind("127.0.0.1:0")?;
//! let mut arena = Arena::new(GameMode::TheVoid);
//! let car = arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
//! arena.try_set_net_vis(Some(&listener.local_addr().to_string()))?;
//! let deadline = Instant::now() + Duration::from_secs(5);
//! let snapshot = loop {
//!     arena.step_tick();
//!     let snapshot = listener.snapshot();
//!     if snapshot.frame.is_some() {
//!         break snapshot;
//!     }
//!     assert!(Instant::now() < deadline, "no frame received");
//!     thread::sleep(Duration::from_millis(2));
//! };
//! let controls = CarControls::default().with_throttle(1.0);
//! assert!(listener.send_controls_for_generation(
//!     snapshot.generation,
//!     ControlMsg::new(car as u32, controls, 0, 1),
//! ));
//! # Ok::<(), std::io::Error>(())
//! ```
//!
//! The listener rejects extra connections while one simulation is active.
//! The generation changes on connect and disconnect. This protocol has no
//! authentication or encryption. Use non-loopback addresses only on trusted
//! networks.

use std::{
    io::Read,
    net::{SocketAddr, TcpListener, TcpStream},
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    thread::JoinHandle,
    time::Duration,
};

use super::socket::OutgoingBuffer;
use crate::{
    debug::{DebugScene, Lifetime},
    proto::{
        CarNameDecl, ControlMsg, CustomActionDecl, MAX_CUSTOM_ACTIONS, SceneMetadata, SimMsg,
        ViewerOptions, VisFrame, decode_sim, encode_control,
    },
    sync::{ChunkAssembler, SyncError, ValidatedDebugSync, apply_sync},
};

/// Connection state for a viewer listener.
#[derive(Clone, Debug)]
pub enum ConnStatus {
    /// No simulation is connected. The listener continues to accept connections.
    Waiting,
    /// A simulation is connected.
    Connected {
        /// Simulation peer address.
        addr: String,
    },
}

/// Consistent view of the listener state at one point in time.
///
/// `frame`, `scene`, and `debug` come from one session lock. The frame does not
/// contain scene metadata. The scene is canonical and is not changed by debug
/// lifetime filtering. The debug scene is filtered against the same frame.
#[derive(Clone, Debug)]
pub struct ViewerSnapshot {
    /// Current connection generation. It changes on connect and disconnect.
    pub generation: u64,
    /// Current connection state.
    pub status: ConnStatus,
    /// Latest physics frame, if one has arrived in this session.
    pub frame: Option<Arc<VisFrame>>,
    /// Canonical scene metadata received in the session.
    pub scene: Option<Arc<SceneMetadata>>,
    /// Retained scene filtered against this snapshot's frame and time.
    pub debug: Arc<DebugScene>,
    /// Custom actions declared by the simulation for this session.
    pub custom_actions: Arc<CustomActionDecl>,
    /// Optional car name tags declared for this session.
    pub car_names: Arc<CarNameDecl>,
    /// Viewer options from the simulation for this session.
    ///
    /// A new connection resets this value to the default and changes the
    /// snapshot generation. Keep the generation with the options and do not
    /// apply a camera command from a different connection.
    pub viewer_options: ViewerOptions,
    /// Total frames decoded since this listener started.
    pub received: u64,
    /// Retained-scene transfers applied in this session.
    pub debug_transfers: u64,
}

struct DisplayCache {
    revision: u64,
    tick: u64,
    has_frame: bool,
    checked_at_ms: u64,
    valid_until_tick: Option<u64>,
    valid_until_ms: Option<u64>,
    scene: Arc<DebugScene>,
}

struct ClientSession {
    generation: u64,
    status: ConnStatus,
    frame: Option<Arc<VisFrame>>,
    scene: Option<Arc<SceneMetadata>>,
    debug: Arc<DebugScene>,
    debug_transfers: u64,
    controls: Option<ControlMsg>,
    pending_buttons: u8,
    pending_custom_presses: u64,
    custom_actions: Arc<CustomActionDecl>,
    car_names: Arc<CarNameDecl>,
    viewer_options: ViewerOptions,
    received: u64,
    display_cache: Option<DisplayCache>,
}

impl ClientSession {
    fn new() -> Self {
        Self {
            generation: 0,
            status: ConnStatus::Waiting,
            frame: None,
            scene: None,
            debug: Arc::new(DebugScene::empty()),
            debug_transfers: 0,
            controls: None,
            pending_buttons: 0,
            pending_custom_presses: 0,
            custom_actions: Arc::new(CustomActionDecl::empty()),
            car_names: Arc::new(CarNameDecl::empty()),
            viewer_options: ViewerOptions::default(),
            received: 0,
            display_cache: None,
        }
    }

    fn reset(&mut self, status: ConnStatus) {
        self.generation = self.generation.wrapping_add(1);
        self.status = status;
        self.frame = None;
        self.scene = None;
        self.debug = Arc::new(DebugScene::empty());
        self.debug_transfers = 0;
        self.controls = None;
        self.pending_buttons = 0;
        self.pending_custom_presses = 0;
        self.custom_actions = Arc::new(CustomActionDecl::empty());
        self.car_names = Arc::new(CarNameDecl::empty());
        self.viewer_options = ViewerOptions::default();
        self.display_cache = None;
    }
}

fn now_ms() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis()
        .min(u64::MAX as u128) as u64
}

fn display_debug_scene(session: &mut ClientSession, now_ms: u64) -> Arc<DebugScene> {
    let has_frame = session.frame.is_some();
    let tick = session.frame.as_ref().map_or(0, |frame| frame.debug_tick);
    if let Some(cache) = &session.display_cache
        && cache.revision == session.debug.revision
        && tick >= cache.tick
        && cache
            .valid_until_tick
            .is_none_or(|deadline| tick < deadline)
        && cache.has_frame == has_frame
        && now_ms >= cache.checked_at_ms
        && cache
            .valid_until_ms
            .is_none_or(|deadline| now_ms < deadline)
    {
        return cache.scene.clone();
    }

    let visible = |group: &crate::debug::DebugGroup| match group.lifetime {
        Lifetime::Persistent => true,
        Lifetime::Frame => {
            has_frame
                && group
                    .expires_tick
                    .is_some_and(|deadline| tick >= deadline.saturating_sub(1) && tick < deadline)
        }
        Lifetime::Ticks(_) => group.expires_tick.is_none_or(|deadline| tick < deadline),
        Lifetime::Seconds(_) => group.expires_at_ms.is_none_or(|deadline| now_ms < deadline),
    };
    let mut next_expiry = None;
    let mut next_tick = None;
    let mut filtered = false;
    for group in session.debug.groups.values() {
        filtered |= !visible(group);
        let tick_deadline = match group.lifetime {
            Lifetime::Frame => group.expires_tick.map(|deadline| {
                let start = deadline.saturating_sub(1);
                if tick < start { start } else { deadline }
            }),
            Lifetime::Ticks(_) => group.expires_tick,
            _ => None,
        };
        if let Some(deadline) = tick_deadline.filter(|deadline| *deadline > tick) {
            next_tick = Some(next_tick.map_or(deadline, |current: u64| current.min(deadline)));
        }
        if let Some(deadline) = group.expires_at_ms.filter(|deadline| *deadline > now_ms) {
            next_expiry = Some(next_expiry.map_or(deadline, |current: u64| current.min(deadline)));
        }
    }
    let scene = if filtered {
        Arc::new(DebugScene {
            groups: session
                .debug
                .groups
                .iter()
                .filter(|(_, group)| visible(group))
                .map(|(name, group)| (name.clone(), group.clone()))
                .collect(),
            meshes: session.debug.meshes.clone(),
            textures: session.debug.textures.clone(),
            revision: session.debug.revision,
        })
    } else {
        session.debug.clone()
    };
    session.display_cache = Some(DisplayCache {
        revision: session.debug.revision,
        tick,
        has_frame,
        checked_at_ms: now_ms,
        valid_until_tick: next_tick,
        valid_until_ms: next_expiry,
        scene: scene.clone(),
    });
    scene
}

/// Viewer-side TCP listener for frames, controls, and retained scene data.
pub struct ViewerListener {
    session: Arc<Mutex<ClientSession>>,
    local_addr: SocketAddr,
    stop: Arc<AtomicBool>,
    worker: Option<JoinHandle<()>>,
}

impl ViewerListener {
    /// Bind a listener and start its receiver thread.
    ///
    /// Use port `0` to select an available port. Use [`Self::try_bind`] to
    /// handle bind and socket setup errors.
    ///
    /// # Panics
    ///
    /// Panic if binding fails or the operating system cannot create the worker.
    pub fn bind(addr: &str) -> Self {
        Self::try_bind(addr)
            .unwrap_or_else(|error| panic!("rocketsim-viewer: cannot listen on {addr} ({error})"))
    }

    /// Bind a listener and start its receiver thread.
    ///
    /// Use port `0` to select an available port, then read the selected address
    /// with [`Self::local_addr`]. Use non-loopback listeners only on trusted
    /// networks.
    ///
    /// # Errors
    ///
    /// Return bind, address-resolution, or socket setup errors.
    ///
    /// # Panics
    ///
    /// Panic if the operating system cannot create the receiver thread.
    pub fn try_bind(addr: &str) -> std::io::Result<Self> {
        let listener = TcpListener::bind(addr)?;
        listener.set_nonblocking(true)?;
        let local_addr = listener.local_addr()?;
        let session = Arc::new(Mutex::new(ClientSession::new()));
        let stop = Arc::new(AtomicBool::new(false));
        let worker = {
            let (session, stop) = (session.clone(), stop.clone());
            std::thread::spawn(move || accept_loop(listener, &session, &stop))
        };
        Ok(Self {
            session,
            local_addr,
            stop,
            worker: Some(worker),
        })
    }

    /// Return one consistent snapshot of the current listener state.
    pub fn snapshot(&self) -> ViewerSnapshot {
        self.session
            .lock()
            .map(|mut session| {
                let debug = display_debug_scene(&mut session, now_ms());
                ViewerSnapshot {
                    generation: session.generation,
                    status: session.status.clone(),
                    frame: session.frame.clone(),
                    scene: session.scene.clone(),
                    debug,
                    custom_actions: session.custom_actions.clone(),
                    car_names: session.car_names.clone(),
                    viewer_options: session.viewer_options,
                    received: session.received,
                    debug_transfers: session.debug_transfers,
                }
            })
            .unwrap_or_else(|_| ViewerSnapshot {
                generation: 0,
                status: ConnStatus::Waiting,
                frame: None,
                scene: None,
                debug: Arc::new(DebugScene::empty()),
                custom_actions: Arc::new(CustomActionDecl::empty()),
                car_names: Arc::new(CarNameDecl::empty()),
                viewer_options: ViewerOptions::default(),
                received: 0,
                debug_transfers: 0,
            })
    }

    /// Queue controls for the current connection.
    ///
    /// Return `false` if no simulation is connected. This method combines
    /// action bits and custom action presses with pending requests and replaces
    /// pending analog controls.
    pub fn send_controls(&self, msg: ControlMsg) -> bool {
        let generation = self
            .session
            .lock()
            .map(|session| session.generation)
            .unwrap_or(0);
        self.send_controls_for_generation(generation, msg)
    }

    /// Queue controls only for the specified connection generation.
    ///
    /// Replace pending analog controls and combine action bits and custom
    /// action presses. The method writes the active generation into the
    /// message. Return `true` when the
    /// listener accepts the message. This does not confirm delivery.
    pub fn send_controls_for_generation(&self, generation: u64, mut msg: ControlMsg) -> bool {
        let Ok(mut session) = self.session.lock() else {
            return false;
        };
        if session.generation != generation
            || !matches!(session.status, ConnStatus::Connected { .. })
        {
            return false;
        }
        session.pending_buttons |= msg.buttons & 7;
        msg.buttons = 0;
        session.pending_custom_presses |= msg.custom_presses;
        msg.custom_presses = 0;
        msg.generation = generation;
        session.controls = Some(msg);
        true
    }

    /// Queue one custom action press for the current connection.
    ///
    /// The index refers to the declaration in [`ViewerSnapshot::custom_actions`].
    /// Presses accumulate until the next control message is sent. Calls with
    /// an out-of-range index or with no connected simulation are ignored.
    /// This does not confirm delivery.
    pub fn queue_custom_press(&self, index: usize) -> bool {
        let generation = self
            .session
            .lock()
            .map(|session| session.generation)
            .unwrap_or(0);
        self.queue_custom_press_for_generation(generation, index)
    }

    /// Queue one custom action press only for the specified generation.
    ///
    /// The generation check and the press merge use one session lock. Return
    /// `false` for an out-of-range index, a stale generation, or no connected
    /// simulation. Presses accumulate until the next control message is sent.
    /// This does not confirm delivery.
    pub fn queue_custom_press_for_generation(&self, generation: u64, index: usize) -> bool {
        if index >= MAX_CUSTOM_ACTIONS {
            return false;
        }
        self.session
            .lock()
            .map(|mut session| {
                if session.generation != generation
                    || !matches!(session.status, ConnStatus::Connected { .. })
                {
                    return false;
                }
                session.pending_custom_presses |= 1u64 << index;
                true
            })
            .unwrap_or(false)
    }

    /// Return the address bound by this listener.
    pub fn local_addr(&self) -> SocketAddr {
        self.local_addr
    }

    /// Stop the listener thread.
    ///
    /// This method runs automatically when the listener is dropped.
    pub fn shutdown(&mut self) {
        self.stop.store(true, Ordering::Release);
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }
}

impl Drop for ViewerListener {
    fn drop(&mut self) {
        self.shutdown();
    }
}

fn accept_loop(listener: TcpListener, session: &Mutex<ClientSession>, stop: &AtomicBool) {
    while !stop.load(Ordering::Acquire) {
        match listener.accept() {
            Ok((stream, _)) => {
                let peer = stream
                    .peer_addr()
                    .map(|address| address.to_string())
                    .unwrap_or_default();
                if let Ok(mut current) = session.lock() {
                    current.reset(ConnStatus::Connected { addr: peer.clone() });
                }
                pump(stream, &listener, session, stop, &peer);
                if let Ok(mut current) = session.lock() {
                    current.reset(ConnStatus::Waiting);
                }
            }
            Err(error)
                if error.kind() == std::io::ErrorKind::WouldBlock
                    || error.kind() == std::io::ErrorKind::TimedOut =>
            {
                std::thread::sleep(Duration::from_millis(20));
            }
            Err(_) => {
                std::thread::sleep(Duration::from_millis(50));
            }
        }
    }
}

fn apply_transfer(
    session: &Mutex<ClientSession>,
    message: ValidatedDebugSync,
) -> Result<(), SyncError> {
    // Only this listener worker replaces the canonical scene.
    let previous = session
        .lock()
        .map_err(|_| SyncError::Poisoned)?
        .debug
        .clone();
    let next = Arc::new(apply_sync(&previous, message)?);
    let mut current = session.lock().map_err(|_| SyncError::Poisoned)?;
    current.debug = next;
    current.debug_transfers = current.debug_transfers.wrapping_add(1);
    current.display_cache = None;
    Ok(())
}

fn pump(
    mut stream: TcpStream,
    listener: &TcpListener,
    session: &Mutex<ClientSession>,
    stop: &AtomicBool,
    peer: &str,
) {
    if stream.set_nonblocking(true).is_err() {
        return;
    }
    let mut input = Vec::new();
    let mut chunk = [0u8; 65536];
    let mut output = OutgoingBuffer::default();
    let mut assembler = ChunkAssembler::default();
    loop {
        if stop.load(Ordering::Acquire) {
            let _ = stream.shutdown(std::net::Shutdown::Both);
            return;
        }
        // Use the original nonblocking listener. A cloned-listener accept worker
        // can block its shutdown join on Windows. Bound rejection work so active
        // traffic and shutdown do not wait for the connection backlog to drain.
        for _ in 0..8 {
            if stop.load(Ordering::Acquire) {
                return;
            }
            match listener.accept() {
                Ok((extra, _)) => {
                    drop(extra);
                }
                Err(error) if error.kind() == std::io::ErrorKind::Interrupted => continue,
                Err(error) if error.kind() == std::io::ErrorKind::WouldBlock => break,
                Err(_) => {
                    break;
                }
            }
        }
        if !output.is_empty() && output.flush(&mut stream).is_err() {
            return;
        }
        if output.is_empty() {
            let next = session.lock().ok().and_then(|mut state| {
                state.controls.take().map(|mut msg| {
                    msg.generation = state.generation;
                    msg.buttons = state.pending_buttons;
                    state.pending_buttons = 0;
                    msg.custom_presses = state.pending_custom_presses;
                    state.pending_custom_presses = 0;
                    msg
                })
            });
            if let Some(message) = next {
                output.queue(encode_control(&message));
                continue;
            }
        }
        match stream.read(&mut chunk) {
            Ok(0) => return,
            Ok(count) => {
                input.extend_from_slice(&chunk[..count]);
                loop {
                    match decode_sim(&input) {
                        Ok(Some((message, consumed))) => {
                            match message {
                                SimMsg::Frame(mut frame) => {
                                    let metadata = frame.scene.take().map(Arc::new);
                                    if let Ok(mut state) = session.lock() {
                                        if let Some(metadata) = metadata {
                                            state.scene = Some(metadata);
                                        }
                                        state.frame = Some(Arc::new(frame));
                                        state.received = state.received.wrapping_add(1);
                                    }
                                }
                                SimMsg::DebugChunk(chunk) => match assembler.push(chunk) {
                                    Ok(Some(message)) => {
                                        if let Err(error) = apply_transfer(session, message) {
                                            eprintln!(
                                                "rocketsim-viewer: closing invalid debug stream from {peer}: {error}"
                                            );
                                            return;
                                        }
                                    }
                                    Ok(None) => {}
                                    Err(error) => {
                                        eprintln!(
                                            "rocketsim-viewer: closing invalid debug stream from {peer}: {error}"
                                        );
                                        return;
                                    }
                                },
                                SimMsg::CustomActions(decl) => {
                                    if let Ok(mut state) = session.lock()
                                        && decl.rev >= state.custom_actions.rev
                                    {
                                        state.custom_actions = Arc::new(decl);
                                    }
                                }
                                SimMsg::CarNames(names) => {
                                    if let Ok(mut state) = session.lock()
                                        && names.rev >= state.car_names.rev
                                    {
                                        state.car_names = Arc::new(names);
                                    }
                                }
                                SimMsg::ViewerOptions(options) => {
                                    if let Ok(mut state) = session.lock() {
                                        state.viewer_options = options;
                                    }
                                }
                            }
                            input.drain(..consumed);
                        }
                        Ok(None) => break,
                        Err(error) => {
                            eprintln!(
                                "rocketsim-viewer: closing invalid sim stream from {peer}: {error}"
                            );
                            return;
                        }
                    }
                }
                if input.len() > crate::proto::MAX_SIM_MSG_BYTES + 4 {
                    return;
                }
            }
            Err(error)
                if error.kind() == std::io::ErrorKind::WouldBlock
                    || error.kind() == std::io::ErrorKind::Interrupted => {}
            Err(_) => {
                return;
            }
        }
        std::thread::sleep(Duration::from_millis(1));
    }
}

#[cfg(test)]
mod tests {
    use std::{
        io::{Read, Write},
        net::TcpStream,
        time::Instant,
    };

    use super::*;
    use crate::proto::{DebugSyncMsg, encode_debug_sync, encode_sim};

    #[test]
    fn display_cache_expires_by_time_and_keeps_canonical_scene() {
        use crate::debug::{DebugGroup, DrawList, GroupOptions};

        let mut group = DebugGroup::new(
            "temporary",
            DrawList::new(),
            GroupOptions::default().lifetime(Lifetime::Seconds(1.0)),
        )
        .unwrap();
        group.expires_at_ms = Some(1080);
        let mut debug = DebugScene::empty();
        debug.groups.insert("temporary".into(), Arc::new(group));
        debug.groups.insert(
            "persistent".into(),
            Arc::new(
                DebugGroup::new("persistent", DrawList::new(), GroupOptions::default()).unwrap(),
            ),
        );
        debug.revision = 7;
        let scene = Arc::new(SceneMetadata::empty(rocketsim::GameMode::TheVoid));
        let mut session = ClientSession::new();
        session.debug = Arc::new(debug);
        session.scene = Some(scene.clone());
        let first = display_debug_scene(&mut session, 1000);
        let second = display_debug_scene(&mut session, 1001);
        assert!(Arc::ptr_eq(&first, &second));
        assert!(first.groups.contains_key("temporary"));
        assert!(session.debug.groups.contains_key("temporary"));
        let expired = display_debug_scene(&mut session, 1100);
        assert!(!expired.groups.contains_key("temporary"));
        assert!(expired.groups.contains_key("persistent"));
        assert!(session.debug.groups.contains_key("temporary"));
        assert!(Arc::ptr_eq(session.scene.as_ref().unwrap(), &scene));

        let patch = DebugSyncMsg::Delta(crate::proto::DebugDelta {
            group_patches: vec![crate::proto::DebugGroupPatch {
                name: "temporary".into(),
                visible: true,
                anchor: crate::debug::Anchor::World,
                transform: crate::debug::GroupTransform::identity(),
                lifetime: Lifetime::Seconds(1.0),
                expires_tick: None,
                expires_at_ms: Some(2100),
                revision: 2,
            }],
            rev: 8,
            ..Default::default()
        });
        let message = ValidatedDebugSync::decode(&encode_debug_sync(&patch).unwrap()).unwrap();
        let shared = Mutex::new(session);
        apply_transfer(&shared, message).unwrap();
        let mut session = shared.into_inner().unwrap();
        let patched_view = display_debug_scene(&mut session, 1100);
        assert!(patched_view.groups.contains_key("temporary"));
        assert!(Arc::ptr_eq(&patched_view, &session.debug));

        let arena = rocketsim::Arena::new(rocketsim::GameMode::TheVoid);
        let mut frame = VisFrame::new(arena.get_arena_state(), 1.0 / 120.0);
        frame.debug_tick = 1;
        session.frame = Some(Arc::new(frame));
        let first_tick = display_debug_scene(&mut session, 1100);
        assert!(Arc::ptr_eq(&first_tick, &session.debug));
        Arc::make_mut(session.frame.as_mut().unwrap()).debug_tick = 2;
        let next_tick = display_debug_scene(&mut session, 1100);
        assert!(Arc::ptr_eq(&next_tick, &session.debug));

        let mut frame_group = DebugGroup::new(
            "frame",
            DrawList::new(),
            GroupOptions::default().lifetime(Lifetime::Frame),
        )
        .unwrap();
        frame_group.expires_tick = Some(4);
        let canonical = Arc::make_mut(&mut session.debug);
        canonical
            .groups
            .insert("frame".into(), Arc::new(frame_group));
        canonical.revision += 1;
        let before_frame = display_debug_scene(&mut session, 1100);
        assert!(!before_frame.groups.contains_key("frame"));
        Arc::make_mut(session.frame.as_mut().unwrap()).debug_tick = 3;
        assert!(
            display_debug_scene(&mut session, 1100)
                .groups
                .contains_key("frame")
        );
        Arc::make_mut(session.frame.as_mut().unwrap()).debug_tick = 4;
        assert!(
            !display_debug_scene(&mut session, 1100)
                .groups
                .contains_key("frame")
        );
        Arc::make_mut(session.frame.as_mut().unwrap()).debug_tick = 3;
        assert!(
            display_debug_scene(&mut session, 1100)
                .groups
                .contains_key("frame")
        );
        assert!(
            !display_debug_scene(&mut session, 2200)
                .groups
                .contains_key("temporary")
        );
        assert!(
            display_debug_scene(&mut session, 1100)
                .groups
                .contains_key("temporary")
        );
    }

    #[test]
    fn listener_stores_latest_frame_and_scene() {
        let listener = ViewerListener::try_bind("127.0.0.1:0").unwrap();
        let mut stream = TcpStream::connect(listener.local_addr()).unwrap();
        let arena = rocketsim::Arena::new(rocketsim::GameMode::TheVoid);
        let mut frame = VisFrame::new(arena.get_arena_state(), 1.0 / 120.0);
        frame.scene = Some(SceneMetadata::empty(rocketsim::GameMode::TheVoid));
        stream
            .write_all(&encode_sim(&SimMsg::Frame(frame)))
            .unwrap();
        let deadline = Instant::now() + Duration::from_secs(2);
        loop {
            let snapshot = listener.snapshot();
            if let Some(frame) = &snapshot.frame {
                assert!(snapshot.scene.is_some());
                assert!(frame.scene.is_none());
                assert_eq!(snapshot.received, 1);
                break;
            }
            assert!(Instant::now() < deadline, "frame was not received");
            std::thread::sleep(Duration::from_millis(2));
        }
    }

    #[test]
    fn controls_keep_action_pulses_and_reject_stale_generations() {
        let listener = ViewerListener::try_bind("127.0.0.1:0").unwrap();
        let mut stream = TcpStream::connect(listener.local_addr()).unwrap();
        let deadline = Instant::now() + Duration::from_secs(2);
        let generation = loop {
            let snapshot = listener.snapshot();
            if matches!(snapshot.status, ConnStatus::Connected { .. }) {
                break snapshot.generation;
            }
            assert!(Instant::now() < deadline, "connection was not accepted");
            std::thread::sleep(Duration::from_millis(2));
        };
        assert!(listener.send_controls_for_generation(
            generation,
            ControlMsg::new(0, rocketsim::CarControls::default(), 1, 1),
        ));
        assert!(listener.send_controls_for_generation(
            generation,
            ControlMsg::new(0, rocketsim::CarControls::default(), 4, 2),
        ));
        stream
            .set_read_timeout(Some(Duration::from_secs(2)))
            .unwrap();
        let mut bytes = [0u8; 1024];
        let count = stream.read(&mut bytes).unwrap();
        let (message, _) = crate::proto::decode_control(&bytes[..count])
            .unwrap()
            .unwrap();
        assert_eq!(message.generation, generation);
        assert_eq!(message.buttons, 5);
        drop(stream);
        let deadline = Instant::now() + Duration::from_secs(2);
        loop {
            let snapshot = listener.snapshot();
            if snapshot.generation > generation && matches!(snapshot.status, ConnStatus::Waiting) {
                assert!(snapshot.frame.is_none());
                assert!(snapshot.scene.is_none());
                assert!(!listener.send_controls_for_generation(
                    generation,
                    ControlMsg::new(0, rocketsim::CarControls::default(), 7, 3),
                ));
                break;
            }
            assert!(Instant::now() < deadline, "disconnect was not observed");
            std::thread::sleep(Duration::from_millis(2));
        }

        // A reconnected generation gates custom presses the same way.
        let mut stream = TcpStream::connect(listener.local_addr()).unwrap();
        let deadline = Instant::now() + Duration::from_secs(2);
        let generation = loop {
            let snapshot = listener.snapshot();
            if matches!(snapshot.status, ConnStatus::Connected { .. }) {
                break snapshot.generation;
            }
            assert!(Instant::now() < deadline, "connection was not accepted");
            std::thread::sleep(Duration::from_millis(2));
        };
        assert!(listener.queue_custom_press_for_generation(generation, 2));
        assert!(!listener.queue_custom_press_for_generation(generation.wrapping_add(1), 3));
        assert!(listener.send_controls_for_generation(
            generation,
            ControlMsg::new(0, rocketsim::CarControls::default(), 0, 1),
        ));
        stream
            .set_read_timeout(Some(Duration::from_secs(2)))
            .unwrap();
        let mut bytes = [0u8; 1024];
        let count = stream.read(&mut bytes).unwrap();
        let (message, _) = crate::proto::decode_control(&bytes[..count])
            .unwrap()
            .unwrap();
        assert_eq!(message.generation, generation);
        assert_eq!(message.custom_presses, 1 << 2);
        drop(stream);
        let deadline = Instant::now() + Duration::from_secs(2);
        loop {
            let snapshot = listener.snapshot();
            if snapshot.generation > generation {
                assert!(!listener.queue_custom_press_for_generation(generation, 0));
                break;
            }
            assert!(Instant::now() < deadline, "disconnect was not observed");
            std::thread::sleep(Duration::from_millis(2));
        }
    }

    #[test]
    fn competing_connections_are_rejected_without_blocking_traffic_or_reconnect() {
        let listener = ViewerListener::try_bind("127.0.0.1:0").unwrap();
        let mut owner = TcpStream::connect(listener.local_addr()).unwrap();
        let deadline = Instant::now() + Duration::from_secs(2);
        while !matches!(listener.snapshot().status, ConnStatus::Connected { .. }) {
            assert!(Instant::now() < deadline, "owner was not accepted");
            std::thread::sleep(Duration::from_millis(2));
        }
        let generation = listener.snapshot().generation;
        let extras: Vec<_> = (0..12)
            .map(|_| {
                TcpStream::connect_timeout(&listener.local_addr(), Duration::from_secs(2)).unwrap()
            })
            .collect();
        for mut extra in extras {
            extra
                .set_read_timeout(Some(Duration::from_secs(2)))
                .unwrap();
            let mut byte = [0u8; 1];
            match extra.read(&mut byte) {
                Ok(0) => {}
                Err(error)
                    if matches!(
                        error.kind(),
                        std::io::ErrorKind::ConnectionReset | std::io::ErrorKind::ConnectionAborted
                    ) => {}
                result => panic!("extra connection was not closed: {result:?}"),
            }
        }
        assert_eq!(listener.snapshot().generation, generation);
        let arena = rocketsim::Arena::new(rocketsim::GameMode::TheVoid);
        let frame = encode_sim(&SimMsg::Frame(VisFrame::new(
            arena.get_arena_state(),
            1.0 / 120.0,
        )));
        owner.write_all(&frame).unwrap();
        let deadline = Instant::now() + Duration::from_secs(2);
        while listener.snapshot().frame.is_none() {
            assert!(Instant::now() < deadline, "owner traffic did not arrive");
            std::thread::sleep(Duration::from_millis(2));
        }
        drop(owner);
        let deadline = Instant::now() + Duration::from_secs(2);
        while !matches!(listener.snapshot().status, ConnStatus::Waiting) {
            assert!(
                Instant::now() < deadline,
                "owner disconnect was not observed"
            );
            std::thread::sleep(Duration::from_millis(2));
        }
        let mut replacement = TcpStream::connect(listener.local_addr()).unwrap();
        replacement.write_all(&frame).unwrap();
        let deadline = Instant::now() + Duration::from_secs(2);
        loop {
            let snapshot = listener.snapshot();
            if snapshot.frame.is_some() {
                assert!(snapshot.generation > generation);
                break;
            }
            assert!(
                Instant::now() < deadline,
                "replacement traffic did not arrive"
            );
            std::thread::sleep(Duration::from_millis(2));
        }
    }

    #[test]
    fn shutdown_with_stalled_peer_is_bounded() {
        let mut listener = ViewerListener::try_bind("127.0.0.1:0").unwrap();
        let mut peer = TcpStream::connect(listener.local_addr()).unwrap();
        peer.write_all(&[0x20, 0x00]).unwrap();
        let deadline = Instant::now() + Duration::from_secs(2);
        while !matches!(listener.snapshot().status, ConnStatus::Connected { .. }) {
            assert!(Instant::now() < deadline, "stalled peer was not accepted");
            std::thread::sleep(Duration::from_millis(2));
        }
        let (done, finished) = std::sync::mpsc::channel();
        let worker = std::thread::spawn(move || {
            listener.shutdown();
            done.send(()).unwrap();
        });
        finished
            .recv_timeout(Duration::from_secs(2))
            .expect("listener shutdown blocked with an active peer");
        worker.join().unwrap();
    }
}
