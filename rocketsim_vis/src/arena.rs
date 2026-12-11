//! Attach viewer transport and arena metadata to a RocketSim arena.
//!
//! Import [`ArenaVisExt`] to attach or detach a viewer. This module does not
//! launch a process by itself. Use the crate-level helpers to start a viewer.

use std::{any::Any, io, net::SocketAddr};

use rocketsim::Arena;

use crate::{
    FramePublisher, NetVis,
    proto::{CustomActionDef, SceneMetadata, ViewerCamera},
};

/// Attach a viewer to an [`Arena`] and read its optional input requests.
///
/// The simulation must apply controls, actions, and mutators. This trait does
/// not apply viewer input. Use the fallible methods to handle setup errors.
pub trait ArenaVisExt {
    /// Attach the default viewer or detach the current viewer.
    ///
    /// With `true`, start or reuse the viewer at [`crate::DEFAULT_VIEWER_ADDR`].
    /// With `false`, remove the visualizer and release its process lease.
    ///
    /// # Errors
    ///
    /// Return an error if the address is in use, the viewer cannot start, or
    /// the viewer does not listen within five seconds.
    fn try_set_vis_enabled(&mut self, enabled: bool) -> io::Result<()>;

    /// Attach or detach a viewer and write setup errors to standard error.
    fn set_vis_enabled(&mut self, enabled: bool) {
        if let Err(error) = self.try_set_vis_enabled(enabled) {
            eprintln!("rocketsim_vis: {error}");
        }
    }

    /// Attach to a numeric socket address or detach with `None`.
    ///
    /// This method does not start a viewer or wait for a connection. The sender
    /// retries in the background. A remote address has no authentication or
    /// encryption.
    ///
    /// # Errors
    ///
    /// Return `InvalidInput` for a non-numeric address and `AddrInUse` if
    /// another arena in this process has reserved the address.
    fn try_set_net_vis(&mut self, addr: Option<&str>) -> io::Result<()>;

    /// Attach without starting a viewer and write setup errors to standard error.
    fn set_net_vis(&mut self, addr: Option<&str>) {
        if let Err(error) = self.try_set_net_vis(addr) {
            eprintln!("rocketsim_vis: {error}");
        }
    }

    /// Attach to `addr` without starting a viewer.
    fn set_net_vis_enabled(&mut self, addr: &str) {
        self.set_net_vis(Some(addr));
    }

    /// Remove this arena visualizer.
    fn set_net_vis_disabled(&mut self) {
        self.set_net_vis(None);
    }

    /// Return fresh controls from the attached viewer.
    ///
    /// Return `None` when input is absent, the connection is lost, or input is
    /// more than 250 milliseconds old. Check `car_index` before use. Apply
    /// neutral controls when this returns `None`. The message also carries
    /// [`ControlMsg::spectated_car`](crate::proto::ControlMsg::spectated_car),
    /// the car the viewer is watching.
    fn latest_vis_controls(&self) -> Option<crate::proto::ControlMsg>;

    /// Return the car the viewer is currently spectating.
    ///
    /// Return `Some` index when the viewer follows a car in the manual or
    /// Director camera, or `None` for a free camera or a wide overview. This
    /// value is independent of the driven car and is reported even in
    /// spectate-only mode. It uses the same freshness rule as
    /// [`Self::latest_vis_controls`].
    fn latest_vis_spectated_car(&self) -> Option<u32> {
        self.latest_vis_controls()
            .and_then(|message| message.spectated_car)
    }

    /// Set or clear spectate-only mode for the attached viewer.
    ///
    /// With `true`, the viewer locks local driving. With `false`, local control
    /// returns to the viewer's own setting. While locked, returned controls
    /// have no driving target. This method does not change pending actions,
    /// custom actions, or the camera revision. The latest value survives skipped
    /// physics frames and reconnects.
    ///
    /// # Errors
    ///
    /// Return `NotConnected` when no viewer is attached.
    fn set_vis_spectate_only(&self, spectate_only: bool) -> io::Result<()>;

    /// Request a camera for the attached viewer.
    ///
    /// Each call increases the camera revision, including a call with the same
    /// camera. The viewer applies the latest request once per connection and
    /// revision. The value is retained and reapplied on reconnect. This does
    /// not change spectate-only mode or local camera movement.
    ///
    /// [`ViewerCamera::Follow`] and [`ViewerCamera::Auto`] use a zero-based
    /// arena roster index, as in [`ControlMsg::spectated_car`](crate::proto::ControlMsg::spectated_car).
    /// The viewer waits for that index to appear if the roster is too small.
    ///
    /// # Errors
    ///
    /// Return `NotConnected` when no viewer is attached.
    fn set_vis_camera(&self, camera: ViewerCamera) -> io::Result<()>;

    /// Consume pending action requests from the viewer.
    ///
    /// Bit 0 requests reset, bit 1 requests a dribble, and bit 2 requests a
    /// ball launch. Return `0` when no request is pending. The application
    /// must perform each action.
    fn take_vis_actions(&mut self) -> u8;

    /// Declare custom actions that the viewer shows as rebindable.
    ///
    /// Each action has a stable name, up to two default keyboard keys, and an
    /// optional on-screen button. An action may have a button with no keybind;
    /// both may also be empty, in which case the viewer only lists the name.
    /// The viewer sends the declaration on connect and whenever the set
    /// changes. Presses from keybinds and buttons share one event stream.
    /// Invalid or duplicate names and malformed key or button labels are
    /// rejected.
    ///
    /// # Errors
    ///
    /// Return `NotConnected` when no viewer is attached and `InvalidInput`
    /// when the declaration fails validation.
    fn set_vis_custom_actions(&self, actions: Vec<CustomActionDef>) -> io::Result<()>;

    /// Consume custom actions pressed by the viewer since the last call.
    ///
    /// Return the names declared with [`Self::set_vis_custom_actions`]. An
    /// empty list means no custom action was pressed. The application decides
    /// what each name does.
    fn take_vis_custom_actions(&mut self) -> Vec<String>;

    /// Set optional name tags for cars on the field.
    ///
    /// Pass car index and display name pairs. The viewer draws a tag above
    /// each named car and hides the tag for the car it is spectating. The
    /// declaration is sent on connect and whenever the names change.
    ///
    /// # Errors
    ///
    /// Return `NotConnected` when no viewer is attached and `InvalidInput`
    /// when a name is empty, too long, or a car index repeats.
    fn set_vis_car_names(&self, names: Vec<(usize, String)>) -> io::Result<()>;

    /// Return a shared retained-scene renderer for this arena.
    ///
    /// Return `None` when no [`NetVis`] is attached. Updates remain available
    /// while disconnected or paused. Detaching stops the sender. Cloned handles
    /// continue to refer to the detached scene.
    fn debug_renderer(&self) -> Option<crate::debug::DebugRenderer>;

    /// Return whether the sender currently has a viewer connection.
    fn vis_connected(&self) -> bool;

    /// Return sender diagnostics for the attached viewer.
    ///
    /// Return `None` when no [`NetVis`] is attached. See
    /// [`SenderDiagnostics`](crate::SenderDiagnostics) for the frame counter
    /// semantics, the error lifetime, and error clearing.
    fn vis_diagnostics(&self) -> Option<crate::SenderDiagnostics>;

    /// Clear the last connection or encode error for the attached viewer.
    ///
    /// Do nothing when no viewer is attached. The other diagnostics stay
    /// unchanged. This method does not change the connection.
    fn clear_vis_last_error(&self);
}

fn net_vis(arena: &Arena) -> Option<&NetVis> {
    arena
        .vis
        .as_ref()
        .and_then(|vis| (vis.as_ref() as &dyn Any).downcast_ref::<NetVis>())
}

fn frame_publisher(arena: &Arena) -> Option<&FramePublisher> {
    arena
        .vis
        .as_ref()
        .and_then(|vis| (vis.as_ref() as &dyn Any).downcast_ref::<FramePublisher>())
}

fn detach_vis(arena: &mut Arena) {
    if let Some(publisher) = frame_publisher(arena) {
        publisher.stop();
    }
    arena.vis = None;
}

fn attach(arena: &mut Arena, addr: SocketAddr, launch: bool) -> io::Result<()> {
    if net_vis(arena).is_some_and(|current| current.address().parse() == Ok(addr)) {
        return Ok(());
    }
    if let Some(publisher) = frame_publisher(arena)
        && publisher.is_active()
    {
        if publisher.address().parse() == Ok(addr) {
            return Ok(());
        }
        return Err(io::Error::new(
            io::ErrorKind::AddrInUse,
            format!(
                "another viewer attachment uses this arena; close it before attaching to {addr}"
            ),
        ));
    }
    let metadata = SceneMetadata::try_from_arena(arena)?;
    let lease = crate::launcher::attach(addr, launch)?;
    let mut vis = NetVis::connect(&addr.to_string());
    vis.set_scene_metadata(metadata);
    vis.lease = Some(lease);
    arena.vis = Some(Box::new(vis));
    Ok(())
}

impl ArenaVisExt for Arena {
    fn try_set_vis_enabled(&mut self, enabled: bool) -> io::Result<()> {
        if !enabled {
            detach_vis(self);
            return Ok(());
        }
        if self.is_vis_enabled()
            && !frame_publisher(self).is_some_and(|publisher| !publisher.is_active())
        {
            return Ok(());
        }
        attach(
            self,
            crate::DEFAULT_VIEWER_ADDR
                .parse()
                .expect("default viewer address"),
            true,
        )
    }

    fn try_set_net_vis(&mut self, addr: Option<&str>) -> io::Result<()> {
        let Some(addr) = addr else {
            detach_vis(self);
            return Ok(());
        };
        let addr = addr.parse().map_err(|error| {
            io::Error::new(
                io::ErrorKind::InvalidInput,
                format!("invalid numeric viewer address: {error}"),
            )
        })?;
        attach(self, addr, false)
    }

    fn latest_vis_controls(&self) -> Option<crate::proto::ControlMsg> {
        net_vis(self).and_then(NetVis::latest_controls)
    }

    fn take_vis_actions(&mut self) -> u8 {
        net_vis(self).map_or(0, NetVis::take_actions)
    }

    fn set_vis_spectate_only(&self, spectate_only: bool) -> io::Result<()> {
        let vis = net_vis(self)
            .ok_or_else(|| io::Error::new(io::ErrorKind::NotConnected, "no viewer is attached"))?;
        vis.set_spectate_only(spectate_only);
        Ok(())
    }

    fn set_vis_camera(&self, camera: ViewerCamera) -> io::Result<()> {
        let vis = net_vis(self)
            .ok_or_else(|| io::Error::new(io::ErrorKind::NotConnected, "no viewer is attached"))?;
        vis.set_camera(camera);
        Ok(())
    }

    fn set_vis_custom_actions(&self, actions: Vec<CustomActionDef>) -> io::Result<()> {
        let vis = net_vis(self)
            .ok_or_else(|| io::Error::new(io::ErrorKind::NotConnected, "no viewer is attached"))?;
        vis.set_custom_actions(actions)
            .map_err(|error| io::Error::new(io::ErrorKind::InvalidInput, error.to_string()))
    }

    fn take_vis_custom_actions(&mut self) -> Vec<String> {
        net_vis(self).map_or_else(Vec::new, NetVis::take_named_custom_presses)
    }

    fn set_vis_car_names(&self, names: Vec<(usize, String)>) -> io::Result<()> {
        let vis = net_vis(self)
            .ok_or_else(|| io::Error::new(io::ErrorKind::NotConnected, "no viewer is attached"))?;
        let names = names
            .into_iter()
            .map(|(index, name)| {
                let index = u32::try_from(index).map_err(|_| {
                    io::Error::new(io::ErrorKind::InvalidInput, "car index out of range")
                })?;
                Ok((index, name))
            })
            .collect::<io::Result<Vec<_>>>()?;
        vis.set_car_names(names)
            .map_err(|error| io::Error::new(io::ErrorKind::InvalidInput, error.to_string()))
    }

    fn debug_renderer(&self) -> Option<crate::debug::DebugRenderer> {
        net_vis(self).map(NetVis::debug_renderer)
    }

    fn vis_connected(&self) -> bool {
        net_vis(self).is_some_and(NetVis::connected)
    }

    fn vis_diagnostics(&self) -> Option<crate::SenderDiagnostics> {
        net_vis(self).map(NetVis::diagnostics)
    }

    fn clear_vis_last_error(&self) {
        if let Some(vis) = net_vis(self) {
            vis.clear_last_error();
        }
    }
}

impl SceneMetadata {
    /// Copy collision meshes and the configured ball radius from an arena.
    ///
    /// Convert collision vertices to Unreal units. This operation can allocate
    /// a large buffer. Arena attachment calls it once during setup.
    ///
    /// # Errors
    ///
    /// Return [`io::ErrorKind::NotFound`] when the game mode's collision meshes
    /// are not loaded. Return [`io::ErrorKind::InvalidData`] when the copied
    /// metadata fails [`Self::validate`]. The arena is unchanged on error.
    pub fn try_from_arena(arena: &Arena) -> io::Result<Self> {
        let game_mode = arena.get_arena_state().game_mode();
        let mut meshes = Vec::new();
        for mesh in rocketsim::try_get_arena_collision_mesh_files(game_mode)? {
            let vertices = mesh
                .get_vertices()
                .iter()
                .map(|vertex| (vertex * rocketsim::consts::BT_TO_UU).to_array())
                .collect();
            let indices = mesh
                .get_indices()
                .iter()
                .map(|&index| {
                    u32::try_from(index).map_err(|_| {
                        io::Error::new(
                            io::ErrorKind::InvalidData,
                            "arena mesh index does not fit in u32",
                        )
                    })
                })
                .collect::<io::Result<Vec<_>>>()?;
            meshes.push(crate::proto::MeshData { vertices, indices });
        }
        let metadata = Self {
            game_mode,
            ball_radius: arena.mutator_config().ball_radius,
            meshes,
        };
        if metadata.validate() {
            Ok(metadata)
        } else {
            Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "loaded arena meshes contain invalid data",
            ))
        }
    }

    /// Copy collision meshes and the configured ball radius from an arena.
    ///
    /// This is the infallible compatibility wrapper around
    /// [`Self::try_from_arena`].
    ///
    /// # Panics
    ///
    /// Panic if the game mode's collision meshes are not loaded or the copied
    /// metadata fails [`Self::validate`].
    pub fn from_arena(arena: &Arena) -> Self {
        Self::try_from_arena(arena).unwrap_or_else(|error| panic!("{error}"))
    }
}

#[cfg(test)]
mod tests {
    use std::{
        net::TcpListener,
        time::{Duration, Instant},
    };

    use rocketsim::{Arena, GameMode};

    use super::*;
    use crate::{
        debug::{DebugScene, GroupOptions},
        transport::viewer::ViewerListener,
    };

    #[test]
    fn explicit_connections_retarget_without_launching_and_reject_duplicate_arenas() {
        // An active publisher keeps one attachment; detach stops it.
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let mut publisher_arena = Arena::new(GameMode::TheVoid);
        let publisher = crate::transport::simulation::FramePublisher::new(&addr.to_string());
        publisher_arena.vis = Some(Box::new(publisher.clone()));
        attach(&mut publisher_arena, addr, false).unwrap();
        assert!(publisher.is_active());
        let other_addr: std::net::SocketAddr = "127.0.0.1:9".parse().unwrap();
        assert_eq!(
            attach(&mut publisher_arena, other_addr, false)
                .unwrap_err()
                .kind(),
            io::ErrorKind::AddrInUse
        );
        publisher_arena.set_net_vis(None);
        assert!(!publisher.is_active());
        assert!(!publisher_arena.is_vis_enabled());

        let first = TcpListener::bind("127.0.0.1:0").unwrap();
        let second = TcpListener::bind("127.0.0.1:0").unwrap();
        let first_addr = first.local_addr().unwrap().to_string();
        let second_addr = second.local_addr().unwrap().to_string();
        let mut arena = Arena::new(GameMode::TheVoid);
        let mut other = Arena::new(GameMode::TheVoid);
        arena.try_set_net_vis(Some(&first_addr)).unwrap();
        assert_eq!(net_vis(&arena).unwrap().address(), first_addr);
        arena.try_set_vis_enabled(true).unwrap();
        assert_eq!(net_vis(&arena).unwrap().address(), first_addr);
        assert_eq!(
            other.try_set_net_vis(Some(&first_addr)).unwrap_err().kind(),
            io::ErrorKind::AddrInUse
        );
        other.set_vis_enabled(false);
        assert!(arena.is_vis_enabled());
        arena.try_set_net_vis(Some(&second_addr)).unwrap();
        assert_eq!(net_vis(&arena).unwrap().address(), second_addr);
        other.try_set_net_vis(Some(&first_addr)).unwrap();
        arena.set_vis_enabled(false);
        assert!(other.is_vis_enabled());
    }

    fn wait_for_debug(
        viewer: &ViewerListener,
        deadline: Instant,
        mut predicate: impl FnMut(&DebugScene) -> bool,
    ) {
        loop {
            let snapshot = viewer.snapshot();
            if predicate(&snapshot.debug) {
                return;
            }
            assert!(
                Instant::now() < deadline,
                "retained scene condition not met"
            );
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    fn point_list(x: f32) -> crate::debug::DrawList {
        use crate::debug::{Color, DepthMode, Width};
        let mut list = crate::debug::DrawList::new();
        list.point(
            [x, 0.0, 0.0],
            Color::RED,
            Width::pixels(3.0),
            DepthMode::Test,
        );
        list
    }

    #[test]
    fn retained_deletions_survive_skipped_physics_frames() {
        let viewer = ViewerListener::try_bind("127.0.0.1:0").unwrap();
        let mut arena = Arena::new(GameMode::TheVoid);
        arena
            .try_set_net_vis(Some(&viewer.local_addr().to_string()))
            .unwrap();
        let renderer = arena.debug_renderer().expect("renderer attached");
        for index in 0..5 {
            renderer
                .replace_group(
                    &format!("g{index}"),
                    point_list(index as f32),
                    GroupOptions::default(),
                )
                .unwrap();
        }
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            arena.step_tick();
            if viewer.snapshot().debug.group_count() >= 5 {
                break;
            }
            assert!(
                Instant::now() < deadline,
                "initial full scene did not arrive"
            );
            std::thread::sleep(Duration::from_millis(2));
        }
        for index in 0..5 {
            renderer.clear_group(&format!("g{index}")).unwrap();
        }
        for _ in 0..30 {
            arena.step_tick();
        }
        wait_for_debug(
            &viewer,
            Instant::now() + Duration::from_secs(10),
            DebugScene::is_empty,
        );
        assert!(viewer.snapshot().frame.is_some());
    }

    #[test]
    fn retained_updates_arrive_while_simulation_is_paused() {
        let viewer = ViewerListener::try_bind("127.0.0.1:0").unwrap();
        let mut arena = Arena::new(GameMode::TheVoid);
        arena
            .try_set_net_vis(Some(&viewer.local_addr().to_string()))
            .unwrap();
        let renderer = arena.debug_renderer().expect("renderer attached");
        renderer
            .replace_group("paused", point_list(1.0), GroupOptions::default())
            .unwrap();
        wait_for_debug(&viewer, Instant::now() + Duration::from_secs(10), |scene| {
            scene.get_group("paused").is_some()
        });
        renderer.set_group_visible("paused", false).unwrap();
        wait_for_debug(&viewer, Instant::now() + Duration::from_secs(10), |scene| {
            scene
                .get_group("paused")
                .is_some_and(|group| !group.visible)
        });
        assert!(viewer.snapshot().frame.is_none());
    }

    #[test]
    fn reconnect_sends_clean_full_scene_without_old_deletes() {
        let viewer = ViewerListener::try_bind("127.0.0.1:0").unwrap();
        let addr = viewer.local_addr().to_string();
        let mut arena = Arena::new(GameMode::TheVoid);
        arena.try_set_net_vis(Some(&addr)).unwrap();
        arena
            .debug_renderer()
            .unwrap()
            .replace_group("stale", point_list(0.0), GroupOptions::default())
            .unwrap();
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            arena.step_tick();
            if viewer.snapshot().debug.get_group("stale").is_some() {
                break;
            }
            assert!(Instant::now() < deadline, "first scene did not arrive");
            std::thread::sleep(Duration::from_millis(2));
        }
        let generation = viewer.snapshot().generation;
        arena.set_net_vis(None);
        let deadline = Instant::now() + Duration::from_secs(5);
        while viewer.snapshot().generation <= generation {
            assert!(
                Instant::now() < deadline,
                "viewer did not reset on disconnect"
            );
            std::thread::sleep(Duration::from_millis(5));
        }
        arena.try_set_net_vis(Some(&addr)).unwrap();
        arena
            .debug_renderer()
            .unwrap()
            .replace_group("fresh", point_list(9.0), GroupOptions::default())
            .unwrap();
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            arena.step_tick();
            let snapshot = viewer.snapshot();
            if snapshot.debug.get_group("fresh").is_some() {
                assert!(snapshot.debug.get_group("stale").is_none());
                break;
            }
            assert!(Instant::now() < deadline, "fresh full scene did not arrive");
            std::thread::sleep(Duration::from_millis(2));
        }
    }

    #[test]
    fn arena_receives_controls_and_accumulates_action_pulses() {
        let viewer = ViewerListener::try_bind("127.0.0.1:0").unwrap();
        let mut arena = Arena::new(GameMode::TheVoid);
        arena
            .try_set_net_vis(Some(&viewer.local_addr().to_string()))
            .unwrap();
        arena
            .set_vis_custom_actions(vec![CustomActionDef {
                name: "ping".into(),
                default_keys: vec!["F5".into()],
                button: None,
            }])
            .unwrap();
        let deadline = Instant::now() + Duration::from_secs(3);
        while viewer.snapshot().frame.is_none() {
            arena.step_tick();
            assert!(Instant::now() < deadline, "frame did not arrive");
            std::thread::sleep(Duration::from_millis(2));
        }
        assert!(viewer.send_controls(crate::proto::ControlMsg::new(
            0,
            rocketsim::CarControls::default(),
            1,
            1,
        )));
        assert!(
            viewer.send_controls(
                crate::proto::ControlMsg::new(0, rocketsim::CarControls::default(), 4, 2,)
                    .with_spectated_car(Some(3))
            )
        );
        loop {
            if arena
                .latest_vis_controls()
                .is_some_and(|message| message.seq == 2)
            {
                break;
            }
            assert!(Instant::now() < deadline, "controls did not reach arena");
            std::thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(arena.latest_vis_spectated_car(), Some(3));
        assert_eq!(arena.take_vis_actions(), 5);
        assert_eq!(arena.take_vis_actions(), 0);

        // A following message carries spectate requests, mutators, and a press.
        let message =
            crate::proto::ControlMsg::new(u32::MAX, rocketsim::CarControls::default(), 0b101, 3)
                .with_mutators(crate::proto::MUT_UNLIMITED_BOOST)
                .with_custom_presses(0b1);
        assert!(viewer.send_controls(message));
        let deadline = Instant::now() + Duration::from_secs(3);
        loop {
            if arena
                .latest_vis_controls()
                .is_some_and(|message| message.seq == 3)
            {
                break;
            }
            assert!(Instant::now() < deadline, "controls did not reach arena");
            std::thread::sleep(Duration::from_millis(2));
        }
        let control = arena.latest_vis_controls().unwrap();
        assert_eq!(control.car_index, u32::MAX);
        assert_eq!(control.controls, rocketsim::CarControls::default());
        assert_eq!(arena.take_vis_actions(), 0b101);
        assert_eq!(control.mutators, crate::proto::MUT_UNLIMITED_BOOST);
        assert_eq!(arena.take_vis_custom_actions(), vec!["ping".to_string()]);

        arena.set_vis_enabled(false);
        assert!(!arena.vis_connected());
    }

    #[test]
    fn car_names_arrive_replace_and_survive_reconnect() {
        let reservation = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = reservation.local_addr().unwrap().to_string();
        drop(reservation);
        let viewer = ViewerListener::try_bind(&addr).unwrap();
        let mut arena = Arena::new(GameMode::TheVoid);
        arena.try_set_net_vis(Some(&addr)).unwrap();
        arena
            .set_vis_car_names(vec![(0, "Alice".into()), (1, "Bob".into())])
            .unwrap();

        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            arena.step_tick();
            let snapshot = viewer.snapshot();
            if snapshot.car_names.names.len() == 2 && snapshot.car_names.get(1) == Some("Bob") {
                break;
            }
            assert!(Instant::now() < deadline, "names did not arrive");
            std::thread::sleep(Duration::from_millis(2));
        }

        arena.set_vis_car_names(vec![(2, "Carol".into())]).unwrap();
        loop {
            arena.step_tick();
            let snapshot = viewer.snapshot();
            if snapshot.car_names.names.len() == 1 && snapshot.car_names.get(2) == Some("Carol") {
                break;
            }
            assert!(
                Instant::now() < deadline,
                "replacement names did not arrive"
            );
            std::thread::sleep(Duration::from_millis(2));
        }

        // A new viewer on the same address gets the current names again.
        drop(viewer);
        let reconnect_deadline = Instant::now() + Duration::from_secs(10);
        let viewer = loop {
            match ViewerListener::try_bind(&addr) {
                Ok(listener) => break listener,
                Err(_) => {
                    assert!(Instant::now() < reconnect_deadline, "cannot rebind viewer");
                    std::thread::sleep(Duration::from_millis(20));
                }
            }
        };
        loop {
            arena.step_tick();
            let snapshot = viewer.snapshot();
            if snapshot.car_names.get(2) == Some("Carol") {
                break;
            }
            assert!(
                Instant::now() < reconnect_deadline,
                "names did not arrive after reconnect"
            );
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    #[test]
    fn custom_actions_reach_viewer_and_presses_return_to_arena() {
        let viewer = ViewerListener::try_bind("127.0.0.1:0").unwrap();
        let addr = viewer.local_addr().to_string();
        let mut arena = Arena::new(GameMode::TheVoid);
        arena.try_set_net_vis(Some(&addr)).unwrap();
        arena
            .set_vis_custom_actions(vec![
                CustomActionDef {
                    name: "show_route".into(),
                    default_keys: vec!["F5".into(), "Space".into()],
                    button: None,
                },
                CustomActionDef {
                    name: "ping".into(),
                    default_keys: vec!["V".into()],
                    button: None,
                },
            ])
            .unwrap();

        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            arena.step_tick();
            let snapshot = viewer.snapshot();
            if snapshot.custom_actions.actions.len() == 2
                && snapshot.custom_actions.actions[0].name == "show_route"
            {
                break;
            }
            assert!(Instant::now() < deadline, "declaration did not arrive");
            std::thread::sleep(Duration::from_millis(2));
        }

        assert!(viewer.queue_custom_press(1));
        assert!(viewer.send_controls(crate::proto::ControlMsg::new(
            0,
            rocketsim::CarControls::default(),
            0,
            1,
        )));
        loop {
            arena.step_tick();
            let pressed = arena.take_vis_custom_actions();
            if !pressed.is_empty() {
                assert_eq!(pressed, vec!["ping".to_string()]);
                break;
            }
            assert!(Instant::now() < deadline, "custom press did not arrive");
            std::thread::sleep(Duration::from_millis(2));
        }
        assert!(arena.take_vis_custom_actions().is_empty());

        // A new connection receives the declaration again with a fresh generation.
        let generation = viewer.snapshot().generation;
        arena.set_net_vis(None);
        let disconnect_deadline = Instant::now() + Duration::from_secs(3);
        while viewer.snapshot().generation <= generation {
            assert!(
                Instant::now() < disconnect_deadline,
                "viewer did not reset on disconnect"
            );
            std::thread::sleep(Duration::from_millis(2));
        }
        arena.try_set_net_vis(Some(&addr)).unwrap();
        arena
            .set_vis_custom_actions(vec![CustomActionDef {
                name: "reconnected".into(),
                default_keys: vec!["F6".into()],
                button: None,
            }])
            .unwrap();
        let redeclare_deadline = Instant::now() + Duration::from_secs(5);
        loop {
            arena.step_tick();
            let snapshot = viewer.snapshot();
            if snapshot.custom_actions.actions.len() == 1
                && snapshot.custom_actions.actions[0].name == "reconnected"
            {
                break;
            }
            assert!(
                Instant::now() < redeclare_deadline,
                "declaration did not arrive after reconnect"
            );
            std::thread::sleep(Duration::from_millis(2));
        }

        // A button-only declaration round-trips and reports its press.
        arena
            .set_vis_custom_actions(vec![CustomActionDef::new("toggle_slow_mo").with_button("")])
            .unwrap();
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            arena.step_tick();
            let snapshot = viewer.snapshot();
            if snapshot.custom_actions.actions.len() == 1
                && snapshot.custom_actions.actions[0].name == "toggle_slow_mo"
            {
                let action = &snapshot.custom_actions.actions[0];
                assert!(action.default_keys.is_empty());
                assert_eq!(action.button.as_ref().unwrap().label, "");
                break;
            }
            assert!(Instant::now() < deadline, "declaration did not arrive");
            std::thread::sleep(Duration::from_millis(2));
        }
        assert!(viewer.queue_custom_press(0));
        assert!(viewer.send_controls(crate::proto::ControlMsg::new(
            0,
            rocketsim::CarControls::default(),
            0,
            1,
        )));
        loop {
            arena.step_tick();
            if arena.take_vis_custom_actions() == vec!["toggle_slow_mo".to_string()] {
                break;
            }
            assert!(Instant::now() < deadline, "button press did not arrive");
            std::thread::sleep(Duration::from_millis(2));
        }
    }

    #[test]
    fn viewer_options_are_latest_only_and_survive_reconnect() {
        use crate::proto::{ViewerCamera, ViewerOptions};

        let reservation = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = reservation.local_addr().unwrap().to_string();
        drop(reservation);
        let viewer = ViewerListener::try_bind(&addr).unwrap();
        let mut arena = Arena::new(GameMode::TheVoid);
        arena.try_set_net_vis(Some(&addr)).unwrap();

        arena.set_vis_camera(ViewerCamera::Follow(7)).unwrap();
        arena.set_vis_spectate_only(true).unwrap();

        // Options do not wait for a physics frame. This test never steps.
        let expected = ViewerOptions {
            spectate_only: true,
            camera: Some(ViewerCamera::Follow(7)),
            camera_revision: 1,
        };
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            let snapshot = viewer.snapshot();
            if snapshot.viewer_options == expected {
                assert!(
                    snapshot.frame.is_none(),
                    "options must not wait for a physics frame"
                );
                break;
            }
            assert!(
                Instant::now() < deadline,
                "initial options did not arrive: {:?}",
                snapshot.viewer_options
            );
            std::thread::sleep(Duration::from_millis(5));
        }

        // A control packet already in transit must not drive a car while locked.
        let message = crate::proto::ControlMsg::new(
            7,
            rocketsim::CarControls::default().with_throttle(1.0),
            1,
            1,
        )
        .with_spectated_car(Some(7));
        assert!(viewer.send_controls(message));
        let deadline = Instant::now() + Duration::from_secs(5);
        let received = loop {
            if let Some(received) = arena.latest_vis_controls() {
                break received;
            }
            assert!(Instant::now() < deadline, "control packet did not arrive");
            std::thread::sleep(Duration::from_millis(5));
        };
        assert_eq!(received.car_index, u32::MAX);
        assert_eq!(received.controls, rocketsim::CarControls::default());
        assert_eq!(received.spectated_car, Some(7));
        assert_eq!(arena.take_vis_actions(), 1);

        // A repeated camera mode still increases the revision. Several quick
        // changes leave only the latest value for the sender to publish.
        arena.set_vis_camera(ViewerCamera::Follow(7)).unwrap();
        arena.set_vis_camera(ViewerCamera::Follow(7)).unwrap();
        arena.set_vis_camera(ViewerCamera::Birds).unwrap();
        arena.set_vis_camera(ViewerCamera::Director).unwrap();
        arena.set_vis_camera(ViewerCamera::Free).unwrap();
        let expected = ViewerOptions {
            spectate_only: true,
            camera: Some(ViewerCamera::Free),
            camera_revision: 6,
        };
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            let snapshot = viewer.snapshot();
            if snapshot.viewer_options == expected {
                break;
            }
            assert!(
                Instant::now() < deadline,
                "latest camera did not arrive: {:?}",
                snapshot.viewer_options
            );
            std::thread::sleep(Duration::from_millis(5));
        }

        // Spectate changes do not increase the camera revision.
        arena.set_vis_spectate_only(false).unwrap();
        let expected = ViewerOptions {
            spectate_only: false,
            camera: Some(ViewerCamera::Free),
            camera_revision: 6,
        };
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            let snapshot = viewer.snapshot();
            if snapshot.viewer_options == expected {
                break;
            }
            assert!(
                Instant::now() < deadline,
                "spectate change did not arrive without a camera revision: {:?}",
                snapshot.viewer_options
            );
            std::thread::sleep(Duration::from_millis(5));
        }

        // A new connection receives the retained options again, still without
        // a physics frame. The new session starts from the default value.
        drop(viewer);
        let reconnect_deadline = Instant::now() + Duration::from_secs(10);
        let viewer = loop {
            match ViewerListener::try_bind(&addr) {
                Ok(listener) => break listener,
                Err(_) => {
                    assert!(Instant::now() < reconnect_deadline, "cannot rebind viewer");
                    std::thread::sleep(Duration::from_millis(20));
                }
            }
        };
        loop {
            let snapshot = viewer.snapshot();
            if snapshot.viewer_options == expected {
                assert!(
                    snapshot.frame.is_none(),
                    "reconnect options must not wait for a physics frame"
                );
                break;
            }
            assert!(
                Instant::now() < reconnect_deadline,
                "options did not arrive after reconnect: {:?}",
                snapshot.viewer_options
            );
            std::thread::sleep(Duration::from_millis(5));
        }

        arena.set_net_vis(None);
        assert_eq!(
            arena.set_vis_spectate_only(true).unwrap_err().kind(),
            io::ErrorKind::NotConnected
        );
        assert_eq!(
            arena
                .set_vis_camera(ViewerCamera::Birds)
                .unwrap_err()
                .kind(),
            io::ErrorKind::NotConnected
        );
    }
}
