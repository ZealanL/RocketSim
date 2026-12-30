use std::{
    any::Any,
    f32::consts::PI,
    io::{Error as IoError, ErrorKind, Result as IoResult},
    iter::repeat_n,
    mem::swap,
};

use arrayvec::ArrayVec;
use fastrand::Rng;
use glam::{Affine3A, EulerRot, Mat3A, Vec3A};

use super::{
    ArenaContactTracker, ArenaStepBuffers, ContactGeometry,
    planes::{arena_plane, soccar_goal_floors},
};
use crate::{
    ARENA_COLLISION_SHAPES, ActivationState, ArenaConfig,
    ArenaEvent::{BallHitWorld, CarPickupBoost},
    ArenaMemWeightMode, ArenaState, BallHitWorldEvent, BoostPadConfig, BoostPadGrid, BoostPadState,
    Car, CarBodyConfig, CarControls, CarCore, CarInfo, CarPickupBoostEvent, CarState, GameMode,
    MutatorConfig, PhysState, RaycastHitInfo, RaycastQuery, Team, TileDamageState, TileStates,
    bullet::{
        collision::{
            broadphase::{CollisionFilterGroups, GridBroadphase},
            dispatch::{
                collision_dispatcher::CollisionDispatcher, collision_world::CollisionWorld,
                quad_ray_callbacks::ClosestQuadRayResultCallback,
            },
            narrowphase::{
                manifold_point::ManifoldPoint, persistent_manifold::ContactAddedCallback,
            },
            shapes::collision_shape::CollisionShapes,
        },
        dynamics::{
            discrete_dynamics_world::DiscreteDynamicsWorld,
            rigid_body::{
                CollisionFlags, Impulse, RigidBody, RigidBodyConstructionInfo, RigidBodyUpdateInfo,
            },
        },
    },
    consts::{
        self, BT_TO_UU, TICK_TIME, UU_TO_BT, ball::COEFS as BALL_COEFS,
        car::BASE_COEFS as CAR_BASE_COEFS, snowday::PUCK_COEFS,
    },
    make_tile_shapes,
    shared::{Aabb, QuadRayInfo},
    sim::{
        ArenaEvent, Ball, BallState, BoostPad, CarHitBallEvent, CarHitWorldEvent, CarLandedEvent,
        UserInfoType,
        arena::ArenaEventList,
        car::{CarPreTick, CarTickConfig},
        quantize,
    },
};

/// Upper bound on the broadphase grid cell count at arena construction.
///
/// The default Soccar layouts use at most 6,138 cells. This limit rejects
/// tiny cell sizes that would otherwise try to allocate billions of cells.
const MAX_BROADPHASE_CELLS: usize = 1 << 20;

// Synchronize in-place edits on both normal return and panic unwinding.
struct StateEditGuard<'a, T, F: FnMut(&mut T)> {
    target: &'a mut T,
    sync: F,
}

impl<T, F: FnMut(&mut T)> Drop for StateEditGuard<'_, T, F> {
    fn drop(&mut self) {
        (self.sync)(self.target);
    }
}

// Exchange caller-owned step storage for one tick.
// Restore the arena storage and clear the reuse storage on normal return and
// panic unwinding.
struct ArenaBuffersGuard<'a> {
    arena: &'a mut Arena,
    buffers: &'a mut ArenaStepBuffers,
}

impl<'a> ArenaBuffersGuard<'a> {
    fn swap_in(arena: &'a mut Arena, buffers: &'a mut ArenaStepBuffers) -> Self {
        arena.bullet_world.swap_solver(&mut buffers.solver);
        swap(&mut arena.contact_tracker, &mut buffers.contact_tracker);
        swap(&mut arena.car_pre_ticks, &mut buffers.car_pre_ticks);
        Self { arena, buffers }
    }
}

impl Drop for ArenaBuffersGuard<'_> {
    fn drop(&mut self) {
        // Put the arena storage back first. The buffer set then holds the
        // storage that this step used.
        self.arena
            .bullet_world
            .swap_solver(&mut self.buffers.solver);
        swap(
            &mut self.arena.contact_tracker,
            &mut self.buffers.contact_tracker,
        );
        swap(
            &mut self.arena.car_pre_ticks,
            &mut self.buffers.car_pre_ticks,
        );
        self.buffers.reset();
    }
}

/// Optional visualization hook, called with a snapshot after each tick.
///
/// Implement this in your own crate (see `rocketsim_vis`) to render or log
/// the game. Register with `arena.vis = Some(Box::new(my_vis))`.
pub trait Vis: Send + Sync + Any {
    /// Called after [`Arena::step_tick`] with the fresh state and `dt`
    /// ([`crate::consts::TICK_TIME`]).
    fn update(&mut self, arena_state: &ArenaState, dt: f32);

    /// Return whether the hook needs snapshots. This check must not block.
    fn is_active(&self) -> bool {
        true
    }
}

/// A full Rocket League game: ball, cars, boost pads/tiles, and physics.
///
/// Create with [`Arena::new`] (Soccar defaults) or
/// [`Arena::new_with_config`], then [`Arena::add_car`], then
/// [`Arena::reset_to_random_kickoff`]. Drive with
/// [`Arena::set_car_controls`] + [`Arena::step_tick`] at 120 Hz.
/// See the crate quick start for a complete setup example.
pub struct Arena {
    pub(crate) bullet_world: DiscreteDynamicsWorld,
    pub(super) config: ArenaConfig,

    pub(crate) ball: Ball,
    pub(crate) cars: Vec<Car>,
    pub(crate) tick_count: u64,
    pub(crate) boost_pad_grid: Option<BoostPadGrid>,
    pub(crate) tile_states: Option<TileStates>,
    pub(crate) contact_tracker: ArenaContactTracker,
    pub(crate) events: ArenaEventList,
    ball_extra_hit_ranks: Vec<usize>,
    car_update_order: Vec<usize>,
    car_pre_ticks: Vec<(usize, bool, bool, CarPreTick)>,
    ball_only: bool,

    pub rng: Rng,
    pub vis: Option<Box<dyn Vis>>,
}

impl Clone for Arena {
    /// Copy the arena for exact in-memory continuation.
    ///
    /// Call this between ticks. The clone steps like the original when you
    /// apply the same inputs and operations in the same order. It copies the
    /// physics world, contact history, random generator, and last-step events.
    /// Static collision meshes and default boost-pad geometry stay shared.
    /// Mutable state, including pad timers and membership, stays independent.
    ///
    /// The clone has no visualizer. Attach one again if needed. Save any
    /// caller-owned observation history separately.
    fn clone(&self) -> Self {
        Self {
            bullet_world: self.bullet_world.clone(),
            config: self.config.clone(),
            ball: self.ball,
            cars: self.cars.clone(),
            tick_count: self.tick_count,
            boost_pad_grid: self.boost_pad_grid.clone(),
            tile_states: self.tile_states,
            contact_tracker: self.contact_tracker.clone(),
            events: self.events.clone(),
            ball_extra_hit_ranks: self.ball_extra_hit_ranks.clone(),
            car_update_order: self.car_update_order.clone(),
            car_pre_ticks: Vec::new(),
            ball_only: self.ball_only,
            rng: self.rng.clone(),
            vis: None,
        }
    }
}

impl Arena {
    /// Creates a Soccar-defaults arena for `game_mode` (see [`ArenaConfig::new`]).
    ///
    /// # Panics
    ///
    /// Panics if collision meshes were not loaded via `crate::init*` (except
    /// [`GameMode::TheVoid`], which needs no meshes). Use
    /// [`Arena::try_new_with_config`] to report this case as an error.
    #[must_use]
    pub fn new(game_mode: GameMode) -> Self {
        Self::new_with_config(ArenaConfig::new(game_mode))
    }

    /// Creates an arena from a full [`ArenaConfig`] (mutators, pads, RNG, ...).
    ///
    /// # Panics
    ///
    /// Same as [`Arena::new`]: panics without loaded meshes (except `TheVoid`)
    /// and panics when the configuration is invalid. Use
    /// [`Arena::try_new_with_config`] to handle these cases as errors.
    pub fn new_with_config(config: ArenaConfig) -> Self {
        Self::try_new_with_config(config)
            .unwrap_or_else(|error| panic!("could not create arena: {error}"))
    }

    /// Creates an arena from a full [`ArenaConfig`] and reports setup errors.
    ///
    /// Validate the broadphase bounds and cell layout, the construction-time
    /// mutator values, and the custom boost pads before any physics state is
    /// built. Then check that the game mode's collision meshes are loaded.
    /// A failed call changes no global state, so the caller can retry it.
    ///
    /// A mesh-backed mode is not available until initialization completes and
    /// [`crate::is_initialized`] returns `true`. A concurrent initializer that
    /// has published meshes but not the readiness gate still reports
    /// [`ErrorKind::NotFound`].
    ///
    /// # Errors
    ///
    /// Return [`ErrorKind::InvalidInput`] when a position, cell size, mass,
    /// radius, gravity value, or custom pad value is invalid. Return
    /// [`ErrorKind::NotFound`] when the game mode's collision meshes are not
    /// loaded or initialization is still in progress. [`GameMode::TheVoid`]
    /// needs no collision meshes.
    ///
    /// # Example
    ///
    /// ```no_run
    /// use std::io::ErrorKind;
    ///
    /// use rocketsim::{Arena, ArenaConfig, GameMode};
    ///
    /// let config = ArenaConfig::new(GameMode::Soccar);
    /// match Arena::try_new_with_config(config) {
    ///     Ok(_arena) => {}
    ///     Err(error) if error.kind() == ErrorKind::NotFound => {}
    ///     Err(error) => panic!("{error}"),
    /// }
    /// ```
    pub fn try_new_with_config(config: ArenaConfig) -> IoResult<Self> {
        Self::validate_config(&config)?;
        Self::ensure_collision_meshes_available(config.game_mode)?;
        Ok(Self::build(config))
    }

    /// Fail early when the requested mesh set is absent or not ready.
    ///
    /// Missing or still-publishing mesh data is reported as
    /// [`ErrorKind::NotFound`]. The shape store is published together with the
    /// mesh-file store, so a successful check keeps
    /// [`Self::setup_arena_collision_shapes`] on its infallible path.
    fn ensure_collision_meshes_available(game_mode: GameMode) -> IoResult<()> {
        if game_mode == GameMode::TheVoid {
            return Ok(());
        }

        // Read the readiness gate first. Meshes can be visible in the shape map
        // before a concurrent initializer sets the gate. Such meshes are not a
        // ready result.
        if !crate::is_initialized() {
            return Err(IoError::new(
                ErrorKind::NotFound,
                format!(
                    "RocketSim collision meshes are not initialized - call init(..) first (requested {game_mode:?})"
                ),
            ));
        }

        let mesh_mode = crate::base::canonical_mesh_mode(game_mode);
        let collision_shapes = ARENA_COLLISION_SHAPES
            .read()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        let Some(loaded) = collision_shapes.as_ref() else {
            return Err(IoError::new(
                ErrorKind::NotFound,
                format!(
                    "RocketSim collision meshes are not initialized - call init(..) first (requested {game_mode:?})"
                ),
            ));
        };
        match loaded.get(&mesh_mode) {
            Some(meshes) if !meshes.is_empty() => Ok(()),
            _ => Err(IoError::new(
                ErrorKind::NotFound,
                format!("no arena collision meshes are loaded for {mesh_mode:?}"),
            )),
        }
    }

    /// Reject configuration values that can overflow the broadphase grid or
    /// break rigid-body construction.
    ///
    /// The checks only cover values used during construction. Valid default
    /// configurations for all game modes pass unchanged.
    fn validate_config(config: &ArenaConfig) -> IoResult<()> {
        let invalid = |message: String| Err(IoError::new(ErrorKind::InvalidInput, message));

        let min_pos = config.min_pos;
        let max_pos = config.max_pos;
        if !min_pos.is_finite() || !max_pos.is_finite() {
            return invalid(format!(
                "arena bounds must be finite (min {min_pos:?}, max {max_pos:?})"
            ));
        }
        if !min_pos.cmplt(max_pos).all() {
            return invalid(format!(
                "arena min_pos {min_pos:?} must be below max_pos {max_pos:?} on every axis"
            ));
        }

        let range = max_pos - min_pos;
        let cell_size_uu = match config.mem_weight_mode {
            ArenaMemWeightMode::Light => range.max_element(),
            ArenaMemWeightMode::Balanced => config.max_aabb_len * 3.0,
            ArenaMemWeightMode::Heavy => config.max_aabb_len,
        };
        if !cell_size_uu.is_finite() || cell_size_uu <= 0.0 {
            return invalid(format!(
                "arena broadphase cell size must be finite and positive (got {cell_size_uu})"
            ));
        }

        // Mirror the cell count calculation in `GridBroadphase::new`. The unit
        // scale cancels out, so the count is the same in uu and in BT.
        let cells = (range / cell_size_uu).ceil();
        if !cells.is_finite() {
            return invalid("arena broadphase cell count is not finite".to_string());
        }
        let total_cells =
            f64::from(cells.x.max(1.0)) * f64::from(cells.y.max(1.0)) * f64::from(cells.z.max(1.0));
        if !total_cells.is_finite() || total_cells > MAX_BROADPHASE_CELLS as f64 {
            return invalid(format!(
                "arena broadphase would allocate {total_cells} cells; the limit is {MAX_BROADPHASE_CELLS}"
            ));
        }

        let mutators = &config.mutators;
        if !mutators.gravity.is_finite() {
            return invalid(format!(
                "arena gravity must be finite (got {:?})",
                mutators.gravity
            ));
        }
        if !(mutators.car_mass.is_finite() && mutators.car_mass > 0.0) {
            return invalid(format!(
                "car mass must be finite and positive (got {})",
                mutators.car_mass
            ));
        }
        if !(mutators.ball_mass.is_finite() && mutators.ball_mass > 0.0) {
            return invalid(format!(
                "ball mass must be finite and positive (got {})",
                mutators.ball_mass
            ));
        }
        if !(mutators.ball_radius.is_finite() && mutators.ball_radius > 0.0) {
            return invalid(format!(
                "ball radius must be finite and positive (got {})",
                mutators.ball_radius
            ));
        }

        // Custom pads are ignored for these modes, so do not reject a value
        // that cannot affect the arena.
        let uses_boost_pads = !matches!(config.game_mode, GameMode::TheVoid | GameMode::Dropshot);
        if uses_boost_pads && let Some(custom_boost_pads) = &config.custom_boost_pads {
            if custom_boost_pads.is_empty() {
                return invalid("a custom boost pad layout must not be empty".to_string());
            }
            if let Some((index, pad)) = custom_boost_pads
                .iter()
                .enumerate()
                .find(|(_, pad)| !pad.pos.is_finite())
            {
                return invalid(format!(
                    "custom boost pad {index} has a non-finite position: {:?}",
                    pad.pos
                ));
            }
        }

        Ok(())
    }

    fn build(config: ArenaConfig) -> Self {
        let (cell_size, initial_handle_size) = match config.mem_weight_mode {
            ArenaMemWeightMode::Light => ((config.max_pos - config.min_pos).max_element(), 1),
            ArenaMemWeightMode::Balanced => (config.max_aabb_len * 3.0, 1),
            ArenaMemWeightMode::Heavy => (config.max_aabb_len, 8),
        };

        let broadphase = GridBroadphase::new(
            config.min_pos * UU_TO_BT,
            config.max_pos * UU_TO_BT,
            cell_size * UU_TO_BT,
            initial_handle_size,
        );

        let mut bullet_world =
            DiscreteDynamicsWorld::new(broadphase, config.mutators.gravity * UU_TO_BT);

        if config.game_mode != GameMode::TheVoid {
            Self::setup_arena_collision_shapes(&mut bullet_world, config.game_mode);
        }

        // The `Light` layout has one ray cell. Freeze the static set before the
        // ball and car proxies exist. Other memory modes keep the original ray
        // query path.
        if config.mem_weight_mode == ArenaMemWeightMode::Light {
            bullet_world.finalize_static_broadphase();
        }

        let ball = Ball::new(
            config.game_mode,
            &mut bullet_world,
            &config.mutators,
            config.no_ball_rot,
            config.ball_rotation,
        );

        let boost_pad_grid =
            if config.game_mode != GameMode::TheVoid && config.game_mode != GameMode::Dropshot {
                Some(config.custom_boost_pads.as_ref().map_or_else(
                    || BoostPadGrid::new_default(config.game_mode, &config.mutators),
                    |custom_boost_pads| BoostPadGrid::new(custom_boost_pads, &config.mutators),
                ))
            } else {
                None
            };

        let tile_states = if config.game_mode == GameMode::Dropshot {
            Some(TileStates::DEFAULT)
        } else {
            None
        };

        let rng = config.rng_seed.map_or_else(Rng::new, Rng::with_seed);
        let ball_only = tile_states.is_none();

        Self {
            rng,
            config,
            ball,
            boost_pad_grid,
            tick_count: 0,
            cars: Vec::with_capacity(6),
            bullet_world,
            tile_states,

            contact_tracker: ArenaContactTracker::new(),
            events: ArenaEventList::new(),
            ball_extra_hit_ranks: Vec::new(),
            car_update_order: Vec::new(),
            car_pre_ticks: Vec::new(),
            ball_only,

            vis: None,
        }
    }

    /// Borrow the current Arena configuration, including active mutators.
    #[must_use]
    pub const fn get_config(&self) -> &ArenaConfig {
        &self.config
    }

    fn add_static_collision_shape(
        bullet_world: &mut DiscreteDynamicsWorld,
        shape: CollisionShapes,
        pos_bt: Vec3A,
        group: Option<u8>,
    ) -> usize {
        let mut rb_info = RigidBodyConstructionInfo::new(0.0, shape);
        rb_info.restitution = consts::arena::BASE_COEFS.restitution;
        rb_info.friction = consts::arena::BASE_COEFS.friction;
        rb_info.start_world_trans.translation = pos_bt;

        let shape_rb = RigidBody::new(rb_info);
        if let Some(group) = group {
            bullet_world.add_rigid_body(
                shape_rb,
                group | CollisionFilterGroups::Static,
                group ^ CollisionFilterGroups::Static,
            )
        } else {
            bullet_world.add_rigid_body_default(shape_rb)
        }
    }

    /// Face count identifying the Hoops net mesh component: it collides
    /// with the ball only (cars pass through), and the viewer draws it
    /// translucent for the same reason.
    pub const HOOPS_NET_FACE_COUNT: usize = 798;

    fn setup_arena_collision_shapes(bullet_world: &mut DiscreteDynamicsWorld, game_mode: GameMode) {
        debug_assert!(game_mode != GameMode::TheVoid);

        let mesh_game_mode = crate::base::canonical_mesh_mode(game_mode);
        let collision_shapes = ARENA_COLLISION_SHAPES.read().unwrap();
        let collision_meshes = &collision_shapes
            .as_ref()
            .expect("Arena collision shapes are uninitialized - please call init(..) first.")
            [&mesh_game_mode];
        assert!(
            !collision_meshes.is_empty(),
            "No arena meshes found for the game mode {game_mode:?}"
        );

        for mesh in collision_meshes {
            let is_hoops_net = if game_mode == GameMode::Hoops {
                // Detect net mesh and disable car collision
                mesh.shape.get_mesh_interface().get_total_num_faces() == Self::HOOPS_NET_FACE_COUNT
            } else {
                false
            };

            let mask = if is_hoops_net {
                Some(CollisionFilterGroups::HoopsNet as u8)
            } else {
                None
            };

            Self::add_static_collision_shape(
                bullet_world,
                CollisionShapes::TriangleMesh(mesh.shape.clone()),
                mesh.translation,
                mask,
            );
        }

        drop(collision_shapes);

        let arena_aabb = consts::arena::get_aabb(game_mode);

        let mut add_plane = |pos_uu, axis_normal, mask| {
            let (plane_shape, pos_bt) = arena_plane(game_mode, pos_uu, axis_normal);

            Self::add_static_collision_shape(
                bullet_world,
                CollisionShapes::StaticPlane(plane_shape),
                pos_bt,
                mask,
            );
        };

        let floor_mask = if game_mode == GameMode::Dropshot {
            Some(CollisionFilterGroups::DropshotFloor as u8)
        } else {
            None
        };

        // Floor
        add_plane(Vec3A::new(0.0, 0.0, arena_aabb.min.z), Vec3A::Z, floor_mask);

        // Ceiling
        add_plane(Vec3A::new(0.0, 0.0, arena_aabb.max.z), Vec3A::NEG_Z, None);

        if game_mode != GameMode::Dropshot {
            // Side walls
            add_plane(
                Vec3A::new(arena_aabb.min.x, 0.0, arena_aabb.max.z / 2.0),
                Vec3A::X,
                None,
            );
            add_plane(
                Vec3A::new(arena_aabb.max.x, 0.0, arena_aabb.max.z / 2.0),
                Vec3A::NEG_X,
                None,
            );
        }

        match game_mode {
            GameMode::Soccar => {
                for (plane, origin) in soccar_goal_floors() {
                    Self::add_static_collision_shape(
                        bullet_world,
                        CollisionShapes::StaticPlane(plane),
                        origin,
                        None,
                    );
                }
            }
            GameMode::Hoops => {
                // Y walls
                add_plane(
                    Vec3A::new(0.0, arena_aabb.min.y, arena_aabb.max.z / 2.0),
                    Vec3A::Y,
                    None,
                );

                add_plane(
                    Vec3A::new(0.0, arena_aabb.max.y, arena_aabb.max.z / 2.0),
                    Vec3A::NEG_Y,
                    None,
                );
            }
            GameMode::Dropshot => {
                for (i, tile) in make_tile_shapes().enumerate() {
                    // Shift down so the collision doesn't peek through the floor
                    let pos = Vec3A::new(0.0, 0.0, -tile.get_margin());

                    let rb_idx = Self::add_static_collision_shape(
                        bullet_world,
                        CollisionShapes::ConvexHull(tile),
                        pos,
                        Some(CollisionFilterGroups::DropshotTile as u8),
                    );

                    let rb = &mut bullet_world.bodies_mut()[rb_idx];
                    rb.user_idx = UserInfoType::DropshotTile;
                    rb.user_pointer = i;
                }
            }
            _ => {}
        }
    }

    fn ball_within_hoops_goal_xy_margin_eq(x: f32, y: f32) -> f32 {
        const SCALE_Y: f32 = 0.9;
        const OFFSET_Y: f32 = 2770.0;
        const RADIUS_SQ: f32 = 716.0 * 716.0;

        let dy = y.abs() * SCALE_Y - OFFSET_Y;
        let dist_sq = x * x + dy * dy;
        dist_sq - RADIUS_SQ
    }

    /// Returns `true` if the ball is fully inside a goal (Soccar/Hoops) or
    /// has fallen through broken Dropshot tiles. Always `false` for `TheVoid`.
    ///
    /// Check this after [`Arena::step_tick`]; RocketSim does not reset or
    /// award points itself.
    #[must_use]
    pub fn is_ball_scored(&self) -> bool {
        let ball_pos = self.bullet_world.bodies()[self.ball.rigid_body_idx]
            .get_world_trans()
            .translation
            * BT_TO_UU;

        match self.config.game_mode {
            GameMode::Soccar | GameMode::Heatseeker | GameMode::Snowday => {
                ball_pos.y.abs()
                    > self.config.mutators.goal_base_threshold_y + self.config.mutators.ball_radius
            }
            GameMode::Hoops => {
                if ball_pos.z < consts::goal::HOOPS_GOAL_SCORE_THRESHOLD_Z {
                    Self::ball_within_hoops_goal_xy_margin_eq(ball_pos.x, ball_pos.y) < 0.0
                } else {
                    false
                }
            }
            GameMode::Dropshot => ball_pos.z < -self.config.mutators.ball_radius * 1.75,
            GameMode::TheVoid => false,
        }
    }

    /// Teleports cars to kickoff spawns and resets ball/pads (Dropshot tiles too).
    /// Dropshot and Hoops launch the ball straight up after a short delay.
    ///
    /// Cars are assigned in team order to shuffled
    /// `consts::car::spawn::get_kickoff_spawn_locations`. Orange spawns are
    /// mirrored/rotated 180°. Extra cars past the mode kickoff spots overflow to
    /// respawn locations. `rng_seed` overrides the arena RNG for this call
    /// only; `None` uses the arena RNG (seed via `ArenaConfig::with_rng_seed`
    /// for replays).
    pub fn reset_to_random_kickoff(&mut self, rng_seed: Option<u64>) {
        let kickoff_locs = consts::car::spawn::get_kickoff_spawn_locations(self.config.game_mode);
        let respawn_locs = consts::car::spawn::get_respawn_locations(self.config.game_mode);

        let mut kickoff_order_perm = ArrayVec::<usize, 5>::new();
        kickoff_order_perm.extend(0..kickoff_locs.len());
        let mut seeded_rng = rng_seed.map(Rng::with_seed);
        if let Some(rng) = seeded_rng.as_mut() {
            rng.shuffle(&mut kickoff_order_perm);
        } else {
            self.rng.shuffle(&mut kickoff_order_perm);
        }

        let mut num_blue_cars = 0;
        let mut num_orange_cars = 0;

        for car in &mut self.cars {
            if car.team == Team::Blue {
                num_blue_cars += 1;
            } else {
                num_orange_cars += 1;
            }
        }

        let mut num_cars_at_respawn_pos = ArrayVec::<usize, 4>::new();
        num_cars_at_respawn_pos.extend(repeat_n(0, 4));

        let kickoff_pos_amount = num_blue_cars.max(num_orange_cars);
        for i in 0..kickoff_pos_amount {
            let spawn_pos = if i < kickoff_locs.len() {
                kickoff_locs[kickoff_order_perm[i]]
            } else {
                const CAR_SPAWN_EXTRA_OFFSET_Y: f32 = 250.0;

                let respawn_pos_idx = (i - kickoff_locs.len()) % respawn_locs.len();
                let mut pos = respawn_locs[respawn_pos_idx];
                pos.y += CAR_SPAWN_EXTRA_OFFSET_Y * num_cars_at_respawn_pos[respawn_pos_idx] as f32;
                num_cars_at_respawn_pos[respawn_pos_idx] += 1;

                pos
            };

            let mut spawn_state = CarState::from(CarCore::grounded(
                PhysState {
                    pos: Vec3A::new(spawn_pos.x, spawn_pos.y, consts::car::spawn::REST_Z),
                    rot_mat: Mat3A::IDENTITY,
                    vel: Vec3A::ZERO,
                    ang_vel: Vec3A::ZERO,
                },
                self.config.mutators.car_spawn_boost_amount,
            ));
            spawn_state.cache.is_on_ground = true;

            for cur_team in Team::ALL {
                let is_blue = cur_team == Team::Blue;

                let mut team_car_count = 0;
                let mut car_idx = None;

                for car in &self.cars {
                    if car.team == cur_team {
                        team_car_count += 1;

                        if team_car_count == i + 1 {
                            car_idx = Some(car.idx);
                            break;
                        }
                    }
                }

                if let Some(car_idx) = car_idx {
                    spawn_state.phys.rot_mat = Mat3A::from_euler(
                        EulerRot::ZYX,
                        if is_blue {
                            spawn_pos.yaw_ang
                        } else {
                            spawn_state.phys.pos *= Vec3A::new(-1.0, -1.0, 1.0);
                            spawn_pos.yaw_ang + if is_blue { 0.0 } else { PI }
                        },
                        0.0,
                        0.0,
                    );

                    let car = &mut self.cars[car_idx];
                    let rb = &mut self.bullet_world.bodies_mut()[car.rigid_body_idx];
                    car.set_state(rb, &spawn_state);

                    // Drop driving contacts so the next tick matches a fresh arena
                    car.bullet_vehicle.reset_transient_contacts();
                    car.sticky_gate_prev = false;
                }
            }
        }

        let mut ball_state = BallState::DEFAULT;
        match self.config.game_mode {
            GameMode::Heatseeker => {
                let next_rand = seeded_rng
                    .as_mut()
                    .map_or_else(|| self.rng.bool(), Rng::bool);
                let y_sign = f32::from(i8::from(next_rand) * 2 - 1);
                let scale = Vec3A::new(-y_sign, y_sign, 1.0);
                ball_state.phys.pos = consts::heatseeker::BALL_START_POS * scale;
                ball_state.phys.vel = consts::heatseeker::BALL_START_VEL * scale;
            }
            GameMode::Snowday => {
                ball_state.phys.vel.z = f32::EPSILON;
            }
            GameMode::Dropshot => {
                self.tile_states = Some(TileStates::DEFAULT);
                self.ball_only = false;
                self.update_tile_states();
            }
            _ => {}
        }

        self.set_ball_state(ball_state);

        if let Some(boost_pad_grid) = self.boost_pad_grid.as_mut() {
            boost_pad_grid.reset();
        }
    }

    /// Spawns a car, respawns it at a team respawn pad, and returns its index.
    ///
    /// Use the index with `get_car_*/set_car_*`. Removing a car with
    /// [`Arena::remove_car`] decreases the indices of all later cars by one.
    ///
    /// # Panics
    ///
    /// Panics if the car exceeds the broadphase limit of 16,384 collision
    /// objects. This count includes arena shapes and the ball.
    ///
    /// ```no_run
    /// # use rocketsim::{Arena, CarBodyConfig, GameMode, Team, init_from_default};
    /// # init_from_default(true).unwrap();
    /// # let mut arena = Arena::new(GameMode::Soccar);
    /// let blue = arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
    /// let orange = arena.add_car(Team::Orange, CarBodyConfig::DOMINUS);
    /// ```
    pub fn add_car(&mut self, team: Team, config: CarBodyConfig) -> usize {
        let idx = self.cars.len();

        let mut car = Car::new(
            idx,
            team,
            &mut self.bullet_world,
            &self.config.mutators,
            config,
        );
        car.respawn(
            &mut self.bullet_world.bodies_mut()[car.rigid_body_idx],
            &mut self.rng,
            self.config.game_mode,
            self.config.mutators.car_spawn_boost_amount,
        );

        self.bullet_world.bodies_mut()[car.rigid_body_idx].user_pointer = idx;
        self.cars.push(car);
        self.ball_extra_hit_ranks.clear();
        self.car_update_order.clear();
        self.ball_only = false;
        idx
    }

    /// Removes a car and its physics body from the arena.
    ///
    /// Keeps the order of the remaining cars. Each car after `car_idx` gets
    /// an index that is one less than its old index. Update any car indices
    /// stored by your application. Old snapshots and copied events keep their
    /// old indices; do not use those indices with the changed arena.
    ///
    /// Removes the car from boost-pad membership, bump cooldowns, and the
    /// Dropshot ball's last hit. Updates
    /// stored physics indices and removes contacts with the car. Queries
    /// exported wheel contacts again if they included a car. Clears the last
    /// step's events. Does not advance time or reset the remaining bodies.
    ///
    /// # Panics
    ///
    /// Panics if `car_idx` is out of bounds. The arena stays unchanged.
    ///
    /// ```
    /// use rocketsim::{Arena, CarBodyConfig, GameMode, Team};
    ///
    /// let mut arena = Arena::new(GameMode::TheVoid);
    /// let blue = arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
    /// let orange = arena.add_car(Team::Orange, CarBodyConfig::DOMINUS);
    /// arena.remove_car(blue);
    /// assert_eq!(arena.get_car_info(orange - 1).team, Team::Orange);
    /// ```
    pub fn remove_car(&mut self, car_idx: usize) {
        let body_idx = self.cars[car_idx].rigid_body_idx;
        self.bullet_world.remove_rigid_body(body_idx);
        self.cars.remove(car_idx);
        self.ball_extra_hit_ranks.clear();
        self.car_update_order.clear();

        if self.ball.rigid_body_idx > body_idx {
            self.ball.rigid_body_idx -= 1;
        }
        for (idx, car) in self.cars.iter_mut().enumerate() {
            car.info.idx = idx;
            if car.rigid_body_idx > body_idx {
                car.rigid_body_idx -= 1;
            }
            self.bullet_world.bodies_mut()[car.rigid_body_idx].user_pointer = idx;
            car.bullet_vehicle.remove_body(body_idx);
            if let Some(victim) = &mut car.state.bump_cooldown_victim {
                if *victim == car_idx {
                    // None with a positive timer blocks bumps against all cars.
                    car.state.bump_cooldown_victim = None;
                    car.state.bump_cooldown_timer = 0.0;
                } else if *victim > car_idx {
                    *victim -= 1;
                }
            }
            if let Some(demoer) = car.state.cache.demoer_idx {
                if demoer == car_idx {
                    car.state.cache.demoer_idx = None;
                    car.state.cache.demo_tick = u64::MAX;
                } else if demoer > car_idx {
                    car.state.cache.demoer_idx = Some(demoer - 1);
                }
            }
        }
        if let Some(last_hit) = self.ball.state.ds_info.last_hit_car_idx {
            if last_hit == car_idx {
                self.ball.state.ds_info.last_hit_car_idx = None;
            } else if last_hit > car_idx {
                self.ball.state.ds_info.last_hit_car_idx = Some(last_hit - 1);
            }
        }

        // Exported wheel hits store the body type, not the body index.
        // Query these hits again without clearing unrelated suspension history.
        if self.cars.iter().any(|car| {
            car.state
                .wheels_with_contact()
                .iter()
                .flatten()
                .any(|hit| hit.user_info == UserInfoType::Car)
        }) {
            self.bullet_world.refresh_aabbs();
            for car in &mut self.cars {
                if car
                    .state
                    .wheels_with_contact()
                    .iter()
                    .flatten()
                    .any(|hit| hit.user_info == UserInfoType::Car)
                {
                    car.refresh_contact_state(&self.bullet_world);
                }
            }
        }
        if let Some(grid) = &mut self.boost_pad_grid {
            grid.remove_car(
                car_idx,
                &self.cars,
                self.config.mutators.car_max_boost_amount,
            );
        }
        self.contact_tracker.clear_records();
        self.events.clear();
        self.ball_only = self.cars.is_empty() && self.tile_states.is_none();
    }

    /// Removes all cars and their physics bodies in one batch.
    ///
    /// Removes car contacts and boost-pad membership. Clears the last step's
    /// events, even if there are no cars. Keeps the ball, arena geometry,
    /// boost-pad cooldowns, tile states, tick count, and random generator state.
    /// Does not advance time. Retains storage for later cars.
    ///
    /// All previous car indices become invalid. The next [`Arena::add_car`]
    /// returns `0`. Old snapshots and copied events keep their old indices.
    ///
    /// ```
    /// use rocketsim::{Arena, CarBodyConfig, GameMode, Team};
    ///
    /// let mut arena = Arena::new(GameMode::TheVoid);
    /// arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
    /// arena.add_car(Team::Orange, CarBodyConfig::DOMINUS);
    /// arena.remove_cars();
    /// assert_eq!(arena.num_cars(), 0);
    /// assert_eq!(arena.add_car(Team::Blue, CarBodyConfig::OCTANE), 0);
    /// ```
    pub fn remove_cars(&mut self) {
        if let Some(first_car) = self.cars.first() {
            // Arena geometry and the ball precede the contiguous car bodies.
            let body_count = first_car.rigid_body_idx;
            debug_assert_eq!(
                self.bullet_world.bodies().len(),
                body_count + self.cars.len()
            );
            self.bullet_world.truncate_rigid_bodies(body_count);
            self.cars.clear();
            self.ball.state.ds_info.last_hit_car_idx = None;
            self.ball_extra_hit_ranks.clear();
            self.car_update_order.clear();
        }
        if let Some(grid) = &mut self.boost_pad_grid {
            grid.remove_cars();
        }
        self.contact_tracker.clear_records();
        self.events.clear();
        self.ball_only = self.tile_states.is_none();
    }

    /// Advances the game one tick (`1/120` s) and returns that tick's events.
    ///
    /// Set inputs with [`Arena::set_car_controls`] before calling. The
    /// returned slice is only valid until the next `step_tick` — copy it if
    /// you need it longer. See [`Arena::get_last_step_events`].
    ///
    /// ```no_run
    /// # use rocketsim::{Arena, CarBodyConfig, CarControls, GameMode, Team, init_from_default};
    /// # init_from_default(true).unwrap();
    /// # let mut arena = Arena::new(GameMode::Soccar);
    /// # let car = arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
    /// arena.set_car_controls(car, CarControls::default().with_throttle(1.0));
    /// for event in arena.step_tick() {
    ///     println!("{event:?}");
    /// }
    /// ```
    pub fn step_tick(&mut self) -> &[ArenaEvent] {
        self.events.clear();
        self.contact_tracker.clear_ball_extra_hits();

        // NOTE: This needs to be called manually
        // TODO: Make it not need to be called manually
        self.bullet_world.clear_accum_forces();

        // Limit velocities, then quantize physics values.
        let ball_tick_start_vel = {
            use consts::ball;

            if !self.ball_only {
                // Prepare every car before wheel impulses can reach other bodies.
                let pad_grid = self.boost_pad_grid.as_ref();
                for (car_idx, car) in self.cars.iter_mut().enumerate() {
                    car.prepare_tick_start(&mut self.bullet_world, |pos| {
                        pad_grid.and_then(|grid| grid.snapped_end_position(car_idx, pos))
                    });
                }
            }

            let ball_rb = &mut self.bullet_world.bodies_mut()[self.ball.rigid_body_idx];
            ball_rb.limit_vels(
                self.config.mutators.ball_max_speed * UU_TO_BT,
                ball::MAX_ANG_SPEED,
            );
            // Keep the inertia tensor in the basis before quantization.
            ball_rb.update_inertia_tensor();
            let tick_start_vel = quantize::quantize(ball_rb);

            self.ball.state.phys.vel = ball_rb.lin_vel * BT_TO_UU;
            self.ball.state.phys.ang_vel = ball_rb.ang_vel;

            // Quantization can put a velocity above its limit again.
            ball_rb.limit_vels(
                self.config.mutators.ball_max_speed * UU_TO_BT,
                ball::MAX_ANG_SPEED,
            );

            // Apply drag before a wheel ray can push the ball. Heatseeker
            // steers the ball before applying drag in the world step.
            let ball_drag_pre_applied = self.config.game_mode != GameMode::Heatseeker;
            if ball_drag_pre_applied && ball_rb.activation_state() != ActivationState::Sleeping {
                ball_rb.apply_damping(TICK_TIME);
            }
            self.bullet_world
                .set_ball_drag_pre_applied(ball_drag_pre_applied);

            tick_start_vel
        };

        if self.config.game_mode == GameMode::Dropshot {
            // Do this before the wheels or bodies hit the ball in this tick.
            self.ball.state.ds_info.decay_recent_hit_force();
        }

        if !self.ball_only {
            if self.config.mutators.boost_pads_enabled
                && let Some(grid) = self.boost_pad_grid.as_mut()
            {
                grid.give_due_respawn_boosts(
                    &mut self.cars,
                    &self.config.mutators,
                    self.tick_count,
                    |car_idx, boost_pad_idx| {
                        self.events.push(CarPickupBoost(CarPickupBoostEvent {
                            car_idx,
                            boost_pad_idx,
                        }));
                    },
                );
            }

            // Apply flip damping before another car's wheels read its velocity.
            for car in &mut self.cars {
                car.apply_flip_zdamp_prepass(&mut self.bullet_world, self.config.mutators.car_mass);
            }

            // Start every jump and flip before the first wheel can hit another car.
            let car_config = CarTickConfig::new(&self.config.mutators);
            self.car_pre_ticks.clear();
            for index in 0..self.cars.len() {
                let car_idx = self.car_update_order.get(index).copied().unwrap_or(index);
                let car = &mut self.cars[car_idx];
                let was_on_ground = car.state.cache.is_on_ground;
                let wheels_were_on_ball = car.state.has_wheel_on_ball();
                if let Some(pre) = car.pre_tick_begin(
                    &mut self.bullet_world,
                    &mut self.rng,
                    self.config.game_mode,
                    &car_config,
                ) {
                    self.car_pre_ticks
                        .push((car_idx, was_on_ground, wheels_were_on_ball, pre));
                }
            }

            self.bullet_world
                .predict_car_motion_before_wheels(TICK_TIME);
            for (car_idx, was_on_ground, wheels_were_on_ball, pre) in self.car_pre_ticks.drain(..) {
                self.cars[car_idx].pre_tick_finish(&mut self.bullet_world, &car_config, pre);
                if !was_on_ground && self.cars[car_idx].state.cache.is_on_ground {
                    self.events.push(ArenaEvent::CarLanded(CarLandedEvent {
                        car_idx,
                        wheels: self.cars[car_idx].state.cache.wheels_with_contact,
                    }));
                }

                // Wheels that start to touch the ball charge and aim it like a body hit.
                if self.config.game_mode == GameMode::Dropshot
                    && !wheels_were_on_ball
                    && self.cars[car_idx].state.has_wheel_on_ball()
                {
                    let car = &self.cars[car_idx];
                    let rel_vel = ball_tick_start_vel - car.state.cache.tick_start_vel;
                    let ds_info = &mut self.ball.state.ds_info;
                    ds_info.absorb_hit(car_idx, rel_vel.length(), self.tick_count);
                    // Blue -> 1, Orange -> -1
                    ds_info.y_target_dir = car.team as i8 * -2 + 1;
                }
            }
        }

        self.ball.pre_tick_update(
            &mut self.bullet_world.bodies_mut()[self.ball.rigid_body_idx],
            self.config.game_mode,
        );

        let ball_only = self.ball_only;
        self.contact_tracker.set_ball_only(ball_only);
        self.bullet_world.set_ball_only(ball_only);

        self.bullet_world.step_simulation(
            TICK_TIME,
            self.ball.rigid_body_idx,
            &mut self.contact_tracker,
        );

        if ball_only {
            let contact_count = self.contact_tracker.num_ball_world_records();
            for idx in 0..contact_count {
                let contact = *self.contact_tracker.get_ball_world_record(idx);
                self.on_ball_world_collision_parts(
                    contact.rb_idx,
                    contact.contact_point,
                    contact.contact_normal,
                );
            }
        } else {
            let contact_count = self.contact_tracker.num_records();
            for idx in 0..contact_count {
                let contact = *self.contact_tracker.get_record(idx);

                let bodies = self.bullet_world.bodies();
                let rb_a = &bodies[contact.rb_idx_a];
                let rb_b = &bodies[contact.rb_idx_b];
                let user_idx_a = rb_a.user_idx;
                let user_idx_b = rb_b.user_idx;
                let user_pointer_a = rb_a.user_pointer;
                let user_pointer_b = rb_b.user_pointer;

                match user_idx_a {
                    UserInfoType::Car => match user_idx_b {
                        UserInfoType::Ball => {
                            self.on_car_ball_collision(
                                user_pointer_a,
                                &contact.geometry,
                                contact.is_swap,
                                ball_tick_start_vel,
                            );
                        }
                        UserInfoType::Car => {
                            self.on_car_car_collision(
                                user_pointer_a,
                                user_pointer_b,
                                &contact.geometry,
                            );
                        }
                        _ => self.on_car_world_collision(user_pointer_a, &contact.geometry),
                    },
                    UserInfoType::Ball => match user_idx_b {
                        UserInfoType::DropshotTile => {
                            self.on_ball_tile_collision(user_pointer_b);
                        }
                        UserInfoType::None => {
                            self.on_ball_world_collision(&contact.geometry, contact.rb_idx_a);
                        }
                        _ => {}
                    },
                    _ => {}
                }
            }

            self.update_world_contact_normal();
            self.apply_ball_extra_hits();
        }

        self.contact_tracker.clear_records();

        if !self.ball_only {
            for car in &mut self.cars {
                let rb = &mut self.bullet_world.bodies_mut()[car.rigid_body_idx];
                car.finish_physics_tick(rb);
            }

            if self.config.mutators.boost_pads_enabled
                && let Some(grid) = self.boost_pad_grid.as_mut()
            {
                let any_touching =
                    grid.update_membership(&self.cars, self.config.mutators.car_max_boost_amount);

                // A car without pad membership cannot collect boost and
                // changes no state, so skip the per-car award check.
                if any_touching {
                    for car_idx in 0..self.cars.len() {
                        let collected = {
                            let car = &mut self.cars[car_idx];
                            grid.maybe_give_car_boost(
                                &mut car.state,
                                &self.config.mutators,
                                self.tick_count,
                                car_idx,
                            )
                        };

                        if let Some(boost_pad_idx) = collected {
                            self.events.push(CarPickupBoost(CarPickupBoostEvent {
                                car_idx,
                                boost_pad_idx,
                            }));
                            grid.refresh_winner(
                                boost_pad_idx,
                                &self.cars,
                                self.config.mutators.car_max_boost_amount,
                            );
                        }
                    }
                }
            }
        }

        let ball_rb = &mut self.bullet_world.bodies_mut()[self.ball.rigid_body_idx];
        self.ball.finish_physics_tick(ball_rb);

        if self.config.game_mode == GameMode::Dropshot
            && self.ball.state.ds_info.last_damage_tick == Some(self.tick_count)
        {
            self.update_tile_states();
        }

        self.tick_count += 1;

        if self.is_vis_enabled() {
            let arena_state = self.get_arena_state();
            if let Some(vis) = self.vis.as_mut() {
                vis.update(&arena_state, TICK_TIME);
            }
        }

        self.get_last_step_events()
    }

    /// Advances the game one tick with reusable caller-owned buffers.
    ///
    /// This method gives the same physics result and the same events as
    /// [`Arena::step_tick`]. It exchanges the temporary solver and contact
    /// buffers with `buffers` for one tick.
    ///
    /// Use one [`ArenaStepBuffers`] for each worker thread that steps many
    /// arenas. Reuse it between those arenas. Use [`Arena::step_tick`] for a
    /// single arena to avoid the storage exchange. Measure both methods with
    /// your arena count and worker count.
    ///
    /// The step sets the per-step solver flags and the contact-tracker flag for
    /// this arena before it uses them. The buffer set keeps no arena state,
    /// contact history, world state, or random-generator state.
    ///
    /// A successful step clears the buffers and keeps their capacity. If a panic
    /// occurs, the restore guard runs during unwinding. It returns the arena
    /// storage and clears the buffers before another arena can use them.
    ///
    /// The returned slice is only valid until the next step. Copy the events
    /// that you need to keep.
    ///
    /// ```no_run
    /// use rocketsim::{Arena, ArenaStepBuffers, GameMode};
    /// let mut arena = Arena::new(GameMode::TheVoid);
    /// let mut buffers = ArenaStepBuffers::new();
    /// for _ in 0..120 {
    ///     for event in arena.step_tick_with_buffers(&mut buffers) {
    ///         println!("{event:?}");
    ///     }
    /// }
    /// ```
    pub fn step_tick_with_buffers(&mut self, buffers: &mut ArenaStepBuffers) -> &[ArenaEvent] {
        let guard = ArenaBuffersGuard::swap_in(self, buffers);
        let _ = guard.arena.step_tick();
        drop(guard);
        self.get_last_step_events()
    }

    /// Ticks simulated so far (starts at 0, increments per [`Arena::step_tick`]).
    #[inline]
    pub const fn tick_count(&self) -> u64 {
        self.tick_count
    }

    /// The game mode this arena was built with.
    #[inline]
    pub const fn game_mode(&self) -> GameMode {
        self.config.game_mode
    }

    /// Current mutators (physics/rules). Initially set by `ArenaConfig`.
    #[inline]
    pub const fn mutator_config(&self) -> &MutatorConfig {
        &self.config.mutators
    }

    /// Replace active mutators without recreating this Arena.
    ///
    /// This keeps positions, velocities, timers, pad cooldown timestamps, and event
    /// history. It updates gravity, body mass and inertia, ball geometry and drag,
    /// and pad amount and cooldown values. A ball-radius or body-mass change clears
    /// persistent contact manifolds because cached geometry or impulses are stale.
    /// Other changes keep contact manifolds. A car mass change updates and wakes
    /// cars. A ball mass, radius, or drag change updates and wakes the ball. Gravity
    /// changes do not wake sleeping bodies. Body updates clear pending accumulators.
    /// Changing pad cooldown durations keeps each pad's pickup tick and applies the
    /// new duration to it. Pad membership is retained while disabled and refreshed
    /// before the first pickup check after re-enabling.
    ///
    /// # Panics
    ///
    /// Panics if either the current or new mass is not finite and strictly
    /// positive. The Arena remains unchanged when this validation fails.
    pub fn set_mutator_config(&mut self, mutators: MutatorConfig) {
        let old = self.config.mutators;
        assert!(
            old.car_mass.is_finite() && old.car_mass > 0.0,
            "runtime updates require an Arena with a finite, positive car mass"
        );
        assert!(
            old.ball_mass.is_finite() && old.ball_mass > 0.0,
            "runtime updates require an Arena with a finite, positive ball mass"
        );
        assert!(
            mutators.car_mass.is_finite() && mutators.car_mass > 0.0,
            "runtime car mass must be finite and strictly positive"
        );
        assert!(
            mutators.ball_mass.is_finite() && mutators.ball_mass > 0.0,
            "runtime ball mass must be finite and strictly positive"
        );

        let car_mass_changed = old.car_mass != mutators.car_mass;
        let ball_properties_changed = old.ball_radius != mutators.ball_radius
            || old.ball_mass != mutators.ball_mass
            || old.ball_drag != mutators.ball_drag;
        let geometry_changed = old.ball_radius != mutators.ball_radius
            || old.ball_mass != mutators.ball_mass
            || car_mass_changed;

        if old.gravity != mutators.gravity {
            self.bullet_world.set_gravity(mutators.gravity * UU_TO_BT);
        }

        if car_mass_changed {
            for car in &mut self.cars {
                let hitbox = car.info.config.collision_shape();
                let inertia = hitbox
                    .child_shape
                    .calculate_local_intertia(mutators.car_mass);
                let shape = CollisionShapes::Compound(hitbox);
                self.bullet_world.update_body_properties(
                    car.rigid_body_idx,
                    RigidBodyUpdateInfo {
                        shape,
                        mass: mutators.car_mass,
                        local_inertia: inertia,
                        friction: CAR_BASE_COEFS.friction,
                        restitution: CAR_BASE_COEFS.restitution,
                        linear_damping: 0.0,
                        invalidate_contacts: geometry_changed,
                    },
                );

                car.refresh_mass_dependent_state(mutators.car_mass);
                car.vel_impulse_cache = Vec3A::ZERO;
            }
        }

        if ball_properties_changed {
            let (ball_shape, ball_inertia) =
                Ball::make_ball_collision_shape(self.config.game_mode, &mutators);
            let ball_coefs = if self.config.game_mode == GameMode::Snowday {
                PUCK_COEFS
            } else {
                BALL_COEFS
            };

            self.bullet_world.update_body_properties(
                self.ball.rigid_body_idx,
                RigidBodyUpdateInfo {
                    shape: ball_shape,
                    mass: mutators.ball_mass,
                    local_inertia: ball_inertia,
                    friction: ball_coefs.friction,
                    restitution: ball_coefs.restitution,
                    linear_damping: mutators.ball_drag,
                    invalidate_contacts: geometry_changed,
                },
            );

            self.ball.state.wake();
        }

        if let Some(grid) = self.boost_pad_grid.as_mut() {
            grid.set_mutators(&mutators);
        }

        self.config.mutators = mutators;
    }

    /// Set ball motion, activation, and game-mode state.
    ///
    /// This method preserves the supplied activation state and deactivation
    /// timer without validation. Call [`BallState::wake`] on the snapshot to
    /// resume motion. Position and linear velocity pass through the physics
    /// units, so the reported values can differ by a rounding step. The pose
    /// also sets the inertia tensor and interpolation transform. Sleeping
    /// speed thresholds stay unchanged.
    /// For Heatseeker, also set `hs_info`. For Dropshot, also set `ds_info`.
    ///
    /// When the ball is active, stale collision contacts expire on the next
    /// tick. For a large teleport that needs a fresh contact history, call
    /// [`Arena::clear_persistent_manifolds`] before the next step.
    pub fn set_ball_state(&mut self, ball_state: BallState) {
        self.ball.set_state(
            &mut self.bullet_world.bodies_mut()[self.ball.rigid_body_idx],
            ball_state,
        );
    }

    /// Stop the ball and put it to sleep. Keep its deactivation timer.
    ///
    /// A collision that changes velocity can wake the ball. Use
    /// [`Arena::wake_ball`] to wake it without a collision. State edits preserve
    /// sleep unless you change the activation state.
    pub fn sleep_ball(&mut self) {
        let ball = &mut self.ball;
        let rb = &mut self.bullet_world.bodies_mut()[ball.rigid_body_idx];

        ball.state.phys.vel = Vec3A::ZERO;
        ball.state.phys.ang_vel = Vec3A::ZERO;
        rb.set_lin_vel(Vec3A::ZERO);
        rb.set_ang_vel(Vec3A::ZERO);
        rb.clear_accum_vels();

        rb.restore_activation_state(ActivationState::Sleeping);
        ball.state.activation_state = ActivationState::Sleeping;
        ball.state.deactivation_time = rb.deactivation_time;
    }

    /// Activate the ball and clear its deactivation timer.
    ///
    /// Keep its position, rotation, and velocity unchanged.
    pub fn wake_ball(&mut self) {
        self.ball.state.wake();
        self.bullet_world.bodies_mut()[self.ball.rigid_body_idx].force_activate();
    }

    /// Edit ball state in place. Synchronize its body as in [`Arena::set_ball_state`].
    ///
    /// Keep the activation state and deactivation timer unless you edit them.
    /// Call [`BallState::wake`] in the callback to resume motion.
    ///
    /// If the callback panics, completed edits remain. The body is synchronized
    /// during unwinding.
    pub fn edit_ball_state(&mut self, edit: impl FnOnce(&mut BallState)) {
        let rb = &mut self.bullet_world.bodies_mut()[self.ball.rigid_body_idx];
        let guard = StateEditGuard {
            target: &mut self.ball,
            sync: |ball: &mut Ball| ball.sync_state_to_body(rb),
        };
        edit(&mut guard.target.state);
    }

    /// Explicitly drop cached collision contacts.
    ///
    /// Opt-in for planning code reusing one arena across far-apart poses that
    /// needs fresh-arena matching. Normal per-tick replay corrections should
    /// NOT call this; auto-culling preserves continuity there.
    pub fn clear_persistent_manifolds(&mut self) {
        self.bullet_world.clear_persistent_manifolds();
    }

    /// Current ball state (updated after every [`Arena::step_tick`]).
    pub const fn get_ball_state(&self) -> &BallState {
        &self.ball.state
    }

    /// Count cached contact manifolds for reuse diagnostics.
    #[inline]
    #[must_use]
    pub fn num_persistent_manifolds(&self) -> usize {
        self.bullet_world.num_persistent_manifolds()
    }

    /// All current cars in add order. Indices match the `get_car_*/set_car_*` APIs.
    /// Removing a car shifts all later indices down by one.
    #[inline]
    pub const fn cars(&self) -> &Vec<Car> {
        &self.cars
    }

    /// Number of cars currently in the arena.
    #[inline]
    pub const fn num_cars(&self) -> usize {
        self.cars.len()
    }

    /// Immutable car info (team, hitbox preset). Panics if `car_idx` is OOB.
    pub fn get_car_info(&self, car_idx: usize) -> &CarInfo {
        &self.cars[car_idx].info
    }

    /// Current car state (updated after every [`Arena::step_tick`]).
    pub fn get_car_state(&self, car_idx: usize) -> &CarState {
        self.cars[car_idx].get_state()
    }

    /// Last controls set for a car (equals applied controls after the tick).
    pub fn get_car_controls(&self, car_idx: usize) -> &CarControls {
        &self.cars[car_idx].state.controls
    }

    /// Re-syncs the sticky wheel-contact gate after externally teleporting a car.
    ///
    /// Also updates the cached previous world-wheel count. The next step uses
    /// this gate instead of initializing it from the new wheel hits.
    /// Call after [`Arena::seed_car_state`] when the prior wheel gate is unknown.
    /// Normal `set_car_controls` + `step_tick` loops don't need this.
    pub fn refresh_car_sticky_gate(&mut self, car_idx: usize) {
        self.cars[car_idx].refresh_sticky_gate(&self.bullet_world);
    }

    /// Seed the prior world-wheel normals for the next step.
    ///
    /// Provide finite world-space normals in wheel order. Use `None` for a
    /// wheel that did not touch the world. An all-`None` array supplies a
    /// known empty set. The normals control sticky force and auto-roll only.
    /// They do not change ground flags, reported ray hits, or suspension.
    ///
    /// Call after [`Arena::seed_car_state`]. A state replacement, a contact
    /// reset, or a refresh of the sticky gate clears this seed. An in-place
    /// edit or [`Arena::refresh_car_contact_state`] leaves it in place.
    ///
    /// # Panics
    ///
    /// Panics if `car_idx` is out of bounds or a normal is not finite.
    pub fn seed_car_world_wheel_normals(&mut self, car_idx: usize, normals: [Option<Vec3A>; 4]) {
        self.cars[car_idx].seed_world_wheel_normals(normals);
    }

    /// Refresh wheel contacts at the current car pose without advancing time.
    ///
    /// Updates Bullet wheel contacts, exported wheel hits, grounding, the cached
    /// previous world-wheel count, and the sticky gate. Clears the stale world-contact normal; wheel queries do not
    /// reconstruct body contact manifolds. Applies no forces and keeps physics,
    /// tuning, and previous controls unchanged. Demoed cars keep empty contacts.
    /// Place all cars and the ball before refreshing contacts after a reset.
    /// For continuous corrections, [`Arena::refresh_car_contact_state`] preserves
    /// suspension history and the retained world-contact normal instead.
    /// Panics if `car_idx` is out of bounds.
    ///
    /// ```no_run
    /// # use rocketsim::{Arena, CarControls, CarCore, PhysState};
    /// # fn place_car(arena: &mut Arena, car_idx: usize, phys: PhysState) {
    /// arena.place_car(car_idx, CarCore::grounded(phys, 50.0));
    /// arena.refresh_car_contacts(car_idx);
    /// arena.set_car_controls(
    ///     car_idx,
    ///     CarControls {
    ///         jump: true,
    ///         ..CarControls::DEFAULT
    ///     },
    /// );
    /// // The next tick can jump without a warm-up tick.
    /// # }
    /// ```
    pub fn refresh_car_contacts(&mut self, car_idx: usize) {
        let car = &mut self.cars[car_idx];
        self.bullet_world.refresh_aabbs();
        car.refresh_contacts(&self.bullet_world);
    }

    /// Calculate exported wheel contacts and grounding from the current pose.
    ///
    /// Preserves Bullet wheel and suspension history, the sticky gate, and the
    /// retained world-contact normal. Does not advance time or apply forces.
    /// Keeps core state, tuning, and previous controls unchanged. Demoed cars
    /// get empty wheel contacts. Place all bodies before querying contacts.
    /// Use [`Arena::refresh_car_contacts`] for full contact initialization instead.
    /// Panics if `car_idx` is out of bounds.
    ///
    /// ```no_run
    /// # use rocketsim::{Arena, PhysState};
    /// # fn correct_car(arena: &mut Arena, car_idx: usize, phys: PhysState) {
    /// arena.edit_car_state(car_idx, |state| state.phys = phys);
    /// arena.refresh_car_contact_state(car_idx);
    /// # }
    /// ```
    pub fn refresh_car_contact_state(&mut self, car_idx: usize) {
        let car = &mut self.cars[car_idx];
        self.bullet_world.refresh_aabbs();
        car.refresh_contact_state(&self.bullet_world);
    }

    /// Convenience getter returning `(info, state)` together.
    pub fn get_car_info_and_state(&self, car_idx: usize) -> (&CarInfo, &CarState) {
        let car = &self.cars[car_idx];
        (&car.info, &car.state)
    }

    /// Place or reset a car from its primary state.
    ///
    /// Derives tuning from velocity, clamps boost to `0..=100`, and sets the
    /// jump and flip flags required by the supplied phase. Sets previous
    /// controls to the supplied controls.
    ///
    /// Clears transient wheel contacts, the previous world-wheel count,
    /// cached impulses, the sticky gate, and demo attribution. For a far
    /// teleport, also call [`Arena::clear_persistent_manifolds`]. Use
    /// [`Arena::refresh_car_contacts`] if you need contact state before the
    /// next tick. Use [`Arena::seed_car_state`] to keep supplied replay tuning.
    ///
    /// # Panics
    ///
    /// Panics if `car_idx` is out of bounds.
    pub fn place_car(&mut self, car_idx: usize, core: CarCore) {
        self.seed_car_state(car_idx, CarState::from(core));
        self.reset_car_transient_contacts(car_idx);
    }

    /// Seed a car's extra ball-hit history when an impulse occurred just
    /// before the next simulated tick but its original tick is not known.
    ///
    /// This records the current arena tick and blocks an extra impulse on
    /// the next step only. It does not move the car or change its velocity.
    ///
    /// # Panics
    ///
    /// Panics if `car_idx` is out of bounds.
    pub fn seed_car_previous_extra_hit(&mut self, car_idx: usize) {
        let state = &mut self.cars[car_idx].state;
        state.last_extra_hit_tick = Some(self.tick_count);
        state.cache.previous_extra_hit = Some(self.tick_count);
    }

    /// Deprecated name for [`Arena::place_car`].
    #[deprecated(since = "0.4.0", note = "use Arena::place_car instead")]
    pub fn set_car_state(&mut self, car_idx: usize, core: CarCore) {
        self.place_car(car_idx, core);
    }

    /// Seed the public car state from a replay or snapshot.
    ///
    /// Copies the supplied core, tuning, and cache. Position and linear
    /// velocity go through the physics units before the arena reports them.
    /// Resets the interpolation pose and clears cached impulses and
    /// accumulated velocities. Keeps the internal wheel contacts, the prior
    /// sticky-force gate, and retained collision manifolds. The inactive jump
    /// timer starts at zero if jump hold is active.
    ///
    /// For replay corrections, use [`Arena::refresh_car_sticky_gate`] when
    /// the prior wheel-contact gate is unknown. For a far teleport, also
    /// call [`Arena::clear_persistent_manifolds`]. Use [`Arena::place_car`] to
    /// reset contacts for normal placement, or [`Arena::clone`] for
    /// exact continuation.
    ///
    /// # Panics
    ///
    /// Panics if `car_idx` is out of bounds.
    pub fn seed_car_state(&mut self, car_idx: usize, state: CarState) {
        let car = &mut self.cars[car_idx];

        car.set_state(
            &mut self.bullet_world.bodies_mut()[car.rigid_body_idx],
            &state,
        );
    }

    /// Edit the public car state in place and synchronize the body.
    ///
    /// Synchronizes the body and clears cached impulses. Position and linear
    /// velocity go through the same unit conversion as in [`Arena::seed_car_state`].
    /// Keeps the prior sticky-force gate and leaves other unedited fields unchanged.
    ///
    /// # Panics
    ///
    /// Panics if `car_idx` is out of bounds. If `edit` panics and unwinds,
    /// completed edits remain and the body synchronizes during unwinding.
    ///
    /// ```no_run
    /// # use rocketsim::Arena;
    /// # fn restore_handbrake(arena: &mut Arena, car_idx: usize) {
    /// arena.edit_car_state(car_idx, |state| {
    ///     state.handbrake_val = 0.5;
    ///     state.jump_hold_broken = true;
    /// });
    /// # }
    /// ```
    pub fn edit_car_state(&mut self, car_idx: usize, edit: impl FnOnce(&mut CarState)) {
        let car = &mut self.cars[car_idx];
        let rb = &mut self.bullet_world.bodies_mut()[car.rigid_body_idx];
        let guard = StateEditGuard {
            target: car,
            sync: |car: &mut Car| car.sync_state_to_body(rb),
        };
        edit(&mut guard.target.state);
    }

    /// Clear a car's stored and Bullet contacts for planning reuse.
    ///
    /// Drops wheel raycasts/impulses, the sticky gate, exported wheel hits,
    /// grounding, and the world-contact normal. Keeps core state, tuning, and
    /// previous controls. Call [`Arena::refresh_car_contacts`] to query contacts
    /// at the new pose. Also clear persistent manifolds after far teleports.
    /// Do not call this between steps of a continuous replay. Use
    /// [`Arena::seed_car_world_wheel_normals`] to import a recorded wheel set.
    pub fn reset_car_transient_contacts(&mut self, car_idx: usize) {
        self.cars[car_idx].reset_transient_contacts();
    }

    /// Set boost, clamped to `0..100`. Leave all other state unchanged.
    ///
    /// Keeps contacts, tuning, jump history, and cached impulses.
    /// Use this instead of replacing car state to refill boost during simulation.
    pub fn set_car_boost(&mut self, car_idx: usize, boost: f32) {
        self.cars[car_idx].state.boost = boost.clamp(0.0, consts::car::boost::MAX);
    }

    /// Sets the inputs applied on the next [`Arena::step_tick`].
    ///
    /// Stored controls stay raw. Force consumers clamp analog inputs to
    /// `-1..1` (see [`CarControls::clamp`]).
    /// `jump` is edge-triggered (only the rising edge jumps/flips).
    pub fn set_car_controls(&mut self, car_idx: usize, controls: CarControls) {
        self.cars[car_idx].state.controls = controls;
    }

    /// Restore relative pair order for the live dynamic proxies.
    ///
    /// `car_order` lists arena car indices in the wanted order. `ball_position`
    /// is the number of cars before the ball. The call permutes the existing
    /// live dynamic proxy IDs as relative order keys. It does not change proxy
    /// IDs, body state, body indices, or car iteration order. Static pair
    /// placement does not change.
    ///
    /// Call this after adding all cars and before restoring contact manifolds
    /// or updating collision bounds. Returns `false` without changes if the
    /// list does not name each live car once, the ball position is out of
    /// range, or collision state is already present.
    pub fn restore_dynamic_proxy_order(
        &mut self,
        car_order: &[usize],
        ball_position: usize,
    ) -> bool {
        if car_order.len() != self.cars.len() || ball_position > car_order.len() {
            return false;
        }

        let bodies = self.bullet_world.bodies();
        let mut order = Vec::with_capacity(car_order.len() + 1);
        for &car_idx in car_order {
            let Some(car) = self.cars.get(car_idx) else {
                return false;
            };
            order.push(bodies[car.rigid_body_idx].get_broadphase_handle());
        }
        order.insert(
            ball_position,
            bodies[self.ball.rigid_body_idx].get_broadphase_handle(),
        );

        self.bullet_world.restore_dynamic_proxy_order(&order)
    }

    /// Restore the car order for the pre-physics and wheel updates.
    ///
    /// List each arena car index once. Wheel impulses can change the velocity
    /// of another car before its wheel update, so the result can depend on this order.
    /// This does not change indices, collision dispatch, or pad award order.
    ///
    /// The default is arena car index order. Adding or removing a car restores
    /// the default. An invalid list returns `false` without a change.
    pub fn restore_car_update_order(&mut self, car_order: &[usize]) -> bool {
        let count = self.cars.len();
        if car_order.len() != count {
            return false;
        }
        if car_order.iter().copied().eq(0..count) {
            self.car_update_order.clear();
            return true;
        }
        let mut seen = vec![false; count];
        for &car in car_order {
            let Some(slot) = seen.get_mut(car) else {
                return false;
            };
            if std::mem::replace(slot, true) {
                return false;
            }
        }
        self.car_update_order.clear();
        self.car_update_order.extend_from_slice(car_order);
        true
    }

    /// Restore the order in which simultaneous car hits add velocity to the ball.
    ///
    /// List each arena car index once, in the captured body order. This changes
    /// only the extra impulses, not the contact solver or the order of events.
    /// The default is arena car index order. Adding or removing a car restores
    /// that default. Returns `false` without a change if the list is invalid.
    pub fn restore_ball_extra_hit_order(&mut self, car_order: &[usize]) -> bool {
        let count = self.cars.len();
        if car_order.len() != count {
            return false;
        }
        if car_order.iter().copied().eq(0..count) {
            self.ball_extra_hit_ranks.clear();
            return true;
        }
        let mut ranks = vec![usize::MAX; count];
        for (rank, &car) in car_order.iter().enumerate() {
            let Some(slot) = ranks.get_mut(car) else {
                return false;
            };
            if *slot != usize::MAX {
                return false;
            }
            *slot = rank;
        }
        self.ball_extra_hit_ranks = ranks;
        true
    }

    /// Sets a car's dodge deadzone (`|yaw| + |pitch| + |roll|` must reach this to flip instead of double-jumping).
    ///
    /// Defaults to `0.5` (see [`CarBodyConfig::dodge_deadzone`]). `0.0` always flips on second jump,
    /// values above `3.0` never flip. Takes effect on the next [`Arena::step_tick`].
    /// Panics if `car_idx` is OOB.
    pub fn set_car_dodge_deadzone(&mut self, car_idx: usize, dodge_deadzone: f32) {
        let config = &mut self.cars[car_idx].info.config;
        *config = config.with_dodge_deadzone(dodge_deadzone);
    }

    /// Respawns a car at a random team respawn pad with spawn boost.
    ///
    /// Demoed cars normally respawn after `mutators.respawn_delay`. Use this
    /// method to respawn a car immediately.
    pub fn respawn_car(&mut self, car_idx: usize) {
        let car = &mut self.cars[car_idx];

        car.respawn(
            &mut self.bullet_world.bodies_mut()[car.rigid_body_idx],
            &mut self.rng,
            self.config.game_mode,
            self.config.mutators.car_spawn_boost_amount,
        );
    }

    /// Demolishes a car, disabling its physics until the respawn timer ends.
    ///
    /// Uses `mutators.respawn_delay` for the timer, matching demos from
    /// car-car collisions. The car auto-respawns via [`Arena::respawn_car`]
    /// logic once the timer expires; use [`Arena::respawn_car`] to force an
    /// immediate respawn instead of waiting.
    ///
    /// The exported pose and motion stay at the demolition tick result until
    /// the respawn. A collision demolition still finishes its tick.
    pub fn demolish_car(&mut self, car_idx: usize) {
        self.cars[car_idx].demolish(self.config.mutators.respawn_delay);
    }

    /// Returns pad cooldown and ordered car members. Membership uses the
    /// acquisition cylinder and hitbox retention box. A car appears on one pad
    /// only. The order preserves first entry while membership continues.
    ///
    /// # Panics
    ///
    /// Panics in `TheVoid`/`Dropshot` (no pads) or for an OOB index.
    #[must_use]
    pub fn get_boost_pad_state(&self, idx: usize) -> BoostPadState {
        let grid = self.boost_pad_grid.as_ref().unwrap();
        let cooldown = grid
            .gave_boost_tick_count(idx)
            .map_or(0.0, |gave_boost_tick| {
                let max_cooldown = grid.max_cooldown(idx);
                let time_since = ((self.tick_count() as i64 - gave_boost_tick) as f32) * TICK_TIME;
                (max_cooldown - time_since).max(0.0)
            });

        BoostPadState {
            cooldown,
            touching_car_idxs: grid.touching_car_idxs(idx).to_vec(),
        }
    }

    /// Restores pad cooldown and ordered membership. `cooldown <= 0` reactivates the pad.
    /// Add all cars before restoring this state. Invalid car IDs are discarded, and duplicate
    /// IDs in this list keep their first position. Do not restore one car on multiple pads.
    /// If restored data does so, the next tick keeps that car on the lowest-index pad that still
    /// retains it. Membership changes take effect on the next tick.
    pub fn set_boost_pad_state(&mut self, idx: usize, state: BoostPadState) {
        let car_count = self.cars.len();
        let tick_count = self.tick_count;
        self.boost_pad_grid
            .as_mut()
            .unwrap()
            .set_pad_state(idx, &state, car_count, tick_count);
    }

    /// Edit a local pad snapshot, then apply it with [`Arena::set_boost_pad_state`].
    ///
    /// Cooldown is derived from pickup ticks, so this editor uses a temporary value.
    /// Conversion keeps the setter's tick quantization. If the callback panics,
    /// the snapshot is not applied. Panics outside pad modes
    /// or for an out-of-bounds `idx`, as the getter does.
    pub fn edit_boost_pad_state(&mut self, idx: usize, edit: impl FnOnce(&mut BoostPadState)) {
        let mut state = self.get_boost_pad_state(idx);
        edit(&mut state);
        self.set_boost_pad_state(idx, state);
    }

    /// Static pad layout (`pos`, `is_big`). Order is RLBot/RLGym (Y, then X).
    #[must_use]
    pub fn get_boost_pad_config(&self, idx: usize) -> &BoostPadConfig {
        self.boost_pads()[idx].config()
    }

    pub(crate) fn boost_pads(&self) -> &[BoostPad] {
        self.boost_pad_grid.as_ref().unwrap().pads()
    }

    /// Number of pads (`0` in `TheVoid`/`Dropshot`; 34 Soccar, 20 Hoops).
    #[must_use]
    pub fn num_boost_pads(&self) -> usize {
        self.boost_pad_grid
            .as_ref()
            .map_or(0, BoostPadGrid::num_pads)
    }

    /// All pad cooldowns and ordered memberships in pad order.
    #[must_use]
    pub fn get_all_boost_pad_states(&self) -> Vec<BoostPadState> {
        (0..self.num_boost_pads())
            .map(|i| self.get_boost_pad_state(i))
            .collect()
    }

    /// All pad layouts in pad order.
    #[must_use]
    pub fn get_all_boost_pad_configs(&self) -> Vec<BoostPadConfig> {
        (0..self.num_boost_pads())
            .map(|i| *self.get_boost_pad_config(i))
            .collect()
    }

    /// Dropshot tile damage grid. Panics outside Dropshot.
    pub fn get_tile_states(&self) -> &TileStates {
        self.tile_states.as_ref().unwrap()
    }

    fn update_tile_states(&mut self) {
        let tile_states = &self.tile_states.as_ref().unwrap().states;
        for rb in self.bullet_world.bodies_mut() {
            if rb.user_idx != UserInfoType::DropshotTile {
                continue;
            }
            let team_idx = rb.user_pointer / consts::dropshot::NUM_TILES_PER_TEAM;
            let tile_idx = rb.user_pointer % consts::dropshot::NUM_TILES_PER_TEAM;
            if tile_states[team_idx][tile_idx] == TileDamageState::Broken {
                rb.collision_flags |= CollisionFlags::NoContactResponse;
            } else {
                rb.collision_flags &= !CollisionFlags::NoContactResponse;
            }
        }
    }

    /// Replaces the Dropshot tile grid and updates collision (broken tiles
    /// stop colliding). Also clears ball-only mode so tiles simulate.
    pub fn set_tile_states(&mut self, tile_states: TileStates) {
        self.tile_states = Some(tile_states);
        self.ball_only = false;
        self.update_tile_states();
    }

    /// Edit tile state in place. Update collision as in [`Arena::set_tile_states`].
    ///
    /// If the callback panics, completed edits remain. Collision flags and
    /// ball-only mode are updated during unwinding. Panics outside Dropshot,
    /// as the getter does.
    pub fn edit_tile_states(&mut self, edit: impl FnOnce(&mut TileStates)) {
        self.get_tile_states();
        let guard = StateEditGuard {
            target: self,
            sync: |arena: &mut Self| {
                arena.ball_only = false;
                arena.update_tile_states();
            },
        };
        edit(guard.target.tile_states.as_mut().unwrap());
    }

    /// Total tiles across both teams (`0` outside Dropshot, else 140).
    pub fn num_tiles(&self) -> usize {
        self.tile_states
            .as_ref()
            .map_or(0, |ts| ts.states[0].len() * ts.states.len())
    }

    /// Copy the public arena state for replay or inspection.
    ///
    /// The snapshot includes cars, the ball, boost pads, and tiles. It does
    /// not copy the physics world. Use [`Arena::clone`] to continue a
    /// simulation exactly from a captured tick.
    #[must_use]
    pub fn get_arena_state(&self) -> ArenaState {
        let cars = self
            .cars
            .iter()
            .map(|c| (c.info, c.state))
            .collect::<Vec<_>>();
        let ball = *self.get_ball_state();

        let boost_pads = (0..self.num_boost_pads())
            .map(|i| (*self.get_boost_pad_config(i), self.get_boost_pad_state(i)))
            .collect();

        ArenaState {
            game_mode: self.config.game_mode,
            tick_count: self.tick_count,
            cars,
            ball,
            boost_pads,
            tile_states: self.tile_states,
        }
    }

    /// Events from the last [`Arena::step_tick`] (same slice `step_tick` returned).
    ///
    /// Cleared at the start of each tick and by [`Arena::remove_car`].
    /// See [`ArenaEvent`] for variants.
    #[must_use]
    pub fn get_last_step_events(&self) -> &[ArenaEvent] {
        self.events.events()
    }

    /// Casts `N` rays against the arena (`None` on a miss).
    ///
    /// Fixed-size in and out (no allocation): pass `[RaycastQuery; N]`, get
    /// back the hit (if any) for each query in the same order. Rays run 4 at
    /// a time via SIMD, so multiples of 4 are fastest
    /// (e.g. `let [hit] = arena.cast_rays([query]);`).
    ///
    /// Short rays use the broadphase grid; rays longer than one grid cell
    /// (`ArenaConfig::max_aabb_len`, scaled by the memory-weight mode) fall
    /// back to checking every body, so any length works. Coordinates are in
    /// uu, like the rest of the API. Sphere rays use conservative advancement
    /// with a stop distance of 0.05 uu. A ray inside a sphere reports fraction
    /// zero when it moves inward. It does not report an exit hit. A ray at
    /// the sphere center has no valid normal and reports no hit.
    ///
    /// A query with `include_dynamics: false` ignores cars and the ball
    /// (a dynamic body hiding a wall reports a miss — split the batch if the
    /// static hit behind it matters).
    ///
    /// ```no_run
    /// # use rocketsim::{Arena, GameMode, RaycastQuery, init_from_default};
    /// # init_from_default(true).unwrap();
    /// # let arena = Arena::new(GameMode::Soccar);
    /// # let from = arena.get_ball_state().pos;
    /// # let to = from - glam::Vec3A::new(0., 0., 300.);
    /// let [hit] = arena.cast_rays([RaycastQuery {
    ///     from,
    ///     to,
    ///     include_dynamics: false,
    /// }]);
    /// if let Some(hit) = hit {
    ///     assert!(hit.hit_point.z >= 0.0);
    /// }
    /// ```
    #[must_use]
    pub fn cast_rays<const N: usize>(
        &self,
        ray_queries: [RaycastQuery; N],
    ) -> [Option<RaycastHitInfo>; N] {
        // Grid cell size mirrors `new_with_config` (there in uu, here in BT).
        let cell_size_uu = match self.config.mem_weight_mode {
            ArenaMemWeightMode::Light => (self.config.max_pos - self.config.min_pos).max_element(),
            ArenaMemWeightMode::Balanced => self.config.max_aabb_len * 3.0,
            ArenaMemWeightMode::Heavy => self.config.max_aabb_len,
        };
        let cell_size_sq = (cell_size_uu * UU_TO_BT) * (cell_size_uu * UU_TO_BT);

        let mut results = [None; N];
        for (chunk_idx, query_batch) in ray_queries.chunks(4).enumerate() {
            let (mut froms, mut tos) = ([Vec3A::ZERO; 4], [Vec3A::ZERO; 4]);
            for (i, query) in query_batch.iter().enumerate() {
                froms[i] = query.from * UU_TO_BT;
                tos[i] = query.to * UU_TO_BT;
            }

            let static_only = query_batch.iter().all(|q| !q.include_dynamics);
            let mut callback = ClosestQuadRayResultCallback::new(&froms, &tos, None);
            if static_only {
                callback.base.collision_filter_mask = CollisionFilterGroups::Static as u8;
            }

            let rays = QuadRayInfo::new(&froms, &tos);
            let is_long =
                (0..query_batch.len()).any(|i| froms[i].distance_squared(tos[i]) >= cell_size_sq);
            if is_long {
                // Global fallback: no grid limit, test every body directly.
                for body in self.bullet_world.bodies() {
                    if static_only && !body.is_static_obj() {
                        continue;
                    }
                    CollisionWorld::quad_ray_test(&rays, body, body.world_array_idx, &mut callback);
                }
            } else {
                self.bullet_world.ray_test(&rays, &mut callback);
            }

            for i in 0..query_batch.len() {
                let hit_obj_idx = callback.base.collision_obj_idx[i];
                let hit_info = match hit_obj_idx {
                    Some(obj_idx)
                        if !query_batch[i].include_dynamics
                            && !self.bullet_world.bodies()[obj_idx].is_static_obj() =>
                    {
                        None
                    }
                    Some(obj_idx) => Some(RaycastHitInfo {
                        hit_point: callback.hit_point_world[i] * BT_TO_UU,
                        hit_normal: callback.hit_normal_world[i],
                        hit_fraction: callback.base.closest_hit_fraction[i],
                        user_info: self.bullet_world.bodies()[obj_idx].user_idx,
                    }),
                    _ => None,
                };

                results[chunk_idx * 4 + i] = hit_info;
            }
        }

        results
    }

    /// Overlap test: would an object here collide with anything?
    ///
    /// Pass `Some(body_config)` to test a car hitbox, `None` to test the ball
    /// (built from the arena's game mode and mutators, so Snowday pucks
    /// work). Set `include_dynamics` to also test against cars and the ball.
    /// A ball query ignores the current ball because placement replaces it.
    /// Otherwise, when `include_dynamics` is `false`, only static arena
    /// geometry (walls, floor, ceiling) is checked.
    /// Useful for spawn-point checks and teleport validation without stepping
    /// the sim.
    ///
    /// Car checks use only the hitbox, not the wheels or suspension.
    /// A car at normal rest height (~17 uu) does *not* touch the floor. A
    /// `false` result means "no contact at this transform", not "the path
    /// here is clear" — use [`Arena::cast_rays`] for swept queries.
    ///
    /// ```no_run
    /// # use rocketsim::{Arena, CarBodyConfig, GameMode, init_from_default};
    /// # init_from_default(true).unwrap();
    /// # let arena = Arena::new(GameMode::Soccar);
    /// # let mut phys = arena.get_ball_state().phys;
    /// # phys.pos.z = 3000.0;
    /// // Mid-air ball: no overlap.
    /// assert!(!arena.test_collision(phys, None, false));
    /// // Same spot with a car hitbox (Octane is ~39 uu tall): still clear.
    /// assert!(!arena.test_collision(phys, Some(CarBodyConfig::OCTANE), false));
    /// ```
    #[must_use]
    pub fn test_collision(
        &self,
        phys: PhysState,
        car_config: Option<CarBodyConfig>,
        include_dynamics: bool,
    ) -> bool {
        let game_mode = self.config.game_mode;
        let pos_bt = phys.pos * UU_TO_BT;
        let world_trans = Affine3A {
            matrix3: phys.rot_mat,
            translation: pos_bt,
        };

        let query_is_ball = car_config.is_none();
        let (query_shape, query_aabb) = if let Some(config) = car_config {
            let hitbox = config.collision_shape();
            let aabb = hitbox.get_aabb(&world_trans);
            (CollisionShapes::Compound(hitbox), aabb)
        } else {
            let (shape, _) = Ball::make_ball_collision_shape(game_mode, &self.config.mutators);
            let aabb = shape.get_aabb(&world_trans);
            (shape, aabb)
        };

        // Query AABB is in Bullet units, so convert the arena bounds too.
        // Statics-only: anything outside the arena can't hit. With dynamics,
        // a car or the ball could be out of bounds, so test them anyway.
        if !include_dynamics {
            let arena_aabb = Aabb::new(
                self.config.min_pos * UU_TO_BT,
                self.config.max_pos * UU_TO_BT,
            );
            if !arena_aabb.intersects(&query_aabb) {
                return false;
            }
        }

        let mut rb_info = RigidBodyConstructionInfo::new(0.0, query_shape);
        rb_info.start_world_trans = world_trans;
        let mut query_body = RigidBody::new(rb_info);
        query_body.world_array_idx = usize::MAX;
        let mut callback = NopContactAddedCallback;

        for body in self.bullet_world.bodies() {
            if (!include_dynamics && !body.is_static_obj())
                || (query_is_ball && body.user_idx == UserInfoType::Ball)
            {
                continue;
            }

            let body_aabb = body.get_collision_shape().get_aabb(body.get_world_trans());
            if !query_aabb.intersects(&body_aabb) {
                continue;
            }

            let mut out = None;
            CollisionDispatcher::process_collision(&query_body, body, &mut callback, &mut out);
            if out.is_some() {
                return true;
            }
        }

        false
    }

    /// Return whether a registered [`Vis`] hook needs snapshots.
    pub fn is_vis_enabled(&self) -> bool {
        self.vis.as_ref().is_some_and(|vis| vis.is_active())
    }
}

/// A no-op contact callback used when only checking for collision existence.
struct NopContactAddedCallback;

impl ContactAddedCallback for NopContactAddedCallback {
    fn callback(
        &mut self,
        _contact_point: &mut ManifoldPoint,
        _body_a: &RigidBody,
        _body_b: &RigidBody,
        _idx: Option<usize>,
    ) {
    }
}

impl Arena {
    fn on_ball_tile_collision(&mut self, tile_idx: usize) {
        self.ball.on_dropshot_tile_collision(
            self.tile_states.as_mut().unwrap(),
            tile_idx,
            self.tick_count,
        );
    }

    fn on_ball_world_collision(&mut self, geometry: &ContactGeometry, rb_index: usize) {
        self.on_ball_world_collision_parts(
            rb_index,
            geometry.pos_world_on_b,
            geometry.normal_world_on_b,
        );
    }

    fn on_ball_world_collision_parts(
        &mut self,
        rb_index: usize,
        contact_point: Vec3A,
        contact_normal: Vec3A,
    ) {
        let contact_point = contact_point * BT_TO_UU;

        let rb = &mut self.bullet_world.bodies_mut()[rb_index];
        self.ball
            .on_world_hit(rb, self.config.game_mode, contact_normal);

        self.events.push(BallHitWorld(BallHitWorldEvent {
            contact_point,
            contact_normal,
        }));
    }

    fn on_car_ball_collision(
        &mut self,
        car_idx: usize,
        geometry: &ContactGeometry,
        ball_is_body_a: bool,
        ball_tick_start_vel: Vec3A,
    ) {
        let extra_hit_vel = self.ball.on_hit(
            &mut self.cars[car_idx],
            self.config.game_mode,
            &self.config.mutators,
            self.tick_count,
            ball_tick_start_vel,
        );
        if let Some(velocity) = extra_hit_vel {
            let rank = self
                .ball_extra_hit_ranks
                .get(car_idx)
                .copied()
                .unwrap_or(car_idx);
            self.contact_tracker
                .queue_ball_extra_hit(rank, self.events.events().len(), velocity);
        }

        let contact_point = if ball_is_body_a {
            geometry.pos_world_on_a
        } else {
            geometry.pos_world_on_b
        } * BT_TO_UU;

        self.events.push(ArenaEvent::CarHitBall(CarHitBallEvent {
            car_idx,
            contact_point,
            extra_hit_vel: Vec3A::ZERO,
        }));
    }

    fn apply_ball_extra_hits(&mut self) {
        let ball_rb = &mut self.bullet_world.bodies_mut()[self.ball.rigid_body_idx];
        for (event_idx, velocity_uu) in self.contact_tracker.drain_ball_extra_hits() {
            let before = ball_rb.lin_vel;
            let impulse = (velocity_uu * UU_TO_BT) * ball_rb.get_mass();
            ball_rb.add_impulse(Impulse::Linear(impulse), true, false);
            self.events.car_ball_hit_mut(event_idx).extra_hit_vel =
                (ball_rb.lin_vel - before) * BT_TO_UU;
        }
    }

    fn on_car_world_collision(&mut self, car_idx: usize, geometry: &ContactGeometry) {
        self.events.push(ArenaEvent::CarHitWorld(CarHitWorldEvent {
            car_idx,
            contact_point: geometry.pos_world_on_b * BT_TO_UU,
            contact_normal: geometry.normal_world_on_b,
        }));
        self.cars[car_idx].state.cache.world_contact_normal = Some(geometry.normal_world_on_b);
    }
}
