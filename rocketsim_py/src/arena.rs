//! Native arena binding and mesh-initialization helpers.
//!
//! The public Python facade lives in `rocketsim._arena`. This module exposes
//! the private `_Arena` class for advanced and visualization code. Native
//! methods take and return serde values. The typed classes in
//! `rocketsim._types` convert those values.

use std::{
    io,
    panic::{AssertUnwindSafe, catch_unwind},
};

use pyo3::{
    PyRefMut,
    exceptions::{PyIndexError, PyRuntimeError, PyTypeError, PyValueError},
    prelude::*,
    types::{PyBytes, PyDict, PyFloat, PyInt, PyString},
};
use rocketsim::{
    Arena, ArenaConfig, ArenaEvent, ArenaStepBuffers, BallState, BoostPadState, CarBodyConfig,
    CarControls, CarCore, CarState, CollisionMeshLocalFrame, GameMode, MutatorConfig, PhysState,
    RaycastQuery, Team, TileStates, Vec3A,
};
use serde::Serialize;

use crate::convert::{from_py, io_error, to_py};

type NativeEvent = (u64, Py<PyAny>);
type NativeEventList = Vec<NativeEvent>;
type NativeBatchEvents = Vec<NativeEventList>;

const CAR_STATE_EDIT_FIELDS: &[&str] = &[
    "phys",
    "controls",
    "has_jumped",
    "has_double_jumped",
    "has_flipped",
    "flip_rel_torque",
    "jump_ticks",
    "flip_time",
    "is_flipping",
    "is_jumping",
    "jump_hold_broken",
    "air_time",
    "air_time_since_jump",
    "boost",
    "handbrake_val",
    "is_supersonic",
    "supersonic_grace_timer",
    "time_since_boosted",
    "boosting_time",
    "is_boosting",
    "is_auto_flipping",
    "auto_flip_timer",
    "auto_flip_torque_scale",
    "bump_cooldown_timer",
    "bump_cooldown_victim",
    "last_extra_hit_tick",
    "is_demoed",
    "demo_respawn_timer",
];

const BALL_STATE_EDIT_FIELDS: &[&str] = &[
    "phys",
    "hs_info",
    "ds_info",
    "tick_count_since_kickoff",
    "activation_state",
    "deactivation_time",
];

const BOOST_PAD_STATE_EDIT_FIELDS: &[&str] = &["cooldown", "touching_car_idxs"];

const TILE_STATE_EDIT_FIELDS: &[&str] = &["states"];

/// A native simulation arena.
///
/// Use `rocketsim.Arena` for normal work. This class keeps the same native
/// semantics and returns serde dictionaries. A clone copies the physics
/// world, contacts, events, and random generator. `get_arena_state` is a
/// public snapshot, not an exact checkpoint. One `_Arena` uses exclusive
/// access. Do not use the same object from two threads or calls at once.
#[pyclass(name = "_Arena", module = "rocketsim._native")]
pub(crate) struct PyArena {
    pub(crate) inner: Arena,
    pub(crate) step_buffers: ArenaStepBuffers,
}

/// Reusable native step storage for one worker.
///
/// Use one value at a time on one thread. A step exchanges the storage with
/// one arena and restores it before the call returns. A conflicting borrow
/// raises `RuntimeError`. A copy allocates fresh storage.
#[pyclass(name = "_ArenaBuffers", module = "rocketsim._native")]
pub(crate) struct PyArenaBuffers {
    pub(crate) inner: ArenaStepBuffers,
}

impl Default for PyArenaBuffers {
    fn default() -> Self {
        Self {
            inner: ArenaStepBuffers::new(),
        }
    }
}

/// Registers the arena classes, functions, and constants.
pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<PyArena>()?;
    m.add_class::<PyArenaBuffers>()?;
    m.add(
        "ARENA_MESH_BASE_PATH",
        rocketsim::collision_mesh_file::COLLISION_MESH_BASE_PATH,
    )?;
    m.add_function(wrap_pyfunction!(arena_init, m)?)?;
    m.add_function(wrap_pyfunction!(arena_init_from_memory, m)?)?;
    m.add_function(wrap_pyfunction!(arena_is_initialized, m)?)?;
    m.add_function(wrap_pyfunction!(arena_loaded_mesh_modes, m)?)?;
    m.add_function(wrap_pyfunction!(arena_collision_mesh_info, m)?)?;
    m.add_function(wrap_pyfunction!(arena_step_many, m)?)?;
    Ok(())
}

#[pymethods]
impl PyArenaBuffers {
    #[new]
    fn new() -> Self {
        Self::default()
    }

    fn __copy__(&self) -> Self {
        Self::default()
    }

    fn __deepcopy__(&self, _memo: &Bound<'_, PyAny>) -> Self {
        Self::default()
    }

    fn __repr__(&self) -> String {
        "_ArenaBuffers()".to_owned()
    }
}

#[pymethods]
impl PyArena {
    /// Create an arena from a game mode and optional RNG seed.
    ///
    /// The game mode defaults to Soccar. `TheVoid` does not need collision
    /// meshes. Other modes need a completed `init` or `init_from_memory` call.
    #[new]
    #[pyo3(signature = (game_mode = None, seed = None))]
    fn new(
        py: Python<'_>,
        game_mode: Option<&Bound<'_, PyAny>>,
        seed: Option<u64>,
    ) -> PyResult<Self> {
        let game_mode = match game_mode {
            Some(value) => game_mode_from_py(py, value)?,
            None => GameMode::Soccar,
        };
        let mut config = ArenaConfig::new(game_mode);
        config.rng_seed = seed;
        create_arena(py, config)
    }

    /// Create an arena from a full `ArenaConfig`.
    #[staticmethod]
    fn from_config(py: Python<'_>, config: &Bound<'_, PyAny>) -> PyResult<Self> {
        let config = arena_config_from_py(py, config)?;
        create_arena(py, config)
    }

    /// Copy the arena for exact in-memory continuation.
    ///
    /// The clone steps like the original when you apply the same inputs in the
    /// same order. Step buffers stay local to the clone.
    fn clone(&self) -> Self {
        Self {
            inner: self.inner.clone(),
            step_buffers: ArenaStepBuffers::new(),
        }
    }

    fn __copy__(&self) -> Self {
        self.clone()
    }

    fn __deepcopy__(&self, _memo: &Bound<'_, PyAny>) -> Self {
        self.clone()
    }

    fn __repr__(&self) -> String {
        format!(
            "_Arena({:?}, tick_count={})",
            self.inner.game_mode(),
            self.inner.tick_count()
        )
    }

    fn __len__(&self) -> usize {
        self.inner.num_cars()
    }

    #[getter]
    fn tick_count(&self) -> u64 {
        self.inner.tick_count()
    }

    #[getter]
    fn game_mode(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        native_to_py(py, &self.inner.game_mode())
    }

    #[getter]
    fn config(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        native_to_py(py, self.inner.get_config())
    }

    /// Replace active mutators. The arena keeps its state and tick count.
    fn set_mutator_config(&mut self, py: Python<'_>, mutators: &Bound<'_, PyAny>) -> PyResult<()> {
        let mutators = mutator_config_from_py(py, mutators)?;
        self.inner.set_mutator_config(mutators);
        Ok(())
    }

    /// Add a car and return its arena index.
    ///
    /// Later removals change the indices of later cars. A failure here can
    /// leave the arena partly changed if the native broadphase is full.
    fn add_car(
        &mut self,
        py: Python<'_>,
        team: &Bound<'_, PyAny>,
        body: &Bound<'_, PyAny>,
    ) -> PyResult<usize> {
        let team = team_from_py(py, team)?;
        let body = car_body_from_py(py, body)?;
        match catch_unwind(AssertUnwindSafe(|| self.inner.add_car(team, body))) {
            Ok(car_idx) => Ok(car_idx),
            Err(_) => Err(PyRuntimeError::new_err(
                "could not add the car; the arena broadphase may be full",
            )),
        }
    }

    /// Remove one car. Each later car index decreases by one.
    fn remove_car(&mut self, car_idx: usize) -> PyResult<()> {
        check_car(&self.inner, car_idx)?;
        self.inner.remove_car(car_idx);
        Ok(())
    }

    /// Remove all cars. All old car indices become invalid.
    fn remove_cars(&mut self) {
        self.inner.remove_cars();
    }

    fn num_cars(&self) -> usize {
        self.inner.num_cars()
    }

    fn num_boost_pads(&self) -> usize {
        self.inner.num_boost_pads()
    }

    fn num_tiles(&self) -> usize {
        self.inner.num_tiles()
    }

    fn num_persistent_manifolds(&self) -> usize {
        self.inner.num_persistent_manifolds()
    }

    /// Copy the public arena snapshot.
    ///
    /// This is not a checkpoint. It does not copy the physics world or contact
    /// history. Use `clone` for exact continuation.
    fn get_arena_state(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        native_to_py(py, &self.inner.get_arena_state())
    }

    fn get_ball_state(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        native_to_py(py, self.inner.get_ball_state())
    }

    /// Set the full ball state. Values pass through without physics
    /// normalization.
    fn set_ball_state(&mut self, py: Python<'_>, state: &Bound<'_, PyAny>) -> PyResult<()> {
        let state: BallState = from_py(&to_native_value(py, state)?)?;
        validate_ball_state(&state)?;
        self.inner.set_ball_state(state);
        Ok(())
    }

    /// Edit ball state fields and synchronize the native body.
    ///
    /// Supply field names as keywords. The native edit keeps all fields that
    /// you do not supply.
    #[pyo3(signature = (**changes))]
    fn edit_ball_state(
        &mut self,
        py: Python<'_>,
        changes: Option<&Bound<'_, PyDict>>,
    ) -> PyResult<()> {
        let current = to_py(py, self.inner.get_ball_state())?;
        let merged = merge_changes(py, &current, changes, BALL_STATE_EDIT_FIELDS)?;
        let state: BallState = from_py(&merged)?;
        validate_ball_state(&state)?;
        self.inner.edit_ball_state(move |target| *target = state);
        Ok(())
    }

    fn sleep_ball(&mut self) {
        self.inner.sleep_ball();
    }

    fn wake_ball(&mut self) {
        self.inner.wake_ball();
    }

    fn get_car_info(&self, py: Python<'_>, car_idx: usize) -> PyResult<Py<PyAny>> {
        check_car(&self.inner, car_idx)?;
        native_to_py(py, self.inner.get_car_info(car_idx))
    }

    fn get_car_state(&self, py: Python<'_>, car_idx: usize) -> PyResult<Py<PyAny>> {
        check_car(&self.inner, car_idx)?;
        native_to_py(py, self.inner.get_car_state(car_idx))
    }

    fn get_car_controls(&self, py: Python<'_>, car_idx: usize) -> PyResult<Py<PyAny>> {
        check_car(&self.inner, car_idx)?;
        native_to_py(py, self.inner.get_car_controls(car_idx))
    }

    fn get_car_info_and_state(
        &self,
        py: Python<'_>,
        car_idx: usize,
    ) -> PyResult<(Py<PyAny>, Py<PyAny>)> {
        check_car(&self.inner, car_idx)?;
        let (info, state) = self.inner.get_car_info_and_state(car_idx);
        Ok((native_to_py(py, info)?, native_to_py(py, state)?))
    }

    /// Set raw controls. Analog values keep their sign and are not clamped.
    fn set_car_controls(
        &mut self,
        py: Python<'_>,
        car_idx: usize,
        controls: &Bound<'_, PyAny>,
    ) -> PyResult<()> {
        check_car(&self.inner, car_idx)?;
        let controls: CarControls = from_py(&to_native_value(py, controls)?)?;
        validate_controls(&controls)?;
        self.inner.set_car_controls(car_idx, controls);
        Ok(())
    }

    fn set_car_boost(&mut self, car_idx: usize, boost: f32) -> PyResult<()> {
        check_car(&self.inner, car_idx)?;
        validate_finite("boost", f64::from(boost))?;
        self.inner.set_car_boost(car_idx, boost);
        Ok(())
    }

    fn set_car_dodge_deadzone(&mut self, car_idx: usize, dodge_deadzone: f32) -> PyResult<()> {
        check_car(&self.inner, car_idx)?;
        validate_finite("dodge_deadzone", f64::from(dodge_deadzone))?;
        self.inner.set_car_dodge_deadzone(car_idx, dodge_deadzone);
        Ok(())
    }

    /// Place a car from core state and reset transient contacts.
    fn place_car(
        &mut self,
        py: Python<'_>,
        car_idx: usize,
        core: &Bound<'_, PyAny>,
    ) -> PyResult<()> {
        check_car(&self.inner, car_idx)?;
        let core: CarCore = from_py(&to_native_value(py, core)?)?;
        validate_car_core(&core)?;
        self.inner.place_car(car_idx, core);
        Ok(())
    }

    /// Seed a full car state from a replay or snapshot.
    fn seed_car_state(
        &mut self,
        py: Python<'_>,
        car_idx: usize,
        state: &Bound<'_, PyAny>,
    ) -> PyResult<()> {
        check_car(&self.inner, car_idx)?;
        let state: CarState = from_py(&to_native_value(py, state)?)?;
        validate_car_state(&state)?;
        self.inner.seed_car_state(car_idx, state);
        Ok(())
    }

    /// Edit car state fields and synchronize the native body.
    ///
    /// Supply field names as keywords. The native edit keeps the car's hidden
    /// contact cache unless a field changes it.
    #[pyo3(signature = (car_idx, **changes))]
    fn edit_car_state(
        &mut self,
        py: Python<'_>,
        car_idx: usize,
        changes: Option<&Bound<'_, PyDict>>,
    ) -> PyResult<()> {
        check_car(&self.inner, car_idx)?;
        let current = to_py(py, self.inner.get_car_state(car_idx))?;
        let merged = merge_changes(py, &current, changes, CAR_STATE_EDIT_FIELDS)?;
        let state: CarState = from_py(&merged)?;
        validate_car_state(&state)?;
        self.inner
            .edit_car_state(car_idx, move |target| copy_car_state(target, state));
        Ok(())
    }

    fn reset_car_transient_contacts(&mut self, car_idx: usize) -> PyResult<()> {
        check_car(&self.inner, car_idx)?;
        self.inner.reset_car_transient_contacts(car_idx);
        Ok(())
    }

    fn refresh_car_contacts(&mut self, car_idx: usize) -> PyResult<()> {
        check_car(&self.inner, car_idx)?;
        self.inner.refresh_car_contacts(car_idx);
        Ok(())
    }

    fn refresh_car_contact_state(&mut self, car_idx: usize) -> PyResult<()> {
        check_car(&self.inner, car_idx)?;
        self.inner.refresh_car_contact_state(car_idx);
        Ok(())
    }

    fn refresh_car_sticky_gate(&mut self, car_idx: usize) -> PyResult<()> {
        check_car(&self.inner, car_idx)?;
        self.inner.refresh_car_sticky_gate(car_idx);
        Ok(())
    }

    fn seed_car_previous_extra_hit(&mut self, car_idx: usize) -> PyResult<()> {
        check_car(&self.inner, car_idx)?;
        self.inner.seed_car_previous_extra_hit(car_idx);
        Ok(())
    }

    /// Seed the previous world-wheel normals. Pass four entries in wheel order.
    fn seed_car_world_wheel_normals(
        &mut self,
        py: Python<'_>,
        car_idx: usize,
        normals: &Bound<'_, PyAny>,
    ) -> PyResult<()> {
        check_car(&self.inner, car_idx)?;
        let values: Vec<Bound<'_, PyAny>> = normals
            .try_iter()
            .map_err(|_| PyTypeError::new_err("normals must be a sequence of four values"))?
            .collect::<PyResult<_>>()?;
        if values.len() != 4 {
            return Err(PyValueError::new_err(
                "normals must contain exactly four entries",
            ));
        }
        let mut parsed = [None; 4];
        for (slot, value) in parsed.iter_mut().zip(values) {
            if !value.is_none() {
                *slot = Some(extract_vec3(py, &value)?);
            }
        }
        self.inner.seed_car_world_wheel_normals(car_idx, parsed);
        Ok(())
    }

    fn clear_persistent_manifolds(&mut self) {
        self.inner.clear_persistent_manifolds();
    }

    fn reset_to_random_kickoff(&mut self, seed: Option<u64>) {
        self.inner.reset_to_random_kickoff(seed);
    }

    fn respawn_car(&mut self, car_idx: usize) -> PyResult<()> {
        check_car(&self.inner, car_idx)?;
        self.inner.respawn_car(car_idx);
        Ok(())
    }

    fn demolish_car(&mut self, car_idx: usize) -> PyResult<()> {
        check_car(&self.inner, car_idx)?;
        self.inner.demolish_car(car_idx);
        Ok(())
    }

    fn is_ball_scored(&self) -> bool {
        self.inner.is_ball_scored()
    }

    fn get_boost_pad_state(&self, py: Python<'_>, idx: usize) -> PyResult<Py<PyAny>> {
        check_pad(&self.inner, idx)?;
        native_to_py(py, &self.inner.get_boost_pad_state(idx))
    }

    fn set_boost_pad_state(
        &mut self,
        py: Python<'_>,
        idx: usize,
        state: &Bound<'_, PyAny>,
    ) -> PyResult<()> {
        check_pad(&self.inner, idx)?;
        let state: BoostPadState = from_py(&to_native_value(py, state)?)?;
        validate_boost_pad_state(&state)?;
        self.inner.set_boost_pad_state(idx, state);
        Ok(())
    }

    #[pyo3(signature = (idx, **changes))]
    fn edit_boost_pad_state(
        &mut self,
        py: Python<'_>,
        idx: usize,
        changes: Option<&Bound<'_, PyDict>>,
    ) -> PyResult<()> {
        check_pad(&self.inner, idx)?;
        let current = to_py(py, &self.inner.get_boost_pad_state(idx))?;
        let merged = merge_changes(py, &current, changes, BOOST_PAD_STATE_EDIT_FIELDS)?;
        let state: BoostPadState = from_py(&merged)?;
        validate_boost_pad_state(&state)?;
        self.inner.set_boost_pad_state(idx, state);
        Ok(())
    }

    fn get_boost_pad_config(&self, py: Python<'_>, idx: usize) -> PyResult<Py<PyAny>> {
        check_pad(&self.inner, idx)?;
        native_to_py(py, self.inner.get_boost_pad_config(idx))
    }

    fn get_all_boost_pad_states(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        native_to_py(py, &self.inner.get_all_boost_pad_states())
    }

    fn get_all_boost_pad_configs(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        native_to_py(py, &self.inner.get_all_boost_pad_configs())
    }

    fn get_tile_states(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        check_tiles(&self.inner)?;
        native_to_py(py, self.inner.get_tile_states())
    }

    fn set_tile_states(&mut self, py: Python<'_>, states: &Bound<'_, PyAny>) -> PyResult<()> {
        check_tiles(&self.inner)?;
        let states: TileStates = from_py(&to_native_value(py, states)?)?;
        self.inner.set_tile_states(states);
        Ok(())
    }

    #[pyo3(signature = (**changes))]
    fn edit_tile_states(
        &mut self,
        py: Python<'_>,
        changes: Option<&Bound<'_, PyDict>>,
    ) -> PyResult<()> {
        check_tiles(&self.inner)?;
        let current = to_py(py, self.inner.get_tile_states())?;
        let merged = merge_changes(py, &current, changes, TILE_STATE_EDIT_FIELDS)?;
        let states: TileStates = from_py(&merged)?;
        self.inner.set_tile_states(states);
        Ok(())
    }

    fn get_last_step_events(&self, py: Python<'_>) -> PyResult<NativeEventList> {
        let tick = self.inner.tick_count();
        let mut events = Vec::with_capacity(self.inner.get_last_step_events().len());
        for event in self.inner.get_last_step_events() {
            events.push((tick, native_to_py(py, event)?));
        }
        Ok(events)
    }

    /// Cast a sequence of rays. Each result is a hit or `None`.
    fn cast_rays(
        &self,
        py: Python<'_>,
        queries: &Bound<'_, PyAny>,
    ) -> PyResult<Vec<Option<Py<PyAny>>>> {
        let mut parsed = Vec::new();
        for query in queries
            .try_iter()
            .map_err(|_| PyTypeError::new_err("queries must be a sequence"))?
        {
            parsed.push(raycast_query_from_py(py, &query?)?);
        }

        let mut results = Vec::with_capacity(parsed.len());
        for chunk in parsed.chunks(4) {
            let mut batch = [RaycastQuery {
                from: Vec3A::ZERO,
                to: Vec3A::ZERO,
                include_dynamics: false,
            }; 4];
            for (slot, query) in batch.iter_mut().zip(chunk) {
                *slot = *query;
            }
            let hits = self.inner.cast_rays(batch);
            results.extend(hits.into_iter().take(chunk.len()));
        }

        let mut out = Vec::with_capacity(results.len());
        for hit in results {
            out.push(match hit {
                Some(hit) => Some(native_to_py(py, &hit)?),
                None => None,
            });
        }
        Ok(out)
    }

    fn cast_ray(&self, py: Python<'_>, query: &Bound<'_, PyAny>) -> PyResult<Option<Py<PyAny>>> {
        let query = raycast_query_from_py(py, query)?;
        let [hit] = self.inner.cast_rays([query]);
        match hit {
            Some(hit) => Ok(Some(native_to_py(py, &hit)?)),
            None => Ok(None),
        }
    }

    /// Test an overlap at a physics state without stepping the simulation.
    #[pyo3(signature = (phys, car_body = None, include_dynamics = false))]
    fn test_collision(
        &self,
        py: Python<'_>,
        phys: &Bound<'_, PyAny>,
        car_body: Option<&Bound<'_, PyAny>>,
        include_dynamics: bool,
    ) -> PyResult<bool> {
        let phys: PhysState = from_py(&to_native_value(py, phys)?)?;
        validate_phys_state("phys", &phys)?;
        let car_body = match car_body {
            Some(value) if !value.is_none() => Some(car_body_from_py(py, value)?),
            _ => None,
        };
        Ok(self.inner.test_collision(phys, car_body, include_dynamics))
    }

    /// Step one or more ticks and return `(tick, event)` pairs.
    ///
    /// Each event has the tick that produced it. Pass `buffers` to use
    /// caller-owned step storage. Do not use the same `_Arena` or
    /// `_ArenaBuffers` in a concurrent call. A conflicting borrow raises
    /// `RuntimeError`.
    #[pyo3(signature = (ticks = 1, *, buffers = None))]
    fn step_ticks(
        &mut self,
        py: Python<'_>,
        ticks: u64,
        buffers: Option<&Bound<'_, PyArenaBuffers>>,
    ) -> PyResult<NativeEventList> {
        let Self {
            inner,
            step_buffers,
        } = self;
        let mut external = buffers
            .map(|buffers| {
                buffers.try_borrow_mut().map_err(|error| {
                    PyRuntimeError::new_err(format!("ArenaBuffers is already in use: {error}"))
                })
            })
            .transpose()?;
        let buffers: &mut ArenaStepBuffers = match external.as_mut() {
            Some(buffers) => &mut buffers.inner,
            None => step_buffers,
        };

        let mut raw = Vec::new();
        py.detach(|| {
            for _ in 0..ticks {
                let tick = inner.tick_count() + 1;
                let events = inner.step_tick_with_buffers(buffers);
                raw.extend(events.iter().map(|event| (tick, *event)));
            }
        });

        let mut out = Vec::with_capacity(raw.len());
        for (tick, event) in raw {
            out.push((tick, native_to_py(py, &event)?));
        }
        Ok(out)
    }

    /// Advance one or more ticks without creating Python event values.
    ///
    /// Do not use the same `_Arena` or `_ArenaBuffers` in a concurrent call.
    /// A conflicting borrow raises `RuntimeError`.
    #[pyo3(signature = (ticks = 1, *, buffers = None))]
    fn advance_ticks(
        &mut self,
        py: Python<'_>,
        ticks: u64,
        buffers: Option<&Bound<'_, PyArenaBuffers>>,
    ) -> PyResult<()> {
        let Self {
            inner,
            step_buffers,
        } = self;
        let mut external = buffers
            .map(|buffers| {
                buffers.try_borrow_mut().map_err(|error| {
                    PyRuntimeError::new_err(format!("ArenaBuffers is already in use: {error}"))
                })
            })
            .transpose()?;
        let buffers: &mut ArenaStepBuffers = match external.as_mut() {
            Some(buffers) => &mut buffers.inner,
            None => step_buffers,
        };

        py.detach(|| {
            for _ in 0..ticks {
                inner.step_tick_with_buffers(buffers);
            }
        });
        Ok(())
    }
}

/// Initialize RocketSim from a collision-mesh folder.
///
/// The call loads every mode that has a subfolder. A successful call runs once
/// per process. `TheVoid` never needs meshes. Invalid mesh data raises
/// `ValueError` instead of a Rust panic.
#[pyfunction]
#[pyo3(signature = (path, *, silent = true))]
fn arena_init(py: Python<'_>, path: String, silent: bool) -> PyResult<()> {
    let outcome = py.detach(|| catch_unwind(AssertUnwindSafe(|| rocketsim::init(path, silent))));
    match outcome {
        Ok(result) => result.map_err(io_error),
        Err(_) => Err(PyValueError::new_err(
            "invalid collision mesh data; initialization failed",
        )),
    }
}

/// Initialize RocketSim from in-memory `.cmf` byte buffers.
///
/// `meshes` maps a game mode to its byte buffers. `local_frames` optionally
/// maps `(game_mode, mesh_hash)` to `(translation, vertices)`. Invalid mesh
/// data raises `ValueError` instead of a Rust panic.
#[pyfunction]
#[pyo3(signature = (meshes, local_frames = None, *, silent = true))]
fn arena_init_from_memory(
    py: Python<'_>,
    meshes: &Bound<'_, PyAny>,
    local_frames: Option<&Bound<'_, PyAny>>,
    silent: bool,
) -> PyResult<()> {
    let meshes = extract_mesh_files(py, meshes)?;
    let frames = extract_local_frames(py, local_frames)?;
    let outcome = py.detach(|| {
        catch_unwind(AssertUnwindSafe(|| {
            rocketsim::init_from_mem_with_local_frames(meshes, frames, silent)
        }))
    });
    match outcome {
        Ok(result) => result.map_err(io_error),
        Err(_) => Err(PyValueError::new_err(
            "invalid collision mesh data; initialization failed",
        )),
    }
}

/// Return `true` after a successful mesh initialization.
#[pyfunction]
fn arena_is_initialized() -> bool {
    rocketsim::is_initialized()
}

/// Return every game mode with loaded collision meshes.
#[pyfunction]
fn arena_loaded_mesh_modes(py: Python<'_>) -> PyResult<Py<PyAny>> {
    native_to_py(py, &rocketsim::loaded_mesh_modes())
}

/// Return inspection records for the loaded mesh files of one game mode.
///
/// Each record has the mesh hash, vertex and triangle counts, the component
/// translation in Bullet units, and whether local frame data exists.
#[pyfunction]
fn arena_collision_mesh_info(py: Python<'_>, game_mode: &Bound<'_, PyAny>) -> PyResult<Py<PyAny>> {
    let game_mode = game_mode_from_py(py, game_mode)?;
    let info = py
        .detach(|| -> io::Result<Vec<MeshFileInfo>> {
            let files = rocketsim::try_get_arena_collision_mesh_files(game_mode)?;
            Ok(files
                .iter()
                .map(|file| MeshFileInfo {
                    hash: file.get_hash(),
                    num_vertices: file.get_vertices().len(),
                    num_triangles: file.get_indices().len() / 3,
                    component_translation: file.component_translation(),
                    has_local_frame: file.local_frame().is_some(),
                })
                .collect())
        })
        .map_err(io_error)?;
    native_to_py(py, &info)
}

/// Step many arenas in parallel with one tick loop.
///
/// The arenas use the current Rayon pool when the list has two or more
/// entries. The call returns one event list for each arena, or `None` when
/// `events` is false. Do not pass the same arena twice. The call holds an
/// exclusive borrow of each listed arena until it returns; do not step a
/// listed arena from another thread at the same time. A conflicting borrow
/// raises `RuntimeError`.
#[pyfunction]
#[pyo3(signature = (arenas, ticks = 1, *, events = true))]
fn arena_step_many(
    py: Python<'_>,
    arenas: &Bound<'_, PyAny>,
    ticks: u64,
    events: bool,
) -> PyResult<Option<NativeBatchEvents>> {
    let mut objects: Vec<Bound<'_, PyArena>> = Vec::new();
    for arena in arenas
        .try_iter()
        .map_err(|_| PyTypeError::new_err("arenas must be a sequence"))?
    {
        let arena = arena?;
        objects.push(
            arena
                .cast_into::<PyArena>()
                .map_err(|_| PyTypeError::new_err("step_many expects _Arena values"))?,
        );
    }

    let mut refs: Vec<PyRefMut<'_, PyArena>> = Vec::with_capacity(objects.len());
    for arena in &objects {
        refs.push(arena.try_borrow_mut().map_err(|error| {
            PyRuntimeError::new_err(format!(
                "each arena can appear only once in a batch: {error}"
            ))
        })?);
    }

    if refs.is_empty() {
        return Ok(events.then(Vec::new));
    }

    // Build the native batch from exclusive borrows. No arena is moved, so a
    // panic cannot leave a placeholder behind.
    let mut borrowed: Vec<&mut Arena> = refs.iter_mut().map(|arena| &mut arena.inner).collect();

    let per_arena = py.detach(|| {
        let mut per_arena: Vec<Vec<(u64, ArenaEvent)>> = vec![Vec::new(); borrowed.len()];
        for _ in 0..ticks {
            Arena::step_batch_borrowed(&mut borrowed);
            if events {
                for (idx, arena) in borrowed.iter().enumerate() {
                    let tick = arena.tick_count();
                    per_arena[idx].extend(
                        arena
                            .get_last_step_events()
                            .iter()
                            .map(|event| (tick, *event)),
                    );
                }
            }
        }
        per_arena
    });

    if !events {
        return Ok(None);
    }

    let mut out = Vec::with_capacity(per_arena.len());
    for arena_events in per_arena {
        let mut converted = Vec::with_capacity(arena_events.len());
        for (tick, event) in arena_events {
            converted.push((tick, native_to_py(py, &event)?));
        }
        out.push(converted);
    }
    Ok(Some(out))
}

#[derive(Serialize)]
struct MeshFileInfo {
    hash: u32,
    num_vertices: usize,
    num_triangles: usize,
    component_translation: Vec3A,
    has_local_frame: bool,
}

fn create_arena(py: Python<'_>, config: ArenaConfig) -> PyResult<PyArena> {
    validate_arena_config(&config)?;
    let inner = py
        .detach(|| Arena::try_new_with_config(config))
        .map_err(io_error)?;
    Ok(PyArena {
        inner,
        step_buffers: ArenaStepBuffers::new(),
    })
}

fn native_to_py<T: Serialize + ?Sized>(py: Python<'_>, value: &T) -> PyResult<Py<PyAny>> {
    Ok(to_py(py, value)?.unbind())
}

fn check_car(arena: &Arena, car_idx: usize) -> PyResult<()> {
    if car_idx < arena.num_cars() {
        Ok(())
    } else {
        Err(PyIndexError::new_err(format!(
            "car index {car_idx} is out of range for {} cars",
            arena.num_cars()
        )))
    }
}

fn check_pad(arena: &Arena, idx: usize) -> PyResult<()> {
    let count = arena.num_boost_pads();
    if count == 0 {
        return Err(PyValueError::new_err("this game mode has no boost pads"));
    }
    if idx < count {
        Ok(())
    } else {
        Err(PyIndexError::new_err(format!(
            "boost pad index {idx} is out of range for {count} pads"
        )))
    }
}

fn check_tiles(arena: &Arena) -> PyResult<()> {
    if arena.num_tiles() == 0 {
        Err(PyValueError::new_err(
            "this game mode has no Dropshot tiles",
        ))
    } else {
        Ok(())
    }
}

fn merge_changes<'py>(
    py: Python<'py>,
    current: &Bound<'py, PyAny>,
    changes: Option<&Bound<'py, PyDict>>,
    allowed: &[&str],
) -> PyResult<Bound<'py, PyAny>> {
    let changes = changes
        .filter(|changes| !changes.is_empty())
        .ok_or_else(|| PyValueError::new_err("provide at least one field to edit"))?;
    let dict = current
        .cast::<PyDict>()
        .map_err(|_| PyRuntimeError::new_err("native state did not serialize to a mapping"))?;

    for (key, value) in changes.iter() {
        let name: String = key
            .extract()
            .map_err(|_| PyTypeError::new_err("edit field names must be strings"))?;
        if !allowed.contains(&name.as_str()) {
            return Err(PyValueError::new_err(format!(
                "unknown or protected edit field: {name}"
            )));
        }
        dict.set_item(key, to_native_value(py, &value)?)?;
    }

    Ok(current.clone())
}

fn copy_car_state(target: &mut CarState, source: CarState) {
    target.phys = source.phys;
    target.controls = source.controls;
    target.has_jumped = source.has_jumped;
    target.has_double_jumped = source.has_double_jumped;
    target.has_flipped = source.has_flipped;
    target.flip_rel_torque = source.flip_rel_torque;
    target.jump_ticks = source.jump_ticks;
    target.flip_time = source.flip_time;
    target.is_flipping = source.is_flipping;
    target.is_jumping = source.is_jumping;
    target.jump_hold_broken = source.jump_hold_broken;
    target.air_time = source.air_time;
    target.air_time_since_jump = source.air_time_since_jump;
    target.boost = source.boost;
    target.handbrake_val = source.handbrake_val;
    target.is_supersonic = source.is_supersonic;
    target.supersonic_grace_timer = source.supersonic_grace_timer;
    target.time_since_boosted = source.time_since_boosted;
    target.boosting_time = source.boosting_time;
    target.is_boosting = source.is_boosting;
    target.is_auto_flipping = source.is_auto_flipping;
    target.auto_flip_timer = source.auto_flip_timer;
    target.auto_flip_torque_scale = source.auto_flip_torque_scale;
    target.bump_cooldown_timer = source.bump_cooldown_timer;
    target.bump_cooldown_victim = source.bump_cooldown_victim;
    target.last_extra_hit_tick = source.last_extra_hit_tick;
    target.is_demoed = source.is_demoed;
    target.demo_respawn_timer = source.demo_respawn_timer;
}

fn to_native_value<'py>(py: Python<'py>, value: &Bound<'py, PyAny>) -> PyResult<Bound<'py, PyAny>> {
    if value.is_none()
        || value.is_instance_of::<PyInt>()
        || value.is_instance_of::<PyFloat>()
        || value.is_instance_of::<PyString>()
        || value.is_instance_of::<PyBytes>()
    {
        return Ok(value.clone());
    }

    let module = py.import("rocketsim._types").map_err(|error| {
        PyRuntimeError::new_err(format!(
            "cannot import rocketsim._types for typed value conversion: {error}"
        ))
    })?;
    module.getattr("to_native")?.call1((value,))
}

fn game_mode_from_py(py: Python<'_>, value: &Bound<'_, PyAny>) -> PyResult<GameMode> {
    if value.is_instance_of::<pyo3::types::PyBool>() {
        return Err(PyTypeError::new_err("a game mode cannot be a bool"));
    }
    if let Ok(name) = value.extract::<String>()
        && let Some(game_mode) = game_mode_from_name(&name)
    {
        return Ok(game_mode);
    }
    if let Ok(index) = value.extract::<i64>()
        && let Some(game_mode) = game_mode_from_index(index)
    {
        return Ok(game_mode);
    }

    let native = to_native_value(py, value)?;
    if let Ok(name) = native.extract::<String>()
        && let Some(game_mode) = game_mode_from_name(&name)
    {
        return Ok(game_mode);
    }
    if let Ok(index) = native.extract::<i64>()
        && let Some(game_mode) = game_mode_from_index(index)
    {
        return Ok(game_mode);
    }

    from_py(&native).map_err(|error| {
        PyValueError::new_err(format!(
            "invalid game mode; expected Soccar, Hoops, Heatseeker, Snowday, Dropshot, or TheVoid: {error}"
        ))
    })
}

fn game_mode_from_name(name: &str) -> Option<GameMode> {
    let name = name.trim().to_ascii_lowercase();
    match name.as_str() {
        "soccar" | "soccer" => Some(GameMode::Soccar),
        "hoops" | "basketball" => Some(GameMode::Hoops),
        "heatseeker" => Some(GameMode::Heatseeker),
        "snowday" => Some(GameMode::Snowday),
        "dropshot" => Some(GameMode::Dropshot),
        "thevoid" | "the_void" | "void" => Some(GameMode::TheVoid),
        _ => None,
    }
}

fn game_mode_from_index(index: i64) -> Option<GameMode> {
    match index {
        0 => Some(GameMode::Soccar),
        1 => Some(GameMode::Hoops),
        2 => Some(GameMode::Heatseeker),
        3 => Some(GameMode::Snowday),
        4 => Some(GameMode::Dropshot),
        5 => Some(GameMode::TheVoid),
        _ => None,
    }
}

fn team_from_py(py: Python<'_>, value: &Bound<'_, PyAny>) -> PyResult<Team> {
    if value.is_instance_of::<pyo3::types::PyBool>() {
        return Err(PyTypeError::new_err("a team cannot be a bool"));
    }
    if let Ok(name) = value.extract::<String>()
        && let Some(team) = team_from_name(&name)
    {
        return Ok(team);
    }
    if let Ok(index) = value.extract::<i64>()
        && let Some(team) = team_from_index(index)
    {
        return Ok(team);
    }

    let native = to_native_value(py, value)?;
    if let Ok(name) = native.extract::<String>()
        && let Some(team) = team_from_name(&name)
    {
        return Ok(team);
    }
    if let Ok(index) = native.extract::<i64>()
        && let Some(team) = team_from_index(index)
    {
        return Ok(team);
    }

    from_py(&native).map_err(|error| {
        PyValueError::new_err(format!("invalid team; expected Blue or Orange: {error}"))
    })
}

fn team_from_name(name: &str) -> Option<Team> {
    let name = name.trim().to_ascii_lowercase();
    match name.as_str() {
        "blue" | "team_blue" => Some(Team::Blue),
        "orange" | "team_orange" => Some(Team::Orange),
        _ => None,
    }
}

fn team_from_index(index: i64) -> Option<Team> {
    match index {
        0 => Some(Team::Blue),
        1 => Some(Team::Orange),
        _ => None,
    }
}

fn car_body_from_py(py: Python<'_>, value: &Bound<'_, PyAny>) -> PyResult<CarBodyConfig> {
    if value.is_instance_of::<pyo3::types::PyBool>() {
        return Err(PyTypeError::new_err("a car body cannot be a bool"));
    }
    if let Ok(name) = value.extract::<String>()
        && let Some(body) = car_body_from_name(&name)
    {
        return Ok(body);
    }
    if let Ok(index) = value.extract::<i64>()
        && let Some(body) = car_body_from_index(index)
    {
        return Ok(body);
    }

    let native = to_native_value(py, value)?;
    if let Ok(name) = native.extract::<String>()
        && let Some(body) = car_body_from_name(&name)
    {
        return Ok(body);
    }
    if let Ok(index) = native.extract::<i64>()
        && let Some(body) = car_body_from_index(index)
    {
        return Ok(body);
    }

    let body: CarBodyConfig = from_py(&native).map_err(|error| {
        PyValueError::new_err(format!("invalid car body configuration: {error}"))
    })?;
    validate_car_body(&body)?;
    Ok(body)
}

fn car_body_from_name(name: &str) -> Option<CarBodyConfig> {
    let name = name.trim().to_ascii_lowercase();
    match name.as_str() {
        "default" | "octane" => Some(CarBodyConfig::OCTANE),
        "dominus" => Some(CarBodyConfig::DOMINUS),
        "plank" => Some(CarBodyConfig::PLANK),
        "breakout" => Some(CarBodyConfig::BREAKOUT),
        "hybrid" => Some(CarBodyConfig::HYBRID),
        "merc" => Some(CarBodyConfig::MERC),
        "psyclops" => Some(CarBodyConfig::PSYCLOPS),
        _ => None,
    }
}

fn car_body_from_index(index: i64) -> Option<CarBodyConfig> {
    const BODIES: [CarBodyConfig; 7] = [
        CarBodyConfig::OCTANE,
        CarBodyConfig::DOMINUS,
        CarBodyConfig::PLANK,
        CarBodyConfig::BREAKOUT,
        CarBodyConfig::HYBRID,
        CarBodyConfig::MERC,
        CarBodyConfig::PSYCLOPS,
    ];
    usize::try_from(index)
        .ok()
        .and_then(|index| BODIES.get(index).copied())
}

fn arena_config_from_py(py: Python<'_>, value: &Bound<'_, PyAny>) -> PyResult<ArenaConfig> {
    let config: ArenaConfig = from_py(&to_native_value(py, value)?)?;
    validate_arena_config(&config)?;
    Ok(config)
}

fn mutator_config_from_py(py: Python<'_>, value: &Bound<'_, PyAny>) -> PyResult<MutatorConfig> {
    let mutators: MutatorConfig = from_py(&to_native_value(py, value)?)?;
    validate_mutators(&mutators)?;
    Ok(mutators)
}

fn raycast_query_from_py(py: Python<'_>, value: &Bound<'_, PyAny>) -> PyResult<RaycastQuery> {
    let query: RaycastQuery = from_py(&to_native_value(py, value)?)?;
    validate_vec3("raycast query from", query.from)?;
    validate_vec3("raycast query to", query.to)?;
    Ok(query)
}

fn extract_vec3(py: Python<'_>, value: &Bound<'_, PyAny>) -> PyResult<Vec3A> {
    let vector: Vec3A = from_py(&to_native_value(py, value)?)?;
    validate_vec3("vector", vector)?;
    Ok(vector)
}

fn extract_mesh_files(
    py: Python<'_>,
    meshes: &Bound<'_, PyAny>,
) -> PyResult<Vec<(GameMode, Vec<Vec<u8>>)>> {
    let dict = meshes.cast::<PyDict>().map_err(|_| {
        PyTypeError::new_err("meshes must be a mapping of game mode to byte buffers")
    })?;
    let mut out = Vec::with_capacity(dict.len());
    for (key, value) in dict.iter() {
        let game_mode = game_mode_from_py(py, &key)?;
        let mut buffers = Vec::new();
        if let Ok(bytes) = value.cast::<PyBytes>() {
            buffers.push(bytes.as_bytes().to_vec());
        } else {
            for item in value
                .try_iter()
                .map_err(|_| PyTypeError::new_err("each mesh set must be a sequence of bytes"))?
            {
                let item = item?;
                let bytes = item
                    .cast::<PyBytes>()
                    .map_err(|_| PyTypeError::new_err("each mesh must be a bytes value"))?;
                buffers.push(bytes.as_bytes().to_vec());
            }
        }
        out.push((game_mode, buffers));
    }
    Ok(out)
}

fn extract_local_frames(
    py: Python<'_>,
    local_frames: Option<&Bound<'_, PyAny>>,
) -> PyResult<Vec<((GameMode, u32), CollisionMeshLocalFrame)>> {
    let Some(local_frames) = local_frames else {
        return Ok(Vec::new());
    };

    let mut out = Vec::new();
    if let Ok(dict) = local_frames.cast::<PyDict>() {
        for (key, value) in dict.iter() {
            let (game_mode, hash) = local_frame_key(py, &key)?;
            let (translation, vertices) = local_frame_value(py, &value)?;
            out.push((
                (game_mode, hash),
                CollisionMeshLocalFrame {
                    translation,
                    vertices,
                },
            ));
        }
        return Ok(out);
    }

    for record in local_frames
        .try_iter()
        .map_err(|_| PyTypeError::new_err("local_frames must be a mapping or frame records"))?
    {
        let record = record?;
        let values: Vec<Bound<'_, PyAny>> = record
            .try_iter()
            .map_err(|_| PyTypeError::new_err("each frame record must be a sequence"))?
            .collect::<PyResult<_>>()?;
        let (game_mode, hash, translation, vertices) = match values.as_slice() {
            [game_mode, hash, value] => {
                let game_mode = game_mode_from_py(py, game_mode)?;
                let hash = extract_u32(hash)?;
                let (translation, vertices) = local_frame_value(py, value)?;
                (game_mode, hash, translation, vertices)
            }
            [game_mode, hash, translation, vertices] => {
                let game_mode = game_mode_from_py(py, game_mode)?;
                let hash = extract_u32(hash)?;
                let translation = extract_vec3(py, translation)?;
                let vertices = extract_vertices(py, vertices)?;
                (game_mode, hash, translation, vertices)
            }
            _ => {
                return Err(PyValueError::new_err(
                    "a frame record must have 3 or 4 entries",
                ));
            }
        };
        out.push((
            (game_mode, hash),
            CollisionMeshLocalFrame {
                translation,
                vertices,
            },
        ));
    }
    Ok(out)
}

fn local_frame_key(py: Python<'_>, key: &Bound<'_, PyAny>) -> PyResult<(GameMode, u32)> {
    if let Ok(dict) = key.cast::<PyDict>() {
        let game_mode = dict
            .get_item("game_mode")?
            .ok_or_else(|| PyValueError::new_err("local frame key needs a game_mode field"))?;
        let hash = dict
            .get_item("hash")?
            .ok_or_else(|| PyValueError::new_err("local frame key needs a hash field"))?;
        return Ok((game_mode_from_py(py, &game_mode)?, extract_u32(&hash)?));
    }

    let values: Vec<Bound<'_, PyAny>> = key
        .try_iter()
        .map_err(|_| PyTypeError::new_err("local frame keys must be (game_mode, hash) pairs"))?
        .collect::<PyResult<_>>()?;
    if values.len() != 2 {
        return Err(PyValueError::new_err(
            "a local frame key must have a game mode and a hash",
        ));
    }
    Ok((game_mode_from_py(py, &values[0])?, extract_u32(&values[1])?))
}

fn local_frame_value(py: Python<'_>, value: &Bound<'_, PyAny>) -> PyResult<(Vec3A, Vec<Vec3A>)> {
    if let Ok(dict) = value.cast::<PyDict>() {
        let translation = dict
            .get_item("translation")?
            .ok_or_else(|| PyValueError::new_err("local frame needs a translation field"))?;
        let vertices = dict
            .get_item("vertices")?
            .ok_or_else(|| PyValueError::new_err("local frame needs a vertices field"))?;
        return Ok((
            extract_vec3(py, &translation)?,
            extract_vertices(py, &vertices)?,
        ));
    }

    let values: Vec<Bound<'_, PyAny>> = value
        .try_iter()
        .map_err(|_| PyTypeError::new_err("local frame values must be (translation, vertices)"))?
        .collect::<PyResult<_>>()?;
    if values.len() != 2 {
        return Err(PyValueError::new_err(
            "a local frame value must have a translation and vertices",
        ));
    }
    Ok((
        extract_vec3(py, &values[0])?,
        extract_vertices(py, &values[1])?,
    ))
}

fn extract_vertices(py: Python<'_>, value: &Bound<'_, PyAny>) -> PyResult<Vec<Vec3A>> {
    let mut vertices = Vec::new();
    for vertex in value
        .try_iter()
        .map_err(|_| PyTypeError::new_err("vertices must be a sequence of vectors"))?
    {
        vertices.push(extract_vec3(py, &vertex?)?);
    }
    Ok(vertices)
}

fn extract_u32(value: &Bound<'_, PyAny>) -> PyResult<u32> {
    value
        .extract::<u32>()
        .map_err(|_| PyValueError::new_err("mesh hash must be an unsigned 32-bit integer"))
}

fn validate_finite(name: &str, value: f64) -> PyResult<()> {
    if value.is_finite() {
        Ok(())
    } else {
        Err(PyValueError::new_err(format!("{name} must be finite")))
    }
}

fn validate_nonnegative(name: &str, value: f32) -> PyResult<()> {
    validate_finite(name, f64::from(value))?;
    if value >= 0.0 {
        Ok(())
    } else {
        Err(PyValueError::new_err(format!(
            "{name} must be non-negative"
        )))
    }
}

fn validate_positive(name: &str, value: f32) -> PyResult<()> {
    validate_finite(name, f64::from(value))?;
    if value > 0.0 {
        Ok(())
    } else {
        Err(PyValueError::new_err(format!(
            "{name} must be strictly positive"
        )))
    }
}

fn validate_vec3(name: &str, value: Vec3A) -> PyResult<()> {
    if value.is_finite() {
        Ok(())
    } else {
        Err(PyValueError::new_err(format!(
            "{name} must contain only finite values"
        )))
    }
}

fn validate_phys_state(name: &str, phys: &PhysState) -> PyResult<()> {
    validate_vec3(&format!("{name}.pos"), phys.pos)?;
    validate_vec3(&format!("{name}.vel"), phys.vel)?;
    validate_vec3(&format!("{name}.ang_vel"), phys.ang_vel)?;
    if phys.rot_mat.is_finite() {
        Ok(())
    } else {
        Err(PyValueError::new_err(format!(
            "{name}.rot_mat must contain only finite values"
        )))
    }
}

fn validate_controls(controls: &CarControls) -> PyResult<()> {
    validate_finite("controls.throttle", f64::from(controls.throttle))?;
    validate_finite("controls.steer", f64::from(controls.steer))?;
    validate_finite("controls.pitch", f64::from(controls.pitch))?;
    validate_finite("controls.yaw", f64::from(controls.yaw))?;
    validate_finite("controls.roll", f64::from(controls.roll))
}

fn validate_car_core(core: &CarCore) -> PyResult<()> {
    validate_phys_state("core.phys", &core.phys)?;
    validate_controls(&core.controls)?;
    validate_vec3("core.flip_rel_torque", core.flip_rel_torque)?;
    for (name, value) in [
        ("core.flip_time", core.flip_time),
        ("core.air_time_since_jump", core.air_time_since_jump),
        ("core.boost", core.boost),
        ("core.auto_flip_timer", core.auto_flip_timer),
        ("core.auto_flip_torque_scale", core.auto_flip_torque_scale),
        ("core.bump_cooldown_timer", core.bump_cooldown_timer),
        ("core.demo_respawn_timer", core.demo_respawn_timer),
    ] {
        validate_finite(name, f64::from(value))?;
    }
    Ok(())
}

fn validate_car_state(state: &CarState) -> PyResult<()> {
    validate_phys_state("state.phys", &state.phys)?;
    validate_controls(&state.controls)?;
    validate_vec3("state.flip_rel_torque", state.flip_rel_torque)?;
    for (name, value) in [
        ("state.flip_time", state.flip_time),
        ("state.air_time", state.air_time),
        ("state.air_time_since_jump", state.air_time_since_jump),
        ("state.boost", state.boost),
        ("state.handbrake_val", state.handbrake_val),
        ("state.supersonic_grace_timer", state.supersonic_grace_timer),
        ("state.time_since_boosted", state.time_since_boosted),
        ("state.boosting_time", state.boosting_time),
        ("state.auto_flip_timer", state.auto_flip_timer),
        ("state.auto_flip_torque_scale", state.auto_flip_torque_scale),
        ("state.bump_cooldown_timer", state.bump_cooldown_timer),
        ("state.demo_respawn_timer", state.demo_respawn_timer),
    ] {
        validate_finite(name, f64::from(value))?;
    }
    Ok(())
}

fn validate_ball_state(state: &BallState) -> PyResult<()> {
    validate_phys_state("state.phys", &state.phys)?;
    validate_finite(
        "state.hs_info.cur_target_speed",
        f64::from(state.hs_info.cur_target_speed),
    )?;
    validate_finite(
        "state.hs_info.time_since_hit",
        f64::from(state.hs_info.time_since_hit),
    )?;
    validate_finite(
        "state.ds_info.accumulated_hit_force",
        f64::from(state.ds_info.accumulated_hit_force),
    )?;
    validate_finite(
        "state.ds_info.recent_hit_force",
        f64::from(state.ds_info.recent_hit_force),
    )?;
    validate_nonnegative("state.deactivation_time", state.deactivation_time)
}

fn validate_boost_pad_state(state: &BoostPadState) -> PyResult<()> {
    validate_finite("state.cooldown", f64::from(state.cooldown))
}

fn validate_wheel_pair(name: &str, wheels: rocketsim::WheelPairConfig) -> PyResult<()> {
    validate_positive(&format!("{name}.wheel_radius"), wheels.wheel_radius)?;
    validate_nonnegative(
        &format!("{name}.suspension_rest_length"),
        wheels.suspension_rest_length,
    )?;
    validate_vec3(
        &format!("{name}.connection_point_offset"),
        wheels.connection_point_offset,
    )
}

fn validate_car_body(body: &CarBodyConfig) -> PyResult<()> {
    let hitbox = body.hitbox_size();
    validate_vec3("body.hitbox_size", hitbox)?;
    if hitbox.min_element() <= 0.0 {
        return Err(PyValueError::new_err(
            "body.hitbox_size must be strictly positive on every axis",
        ));
    }
    validate_vec3("body.hitbox_pos_offset", body.hitbox_pos_offset())?;
    validate_wheel_pair("body.front_wheels", body.front_wheels())?;
    validate_wheel_pair("body.back_wheels", body.back_wheels())?;
    validate_finite("body.dodge_deadzone", f64::from(body.dodge_deadzone()))?;
    if let Some(height) = body.respawn_height_uu() {
        validate_finite("body.respawn_height_uu", f64::from(height))?;
    }
    Ok(())
}

fn validate_mutators(mutators: &MutatorConfig) -> PyResult<()> {
    validate_vec3("mutators.gravity", mutators.gravity)?;
    validate_positive("mutators.car_mass", mutators.car_mass)?;
    validate_positive("mutators.ball_mass", mutators.ball_mass)?;
    validate_positive("mutators.ball_radius", mutators.ball_radius)?;
    validate_nonnegative(
        "mutators.car_max_boost_amount",
        mutators.car_max_boost_amount,
    )?;
    for (name, value) in [
        ("mutators.ball_max_speed", mutators.ball_max_speed),
        ("mutators.ball_drag", mutators.ball_drag),
        ("mutators.jump_accel", mutators.jump_accel),
        (
            "mutators.jump_immediate_force",
            mutators.jump_immediate_force,
        ),
        ("mutators.boost_accel_ground", mutators.boost_accel_ground),
        ("mutators.boost_accel_air", mutators.boost_accel_air),
        (
            "mutators.boost_used_per_second",
            mutators.boost_used_per_second,
        ),
        ("mutators.respawn_delay", mutators.respawn_delay),
        ("mutators.bump_cooldown_time", mutators.bump_cooldown_time),
        (
            "mutators.car_spawn_boost_amount",
            mutators.car_spawn_boost_amount,
        ),
        (
            "mutators.boost_pad_amount_small",
            mutators.boost_pad_amount_small,
        ),
        (
            "mutators.boost_pad_amount_big",
            mutators.boost_pad_amount_big,
        ),
        (
            "mutators.boost_pad_cooldown_big",
            mutators.boost_pad_cooldown_big,
        ),
        (
            "mutators.boost_pad_cooldown_small",
            mutators.boost_pad_cooldown_small,
        ),
        (
            "mutators.ball_hit_extra_force_scale",
            mutators.ball_hit_extra_force_scale,
        ),
        ("mutators.bump_force_scale", mutators.bump_force_scale),
        (
            "mutators.recharge_boost_per_second",
            mutators.recharge_boost_per_second,
        ),
        (
            "mutators.recharge_boost_delay",
            mutators.recharge_boost_delay,
        ),
        (
            "mutators.goal_base_threshold_y",
            mutators.goal_base_threshold_y,
        ),
    ] {
        validate_finite(name, f64::from(value))?;
    }
    for (name, value) in [
        ("mutators.respawn_delay", mutators.respawn_delay),
        ("mutators.bump_cooldown_time", mutators.bump_cooldown_time),
        (
            "mutators.boost_pad_cooldown_big",
            mutators.boost_pad_cooldown_big,
        ),
        (
            "mutators.boost_pad_cooldown_small",
            mutators.boost_pad_cooldown_small,
        ),
        (
            "mutators.recharge_boost_per_second",
            mutators.recharge_boost_per_second,
        ),
        (
            "mutators.recharge_boost_delay",
            mutators.recharge_boost_delay,
        ),
    ] {
        validate_nonnegative(name, value)?;
    }
    Ok(())
}

fn validate_arena_config(config: &ArenaConfig) -> PyResult<()> {
    validate_mutators(&config.mutators)?;
    validate_vec3("config.min_pos", config.min_pos)?;
    validate_vec3("config.max_pos", config.max_pos)?;
    if config.min_pos.x >= config.max_pos.x
        || config.min_pos.y >= config.max_pos.y
        || config.min_pos.z >= config.max_pos.z
    {
        return Err(PyValueError::new_err(
            "config.min_pos must be less than config.max_pos on every axis",
        ));
    }
    validate_positive("config.max_aabb_len", config.max_aabb_len)?;
    if let Some(pads) = &config.custom_boost_pads {
        for (idx, pad) in pads.iter().enumerate() {
            validate_vec3(&format!("config.custom_boost_pads[{idx}].pos"), pad.pos)?;
        }
    }
    Ok(())
}
