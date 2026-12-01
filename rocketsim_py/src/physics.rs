//! Advanced low-level physics and RLBot v5 observation bindings.
//!
//! This module wraps [`rocketsim::physics`] and [`rocketsim::rlbot::v5`].
//! The Python package exposes the supported classes and functions in
//! `rocketsim.physics` and `rocketsim.rlbot`. The `_native` extension keeps
//! the low-level value classes private.
//!
//! # Units
//!
//! The physics body and contact values use native Bullet units. One native
//! unit is 50 Unreal units (uu). See [`rocketsim::consts::BT_TO_UU`].
//! Positions, bounds, contact distances, and thresholds use native units.
//! Angles use radians. Local points use the body frame. World points and
//! normals use the world frame.
//!
//! # Body handles
//!
//! A body handle is valid only for the arena and body layout that made it.
//! [`rocketsim::Arena::remove_car`] and [`rocketsim::Arena::remove_cars`]
//! shift body indexes. Get the handles again after a roster change. A handle
//! is not stable across arenas. An out-of-range index is an error. An old
//! in-range index can name a different body, and validation cannot detect it.
//!
//! The binding keeps only the body index in the Python handle. It does not
//! store a native checkpoint and it does not restore a handle.

use pyo3::{
    exceptions::{PyIndexError, PyValueError},
    prelude::*,
    types::{PyAny, PyModule},
};
use rocketsim::{
    Arena, CarState, Mat3A, MutatorConfig, UserInfoType, Vec3A, consts,
    physics::{
        BodyId as NativeBodyId, BodyInfo as NativeBodyInfo, BodyState as NativeBodyState,
        ContactManifold as NativeContactManifold, ContactPoint as NativeContactPoint,
        MAX_CONTACT_POINTS, StateError,
    },
    rlbot::v5::{
        self, BoostHistory as NativeBoostHistory, CarObservation as NativeCarObservation,
        CarObserver as NativeCarObserver, NO_DEMO_TIMEOUT,
    },
};
use serde::Serialize;

use crate::{
    arena::PyArena,
    convert::{from_py, to_py},
};

/// Handle for one physics body in one arena.
///
/// The handle holds the native body index. A car index is a different value.
/// This class does not implement `__index__` or `__int__`, so Python cannot
/// use a body handle as a car index by accident.
///
/// A handle is valid only for the current body layout. `add_car`,
/// `remove_car`, and `remove_cars` change the layout. Read the handles again
/// after such a change. An out-of-range handle raises `IndexError` at use.
/// An old in-range handle can name a different body, and this module cannot
/// detect it.
#[pyclass(name = "BodyId", frozen, eq, hash, module = "rocketsim._native")]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) struct BodyId {
    index: usize,
}

#[pymethods]
impl BodyId {
    /// Make a body handle from a native body index.
    ///
    /// The constructor does not check the index. The native operation checks
    /// the index on use. Prefer `ball_body_id`, `car_body_id`, or `body_ids`.
    #[new]
    #[pyo3(signature = (index))]
    fn new(index: usize) -> Self {
        Self { index }
    }

    /// Native body index.
    ///
    /// The index is not stable across body removal. See the class
    /// documentation.
    #[getter]
    fn index(&self) -> usize {
        self.index
    }

    fn __repr__(&self) -> String {
        format!("BodyId({})", self.index)
    }
}

/// Read-only description of one physics body.
///
/// Use `physics.body_info` to read it. All values use native Bullet units.
#[pyclass(name = "_BodyInfo", frozen, module = "rocketsim._native")]
#[derive(Clone, Copy, Debug)]
pub(crate) struct PyBodyInfo(NativeBodyInfo);

#[pymethods]
impl PyBodyInfo {
    /// Body kind spelling. Python maps it to `rocketsim._types.UserInfoType`.
    #[getter]
    fn kind(&self) -> &'static str {
        user_info_name(self.0.kind)
    }

    /// World-space body position in native units.
    #[getter]
    fn world_position(&self) -> (f32, f32, f32) {
        vec3_tuple(self.0.world_transform.translation)
    }

    /// World-space rotation basis as nine values in column order.
    #[getter]
    fn world_basis(&self) -> Vec<f32> {
        mat3_values(self.0.world_transform.matrix3)
    }

    /// World-space axis-aligned bounds minimum in native units.
    #[getter]
    fn aabb_min(&self) -> (f32, f32, f32) {
        vec3_tuple(self.0.aabb.min)
    }

    /// World-space axis-aligned bounds maximum in native units.
    #[getter]
    fn aabb_max(&self) -> (f32, f32, f32) {
        vec3_tuple(self.0.aabb.max)
    }

    /// Contact breaking threshold in native units.
    #[getter]
    fn contact_breaking_threshold(&self) -> f32 {
        self.0.contact_breaking_threshold
    }

    /// Contact processing threshold in native units.
    #[getter]
    fn contact_processing_threshold(&self) -> f32 {
        self.0.contact_processing_threshold
    }

    /// Broadphase ordering key. The key is not a body identity.
    #[getter]
    fn collision_order(&self) -> usize {
        self.0.collision_order
    }

    /// Convert a body-frame point to the world frame.
    ///
    /// The input uses the native serde shape of `rocketsim._types.Vec3`.
    /// The result is a three-item `(x, y, z)` tuple in native units.
    fn world_point(&self, local_point: &Bound<'_, PyAny>) -> PyResult<(f32, f32, f32)> {
        let local = from_py::<Vec3A>(local_point)?;
        Ok(vec3_tuple(self.0.world_point(local)))
    }

    fn __repr__(&self) -> String {
        format!(
            "_BodyInfo(kind={}, collision_order={})",
            user_info_name(self.0.kind),
            self.0.collision_order
        )
    }
}

/// Low-level body values.
///
/// The normal state setters compute these values from the body pose. Use this
/// class only when a caller must keep values that differ from the computed
/// values. The constructor does not validate. Use `physics.validate_body_state`
/// or a native setter to validate.
#[pyclass(name = "_BodyState", frozen, module = "rocketsim._native")]
#[derive(Clone, Copy, Debug)]
pub(crate) struct PyBodyState(NativeBodyState);

#[pymethods]
impl PyBodyState {
    /// Build low-level body values.
    ///
    /// The two matrices use the native serde shape of `rocketsim._types.Mat3`.
    /// Each matrix is nine values in column order. The thresholds use native
    /// units per second and radians per second.
    #[new]
    #[pyo3(signature = (
        inv_inertia_tensor_world,
        interp_world_basis,
        linear_sleeping_threshold,
        angular_sleeping_threshold
    ))]
    fn new(
        inv_inertia_tensor_world: &Bound<'_, PyAny>,
        interp_world_basis: &Bound<'_, PyAny>,
        linear_sleeping_threshold: f32,
        angular_sleeping_threshold: f32,
    ) -> PyResult<Self> {
        Ok(Self(NativeBodyState {
            inv_inertia_tensor_world: from_py::<Mat3A>(inv_inertia_tensor_world)?,
            interp_world_basis: from_py::<Mat3A>(interp_world_basis)?,
            linear_sleeping_threshold,
            angular_sleeping_threshold,
        }))
    }

    /// World-space inverse inertia tensor as nine values in column order.
    #[getter]
    fn inv_inertia_tensor_world(&self) -> Vec<f32> {
        mat3_values(self.0.inv_inertia_tensor_world)
    }

    /// Interpolation rotation basis as nine values in column order.
    #[getter]
    fn interp_world_basis(&self) -> Vec<f32> {
        mat3_values(self.0.interp_world_basis)
    }

    /// Linear sleeping speed threshold in native units per second.
    #[getter]
    fn linear_sleeping_threshold(&self) -> f32 {
        self.0.linear_sleeping_threshold
    }

    /// Angular sleeping speed threshold in radians per second.
    #[getter]
    fn angular_sleeping_threshold(&self) -> f32 {
        self.0.angular_sleeping_threshold
    }

    fn __repr__(&self) -> String {
        format!(
            "_BodyState(linear_sleeping_threshold={}, angular_sleeping_threshold={})",
            self.0.linear_sleeping_threshold, self.0.angular_sleeping_threshold
        )
    }
}

/// One retained contact point.
///
/// All values use native Bullet units. Vectors use the native serde shape of
/// `rocketsim._types.Vec3`. The constructor does not validate. Use
/// `physics.validate_contact_manifolds` or a native setter to validate.
#[pyclass(name = "_ContactPoint", frozen, module = "rocketsim._native")]
#[derive(Clone, Copy, Debug)]
pub(crate) struct PyContactPoint(NativeContactPoint);

#[pymethods]
impl PyContactPoint {
    /// Build one contact point.
    ///
    /// The vectors use the native serde shape of `rocketsim._types.Vec3`.
    #[new]
    #[pyo3(signature = (
        local_point_a,
        local_point_b,
        pos_world_on_a,
        pos_world_on_b,
        normal_world_on_b,
        distance,
        combined_friction,
        combined_restitution,
        applied_impulse,
        is_special
    ))]
    #[allow(clippy::too_many_arguments)]
    fn new(
        local_point_a: &Bound<'_, PyAny>,
        local_point_b: &Bound<'_, PyAny>,
        pos_world_on_a: &Bound<'_, PyAny>,
        pos_world_on_b: &Bound<'_, PyAny>,
        normal_world_on_b: &Bound<'_, PyAny>,
        distance: f32,
        combined_friction: f32,
        combined_restitution: f32,
        applied_impulse: f32,
        is_special: bool,
    ) -> PyResult<Self> {
        Ok(Self(NativeContactPoint {
            local_point_a: from_py::<Vec3A>(local_point_a)?,
            local_point_b: from_py::<Vec3A>(local_point_b)?,
            pos_world_on_a: from_py::<Vec3A>(pos_world_on_a)?,
            pos_world_on_b: from_py::<Vec3A>(pos_world_on_b)?,
            normal_world_on_b: from_py::<Vec3A>(normal_world_on_b)?,
            distance,
            combined_friction,
            combined_restitution,
            applied_impulse,
            is_special,
        }))
    }

    /// Contact point in the local frame of body 0.
    #[getter]
    fn local_point_a(&self) -> (f32, f32, f32) {
        vec3_tuple(self.0.local_point_a)
    }

    /// Contact point in the local frame of body 1.
    #[getter]
    fn local_point_b(&self) -> (f32, f32, f32) {
        vec3_tuple(self.0.local_point_b)
    }

    /// Contact point in the world frame on body 0.
    #[getter]
    fn pos_world_on_a(&self) -> (f32, f32, f32) {
        vec3_tuple(self.0.pos_world_on_a)
    }

    /// Contact point in the world frame on body 1.
    #[getter]
    fn pos_world_on_b(&self) -> (f32, f32, f32) {
        vec3_tuple(self.0.pos_world_on_b)
    }

    /// Unit contact normal on body 1.
    #[getter]
    fn normal_world_on_b(&self) -> (f32, f32, f32) {
        vec3_tuple(self.0.normal_world_on_b)
    }

    /// Signed contact distance. A positive value is a separating contact.
    #[getter]
    fn distance(&self) -> f32 {
        self.0.distance
    }

    /// Combined friction coefficient.
    #[getter]
    fn combined_friction(&self) -> f32 {
        self.0.combined_friction
    }

    /// Combined restitution coefficient.
    #[getter]
    fn combined_restitution(&self) -> f32 {
        self.0.combined_restitution
    }

    /// Solver warm-start impulse.
    #[getter]
    fn applied_impulse(&self) -> f32 {
        self.0.applied_impulse
    }

    /// True when the arena marked this contact for special solver treatment.
    #[getter]
    fn is_special(&self) -> bool {
        self.0.is_special
    }

    fn __repr__(&self) -> String {
        format!(
            "_ContactPoint(distance={}, applied_impulse={})",
            self.0.distance, self.0.applied_impulse
        )
    }
}

/// One retained contact manifold for an ordered body pair.
///
/// The constructor does not validate. Use `physics.validate_contact_manifolds`
/// or `physics.set_contact_manifolds` to validate.
#[pyclass(name = "_ContactManifold", frozen, module = "rocketsim._native")]
#[derive(Clone, Debug)]
pub(crate) struct PyContactManifold {
    body0: usize,
    body1: usize,
    contact_breaking_threshold: f32,
    contact_processing_threshold: f32,
    points: Vec<NativeContactPoint>,
}

impl PyContactManifold {
    fn from_native(manifold: NativeContactManifold) -> Self {
        Self {
            body0: manifold.body0.index(),
            body1: manifold.body1.index(),
            contact_breaking_threshold: manifold.contact_breaking_threshold,
            contact_processing_threshold: manifold.contact_processing_threshold,
            points: manifold.points,
        }
    }
}

#[pymethods]
impl PyContactManifold {
    /// Build one contact manifold.
    ///
    /// The body pair uses `BodyId` values. The point limit is
    /// `MAX_CONTACT_POINTS`.
    #[new]
    #[pyo3(signature = (
        body0,
        body1,
        contact_breaking_threshold,
        contact_processing_threshold,
        points
    ))]
    fn new(
        py: Python<'_>,
        body0: &BodyId,
        body1: &BodyId,
        contact_breaking_threshold: f32,
        contact_processing_threshold: f32,
        points: Vec<Py<PyContactPoint>>,
    ) -> Self {
        Self {
            body0: body0.index,
            body1: body1.index,
            contact_breaking_threshold,
            contact_processing_threshold,
            points: points.iter().map(|point| point.borrow(py).0).collect(),
        }
    }

    /// Body 0. The contact normal points from body 1 to body 0.
    #[getter]
    fn body0(&self) -> BodyId {
        BodyId { index: self.body0 }
    }

    /// Body 1.
    #[getter]
    fn body1(&self) -> BodyId {
        BodyId { index: self.body1 }
    }

    /// Contact breaking threshold in native units.
    #[getter]
    fn contact_breaking_threshold(&self) -> f32 {
        self.contact_breaking_threshold
    }

    /// Contact processing threshold in native units.
    #[getter]
    fn contact_processing_threshold(&self) -> f32 {
        self.contact_processing_threshold
    }

    /// Retained contact points in stored order.
    #[getter]
    fn points(&self, py: Python<'_>) -> PyResult<Vec<Py<PyContactPoint>>> {
        self.points
            .iter()
            .map(|point| Py::new(py, PyContactPoint(*point)))
            .collect()
    }

    fn __repr__(&self) -> String {
        format!(
            "_ContactManifold(body0={}, body1={}, points={})",
            self.body0,
            self.body1,
            self.points.len()
        )
    }
}

/// RLBot v5 boost history. The caller owns the history.
#[pyclass(name = "_RlbotBoostHistory", module = "rocketsim._native")]
#[derive(Clone, Copy, Debug)]
pub(crate) struct RlbotBoostHistory(NativeBoostHistory);

#[pymethods]
impl RlbotBoostHistory {
    /// Make a history for a newly spawned car.
    #[new]
    fn new() -> Self {
        Self(NativeBoostHistory::new_car())
    }

    /// Count one simulated tick and return the new value.
    ///
    /// `state` uses the native serde shape of `rocketsim._types.CarState`.
    /// Call this method one time for each simulated tick.
    fn update(&mut self, state: &Bound<'_, PyAny>, spawn_boost: f32) -> PyResult<f32> {
        let state: CarState = from_py(state)?;
        Ok(self.0.update(&state, spawn_boost))
    }

    /// Return the last value without an update.
    fn read(&self) -> f32 {
        self.0.read()
    }

    /// Discard the history. The next update starts as a newly spawned car.
    fn reset(&mut self) {
        self.0.reset();
    }

    /// Return an independent copy of the history.
    fn clone(&self) -> Self {
        Self(self.0)
    }

    /// Last boost value.
    #[getter]
    fn value(&self) -> f32 {
        self.0.read()
    }

    fn __repr__(&self) -> String {
        format!("BoostHistory(value={})", self.0.read())
    }
}

/// RLBot v5 observation of one car.
#[pyclass(name = "_RlbotCarObservation", frozen, module = "rocketsim._native")]
#[derive(Clone, Copy, Debug)]
pub(crate) struct RlbotCarObservation(NativeCarObservation);

#[pymethods]
impl RlbotCarObservation {
    /// True when the observed car is not demolished.
    #[getter]
    fn physics_available(&self) -> bool {
        self.0.physics_available
    }

    /// Seconds until the car respawns, or `NO_DEMO_TIMEOUT`.
    #[getter]
    fn demo_timeout(&self) -> f32 {
        self.0.demo_timeout
    }

    /// Boost value in `0..100` from the caller-owned history.
    #[getter]
    fn boost(&self) -> f32 {
        self.0.boost
    }

    fn __repr__(&self) -> String {
        format!(
            "CarObservation(physics_available={}, demo_timeout={}, boost={})",
            self.0.physics_available, self.0.demo_timeout, self.0.boost
        )
    }
}

/// Stateful RLBot v5 observation of one car.
///
/// The caller owns one observer for each arena car and calls `update` one
/// time after each step. Keep the observer slots in the same order as the
/// arena roster. Remove the observer that has the same index as a removed
/// car.
#[pyclass(name = "_RlbotCarObserver", module = "rocketsim._native")]
#[derive(Clone, Copy, Debug)]
pub(crate) struct RlbotCarObserver(NativeCarObserver);

#[pymethods]
impl RlbotCarObserver {
    /// Make an observer for a newly spawned car.
    #[new]
    fn new() -> Self {
        Self(NativeCarObserver::new())
    }

    /// Update the observation with the state after one tick.
    ///
    /// `state` uses the native serde shape of `rocketsim._types.CarState`.
    /// `mutators` uses the native serde shape of
    /// `rocketsim._types.MutatorConfig`.
    fn update(&mut self, state: &Bound<'_, PyAny>, mutators: &Bound<'_, PyAny>) -> PyResult<()> {
        let state: CarState = from_py(state)?;
        let mutators: MutatorConfig = from_py(mutators)?;
        self.0.update(&state, &mutators);
        Ok(())
    }

    /// Return the last observation without a new tick.
    fn read(&self, py: Python<'_>) -> PyResult<Py<RlbotCarObservation>> {
        Py::new(py, RlbotCarObservation(self.0.read()))
    }

    /// Start a new history for a newly spawned car.
    fn reset(&mut self) {
        self.0.reset();
    }

    /// Return an independent copy of the observer.
    fn clone(&self) -> Self {
        Self(self.0)
    }

    /// Return a copy of the boost history.
    ///
    /// The copy does not update the observer.
    fn boost_history(&self, py: Python<'_>) -> PyResult<Py<RlbotBoostHistory>> {
        Py::new(py, RlbotBoostHistory(self.0.boost_history()))
    }

    fn __repr__(&self) -> String {
        format!("CarObserver({:?})", self.0.read())
    }
}

/// Native constants and limits for the low-level physics API.
///
/// The result uses the native serde shape. Python converts it one time at
/// import.
#[pyfunction]
fn physics_info(py: Python<'_>) -> PyResult<Bound<'_, PyAny>> {
    to_py(
        py,
        &PhysicsInfo {
            max_contact_points: MAX_CONTACT_POINTS,
            bt_to_uu: consts::BT_TO_UU,
            uu_to_bt: consts::UU_TO_BT,
            tick_rate: consts::TICK_RATE,
            tick_time: consts::TICK_TIME,
        },
    )
}

/// All physics bodies in arena body order.
#[pyfunction]
fn physics_body_ids(py: Python<'_>, arena: &PyArena) -> PyResult<Vec<Py<BodyId>>> {
    (0..arena.inner.physics_body_ids().len())
        .map(|index| Py::new(py, BodyId { index }))
        .collect()
}

/// Body handle of the ball.
#[pyfunction]
fn physics_ball_body_id(py: Python<'_>, arena: &PyArena) -> PyResult<Py<BodyId>> {
    Py::new(
        py,
        BodyId {
            index: arena.inner.ball_body_id().index(),
        },
    )
}

/// Body handle of one car, or `None` for an invalid car index.
#[pyfunction]
fn physics_car_body_id(
    py: Python<'_>,
    arena: &PyArena,
    car_index: usize,
) -> PyResult<Option<Py<BodyId>>> {
    arena
        .inner
        .car_body_id(car_index)
        .map(|body| {
            Py::new(
                py,
                BodyId {
                    index: body.index(),
                },
            )
        })
        .transpose()
}

/// Read the stored description of one body.
#[pyfunction]
fn physics_body_info(arena: &PyArena, body: &BodyId) -> PyResult<PyBodyInfo> {
    let body = resolve_body(&arena.inner, body).map_err(map_state_error)?;
    arena
        .inner
        .body_info(body)
        .map(PyBodyInfo)
        .map_err(map_state_error)
}

/// Read the low-level body values.
#[pyfunction]
fn physics_body_state(arena: &PyArena, body: &BodyId) -> PyResult<PyBodyState> {
    let body = resolve_body(&arena.inner, body).map_err(map_state_error)?;
    arena
        .inner
        .body_state(body)
        .map(PyBodyState)
        .map_err(map_state_error)
}

/// Write the low-level body values.
///
/// The method changes only the values in `BodyState`. It does not change the
/// body pose, velocity, activation state, or high-level state. A later normal
/// state setter recomputes the inverse inertia tensor and the interpolation
/// basis from the pose.
#[pyfunction]
fn physics_set_body_state(arena: &mut PyArena, body: &BodyId, state: &PyBodyState) -> PyResult<()> {
    validate_body_state(&state.0).map_err(map_state_error)?;
    let body = resolve_body(&arena.inner, body).map_err(map_state_error)?;
    arena
        .inner
        .set_body_state(body, state.0)
        .map_err(map_state_error)
}

/// Validate low-level body values.
#[pyfunction]
fn physics_validate_body_state(state: &PyBodyState) -> PyResult<()> {
    validate_body_state(&state.0).map_err(map_state_error)
}

/// Read every retained contact manifold in stored order.
#[pyfunction]
fn physics_contact_manifolds(
    py: Python<'_>,
    arena: &PyArena,
) -> PyResult<Vec<Py<PyContactManifold>>> {
    arena
        .inner
        .contact_manifolds()
        .map(|manifold| Py::new(py, PyContactManifold::from_native(manifold)))
        .collect()
}

/// Replace or add retained contact manifolds.
///
/// The method matches a manifold to a stored manifold by the unordered body
/// pair. It changes only the retained contact cache. It does not add a
/// broadphase pair or activate a body. Call it between steps. On a validation
/// error, the arena contact state is unchanged.
#[pyfunction]
fn physics_set_contact_manifolds(
    py: Python<'_>,
    arena: &mut PyArena,
    manifolds: Vec<Py<PyContactManifold>>,
) -> PyResult<()> {
    let manifolds = manifolds
        .iter()
        .map(|manifold| (*manifold.borrow(py)).clone())
        .collect::<Vec<PyContactManifold>>();
    let body_count = arena.inner.physics_body_ids().len();
    validate_manifolds(&manifolds, body_count).map_err(map_state_error)?;

    let handles = arena.inner.physics_body_ids().collect::<Vec<_>>();
    let native = manifolds
        .iter()
        .map(|manifold| NativeContactManifold {
            body0: handles[manifold.body0],
            body1: handles[manifold.body1],
            contact_breaking_threshold: manifold.contact_breaking_threshold,
            contact_processing_threshold: manifold.contact_processing_threshold,
            points: manifold.points.clone(),
        })
        .collect::<Vec<_>>();

    arena
        .inner
        .set_contact_manifolds(&native)
        .map_err(map_state_error)
}

/// Validate retained contact manifolds for an arena.
///
/// The check uses the same rules and error messages as the native setter.
/// The arena does not change.
#[pyfunction]
fn physics_validate_contact_manifolds(
    py: Python<'_>,
    arena: &PyArena,
    manifolds: Vec<Py<PyContactManifold>>,
) -> PyResult<()> {
    let manifolds = manifolds
        .iter()
        .map(|manifold| (*manifold.borrow(py)).clone())
        .collect::<Vec<PyContactManifold>>();
    validate_manifolds(&manifolds, arena.inner.physics_body_ids().len()).map_err(map_state_error)
}

/// Report if the observed car state has an active physics body.
///
/// `state` uses the native serde shape of `rocketsim._types.CarState`.
#[pyfunction]
fn rlbot_physics_available(state: &Bound<'_, PyAny>) -> PyResult<bool> {
    let state: CarState = from_py(state)?;
    Ok(v5::physics_available(&state))
}

/// Report the demo timeout for the bot.
///
/// `state` uses the native serde shape of `rocketsim._types.CarState`.
/// `respawn_delay` is `MutatorConfig.respawn_delay` in seconds.
#[pyfunction]
fn rlbot_demo_timeout(state: &Bound<'_, PyAny>, respawn_delay: f32) -> PyResult<f32> {
    let state: CarState = from_py(state)?;
    Ok(v5::demo_timeout(&state, respawn_delay))
}

#[derive(Serialize)]
struct PhysicsInfo {
    max_contact_points: usize,
    bt_to_uu: f32,
    uu_to_bt: f32,
    tick_rate: f32,
    tick_time: f32,
}

fn resolve_body(arena: &Arena, body: &BodyId) -> Result<NativeBodyId, StateError> {
    arena
        .physics_body_ids()
        .nth(body.index)
        .ok_or(StateError::UnknownBody { body: body.index })
}

fn validate_body_state(state: &NativeBodyState) -> Result<(), StateError> {
    if !state.inv_inertia_tensor_world.is_finite() {
        return Err(StateError::NonFiniteBodyState {
            field: "inv_inertia_tensor_world",
        });
    }
    if !state.interp_world_basis.is_finite() {
        return Err(StateError::NonFiniteBodyState {
            field: "interp_world_basis",
        });
    }
    if !state.linear_sleeping_threshold.is_finite() {
        return Err(StateError::NonFiniteBodyState {
            field: "linear_sleeping_threshold",
        });
    }
    if state.linear_sleeping_threshold < 0.0 {
        return Err(StateError::NegativeSleepingThreshold {
            field: "linear_sleeping_threshold",
        });
    }
    if !state.angular_sleeping_threshold.is_finite() {
        return Err(StateError::NonFiniteBodyState {
            field: "angular_sleeping_threshold",
        });
    }
    if state.angular_sleeping_threshold < 0.0 {
        return Err(StateError::NegativeSleepingThreshold {
            field: "angular_sleeping_threshold",
        });
    }
    Ok(())
}

fn validate_manifolds(
    manifolds: &[PyContactManifold],
    body_count: usize,
) -> Result<(), StateError> {
    let mut pairs = Vec::with_capacity(manifolds.len());

    for (manifold_index, manifold) in manifolds.iter().enumerate() {
        if manifold.body0 >= body_count {
            return Err(StateError::UnknownManifoldBody {
                manifold: manifold_index,
                body: manifold.body0,
            });
        }
        if manifold.body1 >= body_count {
            return Err(StateError::UnknownManifoldBody {
                manifold: manifold_index,
                body: manifold.body1,
            });
        }
        if manifold.body0 == manifold.body1 {
            return Err(StateError::SameBodyPair {
                manifold: manifold_index,
            });
        }

        let pair = ordered_pair(manifold.body0, manifold.body1);
        if pairs.contains(&pair) {
            return Err(StateError::DuplicateBodyPair {
                manifold: manifold_index,
            });
        }
        pairs.push(pair);

        if !manifold.contact_breaking_threshold.is_finite()
            || manifold.contact_breaking_threshold < 0.0
        {
            return Err(StateError::InvalidBreakingThreshold {
                manifold: manifold_index,
            });
        }
        if !manifold.contact_processing_threshold.is_finite()
            || manifold.contact_processing_threshold < 0.0
        {
            return Err(StateError::InvalidProcessingThreshold {
                manifold: manifold_index,
            });
        }
        if manifold.points.len() > MAX_CONTACT_POINTS {
            return Err(StateError::TooManyPoints {
                manifold: manifold_index,
                points: manifold.points.len(),
            });
        }

        for (point_index, point) in manifold.points.iter().enumerate() {
            validate_contact_point(point, manifold_index, point_index)?;
        }
    }

    Ok(())
}

fn validate_contact_point(
    point: &NativeContactPoint,
    manifold: usize,
    index: usize,
) -> Result<(), StateError> {
    let is_finite = point.local_point_a.is_finite()
        && point.local_point_b.is_finite()
        && point.pos_world_on_a.is_finite()
        && point.pos_world_on_b.is_finite()
        && point.normal_world_on_b.is_finite()
        && point.distance.is_finite()
        && point.combined_friction.is_finite()
        && point.combined_restitution.is_finite()
        && point.applied_impulse.is_finite();

    if !is_finite {
        return Err(StateError::NonFinitePoint {
            manifold,
            point: index,
        });
    }
    if !point.normal_world_on_b.is_normalized() {
        return Err(StateError::NormalNotUnit {
            manifold,
            point: index,
        });
    }
    if point.applied_impulse < 0.0 {
        return Err(StateError::NegativeAppliedImpulse {
            manifold,
            point: index,
        });
    }

    Ok(())
}

fn ordered_pair(body0: usize, body1: usize) -> (usize, usize) {
    (body0.min(body1), body0.max(body1))
}

fn map_state_error(error: StateError) -> PyErr {
    match error {
        StateError::UnknownBody { .. } | StateError::UnknownManifoldBody { .. } => {
            PyIndexError::new_err(error.to_string())
        }
        _ => PyValueError::new_err(error.to_string()),
    }
}

fn user_info_name(kind: UserInfoType) -> &'static str {
    match kind {
        UserInfoType::None => "None",
        UserInfoType::Car => "Car",
        UserInfoType::Ball => "Ball",
        UserInfoType::DropshotTile => "DropshotTile",
    }
}

fn vec3_tuple(value: Vec3A) -> (f32, f32, f32) {
    (value.x, value.y, value.z)
}

fn mat3_values(value: Mat3A) -> Vec<f32> {
    value.to_cols_array().to_vec()
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<BodyId>()?;
    m.add_class::<PyBodyInfo>()?;
    m.add_class::<PyBodyState>()?;
    m.add_class::<PyContactPoint>()?;
    m.add_class::<PyContactManifold>()?;

    m.add_class::<RlbotBoostHistory>()?;
    m.add_class::<RlbotCarObservation>()?;
    m.add_class::<RlbotCarObserver>()?;

    m.add_function(wrap_pyfunction!(physics_info, m)?)?;
    m.add_function(wrap_pyfunction!(physics_body_ids, m)?)?;
    m.add_function(wrap_pyfunction!(physics_ball_body_id, m)?)?;
    m.add_function(wrap_pyfunction!(physics_car_body_id, m)?)?;
    m.add_function(wrap_pyfunction!(physics_body_info, m)?)?;
    m.add_function(wrap_pyfunction!(physics_body_state, m)?)?;
    m.add_function(wrap_pyfunction!(physics_set_body_state, m)?)?;
    m.add_function(wrap_pyfunction!(physics_validate_body_state, m)?)?;
    m.add_function(wrap_pyfunction!(physics_contact_manifolds, m)?)?;
    m.add_function(wrap_pyfunction!(physics_set_contact_manifolds, m)?)?;
    m.add_function(wrap_pyfunction!(physics_validate_contact_manifolds, m)?)?;

    m.add_function(wrap_pyfunction!(rlbot_physics_available, m)?)?;
    m.add_function(wrap_pyfunction!(rlbot_demo_timeout, m)?)?;

    m.add("MAX_CONTACT_POINTS", MAX_CONTACT_POINTS)?;
    m.add("NO_DEMO_TIMEOUT", NO_DEMO_TIMEOUT)?;
    m.add("NEW_CAR_BOOST", consts::car::boost::SPAWN_AMOUNT)?;
    Ok(())
}
