//! Python binding for viewer connections, viewer receive mode, and the
//! versioned protocol codecs.
//!
//! The simulation does not apply viewer input. A [`VisSession`] exposes the
//! latest controls, action bits, custom action presses, and sender
//! diagnostics. The application decides which values to use.

use std::{
    any::Any,
    net::SocketAddr,
    path::PathBuf,
    sync::{
        Mutex,
        atomic::{AtomicBool, Ordering},
    },
    time::Duration,
};

use pyo3::{
    exceptions::{PyIndexError, PyRuntimeError, PyValueError},
    prelude::*,
    types::{PyBytes, PyDict, PyModule},
};
use rocketsim::{Arena, CarControls};
use rocketsim_vis::{
    DEFAULT_VIEWER_ADDR, FramePublisher, NetVis, SenderDiagnostics, SenderErrorKind, ViewerHandle,
    game_mode_name,
    launcher::try_ensure_viewer_running_with_path,
    mutators::{
        DEFAULT_RECHARGE_PER_SECOND, MAX_BOOST, MAX_RECHARGE_PER_SECOND, Mutators, RECHARGE_DELAY,
    },
    pace::{PaceStats, TICK_HZ, TICK_INTERVAL, TickPacer},
    proto::{
        self, CarNameDecl, ControlMsg, CustomActionDecl, CustomActionDef, DebugSyncMsg,
        MAX_CAR_NAME_BYTES, MAX_CAR_NAMES, MAX_CHUNKS_PER_TRANSFER, MAX_CONTROL_BYTES,
        MAX_CUSTOM_ACTION_DEFAULT_KEYS, MAX_CUSTOM_ACTION_KEY_BYTES, MAX_CUSTOM_ACTION_NAME_BYTES,
        MAX_CUSTOM_ACTIONS, MAX_CUSTOM_BUTTON_LABEL_BYTES, MAX_DEBUG_SYNC_BYTES, MAX_SCENE_BYTES,
        MAX_SIM_MSG_BYTES, MUT_BOOST_RECHARGE, MUT_KNOWN_MASK, MUT_UNLIMITED_BOOST,
        MUT_UNLIMITED_DOUBLE_JUMPS, MUT_UNLIMITED_FLIPS, PROTOCOL_VERSION, SceneMetadata, SimMsg,
        VisFrame,
    },
    transport::viewer::{ConnStatus, ViewerListener, ViewerSnapshot},
    try_ensure_viewer_running,
};

use crate::{
    arena::PyArena,
    convert::{from_py, io_error, to_py},
    debug::{PyDebugRenderer, PyDebugScene},
};

/// Reset request bit in [`VisSession::take_actions`].
pub(crate) const ACTION_RESET: u8 = 1 << 0;
/// Dribble request bit in [`VisSession::take_actions`].
pub(crate) const ACTION_DRIBBLE: u8 = 1 << 1;
/// Ball-launch request bit in [`VisSession::take_actions`].
pub(crate) const ACTION_BALL_LAUNCH: u8 = 1 << 2;

pyo3::create_exception!(
    _native,
    VisProtocolError,
    pyo3::exceptions::PyException,
    "Malformed viewer protocol data."
);

fn frame_publisher(arena: &Arena) -> Option<&FramePublisher> {
    arena
        .vis
        .as_ref()
        .and_then(|vis| (vis.as_ref() as &dyn Any).downcast_ref::<FramePublisher>())
}

fn check_attach_target(arena: &Arena) -> PyResult<()> {
    if let Some(vis) = arena.vis.as_ref() {
        if let Some(publisher) = frame_publisher(arena) {
            if publisher.is_active() {
                return Err(PyRuntimeError::new_err(
                    "this arena already has a viewer session; close the current session first",
                ));
            }
            return Ok(());
        }
        if (vis.as_ref() as &dyn Any)
            .downcast_ref::<NetVis>()
            .is_some()
        {
            return Err(PyRuntimeError::new_err(
                "this arena has a Rust viewer attachment; detach it before you connect a Python session",
            ));
        }
        return Err(PyRuntimeError::new_err(
            "this arena already has a visualizer; detach it before you connect a viewer",
        ));
    }
    Ok(())
}

fn read_scene_metadata(py: Python<'_>, arena: &Py<PyArena>) -> PyResult<SceneMetadata> {
    let arena = arena.try_borrow(py).map_err(|error| {
        PyRuntimeError::new_err(format!("cannot borrow arena for viewer metadata: {error}"))
    })?;
    check_attach_target(&arena.inner)?;
    SceneMetadata::try_from_arena(&arena.inner).map_err(io_error)
}

fn install_publisher(
    py: Python<'_>,
    arena: &Py<PyArena>,
    publisher: &FramePublisher,
) -> PyResult<()> {
    let mut arena = arena.try_borrow_mut(py).map_err(|error| {
        PyRuntimeError::new_err(format!("cannot borrow arena for viewer attach: {error}"))
    })?;
    check_attach_target(&arena.inner)?;
    arena.inner.vis = Some(Box::new(publisher.clone()));
    Ok(())
}

fn discard_resources(py: Python<'_>, net: Option<NetVis>, handle: Option<ViewerHandle>) {
    py.detach(move || {
        drop(net);
        drop(handle);
    });
}

fn parse_viewer_addr(address: &str) -> PyResult<String> {
    let address: SocketAddr = address.parse().map_err(|error| {
        PyValueError::new_err(format!("viewer address must be numeric (IP:port): {error}"))
    })?;
    Ok(address.to_string())
}

fn wire_error(error: proto::ProtocolError) -> PyErr {
    VisProtocolError::new_err(error.to_string())
}

fn value_item<'py>(value: &Bound<'py, PyAny>, name: &str) -> Option<Bound<'py, PyAny>> {
    if let Ok(dict) = value.cast::<PyDict>() {
        return dict.get_item(name).ok().flatten();
    }
    value.getattr(name).ok()
}

fn has_field(value: &Bound<'_, PyAny>, names: &[&str]) -> bool {
    value.cast::<PyDict>().is_ok()
        || names
            .iter()
            .any(|name| value.hasattr(*name).unwrap_or(false))
}

fn attribute<T: for<'a, 'py> FromPyObject<'a, 'py>>(
    value: &Bound<'_, PyAny>,
    name: &str,
    default: T,
) -> T {
    value_item(value, name)
        .and_then(|item| item.extract::<T>().ok())
        .unwrap_or(default)
}

fn controls_from_py(value: &Bound<'_, PyAny>) -> PyResult<CarControls> {
    controls_from_py_depth(value, 0)
}

fn controls_from_py_depth(value: &Bound<'_, PyAny>, depth: u8) -> PyResult<CarControls> {
    if depth > 3 {
        return Err(PyValueError::new_err(
            "controls wrapper nesting is too deep",
        ));
    }
    if let Ok(controls) = from_py::<CarControls>(value) {
        return Ok(controls);
    }
    if let Some(inner) = value_item(value, "_inner") {
        return controls_from_py_depth(&inner, depth + 1);
    }
    if !has_field(
        value,
        &[
            "throttle",
            "steer",
            "pitch",
            "yaw",
            "roll",
            "jump",
            "boost",
            "handbrake",
        ],
    ) {
        return Err(PyValueError::new_err(
            "controls must be a mapping, CarControls, or an object with control fields",
        ));
    }
    let controls = CarControls {
        throttle: attribute(value, "throttle", 0.0),
        steer: attribute(value, "steer", 0.0),
        pitch: attribute(value, "pitch", 0.0),
        yaw: attribute(value, "yaw", 0.0),
        roll: attribute(value, "roll", 0.0),
        jump: attribute(value, "jump", false),
        boost: attribute(value, "boost", false),
        handbrake: attribute(value, "handbrake", false),
    };
    validate_controls(controls)?;
    Ok(controls)
}

fn validate_controls(controls: CarControls) -> PyResult<()> {
    if [
        controls.throttle,
        controls.steer,
        controls.pitch,
        controls.yaw,
        controls.roll,
    ]
    .iter()
    .all(|value| value.is_finite())
    {
        Ok(())
    } else {
        Err(PyValueError::new_err(
            "control analog values must be finite",
        ))
    }
}

fn control_msg_from_py(value: &Bound<'_, PyAny>) -> PyResult<ControlMsg> {
    if let Ok(native) = value.extract::<PyRef<'_, PyControlMsg>>() {
        return Ok(native.inner);
    }
    if let Some(inner) = value_item(value, "_inner")
        && let Ok(native) = inner.extract::<PyRef<'_, PyControlMsg>>()
    {
        return Ok(native.inner);
    }
    if let Ok(message) = from_py::<ControlMsg>(value) {
        validate_controls(message.controls)?;
        return Ok(message);
    }
    if !has_field(
        value,
        &[
            "car_index",
            "controls",
            "buttons",
            "mutators",
            "seq",
            "generation",
            "spectated_car",
            "custom_presses",
        ],
    ) {
        return Err(PyValueError::new_err(
            "expected a control message mapping or ControlMsg",
        ));
    }
    let controls = value_item(value, "controls")
        .map(|controls| controls_from_py(&controls))
        .transpose()?
        .unwrap_or_default();
    validate_controls(controls)?;
    Ok(ControlMsg {
        car_index: attribute(value, "car_index", 0_u32),
        controls,
        buttons: attribute(value, "buttons", 0_u8),
        mutators: attribute(value, "mutators", 0_u8),
        seq: attribute(value, "seq", 0_u64),
        generation: attribute(value, "generation", 0_u64),
        spectated_car: value_item(value, "spectated_car")
            .filter(|item| !item.is_none())
            .and_then(|item| item.extract::<u32>().ok()),
        custom_presses: attribute(value, "custom_presses", 0_u64),
    })
}

fn diagnostics_to_py<'py>(
    py: Python<'py>,
    diagnostics: &SenderDiagnostics,
) -> PyResult<Bound<'py, PyAny>> {
    let dict = PyDict::new(py);
    dict.set_item("connected", diagnostics.connected)?;
    dict.set_item("frames_published", diagnostics.frames_published)?;
    dict.set_item("frames_sent", diagnostics.frames_sent)?;
    dict.set_item("frames_coalesced", diagnostics.frames_coalesced)?;
    dict.set_item("frames_dropped", diagnostics.frames_dropped)?;
    dict.set_item("connect_failures", diagnostics.connect_failures)?;
    if let Some(error) = &diagnostics.last_error {
        let error_dict = PyDict::new(py);
        error_dict.set_item(
            "kind",
            match error.kind {
                SenderErrorKind::Connection => "connection",
                SenderErrorKind::Encode => "encode",
            },
        )?;
        error_dict.set_item("message", &error.message)?;
        dict.set_item("last_error", error_dict)?;
    } else {
        dict.set_item("last_error", py.None())?;
    }
    Ok(dict.into_any())
}

fn pace_stats_to_py<'py>(py: Python<'py>, stats: PaceStats) -> PyResult<Bound<'py, PyAny>> {
    let dict = PyDict::new(py);
    dict.set_item("ticks", stats.ticks)?;
    dict.set_item("dropped", stats.dropped)?;
    dict.set_item("max_backlog", stats.max_backlog)?;
    Ok(dict.into_any())
}

/// Attach an arena to a viewer.
///
/// This function does not start a viewer. Use [`vis_launch`] to start or reuse
/// a viewer process first.
#[pyfunction]
#[pyo3(signature = (arena, address=None))]
fn vis_connect(
    py: Python<'_>,
    arena: Py<PyArena>,
    address: Option<String>,
) -> PyResult<PyViewerSession> {
    let address = parse_viewer_addr(address.as_deref().unwrap_or(DEFAULT_VIEWER_ADDR))?;
    let metadata = read_scene_metadata(py, &arena)?;
    let net = NetVis::connect_attached(&address).map_err(io_error)?;
    net.set_scene_metadata(metadata);
    let publisher = net.publisher();
    if let Err(error) = install_publisher(py, &arena, &publisher) {
        publisher.stop();
        discard_resources(py, Some(net), None);
        return Err(error);
    }
    Ok(PyViewerSession {
        arena,
        net: Mutex::new(Some(net)),
        publisher,
        address,
        handle: Mutex::new(None),
        closed: AtomicBool::new(false),
    })
}

/// Start or reuse a viewer, then attach an arena to it.
///
/// Supply a numeric address. Supply `executable` to use one viewer path. This
/// function does not search for a viewer when `executable` is present.
#[pyfunction]
#[pyo3(signature = (arena, address=None, executable=None))]
fn vis_launch(
    py: Python<'_>,
    arena: Py<PyArena>,
    address: Option<String>,
    executable: Option<PathBuf>,
) -> PyResult<PyViewerSession> {
    let address = parse_viewer_addr(address.as_deref().unwrap_or(DEFAULT_VIEWER_ADDR))?;
    let metadata = read_scene_metadata(py, &arena)?;

    let launch_addr = address.clone();
    let handle = py.detach(move || match executable {
        Some(path) => try_ensure_viewer_running_with_path(&launch_addr, &path),
        None => try_ensure_viewer_running(&launch_addr),
    });
    let handle = match handle {
        Ok(handle) => handle,
        Err(error) => return Err(io_error(error)),
    };

    let net = match NetVis::connect_attached(&address) {
        Ok(net) => net,
        Err(error) => {
            discard_resources(py, None, Some(handle));
            return Err(io_error(error));
        }
    };
    net.set_scene_metadata(metadata);
    let publisher = net.publisher();
    if let Err(error) = install_publisher(py, &arena, &publisher) {
        publisher.stop();
        discard_resources(py, Some(net), Some(handle));
        return Err(error);
    }
    Ok(PyViewerSession {
        arena,
        net: Mutex::new(Some(net)),
        publisher,
        address,
        handle: Mutex::new(Some(handle)),
        closed: AtomicBool::new(false),
    })
}

/// A viewer attachment for one arena.
///
/// Use the object as a context manager. `close()` stops the sender and releases
/// the viewer lease without an arena borrow. A closed session cannot detach a
/// newer attachment.
#[pyclass(name = "VisSession", module = "rocketsim._native")]
pub(crate) struct PyViewerSession {
    // Keep the arena alive while this attachment exists. Close does not borrow it.
    #[allow(dead_code)]
    arena: Py<PyArena>,
    net: Mutex<Option<NetVis>>,
    publisher: FramePublisher,
    address: String,
    handle: Mutex<Option<ViewerHandle>>,
    closed: AtomicBool,
}

impl PyViewerSession {
    fn is_closed(&self) -> bool {
        self.closed.load(Ordering::Acquire)
    }

    fn with_net<R>(&self, f: impl FnOnce(&NetVis) -> R) -> Option<R> {
        if self.is_closed() {
            return None;
        }
        let guard = self.net.lock().ok()?;
        guard.as_ref().map(f)
    }

    fn take_resources(&self) -> (Option<NetVis>, Option<ViewerHandle>) {
        let net = self
            .net
            .lock()
            .map(|mut slot| slot.take())
            .unwrap_or_default();
        let handle = self
            .handle
            .lock()
            .map(|mut slot| slot.take())
            .unwrap_or_default();
        (net, handle)
    }

    fn close_inner(&self, py: Python<'_>) -> PyResult<()> {
        if self.closed.swap(true, Ordering::AcqRel) {
            return Ok(());
        }
        self.publisher.stop();
        let (net, handle) = self.take_resources();
        discard_resources(py, net, handle);
        Ok(())
    }
}

impl Drop for PyViewerSession {
    fn drop(&mut self) {
        if self.closed.swap(true, Ordering::AcqRel) {
            return;
        }
        self.publisher.stop();
        let net = self.net.get_mut().ok().and_then(Option::take);
        let handle = self.handle.get_mut().ok().and_then(Option::take);
        let _ = Python::try_attach(|py| {
            py.detach(move || {
                drop(net);
                drop(handle);
            });
        });
    }
}

#[pymethods]
impl PyViewerSession {
    /// Numeric viewer address selected for this session.
    #[getter]
    fn address(&self) -> &str {
        &self.address
    }

    /// Return whether the sender currently holds a viewer connection.
    #[getter]
    fn connected(&self) -> bool {
        self.with_net(NetVis::connected).unwrap_or(false)
    }

    /// Return sender diagnostics, or `None` when this session is closed.
    fn diagnostics(&self, py: Python<'_>) -> PyResult<Option<Py<PyAny>>> {
        match self.with_net(NetVis::diagnostics) {
            Some(diagnostics) => Ok(Some(diagnostics_to_py(py, &diagnostics)?.unbind())),
            None => Ok(None),
        }
    }

    /// Clear the last sender error without changing the connection.
    fn clear_last_error(&self) {
        self.with_net(NetVis::clear_last_error);
    }

    /// Return fresh viewer controls.
    ///
    /// Return `None` when input is absent, the link is down, or the input is
    /// more than 250 milliseconds old.
    fn latest_controls(&self) -> Option<PyControlMsg> {
        self.with_net(NetVis::latest_controls)
            .flatten()
            .map(|inner| PyControlMsg { inner })
    }

    /// Return the spectated car index, or `None` for a free camera.
    fn spectated_car(&self) -> Option<u32> {
        self.with_net(|net| {
            net.latest_controls()
                .and_then(|message| message.spectated_car)
        })
        .flatten()
    }

    /// Return and clear viewer action request bits.
    ///
    /// Bit 0 requests a reset, bit 1 a dribble, and bit 2 a ball launch.
    fn take_actions(&self) -> u8 {
        self.with_net(NetVis::take_actions).unwrap_or_default()
    }

    /// Declare ordered custom actions for the viewer.
    fn set_custom_actions(&self, actions: &Bound<'_, PyAny>) -> PyResult<()> {
        let actions = from_py::<Vec<CustomActionDef>>(actions)
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        match self.with_net(|net| net.set_custom_actions(actions)) {
            Some(Ok(())) => Ok(()),
            Some(Err(error)) => Err(PyValueError::new_err(error.to_string())),
            None => Err(PyRuntimeError::new_err("viewer session is closed")),
        }
    }

    /// Return and clear pressed custom action names.
    ///
    /// Names use declaration order. An empty list means that no action was
    /// pressed.
    fn take_custom_actions(&self) -> Vec<String> {
        self.with_net(NetVis::take_named_custom_presses)
            .unwrap_or_default()
    }

    /// Return and clear the custom action press bitmask.
    ///
    /// Use this method or `take_custom_actions`, not both. Both methods consume
    /// the same pending presses.
    fn take_custom_press_mask(&self) -> u64 {
        self.with_net(NetVis::take_custom_presses)
            .unwrap_or_default()
    }

    /// Declare optional name tags for cars.
    fn set_car_names(&self, names: &Bound<'_, PyAny>) -> PyResult<()> {
        let names = from_py::<Vec<(u32, String)>>(names)
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        match self.with_net(|net| net.set_car_names(names)) {
            Some(Ok(())) => Ok(()),
            Some(Err(error)) => Err(PyValueError::new_err(error.to_string())),
            None => Err(PyRuntimeError::new_err("viewer session is closed")),
        }
    }

    /// Return a retained-scene renderer for this attachment.
    fn debug_renderer(&self) -> Option<PyDebugRenderer> {
        self.with_net(NetVis::debug_renderer)
            .map(PyDebugRenderer::new)
    }

    /// Detach the viewer and release its sender thread and process lease.
    fn close(&self, py: Python<'_>) -> PyResult<()> {
        self.close_inner(py)
    }

    fn __enter__(slf: PyRef<'_, Self>) -> PyRef<'_, Self> {
        slf
    }

    fn __exit__(
        &self,
        py: Python<'_>,
        _exc_type: Option<&Bound<'_, PyAny>>,
        _exc_value: Option<&Bound<'_, PyAny>>,
        _traceback: Option<&Bound<'_, PyAny>>,
    ) -> PyResult<()> {
        self.close_inner(py)
    }

    fn __repr__(&self) -> String {
        format!(
            "ViewerSession(address={:?}, closed={})",
            self.address,
            self.is_closed()
        )
    }
}

/// A protocol control message.
///
/// Analog values are finite numbers. `buttons` uses the action bits. Mutator
/// flags use the `MUT_*` constants. The application applies the message.
#[pyclass(name = "VisControlMsg", module = "rocketsim._native")]
#[derive(Clone, Copy)]
pub(crate) struct PyControlMsg {
    pub(crate) inner: ControlMsg,
}

#[pymethods]
impl PyControlMsg {
    #[new]
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (
        car_index=0,
        controls=None,
        buttons=0,
        mutators=0,
        seq=0,
        generation=0,
        spectated_car=None,
        custom_presses=0
    ))]
    fn new(
        car_index: u32,
        controls: Option<&Bound<'_, PyAny>>,
        buttons: u8,
        mutators: u8,
        seq: u64,
        generation: u64,
        spectated_car: Option<u32>,
        custom_presses: u64,
    ) -> PyResult<Self> {
        let controls = match controls {
            Some(controls) => controls_from_py(controls)?,
            None => CarControls::default(),
        };
        Ok(Self {
            inner: ControlMsg {
                car_index,
                controls,
                buttons,
                mutators,
                seq,
                generation,
                spectated_car,
                custom_presses,
            },
        })
    }

    #[getter]
    fn car_index(&self) -> u32 {
        self.inner.car_index
    }

    #[getter]
    fn controls<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        to_py(py, &self.inner.controls)
    }

    #[getter]
    fn buttons(&self) -> u8 {
        self.inner.buttons
    }

    #[getter]
    fn mutators(&self) -> u8 {
        self.inner.mutators
    }

    #[getter]
    fn seq(&self) -> u64 {
        self.inner.seq
    }

    #[getter]
    fn generation(&self) -> u64 {
        self.inner.generation
    }

    #[getter]
    fn spectated_car(&self) -> Option<u32> {
        self.inner.spectated_car
    }

    #[getter]
    fn custom_presses(&self) -> u64 {
        self.inner.custom_presses
    }

    /// Return the serde-shaped record for this message.
    #[allow(clippy::wrong_self_convention)]
    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        to_py(py, &self.inner)
    }

    fn __eq__(&self, other: PyRef<'_, Self>) -> bool {
        self.inner == other.inner
    }

    fn __repr__(&self) -> String {
        format!(
            "ControlMsg(car_index={}, buttons={}, mutators={}, seq={}, generation={}, spectated_car={:?})",
            self.inner.car_index,
            self.inner.buttons,
            self.inner.mutators,
            self.inner.seq,
            self.inner.generation,
            self.inner.spectated_car
        )
    }
}

/// Immutable shared custom action declaration from a viewer snapshot.
#[pyclass(name = "VisCustomActionDecl", module = "rocketsim._native", frozen)]
#[derive(Clone)]
pub(crate) struct PyCustomActionDecl {
    inner: std::sync::Arc<CustomActionDecl>,
}

#[pymethods]
impl PyCustomActionDecl {
    #[getter]
    fn revision(&self) -> u64 {
        self.inner.rev
    }

    #[getter]
    fn is_empty(&self) -> bool {
        self.inner.is_empty()
    }

    #[getter]
    fn actions<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        to_py(py, &self.inner.actions)
    }

    #[getter]
    fn names(&self) -> Vec<String> {
        self.inner
            .actions
            .iter()
            .map(|action| action.name.clone())
            .collect()
    }

    fn __repr__(&self) -> String {
        format!(
            "CustomActionDecl(revision={}, actions={})",
            self.inner.rev,
            self.inner.actions.len()
        )
    }
}

/// Optional car name declaration from a viewer snapshot.
#[pyclass(name = "VisCarNameDecl", module = "rocketsim._native", frozen)]
#[derive(Clone)]
pub(crate) struct PyCarNameDecl {
    inner: std::sync::Arc<CarNameDecl>,
}

#[pymethods]
impl PyCarNameDecl {
    #[getter]
    fn revision(&self) -> u64 {
        self.inner.rev
    }

    #[getter]
    fn is_empty(&self) -> bool {
        self.inner.is_empty()
    }

    #[getter]
    fn names<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        to_py(py, &self.inner.names)
    }

    fn __repr__(&self) -> String {
        format!(
            "CarNameDecl(revision={}, names={})",
            self.inner.rev,
            self.inner.names.len()
        )
    }
}

/// View of one physics frame in a viewer snapshot.
#[pyclass(name = "VisFrame", module = "rocketsim._native", frozen)]
pub(crate) struct PyViewerFrame {
    inner: std::sync::Arc<VisFrame>,
}

#[pymethods]
impl PyViewerFrame {
    #[getter]
    fn dt(&self) -> f32 {
        self.inner.dt
    }

    #[getter]
    fn debug_tick(&self) -> u64 {
        self.inner.debug_tick
    }

    /// Return the serde-shaped arena state.
    #[getter]
    fn state<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        to_py(py, &self.inner.state)
    }

    /// Return scene metadata carried by this frame, if present.
    #[getter]
    fn scene(&self) -> Option<PyViewerScene> {
        self.inner.scene.clone().map(|scene| PyViewerScene {
            inner: std::sync::Arc::new(scene),
        })
    }

    /// Return the serde-shaped wire record for this frame.
    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        to_py(py, self.inner.as_ref())
    }

    fn __repr__(&self) -> String {
        format!(
            "ViewerFrame(tick={}, dt={}, cars={})",
            self.inner.state.tick_count,
            self.inner.dt,
            self.inner.state.cars.len()
        )
    }
}

/// Canonical scene metadata received from a simulation.
#[pyclass(name = "VisScene", module = "rocketsim._native", frozen)]
pub(crate) struct PyViewerScene {
    inner: std::sync::Arc<SceneMetadata>,
}

#[pymethods]
impl PyViewerScene {
    #[getter]
    fn game_mode(&self) -> &'static str {
        game_mode_name(self.inner.game_mode)
    }

    #[getter]
    fn ball_radius(&self) -> f32 {
        self.inner.ball_radius
    }

    #[getter]
    fn meshes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        to_py(py, &self.inner.meshes)
    }

    /// Return whether the metadata passes the protocol validation rules.
    fn validate(&self) -> bool {
        self.inner.validate()
    }

    /// Return the serde-shaped wire record for this metadata.
    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        to_py(py, self.inner.as_ref())
    }

    fn __repr__(&self) -> String {
        format!(
            "ViewerScene(game_mode={}, ball_radius={}, meshes={})",
            self.game_mode(),
            self.inner.ball_radius,
            self.inner.meshes.len()
        )
    }
}

/// Consistent view of a viewer listener at one point in time.
#[pyclass(name = "VisSnapshot", module = "rocketsim._native", frozen)]
pub(crate) struct PyViewerSnapshot {
    inner: ViewerSnapshot,
}

#[pymethods]
impl PyViewerSnapshot {
    /// Connection generation. It changes on connect and disconnect.
    #[getter]
    fn generation(&self) -> u64 {
        self.inner.generation
    }

    /// Connection status: `waiting` or `connected`.
    #[getter]
    fn status(&self) -> &'static str {
        match self.inner.status {
            ConnStatus::Waiting => "waiting",
            ConnStatus::Connected { .. } => "connected",
        }
    }

    /// Simulation peer address when connected.
    #[getter]
    fn peer(&self) -> Option<String> {
        match &self.inner.status {
            ConnStatus::Waiting => None,
            ConnStatus::Connected { addr } => Some(addr.clone()),
        }
    }

    /// Total frames decoded since the listener started.
    #[getter]
    fn received(&self) -> u64 {
        self.inner.received
    }

    /// Retained-scene transfers applied in this connection.
    #[getter]
    fn debug_transfers(&self) -> u64 {
        self.inner.debug_transfers
    }

    /// Latest physics frame, if one arrived in this connection.
    #[getter]
    fn frame(&self) -> Option<PyViewerFrame> {
        self.inner
            .frame
            .clone()
            .map(|inner| PyViewerFrame { inner })
    }

    /// Canonical scene metadata, if one arrived in this connection.
    #[getter]
    fn scene(&self) -> Option<PyViewerScene> {
        self.inner
            .scene
            .clone()
            .map(|inner| PyViewerScene { inner })
    }

    /// Retained debug scene filtered for this snapshot.
    #[getter]
    fn debug(&self) -> PyDebugScene {
        PyDebugScene::new(self.inner.debug.clone())
    }

    /// Custom action declaration for this connection.
    #[getter]
    fn custom_actions(&self) -> PyCustomActionDecl {
        PyCustomActionDecl {
            inner: self.inner.custom_actions.clone(),
        }
    }

    /// Optional car name tags for this connection.
    #[getter]
    fn car_names(&self) -> PyCarNameDecl {
        PyCarNameDecl {
            inner: self.inner.car_names.clone(),
        }
    }

    fn __repr__(&self) -> String {
        format!(
            "ViewerSnapshot(generation={}, status={}, received={}, transfers={})",
            self.inner.generation,
            self.status(),
            self.inner.received,
            self.inner.debug_transfers
        )
    }
}

/// Viewer-side listener for frames, controls, and retained scene data.
///
/// Use the object as a context manager. `close()` stops the receiver thread.
#[pyclass(name = "VisListener", module = "rocketsim._native")]
pub(crate) struct PyViewerListener {
    listener: Mutex<Option<ViewerListener>>,
    local_addr: String,
}

impl PyViewerListener {
    fn with_listener<R>(&self, f: impl FnOnce(&ViewerListener) -> R) -> PyResult<R> {
        let guard = self
            .listener
            .lock()
            .map_err(|_| PyRuntimeError::new_err("viewer listener state is unavailable"))?;
        let listener = guard
            .as_ref()
            .ok_or_else(|| PyRuntimeError::new_err("viewer listener is closed"))?;
        Ok(f(listener))
    }
}

impl Drop for PyViewerListener {
    fn drop(&mut self) {
        let listener = self.listener.get_mut().ok().and_then(Option::take);
        if let Some(mut listener) = listener {
            let _ = Python::try_attach(|py| {
                py.detach(move || listener.shutdown());
            });
        }
    }
}

#[pymethods]
impl PyViewerListener {
    /// Bind a viewer listener and start its receiver thread.
    ///
    /// Use port `0` to select an available port. The default is
    /// `127.0.0.1:0`.
    #[new]
    #[pyo3(signature = (address=None))]
    fn new(address: Option<&str>) -> PyResult<Self> {
        let address = address.unwrap_or("127.0.0.1:0");
        let parsed: SocketAddr = address.parse().map_err(|error| {
            PyValueError::new_err(format!(
                "viewer listener address must be numeric (IP:port): {error}"
            ))
        })?;
        let listener = ViewerListener::try_bind(&parsed.to_string()).map_err(io_error)?;
        let local_addr = listener.local_addr().to_string();
        Ok(Self {
            listener: Mutex::new(Some(listener)),
            local_addr,
        })
    }

    /// Address bound by this listener.
    #[getter]
    fn local_addr(&self) -> &str {
        &self.local_addr
    }

    /// Return one consistent snapshot of the listener.
    fn snapshot(&self) -> PyResult<PyViewerSnapshot> {
        self.with_listener(|listener| PyViewerSnapshot {
            inner: listener.snapshot(),
        })
    }

    /// Queue controls for the connected simulation.
    ///
    /// Pass `generation` from a snapshot to reject controls from an older
    /// connection. Return `true` when the listener accepts the message. This
    /// does not confirm delivery.
    #[pyo3(signature = (message, generation=None))]
    fn send_controls(&self, message: &Bound<'_, PyAny>, generation: Option<u64>) -> PyResult<bool> {
        let message = control_msg_from_py(message)?;
        self.with_listener(|listener| match generation {
            Some(generation) => listener.send_controls_for_generation(generation, message),
            None => listener.send_controls(message),
        })
    }

    /// Queue one custom action press for the current connection.
    ///
    /// Pass `generation` from a snapshot to reject a press for an older
    /// connection. The generation check and the press merge are atomic. The
    /// index refers to the declaration in `snapshot.custom_actions`.
    #[pyo3(signature = (index, generation=None))]
    fn queue_custom_press(&self, index: usize, generation: Option<u64>) -> PyResult<bool> {
        self.with_listener(|listener| match generation {
            Some(generation) => listener.queue_custom_press_for_generation(generation, index),
            None => listener.queue_custom_press(index),
        })
    }

    /// Stop the receiver thread. This method is idempotent.
    fn close(&self, py: Python<'_>) -> PyResult<()> {
        let listener = self
            .listener
            .lock()
            .map_err(|_| PyRuntimeError::new_err("viewer listener state is unavailable"))?
            .take();
        if let Some(mut listener) = listener {
            py.detach(move || listener.shutdown());
        }
        Ok(())
    }

    fn __enter__(slf: PyRef<'_, Self>) -> PyRef<'_, Self> {
        slf
    }

    fn __exit__(
        &self,
        py: Python<'_>,
        _exc_type: Option<&Bound<'_, PyAny>>,
        _exc_value: Option<&Bound<'_, PyAny>>,
        _traceback: Option<&Bound<'_, PyAny>>,
    ) -> PyResult<()> {
        self.close(py)
    }

    fn __repr__(&self) -> String {
        format!("ViewerListener(address={:?})", self.local_addr)
    }
}

/// Fixed-rate tick timer for interactive simulations.
#[pyclass(name = "VisTickPacer", module = "rocketsim._native")]
pub(crate) struct PyTickPacer {
    inner: TickPacer,
}

#[pymethods]
impl PyTickPacer {
    /// Create a timer with a fixed interval and a catch-up limit.
    #[new]
    #[pyo3(signature = (interval=None, max_catch_up=None))]
    fn new(interval: Option<f64>, max_catch_up: Option<u32>) -> PyResult<Self> {
        let interval = interval.unwrap_or_else(|| TICK_INTERVAL.as_secs_f64());
        let duration = Duration::try_from_secs_f64(interval).map_err(|error| {
            PyValueError::new_err(format!(
                "tick interval must be a positive duration: {error}"
            ))
        })?;
        Ok(Self {
            inner: TickPacer::new(duration, max_catch_up.unwrap_or(5)),
        })
    }

    /// Create a 120 Hz timer with at most five extra ticks per wait.
    #[staticmethod]
    fn at_120hz() -> Self {
        Self {
            inner: TickPacer::at_120hz(),
        }
    }

    /// Wait for the next deadline and return the number of ticks to run.
    fn wait(&mut self, py: Python<'_>) -> u32 {
        py.detach(|| self.inner.wait())
    }

    /// Configured interval between deadlines in seconds.
    #[getter]
    fn interval(&self) -> f64 {
        self.inner.interval().as_secs_f64()
    }

    /// Return accumulated timing counts.
    fn stats<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        pace_stats_to_py(py, self.inner.stats())
    }

    fn __repr__(&self) -> String {
        format!("TickPacer(interval={})", self.interval())
    }
}

/// Per-car live mutator options.
///
/// Apply these options explicitly before `step_tick`. This binding does not
/// apply them automatically.
#[pyclass(name = "VisMutators", module = "rocketsim._native")]
#[derive(Clone, Copy)]
pub(crate) struct PyMutators {
    inner: Mutators,
}

#[pymethods]
impl PyMutators {
    #[new]
    #[pyo3(signature = (
        unlimited_boost=false,
        boost_recharge=false,
        recharge_per_second=None,
        unlimited_flips=false,
        unlimited_double_jumps=false
    ))]
    fn new(
        unlimited_boost: bool,
        boost_recharge: bool,
        recharge_per_second: Option<f32>,
        unlimited_flips: bool,
        unlimited_double_jumps: bool,
    ) -> PyResult<Self> {
        if let Some(rate) = recharge_per_second
            && !rate.is_finite()
        {
            return Err(PyValueError::new_err("recharge_per_second must be finite"));
        }
        Ok(Self {
            inner: Mutators {
                unlimited_boost,
                boost_recharge,
                recharge_per_second: recharge_per_second.unwrap_or(DEFAULT_RECHARGE_PER_SECOND),
                unlimited_flips,
                unlimited_double_jumps,
            },
        })
    }

    #[getter]
    fn unlimited_boost(&self) -> bool {
        self.inner.unlimited_boost
    }

    #[setter]
    fn set_unlimited_boost(&mut self, value: bool) {
        self.inner.unlimited_boost = value;
    }

    #[getter]
    fn boost_recharge(&self) -> bool {
        self.inner.boost_recharge
    }

    #[setter]
    fn set_boost_recharge(&mut self, value: bool) {
        self.inner.boost_recharge = value;
    }

    #[getter]
    fn recharge_per_second(&self) -> f32 {
        self.inner.recharge_per_second
    }

    #[setter]
    fn set_recharge_per_second(&mut self, value: f32) -> PyResult<()> {
        if !value.is_finite() {
            return Err(PyValueError::new_err("recharge_per_second must be finite"));
        }
        self.inner.recharge_per_second = value;
        Ok(())
    }

    #[getter]
    fn unlimited_flips(&self) -> bool {
        self.inner.unlimited_flips
    }

    #[setter]
    fn set_unlimited_flips(&mut self, value: bool) {
        self.inner.unlimited_flips = value;
    }

    #[getter]
    fn unlimited_double_jumps(&self) -> bool {
        self.inner.unlimited_double_jumps
    }

    #[setter]
    fn set_unlimited_double_jumps(&mut self, value: bool) {
        self.inner.unlimited_double_jumps = value;
    }

    /// Return the four boolean flags as a protocol bitmask.
    #[allow(clippy::wrong_self_convention)]
    fn to_mask(&self) -> u8 {
        self.inner.to_mask()
    }

    /// Decode known mutator bits and ignore reserved bits.
    #[staticmethod]
    fn from_mask(mask: u8) -> Self {
        Self {
            inner: Mutators::from_mask(mask),
        }
    }

    /// Apply these options to one car before the next physics tick.
    fn apply_pre_tick(&self, py: Python<'_>, arena: Py<PyArena>, car_index: usize) -> PyResult<()> {
        if !self.inner.recharge_per_second.is_finite() {
            return Err(PyValueError::new_err("recharge_per_second must be finite"));
        }
        let mut arena = arena.try_borrow_mut(py).map_err(|error| {
            PyRuntimeError::new_err(format!("cannot borrow arena for mutators: {error}"))
        })?;
        if car_index >= arena.inner.num_cars() {
            return Err(PyIndexError::new_err(format!(
                "car index {car_index} is out of range for {} cars",
                arena.inner.num_cars()
            )));
        }
        self.inner.apply_pre_tick(&mut arena.inner, car_index);
        Ok(())
    }

    fn __repr__(&self) -> String {
        format!(
            "Mutators(unlimited_boost={}, boost_recharge={}, unlimited_flips={}, unlimited_double_jumps={})",
            self.inner.unlimited_boost,
            self.inner.boost_recharge,
            self.inner.unlimited_flips,
            self.inner.unlimited_double_jumps
        )
    }
}

/// Encode one control message as a versioned wire frame.
#[pyfunction]
fn vis_encode_control(py: Python<'_>, message: &Bound<'_, PyAny>) -> PyResult<Py<PyBytes>> {
    let message = control_msg_from_py(message)?;
    let bytes = proto::encode_control(&message);
    match proto::decode_control(&bytes) {
        Ok(Some(_)) => {}
        Ok(None) => {
            return Err(wire_error(proto::ProtocolError::InvalidData(
                "encoded control message is incomplete",
            )));
        }
        Err(error) => return Err(wire_error(error)),
    }
    Ok(PyBytes::new(py, &bytes).unbind())
}

/// Decode one control message from the start of `data`.
///
/// Return `None` when the message is incomplete. Raise `ProtocolError` when the
/// data is malformed.
#[pyfunction]
fn vis_decode_control(data: &[u8]) -> PyResult<Option<(PyControlMsg, usize)>> {
    match proto::decode_control(data) {
        Ok(Some((message, consumed))) => Ok(Some((PyControlMsg { inner: message }, consumed))),
        Ok(None) => Ok(None),
        Err(error) => Err(wire_error(error)),
    }
}

/// Encode one multiplexed simulation message.
///
/// The message uses the serde-shaped `SimMsg` record. This function validates
/// the encoded message with the existing protocol decoder.
#[pyfunction]
fn vis_encode_sim(py: Python<'_>, message: &Bound<'_, PyAny>) -> PyResult<Py<PyBytes>> {
    let message =
        from_py::<SimMsg>(message).map_err(|error| PyValueError::new_err(error.to_string()))?;
    let bytes = proto::encode_sim(&message);
    match proto::decode_sim(&bytes) {
        Ok(Some(_)) => {}
        Ok(None) => {
            return Err(wire_error(proto::ProtocolError::InvalidData(
                "encoded simulation message is incomplete",
            )));
        }
        Err(error) => return Err(wire_error(error)),
    }
    Ok(PyBytes::new(py, &bytes).unbind())
}

/// Decode one multiplexed simulation message from the start of `data`.
///
/// Return `None` when the message is incomplete. Raise `ProtocolError` when the
/// data is malformed. The result is a serde-shaped record.
#[pyfunction]
fn vis_decode_sim<'py>(
    py: Python<'py>,
    data: &[u8],
) -> PyResult<Option<(Bound<'py, PyAny>, usize)>> {
    match proto::decode_sim(data) {
        Ok(Some((message, consumed))) => Ok(Some((to_py(py, &message)?, consumed))),
        Ok(None) => Ok(None),
        Err(error) => Err(wire_error(error)),
    }
}

/// Encode a retained-scene publication after validation.
#[pyfunction]
fn vis_encode_debug_sync(py: Python<'_>, message: &Bound<'_, PyAny>) -> PyResult<Py<PyBytes>> {
    let message = from_py::<DebugSyncMsg>(message)
        .map_err(|error| PyValueError::new_err(error.to_string()))?;
    let bytes = proto::encode_debug_sync(&message).map_err(wire_error)?;
    Ok(PyBytes::new(py, &bytes).unbind())
}

/// Decode and validate one reassembled retained-scene payload.
#[pyfunction]
fn vis_decode_debug_sync<'py>(py: Python<'py>, data: &[u8]) -> PyResult<Bound<'py, PyAny>> {
    let message = proto::decode_debug_sync(data).map_err(wire_error)?;
    to_py(py, &message)
}

/// Split encoded retained-scene bytes into multiplexed chunk messages.
#[pyfunction]
fn vis_split_debug_sync<'py>(
    py: Python<'py>,
    data: &[u8],
    transfer_id: u64,
) -> PyResult<Vec<Py<PyAny>>> {
    proto::split_debug_sync(data, transfer_id)
        .into_iter()
        .map(|message| to_py(py, &message).map(Bound::unbind))
        .collect()
}

/// Register the viewer binding in the private extension module.
pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    let py = m.py();
    m.add("DEFAULT_VIEWER_ADDR", DEFAULT_VIEWER_ADDR)?;
    m.add("PROTOCOL_VERSION", PROTOCOL_VERSION)?;
    m.add("DEFAULT_PORT", proto::DEFAULT_PORT)?;
    m.add("MAX_SCENE_BYTES", MAX_SCENE_BYTES)?;
    m.add("MAX_CONTROL_BYTES", MAX_CONTROL_BYTES)?;
    m.add("MAX_SIM_MSG_BYTES", MAX_SIM_MSG_BYTES)?;
    m.add("MAX_DEBUG_SYNC_BYTES", MAX_DEBUG_SYNC_BYTES)?;
    m.add("DEBUG_CHUNK_SIZE", rocketsim_vis::proto::DEBUG_CHUNK_SIZE)?;
    m.add("MAX_CHUNKS_PER_TRANSFER", MAX_CHUNKS_PER_TRANSFER)?;
    m.add("MAX_CUSTOM_ACTIONS", MAX_CUSTOM_ACTIONS)?;
    m.add("MAX_CUSTOM_ACTION_NAME_BYTES", MAX_CUSTOM_ACTION_NAME_BYTES)?;
    m.add("MAX_CUSTOM_ACTION_KEY_BYTES", MAX_CUSTOM_ACTION_KEY_BYTES)?;
    m.add(
        "MAX_CUSTOM_ACTION_DEFAULT_KEYS",
        MAX_CUSTOM_ACTION_DEFAULT_KEYS,
    )?;
    m.add(
        "MAX_CUSTOM_BUTTON_LABEL_BYTES",
        MAX_CUSTOM_BUTTON_LABEL_BYTES,
    )?;
    m.add("MAX_CAR_NAMES", MAX_CAR_NAMES)?;
    m.add("MAX_CAR_NAME_BYTES", MAX_CAR_NAME_BYTES)?;
    m.add("MUT_UNLIMITED_BOOST", MUT_UNLIMITED_BOOST)?;
    m.add("MUT_BOOST_RECHARGE", MUT_BOOST_RECHARGE)?;
    m.add("MUT_UNLIMITED_FLIPS", MUT_UNLIMITED_FLIPS)?;
    m.add("MUT_UNLIMITED_DOUBLE_JUMPS", MUT_UNLIMITED_DOUBLE_JUMPS)?;
    m.add("MUT_KNOWN_MASK", MUT_KNOWN_MASK)?;
    m.add("ACTION_RESET", ACTION_RESET)?;
    m.add("ACTION_DRIBBLE", ACTION_DRIBBLE)?;
    m.add("ACTION_BALL_LAUNCH", ACTION_BALL_LAUNCH)?;
    m.add("TICK_HZ", TICK_HZ)?;
    m.add("TICK_INTERVAL", TICK_INTERVAL.as_secs_f64())?;
    m.add("DEFAULT_RECHARGE_PER_SECOND", DEFAULT_RECHARGE_PER_SECOND)?;
    m.add("MAX_BOOST", MAX_BOOST)?;
    m.add("MAX_RECHARGE_PER_SECOND", MAX_RECHARGE_PER_SECOND)?;
    m.add("RECHARGE_DELAY", RECHARGE_DELAY)?;
    m.add("VisProtocolError", py.get_type::<VisProtocolError>())?;

    m.add_class::<PyViewerSession>()?;
    m.add_class::<PyViewerListener>()?;
    m.add_class::<PyViewerSnapshot>()?;
    m.add_class::<PyViewerFrame>()?;
    m.add_class::<PyViewerScene>()?;
    m.add_class::<PyControlMsg>()?;
    m.add_class::<PyCustomActionDecl>()?;
    m.add_class::<PyCarNameDecl>()?;
    m.add_class::<PyTickPacer>()?;
    m.add_class::<PyMutators>()?;

    m.add_function(wrap_pyfunction!(vis_connect, m)?)?;
    m.add_function(wrap_pyfunction!(vis_launch, m)?)?;
    m.add_function(wrap_pyfunction!(vis_encode_control, m)?)?;
    m.add_function(wrap_pyfunction!(vis_decode_control, m)?)?;
    m.add_function(wrap_pyfunction!(vis_encode_sim, m)?)?;
    m.add_function(wrap_pyfunction!(vis_decode_sim, m)?)?;
    m.add_function(wrap_pyfunction!(vis_encode_debug_sync, m)?)?;
    m.add_function(wrap_pyfunction!(vis_decode_debug_sync, m)?)?;
    m.add_function(wrap_pyfunction!(vis_split_debug_sync, m)?)?;
    Ok(())
}
