"""Connect a RocketSim arena to the detached viewer.

A viewer session sends physics frames and retained debug drawings. It also
receives optional controls and action requests. The simulation does not apply
viewer input. Read the input in your loop and apply the values that you want.

Use :func:`connect` for an existing viewer. Use :func:`launch` to start or reuse
a viewer process. Both functions return a :class:`ViewerSession`. Use a session
as a context manager to release its sender thread and process lease::

    import rocketsim
    from rocketsim import vis

    arena = rocketsim.Arena(rocketsim.GameMode.THE_VOID)
    car = arena.add_car(rocketsim.Team.BLUE)
    pacer = vis.TickPacer()
    with vis.connect(arena, "127.0.0.1:39201") as session:
        for _ in range(120):
            message = session.latest_controls()
            if message is not None and message.car_index == car:
                arena.set_car_controls(car, message.controls)
            else:
                arena.set_car_controls(car, rocketsim.CarControls())
            arena.advance(pacer.wait())

Use :class:`ViewerListener` to receive a simulation connection. A listener
returns one coherent :class:`Snapshot` for each poll. The snapshot keeps the
frame, scene metadata, and debug scene in shared storage. It does not copy them
on each poll.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from os import PathLike
from types import TracebackType
from typing import Any, Literal, Self

from .. import _native
from .._arena import Arena
from .._types import ArenaState
from . import debug, protocol
from .debug import (
    FRAME_GROUP,
    IDENTITY_ROTATION,
    MAX_DEBUG_BYTES,
    MAX_GROUPS,
    MAX_ITEMS_PER_GROUP,
    MAX_MESH_INDICES,
    MAX_MESH_VERTICES,
    MAX_MESHES,
    MAX_NAME_LEN,
    MAX_POLYLINE_POINTS,
    MAX_TEXT_LEN,
    MAX_TEXTURE_BYTES,
    MAX_TEXTURE_DIM,
    MAX_TEXTURES,
    MAX_TOTAL_ITEMS,
    Anchor,
    BuiltinMesh,
    BuiltinTexture,
    Color,
    DebugError,
    DebugGroup,
    DebugInvalidNameError,
    DebugNotFoundError,
    DebugPayloadTooLargeError,
    DebugRenderer,
    DebugResourceInUseError,
    DebugScene,
    DebugStaleHandleError,
    DebugValidationError,
    DepthMode,
    Draw,
    DrawList,
    GroupHandle,
    GroupOptions,
    GroupTransform,
    ItemHandle,
    ItemRecord,
    ItemRef,
    Lifetime,
    Mat3,
    MeshHandle,
    MeshResource,
    TextAlign,
    TextureHandle,
    TextureResource,
    Vec3,
    Width,
    palette,
)
from .protocol import (
    ACTION_BALL_LAUNCH,
    ACTION_DRIBBLE,
    ACTION_RESET,
    DEBUG_CHUNK_SIZE,
    DEFAULT_PORT,
    DEFAULT_VIEWER_ADDR,
    MAX_CAR_NAME_BYTES,
    MAX_CAR_NAMES,
    MAX_CHUNKS_PER_TRANSFER,
    MAX_CONTROL_BYTES,
    MAX_CUSTOM_ACTION_DEFAULT_KEYS,
    MAX_CUSTOM_ACTION_KEY_BYTES,
    MAX_CUSTOM_ACTION_NAME_BYTES,
    MAX_CUSTOM_ACTIONS,
    MAX_CUSTOM_BUTTON_LABEL_BYTES,
    MAX_DEBUG_SYNC_BYTES,
    MAX_SCENE_BYTES,
    MAX_SIM_MSG_BYTES,
    MUT_BOOST_RECHARGE,
    MUT_KNOWN_MASK,
    MUT_UNLIMITED_BOOST,
    MUT_UNLIMITED_DOUBLE_JUMPS,
    MUT_UNLIMITED_FLIPS,
    PROTOCOL_VERSION,
    TICK_HZ,
    TICK_INTERVAL,
    CarNameDecl,
    ControlMsg,
    CustomActionButtonDef,
    CustomActionDecl,
    CustomActionDef,
    ProtocolError,
)

ConnectionStatus = Literal["waiting", "connected"]


def _value(raw: Any, name: str, default: Any = None) -> Any:
    if isinstance(raw, Mapping):
        return raw.get(name, default)
    return getattr(raw, name, default)


def _action_payload(action: Any) -> Any:
    if isinstance(action, CustomActionDef):
        return action.to_payload()
    if isinstance(action, Mapping):
        return dict(action)
    to_payload = getattr(action, "to_payload", None)
    if to_payload is not None:
        return to_payload()
    raise TypeError("custom actions must be CustomActionDef objects or mappings")


def _name_pairs(names: Any) -> list[tuple[int, str]]:
    if isinstance(names, Mapping):
        source = names.items()
    else:
        source = names
    pairs = []
    for item in source:
        if isinstance(item, Mapping):
            index = item.get("index", item.get("car_index"))
            name = item.get("name")
        else:
            index, name = item
        if index is None:
            raise ValueError("each car name needs a car index")
        pairs.append((int(index), str(name)))
    return pairs


def connect(arena: Arena, address: str = DEFAULT_VIEWER_ADDR) -> ViewerSession:
    """Connect an arena to a viewer at a numeric address.

    This function does not start a viewer process. The sender retries in the
    background until a viewer accepts the connection. Each arena accepts one
    session. Close the current session before you connect the arena again. An
    arena with a Rust viewer attachment is rejected.
    """
    return ViewerSession(_native.vis_connect(arena._inner, address))


def launch(
    arena: Arena,
    address: str = DEFAULT_VIEWER_ADDR,
    executable: str | PathLike[str] | None = None,
) -> ViewerSession:
    """Start or reuse a viewer, then connect an arena to it.

    Pass a numeric address. An existing listener at the address is reused. An
    optional executable path selects one viewer file. Without a path, the
    launcher uses ``ROCKETSIM_VIEWER``, files beside the application, and
    executable directories on ``PATH``.
    """
    return ViewerSession(_native.vis_launch(arena._inner, address, executable))


class ViewerSession:
    """One viewer attachment for one arena.

    Use the object as a context manager, or call :meth:`close`. Close does not
    borrow the arena, so it can run while a simulation thread steps the arena.
    A closed session does not detach a newer session for the same arena.
    """

    __slots__ = ("_raw",)

    def __init__(self, raw: Any) -> None:
        self._raw = raw

    @property
    def address(self) -> str:
        """Numeric address selected for this session."""
        return self._raw.address

    @property
    def connected(self) -> bool:
        """Return whether the sender currently holds a viewer connection."""
        return bool(self._raw.connected)

    def diagnostics(self) -> SenderDiagnostics | None:
        """Return sender counters and the last error, or ``None`` if detached."""
        raw = self._raw.diagnostics()
        return None if raw is None else SenderDiagnostics._from_native(raw)

    def clear_last_error(self) -> None:
        """Clear the last sender error without changing the connection."""
        self._raw.clear_last_error()

    def latest_controls(self) -> ControlMsg | None:
        """Return fresh viewer controls, or ``None`` when input is stale.

        Input is stale when it is absent, the link is down, or the newest input
        is more than 250 milliseconds old.
        """
        raw = self._raw.latest_controls()
        return None if raw is None else ControlMsg._from_native(raw)

    def spectated_car(self) -> int | None:
        """Return the car the viewer watches, or ``None`` for a free camera."""
        return self._raw.spectated_car()

    def take_actions(self) -> int:
        """Return and clear action request bits.

        The bits are :data:`ACTION_RESET`, :data:`ACTION_DRIBBLE`, and
        :data:`ACTION_BALL_LAUNCH`. The application performs each action.
        """
        return int(self._raw.take_actions())

    def set_custom_actions(
        self, actions: Iterable[CustomActionDef | Mapping[str, Any]]
    ) -> None:
        """Declare the ordered custom actions for the viewer."""
        self._raw.set_custom_actions([_action_payload(action) for action in actions])

    def take_custom_actions(self) -> list[str]:
        """Return and clear pressed custom action names in declaration order."""
        return list(self._raw.take_custom_actions())

    def take_custom_press_mask(self) -> int:
        """Return and clear the custom action press bitmask.

        Use this method or :meth:`take_custom_actions`, not both. Both methods
        consume the pending presses.
        """
        return int(self._raw.take_custom_press_mask())

    def set_car_names(
        self, names: Mapping[int, str] | Iterable[tuple[int, str]]
    ) -> None:
        """Declare optional car index and name pairs for the viewer."""
        self._raw.set_car_names(_name_pairs(names))

    def debug_renderer(self) -> DebugRenderer | None:
        """Return the retained-scene renderer, or ``None`` after close."""
        raw = self._raw.debug_renderer()
        return None if raw is None else DebugRenderer._from_native(raw)

    def close(self) -> None:
        """Stop the sender and release its thread and process lease.

        This method does not borrow the arena. It is safe to call while another
        thread steps the arena. A stopped session skips later snapshots.
        """
        self._raw.close()

    def __enter__(self) -> Self:
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc_value: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        self.close()

    def __repr__(self) -> str:
        return f"ViewerSession(address={self.address!r}, connected={self.connected})"


@dataclass(frozen=True)
class SenderError:
    """Last connection or encode error from a sender."""

    kind: Literal["connection", "encode"]
    message: str

    @classmethod
    def _from_native(cls, raw: Any) -> SenderError:
        return cls(
            kind=str(_value(raw, "kind", "connection")),  # type: ignore[arg-type]
            message=str(_value(raw, "message", "")),
        )


@dataclass(frozen=True)
class SenderDiagnostics:
    """Frame delivery counters and the last sender error."""

    connected: bool
    frames_published: int
    frames_sent: int
    frames_coalesced: int
    frames_dropped: int
    connect_failures: int
    last_error: SenderError | None

    @classmethod
    def _from_native(cls, raw: Any) -> SenderDiagnostics:
        last_error = _value(raw, "last_error", None)
        return cls(
            connected=bool(_value(raw, "connected", False)),
            frames_published=int(_value(raw, "frames_published", 0)),
            frames_sent=int(_value(raw, "frames_sent", 0)),
            frames_coalesced=int(_value(raw, "frames_coalesced", 0)),
            frames_dropped=int(_value(raw, "frames_dropped", 0)),
            connect_failures=int(_value(raw, "connect_failures", 0)),
            last_error=None
            if last_error is None
            else SenderError._from_native(last_error),
        )


@dataclass(frozen=True)
class PaceStats:
    """Accumulated counts from a :class:`TickPacer`."""

    ticks: int
    dropped: int
    max_backlog: int

    @classmethod
    def _from_native(cls, raw: Any) -> PaceStats:
        return cls(
            ticks=int(_value(raw, "ticks", 0)),
            dropped=int(_value(raw, "dropped", 0)),
            max_backlog=int(_value(raw, "max_backlog", 0)),
        )


class TickPacer:
    """Timer that requests bounded batches of simulation ticks.

    Call :meth:`wait`, then call ``arena.step_tick`` once for each returned
    tick. The pacer does not step an arena or change the simulation.
    """

    __slots__ = ("_raw",)

    def __init__(
        self, interval: float | None = None, max_catch_up: int | None = None
    ) -> None:
        self._raw = _native.VisTickPacer(interval, max_catch_up)

    @classmethod
    def at_120hz(cls) -> TickPacer:
        """Return a 120 Hz pacer with at most five extra ticks per wait."""
        pacer = cls.__new__(cls)
        pacer._raw = _native.VisTickPacer.at_120hz()
        return pacer

    def wait(self) -> int:
        """Wait for the next deadline and return the number of ticks to run."""
        return int(self._raw.wait())

    @property
    def interval(self) -> float:
        """Configured interval between deadlines in seconds."""
        return float(self._raw.interval)

    def stats(self) -> PaceStats:
        """Return accumulated timing counts."""
        return PaceStats._from_native(self._raw.stats())

    def __repr__(self) -> str:
        return f"TickPacer(interval={self.interval})"


class Mutators:
    """Per-car live mutator options.

    Apply the options explicitly before ``step_tick``. This class does not
    change an arena by itself.
    """

    __slots__ = ("_raw",)

    def __init__(
        self,
        unlimited_boost: bool = False,
        boost_recharge: bool = False,
        recharge_per_second: float | None = None,
        unlimited_flips: bool = False,
        unlimited_double_jumps: bool = False,
    ) -> None:
        self._raw = _native.VisMutators(
            unlimited_boost,
            boost_recharge,
            recharge_per_second,
            unlimited_flips,
            unlimited_double_jumps,
        )

    @classmethod
    def from_mask(cls, mask: int) -> Mutators:
        """Decode the known mutator bits and ignore reserved bits."""
        mutators = cls.__new__(cls)
        mutators._raw = _native.VisMutators.from_mask(int(mask))
        return mutators

    def to_mask(self) -> int:
        """Return the four boolean flags as a protocol bitmask."""
        return int(self._raw.to_mask())

    @property
    def unlimited_boost(self) -> bool:
        return bool(self._raw.unlimited_boost)

    @unlimited_boost.setter
    def unlimited_boost(self, value: bool) -> None:
        self._raw.unlimited_boost = bool(value)

    @property
    def boost_recharge(self) -> bool:
        return bool(self._raw.boost_recharge)

    @boost_recharge.setter
    def boost_recharge(self, value: bool) -> None:
        self._raw.boost_recharge = bool(value)

    @property
    def recharge_per_second(self) -> float:
        return float(self._raw.recharge_per_second)

    @recharge_per_second.setter
    def recharge_per_second(self, value: float) -> None:
        self._raw.recharge_per_second = float(value)

    @property
    def unlimited_flips(self) -> bool:
        return bool(self._raw.unlimited_flips)

    @unlimited_flips.setter
    def unlimited_flips(self, value: bool) -> None:
        self._raw.unlimited_flips = bool(value)

    @property
    def unlimited_double_jumps(self) -> bool:
        return bool(self._raw.unlimited_double_jumps)

    @unlimited_double_jumps.setter
    def unlimited_double_jumps(self, value: bool) -> None:
        self._raw.unlimited_double_jumps = bool(value)

    def apply_pre_tick(self, arena: Arena, car_index: int) -> None:
        """Apply these options to one car before the next physics tick."""
        self._raw.apply_pre_tick(arena._inner, car_index)

    def __repr__(self) -> str:
        return (
            "Mutators("
            f"unlimited_boost={self.unlimited_boost}, "
            f"boost_recharge={self.boost_recharge}, "
            f"unlimited_flips={self.unlimited_flips}, "
            f"unlimited_double_jumps={self.unlimited_double_jumps})"
        )


class Frame:
    """One physics frame from a viewer snapshot.

    The frame keeps shared storage. The arena state record is converted only
    when you read :attr:`state`.
    """

    __slots__ = ("_raw", "_scene", "_state")

    def __init__(self, raw: Any) -> None:
        self._raw = raw
        self._state: ArenaState | None = None
        self._scene: Scene | None = None

    @classmethod
    def _from_native(cls, raw: Any) -> Frame:
        return cls(raw)

    @property
    def dt(self) -> float:
        """Tick duration in seconds."""
        return float(self._raw.dt)

    @property
    def debug_tick(self) -> int:
        """Simulation update clock for retained debug lifetimes."""
        return int(self._raw.debug_tick)

    @property
    def state(self) -> ArenaState:
        """Typed arena state for this frame."""
        if self._state is None:
            self._state = ArenaState._from_native(self._raw.state)
        return self._state

    @property
    def scene(self) -> Scene | None:
        """Scene metadata carried by this frame, if present."""
        if self._scene is None:
            raw = self._raw.scene
            if raw is not None:
                self._scene = Scene._from_native(raw)
        return self._scene

    def to_dict(self) -> dict[str, Any]:
        """Return the serde-shaped frame record."""
        return self._raw.to_dict()

    def __repr__(self) -> str:
        return f"Frame(tick={self.debug_tick}, dt={self.dt})"


class Scene:
    """Canonical scene metadata received from a simulation."""

    __slots__ = ("_meshes", "_raw")

    def __init__(self, raw: Any) -> None:
        self._raw = raw
        self._meshes: tuple[dict[str, Any], ...] | None = None

    @classmethod
    def _from_native(cls, raw: Any) -> Scene:
        return cls(raw)

    @property
    def game_mode(self) -> str:
        """Lowercase game-mode name."""
        return str(self._raw.game_mode)

    @property
    def ball_radius(self) -> float:
        """Ball radius in Unreal units."""
        return float(self._raw.ball_radius)

    @property
    def meshes(self) -> tuple[dict[str, Any], ...]:
        """Collision mesh records with vertices in Unreal units."""
        if self._meshes is None:
            self._meshes = tuple(self._raw.meshes)
        return self._meshes

    def validate(self) -> bool:
        """Return whether the metadata passes protocol validation."""
        return bool(self._raw.validate())

    def to_dict(self) -> dict[str, Any]:
        """Return the serde-shaped scene metadata record."""
        return self._raw.to_dict()

    def __repr__(self) -> str:
        return (
            f"Scene(game_mode={self.game_mode!r}, ball_radius={self.ball_radius}, "
            f"meshes={len(self.meshes)})"
        )


class Snapshot:
    """Consistent viewer listener state at one point in time.

    The frame, scene metadata, and debug scene come from one session lock. The
    records use shared storage. Polls do not copy the full frame or scene.
    """

    __slots__ = (
        "_car_names",
        "_custom_actions",
        "_debug",
        "_frame",
        "_raw",
        "_scene",
    )

    def __init__(self, raw: Any) -> None:
        self._raw = raw
        self._frame: Frame | None = None
        self._scene: Scene | None = None
        self._debug: DebugScene | None = None
        self._custom_actions: CustomActionDecl | None = None
        self._car_names: CarNameDecl | None = None

    @classmethod
    def _from_native(cls, raw: Any) -> Snapshot:
        return cls(raw)

    @property
    def generation(self) -> int:
        """Connection generation. It changes on connect and disconnect."""
        return int(self._raw.generation)

    @property
    def status(self) -> ConnectionStatus:
        """Connection status: ``waiting`` or ``connected``."""
        return str(self._raw.status)  # type: ignore[return-value]

    @property
    def connected(self) -> bool:
        """Return whether a simulation is connected."""
        return self.status == "connected"

    @property
    def peer(self) -> str | None:
        """Simulation peer address when connected."""
        return self._raw.peer

    @property
    def received(self) -> int:
        """Total frames decoded since the listener started."""
        return int(self._raw.received)

    @property
    def debug_transfers(self) -> int:
        """Retained-scene transfers applied in this connection."""
        return int(self._raw.debug_transfers)

    @property
    def frame(self) -> Frame | None:
        """Latest physics frame in this connection."""
        if self._frame is None:
            raw = self._raw.frame
            if raw is not None:
                self._frame = Frame._from_native(raw)
        return self._frame

    @property
    def scene(self) -> Scene | None:
        """Canonical scene metadata in this connection."""
        if self._scene is None:
            raw = self._raw.scene
            if raw is not None:
                self._scene = Scene._from_native(raw)
        return self._scene

    @property
    def debug(self) -> DebugScene:
        """Filtered retained debug scene for this snapshot."""
        if self._debug is None:
            self._debug = DebugScene._from_native(self._raw.debug)
        return self._debug

    @property
    def custom_actions(self) -> CustomActionDecl:
        """Custom action declaration for this connection."""
        if self._custom_actions is None:
            self._custom_actions = CustomActionDecl._from_native(
                self._raw.custom_actions
            )
        return self._custom_actions

    @property
    def car_names(self) -> CarNameDecl:
        """Optional car name tags for this connection."""
        if self._car_names is None:
            self._car_names = CarNameDecl._from_native(self._raw.car_names)
        return self._car_names

    def __repr__(self) -> str:
        return (
            f"Snapshot(generation={self.generation}, status={self.status!r}, "
            f"received={self.received}, transfers={self.debug_transfers})"
        )


class ViewerListener:
    """Receive one simulation connection on a numeric address.

    Use the object as a context manager, or call :meth:`close`. The listener
    rejects a second simulation while one connection is active.
    """

    __slots__ = ("_raw",)

    def __init__(self, address: str = "127.0.0.1:0") -> None:
        self._raw = _native.VisListener(address)

    @property
    def local_addr(self) -> str:
        """Address bound by this listener."""
        return str(self._raw.local_addr)

    def snapshot(self) -> Snapshot:
        """Return one consistent snapshot of the listener."""
        return Snapshot._from_native(self._raw.snapshot())

    def send_controls(
        self, message: ControlMsg | Mapping[str, Any], generation: int | None = None
    ) -> bool:
        """Queue controls for the connected simulation.

        Pass a generation from :attr:`Snapshot.generation` to reject controls
        from an older connection. Return ``True`` when the listener accepts the
        message. This does not confirm delivery.
        """
        payload = (
            message._to_payload()
            if isinstance(message, ControlMsg)
            else _listener_control_payload(message)
        )
        return bool(self._raw.send_controls(payload, generation))

    def queue_custom_press(self, index: int, generation: int | None = None) -> bool:
        """Queue one custom action press by declaration index.

        Pass a generation from :attr:`Snapshot.generation` to reject a press for
        an older connection. The native listener checks the generation and
        merges the press under one lock. Return ``False`` for a stale
        generation, an out-of-range index, or no connection.
        """
        return bool(self._raw.queue_custom_press(int(index), generation))

    def close(self) -> None:
        """Stop the receiver thread. This method is idempotent."""
        self._raw.close()

    def __enter__(self) -> Self:
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc_value: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        self.close()

    def __repr__(self) -> str:
        return f"ViewerListener(address={self.local_addr!r})"


def _listener_control_payload(message: Any) -> Any:
    to_payload = getattr(message, "_to_payload", None)
    if to_payload is not None:
        return to_payload()
    return message


__all__ = [
    "ACTION_BALL_LAUNCH",
    "ACTION_DRIBBLE",
    "ACTION_RESET",
    "DEBUG_CHUNK_SIZE",
    "DEFAULT_PORT",
    "DEFAULT_VIEWER_ADDR",
    "FRAME_GROUP",
    "IDENTITY_ROTATION",
    "MAX_CAR_NAMES",
    "MAX_CAR_NAME_BYTES",
    "MAX_CHUNKS_PER_TRANSFER",
    "MAX_CONTROL_BYTES",
    "MAX_CUSTOM_ACTIONS",
    "MAX_CUSTOM_ACTION_DEFAULT_KEYS",
    "MAX_CUSTOM_ACTION_KEY_BYTES",
    "MAX_CUSTOM_ACTION_NAME_BYTES",
    "MAX_CUSTOM_BUTTON_LABEL_BYTES",
    "MAX_DEBUG_BYTES",
    "MAX_DEBUG_SYNC_BYTES",
    "MAX_GROUPS",
    "MAX_ITEMS_PER_GROUP",
    "MAX_MESHES",
    "MAX_MESH_INDICES",
    "MAX_MESH_VERTICES",
    "MAX_NAME_LEN",
    "MAX_POLYLINE_POINTS",
    "MAX_SCENE_BYTES",
    "MAX_SIM_MSG_BYTES",
    "MAX_TEXTURES",
    "MAX_TEXTURE_BYTES",
    "MAX_TEXTURE_DIM",
    "MAX_TEXT_LEN",
    "MAX_TOTAL_ITEMS",
    "MUT_BOOST_RECHARGE",
    "MUT_KNOWN_MASK",
    "MUT_UNLIMITED_BOOST",
    "MUT_UNLIMITED_DOUBLE_JUMPS",
    "MUT_UNLIMITED_FLIPS",
    "PROTOCOL_VERSION",
    "TICK_HZ",
    "TICK_INTERVAL",
    "Anchor",
    "BuiltinMesh",
    "BuiltinTexture",
    "CarNameDecl",
    "Color",
    "ConnectionStatus",
    "ControlMsg",
    "CustomActionButtonDef",
    "CustomActionDecl",
    "CustomActionDef",
    "DebugError",
    "DebugGroup",
    "DebugInvalidNameError",
    "DebugNotFoundError",
    "DebugPayloadTooLargeError",
    "DebugRenderer",
    "DebugResourceInUseError",
    "DebugScene",
    "DebugStaleHandleError",
    "DebugValidationError",
    "DepthMode",
    "Draw",
    "DrawList",
    "Frame",
    "GroupHandle",
    "GroupOptions",
    "GroupTransform",
    "ItemHandle",
    "ItemRecord",
    "ItemRef",
    "Lifetime",
    "Mat3",
    "MeshHandle",
    "MeshResource",
    "Mutators",
    "PaceStats",
    "ProtocolError",
    "Scene",
    "SenderDiagnostics",
    "SenderError",
    "Snapshot",
    "TextAlign",
    "TextureHandle",
    "TextureResource",
    "TickPacer",
    "Vec3",
    "ViewerListener",
    "ViewerSession",
    "Width",
    "connect",
    "debug",
    "launch",
    "palette",
    "protocol",
]
