"""Typed simulation value objects for the rocketsim Python package.

The classes in this module are immutable. Use them to read simulation state,
to build state for the Arena, and to inspect events. Every class converts from
and to the Rust serde shape. The public attribute names are long. The Rust wire
keys stay internal.

Use :func:`to_native` to convert a value object into the mapping or sequence
that the native module accepts. Use ``Class._from_native(data)`` to build a
value object from a native mapping. Use :func:`event_from_native` for one
simulation event.

Units follow the RocketSim documentation. Distance is in Unreal units (uu),
time is in seconds, and angles are in radians.
"""

from __future__ import annotations

import dataclasses
from collections.abc import Iterator, Mapping, Sequence
from dataclasses import dataclass, field
from enum import Enum
from functools import cache
from typing import Any, ClassVar

from . import _native

_MISSING = object()

# One import call for all stock values. The native module derives these values
# from the physics constants, so this module does not copy those constants.
_DEFAULTS: dict[str, Any] = _native._value_defaults()

_MUTATOR_DEFAULTS: dict[str, Any] = _DEFAULTS["mutator_config"]
_ARENA_DEFAULTS: dict[str, Any] = _DEFAULTS["arena_config"]
_CAR_CORE_DEFAULTS: dict[str, Any] = _DEFAULTS["car_core"]
_CAR_STATE_DEFAULTS: dict[str, Any] = _DEFAULTS["car_state"]
_BALL_DEFAULTS: dict[str, Any] = _DEFAULTS["ball_state"]
_HEATSEEKER_DEFAULTS: dict[str, Any] = _DEFAULTS["heatseeker_info"]
_DROPSHOT_DEFAULTS: dict[str, Any] = _DEFAULTS["dropshot_info"]
_BODY_PRESETS: dict[str, Any] = _DEFAULTS["car_body_presets"]
_OCTANE_DEFAULTS: dict[str, Any] = _BODY_PRESETS["Octane"]


def _as_mapping(value: Any, what: str = "value") -> Mapping[str, Any]:
    """Return ``value`` as a mapping or raise ``TypeError``."""
    if isinstance(value, Mapping):
        return value
    raise TypeError(f"{what} must be a mapping, not {type(value).__name__}")


def _field(
    data: Mapping[str, Any],
    key: str,
    *aliases: str,
    default: Any = _MISSING,
) -> Any:
    """Read one field with optional stable aliases."""
    for name in (key, *aliases):
        if name in data:
            return data[name]
    if default is not _MISSING:
        return default
    names = ", ".join((key, *aliases))
    raise KeyError(f"missing field: {names}")


def _from_native_same_fields(cls: type[Any], data: Any) -> Any:
    """Build ``cls`` from a mapping whose keys match its dataclass fields."""
    if isinstance(data, cls):
        return data
    data = _as_mapping(data, cls.__name__)
    values: dict[str, Any] = {}
    for item in dataclasses.fields(cls):
        if not item.init or item.name.startswith("_"):
            continue
        if item.name in data:
            values[item.name] = data[item.name]
        elif (
            item.default is dataclasses.MISSING
            and item.default_factory is dataclasses.MISSING
        ):
            raise KeyError(f"missing field: {item.name}")
    return cls(**values)


def _simple_to_native(value: Any) -> dict[str, Any]:
    """Convert a dataclass with matching field names to a mapping."""
    return {
        item.name: getattr(value, item.name)
        for item in dataclasses.fields(value)
        if not item.name.startswith("_")
    }


def _curve(value: Any) -> tuple[tuple[float, float], ...]:
    """Normalize a linear-piece curve to a tuple of float pairs."""
    pairs: list[tuple[float, float]] = []
    for piece in value:
        x, y = piece
        pairs.append((float(x), float(y)))
    return tuple(pairs)


class _NativeValue:
    """Base class for values that convert to a native serde shape."""

    __slots__ = ()

    def _to_native(self) -> Any:
        raise NotImplementedError

    def to_native(self) -> Any:
        """Return this value in the native serde shape."""
        return _to_native_value(self)

    def replace(self, **changes: Any) -> Any:
        """Return a copy with the given fields replaced."""
        return dataclasses.replace(self, **changes)


class _RustEnum(str, Enum):
    """Base class for enums whose values use the Rust serde spelling."""

    __slots__ = ()

    def __str__(self) -> str:
        return self.value

    def __repr__(self) -> str:
        return f"{type(self).__name__}.{self.name}"

    def _to_native(self) -> str:
        return self.value

    def to_native(self) -> str:
        """Return the Rust serde spelling."""
        return self.value

    @classmethod
    def _from_native(cls, data: Any) -> Any:
        if isinstance(data, cls):
            return data
        if isinstance(data, str):
            return cls(data)
        raise TypeError(f"{cls.__name__} requires a string, not {type(data).__name__}")


class GameMode(_RustEnum):
    """Game mode. The mode controls meshes, goals, and ball behavior."""

    SOCCAR = "Soccar"
    HOOPS = "Hoops"
    HEATSEEKER = "Heatseeker"
    SNOWDAY = "Snowday"
    DROPSHOT = "Dropshot"
    THE_VOID = "TheVoid"


class Team(_RustEnum):
    """Team that owns a car."""

    BLUE = "Blue"
    ORANGE = "Orange"


class ArenaMemWeightMode(_RustEnum):
    """Broadphase memory and performance tradeoff."""

    HEAVY = "Heavy"
    BALANCED = "Balanced"
    LIGHT = "Light"


class BallRotationMode(_RustEnum):
    """How the arena simulates the sphere ball rotation."""

    SIMULATED = "Simulated"
    LOCKED = "Locked"


class DemoMode(_RustEnum):
    """How car-to-car contact awards a demolition."""

    NORMAL = "Normal"
    ON_CONTACT = "OnContact"
    DISABLED = "Disabled"


class CarBodyPreset(_RustEnum):
    """Named stock car body preset."""

    OCTANE = "Octane"
    DOMINUS = "Dominus"
    PLANK = "Plank"
    BREAKOUT = "Breakout"
    HYBRID = "Hybrid"
    MERC = "Merc"
    PSYCLOPS = "Psyclops"


class ActivationState(_RustEnum):
    """Whether a physics body integrates motion."""

    ACTIVE = "Active"
    SLEEPING = "Sleeping"
    DISABLE_SIMULATION = "DisableSimulation"
    WANTS_DEACTIVATION = "WantsDeactivation"


class TileDamageState(_RustEnum):
    """Dropshot tile health."""

    FULL = "Full"
    DAMAGED = "Damaged"
    BROKEN = "Broken"


class UserInfoType(_RustEnum):
    """Kind of physics body reported by a raycast or wheel contact."""

    NONE = "None"
    CAR = "Car"
    BALL = "Ball"
    DROPSHOT_TILE = "DropshotTile"


@dataclass(frozen=True, slots=True, order=True, init=False)
class Vec3(_NativeValue):
    """Three-component vector in Unreal units or radians.

    The constructor accepts three numbers, a three-item sequence, another
    :class:`Vec3`, or a mapping with ``x``, ``y``, and ``z`` keys.
    """

    x: float
    y: float
    z: float

    ZERO: ClassVar[Vec3]
    ONE: ClassVar[Vec3]
    X: ClassVar[Vec3]
    Y: ClassVar[Vec3]
    Z: ClassVar[Vec3]
    UP: ClassVar[Vec3]

    def __init__(
        self, x: Any = 0.0, y: float | None = None, z: float | None = None
    ) -> None:
        if y is None and z is None:
            if isinstance(x, Vec3):
                x, y, z = x.x, x.y, x.z
            elif isinstance(x, Mapping):
                x, y, z = x["x"], x["y"], x["z"]
            elif isinstance(x, (int, float)):
                y = z = 0.0
            else:
                values = tuple(x)
                if len(values) != 3:
                    raise ValueError(f"Vec3 requires three values, got {len(values)}")
                x, y, z = values
        elif y is None or z is None:
            raise TypeError("Vec3 requires all three components")
        object.__setattr__(self, "x", float(x))
        object.__setattr__(self, "y", float(y))
        object.__setattr__(self, "z", float(z))

    def __repr__(self) -> str:
        return f"Vec3({self.x!r}, {self.y!r}, {self.z!r})"

    def __len__(self) -> int:
        return 3

    def __iter__(self) -> Iterator[float]:
        return iter((self.x, self.y, self.z))

    def __getitem__(self, index: int | slice) -> Any:
        return (self.x, self.y, self.z)[index]

    def to_tuple(self) -> tuple[float, float, float]:
        """Return ``(x, y, z)``."""
        return (self.x, self.y, self.z)

    def _to_native(self) -> list[float]:
        return [self.x, self.y, self.z]

    @classmethod
    def _from_native(cls, data: Any) -> Vec3:
        if isinstance(data, Vec3):
            return data
        return cls(data)


Vec3.ZERO = Vec3(0.0, 0.0, 0.0)
Vec3.ONE = Vec3(1.0, 1.0, 1.0)
Vec3.X = Vec3(1.0, 0.0, 0.0)
Vec3.Y = Vec3(0.0, 1.0, 0.0)
Vec3.Z = Vec3(0.0, 0.0, 1.0)
Vec3.UP = Vec3.Z


@dataclass(frozen=True, slots=True, init=False)
class Mat3(_NativeValue):
    """Three-by-three rotation matrix.

    The three attributes are the matrix columns. The constructor accepts three
    column vectors, a flat nine-item sequence in column order, a three-item
    sequence of columns, or a mapping with ``x_axis``, ``y_axis``, and
    ``z_axis`` keys. A call with no arguments returns the identity matrix.
    """

    x_axis: Vec3
    y_axis: Vec3
    z_axis: Vec3

    IDENTITY: ClassVar[Mat3]
    ZERO: ClassVar[Mat3]

    def __init__(
        self,
        x_axis: Any = None,
        y_axis: Any = None,
        z_axis: Any = None,
    ) -> None:
        if x_axis is None and y_axis is None and z_axis is None:
            x_axis, y_axis, z_axis = Vec3.X, Vec3.Y, Vec3.Z
        elif y_axis is None and z_axis is None:
            if isinstance(x_axis, Mapping):
                source = x_axis
                if "x_axis" in source and "y_axis" in source and "z_axis" in source:
                    x_axis, y_axis, z_axis = (
                        source["x_axis"],
                        source["y_axis"],
                        source["z_axis"],
                    )
                else:
                    columns = _field(source, "columns", "cols")
                    x_axis, y_axis, z_axis = columns[0], columns[1], columns[2]
            else:
                values = tuple(x_axis)
                if len(values) == 9:
                    x_axis = Vec3(values[0], values[1], values[2])
                    y_axis = Vec3(values[3], values[4], values[5])
                    z_axis = Vec3(values[6], values[7], values[8])
                elif len(values) == 3 and all(
                    isinstance(item, (Vec3, Sequence))
                    and not isinstance(item, (str, bytes))
                    for item in values
                ):
                    x_axis, y_axis, z_axis = values
                else:
                    raise ValueError(
                        "Mat3 requires 9 values, 3 columns, or x_axis/y_axis/z_axis"
                    )
        elif y_axis is None or z_axis is None:
            raise TypeError("Mat3 requires all three columns")

        object.__setattr__(self, "x_axis", Vec3._from_native(x_axis))
        object.__setattr__(self, "y_axis", Vec3._from_native(y_axis))
        object.__setattr__(self, "z_axis", Vec3._from_native(z_axis))

    @classmethod
    def identity(cls) -> Mat3:
        """Return the identity rotation."""
        return cls(Vec3.X, Vec3.Y, Vec3.Z)

    @classmethod
    def from_cols_array(cls, values: Sequence[float]) -> Mat3:
        """Build a matrix from nine values in column order."""
        return cls(values)

    @classmethod
    def from_columns(cls, x_axis: Any, y_axis: Any, z_axis: Any) -> Mat3:
        """Build a matrix from three column vectors."""
        return cls(x_axis, y_axis, z_axis)

    @classmethod
    def from_rows(cls, x_row: Any, y_row: Any, z_row: Any) -> Mat3:
        """Build a matrix from three row vectors."""
        rows = (
            Vec3._from_native(x_row),
            Vec3._from_native(y_row),
            Vec3._from_native(z_row),
        )
        return cls(
            Vec3(rows[0].x, rows[1].x, rows[2].x),
            Vec3(rows[0].y, rows[1].y, rows[2].y),
            Vec3(rows[0].z, rows[1].z, rows[2].z),
        )

    def __len__(self) -> int:
        return 3

    def __iter__(self) -> Iterator[Vec3]:
        return iter((self.x_axis, self.y_axis, self.z_axis))

    def __getitem__(self, index: int | slice) -> Any:
        return (self.x_axis, self.y_axis, self.z_axis)[index]

    @property
    def columns(self) -> tuple[Vec3, Vec3, Vec3]:
        """Return the three matrix columns."""
        return (self.x_axis, self.y_axis, self.z_axis)

    @property
    def rows(self) -> tuple[Vec3, Vec3, Vec3]:
        """Return the three matrix rows."""
        return (
            Vec3(self.x_axis.x, self.y_axis.x, self.z_axis.x),
            Vec3(self.x_axis.y, self.y_axis.y, self.z_axis.y),
            Vec3(self.x_axis.z, self.y_axis.z, self.z_axis.z),
        )

    def transposed(self) -> Mat3:
        """Return the transpose of this matrix."""
        rows = self.rows
        return Mat3(rows[0], rows[1], rows[2])

    def to_flat(self) -> tuple[float, ...]:
        """Return nine values in column order."""
        return (
            self.x_axis.x,
            self.x_axis.y,
            self.x_axis.z,
            self.y_axis.x,
            self.y_axis.y,
            self.y_axis.z,
            self.z_axis.x,
            self.z_axis.y,
            self.z_axis.z,
        )

    def _to_native(self) -> list[float]:
        return list(self.to_flat())

    @classmethod
    def _from_native(cls, data: Any) -> Mat3:
        if isinstance(data, Mat3):
            return data
        return cls(data)


Mat3.IDENTITY = Mat3(Vec3.X, Vec3.Y, Vec3.Z)
Mat3.ZERO = Mat3(Vec3.ZERO, Vec3.ZERO, Vec3.ZERO)


@dataclass(frozen=True, slots=True, init=False)
class PhysState(_NativeValue):
    """Pose and motion shared by cars and the ball.

    ``position`` and ``velocity`` use uu and uu/s. ``angular_velocity`` uses
    rad/s. ``rotation`` columns are forward (X), right (Y), and up (Z).
    """

    position: Vec3
    rotation: Mat3
    velocity: Vec3
    angular_velocity: Vec3

    DEFAULT: ClassVar[PhysState]

    def __init__(
        self,
        position: Any = None,
        rotation: Any = None,
        velocity: Any = None,
        angular_velocity: Any = None,
        *,
        pos: Any = None,
        rot_mat: Any = None,
        vel: Any = None,
        ang_vel: Any = None,
    ) -> None:
        if position is None:
            position = pos
        if rotation is None:
            rotation = rot_mat
        if velocity is None:
            velocity = vel
        if angular_velocity is None:
            angular_velocity = ang_vel
        object.__setattr__(self, "position", Vec3() if position is None else position)
        object.__setattr__(
            self,
            "rotation",
            Mat3.identity() if rotation is None else rotation,
        )
        object.__setattr__(self, "velocity", Vec3() if velocity is None else velocity)
        object.__setattr__(
            self,
            "angular_velocity",
            Vec3() if angular_velocity is None else angular_velocity,
        )
        self.__post_init__()

    def __post_init__(self) -> None:
        object.__setattr__(self, "position", Vec3._from_native(self.position))
        object.__setattr__(self, "rotation", Mat3._from_native(self.rotation))
        object.__setattr__(self, "velocity", Vec3._from_native(self.velocity))
        object.__setattr__(
            self, "angular_velocity", Vec3._from_native(self.angular_velocity)
        )

    @property
    def pos(self) -> Vec3:
        """Alias for :attr:`position`."""
        return self.position

    @property
    def rot_mat(self) -> Mat3:
        """Alias for :attr:`rotation`."""
        return self.rotation

    @property
    def vel(self) -> Vec3:
        """Alias for :attr:`velocity`."""
        return self.velocity

    @property
    def ang_vel(self) -> Vec3:
        """Alias for :attr:`angular_velocity`."""
        return self.angular_velocity

    @property
    def forward(self) -> Vec3:
        """Forward direction (rotation X column)."""
        return self.rotation.x_axis

    @property
    def right(self) -> Vec3:
        """Right direction (rotation Y column)."""
        return self.rotation.y_axis

    @property
    def up(self) -> Vec3:
        """Up direction (rotation Z column)."""
        return self.rotation.z_axis

    def _to_native(self) -> dict[str, Any]:
        return {
            "pos": self.position,
            "rot_mat": self.rotation,
            "vel": self.velocity,
            "ang_vel": self.angular_velocity,
        }

    @classmethod
    def _from_native(cls, data: Any) -> PhysState:
        if isinstance(data, cls):
            return data
        data = _as_mapping(data, cls.__name__)
        return cls(
            position=_field(data, "position", "pos"),
            rotation=_field(data, "rotation", "rot_mat"),
            velocity=_field(data, "velocity", "vel"),
            angular_velocity=_field(data, "angular_velocity", "ang_vel"),
        )


PhysState.DEFAULT = PhysState._from_native(_DEFAULTS["phys_state"])


@dataclass(frozen=True, slots=True)
class WheelPairConfig(_NativeValue):
    """Geometry of one wheel pair. All lengths use uu."""

    wheel_radius: float = 0.0
    suspension_rest_length: float = 0.0
    connection_point_offset: Vec3 = field(default_factory=Vec3)

    def __post_init__(self) -> None:
        object.__setattr__(
            self,
            "connection_point_offset",
            Vec3._from_native(self.connection_point_offset),
        )

    def _to_native(self) -> dict[str, Any]:
        return _simple_to_native(self)

    @classmethod
    def _from_native(cls, data: Any) -> WheelPairConfig:
        return _from_native_same_fields(cls, data)


@dataclass(frozen=True, slots=True)
class CarControls(_NativeValue):
    """Driver inputs for the next simulation tick.

    Analog axes are normally in ``-1..1``. ``jump`` uses the rising edge.
    """

    throttle: float = 0.0
    steer: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    roll: float = 0.0
    jump: bool = False
    boost: bool = False
    handbrake: bool = False

    DEFAULT: ClassVar[CarControls]

    def clamp(self) -> CarControls:
        """Return a copy with the analog axes clamped to ``-1..1``."""
        return self.replace(
            throttle=max(-1.0, min(1.0, self.throttle)),
            steer=max(-1.0, min(1.0, self.steer)),
            pitch=max(-1.0, min(1.0, self.pitch)),
            yaw=max(-1.0, min(1.0, self.yaw)),
            roll=max(-1.0, min(1.0, self.roll)),
        )

    @property
    def pyr(self) -> Vec3:
        """Return ``(pitch, yaw, roll)`` as a vector."""
        return Vec3(self.pitch, self.yaw, self.roll)

    def to_floats(self) -> tuple[float, ...]:
        """Return the eight input values with booleans as ``0.0`` or ``1.0``."""
        return (
            self.throttle,
            self.steer,
            self.pitch,
            self.yaw,
            self.roll,
            float(self.jump),
            float(self.boost),
            float(self.handbrake),
        )

    @classmethod
    def from_floats(
        cls,
        values: Sequence[float],
        boolean_thresh: float = 0.5,
    ) -> CarControls:
        """Build controls from eight values. Values above the threshold are true."""
        if len(values) != 8:
            raise ValueError(f"CarControls requires 8 values, got {len(values)}")
        return cls(
            throttle=float(values[0]),
            steer=float(values[1]),
            pitch=float(values[2]),
            yaw=float(values[3]),
            roll=float(values[4]),
            jump=float(values[5]) > boolean_thresh,
            boost=float(values[6]) > boolean_thresh,
            handbrake=float(values[7]) > boolean_thresh,
        )

    def with_throttle(self, value: float) -> CarControls:
        return self.replace(throttle=value)

    def with_steer(self, value: float) -> CarControls:
        return self.replace(steer=value)

    def with_pitch(self, value: float) -> CarControls:
        return self.replace(pitch=value)

    def with_yaw(self, value: float) -> CarControls:
        return self.replace(yaw=value)

    def with_roll(self, value: float) -> CarControls:
        return self.replace(roll=value)

    def with_jump(self, value: bool) -> CarControls:
        return self.replace(jump=value)

    def with_boost(self, value: bool) -> CarControls:
        return self.replace(boost=value)

    def with_handbrake(self, value: bool) -> CarControls:
        return self.replace(handbrake=value)

    def _to_native(self) -> dict[str, Any]:
        return _simple_to_native(self)

    @classmethod
    def _from_native(cls, data: Any) -> CarControls:
        return _from_native_same_fields(cls, data)


CarControls.DEFAULT = CarControls()


@dataclass(frozen=True, slots=True)
class CarTuning(_NativeValue):
    """Smoothed and accumulated car state values."""

    handbrake_val: float = 0.0
    is_supersonic: bool = False
    supersonic_grace_timer: float = 0.0
    time_since_boosted: float = 0.0
    boosting_time: float = 0.0
    is_boosting: bool = False
    air_time: float = 0.0

    DEFAULT: ClassVar[CarTuning]

    def _to_native(self) -> dict[str, Any]:
        return _simple_to_native(self)

    @classmethod
    def _from_native(cls, data: Any) -> CarTuning:
        return _from_native_same_fields(cls, data)


CarTuning.DEFAULT = CarTuning._from_native(_DEFAULTS["car_tuning"])


@dataclass(frozen=True, slots=True)
class CarBodyConfig(_NativeValue):
    """Hitbox, wheel, and handling configuration for a car body.

    Use the stock constants such as :attr:`OCTANE` or :attr:`DOMINUS`. Use
    :meth:`custom` to supply your own geometry. The preset is identity
    metadata. A tuning change keeps the preset.
    """

    hitbox_size: Vec3 = field(
        default_factory=lambda: Vec3._from_native(_OCTANE_DEFAULTS["hitbox_size"])
    )
    hitbox_pos_offset: Vec3 = field(
        default_factory=lambda: Vec3._from_native(_OCTANE_DEFAULTS["hitbox_pos_offset"])
    )
    front_wheels: WheelPairConfig = field(
        default_factory=lambda: WheelPairConfig._from_native(
            _OCTANE_DEFAULTS["front_wheels"]
        )
    )
    back_wheels: WheelPairConfig = field(
        default_factory=lambda: WheelPairConfig._from_native(
            _OCTANE_DEFAULTS["back_wheels"]
        )
    )
    three_wheels: bool = bool(_OCTANE_DEFAULTS["three_wheels"])
    dodge_deadzone: float = float(_OCTANE_DEFAULTS["dodge_deadzone"])
    steer_angle_curve: tuple[tuple[float, float], ...] = field(
        default_factory=lambda: _curve(_OCTANE_DEFAULTS["steer_angle_curve"])
    )
    powerslide_steer_angle_curve: tuple[tuple[float, float], ...] = field(
        default_factory=lambda: _curve(_OCTANE_DEFAULTS["powerslide_steer_angle_curve"])
    )
    preset: CarBodyPreset | None = CarBodyPreset.OCTANE
    respawn_height_uu: float | None = None

    OCTANE: ClassVar[CarBodyConfig]
    DOMINUS: ClassVar[CarBodyConfig]
    PLANK: ClassVar[CarBodyConfig]
    BREAKOUT: ClassVar[CarBodyConfig]
    HYBRID: ClassVar[CarBodyConfig]
    MERC: ClassVar[CarBodyConfig]
    PSYCLOPS: ClassVar[CarBodyConfig]
    DEFAULT: ClassVar[CarBodyConfig]
    DEFAULT_DODGE_DEADZONE: ClassVar[float]

    def __post_init__(self) -> None:
        object.__setattr__(self, "hitbox_size", Vec3._from_native(self.hitbox_size))
        object.__setattr__(
            self,
            "hitbox_pos_offset",
            Vec3._from_native(self.hitbox_pos_offset),
        )
        object.__setattr__(
            self, "front_wheels", WheelPairConfig._from_native(self.front_wheels)
        )
        object.__setattr__(
            self, "back_wheels", WheelPairConfig._from_native(self.back_wheels)
        )
        object.__setattr__(self, "steer_angle_curve", _curve(self.steer_angle_curve))
        object.__setattr__(
            self,
            "powerslide_steer_angle_curve",
            _curve(self.powerslide_steer_angle_curve),
        )
        if self.preset is not None:
            object.__setattr__(self, "preset", CarBodyPreset._from_native(self.preset))

    @classmethod
    def custom(
        cls,
        hitbox_size: Any,
        hitbox_pos_offset: Any,
        front_wheels: Any,
        back_wheels: Any,
        *,
        three_wheels: bool = False,
        dodge_deadzone: float | None = None,
        steer_angle_curve: Any = None,
        powerslide_steer_angle_curve: Any = None,
        respawn_height_uu: float | None = None,
    ) -> CarBodyConfig:
        """Build a body with your own geometry and no preset."""
        return cls(
            hitbox_size=hitbox_size,
            hitbox_pos_offset=hitbox_pos_offset,
            front_wheels=front_wheels,
            back_wheels=back_wheels,
            three_wheels=three_wheels,
            dodge_deadzone=(
                cls.DEFAULT_DODGE_DEADZONE if dodge_deadzone is None else dodge_deadzone
            ),
            steer_angle_curve=(
                _OCTANE_DEFAULTS["steer_angle_curve"]
                if steer_angle_curve is None
                else steer_angle_curve
            ),
            powerslide_steer_angle_curve=(
                _OCTANE_DEFAULTS["powerslide_steer_angle_curve"]
                if powerslide_steer_angle_curve is None
                else powerslide_steer_angle_curve
            ),
            preset=None,
            respawn_height_uu=respawn_height_uu,
        )

    def with_hitbox_size(self, value: Any) -> CarBodyConfig:
        return self.replace(hitbox_size=value)

    def with_hitbox_pos_offset(self, value: Any) -> CarBodyConfig:
        return self.replace(hitbox_pos_offset=value)

    def with_front_wheels(self, value: Any) -> CarBodyConfig:
        return self.replace(front_wheels=value)

    def with_back_wheels(self, value: Any) -> CarBodyConfig:
        return self.replace(back_wheels=value)

    def with_three_wheels(self, value: bool) -> CarBodyConfig:
        return self.replace(three_wheels=value)

    def with_dodge_deadzone(self, value: float) -> CarBodyConfig:
        return self.replace(dodge_deadzone=value)

    def with_steer_angle_curve(self, value: Any) -> CarBodyConfig:
        return self.replace(steer_angle_curve=value)

    def with_powerslide_steer_angle_curve(self, value: Any) -> CarBodyConfig:
        return self.replace(powerslide_steer_angle_curve=value)

    def with_preset(self, preset: CarBodyPreset) -> CarBodyConfig:
        return self.replace(preset=preset)

    def without_preset(self) -> CarBodyConfig:
        return self.replace(preset=None)

    def with_respawn_height_uu(self, value: float) -> CarBodyConfig:
        return self.replace(respawn_height_uu=value)

    def without_respawn_height_uu(self) -> CarBodyConfig:
        return self.replace(respawn_height_uu=None)

    def _to_native(self) -> dict[str, Any]:
        result = _simple_to_native(self)
        if result["respawn_height_uu"] is None:
            del result["respawn_height_uu"]
        return result

    @classmethod
    def _from_native(cls, data: Any) -> CarBodyConfig:
        if isinstance(data, cls):
            return data
        data = _as_mapping(data, cls.__name__)
        return cls(
            hitbox_size=_field(data, "hitbox_size"),
            hitbox_pos_offset=_field(data, "hitbox_pos_offset"),
            front_wheels=_field(data, "front_wheels"),
            back_wheels=_field(data, "back_wheels"),
            three_wheels=_field(data, "three_wheels"),
            dodge_deadzone=_field(data, "dodge_deadzone"),
            steer_angle_curve=_field(data, "steer_angle_curve"),
            powerslide_steer_angle_curve=_field(data, "powerslide_steer_angle_curve"),
            preset=_field(data, "preset", default=None),
            respawn_height_uu=_field(data, "respawn_height_uu", default=None),
        )


for _preset_name, _preset_data in _BODY_PRESETS.items():
    setattr(
        CarBodyConfig,
        _preset_name.upper(),
        CarBodyConfig._from_native(_preset_data),
    )
CarBodyConfig.DEFAULT = CarBodyConfig.OCTANE
CarBodyConfig.DEFAULT_DODGE_DEADZONE = float(_OCTANE_DEFAULTS["dodge_deadzone"])


@dataclass(frozen=True, slots=True)
class CarCore(_NativeValue):
    """Core car fields used to build or replace a car snapshot."""

    phys: PhysState = field(
        default_factory=lambda: PhysState._from_native(_CAR_CORE_DEFAULTS["phys"])
    )
    controls: CarControls = field(default_factory=CarControls)
    has_jumped: bool = bool(_CAR_CORE_DEFAULTS["has_jumped"])
    has_double_jumped: bool = bool(_CAR_CORE_DEFAULTS["has_double_jumped"])
    has_flipped: bool = bool(_CAR_CORE_DEFAULTS["has_flipped"])
    flip_rel_torque: Vec3 = field(
        default_factory=lambda: Vec3._from_native(_CAR_CORE_DEFAULTS["flip_rel_torque"])
    )
    jump_ticks: int = int(_CAR_CORE_DEFAULTS["jump_ticks"])
    flip_time: float = float(_CAR_CORE_DEFAULTS["flip_time"])
    is_flipping: bool = bool(_CAR_CORE_DEFAULTS["is_flipping"])
    is_jumping: bool = bool(_CAR_CORE_DEFAULTS["is_jumping"])
    jump_hold_broken: bool = bool(_CAR_CORE_DEFAULTS["jump_hold_broken"])
    air_time_since_jump: float = float(_CAR_CORE_DEFAULTS["air_time_since_jump"])
    boost: float = float(_CAR_CORE_DEFAULTS["boost"])
    is_auto_flipping: bool = bool(_CAR_CORE_DEFAULTS["is_auto_flipping"])
    auto_flip_timer: float = float(_CAR_CORE_DEFAULTS["auto_flip_timer"])
    auto_flip_torque_scale: float = float(_CAR_CORE_DEFAULTS["auto_flip_torque_scale"])
    bump_cooldown_timer: float = float(_CAR_CORE_DEFAULTS["bump_cooldown_timer"])
    bump_cooldown_victim: int | None = None
    last_extra_hit_tick: int | None = None
    is_demoed: bool = bool(_CAR_CORE_DEFAULTS["is_demoed"])
    demo_respawn_timer: float = float(_CAR_CORE_DEFAULTS["demo_respawn_timer"])

    DEFAULT: ClassVar[CarCore]

    def __post_init__(self) -> None:
        object.__setattr__(self, "phys", PhysState._from_native(self.phys))
        object.__setattr__(self, "controls", CarControls._from_native(self.controls))
        object.__setattr__(
            self,
            "flip_rel_torque",
            Vec3._from_native(self.flip_rel_torque),
        )

    @classmethod
    def grounded(cls, phys: Any, boost: float) -> CarCore:
        """Build a grounded state with clear jump and flip flags."""
        maximum = float(_MUTATOR_DEFAULTS["car_max_boost_amount"])
        return cls(
            phys=phys,
            boost=max(0.0, min(maximum, boost)),
            has_jumped=False,
            has_double_jumped=False,
            has_flipped=False,
            is_jumping=False,
            is_flipping=False,
        )

    @classmethod
    def aerial(cls, phys: Any) -> CarCore:
        """Build an airborne state with flip reset ready."""
        return cls(
            phys=phys,
            has_jumped=False,
            has_double_jumped=False,
            has_flipped=False,
            is_jumping=False,
            is_flipping=False,
        )

    @classmethod
    def jumping(cls, phys: Any, ticks: int) -> CarCore:
        """Build an active jump state with the given elapsed tick count."""
        return cls(phys=phys, has_jumped=True, is_jumping=True, jump_ticks=ticks)

    @classmethod
    def flipping(cls, phys: Any, rel_torque: Any) -> CarCore:
        """Build an active flip state with the given relative torque."""
        return cls(
            phys=phys,
            has_jumped=True,
            has_flipped=True,
            is_flipping=True,
            flip_rel_torque=rel_torque,
        )

    def with_controls(self, controls: Any) -> CarCore:
        return self.replace(controls=controls)

    def with_boost(self, boost: float) -> CarCore:
        maximum = float(_MUTATOR_DEFAULTS["car_max_boost_amount"])
        return self.replace(boost=max(0.0, min(maximum, boost)))

    def with_vel(self, vel: Any) -> CarCore:
        return self.replace(phys=self.phys.replace(velocity=_vec3(vel)))

    def with_pos(self, pos: Any) -> CarCore:
        return self.replace(phys=self.phys.replace(position=_vec3(pos)))

    def with_rot_mat(self, rot_mat: Any) -> CarCore:
        return self.replace(phys=self.phys.replace(rotation=rot_mat))

    def with_ang_vel(self, ang_vel: Any) -> CarCore:
        return self.replace(phys=self.phys.replace(angular_velocity=_vec3(ang_vel)))

    def _to_native(self) -> dict[str, Any]:
        return _simple_to_native(self)

    @classmethod
    def _from_native(cls, data: Any) -> CarCore:
        return _from_native_same_fields(cls, data)


CarCore.DEFAULT = CarCore._from_native(_CAR_CORE_DEFAULTS)


def _vec3(value: Any) -> Vec3:
    """Convert a value to :class:`Vec3`."""
    return Vec3._from_native(value)


@dataclass(frozen=True, slots=True)
class CarState(_NativeValue):
    """Public car state for inspection and replay.

    This value is not an exact physics checkpoint. The hidden native cache is
    kept when it exists. A new value uses the stock cache.
    """

    phys: PhysState = field(
        default_factory=lambda: PhysState._from_native(_CAR_STATE_DEFAULTS["phys"])
    )
    controls: CarControls = field(default_factory=CarControls)
    has_jumped: bool = bool(_CAR_STATE_DEFAULTS["has_jumped"])
    has_double_jumped: bool = bool(_CAR_STATE_DEFAULTS["has_double_jumped"])
    has_flipped: bool = bool(_CAR_STATE_DEFAULTS["has_flipped"])
    flip_rel_torque: Vec3 = field(
        default_factory=lambda: Vec3._from_native(
            _CAR_STATE_DEFAULTS["flip_rel_torque"]
        )
    )
    jump_ticks: int = int(_CAR_STATE_DEFAULTS["jump_ticks"])
    flip_time: float = float(_CAR_STATE_DEFAULTS["flip_time"])
    is_flipping: bool = bool(_CAR_STATE_DEFAULTS["is_flipping"])
    is_jumping: bool = bool(_CAR_STATE_DEFAULTS["is_jumping"])
    jump_hold_broken: bool = bool(_CAR_STATE_DEFAULTS["jump_hold_broken"])
    air_time: float = float(_CAR_STATE_DEFAULTS["air_time"])
    air_time_since_jump: float = float(_CAR_STATE_DEFAULTS["air_time_since_jump"])
    boost: float = float(_CAR_STATE_DEFAULTS["boost"])
    handbrake_val: float = float(_CAR_STATE_DEFAULTS["handbrake_val"])
    is_supersonic: bool = bool(_CAR_STATE_DEFAULTS["is_supersonic"])
    supersonic_grace_timer: float = float(_CAR_STATE_DEFAULTS["supersonic_grace_timer"])
    time_since_boosted: float = float(_CAR_STATE_DEFAULTS["time_since_boosted"])
    boosting_time: float = float(_CAR_STATE_DEFAULTS["boosting_time"])
    is_boosting: bool = bool(_CAR_STATE_DEFAULTS["is_boosting"])
    is_auto_flipping: bool = bool(_CAR_STATE_DEFAULTS["is_auto_flipping"])
    auto_flip_timer: float = float(_CAR_STATE_DEFAULTS["auto_flip_timer"])
    auto_flip_torque_scale: float = float(_CAR_STATE_DEFAULTS["auto_flip_torque_scale"])
    bump_cooldown_timer: float = float(_CAR_STATE_DEFAULTS["bump_cooldown_timer"])
    bump_cooldown_victim: int | None = None
    last_extra_hit_tick: int | None = None
    is_demoed: bool = bool(_CAR_STATE_DEFAULTS["is_demoed"])
    demo_respawn_timer: float = float(_CAR_STATE_DEFAULTS["demo_respawn_timer"])
    _cache: Mapping[str, Any] | None = field(
        default=None, init=False, repr=False, compare=False
    )

    DEFAULT: ClassVar[CarState]

    def __post_init__(self) -> None:
        object.__setattr__(self, "phys", PhysState._from_native(self.phys))
        object.__setattr__(self, "controls", CarControls._from_native(self.controls))
        object.__setattr__(
            self,
            "flip_rel_torque",
            Vec3._from_native(self.flip_rel_torque),
        )

    @property
    def position(self) -> Vec3:
        """Car position in uu."""
        return self.phys.position

    @property
    def rotation(self) -> Mat3:
        """Car rotation matrix."""
        return self.phys.rotation

    @property
    def velocity(self) -> Vec3:
        """Car linear velocity in uu/s."""
        return self.phys.velocity

    @property
    def angular_velocity(self) -> Vec3:
        """Car angular velocity in rad/s."""
        return self.phys.angular_velocity

    def replace(self, **changes: Any) -> CarState:
        """Return a copy and keep the hidden native cache."""
        result = dataclasses.replace(self, **changes)
        object.__setattr__(result, "_cache", self._cache)
        return result

    def core(self) -> CarCore:
        """Return the core fields of this state."""
        return CarCore(
            phys=self.phys,
            controls=self.controls,
            has_jumped=self.has_jumped,
            has_double_jumped=self.has_double_jumped,
            has_flipped=self.has_flipped,
            flip_rel_torque=self.flip_rel_torque,
            jump_ticks=self.jump_ticks,
            flip_time=self.flip_time,
            is_flipping=self.is_flipping,
            is_jumping=self.is_jumping,
            jump_hold_broken=self.jump_hold_broken,
            air_time_since_jump=self.air_time_since_jump,
            boost=self.boost,
            is_auto_flipping=self.is_auto_flipping,
            auto_flip_timer=self.auto_flip_timer,
            auto_flip_torque_scale=self.auto_flip_torque_scale,
            bump_cooldown_timer=self.bump_cooldown_timer,
            bump_cooldown_victim=self.bump_cooldown_victim,
            last_extra_hit_tick=self.last_extra_hit_tick,
            is_demoed=self.is_demoed,
            demo_respawn_timer=self.demo_respawn_timer,
        )

    def tuning(self) -> CarTuning:
        """Return the tuning fields of this state."""
        return CarTuning(
            handbrake_val=self.handbrake_val,
            is_supersonic=self.is_supersonic,
            supersonic_grace_timer=self.supersonic_grace_timer,
            time_since_boosted=self.time_since_boosted,
            boosting_time=self.boosting_time,
            is_boosting=self.is_boosting,
            air_time=self.air_time,
        )

    @classmethod
    def from_core(
        cls,
        core: CarCore,
        tuning: CarTuning | None = None,
    ) -> CarState:
        """Build a state from core fields and optional tuning values."""
        core = CarCore._from_native(core)
        tuning = CarTuning.DEFAULT if tuning is None else CarTuning._from_native(tuning)
        return cls(
            phys=core.phys,
            controls=core.controls,
            has_jumped=core.has_jumped,
            has_double_jumped=core.has_double_jumped,
            has_flipped=core.has_flipped,
            flip_rel_torque=core.flip_rel_torque,
            jump_ticks=core.jump_ticks,
            flip_time=core.flip_time,
            is_flipping=core.is_flipping,
            is_jumping=core.is_jumping,
            jump_hold_broken=core.jump_hold_broken,
            air_time=tuning.air_time,
            air_time_since_jump=core.air_time_since_jump,
            boost=core.boost,
            handbrake_val=tuning.handbrake_val,
            is_supersonic=tuning.is_supersonic,
            supersonic_grace_timer=tuning.supersonic_grace_timer,
            time_since_boosted=tuning.time_since_boosted,
            boosting_time=tuning.boosting_time,
            is_boosting=tuning.is_boosting,
            is_auto_flipping=core.is_auto_flipping,
            auto_flip_timer=core.auto_flip_timer,
            auto_flip_torque_scale=core.auto_flip_torque_scale,
            bump_cooldown_timer=core.bump_cooldown_timer,
            bump_cooldown_victim=core.bump_cooldown_victim,
            last_extra_hit_tick=core.last_extra_hit_tick,
            is_demoed=core.is_demoed,
            demo_respawn_timer=core.demo_respawn_timer,
        )

    def with_tuning(self, tuning: CarTuning) -> CarState:
        """Return a copy with the tuning fields replaced."""
        tuning = CarTuning._from_native(tuning)
        return self.replace(
            handbrake_val=tuning.handbrake_val,
            is_supersonic=tuning.is_supersonic,
            supersonic_grace_timer=tuning.supersonic_grace_timer,
            time_since_boosted=tuning.time_since_boosted,
            boosting_time=tuning.boosting_time,
            is_boosting=tuning.is_boosting,
            air_time=tuning.air_time,
        )

    def _to_native(self) -> dict[str, Any]:
        result = _simple_to_native(self)
        result["cache"] = (
            _CAR_STATE_DEFAULTS["cache"] if self._cache is None else self._cache
        )
        return result

    @classmethod
    def _from_native(cls, data: Any) -> CarState:
        if isinstance(data, cls):
            return data
        data = _as_mapping(data, cls.__name__)
        result = _from_native_same_fields(cls, data)
        object.__setattr__(result, "_cache", _field(data, "cache", default=None))
        return result


CarState.DEFAULT = CarState._from_native(_CAR_STATE_DEFAULTS)


@dataclass(frozen=True, slots=True, init=False)
class CarInfo(_NativeValue):
    """Arena index, team, and body configuration of a car."""

    index: int
    team: Team
    config: CarBodyConfig

    DEFAULT: ClassVar[CarInfo]

    def __init__(
        self,
        index: int | None = None,
        team: Team | str = Team.BLUE,
        config: CarBodyConfig | Mapping[str, Any] | None = None,
        *,
        idx: int | None = None,
    ) -> None:
        if index is None:
            index = 0 if idx is None else idx
        object.__setattr__(self, "index", index)
        object.__setattr__(self, "team", team)
        object.__setattr__(
            self,
            "config",
            CarBodyConfig.OCTANE if config is None else config,
        )
        self.__post_init__()

    def __post_init__(self) -> None:
        object.__setattr__(self, "index", int(self.index))
        object.__setattr__(self, "team", Team._from_native(self.team))
        object.__setattr__(self, "config", CarBodyConfig._from_native(self.config))

    @property
    def idx(self) -> int:
        """Alias for :attr:`index`."""
        return self.index

    def _to_native(self) -> dict[str, Any]:
        return {"idx": self.index, "team": self.team, "config": self.config}

    @classmethod
    def _from_native(cls, data: Any) -> CarInfo:
        if isinstance(data, cls):
            return data
        data = _as_mapping(data, cls.__name__)
        return cls(
            index=int(_field(data, "index", "idx")),
            team=_field(data, "team"),
            config=_field(data, "config"),
        )


CarInfo.DEFAULT = CarInfo._from_native(_DEFAULTS["car_info"])


@dataclass(frozen=True, slots=True)
class HeatseekerInfo(_NativeValue):
    """Heatseeker target and speed state."""

    y_target_dir: int = int(_HEATSEEKER_DEFAULTS["y_target_dir"])
    cur_target_speed: float = float(_HEATSEEKER_DEFAULTS["cur_target_speed"])
    time_since_hit: float = float(_HEATSEEKER_DEFAULTS["time_since_hit"])

    DEFAULT: ClassVar[HeatseekerInfo]

    @property
    def target_direction(self) -> int:
        """``0`` for no target, ``1`` for the Orange goal, ``-1`` for Blue."""
        return self.y_target_dir

    @property
    def current_target_speed(self) -> float:
        """Current seek speed in uu/s."""
        return self.cur_target_speed

    def _to_native(self) -> dict[str, Any]:
        return _simple_to_native(self)

    @classmethod
    def _from_native(cls, data: Any) -> HeatseekerInfo:
        return _from_native_same_fields(cls, data)


HeatseekerInfo.DEFAULT = HeatseekerInfo._from_native(_HEATSEEKER_DEFAULTS)


@dataclass(frozen=True, slots=True)
class DropshotInfo(_NativeValue):
    """Dropshot charge and damage state.

    ``recent_hit_force`` is the force in uu/s that the ball absorbed recently.
    It decays with time and limits the force that the next hit can add.
    ``charge_reset_tick`` is the arena tick when the current charge started.
    ``last_hit_car_idx`` is the last car that hit the ball in this charge.
    """

    charge_level: int = int(_DROPSHOT_DEFAULTS["charge_level"])
    accumulated_hit_force: float = float(_DROPSHOT_DEFAULTS["accumulated_hit_force"])
    y_target_dir: int = int(_DROPSHOT_DEFAULTS["y_target_dir"])
    last_damage_tick: int | None = None
    recent_hit_force: float = float(_DROPSHOT_DEFAULTS["recent_hit_force"])
    charge_reset_tick: int | None = None
    last_hit_car_idx: int | None = None

    DEFAULT: ClassVar[DropshotInfo]

    @property
    def target_direction(self) -> int:
        """``0`` for none, ``-1`` for Blue, ``1`` for Orange."""
        return self.y_target_dir

    def _to_native(self) -> dict[str, Any]:
        return _simple_to_native(self)

    @classmethod
    def _from_native(cls, data: Any) -> DropshotInfo:
        return _from_native_same_fields(cls, data)


DropshotInfo.DEFAULT = DropshotInfo._from_native(_DROPSHOT_DEFAULTS)


@dataclass(frozen=True, slots=True)
class BallState(_NativeValue):
    """Ball position, motion, activation, and game-mode state."""

    phys: PhysState = field(
        default_factory=lambda: PhysState._from_native(_BALL_DEFAULTS["phys"])
    )
    hs_info: HeatseekerInfo = field(default_factory=HeatseekerInfo)
    ds_info: DropshotInfo = field(default_factory=DropshotInfo)
    tick_count_since_kickoff: int = int(_BALL_DEFAULTS["tick_count_since_kickoff"])
    activation_state: ActivationState = field(
        default_factory=lambda: ActivationState._from_native(
            _BALL_DEFAULTS["activation_state"]
        )
    )
    deactivation_time: float = float(_BALL_DEFAULTS["deactivation_time"])

    DEFAULT: ClassVar[BallState]

    def __post_init__(self) -> None:
        object.__setattr__(self, "phys", PhysState._from_native(self.phys))
        object.__setattr__(self, "hs_info", HeatseekerInfo._from_native(self.hs_info))
        object.__setattr__(self, "ds_info", DropshotInfo._from_native(self.ds_info))
        object.__setattr__(
            self,
            "activation_state",
            ActivationState._from_native(self.activation_state),
        )

    @property
    def heatseeker(self) -> HeatseekerInfo:
        """Alias for :attr:`hs_info`."""
        return self.hs_info

    @property
    def dropshot(self) -> DropshotInfo:
        """Alias for :attr:`ds_info`."""
        return self.ds_info

    @property
    def position(self) -> Vec3:
        """Ball position in uu."""
        return self.phys.position

    @property
    def rotation(self) -> Mat3:
        """Ball rotation matrix."""
        return self.phys.rotation

    @property
    def velocity(self) -> Vec3:
        """Ball linear velocity in uu/s."""
        return self.phys.velocity

    @property
    def angular_velocity(self) -> Vec3:
        """Ball angular velocity in rad/s."""
        return self.phys.angular_velocity

    def wake(self) -> BallState:
        """Return a copy with an active ball and a clear deactivation timer."""
        return self.replace(
            activation_state=ActivationState.ACTIVE,
            deactivation_time=0.0,
        )

    def _to_native(self) -> dict[str, Any]:
        return _simple_to_native(self)

    @classmethod
    def _from_native(cls, data: Any) -> BallState:
        return _from_native_same_fields(cls, data)


BallState.DEFAULT = BallState._from_native(_BALL_DEFAULTS)


@dataclass(frozen=True, slots=True, init=False)
class BoostPadConfig(_NativeValue):
    """Static boost-pad layout entry: position and size class."""

    position: Vec3
    is_big: bool

    def __init__(
        self,
        position: Any = None,
        is_big: bool = False,
        *,
        pos: Any = None,
    ) -> None:
        if position is None:
            position = pos
        object.__setattr__(self, "position", Vec3() if position is None else position)
        object.__setattr__(self, "is_big", bool(is_big))
        self.__post_init__()

    def __post_init__(self) -> None:
        object.__setattr__(self, "position", Vec3._from_native(self.position))

    @property
    def pos(self) -> Vec3:
        """Alias for :attr:`position`."""
        return self.position

    def _to_native(self) -> dict[str, Any]:
        return {"pos": self.position, "is_big": self.is_big}

    @classmethod
    def _from_native(cls, data: Any) -> BoostPadConfig:
        if isinstance(data, cls):
            return data
        data = _as_mapping(data, cls.__name__)
        return cls(
            position=_field(data, "position", "pos"),
            is_big=bool(_field(data, "is_big")),
        )


@dataclass(frozen=True, slots=True, init=False)
class BoostPadState(_NativeValue):
    """Dynamic boost-pad state: cooldown and touching car indices."""

    touching_car_indices: tuple[int, ...]
    cooldown: float

    DEFAULT: ClassVar[BoostPadState]

    def __init__(
        self,
        touching_car_indices: Sequence[int] = (),
        cooldown: float = 0.0,
        *,
        touching_car_idxs: Sequence[int] | None = None,
    ) -> None:
        if touching_car_idxs is not None:
            touching_car_indices = touching_car_idxs
        object.__setattr__(self, "touching_car_indices", touching_car_indices)
        object.__setattr__(self, "cooldown", cooldown)
        self.__post_init__()

    def __post_init__(self) -> None:
        object.__setattr__(
            self,
            "touching_car_indices",
            tuple(int(index) for index in self.touching_car_indices),
        )
        object.__setattr__(self, "cooldown", float(self.cooldown))

    @property
    def touching_car_idxs(self) -> tuple[int, ...]:
        """Alias for :attr:`touching_car_indices`."""
        return self.touching_car_indices

    def is_active(self) -> bool:
        """Return ``True`` when the pad can be picked up."""
        return self.cooldown <= 0.0

    def _to_native(self) -> dict[str, Any]:
        return {
            "touching_car_idxs": list(self.touching_car_indices),
            "cooldown": self.cooldown,
        }

    @classmethod
    def _from_native(cls, data: Any) -> BoostPadState:
        if isinstance(data, cls):
            return data
        data = _as_mapping(data, cls.__name__)
        return cls(
            touching_car_indices=_field(
                data,
                "touching_car_indices",
                "touching_car_idxs",
                default=(),
            ),
            cooldown=_field(data, "cooldown", default=0.0),
        )


BoostPadState.DEFAULT = BoostPadState._from_native(_DEFAULTS["boost_pad_state"])


def _tiles(
    value: Any,
) -> tuple[tuple[TileDamageState, ...], tuple[TileDamageState, ...]]:
    rows = [tuple(TileDamageState._from_native(item) for item in row) for row in value]
    if len(rows) != 2:
        raise ValueError(f"tile states require two teams, got {len(rows)}")
    width = len(rows[0])
    if width == 0 or any(len(row) != width for row in rows):
        raise ValueError("tile states require the same non-zero tile count per team")
    return (rows[0], rows[1])


_DEFAULT_TILES = _tiles(_DEFAULTS["tile_states"]["states"])


@dataclass(frozen=True, slots=True)
class TileStates(_NativeValue):
    """All Dropshot tiles. The first row is Blue and the second row is Orange."""

    states: tuple[tuple[TileDamageState, ...], ...] = field(
        default_factory=lambda: _DEFAULT_TILES
    )

    DEFAULT: ClassVar[TileStates]

    def __post_init__(self) -> None:
        object.__setattr__(self, "states", _tiles(self.states))

    @property
    def blue(self) -> tuple[TileDamageState, ...]:
        """Blue team tile states."""
        return self.states[0]

    @property
    def orange(self) -> tuple[TileDamageState, ...]:
        """Orange team tile states."""
        return self.states[1]

    def get_team_states(self, team: Team | str) -> tuple[TileDamageState, ...]:
        """Return the tile states for one team."""
        team = Team._from_native(team)
        return self.states[0] if team is Team.BLUE else self.states[1]

    def _to_native(self) -> dict[str, Any]:
        return {"states": self.states}

    @classmethod
    def _from_native(cls, data: Any) -> TileStates:
        if isinstance(data, cls):
            return data
        if isinstance(data, Mapping):
            return cls(states=_field(data, "states"))
        return cls(states=data)


TileStates.DEFAULT = TileStates._from_native(_DEFAULTS["tile_states"])


@dataclass(frozen=True, slots=True)
class MutatorConfig(_NativeValue):
    """Tunable game physics and rules.

    The default values are the Soccar values. Use :meth:`new` for another
    game mode.
    """

    gravity: Vec3 = field(
        default_factory=lambda: Vec3._from_native(_MUTATOR_DEFAULTS["gravity"])
    )
    car_mass: float = float(_MUTATOR_DEFAULTS["car_mass"])
    ball_mass: float = float(_MUTATOR_DEFAULTS["ball_mass"])
    ball_max_speed: float = float(_MUTATOR_DEFAULTS["ball_max_speed"])
    ball_drag: float = float(_MUTATOR_DEFAULTS["ball_drag"])
    jump_accel: float = float(_MUTATOR_DEFAULTS["jump_accel"])
    jump_immediate_force: float = float(_MUTATOR_DEFAULTS["jump_immediate_force"])
    boost_accel_ground: float = float(_MUTATOR_DEFAULTS["boost_accel_ground"])
    boost_accel_air: float = float(_MUTATOR_DEFAULTS["boost_accel_air"])
    boost_used_per_second: float = float(_MUTATOR_DEFAULTS["boost_used_per_second"])
    respawn_delay: float = float(_MUTATOR_DEFAULTS["respawn_delay"])
    bump_cooldown_time: float = float(_MUTATOR_DEFAULTS["bump_cooldown_time"])
    car_max_boost_amount: float = float(_MUTATOR_DEFAULTS["car_max_boost_amount"])
    car_spawn_boost_amount: float = float(_MUTATOR_DEFAULTS["car_spawn_boost_amount"])
    boost_pad_amount_small: float = float(_MUTATOR_DEFAULTS["boost_pad_amount_small"])
    boost_pad_amount_big: float = float(_MUTATOR_DEFAULTS["boost_pad_amount_big"])
    boost_pad_cooldown_big: float = float(_MUTATOR_DEFAULTS["boost_pad_cooldown_big"])
    boost_pad_cooldown_small: float = float(
        _MUTATOR_DEFAULTS["boost_pad_cooldown_small"]
    )
    ball_hit_extra_force_scale: float = float(
        _MUTATOR_DEFAULTS["ball_hit_extra_force_scale"]
    )
    bump_force_scale: float = float(_MUTATOR_DEFAULTS["bump_force_scale"])
    ball_radius: float = float(_MUTATOR_DEFAULTS["ball_radius"])
    unlimited_flips: bool = bool(_MUTATOR_DEFAULTS["unlimited_flips"])
    unlimited_double_jumps: bool = bool(_MUTATOR_DEFAULTS["unlimited_double_jumps"])
    recharge_boost_enabled: bool = bool(_MUTATOR_DEFAULTS["recharge_boost_enabled"])
    recharge_boost_per_second: float = float(
        _MUTATOR_DEFAULTS["recharge_boost_per_second"]
    )
    recharge_boost_delay: float = float(_MUTATOR_DEFAULTS["recharge_boost_delay"])
    demo_mode: DemoMode = field(
        default_factory=lambda: DemoMode._from_native(_MUTATOR_DEFAULTS["demo_mode"])
    )
    enable_team_demos: bool = bool(_MUTATOR_DEFAULTS["enable_team_demos"])
    goal_base_threshold_y: float = float(_MUTATOR_DEFAULTS["goal_base_threshold_y"])
    boost_pads_enabled: bool = bool(_MUTATOR_DEFAULTS["boost_pads_enabled"])

    DEFAULT: ClassVar[MutatorConfig]

    def __post_init__(self) -> None:
        object.__setattr__(self, "gravity", Vec3._from_native(self.gravity))
        object.__setattr__(self, "demo_mode", DemoMode._from_native(self.demo_mode))

    @classmethod
    def new(cls, game_mode: GameMode | str) -> MutatorConfig:
        """Return the default mutators for a game mode."""
        game_mode = GameMode._from_native(game_mode)
        return cls._from_native(
            _native._value_mode_defaults(game_mode.value)["mutator_config"]
        )

    def _to_native(self) -> dict[str, Any]:
        return _simple_to_native(self)

    @classmethod
    def _from_native(cls, data: Any) -> MutatorConfig:
        return _from_native_same_fields(cls, data)


MutatorConfig.DEFAULT = MutatorConfig._from_native(_MUTATOR_DEFAULTS)


@cache
def _default_mutators(game_mode_value: str) -> MutatorConfig:
    return MutatorConfig._from_native(
        _native._value_mode_defaults(game_mode_value)["mutator_config"]
    )


@dataclass(frozen=True, slots=True, init=False)
class ArenaConfig(_NativeValue):
    """Settings used to build an Arena.

    A call with no arguments returns the Soccar defaults. ``mutators`` follows
    ``game_mode`` when you do not supply it explicitly.
    """

    game_mode: GameMode
    mutators: MutatorConfig
    mem_weight_mode: ArenaMemWeightMode
    min_pos: Vec3
    max_pos: Vec3
    max_aabb_len: float
    no_ball_rot: bool
    ball_rotation: BallRotationMode
    custom_boost_pads: tuple[BoostPadConfig, ...] | None
    rng_seed: int | None

    DEFAULT: ClassVar[ArenaConfig]

    def __init__(
        self,
        game_mode: GameMode | str = GameMode.SOCCAR,
        mutators: MutatorConfig | Mapping[str, Any] | None = None,
        mem_weight_mode: ArenaMemWeightMode | str | None = None,
        min_pos: Any = None,
        max_pos: Any = None,
        max_aabb_len: float | None = None,
        no_ball_rot: bool | None = None,
        ball_rotation: BallRotationMode | str | None = None,
        custom_boost_pads: Sequence[Any] | None = None,
        rng_seed: int | None = None,
    ) -> None:
        mode = GameMode._from_native(game_mode)
        if mutators is None:
            mutators_value = _default_mutators(mode.value)
        else:
            mutators_value = MutatorConfig._from_native(mutators)

        object.__setattr__(self, "game_mode", mode)
        object.__setattr__(self, "mutators", mutators_value)
        object.__setattr__(
            self,
            "mem_weight_mode",
            ArenaMemWeightMode._from_native(
                _ARENA_DEFAULTS["mem_weight_mode"]
                if mem_weight_mode is None
                else mem_weight_mode
            ),
        )
        object.__setattr__(
            self,
            "min_pos",
            Vec3._from_native(
                _ARENA_DEFAULTS["min_pos"] if min_pos is None else min_pos
            ),
        )
        object.__setattr__(
            self,
            "max_pos",
            Vec3._from_native(
                _ARENA_DEFAULTS["max_pos"] if max_pos is None else max_pos
            ),
        )
        object.__setattr__(
            self,
            "max_aabb_len",
            float(
                _ARENA_DEFAULTS["max_aabb_len"]
                if max_aabb_len is None
                else max_aabb_len
            ),
        )
        object.__setattr__(
            self,
            "no_ball_rot",
            bool(
                _ARENA_DEFAULTS["no_ball_rot"] if no_ball_rot is None else no_ball_rot
            ),
        )
        object.__setattr__(
            self,
            "ball_rotation",
            BallRotationMode._from_native(
                _ARENA_DEFAULTS["ball_rotation"]
                if ball_rotation is None
                else ball_rotation
            ),
        )
        object.__setattr__(
            self,
            "custom_boost_pads",
            None
            if custom_boost_pads is None
            else tuple(BoostPadConfig._from_native(pad) for pad in custom_boost_pads),
        )
        object.__setattr__(
            self,
            "rng_seed",
            _ARENA_DEFAULTS["rng_seed"] if rng_seed is None else int(rng_seed),
        )

    @classmethod
    def new(cls, game_mode: GameMode | str) -> ArenaConfig:
        """Return the stock arena config for a game mode."""
        game_mode = GameMode._from_native(game_mode)
        return cls._from_native(
            _native._value_mode_defaults(game_mode.value)["arena_config"]
        )

    def with_mutators(self, mutators: MutatorConfig) -> ArenaConfig:
        return self.replace(mutators=mutators)

    def with_mem_weight_mode(self, mode: ArenaMemWeightMode) -> ArenaConfig:
        return self.replace(mem_weight_mode=mode)

    def with_min_pos(self, position: Any) -> ArenaConfig:
        return self.replace(min_pos=position)

    def with_max_pos(self, position: Any) -> ArenaConfig:
        return self.replace(max_pos=position)

    def with_max_aabb_len(self, length: float) -> ArenaConfig:
        return self.replace(max_aabb_len=length)

    def with_no_ball_rot(self, enabled: bool) -> ArenaConfig:
        return self.replace(no_ball_rot=enabled)

    def with_ball_rotation(self, mode: BallRotationMode) -> ArenaConfig:
        return self.replace(ball_rotation=mode)

    def with_custom_boost_pads(self, pads: Sequence[Any]) -> ArenaConfig:
        return self.replace(custom_boost_pads=tuple(pads))

    def with_rng_seed(self, seed: int) -> ArenaConfig:
        return self.replace(rng_seed=seed)

    def _to_native(self) -> dict[str, Any]:
        return _simple_to_native(self)

    @classmethod
    def _from_native(cls, data: Any) -> ArenaConfig:
        if isinstance(data, cls):
            return data
        data = _as_mapping(data, cls.__name__)
        return cls(
            game_mode=_field(data, "game_mode"),
            mutators=_field(data, "mutators"),
            mem_weight_mode=_field(data, "mem_weight_mode"),
            min_pos=_field(data, "min_pos"),
            max_pos=_field(data, "max_pos"),
            max_aabb_len=_field(data, "max_aabb_len"),
            no_ball_rot=_field(data, "no_ball_rot"),
            ball_rotation=_field(data, "ball_rotation"),
            custom_boost_pads=_field(data, "custom_boost_pads", default=None),
            rng_seed=_field(data, "rng_seed", default=None),
        )


ArenaConfig.DEFAULT = ArenaConfig._from_native(_ARENA_DEFAULTS)


@dataclass(frozen=True, slots=True)
class ArenaState(_NativeValue):
    """Arena snapshot for replay and inspection.

    ``cars`` and ``boost_pads`` hold ``(info, state)`` pairs in arena order.
    ``tile_states`` is present only in Dropshot.
    """

    game_mode: GameMode = GameMode.SOCCAR
    tick_count: int = 0
    cars: tuple[tuple[CarInfo, CarState], ...] = ()
    ball: BallState = field(default_factory=BallState)
    boost_pads: tuple[tuple[BoostPadConfig, BoostPadState], ...] = ()
    tile_states: TileStates | None = None

    def __post_init__(self) -> None:
        object.__setattr__(self, "game_mode", GameMode._from_native(self.game_mode))
        object.__setattr__(
            self,
            "cars",
            tuple(
                (CarInfo._from_native(info), CarState._from_native(state))
                for info, state in self.cars
            ),
        )
        object.__setattr__(self, "ball", BallState._from_native(self.ball))
        object.__setattr__(
            self,
            "boost_pads",
            tuple(
                (BoostPadConfig._from_native(config), BoostPadState._from_native(state))
                for config, state in self.boost_pads
            ),
        )
        if self.tile_states is not None:
            object.__setattr__(
                self,
                "tile_states",
                TileStates._from_native(self.tile_states),
            )

    @property
    def num_cars(self) -> int:
        """Number of cars in the snapshot."""
        return len(self.cars)

    @property
    def num_boost_pads(self) -> int:
        """Number of boost pads in the snapshot."""
        return len(self.boost_pads)

    @classmethod
    def empty(cls, game_mode: GameMode | str = GameMode.SOCCAR) -> ArenaState:
        """Return an empty snapshot for a game mode."""
        return cls(game_mode=GameMode._from_native(game_mode))

    def _to_native(self) -> dict[str, Any]:
        return _simple_to_native(self)

    @classmethod
    def _from_native(cls, data: Any) -> ArenaState:
        if isinstance(data, cls):
            return data
        data = _as_mapping(data, cls.__name__)
        return cls(
            game_mode=_field(data, "game_mode", default=GameMode.SOCCAR),
            tick_count=int(_field(data, "tick_count", default=0)),
            cars=_field(data, "cars", default=()),
            ball=_field(data, "ball", default=BallState.DEFAULT),
            boost_pads=_field(data, "boost_pads", default=()),
            tile_states=_field(data, "tile_states", default=None),
        )


@dataclass(frozen=True, slots=True, init=False)
class RaycastQuery(_NativeValue):
    """One segment query for the Arena raycast.

    ``start`` is the ray start and ``end`` is the ray end. Both use uu.
    """

    start: Vec3
    end: Vec3
    include_dynamics: bool

    DEFAULT: ClassVar[RaycastQuery]

    def __init__(
        self,
        start: Any = None,
        end: Any = None,
        include_dynamics: bool = False,
        *,
        from_: Any = None,
        to: Any = None,
        from_position: Any = None,
        to_position: Any = None,
    ) -> None:
        if start is None:
            start = from_ if from_ is not None else from_position
        if end is None:
            end = to if to is not None else to_position
        if start is None or end is None:
            raise TypeError("RaycastQuery requires start/end or from_/to")
        object.__setattr__(self, "start", Vec3._from_native(start))
        object.__setattr__(self, "end", Vec3._from_native(end))
        object.__setattr__(self, "include_dynamics", bool(include_dynamics))

    @property
    def from_(self) -> Vec3:
        """Alias for :attr:`start`."""
        return self.start

    @property
    def to(self) -> Vec3:
        """Alias for :attr:`end`."""
        return self.end

    @property
    def from_position(self) -> Vec3:
        """Alias for :attr:`start`."""
        return self.start

    @property
    def to_position(self) -> Vec3:
        """Alias for :attr:`end`."""
        return self.end

    def _to_native(self) -> dict[str, Any]:
        return {
            "from": self.start,
            "to": self.end,
            "include_dynamics": self.include_dynamics,
        }

    @classmethod
    def _from_native(cls, data: Any) -> RaycastQuery:
        if isinstance(data, cls):
            return data
        data = _as_mapping(data, cls.__name__)
        return cls(
            start=_field(data, "start", "from", "from_"),
            end=_field(data, "end", "to"),
            include_dynamics=bool(_field(data, "include_dynamics", default=False)),
        )


RaycastQuery.DEFAULT = RaycastQuery._from_native(_DEFAULTS["raycast_query"])


@dataclass(frozen=True, slots=True)
class RaycastHitInfo(_NativeValue):
    """Closest hit along a :class:`RaycastQuery` segment."""

    hit_point: Vec3 = field(default_factory=Vec3)
    hit_normal: Vec3 = field(default_factory=lambda: Vec3.Z)
    hit_fraction: float = 0.0
    user_info: UserInfoType = UserInfoType.NONE

    DEFAULT: ClassVar[RaycastHitInfo]

    def __post_init__(self) -> None:
        object.__setattr__(self, "hit_point", Vec3._from_native(self.hit_point))
        object.__setattr__(self, "hit_normal", Vec3._from_native(self.hit_normal))
        object.__setattr__(self, "user_info", UserInfoType._from_native(self.user_info))

    @property
    def point(self) -> Vec3:
        """Alias for :attr:`hit_point`."""
        return self.hit_point

    @property
    def normal(self) -> Vec3:
        """Alias for :attr:`hit_normal`."""
        return self.hit_normal

    @property
    def fraction(self) -> float:
        """Alias for :attr:`hit_fraction`."""
        return self.hit_fraction

    @property
    def kind(self) -> UserInfoType:
        """Alias for :attr:`user_info`."""
        return self.user_info

    def _to_native(self) -> dict[str, Any]:
        return _simple_to_native(self)

    @classmethod
    def _from_native(cls, data: Any) -> RaycastHitInfo:
        return _from_native_same_fields(cls, data)


RaycastHitInfo.DEFAULT = RaycastHitInfo._from_native(_DEFAULTS["raycast_hit_info"])


@dataclass(frozen=True, slots=True)
class ArenaEvent(_NativeValue):
    """Base class for one simulation event.

    ``tick`` is the arena tick that produced the event.
    """

    tick: int = 0
    _VARIANT: ClassVar[str] = ""

    def _payload(self) -> dict[str, Any]:
        return {}

    def _to_native(self) -> dict[str, Any]:
        return {self._VARIANT: self._payload()}

    @classmethod
    def _from_native(cls, data: Any) -> ArenaEvent:
        raise NotImplementedError


@dataclass(frozen=True, slots=True)
class BallHitWorld(ArenaEvent):
    """The ball touched static arena geometry."""

    contact_point: Vec3 = field(default_factory=Vec3)
    contact_normal: Vec3 = field(default_factory=lambda: Vec3.Z)
    _VARIANT: ClassVar[str] = "BallHitWorld"

    def __post_init__(self) -> None:
        object.__setattr__(self, "contact_point", Vec3._from_native(self.contact_point))
        object.__setattr__(
            self, "contact_normal", Vec3._from_native(self.contact_normal)
        )

    def _payload(self) -> dict[str, Any]:
        return {
            "contact_point": self.contact_point,
            "contact_normal": self.contact_normal,
        }

    @classmethod
    def _from_native(cls, data: Any) -> BallHitWorld:
        data = _as_mapping(data, cls.__name__)
        return cls(
            tick=int(_field(data, "tick", default=0)),
            contact_point=_field(data, "contact_point"),
            contact_normal=_field(data, "contact_normal"),
        )


@dataclass(frozen=True, slots=True)
class CarHitBall(ArenaEvent):
    """A car touched the ball."""

    car_index: int = 0
    contact_point: Vec3 = field(default_factory=Vec3)
    extra_hit_velocity: Vec3 = field(default_factory=Vec3)
    _VARIANT: ClassVar[str] = "CarHitBall"

    def __post_init__(self) -> None:
        object.__setattr__(self, "car_index", int(self.car_index))
        object.__setattr__(self, "contact_point", Vec3._from_native(self.contact_point))
        object.__setattr__(
            self,
            "extra_hit_velocity",
            Vec3._from_native(self.extra_hit_velocity),
        )

    @property
    def car_idx(self) -> int:
        """Alias for :attr:`car_index`."""
        return self.car_index

    @property
    def extra_hit_vel(self) -> Vec3:
        """Alias for :attr:`extra_hit_velocity`."""
        return self.extra_hit_velocity

    def _payload(self) -> dict[str, Any]:
        return {
            "car_idx": self.car_index,
            "contact_point": self.contact_point,
            "extra_hit_vel": self.extra_hit_velocity,
        }

    @classmethod
    def _from_native(cls, data: Any) -> CarHitBall:
        data = _as_mapping(data, cls.__name__)
        return cls(
            tick=int(_field(data, "tick", default=0)),
            car_index=int(_field(data, "car_index", "car_idx")),
            contact_point=_field(data, "contact_point"),
            extra_hit_velocity=_field(
                data,
                "extra_hit_velocity",
                "extra_hit_vel",
                default=Vec3.ZERO,
            ),
        )


@dataclass(frozen=True, slots=True)
class CarHitCar(ArenaEvent):
    """Two cars collided."""

    bumper_car_index: int = 0
    victim_car_index: int = 0
    contact_point: Vec3 = field(default_factory=Vec3)
    is_demo: bool = False
    _VARIANT: ClassVar[str] = "CarHitCar"

    def __post_init__(self) -> None:
        object.__setattr__(self, "bumper_car_index", int(self.bumper_car_index))
        object.__setattr__(self, "victim_car_index", int(self.victim_car_index))
        object.__setattr__(self, "contact_point", Vec3._from_native(self.contact_point))

    @property
    def bumper_car_idx(self) -> int:
        """Alias for :attr:`bumper_car_index`."""
        return self.bumper_car_index

    @property
    def victim_car_idx(self) -> int:
        """Alias for :attr:`victim_car_index`."""
        return self.victim_car_index

    def _payload(self) -> dict[str, Any]:
        return {
            "bumper_car_idx": self.bumper_car_index,
            "victim_car_idx": self.victim_car_index,
            "contact_point": self.contact_point,
            "is_demo": self.is_demo,
        }

    @classmethod
    def _from_native(cls, data: Any) -> CarHitCar:
        data = _as_mapping(data, cls.__name__)
        return cls(
            tick=int(_field(data, "tick", default=0)),
            bumper_car_index=int(_field(data, "bumper_car_index", "bumper_car_idx")),
            victim_car_index=int(_field(data, "victim_car_index", "victim_car_idx")),
            contact_point=_field(data, "contact_point"),
            is_demo=bool(_field(data, "is_demo", default=False)),
        )


@dataclass(frozen=True, slots=True)
class CarHitWorld(ArenaEvent):
    """A car touched static arena geometry."""

    car_index: int = 0
    contact_point: Vec3 = field(default_factory=Vec3)
    contact_normal: Vec3 = field(default_factory=lambda: Vec3.Z)
    _VARIANT: ClassVar[str] = "CarHitWorld"

    def __post_init__(self) -> None:
        object.__setattr__(self, "car_index", int(self.car_index))
        object.__setattr__(self, "contact_point", Vec3._from_native(self.contact_point))
        object.__setattr__(
            self, "contact_normal", Vec3._from_native(self.contact_normal)
        )

    @property
    def car_idx(self) -> int:
        """Alias for :attr:`car_index`."""
        return self.car_index

    def _payload(self) -> dict[str, Any]:
        return {
            "car_idx": self.car_index,
            "contact_point": self.contact_point,
            "contact_normal": self.contact_normal,
        }

    @classmethod
    def _from_native(cls, data: Any) -> CarHitWorld:
        data = _as_mapping(data, cls.__name__)
        return cls(
            tick=int(_field(data, "tick", default=0)),
            car_index=int(_field(data, "car_index", "car_idx")),
            contact_point=_field(data, "contact_point"),
            contact_normal=_field(data, "contact_normal"),
        )


@dataclass(frozen=True, slots=True)
class CarPickupBoost(ArenaEvent):
    """A car collected a boost pad."""

    car_index: int = 0
    boost_pad_index: int = 0
    _VARIANT: ClassVar[str] = "CarPickupBoost"

    def __post_init__(self) -> None:
        object.__setattr__(self, "car_index", int(self.car_index))
        object.__setattr__(self, "boost_pad_index", int(self.boost_pad_index))

    @property
    def car_idx(self) -> int:
        """Alias for :attr:`car_index`."""
        return self.car_index

    @property
    def boost_pad_idx(self) -> int:
        """Alias for :attr:`boost_pad_index`."""
        return self.boost_pad_index

    def _payload(self) -> dict[str, Any]:
        return {
            "car_idx": self.car_index,
            "boost_pad_idx": self.boost_pad_index,
        }

    @classmethod
    def _from_native(cls, data: Any) -> CarPickupBoost:
        data = _as_mapping(data, cls.__name__)
        return cls(
            tick=int(_field(data, "tick", default=0)),
            car_index=int(_field(data, "car_index", "car_idx")),
            boost_pad_index=int(_field(data, "boost_pad_index", "boost_pad_idx")),
        )


@dataclass(frozen=True, slots=True)
class CarLanded(ArenaEvent):
    """A car changed from airborne to grounded."""

    car_index: int = 0
    wheels: tuple[RaycastHitInfo | None, ...] = ()
    _VARIANT: ClassVar[str] = "CarLanded"

    def __post_init__(self) -> None:
        object.__setattr__(self, "car_index", int(self.car_index))
        object.__setattr__(
            self,
            "wheels",
            tuple(
                None if wheel is None else RaycastHitInfo._from_native(wheel)
                for wheel in self.wheels
            ),
        )

    @property
    def car_idx(self) -> int:
        """Alias for :attr:`car_index`."""
        return self.car_index

    def _payload(self) -> dict[str, Any]:
        return {"car_idx": self.car_index, "wheels": self.wheels}

    @classmethod
    def _from_native(cls, data: Any) -> CarLanded:
        data = _as_mapping(data, cls.__name__)
        return cls(
            tick=int(_field(data, "tick", default=0)),
            car_index=int(_field(data, "car_index", "car_idx")),
            wheels=tuple(_field(data, "wheels", default=())),
        )


_EVENT_TYPES: dict[str, type[ArenaEvent]] = {
    "BallHitWorld": BallHitWorld,
    "CarHitBall": CarHitBall,
    "CarHitCar": CarHitCar,
    "CarHitWorld": CarHitWorld,
    "CarPickupBoost": CarPickupBoost,
    "CarLanded": CarLanded,
}


def _split_event(data: Any) -> tuple[str, Mapping[str, Any]]:
    if isinstance(data, Mapping):
        for key in ("type", "kind", "event", "event_type"):
            if key in data:
                payload = {
                    name: value
                    for name, value in data.items()
                    if name not in ("type", "kind", "event", "event_type")
                }
                return str(data[key]), payload
        matches = [name for name in data if name in _EVENT_TYPES]
        if len(matches) == 1:
            variant = matches[0]
            payload = data[variant]
            if not isinstance(payload, Mapping):
                raise TypeError(
                    f"event payload must be a mapping, not {type(payload).__name__}"
                )
            return variant, payload
        raise ValueError("event mapping must contain one event name or a type key")
    if (
        isinstance(data, Sequence)
        and not isinstance(data, (str, bytes, bytearray))
        and len(data) == 2
        and isinstance(data[0], str)
    ):
        payload = data[1]
        if not isinstance(payload, Mapping):
            raise TypeError(
                f"event payload must be a mapping, not {type(payload).__name__}"
            )
        return data[0], payload
    raise TypeError(f"cannot read an event from {type(data).__name__}")


def event_from_native(tick: int, data: Any) -> ArenaEvent:
    """Build one typed event from native event data.

    ``data`` can be an externally tagged serde mapping such as
    ``{"CarHitBall": {...}}``, a mapping with a ``type`` or ``kind`` key, a
    ``(name, payload)`` pair, or an existing event object. The ``tick``
    argument sets the event tick.
    """
    tick = int(tick)
    if isinstance(data, ArenaEvent):
        if data.tick == tick:
            return data
        return dataclasses.replace(data, tick=tick)
    variant, payload = _split_event(data)
    event_type = _EVENT_TYPES.get(variant)
    if event_type is None:
        raise ValueError(f"unknown event type: {variant}")
    values = dict(payload)
    values["tick"] = tick
    return event_type._from_native(values)


def _to_native_value(value: Any) -> Any:
    if isinstance(value, _RustEnum):
        return value.value
    if isinstance(value, _NativeValue):
        return _to_native_value(value._to_native())
    if value is None or isinstance(
        value,
        (bool, int, float, str, bytes, bytearray, memoryview),
    ):
        return value
    if isinstance(value, Mapping):
        return {key: _to_native_value(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_to_native_value(item) for item in value]
    raise TypeError(f"cannot convert {type(value).__name__} to a native value")


def to_native(value: Any) -> Any:
    """Convert a typed value object to the native serde shape.

    Mappings and sequences are converted recursively. ``bytes``, ``bytearray``,
    and ``memoryview`` objects pass through unchanged. An unknown plain class
    raises ``TypeError``.
    """
    return _to_native_value(value)


__all__ = [
    "ActivationState",
    "ArenaConfig",
    "ArenaEvent",
    "ArenaMemWeightMode",
    "ArenaState",
    "BallHitWorld",
    "BallRotationMode",
    "BallState",
    "BoostPadConfig",
    "BoostPadState",
    "CarBodyConfig",
    "CarBodyPreset",
    "CarControls",
    "CarCore",
    "CarHitBall",
    "CarHitCar",
    "CarHitWorld",
    "CarInfo",
    "CarLanded",
    "CarPickupBoost",
    "CarState",
    "CarTuning",
    "DemoMode",
    "DropshotInfo",
    "GameMode",
    "HeatseekerInfo",
    "Mat3",
    "MutatorConfig",
    "PhysState",
    "RaycastHitInfo",
    "RaycastQuery",
    "Team",
    "TileDamageState",
    "TileStates",
    "UserInfoType",
    "Vec3",
    "WheelPairConfig",
    "event_from_native",
    "to_native",
]
