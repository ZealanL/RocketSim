"""Advanced low-level physics access for RocketSim.

This module wraps ``rocketsim::physics``. Most programs use the high-level
:class:`rocketsim.Arena` methods. Use this module to inspect physics bodies,
read or replace retained contact manifolds, and diagnose collision behavior.

Units
-----

All values in this module use native Bullet units. One native unit is 50
Unreal units (uu). See :data:`BT_TO_UU`. Positions, bounds, contact distances,
and thresholds use native units. Angles use radians. Local points use the
body frame. World points and normals use the world frame.

Multiply a native distance by :data:`BT_TO_UU` to compare it with a car or
ball position from :mod:`rocketsim._types`.

Body handles
------------

A :class:`BodyId` is not a car index. Use :func:`car_body_id` to map a car
index to a body handle. The class does not support ``int()`` or ``__index__``,
so Python cannot use a body handle as a car index by accident.

A body handle is valid only for the arena and body layout that made it.
Adding or removing cars changes the body layout. Removing a car shifts the
index of each later body. Read the handles again after a roster change. An
out-of-range handle raises :class:`IndexError`. An old in-range handle can
name a different body, and this module cannot detect it. Do not use a handle
with another arena.

Retained contacts
-----------------

:func:`contact_manifolds` reads the stored contact cache. Collision dispatch
can refresh or discard the points. :func:`set_contact_manifolds` changes only
the cache. It does not add a broadphase pair or activate a body. Call it
between simulation steps. A supplied body pair replaces or adds one manifold.
A pair that is not supplied keeps its points. To clear a pair, supply a
manifold with no points.

The setter checks all input before it writes. On a validation error, the
arena contact state does not change. Validation cannot detect a stale
in-range handle that now names another body.

Low-level body values
---------------------

:func:`set_body_state` changes only the inverse inertia tensor, the
interpolation basis, and the sleeping thresholds. It does not change the body
pose, velocity, activation state, deactivation timer, or high-level state.
Normal state setters recompute the inverse inertia tensor and the
interpolation basis from the pose.

Errors
------

An unknown body ID raises :class:`IndexError`. Invalid geometry raises
:class:`ValueError`. The message uses the native physics error text.
"""

from __future__ import annotations

from collections.abc import Iterable, Sequence
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any, Final

from . import _native, _types
from ._types import Mat3, UserInfoType, Vec3

if TYPE_CHECKING:
    from ._arena import Arena

__all__ = [
    "BT_TO_UU",
    "LIMITS",
    "MAX_CONTACT_POINTS",
    "UU_TO_BT",
    "ArenaPhysics",
    "BodyId",
    "BodyInfo",
    "BodyState",
    "ContactManifold",
    "ContactPoint",
    "PhysicsLimits",
    "ball_body_id",
    "body_ids",
    "body_info",
    "body_state",
    "car_body_id",
    "contact_manifolds",
    "set_body_state",
    "set_contact_manifolds",
    "validate_body_state",
    "validate_contact_manifolds",
]


@dataclass(frozen=True, slots=True)
class PhysicsLimits:
    """Native limits and unit conversions for the low-level API."""

    max_contact_points: int
    bt_to_uu: float
    uu_to_bt: float
    tick_rate: float
    tick_time: float


LIMITS: Final[PhysicsLimits] = PhysicsLimits(**_native.physics_info())
"""Native limits for this build."""

MAX_CONTACT_POINTS: Final[int] = LIMITS.max_contact_points
"""Maximum number of retained points in one contact manifold."""

BT_TO_UU: Final[float] = LIMITS.bt_to_uu
"""Native physics units per Unreal unit (50)."""

UU_TO_BT: Final[float] = LIMITS.uu_to_bt
"""Unreal units per native physics unit (0.02)."""

BodyId = _native.BodyId
"""Handle for one physics body in one arena. This is not a car index."""


@dataclass(frozen=True, slots=True)
class BodyInfo:
    """Read-only description of one physics body.

    All values use native Bullet units. The rotation basis stores its columns
    in ``x_axis``, ``y_axis``, and ``z_axis`` order.
    """

    kind: UserInfoType
    world_position: Vec3
    world_basis: Mat3
    aabb_min: Vec3
    aabb_max: Vec3
    contact_breaking_threshold: float
    contact_processing_threshold: float
    collision_order: int
    _raw: Any = field(default=None, init=False, repr=False, compare=False)

    def __post_init__(self) -> None:
        object.__setattr__(self, "kind", UserInfoType._from_native(self.kind))
        object.__setattr__(
            self, "world_position", Vec3._from_native(self.world_position)
        )
        object.__setattr__(self, "world_basis", Mat3._from_native(self.world_basis))
        object.__setattr__(self, "aabb_min", Vec3._from_native(self.aabb_min))
        object.__setattr__(self, "aabb_max", Vec3._from_native(self.aabb_max))
        object.__setattr__(
            self, "contact_breaking_threshold", float(self.contact_breaking_threshold)
        )
        object.__setattr__(
            self,
            "contact_processing_threshold",
            float(self.contact_processing_threshold),
        )
        object.__setattr__(self, "collision_order", int(self.collision_order))

    @classmethod
    def _from_native(cls, raw: Any) -> BodyInfo:
        info = cls(
            kind=UserInfoType._from_native(raw.kind),
            world_position=Vec3._from_native(raw.world_position),
            world_basis=Mat3._from_native(raw.world_basis),
            aabb_min=Vec3._from_native(raw.aabb_min),
            aabb_max=Vec3._from_native(raw.aabb_max),
            contact_breaking_threshold=float(raw.contact_breaking_threshold),
            contact_processing_threshold=float(raw.contact_processing_threshold),
            collision_order=int(raw.collision_order),
        )
        object.__setattr__(info, "_raw", raw)
        return info

    def world_point(self, local_point: Vec3) -> Vec3:
        """Convert a body-frame point to the world frame.

        The result uses native units. This method needs an instance from
        :func:`body_info`.
        """
        raw = self._raw
        if raw is None:
            raise TypeError("BodyInfo.world_point() needs an instance from body_info()")
        return Vec3._from_native(raw.world_point(_types.to_native(local_point)))


@dataclass(frozen=True, slots=True)
class BodyState:
    """Low-level body values.

    Normal state setters compute these values from the body pose. Set them
    directly only when a caller must keep values that differ from the computed
    values. The inverse inertia tensor maps world torque to angular
    acceleration. Use :meth:`rocketsim._types.Mat3.from_rows` when your input
    values are row-major. The interpolation basis is a rotation basis and has
    no unit.
    """

    inv_inertia_tensor_world: Mat3
    interp_world_basis: Mat3
    linear_sleeping_threshold: float
    angular_sleeping_threshold: float

    def __post_init__(self) -> None:
        object.__setattr__(
            self,
            "inv_inertia_tensor_world",
            Mat3._from_native(self.inv_inertia_tensor_world),
        )
        object.__setattr__(
            self,
            "interp_world_basis",
            Mat3._from_native(self.interp_world_basis),
        )

    @classmethod
    def _from_native(cls, raw: Any) -> BodyState:
        return cls(
            inv_inertia_tensor_world=Mat3._from_native(raw.inv_inertia_tensor_world),
            interp_world_basis=Mat3._from_native(raw.interp_world_basis),
            linear_sleeping_threshold=float(raw.linear_sleeping_threshold),
            angular_sleeping_threshold=float(raw.angular_sleeping_threshold),
        )

    def _to_native(self) -> Any:
        return _native._BodyState(
            _types.to_native(self.inv_inertia_tensor_world),
            _types.to_native(self.interp_world_basis),
            float(self.linear_sleeping_threshold),
            float(self.angular_sleeping_threshold),
        )


@dataclass(frozen=True, slots=True)
class ContactPoint:
    """One retained contact point.

    All values use native Bullet units. A positive distance is a separating
    contact. The normal is a unit vector on body 1.
    """

    local_point_a: Vec3
    local_point_b: Vec3
    pos_world_on_a: Vec3
    pos_world_on_b: Vec3
    normal_world_on_b: Vec3
    distance: float
    combined_friction: float
    combined_restitution: float
    applied_impulse: float
    is_special: bool

    def __post_init__(self) -> None:
        for name in (
            "local_point_a",
            "local_point_b",
            "pos_world_on_a",
            "pos_world_on_b",
            "normal_world_on_b",
        ):
            object.__setattr__(self, name, Vec3._from_native(getattr(self, name)))
        object.__setattr__(self, "distance", float(self.distance))
        object.__setattr__(self, "combined_friction", float(self.combined_friction))
        object.__setattr__(
            self, "combined_restitution", float(self.combined_restitution)
        )
        object.__setattr__(self, "applied_impulse", float(self.applied_impulse))
        object.__setattr__(self, "is_special", bool(self.is_special))

    @classmethod
    def _from_native(cls, raw: Any) -> ContactPoint:
        return cls(
            local_point_a=Vec3._from_native(raw.local_point_a),
            local_point_b=Vec3._from_native(raw.local_point_b),
            pos_world_on_a=Vec3._from_native(raw.pos_world_on_a),
            pos_world_on_b=Vec3._from_native(raw.pos_world_on_b),
            normal_world_on_b=Vec3._from_native(raw.normal_world_on_b),
            distance=float(raw.distance),
            combined_friction=float(raw.combined_friction),
            combined_restitution=float(raw.combined_restitution),
            applied_impulse=float(raw.applied_impulse),
            is_special=bool(raw.is_special),
        )

    def _to_native(self) -> Any:
        return _native._ContactPoint(
            _types.to_native(self.local_point_a),
            _types.to_native(self.local_point_b),
            _types.to_native(self.pos_world_on_a),
            _types.to_native(self.pos_world_on_b),
            _types.to_native(self.normal_world_on_b),
            float(self.distance),
            float(self.combined_friction),
            float(self.combined_restitution),
            float(self.applied_impulse),
            bool(self.is_special),
        )


@dataclass(frozen=True, slots=True)
class ContactManifold:
    """One retained contact manifold for an unordered body pair.

    The contact normal points from ``body1`` to ``body0``. ``points`` is a
    tuple. The point limit is :data:`MAX_CONTACT_POINTS`.
    """

    body0: BodyId
    body1: BodyId
    contact_breaking_threshold: float
    contact_processing_threshold: float
    points: tuple[ContactPoint, ...]

    def __post_init__(self) -> None:
        if not isinstance(self.body0, BodyId) or not isinstance(self.body1, BodyId):
            raise TypeError("ContactManifold body fields must be BodyId values")
        points = tuple(self.points)
        for point in points:
            if not isinstance(point, ContactPoint):
                raise TypeError(
                    "ContactManifold.points must contain ContactPoint values"
                )
        object.__setattr__(self, "points", points)
        object.__setattr__(
            self, "contact_breaking_threshold", float(self.contact_breaking_threshold)
        )
        object.__setattr__(
            self,
            "contact_processing_threshold",
            float(self.contact_processing_threshold),
        )

    @classmethod
    def _from_native(cls, raw: Any) -> ContactManifold:
        return cls(
            body0=raw.body0,
            body1=raw.body1,
            contact_breaking_threshold=float(raw.contact_breaking_threshold),
            contact_processing_threshold=float(raw.contact_processing_threshold),
            points=tuple(ContactPoint._from_native(point) for point in raw.points),
        )

    def _to_native(self) -> Any:
        return _native._ContactManifold(
            self.body0,
            self.body1,
            float(self.contact_breaking_threshold),
            float(self.contact_processing_threshold),
            [point._to_native() for point in self.points],
        )


def _inner(arena: Any) -> Any:
    """Return the native arena object from a Python Arena or native object."""
    inner = getattr(arena, "_inner", None)
    return arena if inner is None else inner


def body_ids(arena: Arena) -> tuple[BodyId, ...]:
    """Return all physics body handles in arena body order.

    The result includes static arena geometry, Dropshot tiles, the ball, and
    each car. Read the handles again after a roster change.
    """
    return tuple(_native.physics_body_ids(_inner(arena)))


def ball_body_id(arena: Arena) -> BodyId:
    """Return the body handle of the ball."""
    return _native.physics_ball_body_id(_inner(arena))


def car_body_id(arena: Arena, car_index: int) -> BodyId | None:
    """Return the body handle of one car, or ``None`` for an invalid index."""
    return _native.physics_car_body_id(_inner(arena), car_index)


def body_info(arena: Arena, body: BodyId) -> BodyInfo:
    """Read the stored description of one body.

    Raises :class:`IndexError` when the body index is outside the current body
    array.
    """
    return BodyInfo._from_native(_native.physics_body_info(_inner(arena), body))


def body_state(arena: Arena, body: BodyId) -> BodyState:
    """Read the low-level body values.

    Raises :class:`IndexError` when the body index is outside the current body
    array.
    """
    return BodyState._from_native(_native.physics_body_state(_inner(arena), body))


def set_body_state(arena: Arena, body: BodyId, state: BodyState) -> None:
    """Write the low-level body values.

    This call changes only the values in ``state``. It does not change the
    body pose, velocity, activation state, or high-level state. Raises
    :class:`IndexError` for an unknown body and :class:`ValueError` for an
    invalid value. On error, the body does not change.
    """
    _native.physics_set_body_state(_inner(arena), body, state._to_native())


def validate_body_state(state: BodyState) -> None:
    """Validate low-level body values.

    The check uses the same rules and messages as :func:`set_body_state` and
    does not change an arena.
    """
    _native.physics_validate_body_state(state._to_native())


def contact_manifolds(arena: Arena) -> tuple[ContactManifold, ...]:
    """Return every retained contact manifold in stored order.

    The result includes manifolds with no points and manifolds that touch a
    static body. The read does not change the simulation.
    """
    return tuple(
        ContactManifold._from_native(raw)
        for raw in _native.physics_contact_manifolds(_inner(arena))
    )


def set_contact_manifolds(
    arena: Arena,
    manifolds: Iterable[ContactManifold],
) -> None:
    """Replace or add retained contact manifolds.

    A supplied body pair replaces a stored manifold or adds a new one. A pair
    that is not supplied keeps its points. To clear a pair, supply a manifold
    with no points.

    The call changes only the retained contact cache. It does not add a
    broadphase pair or activate a body. Call it between simulation steps.
    Raises :class:`IndexError` for an unknown body and :class:`ValueError` for
    invalid geometry. On error, the arena contact state does not change.
    """
    native = [manifold._to_native() for manifold in manifolds]
    _native.physics_set_contact_manifolds(_inner(arena), native)


def validate_contact_manifolds(
    arena: Arena,
    manifolds: Sequence[ContactManifold],
) -> None:
    """Validate retained contact manifolds for an arena.

    The check uses the same rules and messages as :func:`set_contact_manifolds`
    and does not change the arena.
    """
    native = [manifold._to_native() for manifold in manifolds]
    _native.physics_validate_contact_manifolds(_inner(arena), native)


class ArenaPhysics:
    """Low-level physics view of one :class:`rocketsim.Arena`.

    The view does not own the arena and does not copy its state. Each method
    uses the current arena body layout. Read the body handles again after a
    roster change.
    """

    __slots__ = ("_arena",)

    def __init__(self, arena: Arena) -> None:
        self._arena = arena

    def body_ids(self) -> tuple[BodyId, ...]:
        """Return all physics body handles."""
        return body_ids(self._arena)

    def ball_body_id(self) -> BodyId:
        """Return the ball body handle."""
        return ball_body_id(self._arena)

    def car_body_id(self, car_index: int) -> BodyId | None:
        """Return the body handle of one car."""
        return car_body_id(self._arena, car_index)

    def body_info(self, body: BodyId) -> BodyInfo:
        """Read the stored description of one body."""
        return body_info(self._arena, body)

    def body_state(self, body: BodyId) -> BodyState:
        """Read the low-level body values."""
        return body_state(self._arena, body)

    def set_body_state(self, body: BodyId, state: BodyState) -> None:
        """Write the low-level body values."""
        set_body_state(self._arena, body, state)

    def validate_body_state(self, state: BodyState) -> None:
        """Validate low-level body values."""
        validate_body_state(state)

    def contact_manifolds(self) -> tuple[ContactManifold, ...]:
        """Return every retained contact manifold."""
        return contact_manifolds(self._arena)

    def set_contact_manifolds(self, manifolds: Iterable[ContactManifold]) -> None:
        """Replace or add retained contact manifolds."""
        set_contact_manifolds(self._arena, manifolds)

    def validate_contact_manifolds(self, manifolds: Sequence[ContactManifold]) -> None:
        """Validate retained contact manifolds."""
        validate_contact_manifolds(self._arena, manifolds)

    def __repr__(self) -> str:
        return f"ArenaPhysics({self._arena!r})"
