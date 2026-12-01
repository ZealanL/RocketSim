"""Typed Python facade for the RocketSim arena.

Use :class:`Arena` for simulation work. The class owns one private
``_native._Arena`` value and returns typed values from ``rocketsim._types``.
Use :func:`init` or :func:`init_from_memory` before you create an arena for a
mode other than ``GameMode.THE_VOID``.
"""

from __future__ import annotations

import os
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any, TypeAlias

from . import _native
from ._types import (
    ArenaConfig,
    ArenaState,
    BallHitWorld,
    BallState,
    BoostPadConfig,
    BoostPadState,
    CarBodyConfig,
    CarControls,
    CarCore,
    CarHitBall,
    CarHitCar,
    CarHitWorld,
    CarInfo,
    CarLanded,
    CarPickupBoost,
    CarState,
    GameMode,
    MutatorConfig,
    PhysState,
    RaycastHitInfo,
    RaycastQuery,
    Team,
    TileStates,
    Vec3,
    event_from_native,
)

Event: TypeAlias = (
    BallHitWorld | CarHitBall | CarHitCar | CarHitWorld | CarPickupBoost | CarLanded
)
"""Union of the typed ``ArenaEvent`` subclasses."""


@dataclass(frozen=True, slots=True)
class MeshFileInfo:
    """Inspection data for one loaded collision-mesh component.

    ``component_translation`` uses Bullet units. Multiply by 50 to get Unreal
    units.
    """

    hash: int
    num_vertices: int
    num_triangles: int
    component_translation: Vec3
    has_local_frame: bool

    @classmethod
    def _from_native(cls, data: Mapping[str, Any]) -> MeshFileInfo:
        return cls(
            hash=int(data["hash"]),
            num_vertices=int(data["num_vertices"]),
            num_triangles=int(data["num_triangles"]),
            component_translation=Vec3._from_native(data["component_translation"]),
            has_local_frame=bool(data["has_local_frame"]),
        )


class ArenaBuffers:
    """Reusable native step storage for one worker thread.

    Use one object at a time on one thread. Pass it to :meth:`Arena.step` or
    :meth:`Arena.advance` to reuse the temporary solver storage. Do not use the
    same object in two calls at once; a conflicting native borrow raises
    :class:`RuntimeError`.

    Copies get fresh storage. They do not share native step state.
    """

    __slots__ = ("_inner",)

    def __init__(self) -> None:
        self._inner = _native._ArenaBuffers()

    def __copy__(self) -> ArenaBuffers:
        return ArenaBuffers()

    def __deepcopy__(self, memo: dict[int, Any]) -> ArenaBuffers:
        del memo
        return ArenaBuffers()

    def clone(self) -> ArenaBuffers:
        """Return a new value with fresh native storage."""
        return ArenaBuffers()

    def __repr__(self) -> str:
        return "ArenaBuffers()"


class Arena:
    """A Rocket League simulation arena.

    ``Arena()`` uses Soccar defaults and needs loaded collision meshes.
    ``Arena(GameMode.THE_VOID)`` works without mesh initialization.

    Car indices can change after :meth:`remove_car` or :meth:`remove_cars`.
    Use :attr:`arena_state` or :meth:`snapshot` for a public snapshot. Use
    :meth:`clone` to make an exact continuation.

    One arena uses exclusive access. Do not step or change the same arena from
    two threads at the same time. A conflicting native borrow raises
    :class:`RuntimeError`.
    """

    __slots__ = ("_inner",)

    def __init__(
        self,
        game_mode: GameMode = GameMode.SOCCAR,
        *,
        seed: int | None = None,
    ) -> None:
        self._inner = _native._Arena(game_mode, seed)

    @classmethod
    def _from_inner(cls, inner: Any) -> Arena:
        arena = cls.__new__(cls)
        arena._inner = inner
        return arena

    @classmethod
    def from_config(cls, config: ArenaConfig) -> Arena:
        """Create an arena from a full :class:`ArenaConfig`."""
        return cls._from_inner(_native._Arena.from_config(config))

    def clone(self) -> Arena:
        """Copy the arena for exact in-memory continuation."""
        return Arena._from_inner(self._inner.clone())

    def __copy__(self) -> Arena:
        return self.clone()

    def __deepcopy__(self, memo: dict[int, Any]) -> Arena:
        del memo
        return self.clone()

    def __len__(self) -> int:
        return self._inner.num_cars()

    def __repr__(self) -> str:
        return f"Arena({self.game_mode!r}, tick_count={self.tick_count})"

    @property
    def tick_count(self) -> int:
        """Ticks simulated so far."""
        return self._inner.tick_count

    @property
    def game_mode(self) -> GameMode:
        """Game mode of this arena."""
        return GameMode._from_native(self._inner.game_mode)

    @property
    def config(self) -> ArenaConfig:
        """Current arena configuration, including active mutators."""
        return ArenaConfig._from_native(self._inner.config)

    @property
    def arena_state(self) -> ArenaState:
        """Public snapshot of cars, ball, boost pads, and tiles.

        This is not a checkpoint. It does not contain the physics world or
        contact history. Use :meth:`clone` for exact continuation.
        """
        return self.snapshot()

    def snapshot(self) -> ArenaState:
        """Return the public arena snapshot.

        This is not a checkpoint. Use :meth:`clone` for exact continuation.
        """
        return ArenaState._from_native(self._inner.get_arena_state())

    @property
    def ball_state(self) -> BallState:
        """Current ball state."""
        return BallState._from_native(self._inner.get_ball_state())

    @property
    def last_step_events(self) -> list[Event]:
        """Events from the last simulated tick."""
        return [
            event_from_native(tick, data)
            for tick, data in self._inner.get_last_step_events()
        ]

    def set_mutator_config(self, mutators: MutatorConfig) -> None:
        """Replace active mutators without changing the arena state."""
        self._inner.set_mutator_config(mutators)

    def add_car(
        self,
        team: Team,
        body: CarBodyConfig | None = None,
    ) -> int:
        """Add a car and return its arena index.

        ``body`` defaults to ``CarBodyConfig.OCTANE``.
        """
        if body is None:
            body = CarBodyConfig.OCTANE
        return self._inner.add_car(team, body)

    def remove_car(self, car_idx: int) -> None:
        """Remove one car.

        Each later car index decreases by one. Update any stored indices.
        """
        self._inner.remove_car(car_idx)

    def remove_cars(self) -> None:
        """Remove every car. All old car indices become invalid."""
        self._inner.remove_cars()

    def num_cars(self) -> int:
        """Number of cars in the arena."""
        return self._inner.num_cars()

    def car_info(self, car_idx: int) -> CarInfo:
        """Team and body configuration for one car."""
        return CarInfo._from_native(self._inner.get_car_info(car_idx))

    def car_state(self, car_idx: int) -> CarState:
        """Current state for one car."""
        return CarState._from_native(self._inner.get_car_state(car_idx))

    def car_controls(self, car_idx: int) -> CarControls:
        """Raw controls last set for one car."""
        return CarControls._from_native(self._inner.get_car_controls(car_idx))

    def car_info_and_state(self, car_idx: int) -> tuple[CarInfo, CarState]:
        """Return car information and state together."""
        info, state = self._inner.get_car_info_and_state(car_idx)
        return CarInfo._from_native(info), CarState._from_native(state)

    def set_car_controls(self, car_idx: int, controls: CarControls) -> None:
        """Set raw controls for one car.

        Analog values keep their sign and are not clamped.
        """
        self._inner.set_car_controls(car_idx, controls)

    def set_car_boost(self, car_idx: int, boost: float) -> None:
        """Set car boost. The native setter clamps the value to 0..100."""
        self._inner.set_car_boost(car_idx, boost)

    def set_car_dodge_deadzone(self, car_idx: int, dodge_deadzone: float) -> None:
        """Set the dodge deadzone for one car."""
        self._inner.set_car_dodge_deadzone(car_idx, dodge_deadzone)

    def set_ball_state(self, state: BallState) -> None:
        """Set the full ball state."""
        self._inner.set_ball_state(state)

    def edit_ball_state(self, **changes: Any) -> None:
        """Edit selected ball fields and keep all other fields."""
        self._inner.edit_ball_state(**changes)

    def sleep_ball(self) -> None:
        """Stop the ball and put it to sleep."""
        self._inner.sleep_ball()

    def wake_ball(self) -> None:
        """Wake the ball without changing its pose or velocity."""
        self._inner.wake_ball()

    def place_car(self, car_idx: int, core: CarCore) -> None:
        """Place a car from core state and reset transient contacts."""
        self._inner.place_car(car_idx, core)

    def seed_car_state(self, car_idx: int, state: CarState) -> None:
        """Seed a full car state from a replay or snapshot."""
        self._inner.seed_car_state(car_idx, state)

    def edit_car_state(self, car_idx: int, **changes: Any) -> None:
        """Edit selected car fields and keep all other fields.

        The native edit keeps the hidden contact cache.
        """
        self._inner.edit_car_state(car_idx, **changes)

    def reset_car_transient_contacts(self, car_idx: int) -> None:
        """Clear stored and native contacts for one car."""
        self._inner.reset_car_transient_contacts(car_idx)

    def refresh_car_contacts(self, car_idx: int) -> None:
        """Refresh full wheel contacts at the current car pose."""
        self._inner.refresh_car_contacts(car_idx)

    def refresh_car_contact_state(self, car_idx: int) -> None:
        """Refresh exported contacts without clearing suspension history."""
        self._inner.refresh_car_contact_state(car_idx)

    def refresh_car_sticky_gate(self, car_idx: int) -> None:
        """Refresh the sticky wheel gate after a teleport."""
        self._inner.refresh_car_sticky_gate(car_idx)

    def seed_car_previous_extra_hit(self, car_idx: int) -> None:
        """Seed the previous extra ball-hit tick for one car."""
        self._inner.seed_car_previous_extra_hit(car_idx)

    def seed_car_world_wheel_normals(
        self,
        car_idx: int,
        normals: Sequence[Vec3 | None],
    ) -> None:
        """Seed four previous world-wheel normals in wheel order."""
        self._inner.seed_car_world_wheel_normals(car_idx, normals)

    def clear_persistent_manifolds(self) -> None:
        """Clear cached collision contacts."""
        self._inner.clear_persistent_manifolds()

    def num_persistent_manifolds(self) -> int:
        """Count cached contact manifolds."""
        return self._inner.num_persistent_manifolds()

    def reset_to_random_kickoff(self, seed: int | None = None) -> None:
        """Reset cars, ball, pads, and tiles to a kickoff.

        ``seed`` overrides the arena random generator for this call only.
        """
        self._inner.reset_to_random_kickoff(seed)

    def respawn_car(self, car_idx: int) -> None:
        """Respawn one car at a team respawn pad."""
        self._inner.respawn_car(car_idx)

    def demolish_car(self, car_idx: int) -> None:
        """Demolish one car until its respawn timer ends."""
        self._inner.demolish_car(car_idx)

    def is_ball_scored(self) -> bool:
        """Return true when the ball has scored in the current mode."""
        return self._inner.is_ball_scored()

    def num_boost_pads(self) -> int:
        """Number of boost pads in this mode."""
        return self._inner.num_boost_pads()

    def boost_pad_config(self, idx: int) -> BoostPadConfig:
        """Static layout for one boost pad."""
        return BoostPadConfig._from_native(self._inner.get_boost_pad_config(idx))

    def boost_pad_state(self, idx: int) -> BoostPadState:
        """Cooldown and membership for one boost pad."""
        return BoostPadState._from_native(self._inner.get_boost_pad_state(idx))

    def set_boost_pad_state(self, idx: int, state: BoostPadState) -> None:
        """Restore cooldown and membership for one boost pad."""
        self._inner.set_boost_pad_state(idx, state)

    def edit_boost_pad_state(self, idx: int, **changes: Any) -> None:
        """Edit selected fields of one boost pad state.

        ``touching_car_indices`` is an alias for ``touching_car_idxs``.
        """
        if "touching_car_indices" in changes:
            if "touching_car_idxs" in changes:
                raise TypeError(
                    "use touching_car_indices or touching_car_idxs, not both"
                )
            changes["touching_car_idxs"] = changes.pop("touching_car_indices")
        self._inner.edit_boost_pad_state(idx, **changes)

    def boost_pad_states(self) -> list[BoostPadState]:
        """All boost-pad states in pad order."""
        return [
            BoostPadState._from_native(state)
            for state in self._inner.get_all_boost_pad_states()
        ]

    def boost_pad_configs(self) -> list[BoostPadConfig]:
        """All boost-pad layouts in pad order."""
        return [
            BoostPadConfig._from_native(config)
            for config in self._inner.get_all_boost_pad_configs()
        ]

    def num_tiles(self) -> int:
        """Number of Dropshot tiles. This is zero outside Dropshot."""
        return self._inner.num_tiles()

    def tile_states(self) -> TileStates:
        """Current Dropshot tile damage grid."""
        return TileStates._from_native(self._inner.get_tile_states())

    def set_tile_states(self, states: TileStates) -> None:
        """Replace the Dropshot tile grid and update tile collision."""
        self._inner.set_tile_states(states)

    def edit_tile_states(self, **changes: Any) -> None:
        """Edit selected Dropshot tile fields."""
        self._inner.edit_tile_states(**changes)

    def cast_ray(self, query: RaycastQuery) -> RaycastHitInfo | None:
        """Cast one ray and return its closest hit."""
        hit = self._inner.cast_ray(query)
        return None if hit is None else RaycastHitInfo._from_native(hit)

    def cast_rays(
        self,
        queries: Sequence[RaycastQuery],
    ) -> list[RaycastHitInfo | None]:
        """Cast many rays. Results keep the query order."""
        return [
            None if hit is None else RaycastHitInfo._from_native(hit)
            for hit in self._inner.cast_rays(queries)
        ]

    def overlap(
        self,
        phys: PhysState,
        car_body: CarBodyConfig | None = None,
        include_dynamics: bool = False,
    ) -> bool:
        """Return true if a car hitbox or ball overlaps at ``phys``.

        A ball query ignores the current ball because placement replaces it.
        A car query checks the hitbox, not wheels or suspension.
        This method does not step the simulation.
        """
        return self._inner.test_collision(phys, car_body, include_dynamics)

    def test_collision(
        self,
        phys: PhysState,
        car_body: CarBodyConfig | None = None,
        include_dynamics: bool = False,
    ) -> bool:
        """Alias for :meth:`overlap`."""
        return self.overlap(phys, car_body, include_dynamics)

    def step(
        self,
        ticks: int = 1,
        *,
        buffers: ArenaBuffers | None = None,
    ) -> list[Event]:
        """Step one or more ticks and return tick-tagged events.

        Events from every tick are in simulation order. Each event has the
        tick that produced it. Do not use the same arena or ``buffers`` object
        in a concurrent call. A conflicting native borrow raises
        :class:`RuntimeError`.
        """
        native_buffers = None if buffers is None else buffers._inner
        raw = self._inner.step_ticks(ticks, buffers=native_buffers)
        return [event_from_native(tick, data) for tick, data in raw]

    def advance(
        self,
        ticks: int = 1,
        *,
        buffers: ArenaBuffers | None = None,
    ) -> None:
        """Advance one or more ticks without creating Python events.

        Do not use the same arena or ``buffers`` object in a concurrent call. A
        conflicting native borrow raises :class:`RuntimeError`.
        """
        native_buffers = None if buffers is None else buffers._inner
        self._inner.advance_ticks(ticks, buffers=native_buffers)


def init(
    path: str | os.PathLike[str] = _native.ARENA_MESH_BASE_PATH,
    *,
    silent: bool = True,
) -> None:
    """Load collision meshes from a folder.

    A successful call runs once per process. The default folder is
    ``./collision_meshes/``. ``TheVoid`` does not need meshes.
    """
    _native.arena_init(os.fspath(path), silent=silent)


def init_from_memory(
    meshes: Mapping[GameMode, Sequence[bytes]],
    local_frames: Mapping[
        tuple[GameMode, int],
        tuple[Vec3, Sequence[Vec3]],
    ]
    | None = None,
    *,
    silent: bool = True,
) -> None:
    """Load collision meshes from ``.cmf`` byte buffers.

    ``local_frames`` optionally maps ``(game_mode, mesh_hash)`` to exact
    ``(translation, vertices)`` local frame data.
    """
    _native.arena_init_from_memory(meshes, local_frames, silent=silent)


def is_initialized() -> bool:
    """Return true after a successful mesh initialization."""
    return _native.arena_is_initialized()


def loaded_mesh_modes() -> list[GameMode]:
    """Return every game mode with loaded collision meshes."""
    return [
        GameMode._from_native(game_mode)
        for game_mode in _native.arena_loaded_mesh_modes()
    ]


def collision_mesh_info(game_mode: GameMode) -> list[MeshFileInfo]:
    """Return inspection records for loaded mesh files of one game mode."""
    return [
        MeshFileInfo._from_native(info)
        for info in _native.arena_collision_mesh_info(game_mode)
    ]


def get_arena_collision_mesh_files(game_mode: GameMode) -> list[MeshFileInfo]:
    """Return inspection records for loaded mesh files of one game mode."""
    return collision_mesh_info(game_mode)


def step_many(
    arenas: Sequence[Arena],
    ticks: int = 1,
) -> list[list[Event]]:
    """Step many arenas in parallel and return events for each arena.

    The result keeps the input arena order. Do not pass the same arena twice.
    The call holds an exclusive borrow of each listed arena until it returns.
    Do not step a listed arena from another thread at the same time. A
    conflicting native borrow raises :class:`RuntimeError`.
    """
    raw = _native.arena_step_many(
        [arena._inner for arena in arenas],
        ticks,
        events=True,
    )
    if raw is None:
        raise RuntimeError("native step_many did not return events")
    return [
        [event_from_native(tick, data) for tick, data in arena_events]
        for arena_events in raw
    ]


def advance_many(
    arenas: Sequence[Arena],
    ticks: int = 1,
) -> None:
    """Advance many arenas in parallel without creating Python events.

    The same exclusive-use rules as :func:`step_many` apply.
    """
    _native.arena_step_many(
        [arena._inner for arena in arenas],
        ticks,
        events=False,
    )


__all__ = [
    "Arena",
    "ArenaBuffers",
    "Event",
    "MeshFileInfo",
    "advance_many",
    "collision_mesh_info",
    "get_arena_collision_mesh_files",
    "init",
    "init_from_memory",
    "is_initialized",
    "loaded_mesh_modes",
    "step_many",
]
