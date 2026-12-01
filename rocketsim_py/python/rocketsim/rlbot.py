"""RLBot v5 observation facade for RocketSim.

This module wraps ``rocketsim::rlbot::v5`` for the RLBot v5 observation
layout. It does not import the ``rlbot`` client package and it does not open a
network connection. The caller owns the observers and passes car state to
them.

Version
-------

:data:`RLBOT_VERSION` is the RLBot protocol version targeted by this module.
The state and observation rules follow RocketSim ``rocketsim::rlbot::v5``.
The version stays ``5`` while that layout is stable.

Usage
-----

Create one :class:`CarObserver` for each arena car. Call :meth:`CarObserver.update`
one time after each ``Arena.step`` or ``Arena.advance``. Read the result with
:meth:`CarObserver.read`.

The observer keeps the boost history. The arena does not keep this history.
Keep the observer slots in the same order as the arena roster. Remove the
observer that has the same index as a removed car. Start a new observer when
you place or seed a car without matching history.

Demo and boost rules
--------------------

The demo timeout and the physics availability are separate facts:

* The tick that accepts a demolition reports a timeout of ``0``.
* The last demo tick reports :data:`NO_DEMO_TIMEOUT`.
* The first tick that simulates the new body reports
  ``physics_available=True``.

A demolished car reports ``0`` boost while more than one tick remains. On the
last demo tick, the count uses the configured spawn boost.

The boost history uses a fixed ``0..100`` scale. It does not model a custom
``MutatorConfig.car_max_boost_amount``. One update covers all skipped time as
one step. A repeated update for the same state counts as an extra tick. See
``rocketsim::rlbot::v5`` for the full rules.

Limits
------

The observation uses only the fields that ``CarState`` exposes. It does not
model a pending spawn pose, a spawn slot override, or a boost hold from a pad
that reappears under a car. Before the body respawns, the boost observation
comes from the configured spawn boost, not from a future state.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, ClassVar, Final

from . import _native, _types
from ._types import CarState, MutatorConfig

__all__ = [
    "NEW_CAR_BOOST",
    "NO_DEMO_TIMEOUT",
    "RLBOT_VERSION",
    "BoostHistory",
    "CarObservation",
    "CarObserver",
    "demo_timeout",
    "physics_available",
]


RLBOT_VERSION: Final[int] = 5
"""RLBot protocol version targeted by this facade."""

NO_DEMO_TIMEOUT: Final[float] = float(_native.NO_DEMO_TIMEOUT)
"""Demo timeout value when the car is not on the demolition timer.

This value also shows on the last demo tick. Use
:attr:`CarObservation.physics_available` to tell that tick apart from a tick
with no demolition.
"""

NEW_CAR_BOOST: Final[float] = float(_native.NEW_CAR_BOOST)
"""Boost value that a newly spawned car reports (33.3)."""


@dataclass(frozen=True, slots=True)
class CarObservation:
    """Observation of one car.

    A new observation reports the newly spawned car values. Use
    :meth:`CarObserver.read` to read the observation for the current tick.
    """

    physics_available: bool
    """True when the observed car is not demolished."""

    demo_timeout: float
    """Seconds until the car respawns, or :data:`NO_DEMO_TIMEOUT`."""

    boost: float
    """Boost value for the bot in ``0..100`` from the caller-owned history."""

    NEW_CAR: ClassVar[CarObservation]

    @classmethod
    def _from_native(cls, raw: Any) -> CarObservation:
        return cls(
            physics_available=bool(raw.physics_available),
            demo_timeout=float(raw.demo_timeout),
            boost=float(raw.boost),
        )


CarObservation.NEW_CAR = CarObservation(
    physics_available=True,
    demo_timeout=NO_DEMO_TIMEOUT,
    boost=NEW_CAR_BOOST,
)


class BoostHistory:
    """Per-car boost history for the bot.

    The history needs one update for each simulated tick. It does not live in
    :class:`rocketsim.Arena` and cannot be rebuilt from one
    :class:`rocketsim._types.CarState`.

    A new history starts as a newly spawned car. Use :meth:`new_car` for a new
    history. Do not share one history between two cars or two arenas. Use
    :meth:`clone` or ``copy.copy(history)`` to branch a history.
    """

    __slots__ = ("_native",)

    def __init__(self) -> None:
        self._native = _native._RlbotBoostHistory()

    @classmethod
    def new_car(cls) -> BoostHistory:
        """Return a history for a newly spawned car."""
        return cls()

    @classmethod
    def _from_native(cls, raw: Any) -> BoostHistory:
        history = cls.__new__(cls)
        history._native = raw
        return history

    def update(self, state: CarState, spawn_boost: float) -> float:
        """Count one simulated tick and return the new value.

        ``state`` comes from the arena after the step. ``spawn_boost`` is
        ``MutatorConfig.car_spawn_boost_amount``.
        """
        return float(self._native.update(_types.to_native(state), float(spawn_boost)))

    def read(self) -> float:
        """Return the last value without an update."""
        return float(self._native.read())

    def reset(self) -> None:
        """Discard the history. The next update starts as a newly spawned car."""
        self._native.reset()

    def clone(self) -> BoostHistory:
        """Return an independent copy of the history."""
        return self._from_native(self._native.clone())

    def __copy__(self) -> BoostHistory:
        return self.clone()

    def __deepcopy__(self, memo: dict[int, Any]) -> BoostHistory:
        del memo
        return self.clone()

    @property
    def value(self) -> float:
        """Last boost value."""
        return self.read()

    def __repr__(self) -> str:
        return f"BoostHistory(value={self.read()})"


class CarObserver:
    """Stateful observation of one car.

    The caller owns one observer for each arena car and calls :meth:`update`
    one time after each ``Arena.step`` or ``Arena.advance``. The observer starts
    as a newly spawned car. Do not share one observer between two cars or two
    arenas.

    Arena car indexes shift when a car is removed. Keep the observer slots in
    the same order as the arena roster and remove the observer at the same
    index. The other observers then stay bound to the same cars.

    An ``Arena.clone`` does not copy this observer. Save a copy of the observer
    with the cloned arena and continue both. Use :meth:`clone` or
    ``copy.copy(observer)`` to make an independent copy. Start a new history
    when you place or seed a car without matching observation history.
    """

    __slots__ = ("_native",)

    def __init__(self) -> None:
        self._native = _native._RlbotCarObserver()

    @classmethod
    def _from_native(cls, raw: Any) -> CarObserver:
        observer = cls.__new__(cls)
        observer._native = raw
        return observer

    def update(self, state: CarState, mutators: MutatorConfig) -> None:
        """Update the history and the observation with the state after one tick.

        ``state`` comes from the arena after the step. ``mutators`` is the
        current mutator configuration. Call this method one time for each
        simulated tick. Use :meth:`read` to read the result.
        """
        self._native.update(_types.to_native(state), _types.to_native(mutators))

    def read(self) -> CarObservation:
        """Return the last observation without a new tick."""
        return CarObservation._from_native(self._native.read())

    def reset(self) -> None:
        """Start a new history for a newly spawned car."""
        self._native.reset()

    def clone(self) -> CarObserver:
        """Return an independent copy of the observer."""
        return self._from_native(self._native.clone())

    def __copy__(self) -> CarObserver:
        return self.clone()

    def __deepcopy__(self, memo: dict[int, Any]) -> CarObserver:
        del memo
        return self.clone()

    def boost_history(self) -> BoostHistory:
        """Return a copy of the boost history.

        The copy does not update the observer.
        """
        return BoostHistory._from_native(self._native.boost_history())

    def __repr__(self) -> str:
        return f"CarObserver({self.read()!r})"


def physics_available(state: CarState) -> bool:
    """Report if the car has an active physics body in the observed state.

    The result is ``not state.is_demoed``. The demolition tick marks the body
    inactive. The respawn tick reports ``True`` and simulates the new body
    during that tick.
    """
    return bool(_native.rlbot_physics_available(_types.to_native(state)))


def demo_timeout(state: CarState, respawn_delay: float) -> float:
    """Report the demo timeout for the bot.

    If the car is active or has at most one tick left, returns
    :data:`NO_DEMO_TIMEOUT`. If no full tick has passed since demolition,
    returns ``0``. Otherwise, subtracts the elapsed time on the tick grid from
    ``respawn_delay``, with a minimum value of ``0``.

    ``respawn_delay`` is ``MutatorConfig.respawn_delay`` in seconds.
    """
    return float(
        _native.rlbot_demo_timeout(_types.to_native(state), float(respawn_delay))
    )
