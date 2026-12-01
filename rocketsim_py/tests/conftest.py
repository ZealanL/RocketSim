"""Shared fixtures for the RocketSim Python tests.

The default fixtures use ``GameMode.THE_VOID``. This mode needs no collision
meshes. Tests that need real collision meshes are opt-in.
"""

from __future__ import annotations

import time
from collections.abc import Callable
from typing import Any, TypeVar

import pytest

import rocketsim

T = TypeVar("T")


def _wait_until(predicate: Callable[[], T | None], timeout: float) -> T:
    deadline = time.monotonic() + timeout
    while True:
        value = predicate()
        if value is not None:
            return value
        if time.monotonic() >= deadline:
            raise AssertionError(f"condition was not met within {timeout:.1f} s")
        time.sleep(0.002)


@pytest.fixture
def wait_until() -> Callable[..., Any]:
    """Return a helper that polls a condition with a deadline."""

    def wait(predicate: Callable[[], T | None], timeout: float = 5.0) -> T:
        return _wait_until(predicate, timeout)

    return wait


@pytest.fixture
def wait_for_snapshot() -> Callable[..., Any]:
    """Return a helper that polls one coherent viewer snapshot."""

    def wait(
        listener: Any,
        predicate: Callable[[Any], bool],
        timeout: float = 5.0,
    ) -> Any:
        def probe() -> Any:
            snapshot = listener.snapshot()
            return snapshot if predicate(snapshot) else None

        return _wait_until(probe, timeout)

    return wait


@pytest.fixture
def make_arena() -> Callable[..., rocketsim.Arena]:
    """Return a factory for mesh-free arenas with one car and one ball.

    The car and ball share one position. The first step therefore emits a
    ``CarHitBall`` event without arena geometry.
    """

    def factory(*, seed: int = 0) -> rocketsim.Arena:
        arena = rocketsim.Arena(rocketsim.GameMode.THE_VOID, seed=seed)
        car_index = arena.add_car(rocketsim.Team.BLUE)
        overlap = rocketsim.Vec3(0.0, 0.0, 100.0)
        arena.place_car(
            car_index,
            rocketsim.CarCore.aerial(rocketsim.PhysState(pos=overlap)),
        )
        arena.set_ball_state(rocketsim.BallState(phys=rocketsim.PhysState(pos=overlap)))
        arena.wake_ball()
        return arena

    return factory
