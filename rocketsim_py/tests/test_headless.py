"""Mesh-free headless simulation tests."""

from __future__ import annotations

import copy
import math

import rocketsim
from rocketsim import (
    ArenaEvent,
    CarBodyConfig,
    CarHitBall,
    PhysState,
    RaycastQuery,
    UserInfoType,
    Vec3,
)


def test_step_events_are_typed_and_tick_tagged(make_arena):
    """A car and ball at one position emit a typed event on the first tick."""
    arena = make_arena(seed=3)

    events = arena.step()

    assert arena.tick_count == 1
    assert events
    assert all(isinstance(event, ArenaEvent) for event in events)
    assert all(event.tick == 1 for event in events)
    hits = [event for event in events if isinstance(event, CarHitBall)]
    assert hits
    assert hits[0].car_index == 0
    assert math.isfinite(hits[0].contact_point.z)
    assert arena.last_step_events == events

    later = arena.step(3)

    assert [event.tick for event in later] == sorted(event.tick for event in later)
    assert all(2 <= event.tick <= 4 for event in later)
    assert arena.last_step_events == [
        event for event in later if event.tick == arena.tick_count
    ]


def test_ball_placement_ignores_old_ball_but_checks_cars(make_arena):
    arena = make_arena()
    placement = arena.ball_state.phys

    assert arena.overlap(placement, include_dynamics=True)
    assert not arena.overlap(placement, include_dynamics=False)

    arena.remove_car(0)

    assert not arena.overlap(placement, include_dynamics=True)


def test_queries_and_observer_smoke(make_arena):
    """Queries and the RLBot observer work without arena meshes."""
    arena = make_arena(seed=5)
    arena.step(1)
    car = arena.car_state(0)
    ball = arena.ball_state

    assert arena.overlap(car.phys, CarBodyConfig.OCTANE, include_dynamics=True)
    assert not arena.overlap(car.phys, CarBodyConfig.OCTANE, include_dynamics=False)
    far_away = PhysState(pos=Vec3(10000.0, 0.0, 0.0))
    assert not arena.overlap(far_away, CarBodyConfig.OCTANE, include_dynamics=True)

    query = RaycastQuery(
        start=(ball.position.x - 500.0, ball.position.y, ball.position.z),
        end=(ball.position.x + 500.0, ball.position.y, ball.position.z),
        include_dynamics=True,
    )
    hit = arena.cast_ray(query)
    assert hit is not None
    assert hit.user_info is UserInfoType.BALL
    assert arena.cast_rays([query, query]) == [hit, hit]
    static_query = RaycastQuery(start=(0.0, 0.0, -500.0), end=(0.0, 0.0, 500.0))
    assert arena.cast_ray(static_query) is None

    observer = rocketsim.rlbot.CarObserver()
    observer.update(arena.car_state(0), arena.config.mutators)
    first = observer.read()
    assert first.physics_available is True
    assert first.demo_timeout == rocketsim.rlbot.NO_DEMO_TIMEOUT
    assert 0.0 <= first.boost <= 100.0

    branch = copy.copy(observer)
    arena.step(1)
    observer.update(arena.car_state(0), arena.config.mutators)
    assert branch.read() == first
    assert rocketsim.rlbot.physics_available(arena.car_state(0)) is True
