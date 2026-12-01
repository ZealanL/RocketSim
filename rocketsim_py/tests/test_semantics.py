"""Copy, snapshot, and patch semantics of the arena facade."""

from __future__ import annotations

import copy

import pytest

from rocketsim import CarControls, Vec3


def test_clone_and_copies_continue_identically(make_arena):
    """A clone and both copy protocols continue the same simulation."""
    arena = make_arena(seed=11)
    arena.set_car_controls(0, CarControls(throttle=1.0, boost=True))

    copies = [arena.clone(), copy.copy(arena), copy.deepcopy(arena)]
    event_lists = [arena.step(4)]
    event_lists.extend(copy_of_arena.step(4) for copy_of_arena in copies)

    assert all(events == event_lists[0] for events in event_lists)
    for copy_of_arena in copies:
        assert copy_of_arena.tick_count == arena.tick_count
        assert copy_of_arena.arena_state == arena.arena_state


def test_snapshot_is_detached_and_edits_patch_one_field(make_arena):
    """ArenaState is a value snapshot. Edit calls keep unedited fields."""
    arena = make_arena(seed=13)
    snapshot = arena.arena_state
    snapshot_tick = snapshot.tick_count
    snapshot_ball = snapshot.ball
    snapshot_car = snapshot.cars[0][1]

    arena.step(2)

    assert snapshot.tick_count == snapshot_tick
    assert snapshot.ball == snapshot_ball
    assert snapshot.cars[0][1] == snapshot_car

    ball_before = arena.ball_state
    new_phys = ball_before.phys.replace(velocity=Vec3(10.0, 20.0, 30.0))
    arena.edit_ball_state(phys=new_phys)
    ball_after = arena.ball_state
    assert ball_after.velocity.to_tuple() == pytest.approx((10.0, 20.0, 30.0))
    assert ball_after.position == ball_before.position
    assert ball_after.activation_state == ball_before.activation_state

    car_before = arena.car_state(0)
    arena.edit_car_state(0, boost=12.5)
    car_after = arena.car_state(0)
    assert car_after.boost == pytest.approx(12.5)
    assert car_after.phys.position == car_before.phys.position
    assert car_after.is_demoed is False

    with pytest.raises(ValueError):
        arena.edit_car_state(0, not_a_field=1.0)
    with pytest.raises(ValueError):
        arena.edit_ball_state()
