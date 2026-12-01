"""Batched stepping, shared state errors, and interpreter threading mode."""

from __future__ import annotations

import os
import subprocess
import sys
import sysconfig
import threading

import pytest

import rocketsim
from rocketsim import CarControls


def test_step_many_and_advance_many_match_serial(make_arena):
    """Batch calls give the same results as serial arena calls."""
    arenas = [make_arena(seed=seed) for seed in range(3)]
    for arena in arenas:
        arena.set_car_controls(0, CarControls(throttle=1.0, boost=True))

    expected_events = [arena.clone().step(4) for arena in arenas]
    batched_events = rocketsim.step_many(arenas, 4)
    assert batched_events == expected_events
    assert [arena.tick_count for arena in arenas] == [4, 4, 4]

    advanced = [make_arena(seed=seed) for seed in range(3)]
    for arena in advanced:
        arena.set_car_controls(0, CarControls(throttle=0.5, steer=0.25))
    reference = [arena.clone() for arena in advanced]

    rocketsim.advance_many(advanced, 5)
    for arena, expected in zip(advanced, reference):
        expected.advance(5)
        assert arena.tick_count == expected.tick_count
        assert arena.arena_state == expected.arena_state


def test_batch_errors_and_invalid_inputs(make_arena):
    """Duplicate arenas, bad indices, and bad shapes fail normally."""
    arena = make_arena(seed=21)

    with pytest.raises(RuntimeError):
        rocketsim.step_many([arena, arena], 1)
    assert rocketsim.step_many([], 1) == []
    rocketsim.advance_many([], 1)

    with pytest.raises(IndexError):
        arena.car_state(arena.num_cars())
    with pytest.raises(IndexError):
        arena.remove_car(arena.num_cars())
    with pytest.raises(ValueError):
        arena.seed_car_world_wheel_normals(0, [(0.0, 0.0, 1.0)] * 3)


def test_independent_arenas_step_concurrently(make_arena):
    """Four threads step four arenas with private buffers."""
    arenas = [make_arena(seed=seed) for seed in range(4)]
    for arena in arenas:
        arena.set_car_controls(0, CarControls(throttle=0.5, steer=0.25))

    expected = [arena.clone().step(300) for arena in arenas]
    buffers = [rocketsim.ArenaBuffers() for _ in arenas]
    barrier = threading.Barrier(len(arenas))
    results: list[list[rocketsim.ArenaEvent] | None] = [None] * len(arenas)
    failures: list[BaseException] = []

    def run(index: int) -> None:
        try:
            barrier.wait(timeout=10.0)
            results[index] = arenas[index].step(300, buffers=buffers[index])
        except BaseException as error:  # noqa: BLE001 - relay errors to the test.
            failures.append(error)

    threads = [
        threading.Thread(target=run, args=(index,), daemon=True)
        for index in range(len(arenas))
    ]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(timeout=30.0)

    assert not any(thread.is_alive() for thread in threads)
    assert not failures, failures
    assert results == expected
    assert [arena.tick_count for arena in arenas] == [300] * len(arenas)


def test_shared_buffers_reject_overlapping_use(make_arena):
    """Two threads cannot use one ArenaBuffers object at the same time."""
    arenas = [make_arena(seed=seed) for seed in (31, 32)]
    buffers = rocketsim.ArenaBuffers()
    barrier = threading.Barrier(2)
    outcomes: list[tuple[str, str]] = []

    def run(index: int) -> None:
        try:
            barrier.wait(timeout=10.0)
            arenas[index].advance(20_000, buffers=buffers)
        except RuntimeError as error:
            outcomes.append(("error", str(error)))
        except BaseException as error:  # noqa: BLE001 - report unexpected failures.
            outcomes.append(("unexpected", repr(error)))
        else:
            outcomes.append(("ok", ""))

    threads = [
        threading.Thread(target=run, args=(index,), daemon=True) for index in range(2)
    ]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(timeout=30.0)

    assert not any(thread.is_alive() for thread in threads)
    assert len(outcomes) == 2, outcomes
    assert [kind for kind, _ in outcomes].count("ok") == 1, outcomes
    errors = [message for kind, message in outcomes if kind == "error"]
    assert len(errors) == 1, outcomes
    assert "ArenaBuffers" in errors[0]
    assert sorted(arena.tick_count for arena in arenas) == [0, 20_000]


def test_free_threaded_import_keeps_the_gil_disabled():
    """Importing the package must not enable the GIL on a 3.14t runtime."""
    if sysconfig.get_config_var("Py_GIL_DISABLED") != 1:
        pytest.skip("this interpreter is not free-threaded")

    code = """
import sys
import sysconfig
assert sysconfig.get_config_var('Py_GIL_DISABLED') == 1
assert sys._is_gil_enabled() is False
import rocketsim
assert not sys._is_gil_enabled(), 'import rocketsim enabled the GIL'
"""
    env = os.environ.copy()
    # Remove an explicit GIL override so the module marker is observable.
    env.pop("PYTHON_GIL", None)
    completed = subprocess.run(
        [sys.executable, "-c", code],
        check=False,
        capture_output=True,
        env=env,
        text=True,
        timeout=120.0,
    )
    assert completed.returncode == 0, completed.stderr
