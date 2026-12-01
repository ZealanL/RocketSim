"""Opt-in tests that need real collision meshes.

Set ``ROCKETSIM_PY_COLLISION_MESHES`` to an existing collision-mesh folder.
The default test suite never loads these assets.
"""

from __future__ import annotations

import math
import os

import pytest

import rocketsim

MESH_DIR = os.environ.get("ROCKETSIM_PY_COLLISION_MESHES")


@pytest.mark.skipif(
    not MESH_DIR,
    reason="set ROCKETSIM_PY_COLLISION_MESHES to use real collision meshes",
)
def test_soccar_arena_steps_with_real_meshes():
    """A Soccar arena works after the caller loads real meshes."""
    assert MESH_DIR is not None
    if not os.path.isdir(MESH_DIR):
        pytest.skip(f"collision mesh folder does not exist: {MESH_DIR}")

    if not rocketsim.is_initialized():
        rocketsim.init(MESH_DIR, silent=True)
    if rocketsim.GameMode.SOCCAR not in rocketsim.loaded_mesh_modes():
        pytest.skip("the folder did not load Soccar collision meshes")

    arena = rocketsim.Arena(rocketsim.GameMode.SOCCAR, seed=1)
    car_index = arena.add_car(rocketsim.Team.BLUE)
    assert car_index == 0
    assert arena.num_boost_pads() > 0

    arena.set_car_controls(car_index, rocketsim.CarControls(throttle=1.0))
    events = arena.step(30)

    assert arena.tick_count == 30
    assert arena.arena_state.num_cars == 1
    assert all(0 < event.tick <= 30 for event in events)
    assert all(math.isfinite(component) for component in arena.ball_state.position)
