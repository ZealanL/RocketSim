#!/usr/bin/env python3
"""RocketSim / RocketGPU output-parity runner.

Run with uv:

    uv run --no-project tools/rocketgpu-parity/compare.py capture
    uv run --no-project tools/rocketgpu-parity/compare.py compare --baseline ...

The runner writes the same binary scenario file to both implementations. It
runs:

* the RocketGPU CPU reference (C++ compat API), and
* the RocketSim Rust example (`rocketsim_test/examples/rocketgpu_parity.rs`).

Each program writes a text trace. Every value is a raw bit pattern, so the
comparison is exact. In particular, f32 +0.0 and -0.0 do not match.

The runner does not use a tolerance. It returns nonzero when any field differs.

It does not use the network. The caller supplies the RocketGPU checkout and
the collision mesh root. The runner checks the checkout against the pinned
RocketGPU revision unless the caller allows an unpinned comparison.

Tick 0 is the import stage. Later ticks are the stepping stage. The physical
body-tick summary is additive: the all-state comparison always checks every
field at every tick. No warmup ticks are omitted.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import shutil
import struct
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, Sequence

import ball_cases
import car_cases
import interaction_cases
import mode_cases
from scenario_input import (
    IDENTITY_ROT, MODE_NAMES, NEUTRAL, U64_MAX, ZERO3, BallInput, CarSpec,
    CarStateInput, Controls, Scenario, TraceCheck, airborne_state, grounded_state,
)

MAGIC = 0x31504752  # "RGP1"
VERSION = 2
MODE_VERSION = 3
TICK_RATE = 120.0

# The reference fixture bits come from this RocketGPU revision. The runner
# checks the supplied checkout unless the caller explicitly allows a
# different revision.
PINNED_REFERENCE_VERSION = "1.4.1"
PINNED_REFERENCE_REVISION = "506bb8ab02909beedaab4cf6e510e1b59254e197"

# The opt-in example has a required feature, so default Cargo test, check,
# package, and CI targets do not build the worker.
RUST_WORKER_FEATURE = "rocketgpu-parity"
LOCAL_FRAMES_FILENAME = "local_frames.rgsl"
LOCAL_FRAMES_EXPORTER = "rg_local_frames"
LOCAL_FRAMES_COMPONENTS = 4
FIELD_BITS = {"bool": 1, "f32": 32, "u32": 32, "u64": 64}
SNOWDAY_DIAGNOSTICS_GROUP = "Snowday diagnostics (unsupported)"

# These fields define a physical body state (pose and motion). They are a
# summary only. The all-state comparison always checks every schema field.
PHYSICAL_FIELDS = frozenset(
    {
        "pos.x",
        "pos.y",
        "pos.z",
        "rot.f.x",
        "rot.f.y",
        "rot.f.z",
        "rot.r.x",
        "rot.r.y",
        "rot.r.z",
        "rot.u.x",
        "rot.u.y",
        "rot.u.z",
        "vel.x",
        "vel.y",
        "vel.z",
        "ang_vel.x",
        "ang_vel.y",
        "ang_vel.z",
    }
)


# Require the full common trace schema in worker runs. Two workers that omit
# the same field would otherwise compare equal.
CONTROL_FIELD_TYPES = {
    **dict.fromkeys(("throttle", "steer", "pitch", "yaw", "roll"), "f32"),
    **dict.fromkeys(("jump", "boost", "handbrake"), "bool"),
}
WORKER_FIELD_TYPES = {
    "ball": dict.fromkeys(PHYSICAL_FIELDS, "f32"),
    "car": {
        **dict.fromkeys(PHYSICAL_FIELDS, "f32"),
        **{f"{prefix}.{axis}": kind for prefix in ("controls", "prev_controls")
           for axis, kind in CONTROL_FIELD_TYPES.items()},
        **dict.fromkeys((
            "has_jumped", "has_double_jumped", "has_flipped", "is_flipping",
            "is_jumping", "jump_hold_broken", "is_supersonic", "is_boosting",
            "is_auto_flipping", "is_demoed", "is_on_ground", "has_world_contact",
            *(f"wheel{i}_contact" for i in range(4)),
        ), "bool"),
        **dict.fromkeys((
            "flip_time", "air_time", "air_time_since_jump", "boost", "handbrake_val",
            "supersonic_grace_timer", "time_since_boosted", "boosting_time",
            "auto_flip_timer", "auto_flip_torque_scale", "bump_cooldown_timer",
            "demo_respawn_timer",
            *(f"{vector}.{axis}" for vector in ("flip_rel_torque", "world_contact_normal")
              for axis in "xyz"),
        ), "f32"),
        "jump_ticks": "u32",
        "bump_cooldown_victim": "u32",
        "last_extra_hit_tick": "u64",
    },
}


def scenario_definitions() -> list[Scenario]:
    return [
        Scenario(
            name="thevoid_free_motion",
            mode=1,
            ticks=240,
            no_ball_rot=0,
            ball=BallInput(
                pos=(0.0, 0.0, 800.0),
                vel=(300.0, 0.0, 100.0),
                ang_vel=(0.0, 0.0, 2.0),
            ),
            cars=[
                CarSpec(
                    team=0,
                    state=airborne_state(
                        pos=(500.0, 0.0, 500.0),
                        vel=(100.0, -50.0, 20.0),
                        ang_vel=(0.5, -0.25, 0.75),
                    ),
                )
            ],
            controls=lambda tick, car: NEUTRAL,
            notes="TheVoid free fall with linear and angular motion.",
        ),
        Scenario(
            name="thevoid_ball_drag",
            mode=1,
            ticks=360,
            no_ball_rot=0,
            ball=BallInput(
                pos=(0.0, 0.0, 500.0),
                vel=(3000.0, 1000.0, 500.0),
                ang_vel=(0.0, 0.0, 1.0),
            ),
            cars=[],
            controls=lambda tick, car: NEUTRAL,
            notes="Ball drag and speed clamp without cars.",
        ),
        Scenario(
            name="thevoid_rotating_car",
            mode=1,
            ticks=240,
            no_ball_rot=1,
            ball=BallInput(pos=(0.0, 0.0, 500.0)),
            cars=[
                CarSpec(
                    team=0,
                    state=airborne_state(
                        pos=(500.0, 0.0, 500.0),
                        ang_vel=(2.0, -1.0, 3.0),
                    ),
                )
            ],
            controls=lambda tick, car: NEUTRAL,
            notes="Rotating airborne car with no controls.",
        ),
        Scenario(
            name="thevoid_air_controls_boost",
            mode=1,
            ticks=360,
            no_ball_rot=0,
            ball=BallInput(pos=(0.0, 0.0, 500.0)),
            cars=[
                CarSpec(
                    team=0,
                    state=airborne_state(
                        pos=(500.0, 0.0, 1000.0),
                        boost=100.0,
                    ),
                )
            ],
            controls=lambda tick, car: Controls(
                pitch=0.5, yaw=-0.25, roll=0.75, boost=1, throttle=1.0
            ),
            notes="Air control and boost with a constant input.",
        ),
        Scenario(
            name="thevoid_overspeed",
            mode=1,
            ticks=120,
            no_ball_rot=0,
            ball=BallInput(pos=(0.0, 0.0, 500.0)),
            cars=[
                CarSpec(
                    team=0,
                    state=airborne_state(
                        pos=(500.0, 0.0, 500.0),
                        vel=(3000.0, 1500.0, 500.0),
                        ang_vel=(10.0, -8.0, 6.0),
                    ),
                )
            ],
            controls=lambda tick, car: NEUTRAL,
            notes="Over-speed linear and angular velocity before the caps.",
        ),
        Scenario(
            name="soccar_ground_coast",
            mode=0,
            ticks=240,
            no_ball_rot=0,
            ball=BallInput(pos=(0.0, 0.0, 93.15)),
            cars=[
                CarSpec(
                    team=0,
                    state=grounded_state(
                        pos=(1500.0, 0.0, 17.0),
                        vel=(800.0, 0.0, 0.0),
                    ),
                )
            ],
            controls=lambda tick, car: NEUTRAL,
            notes="Grounded coast with no throttle.",
        ),
        Scenario(
            name="soccar_ground_drive",
            mode=0,
            ticks=180,
            no_ball_rot=0,
            ball=BallInput(pos=(0.0, 0.0, 93.15)),
            cars=[
                CarSpec(
                    team=0,
                    state=grounded_state(pos=(1500.0, 0.0, 17.0)),
                )
            ],
            controls=lambda tick, car: Controls(throttle=1.0),
            notes="Grounded throttle.",
        ),
        Scenario(
            name="soccar_ground_boost",
            mode=0,
            ticks=120,
            no_ball_rot=0,
            ball=BallInput(pos=(0.0, 0.0, 93.15)),
            cars=[
                CarSpec(
                    team=0,
                    state=grounded_state(pos=(1500.0, 0.0, 17.0), boost=100.0),
                )
            ],
            controls=lambda tick, car: Controls(throttle=1.0, boost=1),
            notes="Grounded throttle and boost.",
        ),
        Scenario(
            name="soccar_jump",
            mode=0,
            ticks=240,
            no_ball_rot=0,
            ball=BallInput(pos=(0.0, 0.0, 93.15)),
            cars=[
                CarSpec(
                    team=0,
                    state=grounded_state(pos=(1500.0, 0.0, 17.0)),
                )
            ],
            controls=lambda tick, car: Controls(jump=1) if tick < 12 else NEUTRAL,
            notes="Grounded jump with a 12-tick hold, then release.",
        ),
        Scenario(
            name="thevoid_no_ball_rot_identity",
            mode=1,
            ticks=120,
            no_ball_rot=1,
            ball=BallInput(pos=(0.0, 0.0, 500.0)),
            cars=[],
            controls=lambda tick, car: NEUTRAL,
            notes=(
                "Ball at rest with no_ball_rot=1. Isolates the ball basis "
                "quantization difference."
            ),
        ),
        Scenario(
            name="soccar_ground_boost_throttle0",
            mode=0,
            ticks=120,
            no_ball_rot=0,
            ball=BallInput(pos=(0.0, 0.0, 93.15)),
            cars=[
                CarSpec(
                    team=0,
                    state=grounded_state(
                        pos=(1500.0, 0.0, 17.0),
                        vel=(800.0, 0.0, 0.0),
                        boost=100.0,
                    ),
                )
            ],
            controls=lambda tick, car: Controls(throttle=0.0, boost=1),
            notes="Grounded boost with zero throttle. Boost must not force throttle.",
        ),
        Scenario(
            name="soccar_tiny_controls_quantized_zero",
            mode=0,
            ticks=120,
            no_ball_rot=0,
            ball=BallInput(pos=(0.0, 0.0, 93.15)),
            cars=[
                CarSpec(
                    team=0,
                    state=grounded_state(
                        pos=(1500.0, 0.0, 17.0),
                        vel=(800.0, 0.0, 0.0),
                    ),
                )
            ],
            controls=lambda tick, car: Controls(
                throttle=0.002,
                steer=0.002,
                pitch=0.002,
                yaw=-0.002,
                roll=0.002,
            ),
            notes="Tiny ground controls. Each axis quantizes to zero.",
        ),
        Scenario(
            name="thevoid_tiny_controls_quantized_zero",
            mode=1,
            ticks=120,
            no_ball_rot=0,
            ball=BallInput(pos=(0.0, 0.0, 500.0)),
            cars=[
                CarSpec(
                    team=0,
                    state=airborne_state(
                        pos=(500.0, 0.0, 1000.0),
                        boost=100.0,
                    ),
                )
            ],
            controls=lambda tick, car: Controls(
                throttle=0.002,
                pitch=0.002,
                yaw=-0.002,
                roll=0.002,
            ),
            notes="Tiny air controls. Each axis quantizes to zero.",
        ),
        Scenario(
            name="soccar_psyclops_full_stick_autoflip",
            mode=0,
            ticks=240,
            no_ball_rot=0,
            ball=BallInput(pos=(0.0, 0.0, 93.15)),
            cars=[
                CarSpec(
                    team=0,
                    body=6,
                    state=airborne_state(
                        pos=(1500.0, 0.0, 80.0),
                        rot=(1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0),
                        boost=100.0,
                    ),
                )
            ],
            controls=lambda tick, car: Controls(
                throttle=1.0,
                steer=1.0,
                jump=1 if tick % 24 < 3 else 0,
            ),
            notes=(
                "Psyclops (three-wheel) starts upside down, holds full stick, "
                "and re-presses jump to trigger auto-flip."
            ),
        ),
        Scenario(
            name="soccar_ball_side_wall",
            mode=0,
            ticks=40,
            no_ball_rot=0,
            ball=BallInput(pos=(3850.0, 0.0, 500.0), vel=(1500.0, 0.0, 0.0)),
            cars=[],
            controls=lambda tick, car: NEUTRAL,
            notes="Ball rebounds from the side wall.",
            checks=(TraceCheck(25, "ball", -1, "vel.x", lambda v: v < 0, "ball rebounds"),),
        ),
        Scenario(
            name="thevoid_ball_car_hit",
            mode=1,
            ticks=30,
            no_ball_rot=0,
            ball=BallInput(pos=(220.0, 20.0, 230.0)),
            cars=[CarSpec(0, airborne_state(pos=(0.0, 0.0, 200.0), vel=(1400.0, 0.0, 0.0)))],
            controls=lambda tick, car: NEUTRAL,
            notes="An airborne car hits the ball off center.",
            checks=(TraceCheck(10, "ball", -1, "vel.x", lambda v: v > 500, "ball gains speed"),),
        ),
        *[
            Scenario(
                name=f"thevoid_car_{name}",
                mode=1,
                ticks=ticks,
                no_ball_rot=0,
                ball=BallInput(pos=(0.0, 3000.0, 800.0)),
                cars=[
                    CarSpec(0, airborne_state(pos=(0.0, 0.0, 100.0), vel=(speed, 0.0, 0.0), is_supersonic=supersonic)),
                    CarSpec(1, airborne_state(pos=(110.0, 0.0, 100.0))),
                ],
                controls=lambda tick, car: NEUTRAL,
                notes="Track bump cooldown or the full demo and respawn transition.",
                checks=checks,
            )
            for name, speed, supersonic, ticks, checks in (
                ("bump", 1000.0, 0, 35, (
                    TraceCheck(2, "car", 0, "bump_cooldown_victim", lambda v: v != 0, "attacker starts cooldown"),
                )),
                ("demo_respawn", 2300.0, 1, 370, (
                    TraceCheck(2, "car", 1, "is_demoed", bool, "victim is demoed"),
                    TraceCheck(370, "car", 1, "is_demoed", lambda v: not v, "victim respawns"),
                )),
            )
        ],
        Scenario(
            name="thevoid_respawn_jump",
            mode=1,
            ticks=366,
            no_ball_rot=0,
            ball=BallInput(pos=(0.0, 3000.0, 800.0)),
            cars=[
                CarSpec(0, airborne_state(pos=(0.0, 0.0, 100.0), vel=(2300.0, 0.0, 0.0), is_supersonic=1)),
                CarSpec(1, airborne_state(pos=(110.0, 0.0, 100.0))),
            ],
            controls=lambda tick, car: Controls(jump=1, throttle=1.0) if tick == 361 and car == 1 else NEUTRAL,
            notes="Press jump on the first tick with the new body.",
            checks=(
                TraceCheck(361, "car", 1, "is_demoed", bool, "victim still demoed"),
                TraceCheck(362, "car", 1, "is_demoed", lambda v: not v, "victim respawns"),
                TraceCheck(362, "car", 1, "has_jumped", bool, "victim consumes the jump"),
                TraceCheck(362, "car", 1, "vel.z", lambda v: v > 0, "jump gives positive vertical velocity"),
            ),
        ),
        Scenario(
            name="soccar_small_pad",
            mode=0,
            ticks=32,
            no_ball_rot=0,
            ball=BallInput(pos=(0.0, 2700.0, 93.15)),
            cars=[CarSpec(0, grounded_state(pos=(-1280.0, 0.0, 20.1), vel=(1300.0, 0.0, 0.0), boost=10.0))],
            controls=lambda tick, car: Controls(throttle=1.0),
            notes="Drive through a small pad and compare the boost pickup tick.",
            checks=(TraceCheck(15, "car", 0, "boost", lambda v: v > 10, "car gains boost"),),
        ),
        Scenario(
            name="thevoid_boost_drain",
            mode=1,
            ticks=120,
            no_ball_rot=0,
            ball=BallInput(pos=(0.0, 3000.0, 800.0)),
            cars=[CarSpec(0, airborne_state(pos=(500.0, 0.0, 1000.0), boost=12.0))],
            controls=lambda tick, car: Controls(boost=1),
            notes="Hold boost until the tank runs out.",
            checks=(TraceCheck(60, "car", 0, "boost", lambda v: v == 0, "car runs out of boost"),),
        ),
    ]


def _rot_yaw(yaw_rad: float) -> tuple[float, ...]:
    """Build a rotation matrix in the trace's forward/right/up column order."""
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    return (c, s, 0.0, -s, c, 0.0, 0.0, 0.0, 1.0)


def _rot_yaw_roll(yaw_rad: float, roll_rad: float) -> tuple[float, ...]:
    """Yaw around world Z, then roll around the local forward axis."""
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    return (cy, sy, 0.0, -sy * cr, cy * cr, sr, sy * sr, -cy * sr, cr)


def _mesh_checks(tick: int, car: int, x_limit: float = 4010.0) -> tuple[TraceCheck, ...]:
    return (
        TraceCheck(tick, "car", car, "has_world_contact", bool, "car contacts mesh"),
        TraceCheck(tick, "car", car, "pos.x", lambda v: v < x_limit, "contact occurs before the analytic side-wall plane"),
        TraceCheck(tick, "car", car, "world_contact_normal.x", lambda v: v < 0.0, "mesh normal points away from the +X wall"),
        TraceCheck(tick, "car", car, "world_contact_normal.z", lambda v: abs(v) > 0.1, "mesh normal has a vertical component"),
    )


def _corner_checks(tick: int, car: int) -> tuple[TraceCheck, ...]:
    return (
        TraceCheck(tick, "car", car, "has_world_contact", bool, "car contacts corner mesh"),
        TraceCheck(tick, "car", car, "pos.x", lambda v: v < 3950.0, "corner contact starts before the analytic side-wall plane"),
        TraceCheck(tick, "car", car, "pos.y", lambda v: v > 4000.0, "car is in the corner region"),
        TraceCheck(tick, "car", car, "world_contact_normal.x", lambda v: v < -0.1, "corner normal has a negative X component"),
        TraceCheck(tick, "car", car, "world_contact_normal.y", lambda v: v < -0.1, "corner normal has a negative Y component"),
    )


def _boost_controls(tick: int, car: int) -> Controls:
    return Controls(boost=1)


def _air_car(team: int, body: int, pos, vel, rot: tuple[float, ...] = IDENTITY_ROT) -> CarSpec:
    return CarSpec(team, airborne_state(pos=pos, vel=vel, rot=rot, boost=100.0), body)


def _ground_car(team: int, body: int, pos, vel=ZERO3) -> CarSpec:
    return CarSpec(team, grounded_state(pos=pos, vel=vel), body)


def _soccar(
    name: str, ticks: int, cars: list[CarSpec], controls, notes: str, checks=(),
    *, exercises_mesh_contact: bool = False,
) -> Scenario:
    return Scenario(
        name=name,
        mode=0,
        ticks=ticks,
        no_ball_rot=0,
        ball=BallInput(pos=(0.0, -3000.0, 93.15)),
        cars=cars,
        controls=controls,
        notes=notes,
        checks=checks,
        exercises_mesh_contact=exercises_mesh_contact,
    )


def _mesh_case(name: str, ticks: int, body: int, pos, vel, checks, notes: str, rot=IDENTITY_ROT) -> Scenario:
    return _soccar(
        name, ticks, [_air_car(0, body, pos, vel, rot)], _boost_controls, notes, checks,
        exercises_mesh_contact=True,
    )


def extended_scenario_definitions() -> list[Scenario]:
    """Return only the extended parity cases.

    These cases add Soccar car-versus-mesh coverage, multi-body contact, and
    control-edge coverage. The original 21 smoke cases stay in
    `scenario_definitions`.
    """
    yaw10 = _rot_yaw(math.radians(10.0))
    yaw15 = _rot_yaw(math.radians(15.0))
    yaw45 = _rot_yaw(math.radians(45.0))
    roll20 = _rot_yaw_roll(math.radians(45.0), math.radians(20.0))
    roll30 = _rot_yaw_roll(math.radians(45.0), math.radians(30.0))
    only_roll20 = _rot_yaw_roll(0.0, math.radians(20.0))
    only_roll_neg25 = _rot_yaw_roll(0.0, math.radians(-25.0))
    demo_speed = 2300.0 / math.sqrt(2.0)
    demo_offset = 110.0 / math.sqrt(2.0)

    return [
        # Long Soccar car-versus-mesh cases.
        _mesh_case("ext_soccar_mesh_lower_ramp", 90, 0, (3850.0, 1000.0, 100.0), (600.0, 0.0, 0.0),
                   _mesh_checks(25, 0),
                   "Octane boosts into the lower +X side-wall mesh near y=1000. "
                   "The mesh contact is below x=4010, before the analytic x=4096 plane."),
        _mesh_case("ext_soccar_mesh_seam", 90, 1, (3850.0, 0.0, 100.0), (600.0, 0.0, 0.0),
                   _mesh_checks(20, 0),
                   "Dominus spans the y=0 seam between the two lower +X mesh "
                   "components. Contact occurs before the analytic side-wall plane."),
        _mesh_case("ext_soccar_mesh_upper", 100, 3, (3820.0, 1000.0, 1800.0), (600.0, 100.0, 0.0),
                   _mesh_checks(22, 0),
                   "Breakout boosts into the upper +X side-wall mesh with yaw. "
                   "The mesh contact is below x=4010, before the analytic plane.",
                   rot=yaw10),
        _mesh_case("ext_soccar_mesh_corner_rotated", 140, 2, (3300.0, 3800.0, 300.0), (800.0, 800.0, 0.0),
                   _corner_checks(54, 0),
                   "Plank boosts into the +X/+Y corner mesh with yaw 45 and roll 20. "
                   "The corner is reached before any analytic side-wall plane.",
                   rot=roll20),
        _mesh_case(
            "ext_soccar_mesh_goal_backboard", 20, 0, (0.0, 5000.0, 900.0), (0.0, 1500.0, 0.0),
            checks=(
                TraceCheck(8, "car", 0, "has_world_contact", bool, "car contacts the backboard"),
                TraceCheck(8, "car", 0, "pos.x", lambda v: abs(v) < 893.0, "car is within the goal width"),
                TraceCheck(8, "car", 0, "pos.z", lambda v: v > 800.0, "car is above the goal mouth"),
                TraceCheck(8, "car", 0, "world_contact_normal.y", lambda v: v < -0.9, "normal points into the arena"),
                TraceCheck(12, "car", 0, "has_world_contact", lambda v: not v, "car separates from the backboard"),
                TraceCheck(12, "car", 0, "world_contact_normal.y", lambda v: v < -0.9, "last normal survives separation"),
            ),
            notes="Hit the +Y goal backboard above the goal mouth, then separate.",
        ),

        # Multi-body cases.
        _soccar(
            name="ext_soccar_multi_mesh_press", ticks=120,
            cars=[
                _air_car(0, 0, (3900.0, 0.0, 100.0), (300.0, 0.0, 0.0)),
                _air_car(1, 4, (3850.0, -1000.0, 1800.0), (600.0, 100.0, 0.0), yaw10),
                _air_car(0, 6, (3300.0, 3800.0, 300.0), (800.0, 800.0, 0.0), roll20),
            ],
            controls=_boost_controls,
            notes=("Three cars press the lower seam, upper wall, and rotated corner. "
                   "Checks use different contact ticks: car 0 at 20, car 1 at 30, and car 2 at 54."),
            checks=_mesh_checks(20, 0) + _mesh_checks(30, 1) + _corner_checks(54, 2),
            exercises_mesh_contact=True,
        ),
        _soccar(
            name="ext_soccar_multi_chain", ticks=100,
            cars=[
                _ground_car(0, 0, (0.0, 2000.0, 17.0), (900.0, 0.0, 0.0)),
                _ground_car(1, 1, (220.0, 2000.0, 17.0), (500.0, 0.0, 0.0)),
                _ground_car(0, 2, (440.0, 2000.0, 17.0), (100.0, 0.0, 0.0)),
                _ground_car(1, 3, (660.0, 2000.0, 17.0), (-100.0, 0.0, 0.0)),
            ],
            controls=lambda tick, car: NEUTRAL,
            notes=("Four grounded cars close along +X and touch in sequence. "
                   "This covers multiple car bodies and contact ordering on the floor."),
            checks=(TraceCheck(40, "car", 0, "bump_cooldown_victim", lambda v: v != 0,
                               "front car starts a bump cooldown"),),
        ),

        Scenario(
            name="ext_thevoid_rotated_demo",
            mode=1,
            ticks=15,
            no_ball_rot=0,
            ball=BallInput(pos=(0.0, 3000.0, 800.0)),
            cars=[
                CarSpec(0, airborne_state(pos=(0.0, 0.0, 100.0), rot=yaw45,
                                          vel=(demo_speed, demo_speed, 0.0), is_supersonic=1)),
                CarSpec(1, airborne_state(pos=(demo_offset, demo_offset, 100.0), rot=yaw45)),
            ],
            controls=lambda tick, car: NEUTRAL,
            notes="Demolish a rotated car along a 45-degree path.",
            checks=(TraceCheck(1, "car", 1, "is_demoed", bool, "rotated victim is demoed"),),
        ),

        # Control edges.
        _soccar(
            name="ext_soccar_controls_ground_edges", ticks=120,
            cars=[_ground_car(0, 0, (0.0, 0.0, 17.0))],
            controls=lambda tick, car: (
                Controls(throttle=1.0, steer=1.0) if tick < 30
                else Controls(throttle=1.0, steer=-1.0, handbrake=1) if tick < 60
                else Controls(throttle=-1.0) if tick < 90
                else Controls(handbrake=1)
            ),
            notes=("Grounded throttle and steer, then opposite steer with handbrake, "
                   "then reverse throttle, then handbrake only."),
            checks=(TraceCheck(45, "car", 0, "handbrake_val", lambda v: v > 0.0,
                               "handbrake state reaches the car"),),
        ),
        _soccar(
            name="ext_soccar_controls_jump_flip", ticks=80,
            cars=[_ground_car(0, 0, (0.0, 0.0, 17.0))],
            controls=lambda tick, car: (
                Controls(jump=1) if tick <= 2
                else Controls(jump=1, pitch=1.0, yaw=1.0) if 9 <= tick <= 11
                else NEUTRAL
            ),
            notes=("Grounded jump, release, then a second jump with pitch and yaw "
                   "inside the flip window."),
            checks=(TraceCheck(10, "car", 0, "has_flipped", bool, "second jump flips"),
                    TraceCheck(10, "car", 0, "is_flipping", bool, "flip state is active")),
        ),
        _soccar(
            name="ext_soccar_controls_prev_jump_clear", ticks=8,
            cars=[CarSpec(0, grounded_state(pos=(0.0, 0.0, 17.0), has_prev_controls=1,
                                            prev_controls=Controls(jump=0)))],
            controls=lambda tick, car: Controls(jump=1) if tick == 0 else NEUTRAL,
            notes="First-tick jump with a clear previous jump input.",
            checks=(TraceCheck(1, "car", 0, "has_jumped", bool, "clear prior jump permits the jump"),),
        ),
        _soccar(
            name="ext_soccar_controls_prev_jump_held", ticks=8,
            cars=[CarSpec(0, grounded_state(pos=(0.0, 0.0, 17.0), has_prev_controls=1,
                                            prev_controls=Controls(jump=1)))],
            controls=lambda tick, car: Controls(jump=1) if tick == 0 else NEUTRAL,
            notes="First-tick jump with a held previous jump input. No rising edge exists.",
            checks=(TraceCheck(1, "car", 0, "has_jumped", lambda v: not v,
                               "held prior jump blocks the jump"),),
        ),
        _soccar(
            name="ext_soccar_controls_quantized_edges", ticks=40,
            cars=[_ground_car(0, 0, (0.0, 0.0, 17.0)), _ground_car(1, 0, (1000.0, 0.0, 17.0))],
            controls=lambda tick, car: (
                Controls(throttle=0.01, steer=0.01, pitch=0.01, yaw=0.01, roll=0.01) if car == 0
                else Controls(throttle=1.0001, steer=1.0001, pitch=1.0001, yaw=1.0001, roll=1.0001)
            ),
            notes=("Two cars probe the low analog boundary and the over-range clamp "
                   "on the same tick. The cars stay far apart."),
        ),

        # Fresh one-tick probes across mesh paths, poses, speeds, and body presets.
        _mesh_case("ext_probe_mesh_lower_ramp_octane", 1, 0, (3970.0, 1000.0, 100.0), (1200.0, 0.0, 0.0),
                   _mesh_checks(1, 0),
                   "One-step fresh probe: Octane reaches the lower mesh before the analytic plane."),
        _mesh_case("ext_probe_mesh_lower_ramp_dominus_yaw", 1, 1, (3965.0, 1200.0, 100.0), (1400.0, 0.0, 0.0),
                   _mesh_checks(1, 0),
                   "One-step fresh probe: yawed Dominus reaches the lower mesh.", rot=yaw15),
        _mesh_case("ext_probe_mesh_seam_plank", 1, 2, (3965.0, 0.0, 100.0), (1000.0, 0.0, 0.0),
                   _mesh_checks(1, 0),
                   "One-step fresh probe: Plank spans the lower mesh seam at y=0."),
        _mesh_case("ext_probe_mesh_seam_breakout_roll", 1, 3, (3955.0, 0.0, 100.0), (1400.0, 0.0, 0.0),
                   _mesh_checks(1, 0),
                   "One-step fresh probe: rolled Breakout reaches the lower seam.", rot=only_roll20),
        _mesh_case("ext_probe_mesh_upper_hybrid_yaw", 1, 4, (3945.0, 1000.0, 1770.0), (1400.0, 100.0, 0.0),
                   _mesh_checks(1, 0),
                   "One-step fresh probe: yawed Hybrid reaches the upper mesh.", rot=yaw10),
        _mesh_case("ext_probe_mesh_upper_merc_roll", 1, 5, (3960.0, 1000.0, 1760.0), (1800.0, 0.0, 0.0),
                   _mesh_checks(1, 0),
                   "One-step fresh probe: rolled Merc reaches the upper mesh.", rot=only_roll_neg25),
        _mesh_case("ext_probe_mesh_corner_octane_yaw", 1, 0, (3727.0, 4227.0, 250.0), (2300.0, 2300.0, 0.0),
                   _corner_checks(1, 0),
                   "One-step fresh probe: yawed and rolled Octane reaches the rotated corner.", rot=roll30),
        _mesh_case("ext_probe_mesh_corner_psyclops_roll", 1, 6, (3727.0, 4227.0, 250.0), (3000.0, 3000.0, 0.0),
                   _corner_checks(1, 0),
                   "One-step fresh probe: rolled and yawed Psyclops reaches the corner.", rot=roll30),
    ]


def serialize_scenario(scenario: Scenario, scenario_id: int, max_ticks: int) -> bytes:
    if scenario.mode not in MODE_NAMES:
        raise ValueError(f"unknown game mode: {scenario.mode}")
    version = VERSION if scenario.mode in (0, 1) else MODE_VERSION
    ticks = min(scenario.ticks, max_ticks)
    car_count = len(scenario.cars)
    control_count = ticks * car_count

    out = bytearray()
    out += struct.pack(
        "<IIIIIIfQII",
        MAGIC,
        version,
        scenario_id,
        scenario.mode,
        ticks,
        scenario.no_ball_rot,
        TICK_RATE,
        scenario.seed,
        car_count,
        control_count,
    )
    out += scenario.ball.pack()

    for index, car in enumerate(scenario.cars):
        out += struct.pack("<III", index, car.team, car.body)
        out += car.state.pack()

    for tick in range(ticks):
        for car_index in range(car_count):
            out += scenario.controls(tick, car_index).pack()

    return bytes(out)


def scenario_inputs(path: Path) -> bytes:
    data = path.read_bytes()
    # The third u32 is a label. Filtering the scenario list can change it.
    return data[:8] + data[12:]


@dataclass
class Difference:
    tick: int
    entity: str
    index: int
    field_name: str
    field_type: str
    reference: int
    candidate: int


@dataclass
class Trace:
    schema: dict[str, list[tuple[str, str]]]
    records: dict[tuple[int, str, int], list[int]]


class TraceError(Exception):
    pass


def parse_trace(path: Path) -> Trace:
    schema: dict[str, list[tuple[str, str]]] = {"ball": [], "car": []}
    records: dict[tuple[int, str, int], list[int]] = {}
    saw_schema_end = False

    try:
        text = path.read_text(encoding="utf-8")
    except OSError as error:
        raise TraceError(f"cannot read trace {path}: {error}") from error

    for line_number, raw_line in enumerate(text.splitlines(), start=1):
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        if parts[0] == "schema":
            if saw_schema_end or len(parts) != 4 or parts[1] not in schema:
                raise TraceError(f"{path}:{line_number}: bad schema line")
            fields = schema[parts[1]]
            if parts[3] not in FIELD_BITS or any(name == parts[2] for name, _ in fields):
                raise TraceError(f"{path}:{line_number}: invalid or duplicate schema field")
            fields.append((parts[2], parts[3]))
        elif parts[0] == "end_schema":
            if saw_schema_end or len(parts) != 1:
                raise TraceError(f"{path}:{line_number}: bad end_schema line")
            saw_schema_end = True
        elif parts[0] == "record":
            if not saw_schema_end or len(parts) < 5:
                raise TraceError(f"{path}:{line_number}: bad record line")
            if parts[2] not in schema:
                raise TraceError(f"{path}:{line_number}: unknown entity {parts[2]}")
            try:
                tick = int(parts[1])
                index = int(parts[3])
                values = [int(part, 16) for part in parts[4:]]
            except ValueError as error:
                raise TraceError(f"{path}:{line_number}: bad number") from error
            key = (tick, parts[2], index)
            if key in records:
                raise TraceError(f"{path}:{line_number}: duplicate record {key}")
            expected = len(schema[parts[2]])
            if len(values) != expected:
                raise TraceError(
                    f"{path}:{line_number}: {parts[2]} record has "
                    f"{len(values)} values, schema has {expected}"
                )
            for value, (name, kind) in zip(values, schema[parts[2]]):
                if not 0 <= value < (1 << FIELD_BITS[kind]):
                    raise TraceError(f"{path}:{line_number}: invalid {kind} bits for {name}")
            if tick < 0 or (parts[2] == "ball" and index != -1) or (parts[2] == "car" and index < 0):
                raise TraceError(f"{path}:{line_number}: invalid record key {key}")
            records[key] = values
        else:
            raise TraceError(f"{path}:{line_number}: unknown line type {parts[0]!r}")

    if not saw_schema_end:
        raise TraceError(f"{path}: missing end_schema")
    if not schema["ball"]:
        raise TraceError(f"{path}: empty ball schema")
    if not schema["car"]:
        raise TraceError(f"{path}: empty car schema")
    if (0, "ball", -1) not in records:
        raise TraceError(f"{path}: missing tick 0 ball record")
    return Trace(schema=schema, records=records)


def decode(bits: int, field_type: str):
    if field_type == "f32":
        return struct.unpack("<f", struct.pack("<I", bits & 0xFFFFFFFF))[0]
    if field_type == "bool":
        return bool(bits)
    if field_type in ("u32", "u64"):
        return bits
    return bits


def format_bits(bits: int, field_type: str) -> str:
    width = 16 if field_type == "u64" else 8
    if field_type == "f32":
        return f"0x{bits:0{width}x} ({decode(bits, field_type)!r})"
    if field_type == "bool":
        return f"0x{bits:08x} ({'true' if bits else 'false'})"
    return f"0x{bits:0{width}x} ({bits})"


@dataclass
class Comparison:
    reference_path: Path
    candidate_path: Path
    ok: bool
    records: int = 0
    whole_records_exact: int = 0
    first: Difference | None = None
    first_by_entity: dict[str, Difference] = field(default_factory=dict)
    field_counts: dict[str, int] = field(default_factory=dict)

    # Physical body-tick summary. A body-tick is exact when all pose and
    # motion fields match. This does not replace the all-field comparison.
    physical_records: int = 0
    physical_exact: int = 0
    physical_first: Difference | None = None
    physical_by_entity: dict[str, dict[str, int]] = field(default_factory=dict)
    stepped_physical_by_entity: dict[str, dict[str, int]] = field(default_factory=dict)

    # Tick 0 is the import stage. Later ticks are the stepping stage.
    tick0_records: int = 0
    tick0_exact: int = 0
    tick0_first: Difference | None = None
    tick0_field_counts: dict[str, int] = field(default_factory=dict)
    stepping_records: int = 0
    stepping_exact: int = 0
    stepping_first: Difference | None = None
    stepping_field_counts: dict[str, int] = field(default_factory=dict)

    error: str | None = None


def compare_traces(
    reference_path: Path,
    candidate_path: Path,
    expected_keys: set[tuple[int, str, int]] | None = None,
    reference_checks: Iterable[TraceCheck] = (),
    *,
    expected_field_types: dict[str, dict[str, str]] | None = None,
) -> Comparison:
    result = Comparison(reference_path=reference_path, candidate_path=candidate_path, ok=False)
    try:
        reference = parse_trace(reference_path)
        candidate = parse_trace(candidate_path)
    except TraceError as error:
        result.error = str(error)
        return result

    if reference.schema != candidate.schema:
        result.error = "schema mismatch between reference and candidate"
        return result
    if expected_field_types is not None:
        for entity, expected in expected_field_types.items():
            actual = dict(reference.schema[entity])
            if actual != expected:
                field = next(name for name in sorted(expected.keys() | actual.keys())
                             if expected.get(name) != actual.get(name))
                result.error = (
                    f"worker schema differs at {entity}.{field}: "
                    f"expected {expected.get(field, 'no field')}, got {actual.get(field, 'no field')}"
                )
                return result

    reference_keys = set(reference.records)
    candidate_keys = set(candidate.records)
    if expected_keys is not None:
        for role, keys in (("reference", reference_keys), ("candidate", candidate_keys)):
            missing = expected_keys - keys
            extra = keys - expected_keys
            if missing or extra:
                first = min(missing or extra)
                result.error = (
                    f"{role} trace does not cover the scenario: "
                    f"missing={len(missing)}, extra={len(extra)}, first key={first}"
                )
                return result
    missing_in_candidate = sorted(reference_keys - candidate_keys)
    extra_in_candidate = sorted(candidate_keys - reference_keys)
    if missing_in_candidate or extra_in_candidate:
        key = (missing_in_candidate or extra_in_candidate)[0]
        result.error = (
            "record set mismatch: "
            f"missing in candidate={len(missing_in_candidate)}, "
            f"extra in candidate={len(extra_in_candidate)}, first key={key}"
        )
        return result

    for check in reference_checks:
        key = (check.tick, check.entity, check.index)
        values = reference.records.get(key)
        for i, (name, kind) in enumerate(reference.schema[check.entity]):
            if values is not None and name == check.field and check.test(decode(values[i], kind)):
                break
        else:
            result.error = f"reference coverage check failed at {key}: {check.description} ({check.field})"
            return result

    entity_order = {"ball": 0, "car": 1}
    ordered_keys = sorted(
        reference_keys,
        key=lambda key: (key[0], entity_order.get(key[1], 99), key[2]),
    )

    result.records = len(ordered_keys)
    for key in ordered_keys:
        tick, entity, index = key
        fields = reference.schema[entity]
        reference_values = reference.records[key]
        candidate_values = candidate.records[key]
        record_mismatch = False
        record_physical_mismatch = False

        for field_index, (field_name, field_type) in enumerate(fields):
            reference_bits = reference_values[field_index]
            candidate_bits = candidate_values[field_index]
            if reference_bits == candidate_bits:
                continue

            record_mismatch = True
            result.field_counts[field_name] = result.field_counts.get(field_name, 0) + 1
            difference = Difference(
                tick=tick,
                entity=entity,
                index=index,
                field_name=field_name,
                field_type=field_type,
                reference=reference_bits,
                candidate=candidate_bits,
            )
            if result.first is None:
                result.first = difference
            if entity not in result.first_by_entity:
                result.first_by_entity[entity] = difference

            if field_name in PHYSICAL_FIELDS:
                record_physical_mismatch = True
                if result.physical_first is None:
                    result.physical_first = difference

            if tick == 0:
                result.tick0_field_counts[field_name] = (
                    result.tick0_field_counts.get(field_name, 0) + 1
                )
                if result.tick0_first is None:
                    result.tick0_first = difference
            else:
                result.stepping_field_counts[field_name] = (
                    result.stepping_field_counts.get(field_name, 0) + 1
                )
                if result.stepping_first is None:
                    result.stepping_first = difference

        if not record_mismatch:
            result.whole_records_exact += 1

        result.physical_records += 1
        entity_stats = result.physical_by_entity.setdefault(
            entity, {"exact": 0, "total": 0}
        )
        entity_stats["total"] += 1
        if not record_physical_mismatch:
            result.physical_exact += 1
            entity_stats["exact"] += 1

        if tick == 0:
            result.tick0_records += 1
            if not record_mismatch:
                result.tick0_exact += 1
        else:
            result.stepping_records += 1
            if not record_mismatch:
                result.stepping_exact += 1

            stepped_stats = result.stepped_physical_by_entity.setdefault(
                entity, {"exact": 0, "total": 0}
            )
            stepped_stats["total"] += 1
            if not record_physical_mismatch:
                stepped_stats["exact"] += 1

    result.ok = not result.field_counts
    return result


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as file:
        for chunk in iter(lambda: file.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _local_frames_u32(token: str) -> int:
    """Parse one unsigned decimal u32 token."""
    if not token.isascii() or not token.isdigit():
        raise ValueError(f"not an unsigned decimal u32: {token}")
    value = int(token, 10)
    if value > 0xFFFFFFFF:
        raise ValueError(f"u32 out of range: {token}")
    return value


def parse_local_frames_file(path: Path) -> list[dict]:
    """Validate and summarize the RSLOCAL text contract.

    The contract is whitespace separated. It starts with `RSLOCAL 1`, then a
    list of components, then `end`, then EOF. Each component line is
    `component FILENAME TRIANGLE_COUNT VERTEX_COUNT TX_BITS TY_BITS TZ_BITS`.
    Exactly `VERTEX_COUNT` triples of decimal u32 bits follow it.
    """
    try:
        tokens = path.read_text(encoding="utf-8").split()
    except OSError as error:
        raise ValueError(f"cannot read local frames file {path}: {error}") from error

    if len(tokens) < 2 or tokens[0] != "RSLOCAL" or tokens[1] != "1":
        raise ValueError(f"{path}: expected `RSLOCAL 1`")

    index = 2
    components: list[dict] = []
    while True:
        if index >= len(tokens):
            raise ValueError(f"{path}: missing `end`")
        if tokens[index] == "end":
            index += 1
            break
        if tokens[index] != "component":
            raise ValueError(
                f"{path}: expected `component` or `end`, got {tokens[index]!r}"
            )
        if index + 7 > len(tokens):
            raise ValueError(f"{path}: truncated component header")

        filename = tokens[index + 1]
        if not filename or Path(filename).name != filename or "\\" in filename:
            raise ValueError(f"{path}: component name is not a simple basename")
        triangle_count = _local_frames_u32(tokens[index + 2])
        vertex_count = _local_frames_u32(tokens[index + 3])
        translation_bits = [
            _local_frames_u32(tokens[index + 4]),
            _local_frames_u32(tokens[index + 5]),
            _local_frames_u32(tokens[index + 6]),
        ]
        index += 7

        value_count = vertex_count * 3
        if index + value_count > len(tokens):
            raise ValueError(
                f"{path}: component {filename} needs {value_count} vertex values"
            )
        for token in tokens[index : index + value_count]:
            _local_frames_u32(token)
        index += value_count

        components.append(
            {
                "filename": filename,
                "triangle_count": triangle_count,
                "vertex_count": vertex_count,
                "translation_bits": translation_bits,
            }
        )

    if index != len(tokens):
        raise ValueError(f"{path}: data after `end`")
    if len(components) != LOCAL_FRAMES_COMPONENTS:
        raise ValueError(
            f"{path}: expected {LOCAL_FRAMES_COMPONENTS} local goal components, "
            f"found {len(components)}"
        )
    names = [component["filename"] for component in components]
    if len(set(names)) != len(names):
        raise ValueError(f"{path}: duplicate component name")
    return components


def validate_local_frames_options(
    export_local_frames: bool, build_reference: bool, mesh_dir: Path | None
) -> None:
    """Check the opt-in local-frame export requirements."""
    if not export_local_frames:
        return
    if not build_reference:
        raise SystemExit("--export-local-frames requires --build-reference")
    if mesh_dir is None or not (mesh_dir / "soccar").is_dir():
        raise SystemExit(
            "--export-local-frames requires --mesh-dir with a soccar/ directory"
        )


def require_verified_pin_for_local_frames(
    export_local_frames: bool, pin: dict
) -> None:
    """Refuse an unpinned checkout for local-frame export."""
    if export_local_frames and not pin.get("verified", False):
        raise SystemExit(
            "--export-local-frames requires a verified pinned RocketGPU checkout"
        )


def export_local_frames(
    exporter: Path,
    mesh_dir: Path,
    out_path: Path,
    timeout: float,
) -> list[dict]:
    """Run the pinned exporter and validate its output contract."""
    if not exporter.is_file():
        raise RuntimeError(f"local-frame exporter not found: {exporter}")
    if not (mesh_dir / "soccar").is_dir():
        raise RuntimeError(f"mesh dir has no soccar/ directory: {mesh_dir}")

    out_path.parent.mkdir(parents=True, exist_ok=True)
    if out_path.exists():
        out_path.unlink()
    command = [
        str(exporter),
        "--mesh-dir",
        str(mesh_dir),
        "--out",
        str(out_path),
    ]
    print(f"[export] {' '.join(command)}", flush=True)
    completed = subprocess.run(
        command,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        timeout=timeout,
    )
    if completed.returncode != 0:
        raise RuntimeError(
            f"local-frame exporter failed with exit {completed.returncode}\n"
            f"stdout:\n{completed.stdout}\nstderr:\n{completed.stderr}"
        )
    if not out_path.is_file():
        raise RuntimeError(f"local-frame exporter did not write {out_path}")
    try:
        return parse_local_frames_file(out_path)
    except ValueError as error:
        raise RuntimeError(
            f"local-frame exporter wrote an invalid file: {out_path}: {error}"
        ) from error


def local_frames_metadata(
    path: Path,
    exporter: Path,
    pin: dict,
    mesh_dir: Path,
    components: list[dict],
) -> dict:
    """Build the manifest record for a generated local-frame file."""
    return {
        "path": str(path),
        "sha256": sha256_file(path),
        "generated": True,
        "exporter": str(exporter),
        "exporter_sha256": sha256_file(exporter) if exporter.is_file() else None,
        "reference_revision": pin.get("actual_revision"),
        "reference_revision_verified": bool(pin.get("verified", False)),
        "mesh_dir": str(mesh_dir),
        "components": components,
        "source_cmf_sha256": {
            component["filename"]: sha256_file(
                mesh_dir / "soccar" / component["filename"]
            )
            for component in components
        },
    }


def git_revision(path: Path) -> str | None:
    try:
        return subprocess.check_output(
            ["git", "-C", str(path), "rev-parse", "HEAD"],
            text=True,
            stderr=subprocess.DEVNULL,
        ).strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def find_default_mesh_dir(root: Path) -> tuple[Path, str] | None:
    """Find a mesh root and report where it came from.

    The environment sources are explicit local choices. The workspace path is
    a fallback. The runner records the chosen source in the manifest.
    """
    candidates: list[tuple[Path, str]] = []
    for env_name in ("ROCKETSIM_COLLISION_MESH_DIR", "ROCKETGPU_COLLISION_MESH_DIR"):
        env_value = os.environ.get(env_name)
        if env_value:
            candidates.append((Path(env_value), f"environment:{env_name}"))
    candidates.append((root / "collision_meshes", "workspace-default"))
    candidates.append((root.parent.parent / "collision_meshes", "parent-default"))
    for candidate, source in candidates:
        if (candidate / "soccar").is_dir():
            return candidate.resolve(), source
    return None


def tool_version(command: Sequence[str]) -> str | None:
    """Return the first line of a local tool version, or None."""
    try:
        output = subprocess.check_output(
            list(command),
            text=True,
            stderr=subprocess.DEVNULL,
        )
    except (OSError, subprocess.CalledProcessError):
        return None
    lines = output.strip().splitlines()
    return lines[0] if lines else None


def parse_rust_features(value: str | None) -> list[str]:
    """Split a comma-separated Cargo feature list.

    Empty items are removed. Repeated features keep their first position.
    """
    if not value:
        return []
    features: list[str] = []
    for item in value.split(","):
        name = item.strip()
        if name and name not in features:
            features.append(name)
    return features


def cargo_features(features: Sequence[str] = ()) -> list[str]:
    """Add the opt-in worker feature without duplicating caller features."""
    selected: list[str] = []
    for feature in (RUST_WORKER_FEATURE, *features):
        if feature and feature not in selected:
            selected.append(feature)
    return selected


def rust_build_command(
    target_dir: Path, features: Sequence[str] = ()
) -> list[str]:
    """Build the Cargo command for the Rust candidate.

    The worker feature is always present because the example has a required
    feature. An empty list adds no other features to the default build.
    """
    command = [
        "cargo",
        "build",
        "--locked",
        "--release",
        "-p",
        "rocketsim_test",
        "--example",
        "rocketgpu_parity",
        "--target-dir",
        str(target_dir),
    ]
    command.extend(["--features", ",".join(cargo_features(features))])
    return command


def rust_feature_metadata(
    features: Sequence[str] | None, verified_built: bool
) -> dict:
    """Describe the candidate feature selection and its provenance.

    The selected physics features are verified only when this tool built the
    binary. A supplied binary keeps the declared values but is not verified.
    The marker feature that enables the example is recorded separately.
    """
    return {
        "selected": list(features or []),
        "worker_feature": RUST_WORKER_FEATURE,
        "verified_built": verified_built,
        "provenance": (
            "built-with-selected-features"
            if verified_built
            else "declared-not-verified"
        ),
    }


def reference_pin_metadata(source: Path, allow_unpinned: bool) -> dict:
    """Record which reference source the runner checked."""
    actual = git_revision(source)
    tracked_clean = None
    if actual is not None:
        status = subprocess.run(
            ["git", "--no-optional-locks", "-C", str(source), "status", "--porcelain", "--untracked-files=no"],
            check=False,
            capture_output=True,
            text=True,
        )
        if status.returncode == 0:
            tracked_clean = not status.stdout
    return {
        "expected_revision": PINNED_REFERENCE_REVISION,
        "expected_version": PINNED_REFERENCE_VERSION,
        "actual_revision": actual,
        "tracked_clean": tracked_clean,
        "verified": actual == PINNED_REFERENCE_REVISION and tracked_clean is True,
        "allow_unpinned": allow_unpinned,
    }


def verify_reference_pin(pin: dict) -> None:
    """Require a clean reference checkout at the pinned revision."""
    if pin["verified"]:
        return
    message = (
        "reference checkout is not clean at the pinned RocketGPU revision\n"
        f"expected: {PINNED_REFERENCE_REVISION} ({PINNED_REFERENCE_VERSION})\n"
        f"actual:   {pin['actual_revision'] or 'not a git checkout'}\n"
        f"tracked files clean: {pin['tracked_clean']}"
    )
    if pin["allow_unpinned"]:
        print(f"[warn] {message}")
        return
    raise SystemExit(
        f"{message}\nUse --allow-unpinned-reference only for an intentional comparison."
    )


def build_rust_example(
    root: Path, target_dir: Path, features: Sequence[str] = ()
) -> Path:
    command = rust_build_command(target_dir, features)
    print(f"[build] {' '.join(command)}", flush=True)
    subprocess.run(command, cwd=root, check=True)
    return target_dir / "release" / "examples" / "rocketgpu_parity"


def build_reference(
    root: Path, source: Path, build_dir: Path, *, with_local_frames: bool = False,
) -> Path:
    configure = [
        "cmake",
        "-S",
        str(root / "tools" / "rocketgpu-parity"),
        "-B",
        str(build_dir),
        "-DCMAKE_BUILD_TYPE=Release",
        "-DROCKETGPU_PARITY_CPU_COMPARISON=OFF",
        f"-DROCKETGPU_SOURCE_DIR={source}",
    ]
    print(f"[build] {' '.join(configure)}", flush=True)
    subprocess.run(configure, check=True)
    build = [
        "cmake", "--build", str(build_dir), "-j", str(os.cpu_count() or 4),
        "--target", "rg_parity_reference",
    ]
    if with_local_frames:
        build.append(LOCAL_FRAMES_EXPORTER)
    print(f"[build] {' '.join(build)}", flush=True)
    subprocess.run(build, check=True)
    return build_dir / "rg_parity_reference"


def run_program(
    executable: Path,
    scenario_path: Path,
    trace_path: Path,
    mesh_dir: Path | None,
    timeout: float,
    *,
    extra_args: tuple[str, ...] = (),
) -> None:
    if trace_path.exists():
        trace_path.unlink()
    command = [
        str(executable),
        "--scenario",
        str(scenario_path),
        "--trace",
        str(trace_path),
    ]
    if mesh_dir is not None:
        command.extend(["--mesh-dir", str(mesh_dir)])
    command.extend(extra_args)

    env = os.environ.copy()
    env["ROCKETGPU_CPU_THREADS"] = "1"
    env["OMP_NUM_THREADS"] = "1"
    if mesh_dir is not None:
        env["ROCKETGPU_COLLISION_MESH_DIR"] = str(mesh_dir)

    completed = subprocess.run(
        command,
        env=env,
        cwd=str(executable.parent),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        timeout=timeout,
    )
    if completed.returncode != 0:
        raise RuntimeError(
            f"{executable} failed with exit {completed.returncode}\n"
            f"stdout:\n{completed.stdout}\nstderr:\n{completed.stderr}"
        )
    if not trace_path.is_file():
        raise RuntimeError(f"{executable} did not write {trace_path}")


@dataclass
class ScenarioRun:
    name: str
    scenario_path: Path
    reference_trace: Path
    candidate_trace: Path
    comparison: Comparison | None
    error: str | None = None
    group: str = ""


def write_scenario_files(
    scenarios: Iterable[Scenario],
    scenario_dir: Path,
    max_ticks: int,
) -> list[tuple[Scenario, Path]]:
    scenario_dir.mkdir(parents=True, exist_ok=True)
    written: list[tuple[Scenario, Path]] = []
    for scenario_id, scenario in enumerate(scenarios):
        path = scenario_dir / f"{scenario.name}.rgp"
        path.write_bytes(serialize_scenario(scenario, scenario_id, max_ticks))
        written.append((scenario, path))
    return written


def expected_record_keys(ticks: int, car_count: int) -> set[tuple[int, str, int]]:
    entities = [("ball", -1), *(("car", i) for i in range(car_count))]
    return {(tick, entity, index) for tick in range(ticks + 1) for entity, index in entities}


def run_scenarios(
    scenarios: list[tuple[Scenario, Path]],
    reference_bin: Path,
    candidate_bin: Path,
    mesh_dir: Path | None,
    output_dir: Path,
    timeout: float,
    max_ticks: int,
    *,
    candidate_args: tuple[str, ...] = (),
) -> list[ScenarioRun]:
    return run_candidates(
        scenarios, reference_bin, {"candidate": candidate_bin}, mesh_dir,
        output_dir, timeout, max_ticks, candidate_args=candidate_args,
        expected_field_types=WORKER_FIELD_TYPES,
    )["candidate"]


def run_candidates(
    scenarios: list[tuple[Scenario, Path]],
    reference_bin: Path,
    candidate_bins: dict[str, Path],
    mesh_dir: Path | None,
    output_dir: Path,
    timeout: float,
    max_ticks: int,
    *,
    candidate_args: tuple[str, ...] = (),
    expected_field_types: dict[str, dict[str, str]] | None = None,
) -> dict[str, list[ScenarioRun]]:
    reference_dir = output_dir / "reference"
    reference_dir.mkdir(parents=True, exist_ok=True)
    runs: dict[str, list[ScenarioRun]] = {label: [] for label in candidate_bins}
    for label in candidate_bins:
        (output_dir / label).mkdir(parents=True, exist_ok=True)

    for scenario, scenario_path in scenarios:
        name = scenario.name
        reference_trace = reference_dir / f"{name}.trace"
        ticks = min(scenario.ticks, max_ticks)
        keys = expected_record_keys(ticks, len(scenario.cars))
        checks = tuple(check for check in scenario.checks if check.tick <= ticks)

        reference_error = None
        try:
            print(f"[run] {name}: RocketGPU reference", flush=True)
            run_program(reference_bin, scenario_path, reference_trace, mesh_dir, timeout)
        except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
            reference_error = str(error)

        for label, candidate_bin in candidate_bins.items():
            candidate_trace = output_dir / label / f"{name}.trace"
            run = ScenarioRun(
                name, scenario_path, reference_trace, candidate_trace, None, group=scenario.group,
            )
            runs[label].append(run)
            if reference_error is not None:
                run.error = reference_error
                continue

            try:
                print(f"[run] {name}: RocketSim {label}", flush=True)
                run_program(
                    candidate_bin, scenario_path, candidate_trace, mesh_dir,
                    timeout, extra_args=candidate_args,
                )
                run.comparison = compare_traces(
                    reference_trace, candidate_trace, keys, checks,
                    expected_field_types=expected_field_types,
                )
            except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
                run.error = str(error)

    return runs


def difference_to_dict(difference: Difference | None) -> dict | None:
    if difference is None:
        return None
    return {
        "tick": difference.tick,
        "entity": difference.entity,
        "index": difference.index,
        "field": difference.field_name,
        "type": difference.field_type,
        "reference_bits": difference.reference,
        "candidate_bits": difference.candidate,
    }


def stage_text(exact: int, total: int) -> str:
    return "exact" if exact == total else "MISMATCH"


def print_difference(prefix: str, difference: Difference) -> None:
    print(
        f"{prefix}: tick {difference.tick} {difference.entity} "
        f"{difference.index} field {difference.field_name} "
        f"({difference.field_type})"
    )
    print(f"      reference {format_bits(difference.reference, difference.field_type)}")
    print(f"      candidate {format_bits(difference.candidate, difference.field_type)}")


def print_comparison(name: str, comparison: Comparison | None, error: str | None) -> None:
    if error is not None:
        print(f"[scenario] {name}: ERROR")
        for line in error.splitlines():
            print(f"    {line}")
        return

    assert comparison is not None
    if comparison.error is not None:
        print(f"[scenario] {name}: ERROR")
        print(f"    {comparison.error}")
        return

    print(f"[scenario] {name}: {'exact' if comparison.ok else 'MISMATCH'}")
    print(
        f"    whole scenario: {stage_text(comparison.whole_records_exact, comparison.records)} "
        f"({comparison.whole_records_exact}/{comparison.records} records exact)"
    )
    by_entity = ", ".join(
        f"{entity} {stats['exact']}/{stats['total']}"
        for entity, stats in sorted(comparison.physical_by_entity.items())
    )
    suffix = f" ({by_entity})" if by_entity else ""
    print(
        f"    physical body-ticks: "
        f"{stage_text(comparison.physical_exact, comparison.physical_records)} "
        f"({comparison.physical_exact}/{comparison.physical_records} exact){suffix}"
    )
    print(
        f"    tick 0 import: {stage_text(comparison.tick0_exact, comparison.tick0_records)} "
        f"({comparison.tick0_exact}/{comparison.tick0_records} records exact)"
    )
    if comparison.tick0_first is not None:
        print_difference("      first tick 0 difference", comparison.tick0_first)
    print(
        f"    stepping: {stage_text(comparison.stepping_exact, comparison.stepping_records)} "
        f"({comparison.stepping_exact}/{comparison.stepping_records} records exact)"
    )
    if comparison.stepping_first is not None:
        print_difference("      first stepping difference", comparison.stepping_first)

    if comparison.ok:
        return

    first = comparison.first
    assert first is not None
    print_difference("    first difference", first)
    if (
        comparison.physical_first is not None
        and comparison.physical_first is not first
    ):
        print_difference("    first physical difference", comparison.physical_first)
    for entity, difference in sorted(comparison.first_by_entity.items()):
        if difference is first:
            continue
        print_difference(f"    first {entity} difference", difference)
    fields = sorted(comparison.field_counts.items())
    summary = ", ".join(f"{field_name}={count}" for field_name, count in fields)
    print(f"    all-state mismatched fields: {summary}")


def aggregate_runs(runs: list[ScenarioRun]) -> dict:
    aggregate = {
        "records": 0,
        "whole_exact": 0,
        "physical_exact": 0,
        "physical_records": 0,
        "physical_by_entity": {},
        "tick0_exact": 0,
        "tick0_records": 0,
        "stepping_exact": 0,
        "stepping_records": 0,
        "scenarios_exact": 0,
        "scenarios_mismatched": 0,
        "scenarios_errors": 0,
    }
    for run in runs:
        comparison = run.comparison
        if run.error is not None or comparison is None or comparison.error is not None:
            aggregate["scenarios_errors"] += 1
            continue
        if comparison.ok:
            aggregate["scenarios_exact"] += 1
        else:
            aggregate["scenarios_mismatched"] += 1
        aggregate["records"] += comparison.records
        aggregate["whole_exact"] += comparison.whole_records_exact
        aggregate["physical_exact"] += comparison.physical_exact
        aggregate["physical_records"] += comparison.physical_records
        aggregate["tick0_exact"] += comparison.tick0_exact
        aggregate["tick0_records"] += comparison.tick0_records
        aggregate["stepping_exact"] += comparison.stepping_exact
        aggregate["stepping_records"] += comparison.stepping_records
        for entity, stats in comparison.physical_by_entity.items():
            entity_total = aggregate["physical_by_entity"].setdefault(
                entity, {"exact": 0, "total": 0}
            )
            entity_total["exact"] += stats["exact"]
            entity_total["total"] += stats["total"]
    return aggregate


def print_aggregate(runs: list[ScenarioRun]) -> None:
    aggregate = aggregate_runs(runs)
    by_entity = ", ".join(
        f"{entity} {stats['exact']}/{stats['total']}"
        for entity, stats in sorted(aggregate["physical_by_entity"].items())
    )
    physical_suffix = f" ({by_entity})" if by_entity else ""
    print(
        "Aggregate: whole records "
        f"{aggregate['whole_exact']}/{aggregate['records']} exact; "
        f"physical body-ticks {aggregate['physical_exact']}/{aggregate['physical_records']} "
        f"exact{physical_suffix}; tick 0 import "
        f"{aggregate['tick0_exact']}/{aggregate['tick0_records']} exact; stepping "
        f"{aggregate['stepping_exact']}/{aggregate['stepping_records']} exact"
    )


def bit_score(exact: int, total: int) -> str:
    """Format an exact-count score. Return n/a when there is no count."""
    if not total:
        return "n/a"
    return f"{100 * exact / total:.2f}% ({exact:,}/{total:,})"


def car_tick_score(runs: list[ScenarioRun], names: set[str]) -> str:
    """Score stepped car body-ticks for the named scenarios."""
    by_name = {run.name: run for run in runs}
    exact = 0
    total = 0
    for name in names:
        run = by_name.get(name)
        if (
            run is None
            or run.error is not None
            or run.comparison is None
            or run.comparison.error is not None
        ):
            return "incomplete"
        stats = run.comparison.stepped_physical_by_entity.get("car")
        if stats is not None:
            exact += stats["exact"]
            total += stats["total"]
    return bit_score(exact, total)


def car_tick_score_rows(
    scenarios: list[Scenario], runs: list[ScenarioRun]
) -> list[tuple[str, str]]:
    """Score stepped car ticks for the all, mesh, and probe scopes."""
    mesh_scenarios = [scenario for scenario in scenarios if scenario.exercises_mesh_contact]
    scopes = (
        ("All scenarios", {scenario.name for scenario in scenarios}),
        ("Mesh scenarios", {scenario.name for scenario in mesh_scenarios}),
        (
            "Fresh one-tick mesh probes",
            {scenario.name for scenario in mesh_scenarios if scenario.ticks == 1},
        ),
    )
    return [(scope, car_tick_score(runs, names)) for scope, names in scopes]


def group_score_rows(runs: list[ScenarioRun]) -> list[tuple[str, int, int, int, str]]:
    groups: dict[str, list[ScenarioRun]] = {}
    for run in runs:
        if run.group:
            groups.setdefault(run.group, []).append(run)

    rows = []
    for group, members in groups.items():
        summary = aggregate_runs(members)
        errors = summary["scenarios_errors"]
        score = "incomplete" if errors else bit_score(summary["whole_exact"], summary["records"])
        rows.append((group, len(members), summary["scenarios_exact"], errors, score))
    return rows


def overall_exit_code(runs: list[ScenarioRun], allow_mismatch: bool) -> int:
    for run in runs:
        if run.error or run.comparison is None or run.comparison.error:
            return 1
        if not run.comparison.ok and not allow_mismatch:
            return 1
    return 0


def write_report(
    path: Path,
    command: str,
    reference_bin: Path,
    candidate_bin: Path,
    scenarios: list[Scenario],
    runs: list[ScenarioRun],
    *,
    local_frames: dict | None = None,
) -> None:
    exact = sum(1 for run in runs if run.comparison is not None and run.comparison.ok)
    mismatched = sum(
        1
        for run in runs
        if run.comparison is not None
        and not run.comparison.ok
        and run.comparison.error is None
    )
    errored = len(runs) - exact - mismatched
    tick0_all_exact = bool(runs) and all(
        run.error is None
        and run.comparison is not None
        and run.comparison.error is None
        and run.comparison.tick0_records > 0
        and run.comparison.tick0_exact == run.comparison.tick0_records
        for run in runs
    )
    aggregate = aggregate_runs(runs)
    scores = car_tick_score_rows(scenarios, runs)
    unsupported_names = {
        scenario.name for scenario in scenarios if is_unsupported_parity(scenario)
    }
    by_entity_agg = ", ".join(
        f"{entity} {stats['exact']}/{stats['total']}"
        for entity, stats in sorted(aggregate["physical_by_entity"].items())
    )
    physical_agg = (
        f"{aggregate['physical_exact']}/{aggregate['physical_records']}"
        f" ({by_entity_agg})"
        if by_entity_agg
        else f"{aggregate['physical_exact']}/{aggregate['physical_records']}"
    )

    lines = [
        "# Baseline report",
        "",
        "Command:",
        "",
        "```sh",
        command,
        "```",
        "",
        f"Reference binary: `{reference_bin}`",
        f"Candidate binary: `{candidate_bin}`",
        "",
        f"Summary: {len(runs)} scenarios, {exact} exact, "
        f"{mismatched} mismatched, {errored} errors.",
        "",
        f"Aggregate: whole records {aggregate['whole_exact']}/{aggregate['records']} exact; "
        f"physical body-ticks {physical_agg} exact; "
        f"tick 0 import {aggregate['tick0_exact']}/{aggregate['tick0_records']} exact; "
        f"stepping {aggregate['stepping_exact']}/{aggregate['stepping_records']} exact.",
        "",
        "Tick 0 import exact in every scenario: "
        + ("yes" if tick0_all_exact else "no"),
        "",
        "## Exact results by group",
        "",
        "| Group | Exact scenarios | Errors | All-field exact records |",
        "| --- | ---: | ---: | ---: |",
        *(f"| {group} | {exact}/{count} | {errors} | {score} |"
          for group, count, exact, errors, score in group_score_rows(runs)),
        "",
        "## Bit-perfect car physics",
        "",
        "A car tick counts as bit-perfect only when all 18 position, rotation,",
        "linear velocity, and angular velocity values match. The score excludes",
        "the ball and the tick 0 import. Each stepped car tick has equal weight.",
        "",
        "| Scope | Bit-perfect car ticks |",
        "| --- | ---: |",
        *(f"| {scope} | {score} |" for scope, score in scores),
        "",
        "The mesh score includes all steps in those cases, not just contact",
        "ticks. Earlier differences, including differences on import, can affect",
        "later steps. The fresh probes each step a new arena once near impact.",
        "",
    ]
    if unsupported_names:
        lines.extend(
            [
                "## Snowday diagnostics",
                "",
                "RocketGPU is accurate for Soccar and Heatseeker. The harness does",
                "not treat Snowday as supported parity. These cases ran only because",
                "`--snowday-diagnostics` was set. The comparison stays strict. A",
                "mismatch is a real difference, not an accepted result.",
                "",
            ]
        )
    lines.extend(
        [
            "## Per-scenario results",
            "",
            "| Scenario | Scope | Whole exact | Physical body-ticks | Tick 0 import | First car difference | First ball difference |",
            "| --- | --- | --- | --- | --- | --- | --- |",
        ]
    )

    for run in runs:
        scope = "unsupported" if run.name in unsupported_names else "supported"
        if run.error is not None or run.comparison is None:
            lines.append(
                f"| `{run.name}` | {scope} | ERROR | - | - | - | - |"
            )
            continue
        comparison = run.comparison
        if comparison.error is not None:
            lines.append(f"| `{run.name}` | {scope} | ERROR | - | - | - | - |")
            continue
        by_entity = ", ".join(
            f"{entity} {stats['exact']}/{stats['total']}"
            for entity, stats in sorted(comparison.physical_by_entity.items())
        )
        physical = (
            f"{comparison.physical_exact}/{comparison.physical_records}"
            f" ({by_entity})"
            if by_entity
            else f"{comparison.physical_exact}/{comparison.physical_records}"
        )

        def first_text(difference: Difference | None) -> str:
            if difference is None:
                return "none"
            return f"tick {difference.tick} `{difference.field_name}`"

        lines.append(
            f"| `{run.name}` | {scope} | {comparison.whole_records_exact}/{comparison.records} "
            f"| {physical} "
            f"| {comparison.tick0_exact}/{comparison.tick0_records} "
            f"| {first_text(comparison.first_by_entity.get('car'))} "
            f"| {first_text(comparison.first_by_entity.get('ball'))} |"
        )

    lines.extend(
        [
            "",
            "The physical body-tick column is a summary. The all-state comparison",
            "still includes every field.",
            "",
        ]
    )
    if local_frames is not None:
        lines.extend(
            [
                "## Local frames",
                "",
                "Generated by the pinned exporter.",
                "",
                f"- File: `{local_frames['path']}`",
                f"- SHA-256: `{local_frames['sha256']}`",
                f"- Exporter: `{local_frames['exporter']}`",
                f"- Exporter SHA-256: `{local_frames['exporter_sha256']}`",
                f"- Reference revision: `{local_frames['reference_revision']}`",
                f"- Goal components: {len(local_frames['components'])}",
                "",
                "Input Soccar CMF digests are in `manifest.json` under",
                "`soccar_mesh_sha256`.",
                "",
            ]
        )
    path.write_text("\n".join(lines), encoding="utf-8")


def write_manifest(
    path: Path,
    command: str,
    root: Path,
    reference_source: Path,
    reference_bin: Path,
    candidate_bin: Path,
    mesh_dir: Path | None,
    candidate_source: Path,
    candidate_revision: str | None,
    runs: list[ScenarioRun],
    allow_mismatch: bool,
    rust_features: Sequence[str] | None = None,
    rust_features_verified: bool = False,
    reference_pin: dict | None = None,
    mesh_dir_source: str | None = None,
    local_frames: dict | None = None,
    snowday_diagnostics: bool = False,
) -> None:
    scenarios = []
    for run in runs:
        entry = {
            "name": run.name,
            "group": run.group,
            "parity_scope": (
                "unsupported"
                if run.group == SNOWDAY_DIAGNOSTICS_GROUP
                else "supported"
            ),
            "scenario_sha256": sha256_file(run.scenario_path),
            "reference_trace_sha256": (
                sha256_file(run.reference_trace) if run.reference_trace.is_file() else None
            ),
            "candidate_trace_sha256": (
                sha256_file(run.candidate_trace) if run.candidate_trace.is_file() else None
            ),
        }
        if run.error is not None:
            entry["error"] = run.error
        elif run.comparison is not None:
            entry["comparison"] = {
                "ok": run.comparison.ok,
                "error": run.comparison.error,
                "records": run.comparison.records,
                "whole_records_exact": run.comparison.whole_records_exact,
                "first": difference_to_dict(run.comparison.first),
                "first_by_entity": {
                    entity: difference_to_dict(difference)
                    for entity, difference in run.comparison.first_by_entity.items()
                },
                "field_counts": run.comparison.field_counts,
                "physical_body_ticks": {
                    "exact": run.comparison.physical_exact,
                    "total": run.comparison.physical_records,
                    "first": difference_to_dict(run.comparison.physical_first),
                    "by_entity": run.comparison.physical_by_entity,
                    "stepped_by_entity": run.comparison.stepped_physical_by_entity,
                },
                "tick0_import": {
                    "exact": run.comparison.tick0_exact,
                    "total": run.comparison.tick0_records,
                    "first": difference_to_dict(run.comparison.tick0_first),
                    "field_counts": run.comparison.tick0_field_counts,
                },
                "stepping": {
                    "exact": run.comparison.stepping_exact,
                    "total": run.comparison.stepping_records,
                    "first": difference_to_dict(run.comparison.stepping_first),
                    "field_counts": run.comparison.stepping_field_counts,
                },
            }
        scenarios.append(entry)

    manifest = {
        "format": "rocketsim-rocketgpu-output-parity",
        "format_version": 1,
        "captured_at_unix": int(time.time()),
        "command": command,
        "allow_mismatch": allow_mismatch,
        "snowday_diagnostics": bool(snowday_diagnostics),
        "rocketsim_worktree": str(root),
        "rocketsim_revision": git_revision(root),
        "rocketgpu_source": str(reference_source),
        "rocketgpu_revision": git_revision(reference_source),
        "rocketgpu_pin": (
            reference_pin
            if reference_pin is not None
            else reference_pin_metadata(reference_source, False)
        ),
        "reference_binary": str(reference_bin),
        "reference_binary_sha256": (
            sha256_file(reference_bin) if reference_bin.is_file() else None
        ),
        "candidate_binary": str(candidate_bin),
        "candidate_binary_sha256": (
            sha256_file(candidate_bin) if candidate_bin.is_file() else None
        ),
        "candidate_source": str(candidate_source),
        "candidate_revision": candidate_revision,
        "candidate_features": rust_feature_metadata(
            rust_features, rust_features_verified
        ),
        "candidate_worker": {
            "example": "rocketsim_test/examples/rocketgpu_parity.rs",
            "required_feature": RUST_WORKER_FEATURE,
            "build_command": " ".join(
                rust_build_command(Path("<target-dir>"), rust_features or [])
            ),
        },
        "toolchain": {
            "cargo": tool_version(["cargo", "--version"]),
            "rustc": tool_version(["rustc", "--version"]),
            "cmake": tool_version(["cmake", "--version"]),
            "cxx": tool_version(["c++", "--version"]),
        },
        "mesh_dir": str(mesh_dir) if mesh_dir is not None else None,
        "mesh_dir_source": mesh_dir_source,
        "soccar_mesh_sha256": (
            {p.name: sha256_file(p) for p in sorted((mesh_dir / "soccar").glob("*.cmf"))}
            if mesh_dir is not None else {}
        ),
        "scenarios": scenarios,
    }
    if local_frames is not None:
        manifest["local_frames"] = local_frames
    path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")


def is_unsupported_parity(scenario: Scenario) -> bool:
    """Return true when a scenario is outside the supported parity scope."""
    return scenario.mode == mode_cases.SNOWDAY


def suite_scenarios(
    *, extended: bool, comprehensive: bool, snowday_diagnostics: bool = False
) -> list[Scenario]:
    groups = [("Smoke", scenario_definitions)]
    if extended or comprehensive:
        groups.append(("Extended", extended_scenario_definitions))
    if comprehensive:
        groups.extend((
            ("Ball contacts", ball_cases.scenarios),
            ("Car states and controls", car_cases.scenarios),
            ("Interactions and seeded runs", interaction_cases.scenarios),
            ("Heatseeker", mode_cases.heatseeker_scenarios),
        ))
    if snowday_diagnostics:
        groups.append((SNOWDAY_DIAGNOSTICS_GROUP, mode_cases.snowday_diagnostics))

    scenarios = []
    for group, make_scenarios in groups:
        for scenario in make_scenarios():
            scenario.group = group
            scenarios.append(scenario)
    return scenarios


def selected_scenarios(
    names: list[str] | None,
    mesh_dir: Path | None,
    skip_missing_soccar: bool,
    *,
    extended: bool = False,
    comprehensive: bool = False,
    snowday_diagnostics: bool = False,
) -> list[Scenario]:
    all_scenarios = suite_scenarios(
        extended=extended,
        comprehensive=comprehensive,
        snowday_diagnostics=snowday_diagnostics,
    )
    if names:
        wanted = set(names)
        unknown = wanted - {scenario.name for scenario in all_scenarios}
        if unknown:
            raise SystemExit(f"unknown scenario(s): {', '.join(sorted(unknown))}")
        all_scenarios = [s for s in all_scenarios if s.name in wanted]

    if (
        skip_missing_soccar
        and any(s.mode != 1 for s in all_scenarios)
        and not (mesh_dir and (mesh_dir / "soccar").is_dir())
    ):
        if names or comprehensive:
            raise SystemExit("selected scenarios need Soccar collision meshes; pass --mesh-dir")
        print("[warn] Soccar collision meshes not found; skipping Soccar scenarios")
        all_scenarios = [s for s in all_scenarios if s.mode == 1]

    return all_scenarios


def validate_tick_budget(scenarios: list[Scenario], max_ticks: int, comprehensive: bool) -> None:
    if not comprehensive or not scenarios:
        return
    required = max(scenario.ticks for scenario in scenarios)
    if max_ticks < required:
        raise SystemExit(
            f"--comprehensive needs --max-ticks of at least {required} "
            "for the selected scenarios; it does not truncate cases"
        )


def add_suite_arguments(parser: argparse.ArgumentParser) -> None:
    tier = parser.add_mutually_exclusive_group()
    tier.add_argument("--extended", action="store_true", help="include the extended parity cases")
    tier.add_argument(
        "--comprehensive", action="store_true",
        help="include all extended, ball, controls, interaction, and extra-mode cases",
    )
    parser.add_argument(
        "--snowday-diagnostics", action="store_true",
        help="also run the Snowday diagnostics; Snowday is outside the supported "
        "parity scope and the comparison stays strict",
    )


def add_common_arguments(
    parser: argparse.ArgumentParser, *, local_frames: bool = False
) -> None:
    parser.add_argument("--scenario", action="append", metavar="NAME")
    add_suite_arguments(parser)
    parser.add_argument("--max-ticks", type=int, default=1200)
    parser.add_argument("--timeout", type=float, default=120.0)
    parser.add_argument("--mesh-dir", type=Path)
    parser.add_argument("--reference-source", type=Path)
    parser.add_argument("--reference-bin", type=Path)
    parser.add_argument("--rust-bin", type=Path)
    parser.add_argument(
        "--candidate-source",
        type=Path,
        help="source tree that produced --rust-bin (recorded in the manifest)",
    )
    parser.add_argument(
        "--candidate-revision",
        help="revision label for the candidate source (recorded in the manifest)",
    )
    parser.add_argument("--reference-build-dir", type=Path)
    parser.add_argument("--rust-target-dir", type=Path)
    parser.add_argument("--build-reference", action="store_true")
    parser.add_argument("--no-build-rust", action="store_true")
    parser.add_argument(
        "--rust-features",
        metavar="FEATURES",
        help="comma-separated Cargo features for a tool-built Rust candidate "
        "(default: no extra features). With --no-build-rust, the "
        "values are recorded as declared but not verified.",
    )
    parser.add_argument(
        "--require-soccar",
        action="store_true",
        help="fail instead of skipping Soccar scenarios when meshes are missing",
    )
    parser.add_argument(
        "--allow-unpinned-reference",
        action="store_true",
        help="run against a RocketGPU checkout that differs from the pinned revision",
    )
    if local_frames:
        goal_frames = parser.add_mutually_exclusive_group()
        goal_frames.add_argument(
            "--match-reference-goal-order",
            action="store_true",
            help="match the pinned loader's goal vertex order using the built-in frames",
        )
        goal_frames.add_argument(
            "--export-local-frames",
            action="store_true",
            help="build the pinned exporter and pass exact goal local frames to the candidate",
        )


def resolve_paths(args, root: Path) -> dict[str, object]:
    """Resolve explicit paths and record where fallback paths came from."""
    default_out = root / "target" / "rocketgpu-parity"
    default_reference_source = Path(
        os.environ.get("ROCKETGPU_SOURCE_DIR", str(root.parent / "RocketGPU"))
    )
    reference_source = (args.reference_source or default_reference_source).resolve()
    reference_build_dir = (
        args.reference_build_dir or default_out / "reference-build"
    ).resolve()
    rust_target_dir = (args.rust_target_dir or default_out / "rust-target").resolve()
    reference_bin = (
        args.reference_bin or reference_build_dir / "rg_parity_reference"
    ).resolve()
    rust_bin = (args.rust_bin or rust_target_dir / "release/examples/rocketgpu_parity").resolve()
    if args.mesh_dir:
        mesh_dir = args.mesh_dir.resolve()
        mesh_dir_source = "argument"
    else:
        found_mesh_dir = find_default_mesh_dir(root)
        if found_mesh_dir is None:
            mesh_dir = None
            mesh_dir_source = "not-found"
        else:
            mesh_dir, mesh_dir_source = found_mesh_dir
    validate_local_frames_options(
        getattr(args, "export_local_frames", False),
        getattr(args, "build_reference", False),
        mesh_dir,
    )
    candidate_source = (args.candidate_source or root).resolve()
    candidate_revision = args.candidate_revision or git_revision(candidate_source)
    # The marker feature enables the example build. It is not a physics
    # selection, so keep it out of the recorded candidate features.
    rust_features = [
        feature
        for feature in parse_rust_features(getattr(args, "rust_features", None))
        if feature != RUST_WORKER_FEATURE
    ]
    return {
        "reference_source": reference_source,
        "reference_build_dir": reference_build_dir,
        "rust_target_dir": rust_target_dir,
        "reference_bin": reference_bin,
        "rust_bin": rust_bin,
        "mesh_dir": mesh_dir,
        "mesh_dir_source": mesh_dir_source,
        "candidate_source": candidate_source,
        "candidate_revision": candidate_revision,
        "rust_features": rust_features,
        "rust_features_verified": False,
        "allow_unpinned_reference": args.allow_unpinned_reference,
        "local_frames_metadata": None,
        "local_frames_exporter": None,
    }


def baseline_reference_revision(baseline_dir: Path) -> str | None:
    """Read the RocketGPU revision from a saved baseline manifest."""
    manifest_path = baseline_dir / "manifest.json"
    if not manifest_path.is_file():
        return None
    try:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    pin = manifest.get("rocketgpu_pin") or {}
    return pin.get("actual_revision") or manifest.get("rocketgpu_revision")


def check_baseline_revision(
    baseline_dir: Path, allow_unpinned: bool
) -> None:
    """Refuse a baseline captured with a different reference revision."""
    revision = baseline_reference_revision(baseline_dir)
    if revision is None:
        print(
            f"[warn] baseline manifest has no RocketGPU revision: {baseline_dir}"
        )
        return
    if revision == PINNED_REFERENCE_REVISION:
        return
    if allow_unpinned:
        print(
            f"[warn] baseline reference revision {revision} differs from "
            f"pin {PINNED_REFERENCE_REVISION}; --allow-unpinned-reference is set"
        )
        return
    raise SystemExit(
        "baseline was captured with a different RocketGPU revision\n"
        f"expected: {PINNED_REFERENCE_REVISION} ({PINNED_REFERENCE_VERSION})\n"
        f"baseline: {revision}\n"
        "Use --allow-unpinned-reference only for an intentional comparison."
    )


def prepare_binaries(args, root: Path, paths: dict) -> None:
    reference_source: Path = paths["reference_source"]
    allow_unpinned = bool(paths["allow_unpinned_reference"])
    pin = reference_pin_metadata(reference_source, allow_unpinned)
    paths["reference_pin"] = pin
    pin["binary_provenance"] = "built-from-checkout" if args.build_reference else "supplied"
    with_local_frames = getattr(args, "export_local_frames", False)
    require_verified_pin_for_local_frames(with_local_frames, pin)

    if args.build_reference:
        verify_reference_pin(pin)
        paths["reference_bin"] = build_reference(
            root, paths["reference_source"], paths["reference_build_dir"],
            with_local_frames=with_local_frames,
        )
        if with_local_frames:
            exporter = paths["reference_build_dir"] / LOCAL_FRAMES_EXPORTER
            if not exporter.is_file():
                raise SystemExit(f"local-frame exporter not found: {exporter}")
            paths["local_frames_exporter"] = exporter
    else:
        print("[warn] supplied reference binary; the checkout pin does not verify this binary")
    if not paths["reference_bin"].is_file():
        raise SystemExit(
            "reference binary not found: "
            f"{paths['reference_bin']}\n"
            "Build it with --build-reference or pass --reference-bin."
        )

    if args.no_build_rust:
        if not paths["rust_bin"].is_file():
            raise SystemExit(f"candidate binary not found: {paths['rust_bin']}")
    else:
        paths["rust_bin"] = build_rust_example(
            root, paths["rust_target_dir"], paths["rust_features"]
        )
        paths["rust_features_verified"] = True


def execute(
    args, out_dir: Path, root: Path, *, replace_capture: bool = False,
) -> tuple[list[ScenarioRun], dict, list[Scenario]]:
    paths = resolve_paths(args, root)

    soccar_available = bool(
        paths["mesh_dir"] and (paths["mesh_dir"] / "soccar").is_dir()
    )
    match_goal_order = getattr(args, "match_reference_goal_order", False)
    if (args.require_soccar or match_goal_order) and not soccar_available:
        raise SystemExit("Soccar collision meshes not found; cannot run Soccar scenarios")
    scenarios = selected_scenarios(
        args.scenario, paths["mesh_dir"], True,
        extended=args.extended, comprehensive=args.comprehensive,
        snowday_diagnostics=getattr(args, "snowday_diagnostics", False),
    )
    if not scenarios:
        raise SystemExit("no scenarios selected")
    validate_tick_budget(scenarios, args.max_ticks, args.comprehensive)
    if any(is_unsupported_parity(scenario) for scenario in scenarios):
        print(
            "[warn] Snowday is outside the supported parity scope. "
            "RocketGPU is accurate for Soccar and Heatseeker. "
            "Snowday diagnostics stay strict; mismatches are not accepted."
        )
    if replace_capture:
        shutil.rmtree(out_dir)
    prepare_binaries(args, root, paths)

    out_dir.mkdir(parents=True, exist_ok=True)
    candidate_args = ()
    if match_goal_order:
        candidate_args = ("--match-reference-goal-order",)
        print("[info] candidate uses the pinned goal vertex order from built-in frames")
    elif getattr(args, "export_local_frames", False):
        local_frames_path = out_dir / LOCAL_FRAMES_FILENAME
        components = export_local_frames(
            paths["local_frames_exporter"],
            paths["mesh_dir"],
            local_frames_path,
            args.timeout,
        )
        candidate_args = ("--local-frames", str(local_frames_path))
        paths["local_frames_metadata"] = local_frames_metadata(
            local_frames_path,
            paths["local_frames_exporter"],
            paths["reference_pin"],
            paths["mesh_dir"],
            components,
        )
        metadata = paths["local_frames_metadata"]
        print(
            f"[info] local frames: {local_frames_path} "
            f"(sha256 {metadata['sha256']}, "
            f"exporter sha256 {metadata['exporter_sha256']}, "
            f"reference {metadata['reference_revision']})",
            flush=True,
        )

    scenario_dir = out_dir / "scenarios"
    written = write_scenario_files(scenarios, scenario_dir, args.max_ticks)

    pin = paths["reference_pin"]
    print(f"[info] RocketSim worktree: {root}")
    print(
        f"[info] RocketGPU source: {paths['reference_source']} "
        f"(revision {pin['actual_revision'] or 'unknown'})"
    )
    print(
        f"[info] mesh dir: {paths['mesh_dir']} "
        f"(source: {paths['mesh_dir_source']})"
    )
    print(f"[info] Rust worker feature: {RUST_WORKER_FEATURE}")
    if paths["mesh_dir_source"] in ("workspace-default", "parent-default"):
        print(
            "[warn] mesh dir was auto-detected; pass --mesh-dir for an "
            "explicit reproducible path"
        )
    for scenario, path in written:
        mode_text = MODE_NAMES[scenario.mode]
        if is_unsupported_parity(scenario):
            mode_text += " (unsupported)"
        print(
            f"[scenario] {scenario.name}: mode={mode_text} "
            f"ticks={min(scenario.ticks, args.max_ticks)} "
            f"cars={len(scenario.cars)} controls={scenario.controls(0, 0) if scenario.cars else 'n/a'}"
        )
        print(f"[scenario]   file: {path}")

    runs = run_scenarios(
        written,
        paths["reference_bin"],
        paths["rust_bin"],
        paths["mesh_dir"],
        out_dir,
        args.timeout,
        args.max_ticks,
        candidate_args=candidate_args,
    )

    print()
    for run in runs:
        print_comparison(run.name, run.comparison, run.error)

    print()
    print("Exact scenarios by group")
    for group, count, exact, errors, _ in group_score_rows(runs):
        print(f"{group}: {exact}/{count} exact, {errors} errors")

    if any(is_unsupported_parity(scenario) for scenario in scenarios):
        print()
        print(
            "Snowday diagnostics use the strict compare. "
            "They do not mark Snowday exact and they do not relax a tolerance."
        )

    print()
    print("Bit-perfect car physics vs RocketGPU (steps only)")
    for scope, score in car_tick_score_rows(scenarios, runs):
        print(f"{scope}: {score}")

    return runs, paths, scenarios


def check_output_location(out_dir: Path, root: Path) -> None:
    """Keep generated results out of the tracked tools directory."""
    try:
        out_dir.resolve().relative_to((root / "tools").resolve())
    except ValueError:
        return
    raise SystemExit(
        f"refusing to write generated results under tools/: {out_dir}\n"
        "Use target/ or another local result directory."
    )


def command_capture(args, root: Path) -> int:
    out_dir = (args.out or root / "target" / "rocketgpu-parity" / "baseline").resolve()
    check_output_location(out_dir, root)
    replace_capture = out_dir.exists()
    if replace_capture:
        if not args.force:
            raise SystemExit(
                f"baseline directory exists: {out_dir}\nUse --force to replace it."
            )
        if not (out_dir / "manifest.json").is_file() or not (out_dir / "reference").is_dir():
            raise SystemExit(f"refusing to replace a directory that is not a capture: {out_dir}")

    runs, paths, scenarios = execute(args, out_dir, root, replace_capture=replace_capture)
    write_manifest(
        out_dir / "manifest.json",
        " ".join(sys.argv),
        root,
        paths["reference_source"],
        paths["reference_bin"],
        paths["rust_bin"],
        paths["mesh_dir"],
        paths["candidate_source"],
        paths["candidate_revision"],
        runs,
        args.allow_mismatch,
        paths["rust_features"],
        paths["rust_features_verified"],
        paths["reference_pin"],
        paths["mesh_dir_source"],
        local_frames=paths.get("local_frames_metadata"),
        snowday_diagnostics=getattr(args, "snowday_diagnostics", False),
    )
    write_report(
        out_dir / "REPORT.md",
        " ".join(sys.argv),
        paths["reference_bin"],
        paths["rust_bin"],
        scenarios,
        runs,
        local_frames=paths.get("local_frames_metadata"),
    )

    exact = sum(1 for run in runs if run.comparison is not None and run.comparison.ok)
    mismatched = sum(
        1
        for run in runs
        if run.comparison is not None
        and not run.comparison.ok
        and run.comparison.error is None
    )
    errored = len(runs) - exact - mismatched
    print()
    print_aggregate(runs)
    print(
        f"Summary: {len(runs)} scenarios, {exact} exact, "
        f"{mismatched} mismatched, {errored} errors"
    )
    print(f"Baseline: {out_dir}")
    if mismatched or errored:
        print("Baseline captured with differences. This is an honest baseline result.")
    return overall_exit_code(runs, args.allow_mismatch)


def command_compare(args, root: Path) -> int:
    timestamp = time.strftime("%Y%m%d-%H%M%S")
    out_dir = (
        args.out or root / "target" / "rocketgpu-parity" / "runs" / timestamp
    ).resolve()
    check_output_location(out_dir, root)
    out_dir.mkdir(parents=True, exist_ok=True)

    baseline_dir = args.baseline
    if baseline_dir is None:
        candidate_baseline = root / "target" / "rocketgpu-parity" / "baseline"
        if (candidate_baseline / "reference").is_dir():
            baseline_dir = candidate_baseline
    if baseline_dir is not None:
        baseline_dir = baseline_dir.resolve()
        if not (baseline_dir / "reference").is_dir():
            raise SystemExit(f"baseline has no reference traces: {baseline_dir}")
        check_baseline_revision(baseline_dir, args.allow_unpinned_reference)

    runs, paths, scenarios = execute(args, out_dir, root)

    baseline_results: list[Comparison | None] = []
    if baseline_dir is not None:
        print()
        print(f"[baseline] comparing current candidate to {baseline_dir / 'reference'}")
        for run in runs:
            baseline_reference = baseline_dir / "reference" / f"{run.name}.trace"
            if run.error is not None:
                baseline_results.append(None)
                continue
            if not baseline_reference.is_file():
                baseline_results.append(None)
                print(f"[baseline] {run.name}: missing baseline reference trace")
                continue
            baseline_scenario = baseline_dir / "scenarios" / run.scenario_path.name
            if (
                not baseline_scenario.is_file()
                or scenario_inputs(baseline_scenario) != scenario_inputs(run.scenario_path)
            ):
                baseline_results.append(None)
                print(f"[baseline] {run.name}: baseline scenario inputs differ or are missing")
                continue
            comparison = compare_traces(baseline_reference, run.candidate_trace)
            baseline_results.append(comparison)
            print_comparison(f"baseline/{run.name}", comparison, None)

    if baseline_dir is not None and (baseline_dir / "candidate").is_dir():
        print()
        print(
            "[baseline] diagnostic: current candidate vs baseline candidate "
            f"({baseline_dir / 'candidate'})"
        )
        for run in runs:
            baseline_candidate = baseline_dir / "candidate" / f"{run.name}.trace"
            if run.error is not None:
                continue
            if not baseline_candidate.is_file():
                print(f"[baseline] {run.name}: missing baseline candidate trace")
                continue
            comparison = compare_traces(baseline_candidate, run.candidate_trace)
            print_comparison(f"baseline-candidate/{run.name}", comparison, None)

    write_manifest(
        out_dir / "manifest.json",
        " ".join(sys.argv),
        root,
        paths["reference_source"],
        paths["reference_bin"],
        paths["rust_bin"],
        paths["mesh_dir"],
        paths["candidate_source"],
        paths["candidate_revision"],
        runs,
        False,
        paths["rust_features"],
        paths["rust_features_verified"],
        paths["reference_pin"],
        paths["mesh_dir_source"],
        local_frames=paths.get("local_frames_metadata"),
        snowday_diagnostics=getattr(args, "snowday_diagnostics", False),
    )
    write_report(
        out_dir / "REPORT.md",
        " ".join(sys.argv),
        paths["reference_bin"],
        paths["rust_bin"],
        scenarios,
        runs,
        local_frames=paths.get("local_frames_metadata"),
    )

    exact = sum(1 for run in runs if run.comparison is not None and run.comparison.ok)
    mismatched = sum(
        1
        for run in runs
        if run.comparison is not None
        and not run.comparison.ok
        and run.comparison.error is None
    )
    errored = len(runs) - exact - mismatched
    print()
    print_aggregate(runs)
    print(
        f"Summary: {len(runs)} scenarios, {exact} exact, "
        f"{mismatched} mismatched, {errored} errors"
    )
    print(f"Run output: {out_dir}")

    exit_code = overall_exit_code(runs, False)
    if baseline_dir is not None:
        for comparison in baseline_results:
            if comparison is None or comparison.error is not None or not comparison.ok:
                exit_code = 1
    return exit_code


def command_traces(args, root: Path) -> int:
    result = compare_traces(args.reference, args.candidate)
    print_comparison("traces", result, None)
    return 0 if result.ok else 1


def command_list(args, root: Path) -> int:
    scenarios = suite_scenarios(
        extended=args.extended,
        comprehensive=args.comprehensive,
        snowday_diagnostics=getattr(args, "snowday_diagnostics", False),
    )
    for scenario in scenarios:
        mode_text = MODE_NAMES[scenario.mode]
        if is_unsupported_parity(scenario):
            mode_text += " (unsupported)"
        print(
            f"{scenario.name:28s} mode={mode_text:22s} "
            f"ticks={scenario.ticks:4d} cars={len(scenario.cars)} "
            f"no_ball_rot={scenario.no_ball_rot}"
        )
        if scenario.notes:
            print(f"  {scenario.notes}")
    if any(is_unsupported_parity(scenario) for scenario in scenarios):
        print()
        print(
            "Snowday is outside the supported parity scope. "
            "These diagnostics use the strict compare."
        )
    return 0


def command_write(args, root: Path) -> int:
    out_dir = (args.out or root / "target" / "rocketgpu-parity" / "scenarios").resolve()
    check_output_location(out_dir, root)
    scenarios = selected_scenarios(
        args.scenario, None, False, extended=args.extended, comprehensive=args.comprehensive,
        snowday_diagnostics=getattr(args, "snowday_diagnostics", False),
    )
    validate_tick_budget(scenarios, args.max_ticks, args.comprehensive)
    written = write_scenario_files(scenarios, out_dir, args.max_ticks)
    for scenario, path in written:
        print(f"{scenario.name}: {path}")
    return 0


def main() -> int:
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(
        description="Exact-bit RocketSim/RocketGPU output parity runner"
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    capture = subparsers.add_parser(
        "capture", help="run both implementations and save a baseline"
    )
    add_common_arguments(capture, local_frames=True)
    capture.add_argument("--out", type=Path)
    capture.add_argument("--force", action="store_true")
    capture.add_argument("--allow-mismatch", action="store_true")
    capture.set_defaults(func=command_capture)

    compare = subparsers.add_parser(
        "compare", help="run both implementations and compare with a baseline"
    )
    add_common_arguments(compare, local_frames=True)
    compare.add_argument("--out", type=Path)
    compare.add_argument("--baseline", type=Path)
    compare.set_defaults(func=command_compare)

    traces = subparsers.add_parser(
        "traces", help="compare two existing trace files"
    )
    traces.add_argument("reference", type=Path)
    traces.add_argument("candidate", type=Path)
    traces.set_defaults(func=command_traces)

    list_parser = subparsers.add_parser("list", help="list scenario definitions")
    add_suite_arguments(list_parser)
    list_parser.set_defaults(func=command_list)

    write = subparsers.add_parser("write", help="write scenario files only")
    add_common_arguments(write)
    write.add_argument("--out", type=Path)
    write.set_defaults(func=command_write)

    args = parser.parse_args()
    if getattr(args, "max_ticks", 1) < 1:
        parser.error("--max-ticks must be at least 1")
    return args.func(args, root)


if __name__ == "__main__":
    sys.exit(main())
