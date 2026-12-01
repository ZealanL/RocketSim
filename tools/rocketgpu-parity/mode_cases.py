"""Heatseeker parity scenarios and Snowday diagnostics.

The runner serializes these scenarios with file version 3. Version 2 stays
for the original Soccar and TheVoid scenario files. Version 3 has the same
layout and adds the public mode codes 2 (Heatseeker) and 3 (Snowday).

RocketGPU's compatibility path is accurate for Soccar and Heatseeker.
RocketSim keeps the native Snowday convex-hull puck. The two shapes do not
agree. This module keeps the Snowday cases as diagnostics outside the
supported parity scope. The harness runs them only when you ask for them.

The pinned RocketGPU compat arena creates both extra modes. It rejects Hoops
and Dropshot. This module does not add cases for an unsupported mode.

The checks are reference coverage witnesses. They run on the RocketGPU trace.
The comparison still checks every field at every tick.
"""

from __future__ import annotations

from scenario_input import (
    NEUTRAL,
    BallInput,
    CarSpec,
    Controls,
    Scenario,
    TraceCheck,
    airborne_state,
)

HEATSEEKER = 2
SNOWDAY = 3

# The reference keeps the puck center at the puck radius above the floor.
PUCK_REST_Z = 114.25


def _neutral_controls(tick: int, car: int) -> Controls:
    return NEUTRAL


def _air_car(
    team: int,
    pos: tuple[float, float, float],
    vel: tuple[float, float, float],
) -> CarSpec:
    return CarSpec(team, airborne_state(pos=pos, vel=vel))


def snowday_diagnostics() -> list[Scenario]:
    """Return the Snowday diagnostics. Snowday is not supported parity."""
    return [
        Scenario(
            name="snowday_puck_ground_contact",
            mode=SNOWDAY,
            ticks=120,
            no_ball_rot=0,
            ball=BallInput(pos=(0.0, 0.0, 400.0), vel=(0.0, 0.0, -400.0)),
            cars=[],
            controls=_neutral_controls,
            notes="The puck falls, touches the floor, and bounces.",
            checks=(
                TraceCheck(
                    60,
                    "ball",
                    -1,
                    "vel.z",
                    lambda v: v < -500.0,
                    "puck falls toward the floor",
                ),
                TraceCheck(
                    70,
                    "ball",
                    -1,
                    "vel.z",
                    lambda v: v > 0.0,
                    "floor contact reverses vertical speed",
                ),
                TraceCheck(
                    70,
                    "ball",
                    -1,
                    "pos.z",
                    lambda v: 100.0 < v < 160.0,
                    "puck bounces near the puck radius",
                ),
            ),
        ),
        Scenario(
            name="snowday_puck_side_impact",
            mode=SNOWDAY,
            ticks=60,
            no_ball_rot=0,
            ball=BallInput(
                pos=(3800.0, 1000.0, PUCK_REST_Z), vel=(1500.0, 0.0, 0.0)
            ),
            cars=[],
            controls=_neutral_controls,
            notes="The puck hits the +X side wall and rebounds.",
            checks=(
                TraceCheck(
                    30,
                    "ball",
                    -1,
                    "pos.x",
                    lambda v: v < 4000.0,
                    "puck stays inside the +X wall",
                ),
                TraceCheck(
                    30,
                    "ball",
                    -1,
                    "vel.x",
                    lambda v: v < 0.0,
                    "puck rebounds from the +X wall",
                ),
            ),
        ),
        Scenario(
            name="snowday_puck_rolling",
            mode=SNOWDAY,
            ticks=120,
            no_ball_rot=0,
            ball=BallInput(
                pos=(-2000.0, 0.0, PUCK_REST_Z),
                vel=(1200.0, 0.0, 0.0),
                ang_vel=(0.0, 1200.0 / 114.25, 0.0),
            ),
            cars=[],
            controls=_neutral_controls,
            notes="The puck rolls along +X with an initial angular velocity.",
            checks=(
                TraceCheck(
                    100,
                    "ball",
                    -1,
                    "pos.x",
                    lambda v: v > -1200.0,
                    "puck moves along +X",
                ),
                TraceCheck(
                    100,
                    "ball",
                    -1,
                    "pos.z",
                    lambda v: 110.0 < v < 120.0,
                    "puck stays near the floor",
                ),
                TraceCheck(
                    100,
                    "ball",
                    -1,
                    "ang_vel.y",
                    lambda v: v > 1.0,
                    "puck keeps rolling about Y",
                ),
            ),
        ),
    ]


def heatseeker_scenarios() -> list[Scenario]:
    """Return the supported Heatseeker parity scenarios."""
    return [
        Scenario(
            name="heatseeker_ball_touched",
            mode=HEATSEEKER,
            ticks=120,
            no_ball_rot=0,
            ball=BallInput(pos=(0.0, -300.0, 320.0)),
            cars=[_air_car(0, (0.0, -500.0, 320.0), (0.0, 1200.0, 0.0))],
            controls=_neutral_controls,
            notes="A blue car touches the ball and starts the +Y seek.",
            checks=(
                TraceCheck(
                    30,
                    "ball",
                    -1,
                    "vel.y",
                    lambda v: v > 500.0,
                    "ball moves toward the +Y goal",
                ),
            ),
        ),
        Scenario(
            name="heatseeker_flight_toward_goal",
            mode=HEATSEEKER,
            ticks=180,
            no_ball_rot=0,
            ball=BallInput(pos=(0.0, -1000.0, 320.0)),
            cars=[_air_car(0, (0.0, -1200.0, 320.0), (0.0, 1200.0, 0.0))],
            controls=_neutral_controls,
            notes="The ball seeks the +Y goal after a blue car touch.",
            checks=(
                TraceCheck(
                    80,
                    "ball",
                    -1,
                    "pos.y",
                    lambda v: v > 0.0,
                    "ball flies toward +Y",
                ),
                TraceCheck(
                    80,
                    "ball",
                    -1,
                    "vel.y",
                    lambda v: v > 1500.0,
                    "ball velocity points at the +Y goal",
                ),
            ),
        ),
        Scenario(
            name="heatseeker_side_rebound",
            mode=HEATSEEKER,
            ticks=100,
            no_ball_rot=0,
            ball=BallInput(pos=(2000.0, 4300.0, 320.0)),
            cars=[_air_car(0, (2000.0, 4100.0, 320.0), (0.0, 1200.0, 0.0))],
            controls=_neutral_controls,
            notes="The seeking ball hits the +Y side wall and reverses.",
            checks=(
                TraceCheck(
                    40,
                    "ball",
                    -1,
                    "pos.y",
                    lambda v: v < 5120.0,
                    "ball stays inside the +Y wall",
                ),
                TraceCheck(
                    40,
                    "ball",
                    -1,
                    "vel.y",
                    lambda v: v < 0.0,
                    "ball rebounds from the +Y wall",
                ),
            ),
        ),
    ]


def scenarios() -> list[Scenario]:
    """Return the supported extra-mode scenarios."""
    return heatseeker_scenarios()
