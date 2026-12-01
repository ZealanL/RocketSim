"""Heatseeker parity scenarios.

Scenario version 3 keeps the version 2 layout and adds Heatseeker (mode 2).
The coverage checks run on the reference trace. The comparison still checks
all fields at each tick.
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


def _neutral_controls(tick: int, car: int) -> Controls:
    return NEUTRAL


def _air_car(
    team: int,
    pos: tuple[float, float, float],
    vel: tuple[float, float, float],
) -> CarSpec:
    return CarSpec(team, airborne_state(pos=pos, vel=vel))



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
        Scenario(
            name="heatseeker_return_wheel_contact",
            mode=HEATSEEKER,
            ticks=78,
            no_ball_rot=0,
            ball=BallInput(pos=(0.0, -600.0, 320.0)),
            cars=[
                _air_car(0, (0.0, -800.0, 320.0), (0.0, 1200.0, 0.0)),
                _air_car(1, (0.0, 1000.0, 320.0), (0.0, -900.0, 0.0)),
            ],
            controls=_neutral_controls,
            notes="Blue sends the ball toward +Y. Orange returns it toward a blue wheel.",
            checks=(
                TraceCheck(77, "ball", -1, "vel.y", lambda v: v < -2000.0,
                           "the ball returns toward -Y"),
                TraceCheck(78, "car", 0, "wheel1_contact", bool,
                           "the blue car gains front right wheel contact"),
                TraceCheck(78, "ball", -1, "vel.y", lambda v: v > 1000.0,
                           "the ball changes direction toward +Y"),
            ),
        ),
    ]
