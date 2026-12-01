"""Deterministic Soccar ball cases for the RocketGPU parity harness.

Each case uses the public ball and car state only. The reference checks are
coverage witnesses. They must pass on the pinned RocketGPU trace. They do not
encode a RocketSim result.

Units are Unreal units (uu) and radians per second unless the note says
otherwise. The Soccar ball radius is 91.24999 uu. The Soccar floor is z=0,
the ceiling is z=2048, and the side walls are x=-4096 and x=+4096.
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
    grounded_state,
)

BALL_REST_Z = 93.15


def _neutral_controls(tick: int, car: int) -> Controls:
    return NEUTRAL


def _ball_case(
    name: str,
    ticks: int,
    ball: BallInput,
    checks: tuple[TraceCheck, ...],
    notes: str,
    *,
    mode: int = 0,
    no_ball_rot: int = 0,
    exercises_mesh_contact: bool = False,
) -> Scenario:
    """Build a case with no cars and neutral controls."""
    return Scenario(
        name=name,
        mode=mode,
        ticks=ticks,
        no_ball_rot=no_ball_rot,
        ball=ball,
        cars=[],
        controls=_neutral_controls,
        notes=notes,
        checks=checks,
        exercises_mesh_contact=exercises_mesh_contact,
    )


def scenarios() -> list[Scenario]:
    """Return the ball parity cases with reference coverage checks."""
    return [
        _ball_case(
            "ball_floor_rebound",
            60,
            BallInput(pos=(0.0, 0.0, 500.0), vel=(0.0, 0.0, -900.0)),
            (
                TraceCheck(48, "ball", -1, "vel.z", lambda v: v < 0.0, "ball still approaches the floor"),
                TraceCheck(49, "ball", -1, "vel.z", lambda v: v > 0.0, "ball rebounds upward from the floor"),
                TraceCheck(49, "ball", -1, "pos.z", lambda v: 90.0 < v < 100.0, "ball center is near the rest height"),
            ),
            "Drop the ball onto the Soccar floor at x=0, y=0 and rebound once.",
        ),
        _ball_case(
            "ball_ceiling_rebound",
            60,
            BallInput(pos=(0.0, 0.0, 1700.0), vel=(0.0, 0.0, 800.0)),
            (
                TraceCheck(46, "ball", -1, "pos.z", lambda v: v > 1950.0, "ball reaches the ceiling contact height"),
                TraceCheck(47, "ball", -1, "vel.z", lambda v: v < 0.0, "ball rebounds downward from the ceiling"),
                TraceCheck(47, "ball", -1, "pos.z", lambda v: 1940.0 < v < 1960.0, "ball center stays near the ceiling"),
            ),
            "Launch the ball up to the Soccar ceiling and rebound once.",
        ),
        _ball_case(
            "ball_side_wall_pos_x",
            60,
            BallInput(pos=(3500.0, 0.0, 500.0), vel=(1500.0, 0.0, 0.0)),
            (
                TraceCheck(20, "ball", -1, "vel.x", lambda v: v > 0.0, "ball still approaches the +X wall"),
                TraceCheck(41, "ball", -1, "pos.x", lambda v: v > 4000.0, "ball center reaches the +X plane"),
                TraceCheck(42, "ball", -1, "vel.x", lambda v: v < 0.0, "ball rebounds from the +X side wall"),
            ),
            "Move the ball into the +X Soccar side wall.",
        ),
        _ball_case(
            "ball_side_wall_neg_x",
            60,
            BallInput(pos=(-3500.0, 0.0, 500.0), vel=(-1500.0, 0.0, 0.0)),
            (
                TraceCheck(20, "ball", -1, "vel.x", lambda v: v < 0.0, "ball still approaches the -X wall"),
                TraceCheck(41, "ball", -1, "pos.x", lambda v: v < -4000.0, "ball center reaches the -X plane"),
                TraceCheck(42, "ball", -1, "vel.x", lambda v: v > 0.0, "ball rebounds from the -X side wall"),
            ),
            "Move the ball into the -X Soccar side wall.",
        ),
        _ball_case(
            "ball_end_wall_pos_y",
            90,
            BallInput(pos=(0.0, 4600.0, 1200.0), vel=(0.0, 1500.0, 0.0)),
            (
                TraceCheck(20, "ball", -1, "vel.y", lambda v: v > 0.0, "ball still approaches the +Y end wall"),
                TraceCheck(36, "ball", -1, "vel.y", lambda v: v < 0.0, "ball rebounds from the +Y end wall"),
                TraceCheck(36, "ball", -1, "pos.y", lambda v: 4950.0 < v < 5120.0, "ball center is near the +Y wall"),
            ),
            "Move the ball above the +Y goal into the end wall.",
            exercises_mesh_contact=True,
        ),
        _ball_case(
            "ball_end_wall_neg_y",
            90,
            BallInput(pos=(0.0, -4600.0, 1200.0), vel=(0.0, -1500.0, 0.0)),
            (
                TraceCheck(20, "ball", -1, "vel.y", lambda v: v < 0.0, "ball still approaches the -Y end wall"),
                TraceCheck(36, "ball", -1, "vel.y", lambda v: v > 0.0, "ball rebounds from the -Y end wall"),
                TraceCheck(36, "ball", -1, "pos.y", lambda v: -5120.0 < v < -4950.0, "ball center is near the -Y wall"),
            ),
            "Move the ball above the -Y goal into the end wall.",
            exercises_mesh_contact=True,
        ),
        _ball_case(
            "ball_corner_pos_x_pos_y",
            90,
            BallInput(pos=(3400.0, 3700.0, 300.0), vel=(1200.0, 1200.0, 0.0)),
            (
                TraceCheck(42, "ball", -1, "pos.x", lambda v: v < 3900.0, "corner contact starts before the +X plane"),
                TraceCheck(42, "ball", -1, "pos.y", lambda v: v > 4000.0, "ball is in the corner region"),
                TraceCheck(43, "ball", -1, "vel.x", lambda v: v < 0.0, "ball rebounds in X from the +X/+Y corner"),
            ),
            "Move the ball into the +X/+Y Soccar corner mesh.",
            exercises_mesh_contact=True,
        ),
        _ball_case(
            "ball_goal_post_pos_y",
            90,
            BallInput(pos=(892.755, 4600.0, 300.0), vel=(0.0, 1200.0, 0.0)),
            (
                TraceCheck(30, "ball", -1, "pos.y", lambda v: 4700.0 < v < 5100.0, "ball approaches the post from the field"),
                TraceCheck(44, "ball", -1, "vel.x", lambda v: v < 0.0, "ball deflects sideways from the post"),
                TraceCheck(44, "ball", -1, "vel.y", lambda v: v < 0.0, "ball rebounds from the +Y goal post"),
            ),
            "Aim the ball at the center of the +Y goal post.",
            exercises_mesh_contact=True,
        ),
        _ball_case(
            "ball_goal_crossbar_pos_y",
            90,
            BallInput(pos=(0.0, 4600.0, 642.775), vel=(0.0, 1200.0, 0.0)),
            (
                TraceCheck(45, "ball", -1, "vel.y", lambda v: v > 1100.0, "ball approaches the crossbar at full speed"),
                TraceCheck(46, "ball", -1, "vel.y", lambda v: v < 1000.0, "crossbar contact slows the forward motion"),
                TraceCheck(46, "ball", -1, "ang_vel.x", lambda v: v > 3.0, "crossbar contact gives the ball X spin"),
            ),
            "Aim the ball at the +Y crossbar height on the goal centerline.",
            exercises_mesh_contact=True,
        ),
        _ball_case(
            "ball_goal_floor_pos_y",
            90,
            BallInput(pos=(0.0, 5400.0, 400.0), vel=(0.0, 0.0, -600.0)),
            (
                TraceCheck(50, "ball", -1, "pos.z", lambda v: 90.0 < v < 100.0, "ball reaches the +Y goal floor"),
                TraceCheck(51, "ball", -1, "vel.z", lambda v: v > 0.0, "ball rebounds upward from the +Y goal floor"),
                TraceCheck(51, "ball", -1, "pos.y", lambda v: v > 5120.0, "ball stays inside the +Y goal"),
            ),
            "Drop the ball onto the floor inside the +Y goal.",
            exercises_mesh_contact=True,
        ),
        _ball_case(
            "ball_goal_floor_seam_rebound",
            21,
            BallInput(pos=(315.0, 5307.0, 150.0), vel=(0.0, 0.0, -300.0)),
            (
                TraceCheck(20, "ball", -1, "vel.z", lambda v: v < -300.0,
                           "ball moves down toward the goal floor"),
                TraceCheck(21, "ball", -1, "vel.z", lambda v: v > 0.0,
                           "ball rebounds upward"),
                TraceCheck(21, "ball", -1, "vel.y", lambda v: v < -50.0,
                           "the seam deflects the ball toward the field"),
            ),
            "Drop the ball where the goal-floor mesh meets the field floor. "
            "The ball has no initial horizontal speed.",
            exercises_mesh_contact=True,
        ),
        _ball_case(
            "ball_floor_spin_transfer",
            90,
            BallInput(
                pos=(0.0, 0.0, 400.0),
                vel=(500.0, 0.0, -500.0),
                ang_vel=(0.0, 3.0, 0.0),
            ),
            (
                TraceCheck(57, "ball", -1, "pos.z", lambda v: 85.0 < v < 95.0, "ball reaches the floor"),
                TraceCheck(58, "ball", -1, "ang_vel.y", lambda v: v > 4.5, "floor friction increases the backspin"),
                TraceCheck(58, "ball", -1, "vel.x", lambda v: v < 460.0, "floor friction removes forward speed"),
            ),
            "Spin the ball about +Y with +X speed and drop it on the floor.",
        ),
        _ball_case(
            "ball_locked_spinning_orientation",
            120,
            BallInput(
                pos=(0.0, 0.0, 800.0),
                vel=(200.0, 0.0, 0.0),
                ang_vel=(1.0, 2.0, 3.0),
            ),
            (
                TraceCheck(60, "ball", -1, "rot.f.x", lambda v: abs(v - 1.0) < 1e-5, "locked orientation keeps forward X"),
                TraceCheck(60, "ball", -1, "rot.f.y", lambda v: abs(v) < 1e-4, "locked orientation keeps forward Y"),
                TraceCheck(60, "ball", -1, "ang_vel.z", lambda v: abs(v - 3.0) < 1e-3, "locked ball keeps its Z spin value"),
            ),
            "Set no_ball_rot=1 with nonzero angular velocity. The orientation must stay fixed.",
            no_ball_rot=1,
        ),
        Scenario(
            name="ball_soccar_resting_ground_hit",
            mode=0,
            ticks=90,
            no_ball_rot=0,
            ball=BallInput(pos=(0.0, 0.0, BALL_REST_Z)),
            cars=[
                CarSpec(
                    0,
                    grounded_state(pos=(-300.0, 0.0, 17.0), vel=(1200.0, 0.0, 0.0)),
                )
            ],
            controls=lambda tick, car: Controls(throttle=1.0),
            notes="A grounded Octane drives into a ball at rest on the Soccar floor.",
            checks=(
                TraceCheck(15, "ball", -1, "vel.x", lambda v: v > 1000.0, "ground hit gives the ball forward speed"),
                TraceCheck(15, "ball", -1, "vel.z", lambda v: v > 300.0, "ground hit lifts the ball"),
                TraceCheck(60, "ball", -1, "pos.x", lambda v: v > 100.0, "ball moves away from its rest position"),
            ),
            exercises_mesh_contact=False,
        ),
        Scenario(
            name="ball_soccar_glancing_aerial_contact",
            mode=0,
            ticks=90,
            no_ball_rot=0,
            ball=BallInput(pos=(0.0, 0.0, 600.0)),
            cars=[
                CarSpec(
                    0,
                    airborne_state(
                        pos=(-350.0, -80.0, 600.0),
                        vel=(1600.0, 0.0, 0.0),
                    ),
                )
            ],
            controls=_neutral_controls,
            notes="An airborne Octane hits the ball off center at z=600.",
            checks=(
                TraceCheck(16, "ball", -1, "vel.x", lambda v: v > 1500.0, "aerial hit gives the ball forward speed"),
                TraceCheck(16, "ball", -1, "vel.y", lambda v: v > 500.0, "off-center hit gives the ball lateral speed"),
                TraceCheck(16, "ball", -1, "ang_vel.z", lambda v: v > 2.0, "off-center hit gives the ball Z spin"),
            ),
        ),
        _ball_case(
            "ball_soccar_long_roll",
            480,
            BallInput(pos=(-3500.0, 0.0, BALL_REST_Z), vel=(1800.0, 0.0, 0.0)),
            (
                TraceCheck(240, "ball", -1, "pos.x", lambda v: v > -2200.0, "ball rolls a long distance along +X"),
                TraceCheck(240, "ball", -1, "pos.z", lambda v: 80.0 < v < 130.0, "ball stays near the floor during the roll"),
                TraceCheck(479, "ball", -1, "vel.x", lambda v: v > 500.0, "ball still moves along +X at the final tick"),
            ),
            "Roll the ball along the Soccar floor for four seconds. "
            "The case does not assert that the ball stays awake or sleeps.",
        ),
    ]
