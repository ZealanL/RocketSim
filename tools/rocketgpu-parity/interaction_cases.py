"""Deterministic crowded and temporal parity cases.

This module gives extra `Scenario` values to a caller that imports it. It
does not change the smoke or extended case lists in `compare.py`.

Every case uses a fixed seed and integer-only pseudo-random choices. The
same scenario file therefore comes from the same inputs on every launch.

The checks are reference witnesses. They describe an event that the pinned
RocketGPU reference shows in its trace. The comparison still checks every
field on both sides.

Observations and pad state:

- A pad pickup is visible only as the public car boost amount. The checks
  use that amount.
- Pad cooldown and pad membership are pad-asset internal state. This module
  does not seed or read that state.
- The refill case shows two boost increases at two times. The observed
  times pin the refill. The module does not read or claim the internal
  pad cooldown or membership.
"""

from __future__ import annotations

import math

from scenario_input import (
    IDENTITY_ROT, NEUTRAL, BallInput, CarSpec, Controls, Scenario,
    TraceCheck, airborne_state, grounded_state,
)

_U64_MASK = (1 << 64) - 1
_SOCCAR_BALL = (0.0, -3000.0, 93.15)


def _rot_yaw(yaw_rad: float) -> tuple[float, ...]:
    """Build a rotation matrix in the trace's forward/right/up order."""
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    return (c, s, 0.0, -s, c, 0.0, 0.0, 0.0, 1.0)


def _mix64(value: int) -> int:
    """Return one SplitMix64 output word."""
    value = (value + 0x9E3779B97F4A7C15) & _U64_MASK
    value = ((value ^ (value >> 30)) * 0xBF58476D1CE4E5B9) & _U64_MASK
    value = ((value ^ (value >> 27)) * 0x94D049BB133111EB) & _U64_MASK
    return (value ^ (value >> 31)) & _U64_MASK


def _word(seed: int, tick: int, car: int, stream: int) -> int:
    """Return a stable word for one seed, tick, car, and stream."""
    key = (
        (seed & _U64_MASK)
        ^ ((tick + 1) * 0x9E3779B97F4A7C15)
        ^ ((car + 1) * 0xC2B2AE3D27D4EB4F)
        ^ ((stream + 1) * 0x165667B19E3779F9)
    )
    return _mix64(key & _U64_MASK)


def _pick(word: int, options: tuple[float, ...]) -> float:
    return options[(word >> 32) % len(options)]


def _mixed_controls(seed: int, tick: int, car: int) -> Controls:
    """Return deterministic mixed controls for one car and tick."""
    a = _word(seed, tick, car, 0)
    b = _word(seed, tick, car, 1)
    c = _word(seed, tick, car, 2)
    d = _word(seed, tick, car, 3)
    e = _word(seed, tick, car, 4)
    return Controls(
        throttle=_pick(a, (-1.0, 0.0, 1.0)),
        steer=_pick(b, (-1.0, 0.0, 0.0, 1.0)),
        pitch=_pick(c, (-1.0, 0.0, 0.0, 1.0)),
        yaw=_pick(d, (-1.0, 0.0, 0.0, 1.0)),
        roll=_pick(e, (-1.0, 0.0, 1.0)),
        jump=1 if a % 7 == 0 else 0,
        boost=1 if b % 5 == 0 else 0,
        handbrake=1 if c % 11 == 0 else 0,
    )


def _lane_controls(seed: int, tick: int, car: int) -> Controls:
    """Return mixed forward inputs for a separated-lane case."""
    a = _word(seed, tick, car, 0)
    b = _word(seed, tick, car, 1)
    return Controls(
        throttle=_pick(a, (-1.0, 0.0, 1.0)),
        steer=0.0,
        pitch=0.0,
        yaw=0.0,
        roll=0.0,
        jump=1 if a % 7 == 0 else 0,
        boost=1 if b % 5 == 0 else 0,
        handbrake=0,
    )


def _soccar(
    name: str,
    ticks: int,
    cars: list[CarSpec],
    controls,
    notes: str,
    checks: tuple[TraceCheck, ...] = (),
    *,
    seed: int = 0,
    ball: BallInput | None = None,
) -> Scenario:
    return Scenario(
        name=name,
        mode=0,
        ticks=ticks,
        no_ball_rot=0,
        ball=ball if ball is not None else BallInput(pos=_SOCCAR_BALL),
        cars=cars,
        controls=controls,
        seed=seed,
        notes=notes,
        checks=checks,
    )


def scenarios() -> list[Scenario]:
    """Return the deterministic crowded and temporal cases."""
    demo_speed = 2300.0 / math.sqrt(2.0)
    demo_offset = 110.0 / math.sqrt(2.0)
    yaw45 = _rot_yaw(math.radians(45.0))

    return [
        # Two cars squeeze the ball from opposite sides at the same time.
        _soccar(
            name="int_pinch_ball_two_cars",
            ticks=90,
            cars=[
                CarSpec(0, grounded_state(pos=(-260.0, -3000.0, 17.0),
                                          vel=(900.0, 0.0, 0.0), boost=0.0)),
                CarSpec(1, grounded_state(pos=(260.0, -3000.0, 17.0),
                                          vel=(-900.0, 0.0, 0.0), boost=0.0)),
            ],
            controls=lambda tick, car: NEUTRAL,
            notes=("Blue and orange cars meet at the ball on the same tick. "
                   "The checks show the ball launch and the later car contact."),
            checks=(
                TraceCheck(15, "ball", -1, "vel.z", lambda v: v > 250.0,
                           "the squeeze launches the ball upward"),
                TraceCheck(35, "car", 0, "bump_cooldown_victim",
                           lambda v: v != 0,
                           "the two cars contact after the ball leaves"),
                TraceCheck(35, "car", 1, "bump_cooldown_victim",
                           lambda v: v != 0,
                           "the second car also registers the contact"),
            ),
        ),
        # A car presses the ball into the +X side wall.
        _soccar(
            name="int_pinch_ball_sidewall",
            ticks=90,
            cars=[
                CarSpec(0, grounded_state(pos=(3600.0, -1000.0, 17.0),
                                          vel=(900.0, 0.0, 0.0), boost=0.0)),
            ],
            controls=lambda tick, car: NEUTRAL,
            ball=BallInput(pos=(3950.0, -1000.0, 93.15)),
            notes=("The car pushes the ball into the +X wall. "
                   "The checks show the ball stays inside the wall and climbs."),
            checks=(
                TraceCheck(30, "ball", -1, "pos.x", lambda v: v > 3940.0,
                           "the ball stays near the +X wall"),
                TraceCheck(30, "ball", -1, "vel.z", lambda v: v > 500.0,
                           "the wall pinch launches the ball upward"),
            ),
        ),
        # Four cars approach one crossing point from two axes.
        _soccar(
            name="int_cross_traffic_four",
            ticks=110,
            cars=[
                CarSpec(0, airborne_state(pos=(-350.0, 2000.0, 400.0),
                                          vel=(1200.0, 0.0, 0.0), boost=0.0)),
                CarSpec(1, airborne_state(pos=(350.0, 2000.0, 400.0),
                                          vel=(-1200.0, 0.0, 0.0), boost=0.0)),
                CarSpec(0, airborne_state(pos=(0.0, 1100.0, 400.0),
                                          vel=(0.0, 1200.0, 0.0), boost=0.0)),
                CarSpec(1, airborne_state(pos=(0.0, 2900.0, 400.0),
                                          vel=(0.0, -1200.0, 0.0), boost=0.0)),
            ],
            controls=lambda tick, car: NEUTRAL,
            notes=("Cars 0 and 1 close along X. Cars 2 and 3 close along Y. "
                   "All four cars are airborne, so ground friction does not "
                   "stop them before the crossing point. The X pair contacts "
                   "first. The Y pair contacts after the crossing."),
            checks=(
                TraceCheck(30, "car", 0, "bump_cooldown_victim",
                           lambda v: v != 0,
                           "the X pair contacts first (car 0)"),
                TraceCheck(30, "car", 1, "bump_cooldown_victim",
                           lambda v: v != 0,
                           "the X pair contacts first (car 1)"),
                TraceCheck(105, "car", 2, "bump_cooldown_victim",
                           lambda v: v != 0,
                           "the Y pair contacts later (car 2)"),
                TraceCheck(105, "car", 3, "bump_cooldown_victim",
                           lambda v: v != 0,
                           "the Y pair contacts later (car 3)"),
            ),
        ),
        # Four grounded cars touch in a line and pass contact along the line.
        _soccar(
            name="int_chain_contact_order_four",
            ticks=100,
            cars=[
                CarSpec(0, grounded_state(pos=(0.0, 2000.0, 17.0),
                                          vel=(900.0, 0.0, 0.0), boost=0.0)),
                CarSpec(1, grounded_state(pos=(220.0, 2000.0, 17.0),
                                          vel=(500.0, 0.0, 0.0), boost=0.0)),
                CarSpec(0, grounded_state(pos=(440.0, 2000.0, 17.0),
                                          vel=(100.0, 0.0, 0.0), boost=0.0)),
                CarSpec(1, grounded_state(pos=(660.0, 2000.0, 17.0),
                                          vel=(-100.0, 0.0, 0.0), boost=0.0)),
            ],
            controls=lambda tick, car: NEUTRAL,
            notes=("Four grounded cars close along +X. The contact moves from "
                   "the front of the line to the back."),
            checks=(
                TraceCheck(35, "car", 0, "bump_cooldown_victim",
                           lambda v: v != 0,
                           "front car records the first contact"),
                TraceCheck(35, "car", 1, "bump_cooldown_victim",
                           lambda v: v != 0,
                           "second car records the same first contact"),
                TraceCheck(40, "car", 2, "bump_cooldown_victim",
                           lambda v: v != 0,
                           "third car records the next contact"),
                TraceCheck(45, "car", 3, "pos.z", lambda v: v > 20.0,
                           "back car lifts after the contact reaches it"),
            ),
        ),
        # Eight cars fill the reference capacity and collide in four pairs.
        _soccar(
            name="int_capacity_eight_contacts",
            ticks=120,
            cars=[
                CarSpec(0, grounded_state(pos=(-400.0, -300.0, 17.0),
                                          vel=(900.0, 0.0, 0.0), boost=0.0)),
                CarSpec(0, grounded_state(pos=(-400.0, -100.0, 17.0),
                                          vel=(900.0, 0.0, 0.0), boost=0.0)),
                CarSpec(0, grounded_state(pos=(-400.0, 100.0, 17.0),
                                          vel=(900.0, 0.0, 0.0), boost=0.0)),
                CarSpec(0, grounded_state(pos=(-400.0, 300.0, 17.0),
                                          vel=(900.0, 0.0, 0.0), boost=0.0)),
                CarSpec(1, grounded_state(pos=(400.0, -300.0, 17.0),
                                          vel=(-900.0, 0.0, 0.0), boost=0.0)),
                CarSpec(1, grounded_state(pos=(400.0, -100.0, 17.0),
                                          vel=(-900.0, 0.0, 0.0), boost=0.0)),
                CarSpec(1, grounded_state(pos=(400.0, 100.0, 17.0),
                                          vel=(-900.0, 0.0, 0.0), boost=0.0)),
                CarSpec(1, grounded_state(pos=(400.0, 300.0, 17.0),
                                          vel=(-900.0, 0.0, 0.0), boost=0.0)),
            ],
            controls=lambda tick, car: NEUTRAL,
            notes=("Eight cars occupy the reference capacity. Four blue and "
                   "four orange cars meet on four parallel lanes."),
            checks=(
                TraceCheck(60, "car", 0, "bump_cooldown_victim",
                           lambda v: v != 0, "car 0 records a contact"),
                TraceCheck(60, "car", 1, "bump_cooldown_victim",
                           lambda v: v != 0, "car 1 records a contact"),
                TraceCheck(60, "car", 2, "bump_cooldown_victim",
                           lambda v: v != 0, "car 2 records a contact"),
                TraceCheck(60, "car", 3, "bump_cooldown_victim",
                           lambda v: v != 0, "car 3 records a contact"),
                TraceCheck(60, "car", 4, "bump_cooldown_victim",
                           lambda v: v != 0, "car 4 records a contact"),
                TraceCheck(60, "car", 5, "bump_cooldown_victim",
                           lambda v: v != 0, "car 5 records a contact"),
                TraceCheck(60, "car", 6, "bump_cooldown_victim",
                           lambda v: v != 0, "car 6 records a contact"),
                TraceCheck(60, "car", 7, "bump_cooldown_victim",
                           lambda v: v != 0, "car 7 records a contact"),
            ),
        ),
        # One enemy demo pair in each direction and one same-team pair.
        _soccar(
            name="int_demo_mirror_same_team",
            ticks=15,
            cars=[
                CarSpec(0, airborne_state(pos=(0.0, 1500.0, 100.0), rot=yaw45,
                                          vel=(demo_speed, demo_speed, 0.0),
                                          is_supersonic=1)),
                CarSpec(1, airborne_state(pos=(demo_offset, 1500.0 + demo_offset,
                                               100.0))),
                CarSpec(1, airborne_state(pos=(0.0, -1500.0, 100.0), rot=yaw45,
                                          vel=(-demo_speed, -demo_speed, 0.0),
                                          is_supersonic=1)),
                CarSpec(0, airborne_state(pos=(-demo_offset, -1500.0 - demo_offset,
                                               100.0))),
                CarSpec(0, airborne_state(pos=(-700.0, 0.0, 100.0),
                                          rot=IDENTITY_ROT,
                                          vel=(2300.0, 0.0, 0.0),
                                          is_supersonic=1)),
                CarSpec(0, airborne_state(pos=(-700.0 + demo_offset, 0.0, 100.0))),
            ],
            controls=lambda tick, car: NEUTRAL,
            notes=("Car 0 demos car 1 on a +X+Y path. Car 2 demos car 3 on the "
                   "mirrored -X-Y path. Car 4 hits car 5 at the same speed, but "
                   "both are blue, so no demo occurs."),
            checks=(
                TraceCheck(1, "car", 1, "is_demoed", bool,
                           "mirrored orange victim is demoed"),
                TraceCheck(1, "car", 3, "is_demoed", bool,
                           "mirrored blue victim is demoed"),
                TraceCheck(1, "car", 5, "is_demoed", lambda v: not v,
                           "same-team victim is not demoed"),
            ),
        ),
        _soccar(
            name="int_car_sidewall_pinch",
            ticks=17,
            cars=[
                CarSpec(0, airborne_state(pos=(4000.0, -1280.0, 350.0), boost=0.0)),
                CarSpec(1, airborne_state(
                    pos=(3730.0, -1305.0, 350.0), vel=(1350.0, 50.0, 0.0), boost=0.0,
                )),
            ],
            controls=lambda tick, car: NEUTRAL,
            notes="An airborne car bumps a second car into the +X wall.",
            checks=(
                TraceCheck(15, "car", 1, "bump_cooldown_victim", bool,
                           "the moving car registers the bump"),
                TraceCheck(16, "car", 0, "has_world_contact", lambda v: not v,
                           "the bumped car has not touched the wall"),
                TraceCheck(17, "car", 0, "has_world_contact", bool,
                           "the bumped car hits the wall"),
                TraceCheck(17, "car", 0, "world_contact_normal.x", lambda v: v < -0.9,
                           "the wall normal points into the field"),
            ),
        ),
        _soccar(
            name="int_bump_supersonic_onset",
            ticks=18,
            cars=[
                CarSpec(0, airborne_state(
                    pos=(-350.0, 0.0, 450.0), vel=(1500.0, 35.0, 0.0),
                    rot=_rot_yaw(math.radians(15.0)), boost=0.0,
                ), body=1),
                CarSpec(1, airborne_state(
                    pos=(0.0, 52.0, 455.0), vel=(0.0, -150.0, 0.0),
                    rot=_rot_yaw(math.radians(-20.0)), boost=0.0,
                ), body=3),
            ],
            controls=lambda tick, car: NEUTRAL,
            notes="An airborne Dominus bumps a Breakout past supersonic speed. "
                  "Neither car uses boost.",
            checks=(
                TraceCheck(17, "car", 1, "is_supersonic", lambda v: not v,
                           "the Breakout starts below supersonic speed"),
                TraceCheck(18, "car", 1, "vel.x", lambda v: v > 2200.0,
                           "the bump takes the Breakout above supersonic speed"),
                TraceCheck(18, "car", 1, "is_supersonic", bool,
                           "the Breakout reports supersonic speed on the bump tick"),
            ),
        ),
        # The car starts on a big pad with an empty tank.
        _soccar(
            name="int_big_pad_pickup",
            ticks=4,
            cars=[
                CarSpec(0, grounded_state(pos=(3584.0, 0.0, 17.0), boost=0.0)),
            ],
            controls=lambda tick, car: NEUTRAL,
            notes=("The car rests on the +X big pad with zero boost. "
                   "The observed car boost reaches the full tank after one "
                   "step. The pad internal cooldown is not used."),
            checks=(
                TraceCheck(0, "car", 0, "boost", lambda v: v == 0.0,
                           "car boost starts empty"),
                TraceCheck(1, "car", 0, "boost", lambda v: v < 1.0,
                           "the first step does not collect the pad"),
                TraceCheck(2, "car", 0, "boost", lambda v: v > 99.0,
                           "big pad fills the observed car boost"),
            ),
        ),
        # The car stays on a small pad and collects again after a refill.
        _soccar(
            name="int_small_pad_refill",
            ticks=600,
            cars=[
                CarSpec(0, grounded_state(pos=(0.0, -4240.0, 17.0), boost=0.0)),
            ],
            controls=lambda tick, car: NEUTRAL,
            notes=("The car rests on a small pad with zero boost. The observed "
                   "boost rises at the first pickup and again after the pad "
                   "refill. The checks use the car boost amount at fixed ticks. "
                   "They do not read the pad cooldown."),
            checks=(
                TraceCheck(0, "car", 0, "boost", lambda v: v == 0.0,
                           "car boost starts empty"),
                TraceCheck(2, "car", 0, "boost",
                           lambda v: 11.0 < v < 13.0,
                           "first small-pad pickup is visible in car boost"),
                TraceCheck(482, "car", 0, "boost",
                           lambda v: v < 13.0,
                           "one pickup is visible before the refill"),
                TraceCheck(483, "car", 0, "boost",
                           lambda v: 23.0 < v < 25.0,
                           "second pickup is visible after the refill"),
            ),
        ),
        # Seeded mixed inputs around an explicit three-car ball contact.
        _soccar(
            name="int_mixed_contact_seed_11",
            ticks=120,
            cars=[
                CarSpec(0, grounded_state(pos=(100.0, -3000.0, 17.0),
                                          vel=(-400.0, 0.0, 0.0), boost=0.0)),
                CarSpec(1, grounded_state(pos=(-50.0, -2913.4, 17.0),
                                          vel=(200.0, 346.0, 0.0), boost=0.0)),
                CarSpec(0, grounded_state(pos=(-50.0, -3086.6, 17.0),
                                          vel=(200.0, -346.0, 0.0), boost=0.0)),
            ],
            controls=lambda tick, car: _mixed_controls(11, tick, car),
            seed=11,
            notes=("Three cars start in contact with the ball. Fixed-seed mixed "
                   "inputs then drive the rest of the run."),
            checks=(
                TraceCheck(15, "ball", -1, "pos.z", lambda v: v > 150.0,
                           "the ball leaves the ground after contact"),
                TraceCheck(30, "car", 0, "bump_cooldown_victim",
                           lambda v: v != 0,
                           "a car records a later car contact"),
            ),
        ),
        # A second seeded contact run with a different start and seed.
        _soccar(
            name="int_mixed_contact_seed_23",
            ticks=120,
            cars=[
                CarSpec(1, grounded_state(pos=(-100.0, -3000.0, 17.0),
                                          vel=(500.0, 0.0, 0.0), boost=0.0)),
                CarSpec(0, grounded_state(pos=(100.0, -3000.0, 17.0),
                                          vel=(-500.0, 0.0, 0.0), boost=0.0)),
                CarSpec(1, grounded_state(pos=(0.0, -3000.0, 120.0),
                                          vel=(0.0, 0.0, -200.0), boost=0.0)),
            ],
            controls=lambda tick, car: _mixed_controls(23, tick, car),
            seed=23,
            notes=("Two ground cars and one airborne car start at the ball. "
                   "Fixed-seed mixed inputs then drive the rest of the run."),
            checks=(
                TraceCheck(2, "car", 0, "has_world_contact", bool,
                           "the ground contact appears after the first step"),
                TraceCheck(30, "ball", -1, "pos.z", lambda v: v > 150.0,
                           "the ball leaves the ground after contact"),
                TraceCheck(30, "car", 2, "pos.z", lambda v: v > 250.0,
                           "the airborne car stays above the ground"),
            ),
        ),
        # Seeded mixed inputs in separated lanes. No car can touch another.
        _soccar(
            name="int_mixed_lanes_seed_37",
            ticks=240,
            cars=[
                CarSpec(0, grounded_state(pos=(-1000.0, -1500.0, 17.0),
                                          vel=(300.0, 0.0, 0.0), boost=0.0)),
                CarSpec(1, grounded_state(pos=(-1000.0, 0.0, 17.0),
                                          vel=(300.0, 0.0, 0.0), boost=0.0)),
                CarSpec(0, grounded_state(pos=(-1000.0, 1500.0, 17.0),
                                          vel=(300.0, 0.0, 0.0), boost=0.0)),
            ],
            controls=lambda tick, car: _lane_controls(37, tick, car),
            seed=37,
            notes=("Three cars run in fixed lanes with no steer input. "
                   "Fixed-seed mixed throttle, jump, and boost inputs keep "
                   "each car in its lane."),
            checks=(
                TraceCheck(239, "car", 0, "pos.y",
                           lambda v: abs(v + 1500.0) < 5.0,
                           "car 0 stays in its lane"),
                TraceCheck(239, "car", 1, "pos.y",
                           lambda v: abs(v) < 5.0,
                           "car 1 stays in its lane"),
                TraceCheck(239, "car", 2, "pos.y",
                           lambda v: abs(v - 1500.0) < 5.0,
                           "car 2 stays in its lane"),
                TraceCheck(239, "car", 0, "bump_cooldown_victim",
                           lambda v: v == 0,
                           "car 0 has no car contact"),
                TraceCheck(239, "car", 1, "bump_cooldown_victim",
                           lambda v: v == 0,
                           "car 1 has no car contact"),
                TraceCheck(239, "car", 2, "bump_cooldown_victim",
                           lambda v: v == 0,
                           "car 2 has no car contact"),
            ),
        ),
        # A second lane run with a different seed and lane spacing.
        _soccar(
            name="int_mixed_lanes_seed_53",
            ticks=240,
            cars=[
                CarSpec(1, grounded_state(pos=(-1000.0, -2000.0, 17.0),
                                          vel=(300.0, 0.0, 0.0), boost=0.0)),
                CarSpec(0, grounded_state(pos=(-1000.0, 0.0, 17.0),
                                          vel=(300.0, 0.0, 0.0), boost=0.0)),
                CarSpec(1, grounded_state(pos=(-1000.0, 2000.0, 17.0),
                                          vel=(300.0, 0.0, 0.0), boost=0.0)),
            ],
            controls=lambda tick, car: _lane_controls(53, tick, car),
            seed=53,
            notes=("Three cars run in wide fixed lanes with no steer input. "
                   "Fixed-seed mixed throttle, jump, and boost inputs keep "
                   "each car in its lane."),
            checks=(
                TraceCheck(239, "car", 0, "pos.y",
                           lambda v: abs(v + 2000.0) < 5.0,
                           "car 0 stays in its lane"),
                TraceCheck(239, "car", 1, "pos.y",
                           lambda v: abs(v) < 5.0,
                           "car 1 stays in its lane"),
                TraceCheck(239, "car", 2, "pos.y",
                           lambda v: abs(v - 2000.0) < 5.0,
                           "car 2 stays in its lane"),
                TraceCheck(239, "car", 0, "bump_cooldown_victim",
                           lambda v: v == 0,
                           "car 0 has no car contact"),
                TraceCheck(239, "car", 1, "bump_cooldown_victim",
                           lambda v: v == 0,
                           "car 1 has no car contact"),
                TraceCheck(239, "car", 2, "bump_cooldown_victim",
                           lambda v: v == 0,
                           "car 2 has no car contact"),
            ),
        ),
    ]
