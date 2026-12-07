"""Deterministic car state and control boundary cases.

Each scenario probes one car-side boundary group: body presets, dodge
directions, flip cancel, the second-jump delay limit, supersonic timer limits,
boost near-empty and latch behavior, nondefault import state, the pitch-lock
restart timer, control clamping and sign edges, and goal-floor wheel contacts.
Bodies start apart unless a case needs contact.

Import with the harness helpers in ``compare.py`` and ``scenario_input.py``.
"""

from __future__ import annotations

import math

from scenario_input import (
    NEUTRAL,
    ZERO3,
    BallInput,
    CarSpec,
    Controls,
    Scenario,
    TraceCheck,
    airborne_state,
    grounded_state,
)

# The public body preset order from the harness README.
BODY_PRESETS: tuple[tuple[str, int], ...] = (
    ("octane", 0),
    ("dominus", 1),
    ("plank", 2),
    ("breakout", 3),
    ("hybrid", 4),
    ("merc", 5),
    ("psyclops", 6),
)

VOID_BALL = BallInput(pos=(0.0, 3500.0, 800.0))
SOCCAR_BALL = BallInput(pos=(0.0, 3500.0, 93.15))

# One body per row, far enough apart to avoid car contact.
BODY_Y = tuple(-2700.0 + index * 900.0 for index in range(len(BODY_PRESETS)))


def _scenario(name: str, mode: int, ticks: int, cars, controls, notes: str, checks=()):
    """Build a scenario with the common single-ball setup."""
    return Scenario(
        name=name,
        mode=mode,
        ticks=ticks,
        no_ball_rot=0,
        ball=SOCCAR_BALL if mode == 0 else VOID_BALL,
        cars=cars,
        controls=controls,
        notes=notes,
        checks=checks,
    )


def _air_state(y: float, z: float = 1000.0, **overrides):
    return airborne_state(pos=(0.0, y, z), **overrides)


def _ground_car(body: int, y: float, **overrides) -> CarSpec:
    return CarSpec(0, grounded_state(pos=(0.0, y, 17.0), **overrides), body)


def _void_car(y: float, body: int = 0, **overrides) -> CarSpec:
    return CarSpec(0, _air_state(y, **overrides), body)


def _all_ground_cars(**overrides) -> list[CarSpec]:
    return [
        _ground_car(body, BODY_Y[index], **overrides)
        for index, (_, body) in enumerate(BODY_PRESETS)
    ]


def _all_void_cars(**overrides) -> list[CarSpec]:
    return [
        _void_car(BODY_Y[index], body, **overrides)
        for index, (_, body) in enumerate(BODY_PRESETS)
    ]


def _dodge_state(y: float, *, air_time_since_jump: float = 0.2, **overrides):
    return _air_state(
        y,
        z=600.0,
        has_jumped=1,
        is_jumping=0,
        has_double_jumped=0,
        has_flipped=0,
        air_time=0.5,
        air_time_since_jump=air_time_since_jump,
        has_prev_controls=1,
        prev_controls=Controls(),
        **overrides,
    )


def _dodge_car(y: float, velocity=ZERO3, **overrides) -> CarSpec:
    return CarSpec(0, _dodge_state(y, vel=velocity, **overrides), 0)


def _flipping_state(y: float, flip_time: float, rel_torque, **overrides):
    return _air_state(
        y,
        z=700.0,
        has_jumped=1,
        is_jumping=0,
        has_double_jumped=0,
        has_flipped=1,
        is_flipping=1,
        flip_rel_torque=rel_torque,
        flip_time=flip_time,
        air_time=0.6,
        air_time_since_jump=0.4,
        has_prev_controls=1,
        prev_controls=Controls(),
        **overrides,
    )


def _constant(controls: Controls):
    return lambda tick, car: controls


def _per_car(inputs: tuple[Controls, ...]):
    return lambda tick, car: inputs[car]


def _first_tick(inputs: tuple[Controls, ...]):
    def controls(tick: int, car: int) -> Controls:
        if tick != 0:
            return NEUTRAL
        return inputs[car]

    return controls


def _is_false(value) -> bool:
    return not value


def _eq(expected):
    return lambda value: value == expected


def _near(expected):
    return lambda value: abs(value - expected) < 1e-6


def _car_checks(rows) -> tuple[TraceCheck, ...]:
    return tuple(
        TraceCheck(tick, "car", car, field, test, description)
        for tick, car, field, test, description in rows
    )


def _body_checks(rows) -> tuple[TraceCheck, ...]:
    return tuple(
        TraceCheck(tick, "car", index, field, test, f"{name} {label}")
        for index, (name, _) in enumerate(BODY_PRESETS)
        for tick, field, test, label in rows
    )


def _dodge_scenario(name: str, ticks: int, rows, notes: str) -> Scenario:
    """Build a first-tick dodge case.

    Each row is ``(y, velocity, controls, flip description, witnesses)``.
    A witness is ``(field, test, description)``.
    """
    cars = [_dodge_car(y, velocity) for y, velocity, _, _, _ in rows]
    checks = tuple(
        TraceCheck(1, "car", car, field, test, description)
        for car, (_, _, _, flip_description, witnesses) in enumerate(rows)
        for field, test, description in (
            ("has_flipped", bool, flip_description),
            *witnesses,
        )
    )
    return _scenario(
        name, 1, ticks,
        cars,
        _first_tick(tuple(controls for _, _, controls, _, _ in rows)),
        notes,
        checks,
    )


def _body_presets_ground_jump() -> Scenario:
    def controls(tick: int, car: int) -> Controls:
        if tick < 3:
            return Controls(jump=1)
        if tick < 50:
            return Controls(pitch=0.4, yaw=-0.3, roll=0.6)
        return NEUTRAL

    return _scenario(
        "car_body_presets_ground_jump", 0, 60,
        _all_ground_cars(),
        controls,
        "All seven body presets jump from the floor, then apply pitch, yaw, "
        "and roll in the air. The bodies start apart.",
        _body_checks(
            (
                (1, "has_jumped", bool, "starts a jump"),
                (1, "pos.z", lambda v: v > 18.0, "rises above rest height"),
                (20, "is_on_ground", _is_false, "is airborne at tick 20"),
                (20, "ang_vel.x", lambda v: abs(v) > 0.1, "roll control changes angular velocity"),
                (20, "ang_vel.y", lambda v: abs(v) > 0.1, "pitch control changes angular velocity"),
                (20, "ang_vel.z", lambda v: abs(v) > 0.1, "yaw control changes angular velocity"),
            )
        ),
    )


def _body_presets_air_control() -> Scenario:
    return _scenario(
        "car_body_presets_air_control_boost", 1, 30,
        _all_void_cars(boost=100.0),
        _constant(Controls(throttle=1.0, pitch=0.4, yaw=-0.3, roll=0.6, boost=1)),
        "All seven body presets use the same air control and boost input. "
        "Each preset must rotate and drain boost. The bodies start apart.",
        _body_checks(
            (
                (1, "is_boosting", bool, "boosts in the air"),
                (10, "ang_vel.x", lambda v: abs(v) > 0.1, "air roll changes angular velocity"),
                (10, "ang_vel.y", lambda v: abs(v) > 0.1, "air pitch changes angular velocity"),
                (10, "ang_vel.z", lambda v: abs(v) > 0.1, "air yaw changes angular velocity"),
                (20, "boost", lambda v: v < 100.0, "boost drains"),
            )
        ),
    )


def _body_presets_ground_drive() -> Scenario:
    return _scenario(
        "car_body_presets_ground_drive", 0, 70,
        _all_ground_cars(),
        _constant(Controls(throttle=1.0)),
        "All seven body presets drive forward on the floor. The bodies start apart.",
        _body_checks(((60, "vel.x", lambda v: v > 100.0, "drives forward"),)),
    )


def _dodge_cardinal() -> Scenario:
    return _dodge_scenario(
        "car_dodge_cardinal", 8,
        (
            (-1800.0, ZERO3, Controls(jump=1, pitch=1.0), "positive pitch dodge flips",
             (("vel.x", lambda v: v < -100.0, "positive pitch dodge moves backward"),)),
            (-600.0, ZERO3, Controls(jump=1, pitch=-1.0), "negative pitch dodge flips",
             (("vel.x", lambda v: v > 100.0, "negative pitch dodge moves forward"),)),
            (600.0, ZERO3, Controls(jump=1, yaw=1.0), "positive yaw dodge flips",
             (("vel.y", lambda v: v > 100.0, "positive yaw dodge moves right"),)),
            (1800.0, ZERO3, Controls(jump=1, yaw=-1.0), "negative yaw dodge flips",
             (("vel.y", lambda v: v < -100.0, "negative yaw dodge moves left"),)),
        ),
        "Four airborne cars press jump with one cardinal dodge axis each. "
        "The bodies start apart.",
    )


def _dodge_diagonal() -> Scenario:
    return _dodge_scenario(
        "car_dodge_diagonal", 8,
        (
            (-2500.0, ZERO3, Controls(jump=1, pitch=1.0, yaw=1.0), "back-left diagonal flips",
             (("vel.x", lambda v: v < -100.0, "diagonal has -X motion"),
              ("vel.y", lambda v: v > 100.0, "diagonal has +Y motion"))),
            (-1500.0, ZERO3, Controls(jump=1, pitch=1.0, yaw=-1.0), "back-right diagonal flips",
             (("vel.x", lambda v: v < -100.0, "diagonal has -X motion"),
              ("vel.y", lambda v: v < -100.0, "diagonal has -Y motion"))),
            (-500.0, ZERO3, Controls(jump=1, pitch=-1.0, yaw=1.0), "front-left diagonal flips",
             (("vel.x", lambda v: v > 100.0, "diagonal has +X motion"),
              ("vel.y", lambda v: v > 100.0, "diagonal has +Y motion"))),
            (500.0, ZERO3, Controls(jump=1, pitch=-1.0, yaw=-1.0), "front-right diagonal flips",
             (("vel.x", lambda v: v > 100.0, "diagonal has +X motion"),
              ("vel.y", lambda v: v < -100.0, "diagonal has -Y motion"))),
            (1500.0, ZERO3, Controls(jump=1, pitch=1.0, roll=1.0), "pitch-roll diagonal flips",
             (("vel.x", lambda v: v < -100.0, "roll folds into -X motion"),
              ("vel.y", lambda v: v > 100.0, "roll folds into +Y motion"))),
            (2500.0, ZERO3, Controls(jump=1, pitch=-1.0, roll=-1.0),
             "opposite pitch-roll diagonal flips",
             (("vel.x", lambda v: v > 100.0, "roll folds into +X motion"),
              ("vel.y", lambda v: v < -100.0, "roll folds into -Y motion"))),
        ),
        "Six airborne cars press jump with diagonal dodge inputs. The last "
        "two use roll, which folds into the side direction. The bodies start apart.",
    )


def _dodge_speed_sign() -> Scenario:
    # Pitch -1 is a forward dodge: it adds +X velocity. Pitch +1 is a
    # backward dodge. Forward speed changes the scale of each component.
    return _dodge_scenario(
        "car_dodge_speed_sign", 8,
        (
            (-1800.0, (1200.0, 0.0, 0.0), Controls(jump=1, pitch=-1.0),
             "forward dodge flips",
             (("vel.x", lambda v: v > 1200.0, "forward dodge adds speed along travel"),)),
            (-600.0, (1200.0, 0.0, 0.0), Controls(jump=1, pitch=1.0),
             "backward dodge flips",
             (("vel.x", lambda v: v < 800.0, "backward dodge removes speed along travel"),)),
            (600.0, (-1200.0, 0.0, 0.0), Controls(jump=1, pitch=-1.0),
             "reverse-travel dodge flips",
             (("vel.x", lambda v: v > -1200.0, "reverse-travel dodge opposes travel"),)),
            (1800.0, (-1200.0, 0.0, 0.0), Controls(jump=1, pitch=1.0),
             "reverse-travel opposite dodge flips",
             (("vel.x", lambda v: v < -1200.0, "reverse-travel dodge adds speed along travel"),)),
        ),
        "Four airborne cars dodge with and against the sign of their forward "
        "speed. The state velocity sets the direction. The bodies start apart.",
    )


def _flip_pitch_cancel() -> Scenario:
    # A positive flip torque on Y is cancelled by a positive pitch input once
    # the previous flip time reaches the cancel gate.
    rel_torque = (0.0, 1.0, 0.0)
    return _scenario(
        "car_flip_pitch_cancel", 1, 20,
        [
            CarSpec(0, _flipping_state(-2000.0, 0.1, rel_torque)),
            CarSpec(0, _flipping_state(0.0, 0.1, rel_torque)),
            CarSpec(0, _flipping_state(2000.0, 0.02, rel_torque)),
        ],
        _per_car((Controls(pitch=1.0), NEUTRAL, NEUTRAL)),
        "Car 0 holds a pitch input that cancels its flip torque. Car 1 has "
        "no cancel. Car 2 starts below the cancel gate, so its torque applies "
        "for the first ticks. The bodies start apart.",
        _car_checks(
            (
                (1, 0, "is_flipping", bool, "cancel car is still flipping"),
                (1, 1, "is_flipping", bool, "uncancelled car is still flipping"),
                (4, 0, "ang_vel.y", lambda v: abs(v) < 0.5, "pitch cancel removes flip torque"),
                (4, 1, "ang_vel.y", lambda v: abs(v) > 1.0,
                 "uncancelled flip builds angular velocity"),
                (3, 2, "ang_vel.y", lambda v: abs(v) > 1.0,
                 "cancel gate does not apply before its minimum time"),
            )
        ),
    )


def _second_jump_boundary() -> Scenario:
    rows = (
        (-1800.0, 1.24, Controls(jump=1)),
        (-600.0, 1.25, Controls(jump=1)),
        (600.0, 1.24, Controls(jump=1, pitch=1.0)),
        (1800.0, 1.25, Controls(jump=1, pitch=1.0)),
    )
    return _scenario(
        "car_second_jump_boundary", 1, 8,
        [_dodge_car(y, air_time_since_jump=air_time) for y, air_time, _ in rows],
        _first_tick(tuple(controls for _, _, controls in rows)),
        "Cars 0 and 2 press inside the second-jump delay. Cars 1 and 3 "
        "press at the limit. Cars 2 and 3 add a pitch input to request a "
        "flip. The bodies start apart.",
        _car_checks(
            (
                (1, 0, "has_double_jumped", bool, "inside-delay jump becomes a double jump"),
                (1, 1, "has_double_jumped", _is_false, "at-limit jump is rejected"),
                (1, 2, "has_flipped", bool, "inside-delay directional jump flips"),
                (1, 3, "has_flipped", _is_false, "at-limit directional jump is rejected"),
            )
        ),
    )


def _supersonic_thresholds() -> Scenario:
    rows = (
        (-2500.0, 2400.0, 0, 0.0),
        (-1500.0, 2150.0, 1, 0.98),
        (-500.0, 2150.0, 1, 0.995),
        (500.0, 2000.0, 1, 0.5),
        (1500.0, 2199.0, 0, 0.0),
        (2500.0, 2200.0, 0, 0.0),
    )
    return _scenario(
        "car_supersonic_thresholds", 1, 4,
        [
            _void_car(
                y,
                vel=(speed, 0.0, 0.0),
                is_supersonic=supersonic,
                supersonic_grace_timer=grace,
            )
            for y, speed, supersonic, grace in rows
        ],
        _constant(NEUTRAL),
        "Six airborne cars probe the supersonic start speed, the maintain "
        "minimum, and the one-second grace limit. The bodies start apart.",
        _car_checks(
            (
                (1, 0, "is_supersonic", bool, "speed above start speed sets supersonic"),
                (1, 1, "is_supersonic", bool, "grace below the limit keeps supersonic"),
                (1, 2, "is_supersonic", _is_false, "grace at the limit removes supersonic"),
                (1, 2, "supersonic_grace_timer", _eq(0.0), "grace timer resets on loss"),
                (1, 3, "is_supersonic", _is_false,
                 "speed below maintain minimum removes supersonic"),
                (1, 4, "is_supersonic", _is_false,
                 "speed below start speed stays non-supersonic"),
                (1, 5, "is_supersonic", bool, "speed at start speed sets supersonic"),
            )
        ),
    )


def _boost_near_empty_and_latch() -> Scenario:
    rows = (
        (-2000.0, {"boost": 0.1}),
        (-1000.0, {"boost": 50.0, "is_boosting": 1}),
        (0.0, {"boost": 0.0}),
        (1000.0, {"boost": 0.3}),
        (2000.0, {"boost": 100.0, "is_boosting": 1, "boosting_time": 0.2}),
    )
    return _scenario(
        "car_boost_near_empty_and_latch", 1, 20,
        [_void_car(y, **state) for y, state in rows],
        _per_car(
            (
                Controls(boost=1),
                NEUTRAL,
                Controls(boost=1),
                Controls(boost=1),
                NEUTRAL,
            )
        ),
        "Cars 0 and 3 are near empty. Car 1 has an active boost latch with "
        "the boost button released. Car 2 has no boost. Car 4 has an "
        "expired latch. The bodies start apart.",
        _car_checks(
            (
                (1, 0, "is_boosting", bool, "a non-empty tank starts boosting"),
                (1, 0, "boost", _near(0.1),
                 "the start tick does not drain the tank"),
                (2, 0, "boost", _eq(0.0), "near-empty tank reaches zero on the next tick"),
                (2, 0, "is_boosting", _is_false, "empty tank stops boosting"),
                (1, 1, "boost", lambda v: v < 50.0, "latched boost drains without the button"),
                (3, 1, "is_boosting", bool, "boost latch holds after release"),
                (12, 1, "is_boosting", bool, "boost latch holds to the minimum time"),
                (13, 1, "is_boosting", _is_false, "boost latch releases at the minimum time"),
                (1, 2, "is_boosting", _is_false, "zero tank cannot start a boost"),
                (1, 3, "boost", _near(0.3),
                 "the start tick does not drain the small tank"),
                (2, 3, "boost", lambda v: 0.0 < v < 0.05, "one drain leaves a small amount"),
                (3, 3, "boost", _eq(0.0), "the next drain empties the small tank"),
                (1, 4, "is_boosting", _is_false, "expired latch does not boost"),
            )
        ),
    )


def _import_nondefault_state() -> Scenario:
    previous = Controls(
        throttle=0.5,
        steer=-0.25,
        pitch=0.25,
        yaw=-0.5,
        roll=0.75,
        jump=1,
        boost=1,
        handbrake=0,
    )
    imported = _air_state(
        -1500.0,
        vel=(100.0, 0.0, 0.0),
        controls=Controls(
            throttle=1.0,
            steer=-1.0,
            pitch=0.5,
            yaw=-0.5,
            roll=1.0,
            jump=1,
            boost=0,
            handbrake=1,
        ),
        has_jumped=1,
        has_double_jumped=0,
        has_flipped=0,
        jump_ticks=5,
        is_jumping=1,
        jump_hold_broken=0,
        air_time=0.5,
        air_time_since_jump=0.5,
        boost=42.5,
        handbrake_val=0.37,
        is_supersonic=1,
        supersonic_grace_timer=0.25,
        time_since_boosted=0.1,
        boosting_time=0.2,
        is_boosting=0,
        bump_cooldown_timer=0.13,
        bump_cooldown_victim=2,
        last_extra_hit_tick=123,
        has_last_extra_hit_tick=1,
        is_on_ground=0,
        wheels_with_contact=(1, 0, 1, 0),
        has_world_contact=0,
        has_prev_controls=1,
        prev_controls=previous,
    )

    flipping = _flipping_state(1500.0, 0.2, (0.5, 0.5, 0.0))
    flipping.boost = 10.0

    return _scenario(
        "car_import_nondefault_state", 1, 70,
        [
            CarSpec(0, imported),
            _void_car(2500.0, boost=20.0),
            CarSpec(0, flipping),
            _void_car(
                -2500.0,
                has_jumped=1,
                has_double_jumped=1,
                air_time=0.7,
                air_time_since_jump=0.3,
                boost=7.0,
                has_prev_controls=1,
                prev_controls=Controls(),
            ),
        ],
        _per_car((imported.controls, NEUTRAL, NEUTRAL, NEUTRAL)),
        "Car 0 imports nondefault jump, boost, supersonic, bump, hit, and "
        "contact-cache values. Car 1 is the bump victim target. Car 2 "
        "imports an active flip. Car 3 imports a double jump. The bodies "
        "start apart.",
        _car_checks(
            (
                (0, 0, "jump_ticks", _eq(5), "import keeps the jump tick count"),
                (0, 0, "is_jumping", bool, "import keeps the jump state"),
                (0, 0, "air_time", _eq(0.5), "import keeps air time"),
                (0, 0, "air_time_since_jump", _eq(0.5),
                 "import keeps time since jump"),
                (0, 0, "boost", _eq(42.5), "import keeps boost"),
                (0, 0, "handbrake_val", _near(0.37),
                 "import keeps the handbrake value"),
                (0, 0, "is_supersonic", bool, "import keeps the supersonic flag"),
                (0, 0, "supersonic_grace_timer", _eq(0.25),
                 "import keeps the grace timer"),
                (0, 0, "time_since_boosted", _near(0.1),
                 "import keeps the time since boost"),
                (0, 0, "boosting_time", _near(0.2),
                 "import keeps the boosting time"),
                (0, 0, "bump_cooldown_timer", _near(0.13),
                 "import keeps the bump cooldown"),
                (0, 0, "bump_cooldown_victim", _eq(2), "import keeps the bump victim"),
                (0, 0, "last_extra_hit_tick", _eq(123),
                 "import keeps the last extra hit tick"),
                (0, 0, "wheel0_contact", bool, "import keeps the first wheel contact"),
                (0, 0, "wheel1_contact", _is_false, "import keeps the second wheel contact"),
                (0, 0, "wheel2_contact", bool, "import keeps the third wheel contact"),
                (0, 0, "wheel3_contact", _is_false, "import keeps the fourth wheel contact"),
                (0, 0, "prev_controls.throttle", _eq(0.5),
                 "import keeps the previous throttle"),
                (0, 0, "prev_controls.jump", bool, "import keeps the previous jump input"),
                (1, 0, "jump_ticks", _eq(6), "the imported jump advances one tick"),
                (1, 0, "bump_cooldown_timer", lambda v: 0.0 < v < 0.13,
                 "the imported bump cooldown decays"),
                (1, 0, "prev_controls.throttle", _eq(1.0),
                 "the previous controls update from the imported controls"),
                (1, 0, "is_supersonic", _is_false,
                 "low speed clears the imported supersonic flag"),
                (0, 2, "flip_time", _near(0.2), "import keeps flip time"),
                (0, 2, "is_flipping", bool, "import keeps the flipping state"),
                (1, 2, "flip_time", lambda v: v > 0.2, "the imported flip timer advances"),
                (0, 3, "has_double_jumped", bool, "import keeps the double-jump flag"),
                (1, 3, "air_time", lambda v: v > 0.7,
                 "the imported double-jump air time advances"),
            )
        ),
    )


def _control_clamp_and_sign() -> Scenario:
    inputs = (
        Controls(throttle=2.0),
        Controls(throttle=-2.0),
        Controls(throttle=1.0, steer=1.0),
        Controls(throttle=1.0, steer=-1.0),
        Controls(
            throttle=-0.0,
            steer=-0.0,
            pitch=-0.0,
            yaw=-0.0,
            roll=-0.0,
        ),
    )
    return _scenario(
        "car_control_clamp_and_sign", 0, 70,
        [
            _ground_car(0, BODY_Y[index], controls=inputs[index])
            for index in range(len(inputs))
        ],
        _per_car(inputs),
        "Cars 0 to 3 use out-of-range throttle and steer values. Car 4 "
        "uses negative zero on every analog axis. The bodies start apart.",
        _car_checks(
            (
                (0, 0, "controls.throttle", _eq(2.0),
                 "the raw over-range throttle is exported"),
                (40, 0, "vel.x", lambda v: v > 100.0,
                 "positive out-of-range throttle still drives forward"),
                (40, 1, "vel.x", lambda v: v < 0.0,
                 "negative out-of-range throttle still drives backward"),
                (30, 2, "rot.f.y", lambda v: v > 0.1, "positive steer turns one way"),
                (30, 3, "rot.f.y", lambda v: v < -0.1, "negative steer turns the other way"),
                (0, 4, "controls.throttle", lambda v: math.copysign(1.0, v) < 0.0,
                 "negative zero throttle keeps its sign"),
                (30, 4, "vel.x", lambda v: abs(v) < 1.0,
                 "negative zero throttle does not drive"),
            )
        ),
    )


def _air_control_clamp_and_sign() -> Scenario:
    inputs = (
        Controls(pitch=2.0),
        Controls(pitch=-2.0),
        Controls(yaw=2.0),
        Controls(roll=2.0),
        Controls(pitch=0.5, yaw=-0.5, roll=0.5),
    )
    rows = (-2000.0, -1000.0, 0.0, 1000.0, 2000.0)
    return _scenario(
        "car_air_control_clamp_and_sign", 1, 12,
        [
            _void_car(y, z=900.0, controls=inputs[index], has_jumped=1, air_time=0.5)
            for index, y in enumerate(rows)
        ],
        _per_car(inputs),
        "Cars 0 to 3 use out-of-range air control on one axis. Car 4 uses "
        "in-range values on all axes. The bodies start apart.",
        _car_checks(
            (
                (0, 0, "controls.pitch", _eq(2.0),
                 "the raw over-range pitch is exported"),
                (1, 0, "ang_vel.y", lambda v: v < -0.1, "positive pitch turns one way"),
                (1, 1, "ang_vel.y", lambda v: v > 0.1, "negative pitch turns the other way"),
                (1, 2, "ang_vel.z", lambda v: v > 0.05, "positive yaw turns around up"),
                (1, 3, "ang_vel.x", lambda v: v < -0.1, "positive roll turns around forward"),
                (1, 4, "ang_vel.x", lambda v: v < -0.02, "in-range roll keeps its sign"),
                (1, 4, "ang_vel.y", lambda v: v < -0.02, "in-range pitch keeps its sign"),
                (1, 4, "ang_vel.z", lambda v: v < -0.02, "in-range yaw keeps its sign"),
            )
        ),
    )


def _jump_hold_boundaries() -> Scenario:
    def controls(tick: int, car: int) -> Controls:
        if car == 0:
            return Controls(jump=1) if tick == 0 else NEUTRAL
        if car == 1:
            return Controls(jump=1) if tick < 24 else NEUTRAL
        return Controls(jump=1) if (tick == 0 or 10 <= tick < 20) else NEUTRAL

    return _scenario(
        "car_jump_hold_boundaries", 0, 30,
        [
            _ground_car(0, -1500.0),
            _ground_car(0, 0.0),
            _ground_car(0, 1500.0),
        ],
        controls,
        "Car 0 presses jump for one tick. Car 1 holds jump for the maximum "
        "24 ticks. Car 2 releases and re-presses after the minimum. The "
        "bodies start apart.",
        _car_checks(
            (
                (1, 0, "has_jumped", bool, "one-tick press starts a jump"),
                (3, 0, "is_jumping", bool, "one-tick press sustains to the minimum"),
                (4, 0, "is_jumping", _is_false, "one-tick press ends after the minimum"),
                (24, 1, "is_jumping", bool, "a 24-tick hold sustains to the limit"),
                (25, 1, "is_jumping", _is_false, "a 24-tick hold ends after the limit"),
                (9, 2, "is_jumping", _is_false, "released hold ends the jump"),
                (11, 2, "is_jumping", _is_false,
                 "a re-press does not resume a broken hold"),
            )
        ),
    )


def _pitch_lock_restart_timer() -> Scenario:
    rows = (
        (-1500.0, 0.05, 1),
        (0.0, 0.31, 1),
        (1500.0, 0.0, 0),
    )
    return _scenario(
        "car_pitch_lock_restart_timer", 1, 1,
        [
            _void_car(
                y,
                has_jumped=1,
                has_double_jumped=double_jumped,
                flip_time=flip_time,
                ang_vel=(0.0, 0.05, 0.0),
            )
            for y, flip_time, double_jumped in rows
        ],
        _constant(Controls(pitch=1.0)),
        "Three airborne cars have no active flip and full pitch input. "
        "Flip times 0.05 and 0.31 are inside and outside the restart-timer "
        "pitch lock. A zero timer is unstarted and does not lock. The bodies "
        "start apart.",
        _car_checks(
            (
                (1, 0, "ang_vel.y", lambda v: 0.0 < v < 0.05,
                 "locked pitch damps the seeded angular velocity without command torque"),
                (1, 1, "ang_vel.y", lambda v: v < 0.0,
                 "expired lock applies the pitch command torque"),
                (1, 2, "ang_vel.y", lambda v: v < 0.0,
                 "an unstarted timer applies the pitch command torque"),
                (1, 0, "flip_time", lambda v: v > 0.05, "the lock timer advances"),
                (1, 1, "flip_time", lambda v: v > 0.31, "the expired timer advances"),
                (1, 2, "flip_time", lambda v: v > 0.0, "the unstarted timer starts"),
            )
        ),
    )


def _psyclops_autoflip() -> Scenario:
    upside_down = (1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0)

    def controls(tick: int, car: int) -> Controls:
        return Controls(throttle=1.0, steer=1.0, jump=1 if tick % 24 < 3 else 0)

    return _scenario(
        "car_psyclops_autoflip", 0, 120,
        [
            _void_car(-1500.0, 6, z=80.0, rot=upside_down, boost=0.0),
            _void_car(1500.0, 6, z=80.0, boost=0.0),
        ],
        controls,
        "Two Psyclops cars start near the floor with full stick. Car 0 "
        "starts upside down and can auto-flip after ground contact. Car 1 "
        "starts upright. The bodies start apart.",
        _car_checks(
            (
                (25, 0, "is_auto_flipping", bool,
                 "the upside-down Psyclops starts an auto-flip"),
                (25, 1, "is_auto_flipping", _is_false,
                 "the upright Psyclops does not auto-flip"),
            )
        ),
    )


def _body_presets_steer_and_powerslide() -> Scenario:
    def controls(tick: int, _car: int) -> Controls:
        return Controls(throttle=1.0, steer=-0.5, handbrake=int(tick >= 60))

    return _scenario(
        "car_body_presets_steer_and_powerslide", 0, 120,
        _all_ground_cars(),
        controls,
        "All seven presets steer for 60 ticks, then add handbrake for 60 ticks. "
        "The cars start apart and do not touch the ball.",
        _body_checks(
            (
                (60, "ang_vel.z", lambda v: abs(v) > 0.05, "turns before handbrake"),
                (120, "handbrake_val", lambda v: v > 0.9, "applies full handbrake"),
            )
        ),
    )


def _goal_floor_nose_down_landing() -> Scenario:
    pitch = math.radians(30.0)
    c, s = math.cos(pitch), math.sin(pitch)
    nose_down = (c, 0.0, -s, 0.0, 1.0, 0.0, s, 0.0, c)
    car = CarSpec(0, _air_state(5400.0, z=150.0, rot=nose_down, vel=(0.0, 0.0, -600.0)))

    return Scenario(
        name="car_goal_floor_nose_down_landing",
        mode=0,
        ticks=21,
        no_ball_rot=0,
        ball=BallInput(pos=(0.0, -3000.0, 93.15)),
        cars=[car],
        controls=_constant(NEUTRAL),
        notes="An Octane drops nose-down onto the floor inside the +Y goal.",
        checks=_car_checks(
            (
                (18, 0, "wheel0_contact", _is_false, "front left wheel is clear of the floor"),
                (19, 0, "wheel0_contact", bool, "front left wheel touches the goal floor"),
                (19, 0, "wheel1_contact", bool, "front right wheel touches the goal floor"),
                (21, 0, "has_world_contact", _is_false, "the car body stays clear of the floor"),
            )
        ),
        exercises_mesh_contact=True,
    )


def scenarios() -> list[Scenario]:
    """Return the deterministic car boundary scenarios."""
    return [
        _body_presets_ground_jump(),
        _body_presets_air_control(),
        _body_presets_ground_drive(),
        _body_presets_steer_and_powerslide(),
        _dodge_cardinal(),
        _dodge_diagonal(),
        _dodge_speed_sign(),
        _flip_pitch_cancel(),
        _second_jump_boundary(),
        _supersonic_thresholds(),
        _boost_near_empty_and_latch(),
        _import_nondefault_state(),
        _control_clamp_and_sign(),
        _air_control_clamp_and_sign(),
        _jump_hold_boundaries(),
        _pitch_lock_restart_timer(),
        _psyclops_autoflip(),
        _goal_floor_nose_down_landing(),
    ]
