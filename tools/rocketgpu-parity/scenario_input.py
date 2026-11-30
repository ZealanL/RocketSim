"""Shared input types for the binary parity scenarios."""

from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import Callable

U64_MAX = (1 << 64) - 1
IDENTITY_ROT = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
ZERO3 = (0.0, 0.0, 0.0)
MODE_NAMES = {0: "soccar", 1: "void", 2: "heatseeker", 3: "snowday"}


@dataclass(frozen=True)
class Controls:
    throttle: float = 0.0
    steer: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    roll: float = 0.0
    jump: int = 0
    boost: int = 0
    handbrake: int = 0

    def pack(self) -> bytes:
        return struct.pack(
            "<5fIII",
            self.throttle,
            self.steer,
            self.pitch,
            self.yaw,
            self.roll,
            self.jump,
            self.boost,
            self.handbrake,
        )


NEUTRAL = Controls()


@dataclass
class CarStateInput:
    pos: tuple[float, float, float] = (0.0, 0.0, 17.0)
    rot: tuple[float, ...] = IDENTITY_ROT
    vel: tuple[float, float, float] = ZERO3
    ang_vel: tuple[float, float, float] = ZERO3
    controls: Controls = NEUTRAL
    has_jumped: int = 0
    has_double_jumped: int = 0
    has_flipped: int = 0
    flip_rel_torque: tuple[float, float, float] = ZERO3
    jump_ticks: int = 0
    flip_time: float = 0.0
    is_flipping: int = 0
    is_jumping: int = 0
    jump_hold_broken: int = 0
    air_time: float = 0.0
    air_time_since_jump: float = 0.0
    boost: float = 33.3
    handbrake_val: float = 0.0
    is_supersonic: int = 0
    supersonic_grace_timer: float = 0.0
    time_since_boosted: float = 0.0
    boosting_time: float = 0.0
    is_boosting: int = 0
    is_auto_flipping: int = 0
    auto_flip_timer: float = 0.0
    auto_flip_torque_scale: float = 0.0
    bump_cooldown_timer: float = 0.0
    bump_cooldown_victim: int = 0
    last_extra_hit_tick: int = U64_MAX
    has_last_extra_hit_tick: int = 0
    is_demoed: int = 0
    demo_respawn_timer: float = 0.0
    is_on_ground: int = 1
    wheels_with_contact: tuple[int, int, int, int] = (1, 1, 1, 1)
    has_world_contact: int = 0
    world_contact_normal: tuple[float, float, float] = ZERO3
    has_prev_controls: int = 1
    prev_controls: Controls = NEUTRAL

    def pack(self) -> bytes:
        out = bytearray()
        out += struct.pack("<3f", *self.pos)
        out += struct.pack("<9f", *self.rot)
        out += struct.pack("<3f", *self.vel)
        out += struct.pack("<3f", *self.ang_vel)
        out += self.controls.pack()
        out += struct.pack(
            "<III",
            self.has_jumped,
            self.has_double_jumped,
            self.has_flipped,
        )
        out += struct.pack("<3f", *self.flip_rel_torque)
        out += struct.pack("<I", self.jump_ticks)
        out += struct.pack("<f", self.flip_time)
        out += struct.pack(
            "<III",
            self.is_flipping,
            self.is_jumping,
            self.jump_hold_broken,
        )
        out += struct.pack("<2f", self.air_time, self.air_time_since_jump)
        out += struct.pack("<f", self.boost)
        out += struct.pack("<f", self.handbrake_val)
        out += struct.pack("<I", self.is_supersonic)
        out += struct.pack(
            "<2f", self.supersonic_grace_timer, self.time_since_boosted
        )
        out += struct.pack("<f", self.boosting_time)
        out += struct.pack("<I", self.is_boosting)
        out += struct.pack("<I", self.is_auto_flipping)
        out += struct.pack("<2f", self.auto_flip_timer, self.auto_flip_torque_scale)
        out += struct.pack("<f", self.bump_cooldown_timer)
        out += struct.pack("<I", self.bump_cooldown_victim)
        out += struct.pack("<Q", self.last_extra_hit_tick)
        out += struct.pack("<I", self.has_last_extra_hit_tick)
        out += struct.pack("<I", self.is_demoed)
        out += struct.pack("<f", self.demo_respawn_timer)
        out += struct.pack("<I", self.is_on_ground)
        out += struct.pack("<4I", *self.wheels_with_contact)
        out += struct.pack("<I", self.has_world_contact)
        out += struct.pack("<3f", *self.world_contact_normal)
        out += struct.pack("<I", self.has_prev_controls)
        out += self.prev_controls.pack()
        return bytes(out)


@dataclass
class BallInput:
    pos: tuple[float, float, float] = (0.0, 0.0, 93.15)
    rot: tuple[float, ...] = IDENTITY_ROT
    vel: tuple[float, float, float] = ZERO3
    ang_vel: tuple[float, float, float] = ZERO3

    def pack(self) -> bytes:
        return struct.pack("<18f", *self.pos, *self.rot, *self.vel, *self.ang_vel)


@dataclass
class CarSpec:
    team: int
    state: CarStateInput
    body: int = 0  # 0 Octane, 1 Dominus, 2 Plank, 3 Breakout, 4 Hybrid, 5 Merc, 6 Psyclops


@dataclass(frozen=True)
class TraceCheck:
    tick: int
    entity: str
    index: int
    field: str
    test: Callable[[float | int | bool], bool]
    description: str


@dataclass
class Scenario:
    name: str
    mode: int  # Wire mode. See MODE_NAMES.
    ticks: int
    no_ball_rot: int
    ball: BallInput
    cars: list[CarSpec]
    controls: Callable[[int, int], Controls]
    seed: int = 0
    notes: str = ""
    checks: tuple[TraceCheck, ...] = ()
    exercises_mesh_contact: bool = False
    group: str = ""


def airborne_state(**overrides) -> CarStateInput:
    state = CarStateInput(
        is_on_ground=0,
        wheels_with_contact=(0, 0, 0, 0),
        air_time=0.5,
        air_time_since_jump=0.5,
    )
    for key, value in overrides.items():
        setattr(state, key, value)
    return state


def grounded_state(**overrides) -> CarStateInput:
    state = CarStateInput()
    for key, value in overrides.items():
        setattr(state, key, value)
    return state
