//! Engine rotator conversions and quaternion helpers.
//!
//! The helpers apply the engine integer rotator rules and the 16384-entry
//! sine table. A full turn is 65536 rotator units. Sine lookup discards the
//! two lowest angle bits and wraps the table index.
//!
//! These conventions apply:
//!
//! * The forward axis is `+X`, the right axis is `+Y`, and the up axis is
//!   `+Z`.
//! * Directions are unitless.
//!
//! Keep the rounding rules and arithmetic order in these conversions.
//!
//! All quaternion helpers assume a finite unit quaternion. All direction
//! helpers assume finite input.

mod quaternion;

use std::f32::consts::PI;

use glam::{Mat3A, Quat, Vec3A};
use quaternion::quat_to_rotator;
pub(crate) use quaternion::{axes as quat_axes, rotate as quat_rotate};

use crate::{bullet::linear_math::basis_columns_from_quat, shared::round_ties_even};

/// Cosine phase offset in rotator units.
const QUARTER_TURN: i32 = 0x4000;

/// A UE3 rotator in 65536 units per turn.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct Rotator {
    /// Pitch in rotator units.
    pub pitch: i32,
    /// Yaw in rotator units.
    pub yaw: i32,
    /// Roll in rotator units.
    pub roll: i32,
}

/// One entry of the UE3 16384-entry sine table.
///
/// Form the argument in `f32` as `((j + j) * pi) * 2^-14`.
/// Use UCRT `sinf` rounding. A wider sine calculation changes the bits of
/// some entries.
#[inline]
#[must_use]
pub(crate) fn sin_tab(j: i32) -> f32 {
    let j = j as f32;
    let angle = ((j + j) * PI) * (1.0 / 16384.0);
    crate::shared::ucrt_math::ucrt_sinf(angle)
}

/// Sine-table value for an angle in 65536 units per turn.
#[inline]
#[must_use]
pub(crate) fn rotator_sin(angle: i32) -> f32 {
    sin_tab((angle >> 2) & 0x3FFF)
}

/// Yaw, pitch, and roll rounding for a quaternion rotator.
///
/// Compute `atan2(y, x) * 32768.0 / pi` in `f32`.
/// Then apply ties-to-even rounding to `2v + 0.5` and shift right by one.
/// Both inputs must be finite.
#[inline]
#[must_use]
pub(crate) fn rotator_units(y: f32, x: f32) -> i32 {
    let units = (y.atan2(x) * 32768.0) / PI;
    (round_ties_even(units + units + 0.5) as i32) >> 1
}

/// Yaw in rotator units for the dodge direction.
///
/// Compute `atan2(y, x) * (32768.0 / pi)` in `f32`.
/// Then apply ties-to-even rounding. Unlike [`rotator_units`], this function
/// does not double and offset the result before rounding.
#[inline]
#[must_use]
pub(crate) fn dodge_yaw_units(y: f32, x: f32) -> i32 {
    let units = y.atan2(x) * (32768.0 / PI);
    round_ties_even(units) as i32
}

/// Quaternion from an integer yaw rotator.
fn quat_from_yaw_rotator(yaw: i32) -> Quat {
    let sy = rotator_sin(yaw);
    let cy = rotator_sin(yaw + QUARTER_TURN);
    let cp = rotator_sin(QUARTER_TURN);
    let m = [
        [cy * cp, cp * sy, 0.0],
        [-(cp * sy), cy * cp, -0.0],
        [-0.0, 0.0, cp * cp],
    ];
    let tr = (m[1][1] + m[0][0]) + m[2][2];
    if tr > 0.0 {
        let inv_s = 1.0 / (tr + 1.0).sqrt();
        let s = inv_s * 0.5;
        Quat::from_xyzw(
            (m[1][2] - m[2][1]) * s,
            (m[2][0] - m[0][2]) * s,
            (m[0][1] - m[1][0]) * s,
            0.5 / inv_s,
        )
    } else {
        let i = if m[0][0] < m[1][1] { 1 } else { 0 };
        let i = if m[i][i] <= m[2][2] && m[2][2] != m[i][i] {
            2
        } else {
            i
        };
        let j = if i == 2 { 0 } else { i + 1 };
        let k = if j == 2 { 0 } else { j + 1 };
        let inv_s = 1.0 / (((m[i][i] - m[j][j]) - m[k][k]) + 1.0).sqrt();
        let s = inv_s * 0.5;
        let mut v = [0.0f32; 3];
        v[i] = 0.5 / inv_s;
        v[j] = (m[i][j] + m[j][i]) * s;
        v[k] = (m[i][k] + m[k][i]) * s;
        Quat::from_xyzw(v[0], v[1], v[2], (m[j][k] - m[k][j]) * s)
    }
}

/// Spawn basis from the engine rotator of the Blue-side yaw.
///
/// Names `yaw` in radians. Orange mirrors the yaw with a half turn.
#[must_use]
pub(crate) fn spawn_basis(yaw: f32, orange: bool) -> Mat3A {
    let units = (yaw * (32768.0 / PI) + 0.5) as i32;
    let q = quat_from_yaw_rotator(units);
    let q = if orange {
        let h = quat_from_yaw_rotator(0x8000);
        let (hw, hx, hy, hz) = (h.w, h.x, h.y, h.z);
        let (qw, qx, qy, qz) = (q.w, q.x, q.y, q.z);
        Quat::from_xyzw(
            ((hw * qx + hx * qw) + hy * qz) - hz * qy,
            ((hw * qy + hy * qw) + hz * qx) - hx * qz,
            ((hw * qz + hz * qw) + hx * qy) - hy * qx,
            ((hw * qw - hx * qx) - hy * qy) - hz * qz,
        )
    } else {
        q
    };
    basis_columns_from_quat(q)
}

/// Forward direction from a direction vector.
///
/// Round the supplied direction to rotator pitch and yaw with
/// [`rotator_units`]. Then construct the forward direction from the sine
/// table. Preserve the single-precision angle conversions.
#[inline]
#[must_use]
pub(crate) fn rotator_forward(forward: Vec3A) -> Vec3A {
    let yaw = rotator_units(forward.y, forward.x);
    let xy = f64::from(forward.y * forward.y + forward.x * forward.x).sqrt() as f32;
    let pitch = rotator_units(forward.z, xy);
    let cos_pitch = rotator_sin(pitch + QUARTER_TURN);
    Vec3A::new(
        cos_pitch * rotator_sin(yaw + QUARTER_TURN),
        cos_pitch * rotator_sin(yaw),
        rotator_sin(pitch),
    )
}

/// Up direction of the body from a unit quaternion.
///
/// Convert the quaternion to a rotator. Then evaluate the rotator up axis.
#[inline]
#[must_use]
pub(crate) fn auto_flip_up(q: Quat) -> Vec3A {
    rotator_up_axis(quat_to_rotator(q))
}

/// Horizontal dodge direction from a forward vector.
///
/// Round the horizontal direction to dodge yaw units with
/// [`dodge_yaw_units`]. Then evaluate the sine table at the yaw angle and at
/// the quarter-turn offset.
#[inline]
#[must_use]
pub(crate) fn dodge_direction(forward: Vec3A) -> Vec3A {
    let yaw = dodge_yaw_units(forward.y, forward.x);
    Vec3A::new(rotator_sin(yaw + QUARTER_TURN), rotator_sin(yaw), 0.0)
}

/// Up direction of a rotator.
#[inline]
#[must_use]
pub(crate) fn rotator_up_axis(r: Rotator) -> Vec3A {
    let sy = rotator_sin(r.yaw);
    let cy = rotator_sin(r.yaw + QUARTER_TURN);
    let sp = rotator_sin(r.pitch);
    let cp = rotator_sin(r.pitch + QUARTER_TURN);
    let sr = rotator_sin(r.roll);
    let cr = rotator_sin(r.roll + QUARTER_TURN);
    let cr_sp = cr * sp;
    Vec3A::new(-(cr_sp * cy + sy * sr), cy * sr - cr_sp * sy, cp * cr)
}

/// Derive pitch, yaw, and roll from basis columns with sine-table rounding.
fn rotator_from_axes(forward: Vec3A, right: Vec3A, up: Vec3A) -> Rotator {
    let yaw = rotator_units(forward.y, forward.x);
    let forward_xy = f64::from(forward.y * forward.y + forward.x * forward.x).sqrt() as f32;
    let pitch = rotator_units(forward.z, forward_xy);
    let sy = rotator_sin(yaw);
    let cy = rotator_sin(yaw + QUARTER_TURN);
    let z_dot = (up.y * cy + up.x * -sy) + up.z * -0.0;
    let y_dot = (right.y * cy + right.x * -sy) + right.z * -0.0;
    let roll = rotator_units(z_dot, y_dot);
    Rotator { pitch, yaw, roll }
}
