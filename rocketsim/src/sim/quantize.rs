use std::f32::consts::SQRT_2;

use glam::{Quat, Vec3A};

use crate::{
    bullet::{
        dynamics::rigid_body::{CollisionFlags, RigidBody},
        linear_math::{
            game_get_rotation_scalar, game_quat_normalize_scalar, game_set_rotation_scalar_columns,
        },
    },
    consts::{
        BT_TO_UU, UU_TO_BT,
        car::{MAX_ANG_SPEED, MAX_SPEED},
        quantize,
    },
    shared::round_ties_even_vec3a,
};

/// An extension of `Vec3A::signum` that keeps zero-components as zero (regardless of sign bit).
#[must_use]
fn vec3a_sign_3(v: Vec3A) -> Vec3A {
    let signum = v.signum();
    Vec3A::select(v.cmpeq(Vec3A::ZERO), Vec3A::ZERO, signum)
}

#[derive(Clone, Copy)]
enum VecQuantizeMode {
    Position,
    Velocity,
}

/// UE3-networking-style quantization of vectors.
#[must_use]
fn quantize_vec_ue3(vec: Vec3A, scale: f32, quantize_mode: VecQuantizeMode) -> Vec3A {
    match quantize_mode {
        VecQuantizeMode::Position => (vec * scale + 0.5).floor() * (1.0 / scale),
        VecQuantizeMode::Velocity => {
            let inv_scale = 1.0 / scale;
            let scaled = vec * scale;

            let rounded = truncate_scaled_velocity(scaled, inv_scale);

            const OFFSET_CORRECT_FRAC: f32 = 0.1;
            let offset_mag = OFFSET_CORRECT_FRAC * inv_scale;

            rounded + (vec3a_sign_3(rounded) * offset_mag)
        }
    }
}

/// Truncates each scaled velocity component to `i32` and multiplies it by
/// `inv_scale`.
///
/// The vector path applies to values with a magnitude below `2^31`. In that
/// range, truncation and the saturating `as i32` cast give the same integer.
/// The scalar path keeps the saturating cast for extreme values, NaN, and
/// infinities.
#[inline]
#[must_use]
fn truncate_scaled_velocity(scaled: Vec3A, inv_scale: f32) -> Vec3A {
    const INT_LIMIT: Vec3A = Vec3A::splat(2_147_483_648.0);

    if scaled.abs().cmplt(INT_LIMIT).all() {
        scaled.trunc() * inv_scale
    } else {
        let values = scaled.to_array();

        Vec3A::new(
            (values[0] as i32 as f32) * inv_scale,
            (values[1] as i32 as f32) * inv_scale,
            (values[2] as i32 as f32) * inv_scale,
        )
    }
}

const QUAT_COMPONENT_MAX: f32 = ((1 << 18) - 1) as f32;

fn quantize_quat_components(components: Vec3A) -> Vec3A {
    let v = ((components * SQRT_2) * 0.5 + 0.5) * QUAT_COMPONENT_MAX;
    let rounded = round_ties_even_vec3a((v + v) + 0.5);

    // For an integer, floor after halving gives the arithmetic right shift.
    // Use positive zero for negative values and NaNs, as the cast and clamp do.
    let halved = (rounded * 0.5).floor();
    let k = Vec3A::select(halved.cmpgt(Vec3A::ZERO), halved, Vec3A::ZERO)
        .min(Vec3A::splat(QUAT_COMPONENT_MAX));

    let r = k / QUAT_COMPONENT_MAX - 0.5;
    (r + r) * 0.707_106_77
}

fn game_rb_state_quantize_quat(q_in: Quat) -> Quat {
    let q = game_quat_normalize_scalar(q_in, 1e-8);
    let c = [q.x, q.y, q.z, q.w];
    let a = [c[0].abs(), c[1].abs(), c[2].abs(), c[3].abs()];

    let i01 = if a[0] < a[1] { 1 } else { 0 };
    let i23 = if a[2] < a[3] { 3 } else { 2 };
    let big = if a[i01] >= a[i23] { i01 } else { i23 };
    let sign = if c[big] < 0.0 { -1.0 } else { 1.0 };

    let mut d_input = [0.0; 3];
    let mut n = 0;
    for (i, &value) in c.iter().enumerate() {
        if i != big {
            d_input[n] = value * sign;
            n += 1;
        }
    }

    let d = quantize_quat_components(Vec3A::from_array(d_input)).to_array();

    let rest = ((1.0 - d[0] * d[0]) - d[1] * d[1]) - d[2] * d[2];

    debug_assert!(
        rest >= 0.0,
        "largest-component decode must have non-negative rest, got {rest}"
    );

    let dropped = rest.sqrt();
    let mut o = [0.0; 4];
    n = 0;

    for (i, slot) in o.iter_mut().enumerate() {
        *slot = if i == big {
            dropped
        } else {
            let value = d[n];
            n += 1;
            value
        };
    }

    game_quat_normalize_scalar(Quat::from_xyzw(o[0], o[1], o[2], o[3]), 1e-8)
}

/// Snap a position in Unreal units to the tick-start grid.
#[inline]
pub(super) fn position_uu(pos: Vec3A) -> Vec3A {
    quantize_vec_ue3(pos, quantize::POS_SCALE, VecQuantizeMode::Position)
}

/// Snap a velocity in Unreal units to the tick-start grid.
#[inline]
pub(super) fn velocity_uu(vel: Vec3A) -> Vec3A {
    quantize_vec_ue3(vel, quantize::VEL_SCALE, VecQuantizeMode::Velocity)
}

/// Quantize position, orientation, linear velocity, and angular velocity.
/// Leave orientation unchanged when angular motion is disabled.
pub(super) fn quantize(body: &mut RigidBody) {
    quantize_from_vel_uu(body, body.lin_vel * BT_TO_UU);
}

/// Cap the car's speed in Unreal units before snapping to the grid.
/// A unit round trip between the cap and the snap can cross a grid boundary.
pub(super) fn limit_and_quantize_car(body: &mut RigidBody) {
    let vel_uu = limit_length(body.lin_vel * BT_TO_UU, MAX_SPEED);
    body.set_ang_vel(limit_length(body.ang_vel, MAX_ANG_SPEED));

    quantize_from_vel_uu(body, vel_uu);
}

/// Correct speed overshoot from the quantization offset before cars interact.
pub(super) fn reproject_car_velocities(body: &mut RigidBody) {
    body.set_lin_vel(limit_length(body.lin_vel, MAX_SPEED * UU_TO_BT));
    body.set_ang_vel(limit_length(body.ang_vel, MAX_ANG_SPEED));
}

#[inline]
pub(super) fn limit_length(vel: Vec3A, max: f32) -> Vec3A {
    let len_sq = vel.length_squared();
    if max * max < len_sq {
        (vel * (1.0 / len_sq.sqrt())) * max
    } else {
        vel
    }
}

fn quantize_from_vel_uu(body: &mut RigidBody, vel_uu: Vec3A) {
    let new_pos = position_uu(body.get_world_pos() * BT_TO_UU) * UU_TO_BT;
    let new_vel = velocity_uu(vel_uu) * UU_TO_BT;
    let new_ang_vel = quantize_vec_ue3(
        body.ang_vel,
        quantize::ANG_VEL_SCALE,
        VecQuantizeMode::Velocity,
    );

    body.set_world_pos(new_pos);
    body.set_lin_vel(new_vel);
    body.set_ang_vel(new_ang_vel);

    if body.collision_flags & CollisionFlags::NoAngularMotion != 0 {
        return;
    }

    let mut trans = *body.get_world_trans();
    let basis = trans.matrix3;
    let rot = game_rb_state_quantize_quat(game_get_rotation_scalar(
        basis.x_axis,
        basis.y_axis,
        basis.z_axis,
    ));

    trans.matrix3 = game_set_rotation_scalar_columns(rot);
    body.set_world_trans_and_rot(trans, rot);
}
