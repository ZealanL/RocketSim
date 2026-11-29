use std::f32::consts::SQRT_2;

use glam::{Mat3A, Quat, Vec3A};

use crate::{
    bullet::{
        dynamics::rigid_body::{CollisionFlags, RigidBody},
        linear_math::{
            basis_columns_from_quat, normalize_quat, quat_from_basis_columns, rot_mat_from_quat,
        },
    },
    consts::{
        BT_TO_UU, UU_TO_BT,
        car::{MAX_ANG_SPEED, MAX_SPEED},
        quantize,
    },
    shared::round_ties_even_vec3a,
    sim::ue3::auto_flip_up,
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

fn quantize_quat(q_in: Quat) -> Quat {
    let q = normalize_quat(q_in, 1e-8);

    let c0 = q.x;
    let c1 = q.y;
    let c2 = q.z;
    let c3 = q.w;
    let a0 = c0.abs();
    let a1 = c1.abs();
    let a2 = c2.abs();
    let a3 = c3.abs();

    // Keep the original comparison order and tie rules. A tie between the
    // first pair picks the first lane. A tie between the two pairs picks the
    // first pair.
    let i01 = if a0 < a1 { 1 } else { 0 };
    let i23 = if a2 < a3 { 3 } else { 2 };
    let best01 = if i01 == 1 { a1 } else { a0 };
    let best23 = if i23 == 3 { a3 } else { a2 };
    let pick01 = best01 >= best23;
    let big = if pick01 { i01 } else { i23 };
    let big_c = if pick01 {
        if i01 == 0 { c0 } else { c1 }
    } else if i23 == 2 {
        c2
    } else {
        c3
    };
    let sign = if big_c < 0.0 { -1.0 } else { 1.0 };

    // Pack the three lanes that are not the largest one. The order is the
    // ascending source order that the removed-index loop produced. Keep the
    // same value times sign multiply.
    let d0 = if big == 0 { c1 } else { c0 };
    let d1 = if big <= 1 { c2 } else { c1 };
    let d2 = if big < 3 { c3 } else { c2 };

    let d = quantize_quat_components(Vec3A::new(d0 * sign, d1 * sign, d2 * sign)).to_array();

    // Keep the left-to-right subtraction order for the rest term.
    let rest = ((1.0 - d[0] * d[0]) - d[1] * d[1]) - d[2] * d[2];

    debug_assert!(
        rest >= 0.0,
        "largest-component decode must have non-negative rest, got {rest}"
    );

    let dropped = rest.sqrt();

    // Scatter the packed lanes back around the dropped lane. Each source
    // index keeps the same lane value that the scatter loop gave it.
    let o0 = if big == 0 { dropped } else { d[0] };
    let o1 = if big == 1 {
        dropped
    } else if big == 0 {
        d[0]
    } else {
        d[1]
    };
    let o2 = if big == 2 {
        dropped
    } else if big == 3 {
        d[2]
    } else {
        d[1]
    };
    let o3 = if big == 3 { dropped } else { d[2] };

    normalize_quat(Quat::from_xyzw(o0, o1, o2, o3), 1e-8)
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

/// Exported rotation matrix for a car that becomes demolished in this tick.
///
/// Build the matrix from the frozen tick-start quaternion, not from the
/// tick-start basis.
pub(super) fn demolished_rot_mat(tick_start_basis: Mat3A) -> Mat3A {
    let rot = tick_start_quat(tick_start_basis);
    rot_mat_from_quat(rot)
}

/// Up direction for a grounded bump at the tick start.
///
/// Use the rotator form of the tick-start quaternion, not the basis columns.
pub(super) fn tick_start_up_axis(tick_start_basis: Mat3A) -> Vec3A {
    auto_flip_up(tick_start_quat(tick_start_basis))
}

fn tick_start_quat(tick_start_basis: Mat3A) -> Quat {
    quantize_quat(quat_from_basis_columns(
        tick_start_basis.x_axis,
        tick_start_basis.y_axis,
        tick_start_basis.z_axis,
    ))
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
    let rot = quantize_quat(quat_from_basis_columns(
        basis.x_axis,
        basis.y_axis,
        basis.z_axis,
    ));

    trans.matrix3 = basis_columns_from_quat(rot);
    body.set_world_trans_and_rot(trans, rot);
}
