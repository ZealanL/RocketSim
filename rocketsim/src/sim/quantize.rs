use std::f32::consts::SQRT_2;
#[cfg(all(target_arch = "x86_64", target_feature = "sse2"))]
use std::{
    arch::x86_64::{__m128, _mm_cvtepi32_ps, _mm_cvttps_epi32},
    mem::transmute,
};

use glam::{Mat3A, Quat, Vec3A, Vec4, Vec4Swizzles};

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
    sim::ue3::auto_flip_up,
};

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
            let offset = Vec3A::splat(offset_mag).copysign(rounded);
            rounded + Vec3A::select(rounded.cmpeq(Vec3A::ZERO), Vec3A::ZERO, offset)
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
        // The range check already handles the exceptional cases that glam
        // checks in its general truncation path.
        #[cfg(all(target_arch = "x86_64", target_feature = "sse2"))]
        let rounded = {
            // SAFETY: Both representations hold four f32 lanes. Using an
            // array also works when glam uses scalar storage.
            let [x, y, z, _] = unsafe {
                let v = transmute::<[f32; 4], __m128>(scaled.extend(0.0).to_array());
                transmute::<__m128, [f32; 4]>(_mm_cvtepi32_ps(_mm_cvttps_epi32(v)))
            };
            Vec3A::new(x, y, z)
        };
        #[cfg(not(all(target_arch = "x86_64", target_feature = "sse2")))]
        let rounded = scaled.trunc();

        rounded * inv_scale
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
    let k = pack_quat_components((v + v) + 0.5);

    let r = k / QUAT_COMPONENT_MAX - 0.5;
    (r + r) * 0.707_106_77
}

fn pack_quat_components(doubled: Vec3A) -> Vec3A {
    // Clamp before rounding. Both endpoints are even integers. NaN and
    // negative values map to zero, as in the integer cast and clamp.
    let bounded = Vec3A::select(doubled.cmpgt(Vec3A::ZERO), doubled, Vec3A::ZERO)
        .min(Vec3A::splat(QUAT_COMPONENT_MAX * 2.0));

    // Adding 2^23 rounds a nonnegative value to the nearest even integer.
    const INTEGER_BIAS: f32 = 8_388_608.0;
    let rounded = (bounded + INTEGER_BIAS) - INTEGER_BIAS;

    // After halving, each lane is either an integer or a half-integer.
    // Subtract a quarter so rounding gives the integer part in both cases.
    let halved = rounded * 0.5 - 0.25;
    (halved + INTEGER_BIAS) - INTEGER_BIAS
}

fn quantize_quat(q_in: Quat) -> Quat {
    let q = normalize_quat(q_in, 1e-8);

    let q = Vec4::from(q);
    let abs = q.abs();

    // A tie selects the earlier component. Select a winner within each
    // pair, then compare the two winners.
    let y_wins = abs.x < abs.y;
    let w_wins = abs.z < abs.w;
    let xy = if y_wins { abs.y } else { abs.x };
    let zw = if w_wins { abs.w } else { abs.z };
    let (packed, dropped_idx) = if xy >= zw {
        if y_wins { (q.xzwy(), 1) } else { (q.yzwx(), 0) }
    } else if w_wins {
        (q, 3)
    } else {
        (q.xywz(), 2)
    };

    // Keep the other components in source order with the dropped one last.
    let sign = if packed.w < 0.0 { -1.0 } else { 1.0 };
    let d = quantize_quat_components(Vec3A::from_vec4(packed) * sign);

    // Keep the left-to-right subtraction order for the rest term.
    let sq = d * d;
    let rest = ((1.0 - sq.x) - sq.y) - sq.z;

    debug_assert!(
        rest >= 0.0,
        "largest-component decode must have non-negative rest, got {rest}"
    );

    let decoded = d.extend(rest.sqrt());
    let rotation = match dropped_idx {
        0 => decoded.wxyz(),
        1 => decoded.xwyz(),
        2 => decoded.xywz(),
        _ => decoded,
    };
    normalize_quat(Quat::from_vec4(rotation), 1e-8)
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
/// Leave orientation unchanged when angular motion is disabled. Return the
/// quantized linear velocity in Unreal units, before the unit conversion.
pub(super) fn quantize(body: &mut RigidBody) -> Vec3A {
    let snapped_pos = position_uu(body.get_world_pos() * BT_TO_UU);
    quantize_motion(body, snapped_pos, body.lin_vel * BT_TO_UU)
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
///
/// `snapped_pos` is the position already snapped in Unreal units.
/// Return the quantized velocity in Unreal units for contact callbacks.
pub(super) fn limit_and_quantize_car(body: &mut RigidBody, snapped_pos: Vec3A) -> Vec3A {
    let vel_uu = limit_length(body.lin_vel * BT_TO_UU, MAX_SPEED);
    body.set_ang_vel(limit_length(body.ang_vel, MAX_ANG_SPEED));

    quantize_motion(body, snapped_pos, vel_uu)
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

fn quantize_motion(body: &mut RigidBody, snapped_pos: Vec3A, vel_uu: Vec3A) -> Vec3A {
    let new_pos = snapped_pos * UU_TO_BT;
    let new_vel = velocity_uu(vel_uu);
    let new_ang_vel = quantize_vec_ue3(
        body.ang_vel,
        quantize::ANG_VEL_SCALE,
        VecQuantizeMode::Velocity,
    );

    body.set_world_pos(new_pos);
    body.set_lin_vel(new_vel * UU_TO_BT);
    body.set_ang_vel(new_ang_vel);

    if body.collision_flags & CollisionFlags::NoAngularMotion != 0 {
        return new_vel;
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
    new_vel
}
