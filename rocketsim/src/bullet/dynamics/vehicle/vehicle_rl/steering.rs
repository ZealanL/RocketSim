//! Steered axle direction for a front wheel.

#[cfg(target_arch = "x86_64")]
use std::arch::is_x86_feature_detected;
use std::f32::consts::FRAC_PI_4;

use glam::{Quat, Vec3A};

use crate::{
    bullet::linear_math::basis_columns_from_quat,
    shared::math::{cosf, reduced_sin_cosf, sinf},
};

/// Right column of a steered wheel, in world space.
///
/// `car_up` is the rotation axis. `car_right` is the chassis right axis in
/// world space. `steer_angle` is the steer angle in radians.
///
/// The helper builds a quaternion for `steer_angle` about `car_up`, converts
/// it to a rotation matrix, and multiplies the matrix by `car_right`. The
/// helper scales by the scalar value `2 / |q|^2`.
///
/// `car_up` must be finite and nonzero. Normalize its contribution when
/// constructing the quaternion. The caller supplies the chassis basis.
pub(super) fn steered_right_column(car_up: Vec3A, car_right: Vec3A, steer_angle: f32) -> Vec3A {
    let up = car_up;
    let half_angle = steer_angle * 0.5;
    let (sin_value, cos_value) = sin_cos(half_angle);

    // Use the half angle directly when it is zero and the axis is non-zero.
    // The division then has a zero numerator and no zero divisor.
    let sin_scale = if half_angle == 0.0 && up.length_squared() > 0.0 {
        half_angle
    } else {
        sin_value / up.length()
    };

    let cos_half = if half_angle == 0.0 { 1.0 } else { cos_value };

    let q = Quat::from_vec4((up * sin_scale).extend(cos_half));
    basis_columns_from_quat(q) * car_right
}

#[inline]
fn sin_cos(x: f32) -> (f32, f32) {
    #[cfg(target_arch = "x86_64")]
    if is_x86_feature_detected!("fma") {
        // SAFETY: The runtime check reported FMA support.
        return unsafe { sin_cos_fma(x) };
    }
    sin_cos_impl(x)
}

#[inline(always)]
fn sin_cos_impl(x: f32) -> (f32, f32) {
    if x.abs() <= FRAC_PI_4 {
        reduced_sin_cosf(x)
    } else {
        sin_cos_wide(x)
    }
}

#[cold]
#[inline(never)]
fn sin_cos_wide(x: f32) -> (f32, f32) {
    (sinf(x), cosf(x))
}

#[cfg(target_arch = "x86_64")]
#[target_feature(enable = "fma")]
fn sin_cos_fma(x: f32) -> (f32, f32) {
    sin_cos_impl(x)
}
