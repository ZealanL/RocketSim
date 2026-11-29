//! Steered axle direction for a front wheel.

use glam::{Mat3A, Vec3A};

use crate::shared::math::{cosf, sinf};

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

    let qx = up.x * sin_scale;
    let qy = up.y * sin_scale;
    let qz = up.z * sin_scale;
    let qw = cos_half;

    let s = 2.0 / (((qx * qx + qy * qy) + qz * qz) + qw * qw);
    let xs = qx * s;
    let ys = qy * s;
    let zs = qz * s;

    let wx = qw * xs;
    let wy = qw * ys;
    let wz = qw * zs;

    let xx = qx * xs;
    let xy = qx * ys;
    let xz = qx * zs;
    let yy = qy * ys;
    let yz = qy * zs;
    let zz = qz * zs;

    let col0 = Vec3A::new(1.0 - (yy + zz), xy + wz, xz - wy);
    let col1 = Vec3A::new(xy - wz, 1.0 - (xx + zz), yz + wx);
    let col2 = Vec3A::new(xz + wy, yz - wx, 1.0 - (xx + yy));

    Mat3A::from_cols(col0, col1, col2) * car_right
}

#[inline]
fn sin_cos(x: f32) -> (f32, f32) {
    #[cfg(target_arch = "x86_64")]
    {
        if std::arch::is_x86_feature_detected!("fma") {
            // SAFETY: The runtime check reported FMA support.
            return unsafe { sin_cos_fma(x) };
        }
    }
    (sinf(x), cosf(x))
}

#[cfg(target_arch = "x86_64")]
#[target_feature(enable = "fma")]
unsafe fn sin_cos_fma(x: f32) -> (f32, f32) {
    (sinf(x), cosf(x))
}
