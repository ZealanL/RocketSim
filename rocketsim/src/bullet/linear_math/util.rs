use std::f32::consts::FRAC_1_SQRT_2;

use glam::{Mat3A, Vec3A, Vec3Swizzles, Vec4};

/// Cross product with a separate round for each product.
///
/// `Vec3A::cross` can fuse one product with the subtraction on some targets.
#[inline]
pub(crate) fn cross_unfused(a: Vec3A, b: Vec3A) -> Vec3A {
    a.yzx() * b.zxy() - a.zxy() * b.yzx()
}

/// Build `basis * diag(local) * basis.transpose()` in column order.
///
/// Scale the rows before the final product. Scaling the columns first yields
/// the transpose in exact arithmetic but can give different `f32` bits.
#[inline]
pub(crate) fn world_inverse_inertia(basis: Mat3A, local: Vec3A) -> Mat3A {
    let mut scaled_rows = basis.transpose();
    scaled_rows.x_axis *= local;
    scaled_rows.y_axis *= local;
    scaled_rows.z_axis *= local;

    basis * scaled_rows
}

#[inline]
pub fn interpolate_3(v0: Vec3A, v1: Vec3A, rt: f32) -> Vec3A {
    let s = 1.0 - rt;
    s * v0 + rt * v1
}

pub fn plane_space_1(n: Vec3A) -> Vec3A {
    if n.z.abs() > FRAC_1_SQRT_2 {
        let a = n.y * n.y + n.z * n.z;
        let k = a.sqrt().recip();
        Vec3A::new(0., -n.z * k, n.y * k)
    } else {
        let a = n.x * n.x + n.y * n.y;
        let k = a.sqrt().recip();
        Vec3A::new(-n.y * k, n.x * k, 0.)
    }
}

pub fn max_dot(simd_points: &[[Vec4; 3]], points: &[Vec3A], direction: Vec3A) -> Vec3A {
    let mut max_dot = f32::NEG_INFINITY;
    let mut support_vertex = Vec3A::ZERO;

    let dir_x = Vec4::splat(direction.x);
    let dir_y = Vec4::splat(direction.y);
    let dir_z = Vec4::splat(direction.z);

    for (i, pts) in simd_points.iter().enumerate() {
        let dots = pts[0] * dir_x + pts[1] * dir_y + pts[2] * dir_z;

        let this_max_dot = dots.max_element();
        if this_max_dot > max_dot {
            max_dot = this_max_dot;
            support_vertex = points[i * 4 + dots.max_position()];
        }
    }

    for &point in &points[simd_points.len() * 4..] {
        let dot = direction.dot(point);
        if dot > max_dot {
            support_vertex = point;
            max_dot = dot;
        }
    }

    support_vertex
}
