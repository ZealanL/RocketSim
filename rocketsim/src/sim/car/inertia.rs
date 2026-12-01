//! Shared inertia math for car torque paths.

use glam::{Mat3A, Vec3A};

use crate::bullet::linear_math::{cross_unfused, world_inverse_inertia};

/// Apply the local-inertia round trip to a world torque.
pub(super) fn torque_delta(basis: Mat3A, inv_inertia_local: Vec3A, torque: Vec3A) -> Vec3A {
    let rows = world_inverse_inertia(basis, inv_inertia_local);
    let impulse = world_inertia_columns(rows) * torque;

    rows.transpose_mul_vec3a(impulse)
}

/// Apply the same round trip with the transposed final product for auto-roll.
///
/// The world tensor is not exactly symmetric in `f32`.
pub(super) fn torque_delta_transposed(
    basis: Mat3A,
    inv_inertia_local: Vec3A,
    torque: Vec3A,
) -> Vec3A {
    let rows = world_inverse_inertia(basis, inv_inertia_local);
    let impulse = world_inertia_columns(rows) * torque;

    rows * impulse
}

/// Invert a world inverse-inertia tensor whose rows are stored as columns.
///
/// Compute the determinant from the first row. The cofactor and sum order
/// affect the low bits. A zero determinant uses a zero scale.
#[inline]
pub(super) fn world_inertia_columns(rows: Mat3A) -> Mat3A {
    let a = rows.x_axis;
    let b = rows.y_axis;
    let c = rows.z_axis;

    let cofactors = Mat3A::from_cols(
        cross_unfused(b, c),
        cross_unfused(c, a),
        cross_unfused(a, b),
    );
    let det = a.dot(cofactors.x_axis);
    let scale = if det != 0.0 { 1.0 / det } else { 0.0 };

    cofactors * scale
}
