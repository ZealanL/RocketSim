//! Shared inertia math for car torque paths.

use glam::{Mat3A, Vec3A};

use crate::{
    bullet::{
        dynamics::rigid_body::{Impulse, RigidBody},
        linear_math::{cross_unfused, world_inverse_inertia},
    },
    consts::TICK_TIME,
};

/// Apply the local-inertia round trip to a world torque.
pub(super) fn torque_delta(basis: Mat3A, inv_inertia_local: Vec3A, torque: Vec3A) -> Vec3A {
    let rows = world_inverse_inertia(basis, inv_inertia_local);
    let impulse = world_inertia_columns(rows) * torque;

    rows.transpose_mul_vec3a(impulse)
}

/// Convert each world torque before adding it to the force accumulator.
/// Apply the inverse tensor and tick duration once to the sum.
#[inline]
pub(super) fn apply_world_torques(body: &mut RigidBody, torques: &[Vec3A]) {
    let mut torques = torques
        .iter()
        .copied()
        .filter(|&torque| torque != Vec3A::ZERO);
    let Some(first) = torques.next() else { return };
    let inverse_inertia = body.inv_inertia_tensor_world;
    let inertia = world_inertia_columns(inverse_inertia);
    let sum = torques.fold(inertia * first, |sum, torque| sum + inertia * torque);
    let angular_delta = (inverse_inertia * sum) * TICK_TIME;
    body.add_impulse(Impulse::Angular(angular_delta), false, true);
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
