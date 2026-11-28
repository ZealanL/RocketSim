//! Shared inertia math for car torque paths.

use glam::{Mat3A, Vec3A};

/// Apply the local-inertia round trip to a world torque.
///
/// `basis` holds the tick-start body axes as columns. `inv_inertia_local`
/// holds the local inverse inertia diagonal. The function builds the world
/// inverse inertia rows, inverts them, and returns the angular velocity delta
/// through the inertia round trip.
///
/// Keep the operation order. It sets the low bits.
pub(super) fn torque_delta(basis: Mat3A, inv_inertia_local: Vec3A, torque: Vec3A) -> Vec3A {
    let basis_forward = basis.x_axis;
    let basis_right = basis.y_axis;
    let basis_up = basis.z_axis;
    let inv = inv_inertia_local;
    let basis = [
        [basis_forward.x, basis_right.x, basis_up.x],
        [basis_forward.y, basis_right.y, basis_up.y],
        [basis_forward.z, basis_right.z, basis_up.z],
    ];

    let mut rows = [[0.0f32; 3]; 3];
    for (row, basis_row) in rows.iter_mut().zip(basis) {
        let s0 = basis_row[0] * inv.x;
        let s1 = basis_row[1] * inv.y;
        let s2 = basis_row[2] * inv.z;

        for k in 0..3 {
            row[k] = (s0 * basis[k][0] + s1 * basis[k][1]) + s2 * basis[k][2];
        }
    }

    let inverse = inverse_rows(rows);
    let torque = [torque.x, torque.y, torque.z];

    let torque_impulse = [
        dot(inverse[0], torque),
        dot(inverse[1], torque),
        dot(inverse[2], torque),
    ];

    Vec3A::new(
        dot(rows[0], torque_impulse),
        dot(rows[1], torque_impulse),
        dot(rows[2], torque_impulse),
    )
}

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    (a[0] * b[0] + a[1] * b[1]) + a[2] * b[2]
}

fn cofactor(rows: [[f32; 3]; 3], r1: usize, c1: usize, r2: usize, c2: usize) -> f32 {
    rows[r1][c1] * rows[r2][c2] - rows[r1][c2] * rows[r2][c1]
}

fn inverse_rows(rows: [[f32; 3]; 3]) -> [[f32; 3]; 3] {
    let cx = cofactor(rows, 1, 1, 2, 2);
    let cy = cofactor(rows, 1, 2, 2, 0);
    let cz = cofactor(rows, 1, 0, 2, 1);

    let det = (rows[0][0] * cx + rows[0][1] * cy) + rows[0][2] * cz;
    let s = if det != 0.0 { 1.0 / det } else { 0.0 };

    [
        [
            cx * s,
            cofactor(rows, 0, 2, 2, 1) * s,
            cofactor(rows, 0, 1, 1, 2) * s,
        ],
        [
            cy * s,
            cofactor(rows, 0, 0, 2, 2) * s,
            cofactor(rows, 0, 2, 1, 0) * s,
        ],
        [
            cz * s,
            cofactor(rows, 0, 1, 2, 0) * s,
            cofactor(rows, 0, 0, 1, 1) * s,
        ],
    ]
}
