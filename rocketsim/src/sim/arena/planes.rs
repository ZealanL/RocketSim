//! Build the static plane shapes for the arena.

use glam::{Affine3A, Mat3A, Vec3A};

use crate::{
    GameMode,
    bullet::collision::shapes::static_plane_shape::{PlaneContactFrame, StaticPlaneShape},
    consts::{
        UU_TO_BT,
        arena::{
            SOCCAR_AXIS_ALIGNED_BASIS_ROWS, SOCCAR_CEILING_BASIS_ROWS,
            SOCCAR_GOAL_FLOOR_HALF_EXTENTS_BT, SOCCAR_GOAL_FLOOR_Y_UU,
            SOCCAR_NEG_X_NORMAL_BASIS_ROWS, SOCCAR_POS_X_NORMAL_BASIS_ROWS,
            SOCCAR_POS_X_WALL_INWARD_NORMAL, SOCCAR_SIDE_WALL_ORIGIN_Z_UU,
        },
    },
};

/// Build an arena plane and return its origin in Bullet units.
pub(super) fn arena_plane(
    game_mode: GameMode,
    mut pos_uu: Vec3A,
    axis_normal: Vec3A,
) -> (StaticPlaneShape, Vec3A) {
    let contact_frame = if game_mode == GameMode::Soccar {
        if axis_normal.x.abs() > 0.5 {
            pos_uu.z = SOCCAR_SIDE_WALL_ORIGIN_Z_UU;
        }

        Some(soccar_plane_contact_frame(axis_normal, pos_uu * UU_TO_BT))
    } else {
        None
    };

    let pos_bt = pos_uu * UU_TO_BT;
    let trans = Affine3A {
        matrix3: Mat3A::IDENTITY,
        translation: pos_bt,
    };

    // Bound the wall by its arena axis. Rounding in the sphere contact
    // frame must not turn an axis-aligned wall into a world-wide pair.
    let mut plane = StaticPlaneShape::new(trans, axis_normal, contact_frame, None);
    if let Some(frame) = contact_frame {
        // Match the native ray fractions and off-axis normals. Keep the
        // contact plane and its axis-aligned bounds unchanged.
        plane = plane.with_plane_offset_fraction();
        if axis_normal.x < -0.5 {
            plane = plane.with_ray_normal(SOCCAR_POS_X_WALL_INWARD_NORMAL);
        } else if axis_normal.z < -0.5 {
            plane = plane.with_ray_normal(frame.basis.z_axis);
        }
    }
    (plane, pos_bt)
}

/// Build the two bounded goal-floor contact planes and their origins.
pub(super) fn soccar_goal_floors() -> [(StaticPlaneShape, Vec3A); 2] {
    [-SOCCAR_GOAL_FLOOR_Y_UU, SOCCAR_GOAL_FLOOR_Y_UU].map(|y| {
        let origin = Vec3A::new(0.0, y * UU_TO_BT, 0.0);
        let trans = Affine3A::from_translation(origin.into());
        let frame = soccar_plane_contact_frame(Vec3A::Z, origin);

        let plane = StaticPlaneShape::new(
            trans,
            Vec3A::Z,
            Some(frame),
            Some(SOCCAR_GOAL_FLOOR_HALF_EXTENTS_BT),
        );
        (plane, origin)
    })
}

/// Build the Soccar plane contact frame for a plane normal and origin.
///
/// Select the fixed basis rows for the plane. Assemble the rows in X, Y, Z
/// order. `origin_bt` is in Bullet units.
fn soccar_plane_contact_frame(axis_normal: Vec3A, origin_bt: Vec3A) -> PlaneContactFrame {
    let rows = if axis_normal.z < -0.5 {
        SOCCAR_CEILING_BASIS_ROWS
    } else if axis_normal.x > 0.5 {
        SOCCAR_POS_X_NORMAL_BASIS_ROWS
    } else if axis_normal.x < -0.5 {
        SOCCAR_NEG_X_NORMAL_BASIS_ROWS
    } else {
        SOCCAR_AXIS_ALIGNED_BASIS_ROWS
    };

    PlaneContactFrame {
        basis: Mat3A::from_rows(rows[0], rows[1], rows[2]),
        origin: origin_bt,
    }
}
