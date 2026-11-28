use glam::{Affine3A, Mat3A, Vec3A};

use super::collision_obj_wrapper::RigidBodyWrapper;
use crate::bullet::{
    collision::{
        narrowphase::persistent_manifold::{ContactAddedCallback, PersistentManifold},
        shapes::{
            collision_shape::CollisionShapes,
            static_plane_shape::{PlaneContactFrame, StaticPlaneShape},
        },
    },
    dynamics::rigid_body::RigidBody,
};

pub fn process_collision<T: ContactAddedCallback>(
    convex_obj: &RigidBodyWrapper,
    plane_obj: &RigidBody,
    plane_shape: &StaticPlaneShape,
    contact_added_callback: &mut T,
    out: &mut Option<PersistentManifold>,
) {
    debug_assert!(out.is_none());

    let convex_aabb = convex_obj.get_aabb();
    if !convex_aabb.intersects(&plane_shape.aabb_cache) {
        return;
    }

    process_collision_after_gate(
        convex_obj,
        plane_obj,
        plane_shape,
        contact_added_callback,
        out,
    );
}

/// Sphere contact against a plane that carries a game-plane frame.
///
/// Project the sphere support point onto the plane. Transform the lever arm
/// through the sphere basis. Return the inward normal, the projected point,
/// and the signed distance.
fn sphere_contact_in_plane_frame(
    convex_obj: &RigidBodyWrapper,
    contact_frame: PlaneContactFrame,
) -> Option<(Vec3A, Vec3A, f32)> {
    let CollisionShapes::Sphere(sphere) = convex_obj.obj.get_collision_shape() else {
        return None;
    };

    let radius = sphere.get_radius();

    let basis = convex_obj.world_trans.matrix3;
    let ball_pos = convex_obj.world_trans.translation;
    let plane_basis = contact_frame.basis;

    let inward_normal = plane_basis.z_axis;
    let dir_local = basis.transpose_mul_vec3a(-inward_normal);
    let dir_len_sq =
        (dir_local.x * dir_local.x + dir_local.y * dir_local.y) + dir_local.z * dir_local.z;

    let inv_sqrt3 = 1.0f32 / 3.0f32.sqrt();
    let dir_unit = if dir_len_sq >= 1.421_085_5e-14 {
        dir_local * (1.0 / dir_len_sq.sqrt())
    } else {
        Vec3A::splat(-inv_sqrt3)
    };

    let vtx_local = dir_unit * radius;

    let into_plane = Mat3A::from_cols(
        plane_basis.transpose_mul_vec3a(basis.x_axis),
        plane_basis.transpose_mul_vec3a(basis.y_axis),
        plane_basis.transpose_mul_vec3a(basis.z_axis),
    );

    // Transform the translations separately to preserve their rounding.
    let offset = plane_basis.transpose_mul_vec3a(ball_pos)
        + plane_basis.transpose_mul_vec3a(-contact_frame.origin);

    let in_plane = into_plane * vtx_local + offset;
    let distance = in_plane.z;
    let world = plane_basis * in_plane.with_z(0.0) + contact_frame.origin;

    Some((inward_normal, world, distance))
}

/// Process a convex-plane pair after the caller applied the AABB gate.
///
/// The caller must test `convex_obj.get_aabb()` against
/// `plane_shape.aabb_cache`. That is the value that
/// `CollisionShapes::get_aabb` returns for `CollisionShapes::StaticPlane`, so
/// this path checks the same bounds as the direct gated path.
/// The compound path applies this test before it selects the child shape.
pub(crate) fn process_collision_after_gate<T: ContactAddedCallback>(
    convex_obj: &RigidBodyWrapper,
    plane_obj: &RigidBody,
    plane_shape: &StaticPlaneShape,
    contact_added_callback: &mut T,
    out: &mut Option<PersistentManifold>,
) {
    debug_assert!(out.is_none());

    let plane_normal = plane_shape.get_plane_normal();

    let plane_trans = plane_obj.get_world_trans();
    debug_assert_eq!(plane_trans.matrix3, Mat3A::IDENTITY);

    if let Some(contact_frame) = plane_shape.contact_frame()
        && let Some((normal, world, distance)) =
            sphere_contact_in_plane_frame(convex_obj, contact_frame)
    {
        let mut manifold = PersistentManifold::new(convex_obj.obj, plane_obj);

        if distance < manifold.contact_breaking_threshold {
            manifold.add_contact_point(
                convex_obj.obj,
                plane_obj,
                normal,
                world,
                distance,
                None,
                contact_added_callback,
            );

            manifold.refresh_contact_points(convex_obj.obj, plane_obj);
            *out = Some(manifold);

            return;
        }
    }

    let plane_in_convex = convex_obj.world_trans.matrix3.transpose();
    let convex_in_plane_trans = Affine3A {
        matrix3: convex_obj.world_trans.matrix3,
        translation: convex_obj.world_trans.translation - plane_trans.translation,
    };

    let vtx = convex_obj.local_get_supporting_vertex(plane_in_convex * -plane_normal);
    let vtx_in_plane = convex_in_plane_trans.transform_point3a(vtx);

    let distance = plane_normal.dot(vtx_in_plane);

    let mut manifold = PersistentManifold::new(convex_obj.obj, plane_obj);
    if distance >= manifold.contact_breaking_threshold {
        return;
    }

    let vtx_in_plane_projected = vtx_in_plane - distance * plane_normal;
    let vtx_in_plane_world = vtx_in_plane_projected + plane_trans.translation;
    let normal_on_surface_b = plane_normal;

    manifold.add_contact_point(
        convex_obj.obj,
        plane_obj,
        normal_on_surface_b,
        vtx_in_plane_world,
        distance,
        None,
        contact_added_callback,
    );

    manifold.refresh_contact_points(convex_obj.obj, plane_obj);
    *out = Some(manifold);
}
