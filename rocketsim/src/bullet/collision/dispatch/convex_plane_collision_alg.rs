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

/// Transform the sphere or child box support point into the contact frame.
fn support_in_plane_frame(
    convex_obj: &RigidBodyWrapper,
    frame: PlaneContactFrame,
) -> Option<Vec3A> {
    let basis = convex_obj.world_trans.matrix3;
    let plane_basis = frame.basis;
    let dir_local = basis.transpose_mul_vec3a(-plane_basis.z_axis);

    let support = if let Some(box_shape) = convex_obj.child_shape_override {
        box_shape.local_get_supporting_vertex(dir_local)
    } else if let CollisionShapes::Sphere(sphere) = convex_obj.obj.get_collision_shape() {
        let dir_len_sq =
            (dir_local.x * dir_local.x + dir_local.y * dir_local.y) + dir_local.z * dir_local.z;
        let dir_unit = if dir_len_sq >= f32::EPSILON * f32::EPSILON {
            dir_local * (1.0 / dir_len_sq.sqrt())
        } else {
            Vec3A::splat(-1.0 / 3.0f32.sqrt())
        };

        dir_unit * sphere.get_radius()
    } else {
        return None;
    };

    let into_plane = Mat3A::from_cols(
        plane_basis.transpose_mul_vec3a(basis.x_axis),
        plane_basis.transpose_mul_vec3a(basis.y_axis),
        plane_basis.transpose_mul_vec3a(basis.z_axis),
    );

    // Transform the translations separately to preserve their rounding.
    let offset = plane_basis.transpose_mul_vec3a(convex_obj.world_trans.translation)
        + plane_basis.transpose_mul_vec3a(-frame.origin);

    Some(into_plane * support + offset)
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

    let plane_trans = plane_obj.get_world_trans();
    debug_assert_eq!(plane_trans.matrix3, Mat3A::IDENTITY);

    let threshold = convex_obj
        .obj
        .get_contact_breaking_threshold()
        .min(plane_obj.get_contact_breaking_threshold());

    let (normal, world, distance) = if let Some(frame) = plane_shape.contact_frame()
        && let Some(in_plane) = support_in_plane_frame(convex_obj, frame)
        && in_plane.z < threshold
    {
        if !plane_shape.contains_contact(in_plane, threshold) {
            return;
        }

        let world = frame.basis * in_plane.with_z(0.0) + frame.origin;
        (frame.basis.z_axis, world, in_plane.z)
    } else {
        let plane_normal = plane_shape.get_plane_normal();
        let plane_in_convex = convex_obj.world_trans.matrix3.transpose();
        let convex_in_plane_trans = Affine3A {
            matrix3: convex_obj.world_trans.matrix3,
            translation: convex_obj.world_trans.translation - plane_trans.translation,
        };

        let vtx = convex_obj.local_get_supporting_vertex(plane_in_convex * -plane_normal);
        let in_plane = convex_in_plane_trans.transform_point3a(vtx);
        let distance = plane_normal.dot(in_plane);

        if distance >= threshold || !plane_shape.contains_contact(in_plane, threshold) {
            return;
        }

        let world = (in_plane - distance * plane_normal) + plane_trans.translation;
        (plane_normal, world, distance)
    };

    let mut manifold = PersistentManifold::new(convex_obj.obj, plane_obj);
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
}
