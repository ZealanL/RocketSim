use glam::Affine3A;

use super::{box_box_detector::BoxBoxDetector, compound_collision_alg};
use crate::bullet::{
    collision::{
        narrowphase::persistent_manifold::{ContactAddedCallback, PersistentManifold},
        shapes::compound_shape::CompoundShape,
    },
    dynamics::rigid_body::RigidBody,
};

pub fn process_collision<T: ContactAddedCallback>(
    compound_a_obj: &RigidBody,
    compound_a_shape: &CompoundShape,
    compound_b_obj: &RigidBody,
    compound_b_shape: &CompoundShape,
    contact_added_callback: &mut T,
    out: &mut Option<PersistentManifold>,
) {
    debug_assert!(out.is_none());
    let aabb_a = compound_a_shape.get_aabb(compound_a_obj.get_world_trans());
    let aabb_b = compound_b_shape.get_aabb(compound_b_obj.get_world_trans());
    if !aabb_a.intersects(&aabb_b) {
        return;
    }

    let a = compound_collision_alg::child_world_trans(compound_a_obj, compound_a_shape);
    let b = compound_collision_alg::child_world_trans(compound_b_obj, compound_b_shape);
    process_collision_after_child_gate(
        compound_a_obj,
        compound_a_shape,
        compound_b_obj,
        compound_b_shape,
        (a, b),
        contact_added_callback,
        out,
    );
}

/// Test the two child bounds in the first compound's local frame.
/// This is Bullet's child tree traversal for two single-child compounds.
pub(super) fn child_bounds_overlap_in_a(
    body_a: &RigidBody,
    shape_a: &CompoundShape,
    body_b: &RigidBody,
    shape_b: &CompoundShape,
) -> bool {
    let a = body_a.get_world_trans();
    let b = body_b.get_world_trans();
    let inverse_basis = a.matrix3.transpose();
    let b_in_a = Affine3A {
        matrix3: inverse_basis * b.matrix3,
        translation: (inverse_basis * b.translation) + (inverse_basis * -a.translation),
    };
    shape_a
        .get_ident_aabb()
        .intersects(&shape_b.get_ident_aabb().transform(&b_in_a, 0.0))
}

pub(super) fn process_collision_after_child_gate<T: ContactAddedCallback>(
    compound_a_obj: &RigidBody,
    compound_a_shape: &CompoundShape,
    compound_b_obj: &RigidBody,
    compound_b_shape: &CompoundShape,
    (child_a_world_trans, child_b_world_trans): (Affine3A, Affine3A),
    contact_added_callback: &mut T,
    out: &mut Option<PersistentManifold>,
) {
    debug_assert!(out.is_none());
    child_detector(
        compound_a_obj,
        compound_a_shape,
        compound_b_obj,
        compound_b_shape,
        contact_added_callback,
    )
    .get_closest_points(child_a_world_trans, child_b_world_trans, out);
}

pub(super) fn add_contacts_to_manifold<T: ContactAddedCallback>(
    body_a: &RigidBody,
    shape_a: &CompoundShape,
    body_b: &RigidBody,
    shape_b: &CompoundShape,
    (child_a, child_b): (Affine3A, Affine3A),
    callback: &mut T,
    manifold: &mut PersistentManifold,
) {
    child_detector(body_a, shape_a, body_b, shape_b, callback)
        .add_closest_points(child_a, child_b, manifold);
}

fn child_detector<'a, T: ContactAddedCallback>(
    body_a: &'a RigidBody,
    shape_a: &'a CompoundShape,
    body_b: &'a RigidBody,
    shape_b: &'a CompoundShape,
    callback: &'a mut T,
) -> BoxBoxDetector<'a, T> {
    BoxBoxDetector {
        box1: &shape_a.child_shape,
        col1: body_a,
        box2: &shape_b.child_shape,
        col2: body_b,
        contact_added_callback: callback,
    }
}
