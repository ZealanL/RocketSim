use super::box_box_detector::BoxBoxDetector;
use crate::{
    bullet::{
        collision::{
            narrowphase::persistent_manifold::{ContactAddedCallback, PersistentManifold},
            shapes::compound_shape::CompoundShape,
        },
        dynamics::rigid_body::RigidBody,
    },
    shared::Aabb,
};

/// Raw body AABBs for the compound-compound pass.
#[derive(Clone, Copy)]
pub(crate) struct CompoundPairBounds {
    pub a: Aabb,
    pub b: Aabb,
}

pub fn process_collision<T: ContactAddedCallback>(
    compound_a_obj: &RigidBody,
    compound_a_shape: &CompoundShape,
    compound_b_obj: &RigidBody,
    compound_b_shape: &CompoundShape,
    cached: Option<CompoundPairBounds>,
    contact_added_callback: &mut T,
    out: &mut Option<PersistentManifold>,
) {
    debug_assert!(out.is_none());

    let bounds = match cached {
        Some(bounds) => bounds,
        None => CompoundPairBounds {
            a: compound_a_shape.get_aabb(compound_a_obj.get_world_trans()),
            b: compound_b_shape.get_aabb(compound_b_obj.get_world_trans()),
        },
    };

    if !bounds.a.intersects(&bounds.b) {
        return;
    }

    let org_0_trans = compound_a_obj.get_world_trans();
    let child_a_trans = &compound_a_shape.child_trans;
    let child_a_world_trans = org_0_trans * child_a_trans;

    let org_1_trans = compound_b_obj.get_world_trans();
    let child_b_trans = &compound_b_shape.child_trans;
    let child_b_world_trans = org_1_trans * child_b_trans;

    let mut detector = BoxBoxDetector {
        box1: &compound_a_shape.child_shape,
        col1: compound_a_obj,
        box2: &compound_b_shape.child_shape,
        col2: compound_b_obj,
        contact_added_callback,
    };

    detector.get_closest_points(child_a_world_trans, child_b_world_trans, out);
}
