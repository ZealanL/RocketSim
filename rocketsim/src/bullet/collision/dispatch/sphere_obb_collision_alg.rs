use glam::{Affine3A, Vec3A};

use crate::{
    bullet::{
        collision::{
            narrowphase::{
                gjk::ball_car_gjk_contact,
                persistent_manifold::{ContactAddedCallback, PersistentManifold},
            },
            shapes::{
                compound_shape::CompoundShape,
                sphere_shape::{SPHERE_RADIUS_MARGIN, SphereShape},
            },
        },
        dynamics::rigid_body::RigidBody,
        linear_math::AffineExt,
    },
    shared::Aabb,
};

/// Raw body AABBs and the optional child transform for the sphere-compound pass.
#[derive(Clone, Copy)]
pub(crate) struct SphereCompoundBounds {
    pub sphere: Aabb,
    pub compound: Aabb,
    pub child_world_trans: Option<Affine3A>,
}

fn get_sphere_penetration(box_extents: Vec3A, sphere_from_local: Vec3A) -> (f32, Vec3A, Vec3A) {
    let mut min_dist = box_extents.x - sphere_from_local.x;
    let mut closest = sphere_from_local;
    closest.x = box_extents.x;
    let mut normal = Vec3A::X;

    let mut test_face = |face_dist: f32, axis: usize, sign: f32| {
        if face_dist < min_dist {
            min_dist = face_dist;
            closest = sphere_from_local;
            closest[axis] = box_extents[axis] * sign;
            normal = Vec3A::ZERO;
            normal[axis] = sign;
        }
    };

    test_face(box_extents.x + sphere_from_local.x, 0, -1.0);
    test_face(box_extents.y - sphere_from_local.y, 1, 1.0);
    test_face(box_extents.y + sphere_from_local.y, 1, -1.0);
    test_face(box_extents.z - sphere_from_local.z, 2, 1.0);
    test_face(box_extents.z + sphere_from_local.z, 2, -1.0);

    (min_dist, closest, normal)
}

/// Write a manifold with contact points to `out`. Return true when dispatch
/// should create a retained slot even if no point is available.
pub fn process_collision<T: ContactAddedCallback>(
    sphere_obj: &RigidBody,
    sphere_shape: &SphereShape,
    obb_obj: &RigidBody,
    obb_shape: &CompoundShape,
    cached: Option<SphereCompoundBounds>,
    contact_added_callback: &mut T,
    out: &mut Option<PersistentManifold>,
) -> bool {
    debug_assert!(out.is_none());

    let bounds = match cached {
        Some(bounds) => bounds,
        None => {
            let sphere_trans = sphere_obj.get_world_trans();
            let sphere_aabb = sphere_shape.get_aabb(sphere_trans.translation);
            let obb_aabb = obb_shape.get_aabb(obb_obj.get_world_trans());
            SphereCompoundBounds {
                sphere: sphere_aabb,
                compound: obb_aabb,
                child_world_trans: None,
            }
        }
    };

    if !bounds.sphere.intersects(&bounds.compound) {
        return false;
    }

    let sphere_trans = sphere_obj.get_world_trans();
    let new_child_world_trans = match bounds.child_world_trans {
        Some(child_world_trans) => child_world_trans,
        None => {
            let obb_trans = obb_obj.get_world_trans();
            let child_trans = &obb_shape.child_trans;
            obb_trans * child_trans
        }
    };
    let box_shape = &obb_shape.child_shape;
    let box_extents = box_shape.get_half_extents();

    let sphere_from_local = new_child_world_trans.inv_x_form(sphere_trans.translation);

    let closest = sphere_from_local.clamp(-box_extents, box_extents);
    let mut delta = sphere_from_local - closest;
    let dist_sq = delta.length_squared();

    let radius = sphere_shape.get_radius();
    let box_margin = box_shape.get_margin();

    let mut manifold = PersistentManifold::new(obb_obj, sphere_obj);
    let intersection_dist = radius + box_margin;
    let contact_dist = intersection_dist + manifold.contact_breaking_threshold;
    if dist_sq > contact_dist * contact_dist {
        // The child-frame AABBs can overlap before the shape surfaces do.
        // Reserve the manifold at that point, not when the world AABBs overlap.
        return delta.abs().max_element() <= intersection_dist + SPHERE_RADIUS_MARGIN;
    }

    // Use the simplex witness when it gives a contact. The analytic path
    // handles degenerate configurations.
    let (normal_on_ball, point_on_ball, depth) = match ball_car_gjk_contact(
        box_shape,
        new_child_world_trans,
        sphere_shape,
        *sphere_trans,
        contact_dist * contact_dist,
    ) {
        Some(contact) => (contact.normal, contact.point_on_ball, contact.distance),
        None => {
            let mut dist;
            if dist_sq > f32::EPSILON {
                dist = dist_sq.sqrt();
                delta /= dist;
            } else {
                (dist, _, delta) = get_sphere_penetration(box_extents, sphere_from_local);
                dist *= -1.0;
            };

            let normal_on_box = new_child_world_trans.transform_vector3a(delta);
            let depth = dist - intersection_dist;

            // The compound body is body0. The sphere body is body1. The normal on
            // body1 points from the ball to the car. The world point on body1 is the
            // ball surface point nearest the car.
            let normal_on_ball = -normal_on_box;
            let point_on_ball = sphere_trans.translation - normal_on_box * radius;
            (normal_on_ball, point_on_ball, depth)
        }
    };

    manifold.add_contact_point(
        obb_obj,
        sphere_obj,
        normal_on_ball,
        point_on_ball,
        depth,
        None,
        contact_added_callback,
    );
    manifold.refresh_contact_points(obb_obj, sphere_obj);

    if !manifold.point_cache.is_empty() {
        *out = Some(manifold);
    }
    true
}
