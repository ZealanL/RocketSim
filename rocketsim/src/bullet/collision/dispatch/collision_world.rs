use glam::Vec3A;

use super::{
    collision_dispatcher::CollisionDispatcher,
    quad_ray_callbacks::{BridgeTriQuadRayCallback, QuadRayResultCallback},
};
use crate::{
    bullet::{
        collision::{
            broadphase::GridBroadphase,
            narrowphase::persistent_manifold::{CONTACT_BREAKING_THRESHOLD, ContactAddedCallback},
        },
        dynamics::rigid_body::{ActivationState, CollisionFlags, RigidBody, RigidBodyUpdateInfo},
        linear_math::AffineExt,
    },
    shared::QuadRayInfo,
    sim::UserInfoType,
};

#[derive(Clone)]
pub struct CollisionWorld {
    pub collision_objs: Vec<RigidBody>,
    pub dispatcher1: CollisionDispatcher,
    pub broadphase_pair_cache: GridBroadphase,
}

impl CollisionWorld {
    pub fn new(pair_cache: GridBroadphase) -> Self {
        Self {
            collision_objs: Vec::new(),
            dispatcher1: CollisionDispatcher::default(),
            broadphase_pair_cache: pair_cache,
        }
    }

    /// Insert a body and create its broadphase proxy from the raw shape AABB.
    ///
    /// A static body must set its transform before this call. After this call
    /// the proxy AABB is final. The `RigidBody` transform setters assert this
    /// invariant.
    pub fn add_collision_obj(
        &mut self,
        mut obj: RigidBody,
        filter_group: u8,
        filter_mask: u8,
    ) -> usize {
        let Self {
            collision_objs,
            dispatcher1,
            broadphase_pair_cache,
            ..
        } = self;

        let idx = collision_objs.len();
        obj.world_array_idx = idx;

        let aabb = obj.get_collision_shape().get_aabb(obj.get_world_trans());
        let proxy =
            broadphase_pair_cache.create_proxy(aabb, &obj, filter_group, filter_mask, dispatcher1);

        obj.set_broadphase_handle(proxy);
        collision_objs.push(obj);

        idx
    }

    pub(crate) fn update_body_properties(
        &mut self,
        body_idx: usize,
        properties: RigidBodyUpdateInfo,
        dynamic_body_idcs: &[usize],
    ) {
        debug_assert!(
            !self.collision_objs[body_idx].is_static_obj(),
            "cannot update properties of static collision object {body_idx}: its broadphase AABB is final"
        );

        let invalidate_contacts = properties.invalidate_contacts;
        self.collision_objs[body_idx].update_physical_properties(properties);
        self.broadphase_pair_cache
            .note_dynamic_wheel_shape(&self.collision_objs[body_idx]);

        if invalidate_contacts {
            self.dispatcher1.clear_persistent_manifolds();
        }

        self.update_aabbs(dynamic_body_idcs);
    }

    /// Update the proxy AABB for each body in `dynamic_body_idcs`.
    ///
    /// This does not write the dispatch raw AABB cache.
    pub fn update_aabbs(&mut self, dynamic_body_idcs: &[usize]) {
        self.update_aabbs_impl::<false>(dynamic_body_idcs);
    }

    fn update_aabbs_impl<const SEED_DISPATCH_CACHE: bool>(&mut self, dynamic_body_idcs: &[usize]) {
        const CBT: Vec3A = Vec3A::splat(CONTACT_BREAKING_THRESHOLD);

        let Self {
            collision_objs,
            dispatcher1,
            broadphase_pair_cache,
        } = self;

        debug_assert!(
            dynamic_body_idcs.windows(2).all(|pair| pair[0] < pair[1]),
            "dynamic body indices must be strictly increasing"
        );

        for &i in dynamic_body_idcs {
            let col_obj = &collision_objs[i];
            debug_assert_eq!(col_obj.world_array_idx, i);
            debug_assert!(
                !col_obj.is_static_obj(),
                "dynamic body index {i} points at a static body"
            );

            let raw_aabb = col_obj
                .get_collision_shape()
                .get_aabb(col_obj.get_world_trans());
            if SEED_DISPATCH_CACHE {
                dispatcher1.set_raw_body_aabb(i, raw_aabb);
            }

            let interp_aabb = col_obj
                .get_collision_shape()
                .get_aabb(&col_obj.interp_world_trans);

            // The same padding applies to both bounds. Expand the union once.
            let mut aabb = raw_aabb.combine(&interp_aabb);
            aabb.min -= CBT;
            aabb.max += CBT;

            debug_assert!(
                (aabb.max - aabb.min).length_squared() < 1e12,
                "object #{i} {:?} has invalid aabb: {:?}",
                col_obj.user_idx,
                aabb
            );
            broadphase_pair_cache.set_aabb(
                col_obj,
                col_obj.get_broadphase_handle(),
                aabb,
                dispatcher1,
            );
        }

        let dynamic_handles = dynamic_body_idcs
            .iter()
            .map(|&index| collision_objs[index].get_broadphase_handle());
        broadphase_pair_cache.reconcile_plane_pairs(dynamic_handles, dispatcher1);
    }

    /// Dispatch collision pairs. Return true if a car contact woke the ball.
    pub fn perform_discrete_collision_detection<T: ContactAddedCallback>(
        &mut self,
        contact_added_callback: &mut T,
        dynamic_body_idcs: &[usize],
        ball_idx: usize,
    ) -> bool {
        self.dispatcher1
            .begin_dispatch_bounds(self.collision_objs.len());
        self.update_aabbs_impl::<true>(dynamic_body_idcs);

        let ball_only_ball_idx = (dynamic_body_idcs == [ball_idx]).then_some(ball_idx);
        let Self {
            collision_objs,
            dispatcher1,
            broadphase_pair_cache,
        } = self;
        dispatcher1.dispatch_all_collision_pairs(
            collision_objs,
            broadphase_pair_cache,
            ball_only_ball_idx,
            contact_added_callback,
        );

        // Wake the ball after prediction so the touch tick has no gravity or
        // damping. The caller dispatches its static pairs before the solve.
        let ball_woke = ball_only_ball_idx.is_none()
            && collision_objs[ball_idx].activation_state() == ActivationState::Sleeping
            && dispatcher1.active_manifolds.iter().any(|&index| {
                let contact = &dispatcher1.persistent_manifolds[index];
                let other = if contact.body0_idx == ball_idx {
                    contact.body1_idx
                } else if contact.body1_idx == ball_idx {
                    contact.body0_idx
                } else {
                    return false;
                };
                !contact.point_cache.is_empty()
                    && collision_objs[other].user_idx == UserInfoType::Car
            });
        if ball_woke {
            collision_objs[ball_idx].force_activate();
        }
        ball_woke
    }

    pub(crate) fn quad_ray_test<T: QuadRayResultCallback>(
        rays: &QuadRayInfo<'_>,
        co: &RigidBody,
        obj_idx: usize,
        result_callback: &mut T,
    ) {
        // Triangle meshes use local vertices. Goal components carry a
        // body translation, so move world rays into mesh-local space.
        // Other shapes use the same inverse-transform path.
        if co.collision_flags & CollisionFlags::IdentityTransform != 0 {
            Self::quad_ray_test_local(*rays, co, obj_idx, result_callback);
            return;
        }

        // Fast path for translation-only bodies: local = world - translation.
        // Bit-identical to the transpose path for identity rotation.
        let co_trans = co.get_world_trans();
        let ray_from = rays.ray_sources;
        let ray_to = rays.ray_targets;
        let translation_only = co.collision_flags & CollisionFlags::NoAngularMotion != 0;
        let (ray_from_local, ray_to_local) = if translation_only {
            let t = co_trans.translation;
            (
                [
                    ray_from[0] - t,
                    ray_from[1] - t,
                    ray_from[2] - t,
                    ray_from[3] - t,
                ],
                [ray_to[0] - t, ray_to[1] - t, ray_to[2] - t, ray_to[3] - t],
            )
        } else {
            let world_to_co = co_trans.transpose();
            (
                [
                    world_to_co.transform_point3a(ray_from[0]),
                    world_to_co.transform_point3a(ray_from[1]),
                    world_to_co.transform_point3a(ray_from[2]),
                    world_to_co.transform_point3a(ray_from[3]),
                ],
                [
                    world_to_co.transform_point3a(ray_to[0]),
                    world_to_co.transform_point3a(ray_to[1]),
                    world_to_co.transform_point3a(ray_to[2]),
                    world_to_co.transform_point3a(ray_to[3]),
                ],
            )
        };

        let local_rays = if translation_only && co_trans.translation.is_finite() {
            // Subtracting the same offset from each endpoint preserves its
            // order on each axis. Translate the existing union instead.
            QuadRayInfo {
                ray_sources: &ray_from_local,
                ray_targets: &ray_to_local,
                aabb: rays.aabb - co_trans.translation,
                lambda_max: rays.lambda_max,
            }
        } else {
            QuadRayInfo::new(&ray_from_local, &ray_to_local)
        };
        Self::quad_ray_test_local(local_rays, co, obj_idx, result_callback);
    }

    fn quad_ray_test_local<T: QuadRayResultCallback>(
        mut rays: QuadRayInfo<'_>,
        co: &RigidBody,
        obj_idx: usize,
        result_callback: &mut T,
    ) {
        let mut rcb = BridgeTriQuadRayCallback {
            from: rays.ray_sources,
            to: rays.ray_targets,
            hit_fraction: result_callback.get_base().closest_hit_fraction,
            collision_obj: co,
            collision_obj_idx: obj_idx,
            result_callback,
        };

        rays.lambda_max = rcb.hit_fraction;
        co.get_collision_shape()
            .perform_quad_raycast(&mut rcb, &mut rays);
    }
}
