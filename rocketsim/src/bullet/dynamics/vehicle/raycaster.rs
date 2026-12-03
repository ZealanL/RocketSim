use glam::Vec3A;

use super::{ball_ray::cast_quad_ray_against_ball, car_ray::cast_quad_ray_against_car};
use crate::{
    bullet::{
        collision::dispatch::quad_ray_callbacks::ClosestQuadRayResultCallback,
        dynamics::{discrete_dynamics_world::DiscreteDynamicsWorld, rigid_body::RigidBody},
    },
    shared::{Aabb, QuadRayInfo},
    sim::UserInfoType,
};

/// World-space distance below which a wheel cast stops, in Bullet units.
pub(super) const HIT_RADIUS: f32 = 0.001;
pub(super) const MAX_ITERATIONS: u32 = 64;

/// Leave room for the cast's stop distance at the surface.
#[inline]
pub(super) fn padded_ray_bounds(center: Vec3A, half: Vec3A) -> Aabb {
    let padding = Vec3A::splat(HIT_RADIUS);
    Aabb::new(center - half - padding, center + half + padding)
}

/// Reject a body before projecting individual rays into its frame.
#[inline]
pub(super) fn misses_body_bounds(rays: &QuadRayInfo<'_>, bounds: &Aabb) -> bool {
    (rays.aabb.max.cmplt(bounds.min) | rays.aabb.min.cmpgt(bounds.max)).any()
}

#[derive(Clone, Copy)]
pub struct VehicleRaycasterResult<'a> {
    pub hit_point_in_world: Vec3A,
    pub hit_normal_in_world: Vec3A,
    pub rigid_body_idx: usize,
    pub rigid_body: &'a RigidBody,
}

#[derive(Clone, Copy)]
pub struct VehicleRaycaster {
    added_filter_mask: u8,
    min_hit_dist_sq: f32,
}

impl VehicleRaycaster {
    pub const fn new(added_filter_mask: u8, min_hit_dist_sq: f32) -> Self {
        Self {
            added_filter_mask,
            min_hit_dist_sq,
        }
    }

    pub fn cast_rays<'a>(
        &self,
        collision_world: &'a DiscreteDynamicsWorld,
        from: &[Vec3A; 4],
        to: &[Vec3A; 4],
        ignore_obj: &RigidBody,
    ) -> [Option<VehicleRaycasterResult<'a>>; 4] {
        let rays = QuadRayInfo::new(from, to);
        let mut ray_callback = ClosestQuadRayResultCallback::new(from, to, Some(ignore_obj));
        ray_callback.base.collision_filter_group |= self.added_filter_mask;
        ray_callback.base.min_hit_dist_sq = self.min_hit_dist_sq;
        ray_callback.base.skip_wheel_shapes = true;
        collision_world.ray_test(&rays, &mut ray_callback);

        // Test every car and the ball directly. A wheel ray can cross a
        // broadphase cell boundary, so the cell candidate set can miss the
        // other car. The broadphase pass skips these shapes above.
        let ignore_idx = ray_callback.base.ignore_obj_world_idx;
        for (idx, rb) in collision_world.dynamic_bodies() {
            if ignore_idx == Some(idx) || !rb.has_contact_response() {
                continue;
            }

            match rb.user_idx {
                UserInfoType::Car => cast_quad_ray_against_car(&rays, rb, idx, &mut ray_callback),
                UserInfoType::Ball => cast_quad_ray_against_ball(&rays, rb, idx, &mut ray_callback),
                _ => {}
            }
        }

        let mut results = [None; 4];

        for (i, result) in results.iter_mut().enumerate() {
            if let Some(co_idx) = ray_callback.base.collision_obj_idx[i] {
                let rb = &collision_world.bodies()[co_idx];
                if rb.has_contact_response() {
                    // The ray already provides a unit normal. Normalizing it
                    // again can change the suspension and friction impulses.
                    let normal = ray_callback.hit_normal_world[i];
                    let mut point = ray_callback.hit_point_world[i];
                    // A flat static floor hit uses the ray/plane intersection.
                    // The mesh hit point can carry triangle rounding at the
                    // last bits, which changes the suspension length.
                    if rb.is_static_obj() && normal == Vec3A::Z && point.z.abs() < 1.0e-3 {
                        let src = from[i];
                        let dst = to[i];
                        let delta = dst - src;
                        let denom = -delta.z;
                        let numer = src.z;
                        const EPS: f32 = 1.1920929e-7;
                        if EPS < denom && EPS < numer && numer <= denom {
                            let fraction = numer / denom;
                            if (0.0..1.0).contains(&fraction) {
                                let s = 1.0 - fraction;
                                point = s * src + fraction * dst;
                            }
                        }
                    }
                    *result = Some(VehicleRaycasterResult {
                        rigid_body_idx: co_idx,
                        rigid_body: rb,
                        hit_point_in_world: point,
                        hit_normal_in_world: normal,
                    });
                }
            }
        }

        results
    }
}
