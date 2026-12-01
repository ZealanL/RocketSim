use glam::{Vec3A, Vec4};

use super::collision_world::CollisionWorld;
use crate::{
    bullet::{
        collision::{
            broadphase::{BroadphaseAabbCallback, BroadphaseProxy, CollisionFilterGroups},
            shapes::{
                collision_shape::CollisionShapes, triangle_callback::ProcessQuadRayTriangle,
                triangle_shape::TriangleShape,
            },
        },
        dynamics::rigid_body::RigidBody,
        linear_math::interpolate_3,
    },
    shared::QuadRayInfo,
};

const EDGE_TOLERANCE: f32 = -0.0001;

pub struct LocalRayResult {
    collision_obj_idx: usize,
    hit_normal_world: Vec3A,
    hit_fraction: f32,
}

impl LocalRayResult {
    pub(crate) const fn new(
        collision_obj_idx: usize,
        hit_normal_world: Vec3A,
        hit_fraction: f32,
    ) -> Self {
        Self {
            collision_obj_idx,
            hit_normal_world,
            hit_fraction,
        }
    }
}

#[derive(Clone, Copy)]
pub struct QuadRayResultCallbackBase {
    pub closest_hit_fraction: Vec4,
    pub collision_obj_idx: [Option<usize>; 4],
    pub ignore_obj_world_idx: Option<usize>,
    pub collision_filter_group: u8,
    pub collision_filter_mask: u8,
    pub min_hit_dist_sq: f32,
    /// The wheel raycaster casts against boxes and spheres separately, so the
    /// broadphase must not add another result for those bodies.
    pub skip_wheel_shapes: bool,
}

impl Default for QuadRayResultCallbackBase {
    fn default() -> Self {
        Self {
            closest_hit_fraction: Vec4::ONE,
            collision_obj_idx: [None; 4],
            collision_filter_group: CollisionFilterGroups::Default as u8,
            collision_filter_mask: CollisionFilterGroups::ALL,
            ignore_obj_world_idx: None,
            min_hit_dist_sq: 0.0,
            skip_wheel_shapes: false,
        }
    }
}

pub trait QuadRayResultCallback {
    fn get_base(&self) -> &QuadRayResultCallbackBase;

    fn needs_collision(&self, proxy0: &BroadphaseProxy) -> bool {
        let base = self.get_base();
        if base.ignore_obj_world_idx == Some(proxy0.client_obj_idx as usize) {
            return false;
        }

        (proxy0.collision_filter_group & base.collision_filter_mask) != 0
            && (base.collision_filter_group & proxy0.collision_filter_mask) != 0
    }
    fn add_single_result(&mut self, ray_result: LocalRayResult, ray_idx: usize);
}

pub struct ClosestQuadRayResultCallback<'a> {
    pub base: QuadRayResultCallbackBase,
    ray_from_world: &'a [Vec3A; 4],
    ray_to_world: &'a [Vec3A; 4],
    pub hit_normal_world: [Vec3A; 4],
    pub hit_point_world: [Vec3A; 4],
}

impl<'a> ClosestQuadRayResultCallback<'a> {
    pub fn new(
        ray_from_world: &'a [Vec3A; 4],
        ray_to_world: &'a [Vec3A; 4],
        ignore_obj: Option<&RigidBody>,
    ) -> Self {
        Self {
            base: QuadRayResultCallbackBase {
                ignore_obj_world_idx: ignore_obj.map(|r| r.world_array_idx),
                ..Default::default()
            },
            ray_from_world,
            ray_to_world,
            hit_normal_world: [Vec3A::ZERO; 4],
            hit_point_world: [Vec3A::ZERO; 4],
        }
    }
}

impl QuadRayResultCallback for ClosestQuadRayResultCallback<'_> {
    #[inline]
    fn get_base(&self) -> &QuadRayResultCallbackBase {
        &self.base
    }

    fn add_single_result(&mut self, ray_result: LocalRayResult, ray_idx: usize) {
        if ray_result.hit_fraction >= self.base.closest_hit_fraction[ray_idx] {
            return;
        }

        let candidate = interpolate_3(
            self.ray_from_world[ray_idx],
            self.ray_to_world[ray_idx],
            ray_result.hit_fraction,
        );
        if self.base.min_hit_dist_sq > 0.0
            && (candidate - self.ray_from_world[ray_idx]).length_squared()
                < self.base.min_hit_dist_sq
        {
            return;
        }

        self.base.closest_hit_fraction[ray_idx] = ray_result.hit_fraction;
        self.hit_normal_world[ray_idx] = ray_result.hit_normal_world;

        self.base.collision_obj_idx[ray_idx] = Some(ray_result.collision_obj_idx);
        self.hit_point_world[ray_idx] = candidate;
    }
}

pub struct QuadRayCallback<'a, T: QuadRayResultCallback> {
    rays: &'a QuadRayInfo<'a>,
    world: &'a CollisionWorld,
    result_callback: &'a mut T,
}

impl<'a, T: QuadRayResultCallback> QuadRayCallback<'a, T> {
    pub const fn new(
        rays: &'a QuadRayInfo<'a>,
        world: &'a CollisionWorld,
        result_callback: &'a mut T,
    ) -> Self {
        Self {
            rays,
            world,
            result_callback,
        }
    }
}

impl<T: QuadRayResultCallback> BroadphaseAabbCallback for QuadRayCallback<'_, T> {
    fn process(&mut self, proxy: &BroadphaseProxy) -> bool {
        if self.result_callback.needs_collision(proxy) {
            let obj_idx = proxy.client_obj_idx as usize;
            let rb = &self.world.collision_objs[obj_idx];
            if self.result_callback.get_base().skip_wheel_shapes
                && matches!(
                    rb.get_collision_shape(),
                    CollisionShapes::Compound(_) | CollisionShapes::Sphere(_)
                )
            {
                return true;
            }

            CollisionWorld::quad_ray_test(self.rays, rb, obj_idx, self.result_callback);
        }

        true
    }
}

/// Triangle plane data that is the same for all four rays.
#[derive(Clone, Copy)]
struct TrianglePlane {
    /// Unnormalized face cross product.
    face: Vec3A,
    /// Edge test tolerance scaled by the squared face length.
    edge_tolerance: f32,
    /// Plane distance from the origin: `points[0] . face`.
    dist: f32,
}

impl TrianglePlane {
    fn new(triangle: &TriangleShape) -> Self {
        // Test the plane with the unnormalized face cross product. The plane
        // distance and the intersection fraction then use the same face
        // vector. Pre-normalizing the face first changes the hit fraction by
        // more than one ULP, and the contact point moves with it.
        let face = (triangle.points[1] - triangle.points[0])
            .cross(triangle.points[2] - triangle.points[0]);
        Self {
            face,
            edge_tolerance: EDGE_TOLERANCE * face.length_squared(),
            dist: triangle.points[0].dot(face),
        }
    }
}

pub struct BridgeTriQuadRayCallback<'a, T: QuadRayResultCallback> {
    pub to: &'a [Vec3A; 4],
    pub from: &'a [Vec3A; 4],
    pub hit_fraction: Vec4,
    pub collision_obj: &'a RigidBody,
    pub collision_obj_idx: usize,
    pub result_callback: &'a mut T,
}

impl<T: QuadRayResultCallback> BridgeTriQuadRayCallback<'_, T> {
    fn internal_report_hit(&mut self, hit_normal_local: Vec3A, hit_fraction: f32, ray_idx: usize) {
        let hit_normal_world = self.collision_obj.get_world_trans().matrix3 * hit_normal_local;

        let ray_result = LocalRayResult {
            hit_fraction,
            hit_normal_world,
            collision_obj_idx: self.collision_obj_idx,
        };
        self.result_callback.add_single_result(ray_result, ray_idx);
    }

    pub fn report_hit(&mut self, hit_normal_local: Vec3A, hit_fraction: f32, ray_idx: usize) {
        if hit_fraction >= self.hit_fraction[ray_idx] {
            return;
        }

        self.internal_report_hit(hit_normal_local, hit_fraction, ray_idx);
    }

    fn process_triangle(
        &mut self,
        triangle: &TriangleShape,
        plane: TrianglePlane,
        lambda_max: &mut f32,
        ray_idx: usize,
    ) {
        let face = plane.face;
        let dist_a = face.dot(self.from[ray_idx]) - plane.dist;
        let dist_b = face.dot(self.to[ray_idx]) - plane.dist;
        if dist_a * dist_b >= 0.0 {
            return; // same sign
        }

        let proj_length = dist_a - dist_b;
        let distance = dist_a / proj_length;
        let hit_fraction = self.hit_fraction[ray_idx];
        if distance >= hit_fraction {
            *lambda_max = (*lambda_max).min(hit_fraction);
            return;
        }

        // Keep the subtraction and scaling order for the inside test point.
        let s = 1.0 - distance;
        let point = s * self.from[ray_idx] + distance * self.to[ray_idx];
        let v0p = triangle.points[0] - point;
        let v1p = triangle.points[1] - point;
        let cp0 = v0p.cross(v1p);
        if cp0.dot(face) < plane.edge_tolerance {
            return;
        }

        let v2p = triangle.points[2] - point;
        let cp1 = v1p.cross(v2p);
        if cp1.dot(face) < plane.edge_tolerance {
            return;
        }

        let cp2 = v2p.cross(v0p);
        if cp2.dot(face) < plane.edge_tolerance {
            return;
        }

        let prev_fraction = self.result_callback.get_base().closest_hit_fraction[ray_idx];
        if dist_a <= 0.0 {
            self.internal_report_hit(-triangle.normal, distance, ray_idx);
        } else {
            self.internal_report_hit(triangle.normal, distance, ray_idx);
        }

        if self.result_callback.get_base().closest_hit_fraction[ray_idx] < prev_fraction {
            *lambda_max = self.result_callback.get_base().closest_hit_fraction[ray_idx];
        }
    }
}

impl<T: QuadRayResultCallback> ProcessQuadRayTriangle for BridgeTriQuadRayCallback<'_, T> {
    fn process_node(&mut self, triangle: &TriangleShape, active_mask: u8, lambda_max: &mut Vec4) {
        // The plane work does not depend on the ray. Compute it once, then test
        // each active ray.
        let plane = TrianglePlane::new(triangle);
        for i in 0..4 {
            if (active_mask & (1 << i)) != 0 {
                self.process_triangle(triangle, plane, &mut lambda_max[i], i);
            }
        }
    }
}
