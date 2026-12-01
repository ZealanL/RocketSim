//! Wheel ray against a car hitbox.
//!
//! A car body uses a rounded box. The generic compound slab cast can miss a
//! grazing ray at the rounded margin, so this path uses a point-to-box GJK
//! distance and a ray march. Keep the arithmetic order stable; a small change
//! moves the hit normal.

#![allow(clippy::neg_cmp_op_on_partial_ord)]

use glam::{Affine3A, Mat3A, Vec3A};

use super::raycaster::{HIT_RADIUS, MAX_ITERATIONS, misses_body_bounds, padded_ray_bounds};
use crate::{
    bullet::{
        collision::{
            dispatch::quad_ray_callbacks::{LocalRayResult, QuadRayResultCallback},
            shapes::{collision_shape::CollisionShapes, compound_shape::CompoundShape},
        },
        dynamics::rigid_body::RigidBody,
        linear_math::cross_unfused,
    },
    shared::{Aabb, QuadRayInfo},
};

const REL_ERROR2: f32 = 1.0e-6;

/// Car body data that is the same for all four wheel rays.
///
/// The values are computed once per body and not once per wheel.
#[derive(Clone, Copy)]
struct CarBox {
    /// Body origin in world space.
    pos_bt: Vec3A,
    /// Rounded box center in world space.
    center: Vec3A,
    basis: Mat3A,
    /// Box core half extent, in local space.
    inner: Vec3A,
    margin: f32,
    /// World-space half extent of the rounded box.
    extent: Vec3A,
    /// Local ray bounds of the rounded box.
    local_min: Vec3A,
    local_max: Vec3A,
}

#[inline]
fn center_and_extent(pose: &Affine3A, offset: Vec3A, half: Vec3A) -> (Vec3A, Vec3A) {
    let basis = pose.matrix3;
    (pose.translation + basis * offset, basis.abs() * half)
}

pub(crate) fn padded_car_ray_bounds(compound: &CompoundShape, pose: &Affine3A) -> Aabb {
    let half = compound.child_shape.get_half_extents() + compound.child_shape.get_margin();
    let (center, extent) = center_and_extent(pose, compound.child_trans.translation, half);
    padded_ray_bounds(center, extent)
}

/// Add every wheel ray hit against a compound car body.
pub(super) fn cast_quad_ray_against_car<T: QuadRayResultCallback>(
    rays: &QuadRayInfo<'_>,
    body: &RigidBody,
    obj_idx: usize,
    result_callback: &mut T,
) {
    let cached_bounds = body.get_wheel_ray_bounds();
    if cached_bounds.is_some_and(|bounds| misses_body_bounds(rays, bounds)) {
        return;
    }

    let CollisionShapes::Compound(compound) = body.get_collision_shape() else {
        return;
    };

    let inner = compound.child_shape.get_half_extents();
    let margin = compound.child_shape.get_margin();
    let offset = compound.child_trans.translation;

    let pose = body.get_world_trans();
    let half_with_margin = inner + margin;
    let (center, extent) = center_and_extent(pose, offset, half_with_margin);

    if cached_bounds.is_none() && misses_body_bounds(rays, &padded_ray_bounds(center, extent)) {
        return;
    }

    let car = CarBox {
        pos_bt: pose.translation,
        center,
        basis: pose.matrix3,
        inner,
        margin,
        extent,
        local_min: offset - half_with_margin,
        local_max: offset + half_with_margin,
    };

    for (i, (&from, &to)) in rays.ray_sources.iter().zip(rays.ray_targets).enumerate() {
        let Some((fraction, normal)) = cast_wheel_ray_against_car(from, to, &car) else {
            continue;
        };
        result_callback.add_single_result(LocalRayResult::new(obj_idx, normal, fraction), i);
    }
}

/// Cast one wheel ray against a rounded car box.
///
/// Returns the ray fraction and the world-space normal. All positions use
/// Bullet units.
fn cast_wheel_ray_against_car(from: Vec3A, to: Vec3A, car: &CarBox) -> Option<(f32, Vec3A)> {
    let CarBox {
        pos_bt,
        center,
        basis,
        local_min,
        local_max,
        ..
    } = *car;

    // Reject rays whose local segment stays outside the box on one axis.
    {
        let lf = basis.transpose_mul_vec3a(from - pos_bt);
        let lt = basis.transpose_mul_vec3a(to - pos_bt);
        let below = lf.cmplt(local_min) & lt.cmplt(local_min);
        let above = lf.cmpgt(local_max) & lt.cmpgt(local_max);
        if (below | above).any() {
            return None;
        }

        let delta = lt - lf;
        let dir_len = delta.length_squared().sqrt();
        if !(dir_len > 0.0) {
            return None;
        }
        let dir = delta * (1.0 / dir_len);
        let lambda_max = dir.dot(delta);
        let inv = Vec3A::select(dir.cmpeq(Vec3A::ZERO), Vec3A::splat(1.0e30), dir.recip());
        let negative = inv.cmplt(Vec3A::ZERO);
        let entry = (Vec3A::select(negative, local_max, local_min) - lf) * inv;
        let exit = (Vec3A::select(negative, local_min, local_max) - lf) * inv;

        let mut tmin = entry.x;
        let mut tmax = exit.x;
        for (t0, t1) in [(entry.y, exit.y), (entry.z, exit.z)] {
            if tmin > t1 || t0 > tmax {
                return None;
            }
            if t0 > tmin {
                tmin = t0;
            }
            if t1 < tmax {
                tmax = t1;
            }
        }
        if !(tmin < lambda_max && tmax > 0.0) {
            return None;
        }
    }

    let r = to - from;
    let mut has_result = false;
    let mut dist = 1.0e18f32;
    let mut n = Vec3A::ZERO;
    if !point_box_closest(from, center, car, &mut has_result, &mut dist, &mut n) {
        return None;
    }

    let mut lambda = 0.0f32;
    let mut iter = 0u32;
    loop {
        if dist <= HIT_RADIUS {
            if 0.0 <= r.dot(n) {
                return None;
            }
            break;
        }
        iter += 1;
        if iter > MAX_ITERATIONS {
            return None;
        }
        let next_lambda = lambda - dist / r.dot(n);
        if next_lambda > 1.0 || next_lambda < 0.0 || next_lambda <= lambda {
            return None;
        }
        let s = 1.0 - next_lambda;
        let point_a = next_lambda * to + s * from;
        // Rebuild the box origin from the two ray weights. The sum is not
        // always bit-equal to `center`, and the GJK result follows that last
        // bit.
        let box_origin = next_lambda * center + s * center;
        if !point_box_closest(point_a, box_origin, car, &mut has_result, &mut dist, &mut n) {
            return None;
        }
        lambda = next_lambda;
        if !(0.0 <= dist) {
            break;
        }
    }

    let n_len_sq = n.length_squared();
    if !(n_len_sq > 1.0e-4) || !(lambda < 1.0) {
        return None;
    }
    let inv_len = 1.0 / n_len_sq.sqrt();
    Some((lambda, n * inv_len))
}

/// Update the closest distance to the rounded box in world space.
fn point_box_closest(
    point_a: Vec3A,
    box_origin: Vec3A,
    car: &CarBox,
    has_result: &mut bool,
    out_distance: &mut f32,
    out_normal: &mut Vec3A,
) -> bool {
    let offset = (point_a + box_origin) * 0.5;
    let local_a = point_a - offset;
    let local_b = box_origin - offset;
    let margin = 0.0 + car.margin;
    let mut axis = Vec3A::Y;
    let mut squared_distance = 1.0e18f32;
    let mut simplex = Simplex::default();
    simplex.reset();
    let mut check_simplex = false;
    let mut cur_iter = 0u32;
    let p_world = Vec3A::ZERO + local_a;
    loop {
        let sep_b = car.basis.transpose_mul_vec3a(axis);
        let q_local = Vec3A::select(sep_b.cmpge(Vec3A::ZERO), car.inner, -car.inner);
        let q_world = car.basis * q_local + local_b;
        let w = p_world - q_world;
        let delta = axis.dot(w);
        if delta > 0.0 && delta * delta > squared_distance * 1.0e18 {
            check_simplex = true;
            break;
        }
        if simplex.in_simplex(w) {
            check_simplex = true;
            break;
        }
        let f0 = squared_distance - delta;
        let f1 = squared_distance * REL_ERROR2;
        if f0 <= f1 {
            check_simplex = true;
            break;
        }
        simplex.add_vertex(w, p_world, q_world);
        if !simplex.update_closest_vector_and_points() {
            check_simplex = true;
            break;
        }
        let new_axis = simplex.cached_v;
        let new_axis_len_sq = new_axis.length_squared();
        if new_axis_len_sq < REL_ERROR2 {
            axis = new_axis;
            check_simplex = true;
            break;
        }
        let previous_squared_distance = squared_distance;
        squared_distance = new_axis_len_sq;
        if previous_squared_distance - squared_distance <= f32::EPSILON * previous_squared_distance
        {
            check_simplex = true;
            break;
        }
        axis = new_axis;
        cur_iter += 1;
        if cur_iter > 1000 {
            break;
        }
        if simplex.n == 4 {
            break;
        }
    }
    if !check_simplex {
        return *has_result;
    }
    simplex.update_closest_vector_and_points();
    let len_sq = axis.length_squared();
    if !(len_sq > f32::EPSILON * f32::EPSILON) {
        return *has_result;
    }
    let rlen = 1.0 / len_sq.sqrt();
    let mut normal = axis * rlen;
    let distance = (1.0 / rlen) - margin;
    if !(distance < 0.0 || distance * distance < 1.0e18) {
        return *has_result;
    }
    let a_min = local_a - Vec3A::ZERO;
    let a_max = local_a + Vec3A::ZERO;
    let b_min = local_b - car.extent;
    let b_max = local_b + car.extent;
    let pos_a = (a_max + a_min) * 0.5;
    let pos_b = (b_min + b_max) * 0.5;
    if (pos_a - pos_b).dot(normal) < 0.0 {
        normal = -normal;
    }
    if distance < *out_distance {
        *has_result = true;
        *out_normal = normal;
        *out_distance = distance;
    }
    *has_result
}

#[derive(Clone, Copy, Default)]
struct SubSimplexResult {
    closest: Vec3A,
    bc: [f32; 4],
    used: u32,
    degenerate: bool,
}

#[derive(Clone, Copy, Default)]
struct Simplex {
    w: [Vec3A; 4],
    q: [Vec3A; 4],
    p: Vec3A,
    cached_p1: Vec3A,
    cached_p2: Vec3A,
    cached_v: Vec3A,
    last_w: Vec3A,
    n: usize,
    cached_valid: bool,
    needs_update: bool,
}

impl Simplex {
    fn reset(&mut self) {
        self.cached_valid = false;
        self.n = 0;
        self.needs_update = true;
        self.last_w = Vec3A::new(1.0e18, 1.0e18, 1.0e18);
    }

    fn remove_vertex(&mut self, index: usize) {
        self.n -= 1;
        self.w[index] = self.w[self.n];
        self.q[index] = self.q[self.n];
    }

    fn reduce_vertices(&mut self, used: u32) {
        if self.n >= 4 && used & 8 == 0 {
            self.remove_vertex(3);
        }
        if self.n >= 3 && used & 4 == 0 {
            self.remove_vertex(2);
        }
        if self.n >= 2 && used & 2 == 0 {
            self.remove_vertex(1);
        }
        if self.n >= 1 && used & 1 == 0 {
            self.remove_vertex(0);
        }
    }

    fn in_simplex(&self, v: Vec3A) -> bool {
        let mut found = false;
        for w in &self.w[..self.n] {
            if (v - *w).length_squared() <= 1.0e-4 {
                found = true;
            }
        }
        if v.x == self.last_w.x && v.y == self.last_w.y && v.z == self.last_w.z {
            return true;
        }
        found
    }

    fn add_vertex(&mut self, w: Vec3A, p: Vec3A, q: Vec3A) {
        self.last_w = w;
        self.needs_update = true;
        self.w[self.n] = w;
        self.p = p;
        self.q[self.n] = q;
        self.n += 1;
    }

    fn valid(r: &SubSimplexResult) -> bool {
        r.bc[0] >= 0.0 && r.bc[1] >= 0.0 && r.bc[2] >= 0.0 && r.bc[3] >= 0.0
    }

    #[allow(clippy::eq_op)]
    fn update_closest_vector_and_points(&mut self) -> bool {
        if !self.needs_update {
            return self.cached_valid;
        }
        self.needs_update = false;
        let mut bc = SubSimplexResult::default();
        match self.n {
            1 => {
                self.cached_p1 = self.p;
                self.cached_p2 = self.q[0];
                self.cached_v = self.cached_p1 - self.cached_p2;
                bc.bc[0] = 1.0;
                self.cached_valid = Self::valid(&bc);
            }
            2 => {
                let diff = Vec3A::ZERO - self.w[0];
                let v = self.w[1] - self.w[0];
                let mut t = v.dot(diff);
                if t > 0.0 {
                    let dot_vv = v.length_squared();
                    if t < dot_vv {
                        t /= dot_vv;
                        bc.used = 1 | 2;
                    } else {
                        t = 1.0;
                        bc.used = 2;
                    }
                } else {
                    t = 0.0;
                    bc.used = 1;
                }
                bc.bc[0] = 1.0 - t;
                bc.bc[1] = t;
                self.cached_p1 = self.p + (self.p - self.p) * t;
                self.cached_p2 = self.q[0] + (self.q[1] - self.q[0]) * t;
                self.cached_v = self.cached_p1 - self.cached_p2;
                self.reduce_vertices(bc.used);
                self.cached_valid = Self::valid(&bc);
            }
            3 => {
                closest_pt_point_triangle(Vec3A::ZERO, self.w[0], self.w[1], self.w[2], &mut bc);
                self.cached_p1 = (self.p * bc.bc[0] + self.p * bc.bc[1]) + self.p * bc.bc[2];
                self.cached_p2 =
                    (self.q[0] * bc.bc[0] + self.q[1] * bc.bc[1]) + self.q[2] * bc.bc[2];
                self.cached_v = self.cached_p1 - self.cached_p2;
                self.reduce_vertices(bc.used);
                self.cached_valid = Self::valid(&bc);
            }
            4 => {
                if closest_pt_point_tetrahedron(
                    Vec3A::ZERO,
                    self.w[0],
                    self.w[1],
                    self.w[2],
                    self.w[3],
                    &mut bc,
                ) {
                    self.cached_p1 = ((self.p * bc.bc[0] + self.p * bc.bc[1]) + self.p * bc.bc[2])
                        + self.p * bc.bc[3];
                    self.cached_p2 = ((self.q[0] * bc.bc[0] + self.q[1] * bc.bc[1])
                        + self.q[2] * bc.bc[2])
                        + self.q[3] * bc.bc[3];
                    self.cached_v = self.cached_p1 - self.cached_p2;
                    self.reduce_vertices(bc.used);
                } else {
                    if bc.degenerate {
                        self.cached_valid = false;
                    } else {
                        self.cached_valid = true;
                        self.cached_v = Vec3A::ZERO;
                    }
                    return self.cached_valid;
                }
                self.cached_valid = Self::valid(&bc);
            }
            _ => self.cached_valid = false,
        }
        self.cached_valid
    }
}

fn closest_pt_point_triangle(
    p: Vec3A,
    a: Vec3A,
    b: Vec3A,
    c: Vec3A,
    result: &mut SubSimplexResult,
) {
    result.used = 0;
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        result.closest = a;
        result.used = 1;
        result.bc = [1.0, 0.0, 0.0, 0.0];
        return;
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        result.closest = b;
        result.used = 2;
        result.bc = [0.0, 1.0, 0.0, 0.0];
        return;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        result.closest = a + ab * v;
        result.used = 1 | 2;
        result.bc = [1.0 - v, v, 0.0, 0.0];
        return;
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        result.closest = c;
        result.used = 4;
        result.bc = [0.0, 0.0, 1.0, 0.0];
        return;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        result.closest = a + ac * w;
        result.used = 1 | 4;
        result.bc = [1.0 - w, 0.0, w, 0.0];
        return;
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        result.closest = b + (c - b) * w;
        result.used = 2 | 4;
        result.bc = [0.0, 1.0 - w, w, 0.0];
        return;
    }
    let denom = 1.0 / ((va + vb) + vc);
    let v = vb * denom;
    let w = vc * denom;
    result.closest = (a + ab * v) + ac * w;
    result.used = 1 | 2 | 4;
    result.bc = [(1.0 - v) - w, v, w, 0.0];
}

/// Return the side of the plane `abc` that point `p` is on.
fn point_outside_of_plane(p: Vec3A, a: Vec3A, b: Vec3A, c: Vec3A, d: Vec3A) -> i32 {
    let normal = cross_unfused(b - a, c - a);
    let signp = (p - a).dot(normal);
    let signd = (d - a).dot(normal);
    if signd * signd < 1.0e-4 * 1.0e-4 {
        return -1;
    }
    if signp * signd < 0.0 { 1 } else { 0 }
}

#[inline]
fn used_bit(used: u32, i: u32) -> u32 {
    (used >> i) & 1
}

fn closest_pt_point_tetrahedron(
    p: Vec3A,
    a: Vec3A,
    b: Vec3A,
    c: Vec3A,
    d: Vec3A,
    final_result: &mut SubSimplexResult,
) -> bool {
    let mut temp = SubSimplexResult::default();
    final_result.closest = p;
    final_result.used = 1 | 2 | 4 | 8;
    let outside_abc = point_outside_of_plane(p, a, b, c, d);
    let outside_acd = point_outside_of_plane(p, a, c, d, b);
    let outside_adb = point_outside_of_plane(p, a, d, b, c);
    let outside_bdc = point_outside_of_plane(p, b, d, c, a);
    if outside_abc < 0 || outside_acd < 0 || outside_adb < 0 || outside_bdc < 0 {
        final_result.degenerate = true;
        return false;
    }
    if outside_abc == 0 && outside_acd == 0 && outside_adb == 0 && outside_bdc == 0 {
        return false;
    }
    let mut best_sq_dist = f32::MAX;
    if outside_abc != 0 {
        closest_pt_point_triangle(p, a, b, c, &mut temp);
        let q = temp.closest;
        let sq_dist = (q - p).length_squared();
        if sq_dist < best_sq_dist {
            best_sq_dist = sq_dist;
            final_result.closest = q;
            final_result.used = used_bit(temp.used, 0)
                | (used_bit(temp.used, 1) << 1)
                | (used_bit(temp.used, 2) << 2);
            final_result.bc = [temp.bc[0], temp.bc[1], temp.bc[2], 0.0];
        }
    }
    if outside_acd != 0 {
        closest_pt_point_triangle(p, a, c, d, &mut temp);
        let q = temp.closest;
        let sq_dist = (q - p).length_squared();
        if sq_dist < best_sq_dist {
            best_sq_dist = sq_dist;
            final_result.closest = q;
            final_result.used = used_bit(temp.used, 0)
                | (used_bit(temp.used, 1) << 2)
                | (used_bit(temp.used, 2) << 3);
            final_result.bc = [temp.bc[0], 0.0, temp.bc[1], temp.bc[2]];
        }
    }
    if outside_adb != 0 {
        closest_pt_point_triangle(p, a, d, b, &mut temp);
        let q = temp.closest;
        let sq_dist = (q - p).length_squared();
        if sq_dist < best_sq_dist {
            best_sq_dist = sq_dist;
            final_result.closest = q;
            final_result.used = used_bit(temp.used, 0)
                | (used_bit(temp.used, 2) << 1)
                | (used_bit(temp.used, 1) << 3);
            final_result.bc = [temp.bc[0], temp.bc[2], 0.0, temp.bc[1]];
        }
    }
    if outside_bdc != 0 {
        closest_pt_point_triangle(p, b, d, c, &mut temp);
        let q = temp.closest;
        let sq_dist = (q - p).length_squared();
        if sq_dist < best_sq_dist {
            best_sq_dist = sq_dist;
            final_result.closest = q;
            final_result.used = (used_bit(temp.used, 0) << 1)
                | (used_bit(temp.used, 2) << 2)
                | (used_bit(temp.used, 1) << 3);
            final_result.bc = [0.0, temp.bc[0], temp.bc[2], temp.bc[1]];
        }
    }
    // The last branch does not read its assignment.
    let _ = best_sq_dist;
    true
}
