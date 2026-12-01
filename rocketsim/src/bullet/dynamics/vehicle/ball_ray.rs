//! Wheel ray against the ball sphere.
//!
//! Cast in world space. Transforming the ray into the ball frame changes
//! rounding in the closest vector. The wheel push uses the hit normal, so
//! these differences can change the ball velocity.

#![allow(clippy::neg_cmp_op_on_partial_ord)]

use glam::Vec3A;

use super::raycaster::{HIT_RADIUS, MAX_ITERATIONS, misses_body_bounds, padded_ray_bounds};
use crate::{
    bullet::{
        collision::{
            dispatch::quad_ray_callbacks::{LocalRayResult, QuadRayResultCallback},
            shapes::collision_shape::CollisionShapes,
        },
        dynamics::rigid_body::RigidBody,
    },
    shared::QuadRayInfo,
};

/// Distance from the point to the sphere surface and the outward normal.
///
/// Subtract both points from their midpoint before forming the separation.
#[inline]
fn closest(point: Vec3A, center: Vec3A, radius: f32) -> Option<(f32, Vec3A)> {
    let offset = (point + center) * 0.5;
    let w = (point - offset) - (center - offset);
    let len_sq = w.length_squared();
    if !(len_sq > f32::EPSILON * f32::EPSILON) {
        return None;
    }

    let rlen = 1.0 / len_sq.sqrt();
    // Recover the rounded length from the same reciprocal used for the normal.
    Some(((1.0 / rlen) - radius, w * rlen))
}

/// Cast a point from `from` to `to` against a sphere.
///
/// Returns the ray fraction and the unit normal at the hit.
fn cast_ray_vs_sphere(from: Vec3A, to: Vec3A, center: Vec3A, radius: f32) -> Option<(f32, Vec3A)> {
    let delta = to - from;

    let (mut dist, mut normal) = closest(from, center, radius)?;

    let mut lambda = 0.0f32;
    let mut last_lambda = 0.0f32;
    let mut iteration = 0u32;

    while dist > HIT_RADIUS {
        iteration += 1;
        if iteration > MAX_ITERATIONS {
            return None;
        }

        lambda -= dist / delta.dot(normal);
        if lambda > 1.0 || lambda < 0.0 || lambda <= last_lambda {
            return None;
        }
        last_lambda = lambda;

        let point = from * (1.0 - lambda) + to * lambda;
        // Rebuild the center with both weights to keep the interpolation's
        // rounding, even when the sphere is still.
        let moved_center = center * lambda + center * (1.0 - lambda);
        let (next_dist, next_normal) = closest(point, moved_center, radius)?;
        if next_dist < 0.0 {
            return Some((last_lambda, next_normal));
        }

        dist = next_dist;
        normal = next_normal;
    }

    if normal.dot(delta) >= 0.0 {
        return None;
    }

    Some((lambda, normal))
}

/// Add every wheel ray hit against the round ball.
pub(super) fn cast_quad_ray_against_ball<T: QuadRayResultCallback>(
    rays: &QuadRayInfo<'_>,
    body: &RigidBody,
    obj_idx: usize,
    result_callback: &mut T,
) {
    let CollisionShapes::Sphere(sphere) = body.get_collision_shape() else {
        return;
    };

    let center = body.get_world_trans().translation;
    let radius = sphere.get_radius();

    let bounds = padded_ray_bounds(center, Vec3A::splat(radius));
    if misses_body_bounds(rays, &bounds) {
        return;
    }

    let from = rays.ray_sources;
    let to = rays.ray_targets;
    for i in 0..4 {
        // Reject a ball outside the wheel ray's reach before casting.
        let ball_delta = center - from[i];
        let ray_delta = to[i] - from[i];
        let max_len_bt = ray_delta.length_squared().sqrt();
        let reject_radius = radius + max_len_bt + 1.0e-4;
        if ball_delta.length_squared() > reject_radius * reject_radius {
            continue;
        }

        let Some((fraction, normal)) = cast_ray_vs_sphere(from[i], to[i], center, radius) else {
            continue;
        };

        let normal_len_sq = normal.length_squared();
        if normal_len_sq <= 0.0001 {
            continue;
        }
        let normal = normal * (1.0 / normal_len_sq.sqrt());
        if fraction >= 1.0 {
            continue;
        }

        result_callback.add_single_result(LocalRayResult::new(obj_idx, normal, fraction), i);
    }
}
