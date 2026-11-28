use glam::{Affine3A, Vec3A};

use super::{
    GjkResult, closest_point_input::ClosestPointInput, penetration::calc_pen_depth,
    solver::VoronoiSimplexSolver,
};
use crate::bullet::collision::shapes::{
    box_shape::BoxShape, collision_shape::CollisionShapes, sphere_shape::SphereShape,
};

const MAX_ITERATIONS: usize = 1000;
const REL_ERROR2: f32 = 1.0e-6;

struct SimplexContactResult {
    point_on_b: Vec3A,
    normal_in_b: Vec3A,
    distance: f32,
    is_valid: bool,
    degenerate_simplex: u8,
}

struct GjkIterationResult {
    check_simplex: bool,
    degenerate_simplex: u8,
    squared_distance: f32,
}

pub struct GjkPairDetector {
    margin: f32,
    margin_b: f32,
    separating_axis: Vec3A,
    separating_distance: f32,
    simplex_solver: VoronoiSimplexSolver,
}

/// Resolve the penetration normal and depth from the EPA witness pair
fn penetration_normal_and_distance(
    witness_delta: Vec3A,
    solver_normal: Vec3A,
) -> Option<(Vec3A, f32)> {
    let mut normal = witness_delta;
    let mut len_sqr = normal.length_squared();
    if len_sqr <= f32::EPSILON * f32::EPSILON {
        normal = solver_normal;
        len_sqr = normal.length_squared();
    }

    if len_sqr > f32::EPSILON * f32::EPSILON {
        Some((normal * (1.0 / len_sqr.sqrt()), -witness_delta.length()))
    } else {
        None
    }
}

impl GjkPairDetector {
    pub const fn new(margin_a: f32, margin_b: f32) -> Self {
        Self {
            margin: margin_a + margin_b,
            margin_b,
            separating_axis: Vec3A::Y,
            separating_distance: 0.0,
            simplex_solver: VoronoiSimplexSolver::new(),
        }
    }

    pub fn get_closest_points<T: GjkResult>(
        mut self,
        input: &ClosestPointInput,
        shape_a: &CollisionShapes,
        shape_b: &CollisionShapes,
        output: &mut T,
    ) {
        let mut local_trans_a = *input.transform_a;
        let mut local_trans_b = *input.transform_b;
        let position_offset = (local_trans_a.translation + local_trans_b.translation) * 0.5;
        local_trans_a.translation -= position_offset;
        local_trans_b.translation -= position_offset;

        let GjkIterationResult {
            check_simplex,
            mut degenerate_simplex,
            squared_distance,
        } = self.update_separating_axis_and_simplex(
            &local_trans_a,
            &local_trans_b,
            shape_a,
            shape_b,
            input.maximum_distance_squared,
        );

        let mut is_valid = false;
        let mut distance = 0.0;
        let mut point_on_b = Vec3A::ZERO;
        let mut normal_in_b = Vec3A::ZERO;

        if check_simplex {
            SimplexContactResult {
                point_on_b,
                normal_in_b,
                distance,
                is_valid,
                degenerate_simplex,
            } = self.compute_simplex_contact(squared_distance, degenerate_simplex);
        }

        let catch_degenerate_penetration_case =
            degenerate_simplex != 0 && (distance + self.margin) <= 0.01;

        if (!is_valid || catch_degenerate_penetration_case)
            && let Some(result) = calc_pen_depth(shape_a, shape_b, &local_trans_a, &local_trans_b)
        {
            let [tmp_point_on_a, tmp_point_on_b] = result.witnesses;

            if result.penetrating {
                let witness_delta = tmp_point_on_b - tmp_point_on_a;
                if let Some((normal, distance_2)) =
                    penetration_normal_and_distance(witness_delta, result.normal)
                {
                    // only replace valid penetrations when the result is deeper
                    if !is_valid || distance_2 < distance {
                        distance = distance_2;
                        point_on_b = tmp_point_on_b;
                        normal_in_b = normal;
                        is_valid = true;
                    }
                }
            } else {
                let normal_length_squared = result.normal.length_squared();
                if normal_length_squared > 0.0 {
                    let distance_2 = (tmp_point_on_a - tmp_point_on_b).length() - self.margin;
                    if !is_valid || distance_2 < distance {
                        distance = distance_2;
                        point_on_b = tmp_point_on_b + result.normal * self.margin_b;
                        normal_in_b = result.normal.normalize();
                        is_valid = true;
                    }
                }
            }
        }

        // Bullet emits every penetrating contact and gates only separated
        // ones by the maximum distance.
        if is_valid && (distance < 0.0 || distance * distance < input.maximum_distance_squared) {
            self.separating_axis = normal_in_b;
            self.separating_distance = distance;

            output.add_contact_point(normal_in_b, point_on_b + position_offset, distance);
        }
    }

    fn compute_simplex_contact(
        &mut self,
        squared_distance: f32,
        degenerate_simplex: u8,
    ) -> SimplexContactResult {
        let mut result = SimplexContactResult {
            point_on_b: Vec3A::ZERO,
            normal_in_b: Vec3A::ZERO,
            distance: 0.0,
            is_valid: false,
            degenerate_simplex,
        };

        result.point_on_b = self.simplex_solver.compute_points();
        result.normal_in_b = self.separating_axis;

        // valid normal
        let len_sqr = self.separating_axis.length_squared();
        if len_sqr <= 0.0001 {
            result.degenerate_simplex = 5;
        }

        if len_sqr > f32::EPSILON * f32::EPSILON {
            let rlen = 1.0 / len_sqr.sqrt();
            result.normal_in_b *= rlen;

            let s = squared_distance.sqrt();
            result.point_on_b += self.separating_axis * (self.margin_b / s);
            result.distance = (1.0 / rlen) - self.margin;
            result.is_valid = true;
        }

        result
    }

    fn update_separating_axis_and_simplex(
        &mut self,
        transform_a: &Affine3A,
        transform_b: &Affine3A,
        shape_a: &CollisionShapes,
        shape_b: &CollisionShapes,
        maximum_distance_squared: f32,
    ) -> GjkIterationResult {
        let mut check_simplex = false;
        let mut degenerate_simplex = 0;
        let mut squared_distance = f32::MAX;

        for _ in 0..MAX_ITERATIONS {
            let separating_axis_in_a = transform_a
                .matrix3
                .transpose_mul_vec3a(-self.separating_axis);
            let separating_axis_in_b = transform_b
                .matrix3
                .transpose_mul_vec3a(self.separating_axis);

            let p_in_a = shape_a.local_get_support_vertex_without_margin(separating_axis_in_a);
            let p_world = transform_a.transform_point3a(p_in_a);

            let q_in_b = shape_b.local_get_support_vertex_without_margin(separating_axis_in_b);
            let q_world = transform_b.transform_point3a(q_in_b);

            let w = p_world - q_world;
            let delta = self.separating_axis.dot(w);

            // Potential exit: the shapes are separated far enough.
            if delta > 0.0 && delta * delta > squared_distance * maximum_distance_squared {
                degenerate_simplex = 10;
                check_simplex = true;
                break;
            }

            // Exit: new point already exists in the simplex.
            if self.simplex_solver.in_simplex(w) {
                degenerate_simplex = 1;
                check_simplex = true;
                break;
            }

            // Are we getting any closer?
            let f0 = squared_distance - delta;
            let f1 = squared_distance * REL_ERROR2;
            if f0 <= f1 {
                degenerate_simplex = if f0.is_sign_negative() { 2 } else { 11 };
                check_simplex = true;
                break;
            }

            // Add current vertex to simplex.
            self.simplex_solver.add_vertex(w, p_world, q_world);

            let mut new_cached_separating_axis = Vec3A::ZERO;

            // Calculate the closest point to the origin.
            if !self.simplex_solver.closest(&mut new_cached_separating_axis) {
                degenerate_simplex = 3;
                check_simplex = true;
                break;
            }

            if new_cached_separating_axis.length_squared() < REL_ERROR2 {
                self.separating_axis = new_cached_separating_axis;
                degenerate_simplex = 6;
                check_simplex = true;
                break;
            }

            let previous_squared_distance = squared_distance;
            squared_distance = new_cached_separating_axis.length_squared();

            // Are we getting any closer?
            if previous_squared_distance - squared_distance
                <= f32::EPSILON * previous_squared_distance
            {
                check_simplex = true;
                degenerate_simplex = 12;
                break;
            }

            self.separating_axis = new_cached_separating_axis;

            if self.simplex_solver.full_simplex() {
                degenerate_simplex = 13;
                break;
            }
        }

        GjkIterationResult {
            check_simplex,
            degenerate_simplex,
            squared_distance,
        }
    }
}

/// Sphere contact against a car hitbox. The normal points from the sphere
/// toward the box.
pub(crate) struct BallCarGjkContact {
    pub normal: Vec3A,
    pub point_on_ball: Vec3A,
    pub distance: f32,
}

/// Find the GJK witness for a sphere against a box.
/// Return `None` if the simplex does not produce a separated witness.
pub(crate) fn ball_car_gjk_contact(
    box_shape: &BoxShape,
    box_trans: Affine3A,
    sphere_shape: &SphereShape,
    sphere_trans: Affine3A,
    maximum_distance_squared: f32,
) -> Option<BallCarGjkContact> {
    const REL_ERROR2: f32 = 1.0e-6;
    const MAX_ITERATIONS: usize = 1000;

    let position_offset = (box_trans.translation + sphere_trans.translation) * 0.5;
    let trans_a = Affine3A {
        matrix3: box_trans.matrix3,
        translation: box_trans.translation - position_offset,
    };
    let trans_b = Affine3A {
        matrix3: sphere_trans.matrix3,
        translation: sphere_trans.translation - position_offset,
    };

    let margin_a = box_shape.get_margin();
    let margin_b = sphere_shape.get_margin();
    let combined_margin = margin_a + margin_b;

    let mut simplex = VoronoiSimplexSolver::new();
    let mut axis = Vec3A::Y;
    let mut squared_distance = 1.0e30f32;
    let mut check_simplex = false;
    let mut iterations = 0usize;

    loop {
        let axis_in_a = trans_a.matrix3.transpose_mul_vec3a(-axis);
        let p_in_a = box_shape.local_get_supporting_vertex_without_margin(axis_in_a);
        let p_world = trans_a.transform_point3a(p_in_a);
        let q_world = trans_b.translation;
        let w = p_world - q_world;
        let delta = axis.dot(w);

        if delta > 0.0 && delta * delta > squared_distance * maximum_distance_squared {
            check_simplex = true;
            break;
        }
        if simplex.in_simplex(w) {
            check_simplex = true;
            break;
        }
        let f0 = squared_distance - delta;
        if f0 <= squared_distance * REL_ERROR2 {
            check_simplex = true;
            break;
        }

        simplex.add_vertex(w, p_world, q_world);
        let mut new_axis = Vec3A::ZERO;
        if !simplex.closest(&mut new_axis) {
            check_simplex = true;
            break;
        }
        if new_axis.length_squared() < REL_ERROR2 {
            axis = new_axis;
            check_simplex = true;
            break;
        }

        let previous_squared_distance = squared_distance;
        squared_distance = new_axis.length_squared();
        if previous_squared_distance - squared_distance <= f32::EPSILON * previous_squared_distance
        {
            check_simplex = true;
            break;
        }

        axis = new_axis;
        iterations += 1;
        if iterations > MAX_ITERATIONS {
            return None;
        }
        if simplex.full_simplex() {
            break;
        }
    }

    if !check_simplex {
        return None;
    }

    let len_sqr = axis.length_squared();
    if len_sqr <= 0.0001 {
        return None;
    }
    if len_sqr <= f32::EPSILON * f32::EPSILON {
        return None;
    }

    let inv_len = 1.0 / len_sqr.sqrt();
    let normal = axis * inv_len;
    let s = squared_distance.sqrt();
    if s <= 0.0 {
        return None;
    }

    let point_on_ball = simplex.compute_points() + axis * (margin_b / s) + position_offset;
    let distance = (1.0 / inv_len) - combined_margin;

    let mut normal = normal;
    if (box_trans.translation - sphere_trans.translation).dot(normal) < 0.0 {
        normal = -normal;
    }

    Some(BallCarGjkContact {
        normal,
        point_on_ball,
        distance,
    })
}
