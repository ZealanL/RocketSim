#[cfg(target_arch = "x86_64")]
use glam::Mat3A;
use glam::{Affine3A, Vec3A};

use super::{
    GjkResult,
    closest_point_input::ClosestPointInput,
    penetration::{GjkEpa2Result, calc_pen_depth},
    solver::VoronoiSimplexSolver,
};
use crate::bullet::collision::shapes::{
    box_shape::BoxShape, collision_shape::CollisionShapes, compound_shape::CompoundShape,
    sphere_shape::SphereShape, triangle_shape::TriangleShape,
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
    simplex_solver: VoronoiSimplexSolver,
}

fn center_pair(mut a: Affine3A, mut b: Affine3A) -> (Affine3A, Affine3A, Vec3A) {
    let offset = (a.translation + b.translation) * 0.5;
    a.translation -= offset;
    b.translation -= offset;
    (a, b, offset)
}

/// Reuse box support points for triangles with the same pair of transforms.
pub(crate) struct BoxTriangleGjk {
    a: Affine3A,
    b: Affine3A,
    offset: Vec3A,
    corners: [Vec3A; 8],
    #[cfg(target_arch = "x86_64")]
    box_to_local: Mat3A,
    #[cfg(target_arch = "x86_64")]
    mesh_to_local: Option<Mat3A>,
}

impl BoxTriangleGjk {
    pub(crate) fn search_bound_squared(contact_distance: f32, margin: f32) -> f32 {
        // The support-plane bound uses the box core. The contact filter uses
        // the margin-adjusted distance. Leave 2 mm for rounding and keep the
        // bound above the 10 mm penetration fallback band.
        let bound = (contact_distance + margin + 0.002).clamp(0.02, 10.0);
        bound * bound
    }

    pub(crate) fn new(box_shape: &BoxShape, a: Affine3A, b: Affine3A) -> Self {
        let (a, b, offset) = center_pair(a, b);
        let corners = core::array::from_fn(|i| {
            let dir = Vec3A::new(
                if i & 1 == 0 { 1.0 } else { -1.0 },
                if i & 2 == 0 { 1.0 } else { -1.0 },
                if i & 4 == 0 { 1.0 } else { -1.0 },
            );
            a.transform_point3a(box_shape.local_get_supporting_vertex_without_margin(dir))
        });
        Self {
            a,
            b,
            offset,
            corners,
            #[cfg(target_arch = "x86_64")]
            box_to_local: a.matrix3.transpose(),
            #[cfg(target_arch = "x86_64")]
            mesh_to_local: (b.matrix3 != Mat3A::IDENTITY).then(|| b.matrix3.transpose()),
        }
    }

    pub(crate) fn closest_points<T: GjkResult>(
        &self,
        box_shape: &CompoundShape,
        triangle: &TriangleShape,
        maximum_distance_squared: f32,
        output: &mut T,
    ) {
        #[cfg(target_arch = "x86_64")]
        let support = {
            let [a, b, c] = triangle.points;
            let triangle_dots = Mat3A::from_cols(a, b, c).transpose();
            let points = triangle.points.map(|p| self.b.transform_point3a(p));
            move |axis: Vec3A| {
                // On x86-64 the matrix product sums each dot as (x + y) + z,
                // in the same order as Vec3A::dot. Other targets can differ.
                let dir_a = self.box_to_local * -axis;
                // The support index compares dot products, so the sign of zero
                // in the direction does not affect it. Keep the point transform.
                let dir_b = self.mesh_to_local.map_or(axis, |m| m * axis);
                let corner = dir_a.cmplt(Vec3A::ZERO).bitmask() as usize;
                let vertex = (triangle_dots * dir_b).max_position();
                (self.corners[corner], points[vertex])
            }
        };
        #[cfg(not(target_arch = "x86_64"))]
        let support = |axis: Vec3A| {
            let dir_a = self.a.matrix3.transpose_mul_vec3a(-axis);
            let dir_b = self.b.matrix3.transpose_mul_vec3a(axis);
            let corner = dir_a.cmplt(Vec3A::ZERO).bitmask() as usize;
            let q = triangle.local_get_supporting_vertex_without_margin(dir_b);
            (self.corners[corner], self.b.transform_point3a(q))
        };
        GjkPairDetector::new(box_shape.get_margin(), 0.0).solve(
            maximum_distance_squared,
            self.offset,
            support,
            || {
                calc_pen_depth(
                    &CollisionShapes::Compound(*box_shape),
                    &CollisionShapes::Triangle(*triangle),
                    &self.a,
                    &self.b,
                )
            },
            output,
        );
    }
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
            simplex_solver: VoronoiSimplexSolver::new(),
        }
    }

    pub fn get_closest_points<T: GjkResult>(
        self,
        input: &ClosestPointInput,
        shape_a: &CollisionShapes,
        shape_b: &CollisionShapes,
        output: &mut T,
    ) {
        let (a, b, offset) = center_pair(*input.transform_a, *input.transform_b);
        self.solve(
            input.maximum_distance_squared,
            offset,
            |axis| {
                let dir_a = a.matrix3.transpose_mul_vec3a(-axis);
                let dir_b = b.matrix3.transpose_mul_vec3a(axis);
                let p = shape_a.local_get_support_vertex_without_margin(dir_a);
                let q = shape_b.local_get_support_vertex_without_margin(dir_b);
                (a.transform_point3a(p), b.transform_point3a(q))
            },
            || calc_pen_depth(shape_a, shape_b, &a, &b),
            output,
        );
    }

    fn solve<T: GjkResult>(
        mut self,
        maximum_distance_squared: f32,
        position_offset: Vec3A,
        support: impl Fn(Vec3A) -> (Vec3A, Vec3A),
        penetration: impl FnOnce() -> Option<GjkEpa2Result>,
        output: &mut T,
    ) {
        let GjkIterationResult {
            check_simplex,
            mut degenerate_simplex,
            squared_distance,
        } = self.update_separating_axis_and_simplex(maximum_distance_squared, support);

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
            && let Some(result) = penetration()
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
        if is_valid && (distance < 0.0 || distance * distance < maximum_distance_squared) {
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
        maximum_distance_squared: f32,
        support: impl Fn(Vec3A) -> (Vec3A, Vec3A),
    ) -> GjkIterationResult {
        let mut check_simplex = false;
        let mut degenerate_simplex = 0;
        let mut squared_distance = f32::MAX;

        for _ in 0..MAX_ITERATIONS {
            let (p_world, q_world) = support(self.separating_axis);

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

#[cfg(test)]
mod tests {
    use glam::Quat;

    use super::*;

    #[derive(Default)]
    struct ContactBits(Option<[u32; 7]>);

    impl GjkResult for ContactBits {
        fn add_contact_point(&mut self, normal: Vec3A, point: Vec3A, distance: f32) {
            self.0 = Some(
                [
                    normal.x, normal.y, normal.z, point.x, point.y, point.z, distance,
                ]
                .map(f32::to_bits),
            );
        }
    }

    impl ContactBits {
        fn below(self, cutoff: f32) -> Option<[u32; 7]> {
            self.0.filter(|bits| f32::from_bits(bits[6]) < cutoff)
        }
    }

    #[test]
    fn cached_box_support_preserves_triangle_contacts() {
        let shape =
            CompoundShape::new(BoxShape::new(Vec3A::new(0.5, 0.4, 0.3)), Affine3A::IDENTITY);
        let generic_shape = CollisionShapes::Compound(shape);
        let triangles = [
            TriangleShape::new([
                Vec3A::new(-2.0, -2.0, 0.0),
                Vec3A::new(2.0, -2.0, 0.0),
                Vec3A::new(0.0, 2.0, 0.0),
            ]),
            TriangleShape::new([Vec3A::ZERO, Vec3A::X, Vec3A::Y]),
        ];
        let cutoff = 0.06;
        let bound_squared = BoxTriangleGjk::search_bound_squared(cutoff, shape.get_margin());
        let mut saw_overlap = false;
        let mut saw_separation = false;
        let mut saw_cutoff_rejection = false;
        for mesh in [
            Affine3A::IDENTITY,
            Affine3A::from_translation(Vec3A::new(30.0, -40.0, 9.0).into()),
            Affine3A::from_rotation_translation(
                Quat::from_rotation_y(0.7),
                Vec3A::new(30.0, -40.0, 9.0).into(),
            ),
        ] {
            for height in [0.1, 0.28, 0.32, 0.3599, 0.36, 0.3601, 0.363, 1.2, 6.0] {
                let a = mesh
                    * Affine3A::from_rotation_translation(
                        Quat::from_rotation_z(0.4),
                        Vec3A::new(0.2, 0.1, height).into(),
                    );
                let input = ClosestPointInput::new(&a, &mesh, 10.0);
                let cached = BoxTriangleGjk::new(&shape.child_shape, a, mesh);
                for triangle in triangles {
                    let mut expected = ContactBits::default();
                    let mut actual = ContactBits::default();
                    GjkPairDetector::new(shape.get_margin(), 0.0).get_closest_points(
                        &input,
                        &generic_shape,
                        &CollisionShapes::Triangle(triangle),
                        &mut expected,
                    );
                    cached.closest_points(
                        &shape,
                        &triangle,
                        input.maximum_distance_squared,
                        &mut actual,
                    );
                    assert_eq!(
                        actual.0, expected.0,
                        "box height {height}, triangle {triangle:?}"
                    );
                    let mut bounded = ContactBits::default();
                    cached.closest_points(&shape, &triangle, bound_squared, &mut bounded);
                    let unfiltered = expected.0;
                    let expected = expected.below(cutoff);
                    let bounded = bounded.below(cutoff);
                    assert_eq!(
                        bounded, expected,
                        "box height {height}, triangle {triangle:?}"
                    );
                    match bounded {
                        Some(bits) if f32::from_bits(bits[6]) < 0.0 => saw_overlap = true,
                        Some(_) => saw_separation = true,
                        None => saw_cutoff_rejection |= unfiltered.is_some(),
                    }
                }
            }
        }
        assert!(saw_overlap && saw_separation && saw_cutoff_rejection);
    }
}
