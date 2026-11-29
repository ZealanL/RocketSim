use glam::Vec3A;

mod closest_point_input;
mod gjk_pair_detector;
mod penetration;
mod point_convex_cast;
mod solver;
mod subsimplex_convex_cast;

pub use closest_point_input::ClosestPointInput;
pub use gjk_pair_detector::GjkPairDetector;
pub(crate) use gjk_pair_detector::{BoxTriangleGjk, ball_car_gjk_contact};
pub use point_convex_cast::calc_point_time_of_impact;
pub use subsimplex_convex_cast::calc_time_of_impact;

pub trait GjkResult {
    fn add_contact_point(&mut self, normal_on_b: Vec3A, point_on_b_world: Vec3A, depth: f32);
}
