pub mod box_shape;
pub mod bvh_triangle_mesh_shape;
pub mod collision_shape;
pub mod compound_shape;
pub mod convex_hull_shape;
mod convex_internal_shape;
mod optimized_bvh;
mod polyhedral_convex_shape;
pub mod sphere_shape;
pub mod static_plane_shape;
pub(super) mod triangle_callback;
pub(super) mod triangle_info_map;
pub mod triangle_mesh;
mod triangle_mesh_shape;
pub(super) mod triangle_shape;

pub const CONVEX_DISTANCE_MARGIN: f32 = 0.04;
