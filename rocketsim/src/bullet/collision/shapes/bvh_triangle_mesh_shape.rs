use glam::Vec3A;

use super::{
    triangle_callback::ProcessTriangle, triangle_info_map::TriangleInfoMap,
    triangle_mesh::TriangleMesh, triangle_mesh_shape::TriangleMeshShape,
};
use crate::{
    bullet::collision::{
        dispatch::{
            internal_edge_utility::generate_internal_edge_info,
            tri_bvh_util::{NodeOverlapCallback, QuadRayNodeOverlapCallback},
        },
        shapes::{optimized_bvh::create_bvh, triangle_callback::ProcessQuadRayTriangle},
    },
    shared::{Aabb, QuadRayInfo, bvh::Tree},
};

#[derive(Clone)]
pub struct BvhTriangleMeshShape {
    bvh: Tree,
    mesh_interface: TriangleMesh,
    triangle_info_map: TriangleInfoMap,
    pub aabb_ident_cache: Aabb,
    world_triangle_planes: Option<Box<[WorldTrianglePlane]>>,
}

/// Unit normal and plane offset of one triangle in stored mesh coordinates.
///
/// The offset is `normal.dot(triangle.points[0])`. A component-local frame can
/// move vertices. These planes keep the stored triangle direction available
/// for the box-mesh normal gate.
#[derive(Clone, Copy, Debug)]
pub(crate) struct WorldTrianglePlane {
    pub normal: Vec3A,
    pub offset: f32,
}

impl WorldTrianglePlane {
    pub(crate) fn from_mesh(mesh: &TriangleMesh) -> Box<[Self]> {
        mesh.get_tris()
            .iter()
            .map(|triangle| Self {
                normal: triangle.normal,
                offset: triangle.normal.dot(triangle.points[0]),
            })
            .collect()
    }
}

impl BvhTriangleMeshShape {
    pub(crate) fn new(
        mesh_interface: TriangleMesh,
        world_triangle_planes: Option<Box<[WorldTrianglePlane]>>,
    ) -> Self {
        debug_assert!(
            world_triangle_planes
                .as_ref()
                .is_none_or(|planes| { planes.len() == mesh_interface.get_total_num_faces() })
        );

        let triangle_mesh_shape = TriangleMeshShape::new(&mesh_interface);

        // pre-calculate the aabb
        let aabb_ident_cache = triangle_mesh_shape.get_ident_aabb();

        let bvh = create_bvh(&mesh_interface, triangle_mesh_shape.local_aabb);
        let triangle_info_map = generate_internal_edge_info(&bvh, &mesh_interface);

        Self {
            bvh,
            mesh_interface,
            triangle_info_map,
            aabb_ident_cache,
            world_triangle_planes,
        }
    }

    pub(crate) fn world_triangle_planes(&self) -> Option<&[WorldTrianglePlane]> {
        self.world_triangle_planes.as_deref()
    }

    pub const fn get_triangle_info_map(&self) -> &TriangleInfoMap {
        &self.triangle_info_map
    }

    pub const fn get_mesh_interface(&self) -> &TriangleMesh {
        &self.mesh_interface
    }

    pub fn process_all_triangles<T: ProcessTriangle>(&self, callback: &mut T, aabb: &Aabb) {
        let mut my_node_callback = NodeOverlapCallback::new(self.get_mesh_interface(), callback);
        self.bvh
            .report_aabb_overlapping_node(&mut my_node_callback, aabb);
    }

    pub fn check_overlap_with(&self, aabb: &Aabb) -> bool {
        self.bvh.check_overlap_with(aabb)
    }

    pub fn perform_quad_raycast<T: ProcessQuadRayTriangle>(
        &self,
        callback: &mut T,
        ray_info: &mut QuadRayInfo,
    ) {
        let mut my_node_callback =
            QuadRayNodeOverlapCallback::new(self.get_mesh_interface(), callback);
        self.bvh
            .report_quad_ray_overlapping_node(&mut my_node_callback, ray_info);
    }
}
