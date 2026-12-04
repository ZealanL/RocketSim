//! Box-versus-triangle-mesh contact handling.
//!
//! The parent module owns the compound child AABB gate and the dispatch entry
//! points. This module owns the mesh transforms, the per-triangle callback, and
//! the GJK/EPA contact query for one compound child box.

use glam::{Affine3A, Vec3A};

use crate::{
    bullet::{
        collision::{
            narrowphase::{
                gjk::{BoxTriangleGjk, GjkResult},
                persistent_manifold::{ContactAddedCallback, PersistentManifold},
            },
            shapes::{
                bvh_triangle_mesh_shape::{BvhTriangleMeshShape, WorldTrianglePlane},
                compound_shape::CompoundShape,
                triangle_callback::ProcessTriangle,
                triangle_shape::TriangleShape,
            },
        },
        dynamics::rigid_body::{CollisionFlags, RigidBody},
        linear_math::AffineExt,
    },
    shared::Aabb,
};

/// Cached static-mesh flags for one compound box and mesh pair.
///
/// The `RigidBody` transform setters maintain `NoAngularMotion` and
/// `IdentityTransform`. This code reads the flags. It does not test the matrix.
#[derive(Clone, Copy)]
struct MeshTransformFlags {
    no_angular_motion: bool,
    identity: bool,
}

impl MeshTransformFlags {
    fn from_body(body: &RigidBody) -> Self {
        let flags = body.collision_flags;
        Self {
            no_angular_motion: flags & CollisionFlags::NoAngularMotion != 0,
            identity: flags & CollisionFlags::IdentityTransform != 0,
        }
    }
}

/// Build the box transform in triangle-mesh space.
///
/// `IdentityTransform` returns `box_world_trans` without changes.
/// `NoAngularMotion` removes the mesh translation only. The general path
/// applies the inverse mesh transform. All values are in Bullet physics meters.
#[inline]
fn mesh_pair_transform(
    mesh_trans: &Affine3A,
    flags: MeshTransformFlags,
    box_world_trans: Affine3A,
) -> Affine3A {
    if flags.identity {
        box_world_trans
    } else if flags.no_angular_motion {
        Affine3A {
            matrix3: box_world_trans.matrix3,
            translation: box_world_trans.translation - mesh_trans.translation,
        }
    } else {
        let mesh_to_local = mesh_trans.transpose();
        Affine3A {
            matrix3: mesh_to_local.matrix3 * box_world_trans.matrix3,
            translation: mesh_to_local.transform_point3a(box_world_trans.translation),
        }
    }
}

fn triangle_gate_distance_squared(contact_distance: f32, margin: f32) -> f32 {
    // The box core excludes the margin. Keep the rounding allowance and stay
    // outside the penetration fallback band, as in the GJK search bound.
    let distance = (contact_distance + margin + 0.002).max(0.02);
    distance * distance
}

#[inline]
fn triangle_axis_separates(
    triangle: &TriangleShape,
    box_in_mesh: &Affine3A,
    half: Vec3A,
    core_distance_squared: f32,
) -> bool {
    let axis = triangle.normal;
    let radius = box_in_mesh
        .matrix3
        .transpose_mul_vec3a(axis)
        .abs()
        .dot(half);
    // Use all three vertices. A rounded normal need not give the same
    // projection for all points of a thin triangle.
    let [a, b, c] = triangle
        .points
        .map(|p| (p - box_in_mesh.translation).dot(axis));
    let gap = a.min(b).min(c).max(-a.max(b).max(c)) - radius;
    gap > 0.0
        && gap * gap > core_distance_squared * axis.length_squared()
        && (a + b + c).is_finite()
}

/// Test the stored triangle plane against the full box in world space.
///
/// The box half extents include the margin. The threshold is the compound
/// body contact-breaking threshold. A positive gap on either side rejects the
/// triangle.
#[inline]
fn world_triangle_normal_separates(
    plane: WorldTrianglePlane,
    box_trans: Affine3A,
    half_with_margin: Vec3A,
    threshold: f32,
) -> bool {
    let normal = plane.normal;
    let matrix = box_trans.matrix3;
    let radius = normal.dot(matrix.x_axis).abs() * half_with_margin.x
        + normal.dot(matrix.y_axis).abs() * half_with_margin.y
        + normal.dot(matrix.z_axis).abs() * half_with_margin.z;
    let center = normal.dot(box_trans.translation);
    plane.offset - (center + radius) > threshold || (center - radius) - plane.offset > threshold
}

/// Contact witness for one compound box and one mesh triangle.
///
/// `point_on_b_world` is on the triangle body and in world space.
/// `distance` is the signed separation from GJK/EPA.
/// A negative value is a penetration. Manifold insertion uses the mesh
/// triangle normal instead of the narrowphase normal.
#[derive(Clone, Copy, Debug)]
struct BoxTriangleContact {
    point_on_b_world: Vec3A,
    distance: f32,
}

struct GjkContactSink(Option<BoxTriangleContact>);

impl GjkResult for GjkContactSink {
    fn add_contact_point(&mut self, _normal_on_b: Vec3A, point_on_b_world: Vec3A, depth: f32) {
        self.0 = Some(BoxTriangleContact {
            point_on_b_world,
            distance: depth,
        });
    }
}

struct WorldTriangleGate<'a> {
    planes: &'a [WorldTrianglePlane],
    half_with_margin: Vec3A,
    threshold: f32,
}

/// Per-triangle sink for one compound box and one triangle mesh.
///
/// Each triangle adds its point directly to the retained cache.
struct ConvexTriangleCallback<'a, T: ContactAddedCallback> {
    manifold: &'a mut PersistentManifold,
    added_contact: bool,
    convex_obj: &'a RigidBody,
    tri_obj: &'a RigidBody,
    local_convex_aabb: Aabb,
    half: Vec3A,
    maximum_distance: f32,
    box_trans: Affine3A,
    tri_trans: &'a Affine3A,
    compound_shape: &'a CompoundShape,
    gjk: Option<BoxTriangleGjk>,
    gjk_bound_squared: f32,
    box_in_mesh: Affine3A,
    gate_distance_squared: f32,
    world_triangle_gate: Option<WorldTriangleGate<'a>>,
    contact_added_callback: &'a mut T,
}

impl<T: ContactAddedCallback> ProcessTriangle for ConvexTriangleCallback<'_, T> {
    fn process_triangle(&mut self, triangle: &TriangleShape, triangle_idx: usize) {
        let tri_min = triangle.points[0]
            .min(triangle.points[1])
            .min(triangle.points[2]);
        let tri_max = triangle.points[0]
            .max(triangle.points[1])
            .max(triangle.points[2]);
        if !(tri_min.cmple(self.local_convex_aabb.max).all()
            && tri_max.cmpge(self.local_convex_aabb.min).all())
        {
            return;
        }

        if triangle_axis_separates(
            triangle,
            &self.box_in_mesh,
            self.half,
            self.gate_distance_squared,
        ) {
            return;
        }

        if let Some(gate) = &self.world_triangle_gate
            && world_triangle_normal_separates(
                gate.planes[triangle_idx],
                self.box_trans,
                gate.half_with_margin,
                gate.threshold,
            )
        {
            return;
        }

        let gjk = self.gjk.get_or_insert_with(|| {
            BoxTriangleGjk::new(
                &self.compound_shape.child_shape,
                self.box_trans,
                *self.tri_trans,
            )
        });
        let mut sink = GjkContactSink(None);
        gjk.closest_points(
            self.compound_shape,
            triangle,
            self.gjk_bound_squared,
            &mut sink,
        );
        let Some(contact) = sink.0.filter(|contact| {
            contact.distance < self.maximum_distance
                && contact.distance <= self.manifold.contact_breaking_threshold
        }) else {
            return;
        };

        self.added_contact = true;
        self.manifold.add_contact_point(
            self.convex_obj,
            self.tri_obj,
            self.tri_trans.matrix3 * triangle.normal,
            contact.point_on_b_world,
            contact.distance,
            Some(triangle_idx),
            self.contact_added_callback,
        );
    }
}

/// Test one compound child box against the triangles of a mesh body.
///
/// `box_world_trans` is the world transform of the child box. The function
/// walks the triangles near the box, inserts contact points into a manifold,
/// and refreshes it. The result is `None` when no contact point survives the
/// refresh.
///
/// The caller must apply the child AABB gate before this call.
pub(super) fn process_box_mesh_collision<T: ContactAddedCallback>(
    compound_obj: &RigidBody,
    compound_shape: &CompoundShape,
    box_world_trans: Affine3A,
    mesh_obj: &RigidBody,
    tri_mesh: &BvhTriangleMeshShape,
    contact_added_callback: &mut T,
) -> Option<PersistentManifold> {
    let mut manifold = PersistentManifold::new(compound_obj, mesh_obj);
    process_box_mesh_collision_into(
        compound_obj,
        compound_shape,
        box_world_trans,
        mesh_obj,
        tri_mesh,
        &mut manifold,
        contact_added_callback,
    );
    (!manifold.point_cache.is_empty()).then_some(manifold)
}

/// Refresh the retained points before and after inserting new contacts.
///
/// Insert points in triangle traversal order. A separate cache for new
/// points can discard a point before it competes with retained points.
/// Return `true` if a new point entered the cache.
/// The caller must apply the child AABB gate first.
pub(super) fn process_box_mesh_collision_into<T: ContactAddedCallback>(
    compound_obj: &RigidBody,
    compound_shape: &CompoundShape,
    box_world_trans: Affine3A,
    mesh_obj: &RigidBody,
    tri_mesh: &BvhTriangleMeshShape,
    manifold: &mut PersistentManifold,
    contact_added_callback: &mut T,
) -> bool {
    debug_assert_eq!(manifold.body0_idx, compound_obj.world_array_idx);
    debug_assert_eq!(manifold.body1_idx, mesh_obj.world_array_idx);
    manifold.refresh_contact_points(compound_obj, mesh_obj);

    let box_shape = &compound_shape.child_shape;
    let mesh_trans = mesh_obj.get_world_trans();
    let tri_flags = MeshTransformFlags::from_body(mesh_obj);
    let box_in_mesh_space = mesh_pair_transform(mesh_trans, tri_flags, box_world_trans);
    let aabb_in_mesh = box_shape.get_aabb(&box_in_mesh_space);

    let half = box_shape.get_half_extents();
    let margin = box_shape.get_margin();
    let threshold = compound_obj.get_contact_breaking_threshold();
    let breaking = threshold.min(mesh_obj.get_contact_breaking_threshold());
    let maximum_distance = margin + breaking;

    let world_triangle_gate = tri_mesh
        .world_triangle_planes()
        .map(|planes| WorldTriangleGate {
            planes,
            half_with_margin: half + margin,
            threshold,
        });

    let mut callback = ConvexTriangleCallback {
        manifold,
        added_contact: false,
        convex_obj: compound_obj,
        tri_obj: mesh_obj,
        local_convex_aabb: aabb_in_mesh,
        half,
        maximum_distance,
        box_trans: box_world_trans,
        tri_trans: mesh_trans,
        compound_shape,
        gjk: None,
        gjk_bound_squared: BoxTriangleGjk::search_bound_squared(maximum_distance, margin),
        box_in_mesh: box_in_mesh_space,
        gate_distance_squared: triangle_gate_distance_squared(maximum_distance, margin),
        world_triangle_gate,
        contact_added_callback,
    };

    tri_mesh.process_all_triangles(&mut callback, &aabb_in_mesh);
    let added_contact = callback.added_contact;
    if added_contact {
        manifold.refresh_contact_points(compound_obj, mesh_obj);
    }
    added_contact
}
