use glam::{Affine3A, Mat3A, Vec2, Vec3A, Vec4};

use crate::{
    bullet::collision::dispatch::quad_ray_callbacks::{
        BridgeTriQuadRayCallback, QuadRayResultCallback,
    },
    shared::{Aabb, QuadRayInfo},
};

#[derive(Clone, Copy)]
pub struct PlaneContactFrame {
    pub basis: Mat3A,
    pub origin: Vec3A,
}

/// How a plane ray computes its hit fraction.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
enum PlaneRayFraction {
    /// Normalize the ray and divide the plane distance by the ray length.
    #[default]
    UnitDirection,
    /// Use origin-relative dot products and one plane fraction division.
    PlaneOffset,
}

#[derive(Clone, Copy)]
pub struct StaticPlaneShape {
    plane_normal: Vec3A,
    /// Normal reported by ray tests. It can differ from the contact normal at
    /// the last bits. The contact normal keeps the axis-aligned bounds.
    ray_normal: Vec3A,
    ray_fraction: PlaneRayFraction,
    is_single_axis: bool,
    single_axis_idx: usize,
    single_axis_backwards: bool,
    contact_frame: Option<PlaneContactFrame>,
    contact_half_extents: Option<Vec2>,
    pub aabb_ident_cache: Aabb,
    pub aabb_cache: Aabb,
    /// Exact plane bounds with no contact-threshold offset.
    ///
    /// Use these bounds to retire sweep pairs. Keep `aabb_cache` for contact
    /// detection near the plane.
    pub exact_aabb_cache: Aabb,
    #[cfg(debug_assertions)]
    pub aabb_cache_trans: Affine3A,
}

impl StaticPlaneShape {
    pub fn new(
        world_trans: Affine3A,
        plane_normal: Vec3A,
        contact_frame: Option<PlaneContactFrame>,
        contact_half_extents: Option<Vec2>,
    ) -> Self {
        debug_assert!(plane_normal.is_normalized());
        debug_assert!(contact_half_extents.is_none() || plane_normal == Vec3A::Z);

        let [x, y, z]: [bool; 3] = plane_normal.abs().cmpge(Vec3A::splat(f32::EPSILON)).into();

        let (is_single_axis, single_axis_idx, single_axis_backwards) =
            if u8::from(x) + u8::from(y) + u8::from(z) == 1 {
                let axis = plane_normal.abs().max_position();

                (true, axis, plane_normal[axis].is_sign_negative())
            } else {
                (false, 0, false)
            };

        let mut plane = Self {
            plane_normal,
            ray_normal: plane_normal,
            ray_fraction: PlaneRayFraction::UnitDirection,
            is_single_axis,
            single_axis_idx,
            single_axis_backwards,
            contact_frame,
            contact_half_extents,
            aabb_ident_cache: Aabb::ZERO,
            aabb_cache: Aabb::ZERO,
            exact_aabb_cache: Aabb::ZERO,
            #[cfg(debug_assertions)]
            aabb_cache_trans: world_trans,
        };

        plane.aabb_ident_cache = plane.get_aabb(&Affine3A::IDENTITY);
        plane.aabb_cache = plane.get_aabb(&world_trans);
        plane.exact_aabb_cache = plane.get_aabb_with_offset(&world_trans, 0.0);

        plane
    }

    pub fn get_aabb(&self, t: &Affine3A) -> Aabb {
        self.get_aabb_with_offset(t, 0.2)
    }

    /// Axis-aligned bounds with a caller-supplied threshold offset.
    fn get_aabb_with_offset(&self, t: &Affine3A, offset: f32) -> Aabb {
        let mut min = Vec3A::MIN;
        let mut max = Vec3A::MAX;

        if self.is_single_axis {
            min[self.single_axis_idx] = t.translation[self.single_axis_idx] - offset;
            max[self.single_axis_idx] = t.translation[self.single_axis_idx] + offset;

            (if self.single_axis_backwards {
                &mut max
            } else {
                &mut min
            })[self.single_axis_idx] = if self.single_axis_backwards {
                f32::MAX
            } else {
                f32::MIN
            };
        }

        if let Some(half_extents) = self.contact_half_extents {
            let half = Vec3A::new(half_extents.x + offset, half_extents.y + offset, 0.0);
            min = (t.translation - half).with_z(min.z);
            max = (t.translation + half).with_z(max.z);
        }

        Aabb { min, max }
    }

    pub const fn get_plane_normal(&self) -> Vec3A {
        self.plane_normal
    }

    /// Use a separate normal for ray tests.
    #[must_use]
    pub const fn with_ray_normal(mut self, ray_normal: Vec3A) -> Self {
        self.ray_normal = ray_normal;
        self
    }

    /// Use origin-relative dot products for the ray hit fraction.
    #[must_use]
    pub const fn with_plane_offset_fraction(mut self) -> Self {
        self.ray_fraction = PlaneRayFraction::PlaneOffset;
        self
    }

    pub const fn contact_frame(&self) -> Option<PlaneContactFrame> {
        self.contact_frame
    }

    pub fn contains_contact(&self, point_in_plane: Vec3A, threshold: f32) -> bool {
        self.contact_half_extents.is_none_or(|half| {
            point_in_plane
                .truncate()
                .abs()
                .cmple(half + Vec2::splat(threshold))
                .all()
        })
    }

    pub fn perform_quad_raycast<T: QuadRayResultCallback>(
        &self,
        result_callback: &mut BridgeTriQuadRayCallback<T>,
        ray_info: &QuadRayInfo,
    ) {
        // The goal floor adds a contact surface over the main floor. Rays
        // hit the main floor only.
        if self.contact_half_extents.is_some() {
            return;
        }

        let plane = &self.aabb_ident_cache;
        if !ray_info.aabb.intersects(plane) {
            return;
        }

        let sources = ray_info.ray_sources;
        let targets = ray_info.ray_targets;

        let source_x = Vec4::new(sources[0].x, sources[1].x, sources[2].x, sources[3].x);
        let source_y = Vec4::new(sources[0].y, sources[1].y, sources[2].y, sources[3].y);
        let source_z = Vec4::new(sources[0].z, sources[1].z, sources[2].z, sources[3].z);

        let target_x = Vec4::new(targets[0].x, targets[1].x, targets[2].x, targets[3].x);
        let target_y = Vec4::new(targets[0].y, targets[1].y, targets[2].y, targets[3].y);
        let target_z = Vec4::new(targets[0].z, targets[1].z, targets[2].z, targets[3].z);

        let delta_x = target_x - source_x;
        let delta_y = target_y - source_y;
        let delta_z = target_z - source_z;

        let ray_mask = if self.offset_hit_implies_slab_hit(ray_info, result_callback.hit_fraction) {
            0b1111
        } else {
            QuadRayInfo::intersect_quad_ray_aabb(
                &[source_x, source_y, source_z],
                &[
                    Vec4::ONE / delta_x,
                    Vec4::ONE / delta_y,
                    Vec4::ONE / delta_z,
                ],
                plane,
                result_callback.hit_fraction,
            )
        };
        if ray_mask == 0 {
            return;
        }

        let normal = self.ray_normal;
        let (hit_fraction, hit_mask) = match self.ray_fraction {
            PlaneRayFraction::UnitDirection => {
                let dist = (delta_x * delta_x + delta_y * delta_y + delta_z * delta_z).sqrt();
                let inv_dist = Vec4::ONE / dist;

                let dir_x = delta_x * inv_dist;
                let dir_y = delta_y * inv_dist;
                let dir_z = delta_z * inv_dist;

                let dir_align = dir_x * normal.x + dir_y * normal.y + dir_z * normal.z;
                let dir_align_mask = dir_align.abs().cmpge(Vec4::splat(f32::EPSILON));
                if !dir_align_mask.any() {
                    return;
                }

                let normal_start = source_x * normal.x + source_y * normal.y + source_z * normal.z;

                let t = -normal_start / dir_align;

                let t_mask = t.cmpge(Vec4::ZERO) & t.cmplt(dist);
                let hit_mask = ray_mask & (dir_align_mask & t_mask).bitmask() as u8;
                (t / dist, hit_mask)
            }
            PlaneRayFraction::PlaneOffset => {
                let (numer, denom) = plane_offset_terms(
                    [source_x, source_y, source_z],
                    [delta_x, delta_y, delta_z],
                    normal,
                );
                // Keep the scalar plane checks: the numerator is the source
                // distance to the plane and the denominator is the full
                // segment distance along the normal.
                let epsilon = Vec4::splat(f32::EPSILON);
                let valid = denom.cmpgt(epsilon) & numer.cmpgt(epsilon) & numer.cmple(denom);
                let hit_mask = ray_mask & valid.bitmask() as u8;
                (numer / denom, hit_mask)
            }
        };
        if hit_mask == 0 {
            return;
        }

        for (i, hit_fraction) in hit_fraction.to_array().into_iter().enumerate() {
            if (hit_mask & (1 << i)) == 0 {
                continue;
            }

            result_callback.report_hit(normal, hit_fraction, i);
        }
    }

    /// A valid origin-relative hit also crosses this plane's AABB when the
    /// ray normal and the bound use the same axis. In this coordinate range,
    /// the 0.2 BT bound padding is larger than the slab arithmetic error.
    /// Keep the full slab test for tilted normals and large coordinates.
    fn offset_hit_implies_slab_hit(&self, rays: &QuadRayInfo<'_>, hit_fraction: Vec4) -> bool {
        const MAX_COORD: Vec3A = Vec3A::splat(16_384.0);

        self.ray_fraction == PlaneRayFraction::PlaneOffset
            && self.is_single_axis
            && self.ray_normal == self.plane_normal
            && self.ray_normal.abs() == Vec3A::AXES[self.single_axis_idx]
            && (rays.aabb.min.cmpge(-MAX_COORD) & rays.aabb.max.cmple(MAX_COORD)).all()
            && (hit_fraction.cmpge(Vec4::ZERO) & hit_fraction.cmple(Vec4::ONE)).all()
    }
}

/// Origin-relative plane ray terms.
///
/// Sum each dot product in Y, X, Z order and use one division for the
/// fraction. Keep the subtraction order. Rounding changes the hit point.
fn plane_offset_terms(sources: [Vec4; 3], deltas: [Vec4; 3], normal: Vec3A) -> (Vec4, Vec4) {
    let nx = Vec4::splat(normal.x);
    let ny = Vec4::splat(normal.y);
    let nz = Vec4::splat(normal.z);
    let [source_x, source_y, source_z] = sources;
    let [delta_x, delta_y, delta_z] = deltas;
    let numer = (source_y * ny + source_x * nx) + source_z * nz;
    let denom = -((delta_y * ny + delta_x * nx) + delta_z * nz);
    (numer, denom)
}
