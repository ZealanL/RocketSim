use std::mem;

use glam::Vec3A;

use crate::{
    bullet::{
        collision::{
            dispatch::internal_edge_utility::adjust_internal_edge_contacts,
            narrowphase::{
                manifold_point::ManifoldPoint,
                persistent_manifold::{ContactAddedCallback, PersistentManifold},
            },
            shapes::collision_shape::CollisionShapes,
        },
        dynamics::rigid_body::RigidBody,
    },
    consts,
    sim::UserInfoType,
};

/// Contact geometry that the arena handlers read.
///
/// A handler reads only these three vectors. The vectors are copied before
/// internal-edge adjustment changes the manifold point.
#[derive(Debug, Default, Copy, Clone)]
pub(crate) struct ContactGeometry {
    pub pos_world_on_a: Vec3A,
    pub pos_world_on_b: Vec3A,
    pub normal_world_on_b: Vec3A,
}

impl ContactGeometry {
    fn from_point(point: &ManifoldPoint) -> Self {
        Self {
            pos_world_on_a: point.pos_world_on_a,
            pos_world_on_b: point.pos_world_on_b,
            normal_world_on_b: point.normal_world_on_b,
        }
    }
}

// Store one contact event.
#[derive(Debug, Copy, Clone)]
pub(crate) struct ContactRecord {
    pub is_swap: bool,
    pub rb_idx_a: usize,
    pub rb_idx_b: usize,
    pub geometry: ContactGeometry,
}

#[derive(Debug, Copy, Clone)]
pub(crate) struct BallWorldContactRecord {
    pub rb_idx: usize,
    pub contact_point: Vec3A,
    pub contact_normal: Vec3A,
}

/// Sum of one world object's contact normals for one car this tick.
///
/// The arena keeps one group per `(car, world object)` pair. The sum is
/// normalized when the game world-contact normal is built. The buffer is
/// cleared every tick and keeps its capacity.
#[derive(Debug, Copy, Clone)]
pub(crate) struct WorldContactNormalGroup {
    pub car_idx: usize,
    pub object_idx: usize,
    pub sum: Vec3A,
}

#[derive(Clone, Copy)]
struct PendingBallExtraHit {
    rank: usize,
    event_idx: usize,
    velocity_uu: Vec3A,
}

// Track contacts reported by Bullet callbacks.
#[derive(Clone)]
pub(crate) struct ArenaContactTracker {
    collision_records: Vec<ContactRecord>,
    ball_world_records: Vec<BallWorldContactRecord>,
    world_normal_groups: Vec<WorldContactNormalGroup>,
    ball_extra_hits: Vec<PendingBallExtraHit>,
    ball_only: bool,
}

impl ArenaContactTracker {
    pub fn new() -> Self {
        Self {
            collision_records: Vec::with_capacity(4), // Reserve space for common contact counts.
            ball_world_records: Vec::with_capacity(4),
            world_normal_groups: Vec::with_capacity(4),
            ball_extra_hits: Vec::new(),
            ball_only: false,
        }
    }

    /// Create empty storage with no reserved capacity.
    ///
    /// Use this method only for reusable step scratch. Arena construction uses
    /// [`ArenaContactTracker::new`].
    pub(super) fn new_empty() -> Self {
        Self {
            collision_records: Vec::new(),
            ball_world_records: Vec::new(),
            world_normal_groups: Vec::new(),
            ball_extra_hits: Vec::new(),
            ball_only: false,
        }
    }

    pub fn set_ball_only(&mut self, ball_only: bool) {
        self.ball_only = ball_only;
    }

    pub const fn num_records(&self) -> usize {
        self.collision_records.len()
    }

    pub fn get_record(&self, idx: usize) -> &ContactRecord {
        &self.collision_records[idx]
    }

    pub const fn num_ball_world_records(&self) -> usize {
        self.ball_world_records.len()
    }

    pub fn get_ball_world_record(&self, idx: usize) -> &BallWorldContactRecord {
        &self.ball_world_records[idx]
    }

    pub(super) fn queue_ball_extra_hit(
        &mut self,
        rank: usize,
        event_idx: usize,
        velocity_uu: Vec3A,
    ) {
        self.ball_extra_hits.push(PendingBallExtraHit {
            rank,
            event_idx,
            velocity_uu,
        });
    }

    pub(super) fn drain_ball_extra_hits(&mut self) -> impl Iterator<Item = (usize, Vec3A)> + '_ {
        // The hit gate queues at most one impulse for each car. Use body
        // order because the order of additions can change the result.
        self.ball_extra_hits.sort_unstable_by_key(|hit| hit.rank);
        self.ball_extra_hits
            .drain(..)
            .map(|hit| (hit.event_idx, hit.velocity_uu))
    }

    pub(super) fn clear_ball_extra_hits(&mut self) {
        self.ball_extra_hits.clear();
    }

    pub fn clear_records(&mut self) {
        self.collision_records.clear();
        self.ball_world_records.clear();
        self.world_normal_groups.clear();
        self.clear_ball_extra_hits();
    }

    /// Remove all records and reset the per-step ball-only flag.
    ///
    /// Keep vector capacity for the next step. Use this method on a
    /// caller-owned scratch tracker after each step and after panic unwinding.
    pub(crate) fn reset_transient(&mut self) {
        self.clear_records();
        self.ball_only = false;
    }

    /// Add one car-world contact normal to its `(car, object)` group.
    ///
    /// The first contact for a pair allocates the group. Later contacts add to
    /// it. There is no object count limit: the arena has one group per pair
    /// that occurs in the tick.
    pub fn add_world_contact_normal(&mut self, car_idx: usize, object_idx: usize, normal: Vec3A) {
        if let Some(group) = self
            .world_normal_groups
            .iter_mut()
            .find(|group| group.car_idx == car_idx && group.object_idx == object_idx)
        {
            group.sum += normal;
        } else {
            self.world_normal_groups.push(WorldContactNormalGroup {
                car_idx,
                object_idx,
                sum: normal,
            });
        }
    }

    pub fn world_contact_normal_groups(&self) -> &[WorldContactNormalGroup] {
        &self.world_normal_groups
    }
}

impl ContactAddedCallback for ArenaContactTracker {
    fn callback<'a>(
        &mut self,
        manifold_point: &mut ManifoldPoint,
        mut body_a: &'a RigidBody,
        mut body_b: &'a RigidBody,
        idx: Option<usize>,
    ) {
        debug_assert!(body_a.has_contact_response() || body_b.has_contact_response());

        let should_swap =
            if body_a.user_idx != UserInfoType::None && body_b.user_idx != UserInfoType::None {
                body_a.user_idx > body_b.user_idx
            } else {
                body_b.user_idx != UserInfoType::None
            };

        if should_swap {
            mem::swap(&mut body_a, &mut body_b);
        }

        let user_idx_a = body_a.user_idx;
        let user_idx_b = body_b.user_idx;

        if user_idx_a == UserInfoType::Car {
            let hit_coefs = match user_idx_b {
                UserInfoType::Ball => consts::car::HIT_BALL_COEFS,
                UserInfoType::Car => consts::car::HIT_CAR_COEFS,
                _ => consts::car::HIT_WORLD_COEFS,
            };
            manifold_point.combined_friction = hit_coefs.friction;
            manifold_point.combined_restitution = hit_coefs.restitution;
        } else if user_idx_a == UserInfoType::Ball
            && user_idx_b == UserInfoType::None
            && body_b.is_static_obj()
            && matches!(body_a.get_collision_shape(), CollisionShapes::Sphere(_))
        {
            // The special solver puts the contact lever on the normal axis.
            // A puck needs its actual rim contact to generate torque.
            manifold_point.is_special = true;
        }

        // Record contact data before edge adjustment changes the manifold.
        if self.ball_only
            && user_idx_a == UserInfoType::Ball
            && user_idx_b == UserInfoType::None
            && body_b.is_static_obj()
        {
            self.ball_world_records.push(BallWorldContactRecord {
                rb_idx: body_a.world_array_idx,
                contact_point: manifold_point.pos_world_on_b,
                contact_normal: manifold_point.normal_world_on_b,
            });
        } else {
            self.collision_records.push(ContactRecord {
                is_swap: should_swap,
                rb_idx_a: body_a.world_array_idx,
                rb_idx_b: body_b.world_array_idx,
                geometry: ContactGeometry::from_point(manifold_point),
            });
        }

        if let Some(idx) = idx {
            adjust_internal_edge_contacts(manifold_point, body_b, idx);
        }
    }

    // Only restore car-world contact state. Do not repeat car-ball or car-car
    // callbacks, which can apply additional impulses.
    fn contact_processed<'a>(
        &mut self,
        manifold_point: &ManifoldPoint,
        mut body_a: &'a RigidBody,
        mut body_b: &'a RigidBody,
    ) {
        let should_swap =
            if body_a.user_idx != UserInfoType::None && body_b.user_idx != UserInfoType::None {
                body_a.user_idx > body_b.user_idx
            } else {
                body_b.user_idx != UserInfoType::None
            };

        if should_swap {
            mem::swap(&mut body_a, &mut body_b);
        }

        if body_a.user_idx != UserInfoType::Car
            || body_b.user_idx == UserInfoType::Ball
            || body_b.user_idx == UserInfoType::Car
        {
            return;
        }

        self.collision_records.push(ContactRecord {
            is_swap: should_swap,
            rb_idx_a: body_a.world_array_idx,
            rb_idx_b: body_b.world_array_idx,
            geometry: ContactGeometry::from_point(manifold_point),
        });
    }

    // Read the final merged manifold points for the world-contact normal.
    // Keep the add and retained callbacks unchanged.
    fn manifold_processed<'a>(
        &mut self,
        manifold: &PersistentManifold,
        mut body_a: &'a RigidBody,
        mut body_b: &'a RigidBody,
    ) {
        let should_swap =
            if body_a.user_idx != UserInfoType::None && body_b.user_idx != UserInfoType::None {
                body_a.user_idx > body_b.user_idx
            } else {
                body_b.user_idx != UserInfoType::None
            };

        if should_swap {
            mem::swap(&mut body_a, &mut body_b);
        }

        if body_a.user_idx != UserInfoType::Car
            || body_b.user_idx == UserInfoType::Ball
            || body_b.user_idx == UserInfoType::Car
        {
            return;
        }

        for point in manifold.point_cache.iter() {
            self.add_world_contact_normal(
                body_a.user_pointer,
                body_b.world_array_idx,
                point.normal_world_on_b,
            );
        }
    }
}
