use glam::{Quat, Vec3A};

use super::{
    constraint_solver::seq_impulse_constraint_solver::SeqImpulseConstraintSolver,
    rigid_body::{ActivationState, RigidBody, RigidBodyUpdateInfo},
    simulation_island_manager::SimulationIslandManager,
};
use crate::{
    bullet::{
        collision::{
            broadphase::{CollisionFilterGroups, GridBroadphase},
            dispatch::{
                collision_dispatcher::CollisionDispatcher,
                collision_world::CollisionWorld,
                quad_ray_callbacks::{QuadRayCallback, QuadRayResultCallback},
            },
            narrowphase::persistent_manifold::{ContactAddedCallback, PersistentManifold},
            shapes::collision_shape::CollisionShapes,
        },
        dynamics::rigid_body::Impulse,
        linear_math::integrate_trans_no_rot,
    },
    shared::{Aabb, QuadRayInfo},
    sim::UserInfoType,
};

/// Rotation result saved by the prediction phase.
///
/// The solver can change angular velocity and the basis. Reuse the saved
/// rotation only when both inputs keep the same bits.
#[derive(Clone, Copy)]
struct PredictedRotation {
    ang_vel: Vec3A,
    quat: Quat,
}

impl PredictedRotation {
    fn matches(&self, body: &RigidBody) -> bool {
        body.integrates_rotation()
            && body.rotation_source_is_cached()
            && same_vec3_bits(self.ang_vel, body.ang_vel)
    }
}

/// Compare vector components by raw bits.
///
/// `==` treats `-0.0` and `0.0` as equal, but the integration result can differ.
#[inline]
fn same_vec3_bits(a: Vec3A, b: Vec3A) -> bool {
    a.x.to_bits() == b.x.to_bits()
        && a.y.to_bits() == b.y.to_bits()
        && a.z.to_bits() == b.z.to_bits()
}

#[derive(Clone)]
pub struct DiscreteDynamicsWorld {
    collision_world: CollisionWorld,
    solver: SeqImpulseConstraintSolver,
    dynamic_body_idcs: Vec<usize>,
    island_manager: SimulationIslandManager,
    gravity: Vec3A,
    ball_only: bool,
    /// True when the arena handles ball drag before the wheel-ray updates.
    ball_drag_pre_applied: bool,
    /// Scratch rotations in dynamic body order. Prediction writes every entry
    /// before the solver runs. Integration uses the same time step.
    predicted_rotations: Vec<Option<PredictedRotation>>,
}

impl DiscreteDynamicsWorld {
    /// Restore relative pair order for the live dynamic proxies.
    ///
    /// The call changes pair orientation only. It does not change proxy IDs.
    pub(crate) fn restore_dynamic_proxy_order(&mut self, order: &[usize]) -> bool {
        self.persistent_manifolds().is_empty()
            && self
                .collision_world
                .broadphase_pair_cache
                .restore_dynamic_proxy_order(order)
    }

    /// Put the listed retained broadphase pairs in the given relative order.
    ///
    /// Returns `false` without a change when a pair is missing or named twice.
    pub(crate) fn restore_retained_pair_order(&mut self, order: &[(usize, usize)]) -> bool {
        self.collision_world
            .broadphase_pair_cache
            .restore_retained_pair_order(order)
    }

    pub(crate) fn proxy_pair_order(&self, handle: usize) -> u32 {
        self.collision_world
            .broadphase_pair_cache
            .proxy_pair_order(handle)
    }

    pub fn new(pair_cache: GridBroadphase, gravity: Vec3A) -> Self {
        Self {
            collision_world: CollisionWorld::new(pair_cache),
            solver: SeqImpulseConstraintSolver::default(),
            dynamic_body_idcs: Vec::new(),
            island_manager: SimulationIslandManager::default(),
            gravity,
            ball_only: false,
            ball_drag_pre_applied: false,
            predicted_rotations: Vec::new(),
        }
    }

    pub(crate) fn set_gravity(&mut self, gravity: Vec3A) {
        self.gravity = gravity;
    }

    /// Record whether the caller already damped the ball for this step.
    pub(crate) fn set_ball_drag_pre_applied(&mut self, applied: bool) {
        self.ball_drag_pre_applied = applied;
    }

    /// Build the frozen packed static table for a single-cell broadphase.
    ///
    /// Call this after the static bodies exist and before the first dynamic
    /// body. The table holds shared immutable geometry only.
    pub(crate) fn finalize_static_broadphase(&mut self) {
        self.collision_world
            .broadphase_pair_cache
            .freeze_static_packed();
    }

    pub(crate) fn remove_rigid_body(&mut self, body_idx: usize) {
        assert!(body_idx < self.collision_world.collision_objs.len());

        let proxy = self.collision_world.collision_objs[body_idx].get_broadphase_handle();
        self.collision_world
            .broadphase_pair_cache
            .remove_proxy(proxy);
        for body in &mut self.collision_world.collision_objs {
            body.companion_id = None;
        }

        self.collision_world.collision_objs.remove(body_idx);
        for (index, body) in self
            .collision_world
            .collision_objs
            .iter_mut()
            .enumerate()
            .skip(body_idx)
        {
            body.world_array_idx = index;
        }

        self.collision_world
            .broadphase_pair_cache
            .remap_client_indices(body_idx);
        self.collision_world.dispatcher1.remove_body(body_idx);
        self.predicted_rotations.clear();
        self.dynamic_body_idcs.retain(|&index| index != body_idx);
        for index in &mut self.dynamic_body_idcs {
            if *index > body_idx {
                *index -= 1;
            }
        }

        self.island_manager = SimulationIslandManager::default();
        self.solver = SeqImpulseConstraintSolver::default();
    }

    pub(crate) fn truncate_rigid_bodies(&mut self, len: usize) {
        let bodies = &mut self.collision_world.collision_objs;
        assert!(len <= bodies.len());
        if len == bodies.len() {
            return;
        }

        self.collision_world
            .broadphase_pair_cache
            .remove_proxies(&bodies[len..]);
        bodies.truncate(len);
        for body in bodies {
            body.companion_id = None;
        }
        self.collision_world.dispatcher1.truncate_bodies(len);
        self.predicted_rotations.clear();
        self.dynamic_body_idcs.retain(|&index| index < len);
        self.island_manager = SimulationIslandManager::default();
        self.solver = SeqImpulseConstraintSolver::default();
    }

    pub(crate) fn update_body_properties(
        &mut self,
        body_idx: usize,
        properties: RigidBodyUpdateInfo,
    ) {
        self.collision_world
            .update_body_properties(body_idx, properties, &self.dynamic_body_idcs);
    }

    #[inline]
    pub fn bodies_mut(&mut self) -> &mut [RigidBody] {
        &mut self.collision_world.collision_objs
    }

    #[inline]
    pub fn bodies(&self) -> &[RigidBody] {
        &self.collision_world.collision_objs
    }

    /// Dynamic bodies in world array order.
    pub(crate) fn dynamic_bodies(&self) -> impl Iterator<Item = (usize, &RigidBody)> {
        self.dynamic_body_idcs
            .iter()
            .map(|&idx| (idx, &self.bodies()[idx]))
    }

    /// Retained contact manifolds in dispatcher order.
    #[inline]
    pub(crate) fn persistent_manifolds(&self) -> &[PersistentManifold] {
        &self.collision_world.dispatcher1.persistent_manifolds
    }

    /// Mutable dispatcher for retained contact updates.
    pub(crate) fn collision_dispatcher_mut(&mut self) -> &mut CollisionDispatcher {
        &mut self.collision_world.dispatcher1
    }

    #[inline]
    pub(crate) fn set_ball_only(&mut self, ball_only: bool) {
        self.ball_only = ball_only;
    }

    /// Exchange the transient solver storage with `other`.
    ///
    /// The solver holds temporary buffers between steps. The caller must
    /// exchange it back before the next step. Use this method for
    /// caller-owned scratch storage.
    pub(crate) fn swap_solver(&mut self, other: &mut SeqImpulseConstraintSolver) {
        core::mem::swap(&mut self.solver, other);
    }

    #[inline]
    fn for_each_dynamic_body(&mut self, mut f: impl FnMut(&mut RigidBody)) {
        let bodies = &mut self.collision_world.collision_objs;
        if let [body_idx] = self.dynamic_body_idcs.as_slice() {
            f(&mut bodies[*body_idx]);
        } else {
            for &body_idx in &self.dynamic_body_idcs {
                f(&mut bodies[body_idx]);
            }
        }
    }

    pub fn refresh_aabbs(&mut self) {
        self.collision_world.update_aabbs(&self.dynamic_body_idcs);
    }

    pub(crate) fn restore_dynamic_aabbs(&mut self, bounds: impl Iterator<Item = (usize, Aabb)>) {
        let CollisionWorld {
            collision_objs,
            dispatcher1,
            broadphase_pair_cache,
        } = &mut self.collision_world;
        for (index, aabb) in bounds {
            let body = &collision_objs[index];
            broadphase_pair_cache.set_aabb(body, body.get_broadphase_handle(), aabb, dispatcher1);
        }
        let handles = self
            .dynamic_body_idcs
            .iter()
            .map(|&index| collision_objs[index].get_broadphase_handle());
        broadphase_pair_cache.reconcile_plane_pairs(handles, dispatcher1);
    }

    pub fn ray_test<T: QuadRayResultCallback>(
        &self,
        rays: &QuadRayInfo<'_>,
        result_callback: &mut T,
    ) {
        let skip_wheel_shapes = result_callback.get_base().skip_wheel_shapes;
        let mut ray_cb = QuadRayCallback::new(rays, &self.collision_world, result_callback);
        self.collision_world
            .broadphase_pair_cache
            .ray_test(rays, &mut ray_cb, skip_wheel_shapes);
    }

    #[inline]
    fn add_collision_obj(&mut self, body: RigidBody, group: u8, mask: u8) -> usize {
        self.collision_world.add_collision_obj(body, group, mask)
    }

    pub fn add_rigid_body_default(&mut self, body: RigidBody) -> usize {
        let (group, mask) = if body.is_static_obj() {
            (
                CollisionFilterGroups::Static as u8,
                CollisionFilterGroups::ALL ^ CollisionFilterGroups::Static,
            )
        } else {
            (
                CollisionFilterGroups::Default as u8,
                CollisionFilterGroups::ALL,
            )
        };

        let rb_idx = self.add_collision_obj(body, group, mask);

        let rb = &mut self.collision_world.collision_objs[rb_idx];
        if rb.is_static_obj() {
            rb.set_activation_state(ActivationState::Sleeping);
        } else {
            self.dynamic_body_idcs.push(rb_idx);
        }

        rb_idx
    }

    pub fn add_rigid_body(&mut self, body: RigidBody, group: u8, mask: u8) -> usize {
        let rb_idx = self.add_collision_obj(body, group, mask);

        let rb = &mut self.collision_world.collision_objs[rb_idx];
        if rb.is_static_obj() {
            rb.set_activation_state(ActivationState::Sleeping);
        } else {
            self.dynamic_body_idcs.push(rb_idx);
        }

        rb_idx
    }

    /// Predict car bounds after jump and dodge impulses, but before wheel impulses.
    pub(crate) fn predict_car_motion_before_wheels(&mut self, time_step: f32) {
        self.predict_unconstrained_motion::<true>(time_step);
    }

    fn predict_unconstrained_motion<const CARS: bool>(&mut self, time_step: f32) {
        let gravity = Impulse::Linear(self.gravity * time_step);
        let ball_drag_pre_applied = self.ball_drag_pre_applied;
        let bodies = &mut self.collision_world.collision_objs;
        self.predicted_rotations
            .resize(self.dynamic_body_idcs.len(), None);

        for (&body_idx, cached) in self
            .dynamic_body_idcs
            .iter()
            .zip(&mut self.predicted_rotations)
        {
            let body = &mut bodies[body_idx];
            debug_assert!(!body.is_static_obj());

            if (body.user_idx == UserInfoType::Car) != CARS {
                continue;
            }

            // Cars include gravity in their central force sum.
            if !CARS && body.is_active() {
                body.add_impulse(gravity, false, true);
            }

            if body.activation_state() == ActivationState::Sleeping {
                body.interp_world_trans = *body.get_world_trans();
                *cached = None;
                continue;
            }

            // The caller can damp the ball in the tick pre-phase, before the
            // wheel rays push it. Do not damp it again here.
            if !(ball_drag_pre_applied && body.user_idx == UserInfoType::Ball) {
                body.apply_damping(time_step);
            }

            let rotates = body.integrates_rotation();
            let (trans, quat) =
                body.integrate_motion(body.lin_vel, body.ang_vel, time_step, rotates);
            body.interp_world_trans = trans;
            *cached = if rotates {
                Some(PredictedRotation {
                    ang_vel: body.ang_vel,
                    quat,
                })
            } else {
                None
            };
        }
    }

    #[inline]
    fn solve_constraints(&mut self, time_step: f32) {
        let dispatcher = &mut self.collision_world.dispatcher1;
        self.solver.solve_group(
            &mut self.collision_world.collision_objs,
            &self.dynamic_body_idcs,
            &mut dispatcher.persistent_manifolds,
            &mut dispatcher.active_manifolds,
            time_step,
        );
    }

    fn integrate_and_update_activation(&mut self, time_step: f32) {
        let bodies = &mut self.collision_world.collision_objs;
        for (&body_idx, cached) in self.dynamic_body_idcs.iter().zip(&self.predicted_rotations) {
            let body = &mut bodies[body_idx];
            debug_assert!(!body.is_static_obj());

            if body.is_active() {
                // Translation always uses the solved linear velocity.
                let (trans, rot) =
                    if let Some(cached) = cached.as_ref().filter(|cached| cached.matches(body)) {
                        let mut trans = *body.get_world_trans();
                        trans.matrix3 = body.interp_world_trans.matrix3;
                        integrate_trans_no_rot(&mut trans.translation, body.lin_vel, time_step);
                        (trans, cached.quat)
                    } else {
                        body.predict_integration_trans_and_rot(time_step)
                    };
                body.set_center_of_mass_trans_and_rot(trans, rot);
            }

            body.update_activation_state(time_step);
        }
    }

    pub fn clear_accum_forces(&mut self) {
        self.for_each_dynamic_body(RigidBody::clear_accum_vels);
    }

    #[inline]
    pub fn clear_persistent_manifolds(&mut self) {
        self.collision_world
            .dispatcher1
            .clear_persistent_manifolds();
    }

    /// Count cached contact manifolds for reuse diagnostics.
    #[inline]
    #[must_use]
    pub fn num_persistent_manifolds(&self) -> usize {
        self.collision_world.dispatcher1.persistent_manifolds.len()
    }

    /// Predict non-car bodies, then detect and solve contacts.
    /// The caller must predict the cars before the wheel update.
    pub fn step_simulation<T: ContactAddedCallback>(
        &mut self,
        time_step: f32,
        ball_idx: usize,
        contact_added_callback: &mut T,
    ) {
        self.predict_unconstrained_motion::<false>(time_step);

        let ball_woke = self.collision_world.perform_discrete_collision_detection(
            contact_added_callback,
            &self.dynamic_body_idcs,
            ball_idx,
        );

        if ball_woke {
            // Include the ball's deferred static manifolds in the island sort.
            // Appending them after the sort can change the order of car contacts.
            let world = &mut self.collision_world;
            world.broadphase_pair_cache.dispatch_static_pairs_for_body(
                &world.collision_objs,
                &mut world.dispatcher1,
                ball_idx,
                contact_added_callback,
            );
        }

        let dynamic_pairs = self
            .collision_world
            .broadphase_pair_cache
            .overlapping_dynamic_body_pairs();
        let dispatcher = &mut self.collision_world.dispatcher1;
        self.island_manager.sort_manifolds(
            &mut self.collision_world.collision_objs,
            &self.dynamic_body_idcs,
            dynamic_pairs,
            &dispatcher.persistent_manifolds,
            &mut dispatcher.active_manifolds,
            dispatcher.supplied_manifold_order,
        );

        // The fast solver processes one synthetic velocity row. A puck can
        // have multiple normal rows that must support it at the same time.
        let single_ball = self.ball_only && self.dynamic_body_idcs.len() == 1;
        self.solver.skip_separated_special_rows = single_ball && {
            let body = &self.collision_world.collision_objs[self.dynamic_body_idcs[0]];
            body.user_idx == UserInfoType::Ball
                && matches!(body.get_collision_shape(), CollisionShapes::Sphere(_))
        };
        self.solve_constraints(time_step);
        self.integrate_and_update_activation(time_step);
    }
}
