//! Order the car phases before and after the physics solve.

use std::mem::take;

use fastrand::Rng;
use glam::{Quat, Vec3A};

use super::{air_control::BodyAxes, base::Car, inertia::apply_world_torques};
use crate::{
    GameMode, MutatorConfig, UserInfoType,
    bullet::dynamics::{
        discrete_dynamics_world::DiscreteDynamicsWorld,
        rigid_body::{ActivationState, CollisionFlags, Impulse, RigidBody},
    },
    consts::{BT_TO_UU, TICK_TIME, UU_TO_BT, car as car_consts},
    sim::{
        quantize::{
            limit_and_quantize_car, limit_length, position_uu, quantize, reproject_car_velocities,
            tick_start_quat, velocity_uu,
        },
        ue3::{quat_axes, quat_rotate},
    },
};

pub(crate) struct CarTickConfig<'a> {
    pub(super) mutators: &'a MutatorConfig,
    pub(super) inv_mass: f32,
    pub(super) boost_cost: f32,
    pub(super) boost_recharge: f32,
    gravity_force: Vec3A,
}

impl<'a> CarTickConfig<'a> {
    pub(crate) fn new(mutators: &'a MutatorConfig) -> Self {
        Self {
            mutators,
            inv_mass: 1.0 / mutators.car_mass,
            boost_cost: (mutators.boost_used_per_second / 100.0) * TICK_TIME,
            boost_recharge: (mutators.recharge_boost_per_second / 100.0) * TICK_TIME,
            gravity_force: (mutators.gravity * UU_TO_BT) * mutators.car_mass,
        }
    }
}

/// Orientation values stay fixed from activation until the wheel update.
/// Keep the two quaternion conversions separate. They round differently.
pub(super) struct TickRotation {
    quat: Quat,
    forward: Vec3A,
    axes: Option<BodyAxes>,
}

impl TickRotation {
    fn new(quat: Quat) -> Self {
        Self {
            quat,
            forward: quat_rotate(quat, Vec3A::X),
            axes: None,
        }
    }

    pub(super) fn axes(&mut self) -> BodyAxes {
        *self.axes.get_or_insert_with(|| {
            let (forward, right, up) = quat_axes(self.quat);
            BodyAxes { forward, right, up }
        })
    }
}

pub(super) struct FlipPhase {
    is_flipping_at_start: bool,
    pub(super) prev_is_flipping: bool,
    pub(super) prev_flip_time: f32,
    ended: bool,
}

/// Pre-physics outputs carried to the vehicle phase.
///
/// The vehicle phase recomputes its own inputs from the current body. These
/// values are the jump and flip results that the vehicle phase cannot rebuild.
pub(crate) struct CarPreTick {
    flip: FlipPhase,
    jump_force: Vec3A,
    forward_speed_uu: f32,
    lin_vel_before_jump: Vec3A,
}

impl Car {
    /// Prepare an active car before any wheel can apply an impulse to it.
    /// Keep a demolished car's exported state frozen.
    pub(crate) fn prepare_tick_start(
        &mut self,
        world: &mut DiscreteDynamicsWorld,
        cached_position: impl FnOnce(Vec3A) -> Option<Vec3A>,
    ) {
        if self.state.is_demoed {
            return;
        }

        let rb = &mut world.bodies_mut()[self.rigid_body_idx];
        self.state.cache.tick_start_pos = self.state.phys.pos;
        self.state.cache.tick_start_basis = rb.get_world_trans().matrix3;

        let body_pos = rb.get_world_pos() * BT_TO_UU;
        let snapped_pos = cached_position(body_pos).unwrap_or_else(|| position_uu(body_pos));
        self.state.cache.tick_start_vel = limit_and_quantize_car(rb, snapped_pos);
        rb.cache_wheel_ray_bounds();

        // Keep the quantized motion for force calculations before correcting
        // speed overshoot in the physics body.
        self.copy_tick_start_motion(rb);
    }

    fn prepare_respawned_tick_start(&mut self, rb: &mut RigidBody) {
        // The arena prepared the active cars before this body respawned.
        self.state.cache.tick_start_pos = rb.get_world_trans().translation * BT_TO_UU;
        self.state.cache.tick_start_basis = rb.get_world_trans().matrix3;
        self.state.cache.tick_start_vel = quantize(rb);
        rb.cache_wheel_ray_bounds();
        self.copy_tick_start_motion(rb);
    }

    fn copy_tick_start_motion(&mut self, rb: &RigidBody) {
        self.state.phys.rot_mat = rb.get_world_trans().matrix3;
        self.state.phys.vel = rb.lin_vel * BT_TO_UU;
        self.state.phys.ang_vel = rb.ang_vel;
    }

    /// True when the ongoing-flip vertical damping applies this tick.
    fn flip_zdamp_active(&self) -> bool {
        !self.state.is_demoed
            && !self.state.cache.is_on_ground
            && self.state.is_flipping
            && (car_consts::flip::Z_DAMP_START..=car_consts::flip::TORQUE_TIME)
                .contains(&self.state.flip_time)
    }

    /// Apply ongoing-flip vertical damping before wheel updates.
    /// Keep flip timers unchanged until the per-car update.
    pub(crate) fn apply_flip_zdamp_prepass(
        &mut self,
        collision_world: &mut DiscreteDynamicsWorld,
        car_mass: f32,
    ) {
        if !self.flip_zdamp_active() {
            return;
        }

        let rb = &mut collision_world.bodies_mut()[self.rigid_body_idx];
        if rb.lin_vel.z < 0.0 || self.state.flip_time < car_consts::flip::Z_DAMP_END {
            let vel_uu = self.quantized_drive_velocity(rb.lin_vel);
            let dv_uu = (-vel_uu.z) * car_consts::flip::Z_DAMP_120;
            if dv_uu.abs() >= car_consts::flip::Z_DAMP_MIN_SPEED {
                let inv_mass = 1.0 / car_mass;
                let impulse = (dv_uu * UU_TO_BT) * (1.0 / inv_mass);
                rb.lin_vel.z += impulse * inv_mass;
            }
        }

        // Native clamps after the z-damp. The tick-start quantization can put
        // the speed just above the cap. Keep that value for the damp, as the
        // reference does, then clamp the body.
        reproject_car_velocities(rb);
    }

    /// Reuse the first velocity snap while the body still has that velocity.
    /// At car speeds, the grid offset survives the unit round trip. A speed
    /// cap, flip, or another car's wheel can change the live body velocity.
    #[inline]
    fn quantized_drive_velocity(&self, vel_bt: Vec3A) -> Vec3A {
        let snapped = self.state.cache.tick_start_vel;
        if vel_bt == snapped * UU_TO_BT {
            snapped
        } else {
            velocity_uu(vel_bt * BT_TO_UU)
        }
    }

    pub(crate) fn pre_tick_begin(
        &mut self,
        collision_world: &mut DiscreteDynamicsWorld,
        rng: &mut Rng,
        game_mode: GameMode,
        config: &CarTickConfig<'_>,
    ) -> Option<CarPreTick> {
        debug_assert!(
            self.bullet_vehicle.get_num_wheels() == 4 || self.bullet_vehicle.get_num_wheels() == 3
        );

        let reproject =
            !self.state.is_demoed && !self.state.is_auto_flipping && !self.flip_zdamp_active();
        let rb = &mut collision_world.bodies_mut()[self.rigid_body_idx];

        if !self.activate_for_tick(rb, rng, game_mode, config.mutators) {
            return None;
        }

        // A landing edge releases the jump block at once. Use the previous
        // tick's contacts and the previous tick-start ground state.
        let jump_grounded = self.state.cache.is_on_ground;
        if jump_grounded && !self.state.cache.jump_cached_ground {
            self.state.cache.jump_blocked = false;
        }
        self.state.cache.jump_cached_ground = jump_grounded;

        // On the ground, release an inactive jump block after its timer.
        if self.state.cache.jump_blocked
            && jump_grounded
            && !self.state.is_jumping
            && self.state.cache.jump_inactive >= car_consts::jump::JUMP_BLOCK_TIME
        {
            self.state.cache.jump_blocked = false;
        }

        let jump_pressed = self.state.controls.jump && !self.state.cache.prev_controls.jump;
        // Auto-flip can take the press instead of a jump or dodge.
        let (auto_flip_starts, auto_flip_takes_press) =
            self.resolve_auto_flip_press(rb, jump_pressed, self.state.is_flipping);
        let jump_press = jump_pressed && !auto_flip_takes_press;

        // An airborne jump or dodge caps the velocity after its impulse. Use
        // the snapped velocity for that impulse, not the result of a second cap.
        let defer_reproject = reproject && jump_press && !jump_grounded;
        if reproject && !defer_reproject {
            reproject_car_velocities(rb);
        }

        let mut rotation = TickRotation::new(rb.get_world_rot());
        let mut lin_vel_before_jump = rb.lin_vel;
        let mut forward_speed_uu = rotation
            .forward
            .dot(self.quantized_drive_velocity(lin_vel_before_jump));
        let (flip, jump_force) = self.update_jump_and_flip(
            rb,
            config,
            &mut rotation,
            jump_press,
            auto_flip_starts,
            forward_speed_uu,
        );
        if defer_reproject && rb.lin_vel == lin_vel_before_jump {
            // No impulse capped the body. Keep the capped sample for the wheel update.
            reproject_car_velocities(rb);
            lin_vel_before_jump = rb.lin_vel;
            forward_speed_uu = rotation
                .forward
                .dot(self.quantized_drive_velocity(lin_vel_before_jump));
        }

        // Track how long the jump has been inactive. A double jump or flip
        // sets the jump block when it starts, in the flip update.
        if self.state.is_jumping {
            self.state.cache.jump_inactive = 0.0;
        } else {
            self.state.cache.jump_inactive += TICK_TIME;
        }

        Some(CarPreTick {
            flip,
            jump_force,
            forward_speed_uu,
            lin_vel_before_jump,
        })
    }

    /// Finish the car after every car has applied its pre-physics.
    pub(crate) fn pre_tick_finish(
        &mut self,
        collision_world: &mut DiscreteDynamicsWorld,
        config: &CarTickConfig<'_>,
        pre: CarPreTick,
    ) {
        let CarPreTick {
            flip,
            jump_force,
            forward_speed_uu,
            lin_vel_before_jump,
        } = pre;
        let rb = &mut collision_world.bodies_mut()[self.rigid_body_idx];
        // Rebuild the vehicle-phase inputs now. An earlier car's wheel can
        // change this car's velocity after the pre-physics phase.
        let (quant_throttle, quant_steer) = self.quantized_axes();
        // On ground, held boost with boost left forces the throttle to 1.
        // The forced value feeds wheel drive, wheel friction, sticky
        // force, and auto-roll. It matches catsim set_vehicle_input.
        // The cache still holds last tick contacts at this point. Air
        // forces run only when not on ground, so they keep quant_throttle.
        let wheel_throttle =
            if self.state.cache.is_on_ground && self.state.controls.boost && self.state.boost > 0.0
            {
                1.0
            } else {
                quant_throttle
            };
        let mut rotation = TickRotation::new(rb.get_world_rot());
        // The wheel step quantizes a quaternion from the snapped basis.
        // This can round differently from the cached quaternion.
        let wheel_quat = tick_start_quat(rb.get_world_trans().matrix3);
        let wheel_vel_uu = if rb.lin_vel == lin_vel_before_jump {
            self.quantized_drive_velocity(lin_vel_before_jump)
        } else {
            // Cap the speed sample after a jump or wheel impulse. Keep the
            // live body velocity for suspension and friction.
            let limited_uu = limit_length(rb.lin_vel * BT_TO_UU, car_consts::MAX_SPEED);
            velocity_uu(limited_uu)
        };
        let wheel_forward_speed_uu = quat_rotate(wheel_quat, Vec3A::X).dot(wheel_vel_uu);
        self.update_wheel_controls(wheel_forward_speed_uu, wheel_throttle, quant_steer);

        let refresh_sticky = take(&mut self.refresh_sticky_on_step);
        // On a continuous tick, sticky force and auto-roll use the same
        // previous wheel contacts. Reuse their direction.
        let prior_up = if let Some((sum, count)) = self.seeded_world_wheels.take() {
            self.state.cache.world_wheels_prev = count;
            self.sticky_gate_prev = count != 0;
            (count != 0).then(|| sum.try_normalize().unwrap_or_else(|| rb.get_up_vector()))
        } else if refresh_sticky {
            None
        } else if self.sticky_gate_prev {
            Some(self.bullet_vehicle.get_upwards_dir_from_wheel_contacts(rb))
        } else {
            let hits = &self.state.cache.wheels_with_contact;
            let has_world = self.state.cache.is_on_ground
                && hits
                    .iter()
                    .flatten()
                    .any(|hit| hit.user_info == UserInfoType::None);
            has_world.then(|| {
                let sum = hits
                    .iter()
                    .flatten()
                    .map(|hit| hit.hit_normal)
                    .sum::<Vec3A>();
                sum.try_normalize().unwrap_or_else(|| rb.get_up_vector())
            })
        };
        let prior_sticky = prior_up.map(|dir| {
            let force =
                self.sticky_force(dir, wheel_forward_speed_uu, wheel_throttle, config.mutators);
            (dir, force)
        });
        let mut linear_force = self.apply_pre_tick_forces(
            rb,
            config,
            &mut rotation,
            wheel_throttle,
            flip,
            prior_sticky,
        );

        // Use the same forced throttle for wheel friction and drive.
        self.bullet_vehicle.update(
            collision_world,
            TICK_TIME,
            self.state.handbrake_val,
            wheel_throttle,
            self.info.config.three_wheels(),
        );

        let rb = &mut collision_world.bodies_mut()[self.rigid_body_idx];
        if refresh_sticky && self.bullet_vehicle.num_world_contacts() != 0 {
            // Imported contact flags can be placeholders. Use the wheel rays
            // from this tick instead of applying a force from stale normals.
            let upwards_dir = self.bullet_vehicle.get_upwards_dir_from_wheel_contacts(rb);
            let sticky_force = self.sticky_force(
                upwards_dir,
                forward_speed_uu,
                wheel_throttle,
                config.mutators,
            );
            linear_force = sticky_force + linear_force;
        }

        // Add the sustained jump force to the other pre-tick forces first, so
        // the total uses one rounding step like the other force sources.
        let total_force = (linear_force + jump_force) + config.gravity_force;
        if total_force != Vec3A::ZERO {
            rb.add_impulse(
                Impulse::Linear((total_force * rb.inv_mass) * TICK_TIME),
                false,
                true,
            );
        }

        if self.state.is_auto_flipping {
            rb.set_ang_vel(limit_length(rb.ang_vel, car_consts::MAX_ANG_SPEED));
        }

        self.update_contact_state(collision_world);

        // Re-arm a jump that ended on flat ground once its hold window
        // passed. A steep wheel contact keeps the settled window instead.
        // Use this tick's contacts because a liftoff this tick must block it.
        if self.state.has_jumped
            && !self.state.is_jumping
            && self.state.cache.is_on_ground
            && self.state.cache.jump_elapsed >= car_consts::jump::GROUND_REARM_TIME
        {
            let flat_ground = self
                .state
                .cache
                .wheels_with_contact
                .iter()
                .flatten()
                .any(|hit| hit.hit_normal.z > car_consts::jump::FLAT_GROUND_NORMAL_Z);

            if flat_ground {
                self.state.has_jumped = false;
            }
        }

        // Track elapsed jump time while the jump still counts. The timer does
        // not reset when the hold ends, so the ground re-arm uses it.
        if self.state.is_jumping || self.state.has_jumped {
            self.state.cache.jump_elapsed += TICK_TIME;
        } else {
            self.state.cache.jump_elapsed = 0.0;
        }
    }

    fn activate_for_tick(
        &mut self,
        rb: &mut RigidBody,
        rng: &mut Rng,
        game_mode: GameMode,
        mutator_config: &MutatorConfig,
    ) -> bool {
        if self.state.is_demoed {
            self.state.demo_respawn_timer = (self.state.demo_respawn_timer - TICK_TIME).max(0.0);

            if self.state.demo_respawn_timer == 0.0 {
                // The new body gets this tick's input and a clear input history.
                let controls = self.state.controls;
                self.respawn(rb, rng, game_mode, mutator_config.car_spawn_boost_amount);
                self.state.controls = controls;

                self.prepare_respawned_tick_start(rb);
            } else {
                rb.set_activation_state(ActivationState::DisableSimulation);
                rb.collision_flags |= CollisionFlags::NoContactResponse as u8;

                return false;
            }
        }

        rb.force_activate();
        rb.collision_flags &= !(CollisionFlags::NoContactResponse as u8);

        true
    }

    fn update_jump_and_flip(
        &mut self,
        rb: &mut RigidBody,
        config: &CarTickConfig<'_>,
        rotation: &mut TickRotation,
        jump_press: bool,
        auto_flip_starts: bool,
        forward_speed_uu: f32,
    ) -> (FlipPhase, Vec3A) {
        // The auto-flip and auto-roll gates need the state before landing
        // can clear the flip.
        let tick_start_is_flipping = self.state.is_flipping;

        if self.state.cache.is_on_ground {
            if self.state.is_flipping {
                self.state.flip_time = 0.0;
            }

            self.state.is_flipping = false;
        }

        let was_is_jumping = self.state.is_jumping;
        let jump_force = self.update_jump(rb, config, rotation, jump_press);
        self.update_auto_flip(rb, config, rotation, auto_flip_starts);

        let prev_is_flipping = self.state.is_flipping;
        let prev_flip_time = self.state.flip_time;

        let flip_ended = self.update_double_jump_or_flip(
            rb,
            config,
            rotation,
            jump_press,
            forward_speed_uu,
            was_is_jumping,
        );

        (
            FlipPhase {
                is_flipping_at_start: tick_start_is_flipping,
                prev_is_flipping,
                prev_flip_time,
                ended: flip_ended,
            },
            jump_force,
        )
    }

    fn apply_pre_tick_forces(
        &mut self,
        rb: &mut RigidBody,
        config: &CarTickConfig<'_>,
        rotation: &mut TickRotation,
        quant_throttle: f32,
        flip: FlipPhase,
        prior_sticky: Option<(Vec3A, Vec3A)>,
    ) -> Vec3A {
        // Skip auto-roll for the full tick in which a flip starts or ends.
        // Count only the wheels that touched the world last tick.
        let world_wheels = usize::from(self.state.cache.world_wheels_prev);
        let (mut linear_force, auto_roll_torque) = if quant_throttle != 0.0
            && !self.config.three_wheels()
            && !self.state.is_flipping
            && !flip.is_flipping_at_start
            && !flip.ended
            && world_wheels < 4
            && (world_wheels > 0 || self.state.cache.world_contact_normal.is_some())
        {
            self.auto_roll_force_and_torque(
                rb,
                world_wheels,
                prior_sticky.map(|(dir, _)| dir),
                config.mutators.car_mass,
            )
        } else {
            (Vec3A::ZERO, Vec3A::ZERO)
        };

        // Auto-roll comes first in the force and torque sums.
        if let Some((_, force)) = prior_sticky {
            linear_force += force;
        }
        if !self.state.cache.is_on_ground {
            let (air_force, [lead, control, damping, flip]) =
                self.air_force_and_torques(rb, config.mutators, rotation, quant_throttle, &flip);
            if air_force != Vec3A::ZERO {
                linear_force += air_force;
            }
            apply_world_torques(rb, &[auto_roll_torque, lead, control, damping, flip]);
        } else {
            apply_world_torques(rb, &[auto_roll_torque]);
        }

        self.state.cache.world_contact_normal = None;

        self.update_boost(rotation.forward, config, &mut linear_force);

        linear_force
    }

    fn post_tick_update(&mut self, body: &RigidBody, speed_squared: f32) {
        const START_SPEED_SQ: f32 =
            car_consts::supersonic::START_SPEED * car_consts::supersonic::START_SPEED;
        const MAINTAIN_MIN_SPEED_SQ: f32 =
            car_consts::supersonic::MAINTAIN_MIN_SPEED * car_consts::supersonic::MAINTAIN_MIN_SPEED;

        self.state.phys.rot_mat = body.get_world_trans().matrix3;
        if self.state.is_supersonic {
            if speed_squared >= START_SPEED_SQ {
                // Back above start speed: reset the maintain timer.
                self.state.supersonic_grace_timer = 0.0;
            } else if speed_squared < MAINTAIN_MIN_SPEED_SQ {
                // Dropped below the minimum maintain speed: lose supersonic immediately.
                self.state.is_supersonic = false;
                self.state.supersonic_grace_timer = 0.0;
            } else {
                // Between maintain min and start speed: keep supersonic for the grace period.
                self.state.supersonic_grace_timer += TICK_TIME;
                if self.state.supersonic_grace_timer >= car_consts::supersonic::MAINTAIN_MAX_TIME {
                    self.state.is_supersonic = false;
                    self.state.supersonic_grace_timer = 0.0;
                }
            }
        } else if speed_squared >= START_SPEED_SQ {
            self.state.is_supersonic = true;
            self.state.supersonic_grace_timer = 0.0;
        } else {
            self.state.supersonic_grace_timer = 0.0;
        }

        // Re-arm the jump when the car lands after an airborne tick.
        if self.state.has_jumped
            && !self.state.is_jumping
            && self.state.cache.is_on_ground
            && self.state.air_time > 0.0
        {
            let mut num_contacts = 0;
            let all_contacts_extending = self
                .bullet_vehicle
                .wheels
                .iter()
                .filter_map(|wheel| wheel.raycast_info.as_ref())
                .all(|info| {
                    num_contacts += 1;
                    info.suspension_relative_vel > 1.0
                });
            let leaving_ground = num_contacts != 0 && all_contacts_extending;
            if !leaving_ground {
                self.state.has_jumped = false;
            }
        } else if self.state.has_jumped
            && !self.state.is_jumping
            && self.state.cache.is_on_ground
            && self.state.jump_ticks > car_consts::jump::SETTLED_REARM_TICKS
        {
            self.state.has_jumped = false;
        }

        self.state.bump_cooldown_timer = (self.state.bump_cooldown_timer - TICK_TIME).max(0.0);
        self.state.cache.prev_controls = self.state.controls;
    }

    pub(crate) fn finish_physics_tick(&mut self, rb: &mut RigidBody) {
        debug_assert_eq!(rb.world_array_idx, self.rigid_body_idx);

        // A car demolished during this tick still finishes the tick, and its
        // body is active here. Write the solved position and motion. A car
        // that was already demolished had its body disabled at tick start.
        // Keep its exported state at the demo tick result.
        if self.state.is_demoed && !rb.is_active() {
            return;
        }

        if self.vel_impulse_cache != Vec3A::ZERO {
            rb.lin_vel += self.vel_impulse_cache;
            self.vel_impulse_cache = Vec3A::ZERO;
        }

        // Use the same velocity for the supersonic flag and the car state.
        let vel_uu = rb.lin_vel * BT_TO_UU;
        if !self.state.is_demoed {
            self.post_tick_update(rb, vel_uu.length_squared());
        }

        self.state.phys.pos = rb.get_world_trans().translation * BT_TO_UU;
        self.state.phys.vel = vel_uu;
        self.state.phys.ang_vel = rb.ang_vel;
    }
}
