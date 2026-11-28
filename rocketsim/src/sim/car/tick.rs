//! Order the car phases before and after the physics solve.

use fastrand::Rng;
use glam::Vec3A;

use super::{base::Car, car_controls::quantize_axis_input};
use crate::{
    GameMode, MutatorConfig,
    bullet::dynamics::{
        discrete_dynamics_world::DiscreteDynamicsWorld,
        rigid_body::{ActivationState, CollisionFlags, RigidBody},
    },
    consts::{BT_TO_UU, TICK_TIME, car as car_consts},
};

impl Car {
    /// Apply ongoing-flip vertical damping before wheel updates.
    /// Keep flip timers unchanged until the per-car update.
    pub(crate) fn apply_flip_zdamp_prepass(&mut self, collision_world: &mut DiscreteDynamicsWorld) {
        if self.state.is_demoed || self.state.cache.is_on_ground || !self.state.is_flipping {
            return;
        }

        if !(car_consts::flip::Z_DAMP_START..=car_consts::flip::TORQUE_TIME)
            .contains(&self.state.flip_time)
        {
            return;
        }

        let rb = &mut collision_world.bodies_mut()[self.rigid_body_idx];
        if rb.lin_vel.z < 0.0 || self.state.flip_time < car_consts::flip::Z_DAMP_END {
            rb.lin_vel.z *= 1.0 - car_consts::flip::Z_DAMP_120;
        }
    }

    pub(crate) fn pre_tick_update(
        &mut self,
        collision_world: &mut DiscreteDynamicsWorld,
        rng: &mut Rng,
        game_mode: GameMode,
        mutator_config: &MutatorConfig,
    ) {
        debug_assert!(
            self.bullet_vehicle.get_num_wheels() == 4 || self.bullet_vehicle.get_num_wheels() == 3
        );

        // One body lookup per tick: wheel impulses only change velocities,
        // never the body slot, so `rb` stays valid for the whole pre-tick.
        let rb = &mut collision_world.bodies_mut()[self.rigid_body_idx];

        if self.state.is_demoed {
            self.state.demo_respawn_timer = (self.state.demo_respawn_timer - TICK_TIME).max(0.0);

            if self.state.demo_respawn_timer == 0.0 {
                // The new body gets this tick's input and a clear input history.
                let controls = self.state.controls;
                self.respawn(rb, rng, game_mode, mutator_config.car_spawn_boost_amount);
                self.state.controls = controls;
            } else {
                rb.set_activation_state(ActivationState::DisableSimulation);
                rb.collision_flags |= CollisionFlags::NoContactResponse as u8;
                return;
            }
        }

        rb.force_activate();
        rb.collision_flags &= !(CollisionFlags::NoContactResponse as u8);

        self.state.controls = self.state.controls.clamp();

        // Controls do not change until the next tick. The drive, sticky,
        // auto-roll, and wheel-friction consumers use the same quantized
        // throttle, so quantize it once.
        let quant_throttle = quantize_axis_input(self.state.controls.throttle);

        let forward_speed_uu = rb.get_forward_speed() * BT_TO_UU;
        let jump_pressed = self.state.controls.jump && !self.state.cache.prev_controls.jump;
        let num_wheels_in_contact = self.state.num_wheels_in_contact();

        // The wheel contacts only change in `bullet_vehicle.update` below, so
        // the sticky force and auto-roll share one upwards direction.
        let mut cached_upwards_dir = None;
        self.update_wheels(
            rb,
            forward_speed_uu,
            quant_throttle,
            mutator_config,
            &mut cached_upwards_dir,
        );

        // Capture the tick-start flip phase before landing clears it. The
        // auto-flip press gate uses the phase the tick started with.
        let tick_start_is_flipping = self.state.is_flipping;
        if self.state.cache.is_on_ground {
            if self.state.is_flipping {
                self.state.flip_time = 0.0;
            }

            self.state.is_flipping = false;
        }

        // A press that starts or continues auto-flip recovery belongs to it.
        // The press must not also start a jump or a double jump.
        let (auto_flip_starts, auto_flip_takes_press) =
            self.resolve_auto_flip_press(rb, jump_pressed, tick_start_is_flipping);
        let jump_press = jump_pressed && !auto_flip_takes_press;

        let was_is_jumping = self.state.is_jumping;
        self.update_jump(rb, mutator_config, jump_press);
        self.update_auto_flip(rb, mutator_config, auto_flip_starts);

        let prev_is_flipping = self.state.is_flipping;
        let prev_flip_time = self.state.flip_time;
        let flip_ended = self.update_double_jump_or_flip(
            rb,
            mutator_config,
            jump_press,
            forward_speed_uu,
            was_is_jumping,
        );

        if !self.state.cache.is_on_ground {
            self.update_air_torque(
                rb,
                mutator_config,
                num_wheels_in_contact,
                quant_throttle,
                prev_is_flipping,
                prev_flip_time,
            );
        }

        // Skip auto-roll on the tick a flip ends.
        // The car still counts as flipping for auto-roll on its last flip tick.
        // Auto-roll counts last tick's world-contact wheels only.
        let world_wheels = usize::from(self.state.cache.world_wheels_prev);
        if quant_throttle != 0.0
            && !self.state.is_flipping
            && !flip_ended
            && world_wheels < 4
            && (world_wheels > 0 || self.state.cache.world_contact_normal.is_some())
        {
            self.update_auto_roll(rb, world_wheels, &mut cached_upwards_dir);
        }

        self.state.cache.world_contact_normal = None;

        self.update_boost(rb, mutator_config);

        // The target uses the quantized throttle for wheel friction too.
        // Boost remains its own force (and air boost-to-throttle stays).
        self.bullet_vehicle.update(
            collision_world,
            TICK_TIME,
            self.state.handbrake_val,
            quant_throttle,
            self.info.config.three_wheels(),
        );

        self.update_contact_state(collision_world);
    }

    pub(crate) fn post_tick_update(&mut self, collision_world: &mut DiscreteDynamicsWorld) {
        const START_SPEED_SQ: f32 =
            car_consts::supersonic::START_SPEED * car_consts::supersonic::START_SPEED;
        const MAINTAIN_MIN_SPEED_SQ: f32 =
            car_consts::supersonic::MAINTAIN_MIN_SPEED * car_consts::supersonic::MAINTAIN_MIN_SPEED;

        let rb = &collision_world.bodies()[self.rigid_body_idx];
        if self.state.is_demoed {
            return;
        }

        self.state.phys.rot_mat = rb.get_world_trans().matrix3;

        let speed_squared = (rb.lin_vel * BT_TO_UU).length_squared();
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

        if self.state.is_demoed {
            return;
        }

        if self.vel_impulse_cache != Vec3A::ZERO {
            rb.lin_vel += self.vel_impulse_cache;
            self.vel_impulse_cache = Vec3A::ZERO;
        }

        self.state.phys.pos = rb.get_world_trans().translation * BT_TO_UU;
        self.state.phys.vel = rb.lin_vel * BT_TO_UU;
        self.state.phys.ang_vel = rb.ang_vel;
    }
}
