use std::{
    f32::consts::PI,
    ops::{Deref, DerefMut},
};

use fastrand::Rng;
use glam::{Affine3A, EulerRot, Mat3A, Vec3A};

use super::car_controls::{quantize_axis_input, quantize_axis_inputs};
use crate::{
    CarBodyConfig, CarControls, CarCore, CarState, GameMode, MutatorConfig, PhysState, Team,
    bullet::{
        collision::{
            broadphase::CollisionFilterGroups,
            shapes::{
                box_shape::BoxShape, collision_shape::CollisionShapes,
                compound_shape::CompoundShape,
            },
        },
        dynamics::{
            discrete_dynamics_world::DiscreteDynamicsWorld,
            rigid_body::{
                ActivationState, CollisionFlags, Impulse, RigidBody, RigidBodyConstructionInfo,
            },
            vehicle::{NUM_WHEELS, VehicleRL, WheelInfo},
        },
    },
    consts::{
        BT_TO_UU, TICK_TIME, UU_TO_BT, bullet_vehicle as vehicle_consts, car as car_consts,
        uu_to_bt_round_trip_vec,
    },
    shared::{round_ties_even, round_ties_even_vec3a},
    sim::{RaycastHitInfo, UserInfoType, car::car_info::CarInfo, ue3},
};

/// A car in the arena (physics body + cached state).
///
/// Get one via `Arena::cars()[idx]`. The index can change after
/// [`crate::Arena::remove_car`].
/// `Car` derefs to [`CarInfo`] (`car.idx/team/config`), while simulation
/// state lives in `Car::get_state()` ([`CarState`]). Prefer the
/// `Arena::get_car_*/set_car_*` accessors — they handle body sync for you.
#[derive(Clone, Copy)]
pub struct Car {
    pub(crate) info: CarInfo,
    pub(crate) bullet_vehicle: VehicleRL,
    pub(crate) rigid_body_idx: usize,
    pub(crate) vel_impulse_cache: Vec3A,
    pub(crate) state: CarState,
    pub(crate) sticky_gate_prev: bool,
}

impl Deref for Car {
    type Target = CarInfo;
    fn deref(&self) -> &Self::Target {
        &self.info
    }
}

impl DerefMut for Car {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.info
    }
}

impl Car {
    pub(crate) fn new(
        idx: usize,
        team: Team,
        bullet_world: &mut DiscreteDynamicsWorld,
        mutator_config: &MutatorConfig,
        config: CarBodyConfig,
    ) -> Self {
        let child_hitbox_shape = BoxShape::new(config.hitbox_size() * UU_TO_BT * 0.5);
        let local_inertia = child_hitbox_shape.calculate_local_intertia(mutator_config.car_mass);
        let min_hit_dist_sq = config.wheel_ray_min_hit_dist_sq();

        let hitbox_offset = Affine3A {
            matrix3: Mat3A::IDENTITY,
            translation: config.hitbox_pos_offset() * UU_TO_BT,
        };
        let compound_shape = CompoundShape::new(child_hitbox_shape, hitbox_offset);

        let collision_shape = CollisionShapes::Compound(compound_shape);
        let mut rb_info = RigidBodyConstructionInfo::new(mutator_config.car_mass, collision_shape);
        rb_info.friction = car_consts::BASE_COEFS.friction;
        rb_info.restitution = car_consts::BASE_COEFS.restitution;
        rb_info.start_world_trans = Affine3A::IDENTITY;
        rb_info.local_inertia = local_inertia;

        let mut body = RigidBody::new(rb_info);
        body.user_idx = UserInfoType::Car;
        body.collision_flags |= CollisionFlags::CustomMaterialCallback;

        let rigid_body_idx = bullet_world.add_rigid_body(
            body,
            CollisionFilterGroups::Default | CollisionFilterGroups::DropshotFloor,
            CollisionFilterGroups::ALL,
        );

        let strengths = Self::suspension_strengths(
            bullet_world.bodies()[rigid_body_idx].inv_mass,
            config.front_wheels().connection_point_offset.x * UU_TO_BT,
            config.back_wheels().connection_point_offset.x * UU_TO_BT,
        );

        let mut wheels = [WheelInfo::DEFAULT; NUM_WHEELS];
        for (i, wheel) in wheels.iter_mut().enumerate() {
            let front = i < 2;
            let left = i % 2 == 0;

            let wheel_config = if front {
                config.front_wheels()
            } else {
                config.back_wheels()
            };

            let mut wheel_ray_start_offset = wheel_config.connection_point_offset;
            if left {
                wheel_ray_start_offset.y *= -1.0;
            }

            let suspension_rest_length =
                wheel_config.suspension_rest_length - vehicle_consts::MAX_SUSPENSION_TRAVEL;

            wheel.set_params(
                wheel_ray_start_offset * UU_TO_BT,
                suspension_rest_length * UU_TO_BT,
                wheel_config.wheel_radius * UU_TO_BT,
                strengths[i],
            );
        }

        Self {
            info: CarInfo { idx, team, config },
            rigid_body_idx,
            bullet_vehicle: VehicleRL::new(rigid_body_idx, wheels, min_hit_dist_sq),
            vel_impulse_cache: Vec3A::ZERO,
            sticky_gate_prev: false,
            state: {
                let mut state = CarState::from(CarCore::grounded(
                    CarCore::DEFAULT.phys,
                    mutator_config.car_spawn_boost_amount,
                ));
                state.cache.is_on_ground = true;
                state
            },
        }
    }

    /// - `respawn_delay` by default is `rocketsim::consts::DEMO_RESPAWN_TIME`
    ///
    /// The timer includes the demolition tick. The car is simulated again on
    /// the tick the timer reaches zero.
    pub(crate) const fn demolish(&mut self, respawn_delay: f32) {
        self.state.is_demoed = true;
        self.state.demo_respawn_timer = respawn_delay + TICK_TIME;
    }

    /// - `boost_amount` by default is `rocketsim::consts::BOOST_RESPAWN_AMOUNT`
    ///
    /// Respawn the car, called after we have been demolished and waited for the respawn timer.
    ///
    /// A demolished car uses its `respawn_height_uu` override when one is set.
    /// The first placement of a new car keeps the mode spawn height.
    pub(crate) fn respawn(
        &mut self,
        rb: &mut RigidBody,
        rng: &mut Rng,
        game_mode: GameMode,
        boost_amount: f32,
    ) {
        let respawn_locations = car_consts::spawn::get_respawn_locations(game_mode);
        let spawn_pos_idx = rng.usize(0..respawn_locations.len());
        let spawn_pos = respawn_locations[spawn_pos_idx];

        // The demo respawn height override applies only to a demolished car.
        // The first placement of a new car keeps the mode spawn height.
        let respawn_z = if self.state.is_demoed {
            self.info
                .config
                .respawn_height_uu()
                .unwrap_or(car_consts::spawn::RESPAWN_Z)
        } else {
            car_consts::spawn::RESPAWN_Z
        };

        let phys = PhysState {
            pos: Vec3A::new(spawn_pos.x, spawn_pos.y * -self.team.get_y_dir(), respawn_z),
            rot_mat: Mat3A::from_euler(
                EulerRot::ZYX,
                spawn_pos.yaw_ang + if self.team == Team::Blue { 0.0 } else { PI },
                0.0,
                0.0,
            ),
            vel: Vec3A::ZERO,
            ang_vel: Vec3A::ZERO,
        };
        let mut new_state = CarState::from(CarCore::grounded(phys, boost_amount));
        new_state.cache.is_on_ground = true;

        self.set_state(rb, &new_state);

        // Fresh spawn must not inherit pre-demo/drive wheel contacts
        self.bullet_vehicle.reset_transient_contacts();
        self.sticky_gate_prev = false;
        self.state.cache.world_wheels_prev = 0;
        self.state.cache.demo_tick = u64::MAX;
        self.state.cache.demoer_idx = None;
    }

    /// Current simulation state (same as `Arena::get_car_state(idx)`).
    #[must_use]
    pub const fn get_state(&self) -> &CarState {
        &self.state
    }

    /// Refresh the prior-tick world wheel-contact gate from the current body.
    pub(crate) fn refresh_sticky_gate(&mut self, bullet_world: &DiscreteDynamicsWorld) {
        self.sticky_gate_prev = self.bullet_vehicle.refresh_wheel_contacts(
            bullet_world,
            &bullet_world.bodies()[self.rigid_body_idx],
            TICK_TIME,
        );
        self.state.cache.world_wheels_prev = self.bullet_vehicle.num_world_contacts() as u8;
    }

    pub(crate) fn refresh_contacts(&mut self, world: &DiscreteDynamicsWorld) {
        if self.state.is_demoed {
            self.reset_transient_contacts();
            return;
        }

        // The fused contact refresh sets the sticky gate and the previous
        // world-wheel count from these records.
        let _ = self.bullet_vehicle.refresh_wheel_contacts(
            world,
            &world.bodies()[self.rigid_body_idx],
            TICK_TIME,
        );
        self.update_contact_state(world);
        self.state.cache.world_contact_normal = None;
    }

    pub(crate) fn refresh_contact_state(&mut self, world: &DiscreteDynamicsWorld) {
        self.state.cache.wheels_with_contact = if self.state.is_demoed {
            [None; 4]
        } else {
            self.bullet_vehicle
                .query_wheel_contacts(world, &world.bodies()[self.rigid_body_idx])
        };
        self.state.cache.is_on_ground = self.state.num_wheels_in_contact() >= 3;
    }

    pub(crate) fn reset_transient_contacts(&mut self) {
        self.bullet_vehicle.reset_transient_contacts();
        self.sticky_gate_prev = false;
        self.state.cache.world_wheels_prev = 0;
        self.state.cache.is_on_ground = false;
        self.state.cache.wheels_with_contact = [None; 4];
        self.state.cache.world_contact_normal = None;
    }

    /// Hitbox/suspension preset (same as `info.config`).
    #[must_use]
    pub const fn get_config(&self) -> &CarBodyConfig {
        &self.info.config
    }

    /// Queues inputs for the next tick (same as `Arena::set_car_controls`).
    pub const fn set_controls(&mut self, new_controls: CarControls) {
        self.state.controls = new_controls;
    }

    pub(crate) fn set_state(&mut self, rb: &mut RigidBody, state: &CarState) {
        self.state = *state;
        self.sync_state_to_body(rb);
    }

    pub(crate) fn sync_state_to_body(&mut self, rb: &mut RigidBody) {
        debug_assert_eq!(rb.user_idx, UserInfoType::Car);
        debug_assert_eq!(rb.world_array_idx, self.rigid_body_idx);

        rb.set_world_trans(Affine3A {
            matrix3: self.state.phys.rot_mat,
            translation: self.state.phys.pos * UU_TO_BT,
        });
        rb.interp_world_trans = *rb.get_world_trans();

        rb.lin_vel = uu_to_bt_round_trip_vec(self.state.phys.vel);
        rb.ang_vel = self.state.phys.ang_vel;
        rb.clear_accum_vels();
        rb.update_inertia_tensor();

        self.vel_impulse_cache = Vec3A::ZERO;
    }

    /////////////////////////////

    fn update_air_torque(
        &mut self,
        rb: &mut RigidBody,
        mutator_config: &MutatorConfig,
        num_wheels_in_contact: usize,
        quant_throttle: f32,
        prev_is_flipping: bool,
        prev_flip_time: f32,
    ) {
        use car_consts::{air_control, flip};

        let (forward_dir, right_dir, up_dir) = ue3::quat_axes(rb.get_world_rot());
        let allow_dodge = num_wheels_in_contact < 3;
        let allow_air = num_wheels_in_contact == 0;

        // The three-wheel body uses a position-seeded angular acceleration
        // while it is airborne and boosting with no world contact.
        if self.config.three_wheels()
            && allow_air
            && self.state.is_boosting
            && self.state.cache.world_contact_normal.is_none()
        {
            super::three_wheel::apply_air_torque(rb);
        }

        if self.state.is_flipping && allow_dodge && self.state.flip_rel_torque != Vec3A::ZERO {
            let rel_dodge_torque = self.state.flip_rel_torque;

            let mut pitch_scale = 1.0;
            if rel_dodge_torque.y != 0.0
                && self.state.controls.pitch != 0.0
                && rel_dodge_torque.y.signum() == self.state.controls.pitch.signum()
                && prev_flip_time >= flip::PITCH_CANCEL_GATE_MIN_TIME
            {
                pitch_scale = 1.0
                    - quantize_axis_input(-self.state.controls.pitch)
                        .abs()
                        .min(1.0);
            }

            // Round each torque component to whole units before the pitch-cancel scale.
            let mut dodge_torque = round_ties_even_vec3a(Vec3A::new(
                rel_dodge_torque.x * flip::TORQUE.x,
                rel_dodge_torque.y * flip::TORQUE.y,
                0.0,
            ));
            dodge_torque.y *= pitch_scale;
            dodge_torque *= TICK_TIME;

            let world_torque = Vec3A::new(
                (dodge_torque.y * right_dir.x + dodge_torque.x * forward_dir.x)
                    + dodge_torque.z * up_dir.x,
                (dodge_torque.y * right_dir.y + dodge_torque.x * forward_dir.y)
                    + dodge_torque.z * up_dir.y,
                (dodge_torque.y * right_dir.z + dodge_torque.x * forward_dir.z)
                    + dodge_torque.z * up_dir.z,
            );
            rb.add_impulse(Impulse::Angular(world_torque), false, true);
        }

        let do_air_control = allow_air;
        if do_air_control {
            let inputs = quantize_axis_inputs(self.state.controls.pyr());

            let mut pitch_torque_scale = 1.0;
            if inputs != Vec3A::ZERO
                && (prev_is_flipping
                    || self.state.is_flipping
                    || prev_flip_time < flip::PITCHLOCK_EXTRA_TIME)
            {
                pitch_torque_scale = 0.0;
            }

            let dirs = Mat3A::from_cols(
                -right_dir,   // pitch
                up_dir,       // yaw
                -forward_dir, // roll
            );

            let scaled_inputs = inputs * Vec3A::new(pitch_torque_scale, 1.0, 1.0);
            let torque = if inputs != Vec3A::ZERO {
                dirs * (scaled_inputs * air_control::TORQUE)
            } else {
                Vec3A::ZERO
            };

            // Convert the damping coefficients before multiplying by angular
            // speed. Scaling after the world-axis sum changes the rounding.
            let ang_vel = self.state.phys.ang_vel;
            let pitch_damp = (1.0 - scaled_inputs.x.abs())
                * (right_dir.dot(ang_vel) * air_control::DAMPING_RAD.x);
            let yaw_damp =
                (1.0 - scaled_inputs.y.abs()) * (up_dir.dot(ang_vel) * air_control::DAMPING_RAD.y);
            let roll_damp = forward_dir.dot(ang_vel) * air_control::DAMPING_RAD.z;

            let damping = ((Vec3A::ZERO - right_dir * pitch_damp)
                - up_dir * yaw_damp
                - forward_dir * roll_damp)
                * air_control::TORQUE_UNIT_SCALE;
            let angular_delta =
                torque * air_control::TORQUE_APPLY_SCALE * TICK_TIME + damping * TICK_TIME;

            rb.add_impulse(Impulse::Angular(angular_delta), false, true);
        }

        if allow_air {
            let throttle_scale = if self.state.is_boosting {
                1.0
            } else {
                quant_throttle
            };

            if throttle_scale != 0.0 {
                // Target force grouping: ((forward * (accel * mass)) * input)
                // * UU_TO_BT, then the official force path applies
                // (force * inv_mass) * dt.
                let mass = mutator_config.car_mass;
                let inv_mass = 1.0 / mass;
                let force = ((forward_dir * (car_consts::drive::THROTTLE_AIR_ACCEL * mass))
                    * throttle_scale)
                    * UU_TO_BT;
                rb.add_impulse(Impulse::Linear((force * inv_mass) * TICK_TIME), false, true);
            }
        }
    }

    fn update_jump(
        &mut self,
        rb: &mut RigidBody,
        mutator_config: &MutatorConfig,
        jump_pressed: bool,
    ) {
        use car_consts::jump;

        // The target uses the tick-start quantized body quaternion for the
        // jump up axis.
        let (_, _, up_dir) = ue3::quat_axes(rb.get_world_rot());
        let mass = mutator_config.car_mass;
        let inv_mass = 1.0 / mass;

        // Check jump activation
        if !self.state.has_jumped && self.state.cache.is_on_ground && jump_pressed {
            self.state.is_jumping = true;
            self.state.has_jumped = true;
            self.state.jump_ticks = 0;
            self.state.jump_hold_broken = false;
        }

        self.state.jump_ticks += 1;

        if self.state.is_jumping {
            // Sustain needs continuous hold. Released hold ends sustain
            // after the minimum ticks. A re-press never resumes it.
            if !self.state.controls.jump {
                self.state.jump_hold_broken = true;
            }

            self.state.is_jumping = self.state.jump_ticks <= jump::MIN_TICKS
                || (!self.state.jump_hold_broken
                    && self.state.controls.jump
                    && self.state.jump_ticks <= jump::MAX_TICKS);
            if !self.state.is_jumping {
                // Jump ended this tick: counter restarts
                self.state.jump_ticks = 1;
            }
        }

        // Apply forces (only if still jumping)
        if self.state.is_jumping {
            if self.state.jump_ticks == 1 {
                if self.config.three_wheels() {
                    super::three_wheel::apply_jump_torque(rb);
                }

                // First tick of jumping: apply the target immediate impulse
                // grouping: ((jump_speed * mass) * up) * UU_TO_BT * inv_mass.
                let jump_impulse =
                    (up_dir * (mutator_config.jump_immediate_force * mass)) * UU_TO_BT;
                rb.add_impulse(Impulse::Linear(jump_impulse * inv_mass), false, false);
                // Clamp speed after the impulse, as after a dodge impulse.
                rb.limit_vels(car_consts::MAX_SPEED * UU_TO_BT, car_consts::MAX_ANG_SPEED);
            }

            // Target force grouping: ((jump_accel * mass) * up) * UU_TO_BT,
            // then the official force path applies (force * inv_mass) * dt.
            let jump_force = (up_dir * (mutator_config.jump_accel * mass)) * UU_TO_BT;
            rb.add_impulse(
                Impulse::Linear((jump_force * inv_mass) * TICK_TIME),
                false,
                true,
            );
        }
    }

    fn update_double_jump_or_flip(
        &mut self,
        rb: &mut RigidBody,
        mutator_config: &MutatorConfig,
        jump_pressed: bool,
        forward_speed_uu: f32,
        was_is_jumping: bool,
    ) -> bool {
        if self.state.cache.is_on_ground {
            self.state.has_double_jumped = false;
            self.state.has_flipped = false;
            self.state.air_time = 0.0;
            self.state.air_time_since_jump = 0.0;
            self.state.flip_time += TICK_TIME;

            return false;
        }

        self.state.air_time += TICK_TIME;

        if self.state.has_jumped && !was_is_jumping && !self.state.is_jumping {
            self.state.air_time_since_jump += TICK_TIME;
        } else {
            self.state.air_time_since_jump = 0.0;
        }

        if jump_pressed && self.state.air_time_since_jump < car_consts::jump::DOUBLEJUMP_MAX_DELAY {
            const PYR_SCALE: Vec3A = Vec3A::new(-1.0, 1.0, 1.0);
            let dodge_input = quantize_axis_inputs(self.state.controls.pyr() * PYR_SCALE);
            let input_magnitude = dodge_input.x.abs() + dodge_input.y.abs() + dodge_input.z.abs();
            let is_flip_input = input_magnitude >= self.config.dodge_deadzone();

            let can_use = !self.state.is_auto_flipping
                && !self.state.has_double_jumped
                && !self.state.has_flipped
                || if is_flip_input {
                    mutator_config.unlimited_flips
                } else {
                    mutator_config.unlimited_double_jumps
                };

            if can_use {
                self.state.has_jumped = true;

                if is_flip_input {
                    self.state.flip_time = 0.0;
                    self.state.has_flipped = true;
                    self.state.is_flipping = true;

                    let mut dodge_dir = dodge_input;
                    dodge_dir.y += dodge_dir.z;

                    if dodge_dir.x.abs() < 0.1 && dodge_dir.y.abs() < 0.1 {
                        dodge_dir = Vec3A::ZERO;
                    } else {
                        dodge_dir = dodge_dir.with_z(0.0).normalize_or_zero();
                    }

                    let deadzone_dodge_dir = Vec3A::select(
                        dodge_dir.abs().cmplt(Vec3A::splat(0.1)),
                        Vec3A::ZERO,
                        dodge_dir,
                    );

                    if deadzone_dodge_dir.length_squared() > f32::EPSILON * f32::EPSILON {
                        self.state.flip_rel_torque = Vec3A::new(-dodge_dir.y, dodge_dir.x, 0.0);

                        let should_dodge_backwards = if forward_speed_uu.abs() < 100. {
                            deadzone_dodge_dir.x.is_sign_negative()
                        } else {
                            deadzone_dodge_dir.x.signum() != forward_speed_uu.signum()
                        };

                        let max_speed_scale_x = if should_dodge_backwards {
                            car_consts::flip::BACKWARD_IMPULSE_MAX_SPEED_SCALE
                        } else {
                            car_consts::flip::FORWARD_IMPULSE_MAX_SPEED_SCALE
                        };

                        let forward_speed_ratio = forward_speed_uu.abs() / car_consts::MAX_SPEED;

                        // Target dodge grouping. The initial velocity is
                        // mass-scaled, the backward X scale is rounded before
                        // the speed ratio, and the official impulse path
                        // divides by the same mass.
                        let mass = mutator_config.car_mass;
                        let inv_mass = 1.0 / mass;
                        let dodge_imp = car_consts::flip::INITIAL_VEL_SCALE * mass;
                        let dodge_imp_x = if should_dodge_backwards {
                            round_ties_even(dodge_imp * car_consts::flip::BACKWARD_IMPULSE_SCALE_X)
                        } else {
                            dodge_imp
                        };
                        let mut initial_dodge_vel = Vec3A::new(
                            deadzone_dodge_dir.x * dodge_imp_x,
                            deadzone_dodge_dir.y * dodge_imp,
                            0.0,
                        );
                        initial_dodge_vel.x *=
                            ((max_speed_scale_x - 1.) * forward_speed_ratio) + 1.0;
                        initial_dodge_vel.y *= ((car_consts::flip::SIDE_IMPULSE_MAX_SPEED_SCALE
                            - 1.)
                            * forward_speed_ratio)
                            + 1.0;

                        let (forward, _, _) = ue3::quat_axes(rb.get_world_rot());
                        let forward_dir_2d = ue3::dodge_direction(forward);
                        let right_dir_2d = Vec3A::new(-forward_dir_2d.y, forward_dir_2d.x, 0.0);
                        let final_delta_vel = initial_dodge_vel.x * forward_dir_2d
                            + initial_dodge_vel.y * right_dir_2d;

                        let impulse_bt = final_delta_vel * UU_TO_BT;
                        rb.add_impulse(Impulse::Linear(impulse_bt * inv_mass), false, false);
                        rb.limit_vels(car_consts::MAX_SPEED * UU_TO_BT, car_consts::MAX_ANG_SPEED);
                    }
                } else {
                    if self.config.three_wheels() {
                        super::three_wheel::apply_jump_torque(rb);
                    }

                    let (_, _, up_dir) = ue3::quat_axes(rb.get_world_rot());
                    let mass = mutator_config.car_mass;
                    let jump_impulse =
                        (up_dir * (mutator_config.jump_immediate_force * mass)) * UU_TO_BT;
                    rb.add_impulse(Impulse::Linear(jump_impulse * (1.0 / mass)), false, false);
                    // Clamp speed after the impulse, as after a dodge impulse.
                    rb.limit_vels(car_consts::MAX_SPEED * UU_TO_BT, car_consts::MAX_ANG_SPEED);
                    self.state.has_double_jumped = true;
                }
            }
        }

        if self.state.is_flipping {
            let flip_time_pre = self.state.flip_time;
            let still_flipping =
                self.state.has_flipped && flip_time_pre < car_consts::flip::TORQUE_TIME;
            self.state.is_flipping = still_flipping;
            self.state.flip_time = if still_flipping {
                flip_time_pre + TICK_TIME
            } else {
                TICK_TIME
            };

            return !still_flipping;
        }

        self.state.flip_time += TICK_TIME;

        false
    }

    fn update_auto_roll(
        &self,
        rb: &mut RigidBody,
        num_wheels_in_contact: usize,
        cached_upwards_dir: &mut Option<Vec3A>,
    ) {
        if !self.sticky_gate_prev && self.state.cache.world_contact_normal.is_none() {
            return;
        }

        let ground_up_dir = if self.sticky_gate_prev && num_wheels_in_contact > 0 {
            // Same contacts as the sticky force above: reuse its cached direction.
            match *cached_upwards_dir {
                Some(dir) => dir,
                None => {
                    let dir = self.bullet_vehicle.get_upwards_dir_from_wheel_contacts(rb);
                    *cached_upwards_dir = Some(dir);
                    dir
                }
            }
        } else {
            self.state.cache.world_contact_normal.unwrap()
        };

        let ground_down_dir = -ground_up_dir;

        let forward_dir = self.state.get_forward_dir();
        let right_dir = self.state.get_right_dir();

        let cross_right_dir = ground_up_dir.cross(forward_dir);
        let cross_forward_dir = ground_down_dir.cross(cross_right_dir);

        let right_torque_factor = 1.0 - right_dir.dot(cross_right_dir).clamp(0.0, 1.0);
        let forward_torque_factor = 1.0 - forward_dir.dot(cross_forward_dir).clamp(0.0, 1.0);

        let torque_dir_right = forward_dir * -right_dir.dot(ground_up_dir).signum();
        let torque_dir_forward = right_dir * forward_dir.dot(ground_up_dir).signum();

        let torque_right = torque_dir_right * right_torque_factor;
        let torque_forward = torque_dir_forward * forward_torque_factor;

        rb.add_impulse(
            Impulse::Linear(
                ground_down_dir * const { car_consts::autoroll::FORCE * UU_TO_BT * TICK_TIME },
            ),
            false,
            true,
        );

        rb.add_impulse(
            Impulse::Angular(
                (torque_forward + torque_right)
                    * const { car_consts::autoroll::TORQUE * TICK_TIME },
            ),
            false,
            true,
        );
    }

    /// Apply one target boost force.
    ///
    /// The target rotates `(1, 0, 0)` by the tick-start quantized body
    /// quaternion and always uses `boost_accel_ground`.
    fn apply_boost_force(&self, rb: &mut RigidBody, mutator_config: &MutatorConfig) {
        let mass = mutator_config.car_mass;
        let inv_mass = 1.0 / mass;
        let boost_dir = ue3::quat_rotate(rb.get_world_rot(), Vec3A::X);
        let force = (boost_dir * (mutator_config.boost_accel_ground * mass)) * UU_TO_BT;
        rb.add_impulse(Impulse::Linear((force * inv_mass) * TICK_TIME), false, true);
    }

    fn update_boost(&mut self, rb: &mut RigidBody, mutator_config: &MutatorConfig) {
        // The target steps boost as a `0..1` amount and then writes
        // `amount * 100`. Keep the same amount scale so the public `boost`
        // bits match. Do not reorder the float operations.
        let cost = (mutator_config.boost_used_per_second / 100.0) * TICK_TIME;
        let recharge_per_tick = (mutator_config.recharge_boost_per_second / 100.0) * TICK_TIME;

        if self.state.is_boosting {
            let amount = (self.state.car_boost_amount() - cost).max(0.0);
            self.state.set_car_boost_amount(amount);

            let depleted = self.state.boost == 0.0;
            let latch_expired = !self.state.controls.boost
                && self.state.boosting_time >= car_consts::boost::MIN_TIME;

            if depleted || latch_expired {
                self.state.is_boosting = false;
                self.state.boosting_time = 0.0;
                self.state.time_since_boosted += TICK_TIME;

                if mutator_config.recharge_boost_enabled
                    && self.state.time_since_boosted >= mutator_config.recharge_boost_delay
                {
                    let amount = self.state.car_boost_amount() + recharge_per_tick;
                    self.state.set_car_boost_amount(amount);
                }
            } else {
                self.state.is_boosting = true;
                self.state.boosting_time += TICK_TIME;
                self.state.time_since_boosted = 0.0;

                self.apply_boost_force(rb, mutator_config);
            }
        } else if self.state.controls.boost && self.state.boost > 0.0 {
            self.state.is_boosting = true;
            self.state.boosting_time += TICK_TIME;
            self.state.time_since_boosted = 0.0;

            self.apply_boost_force(rb, mutator_config);
        } else {
            self.state.is_boosting = false;
            self.state.boosting_time = 0.0;
            self.state.time_since_boosted += TICK_TIME;

            if mutator_config.recharge_boost_enabled
                && self.state.time_since_boosted >= mutator_config.recharge_boost_delay
            {
                let amount = self.state.car_boost_amount() + recharge_per_tick;
                self.state.set_car_boost_amount(amount);
            }
        }

        // The target rewrites the amount only when `boost` leaves the tank.
        // A normal tick must keep the stored amount for the next step.
        if self.state.boost < 0.0 || self.state.boost > mutator_config.car_max_boost_amount {
            let amount = self
                .state
                .boost
                .clamp(0.0, mutator_config.car_max_boost_amount)
                / 100.0;
            self.state.set_car_boost_amount(amount);

            // Keep the documented tank cap when `max / 100` rounds upward.
            if self.state.boost > mutator_config.car_max_boost_amount {
                self.state.boost = mutator_config.car_max_boost_amount;
            }
        }
    }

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

    /// Refresh per-wheel contact reports and the world-contact gates.
    ///
    /// One wheel pass fills `wheels_with_contact`, `is_on_ground`,
    /// `sticky_gate_prev`, and `world_wheels_prev`.
    fn update_contact_state(&mut self, world: &DiscreteDynamicsWorld) {
        let mut num_wheels_in_contact = 0u8;
        let mut any_world_contact = false;
        let mut world_contact_count = 0u8;
        for (wheel, contact) in self
            .bullet_vehicle
            .wheels
            .iter()
            .zip(&mut self.state.cache.wheels_with_contact)
        {
            let hit = wheel.raycast_info.as_ref().map(|info| {
                if info.is_in_contact_with_world {
                    any_world_contact = true;
                    world_contact_count += 1;
                }

                // Wheel traces run in Bullet units; report uu like `cast_rays`.
                // Fraction is unitless, so BT lengths divide out.
                let trace_len = (wheel.hard_point - info.contact_point).length();
                RaycastHitInfo {
                    hit_point: info.contact_point * BT_TO_UU,
                    hit_normal: info.contact_normal,
                    hit_fraction: trace_len / wheel.real_ray_length,
                    user_info: world.bodies()[info.ground_body_idx].user_idx,
                }
            });
            *contact = hit;
            num_wheels_in_contact += u8::from(hit.is_some());
        }
        self.state.cache.is_on_ground = num_wheels_in_contact >= 3;
        self.sticky_gate_prev = any_world_contact;
        self.state.cache.world_wheels_prev = world_contact_count;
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
