use std::{
    f32::consts::PI,
    ops::{Deref, DerefMut},
};

use fastrand::Rng;
use glam::{Affine3A, EulerRot, Mat3A, Vec3A};

use super::{
    air_control,
    car_controls::{quantize_axis_input, quantize_axis_inputs},
    inertia::torque_delta_transposed,
    three_wheel::{air_torque as three_wheel_air_torque, apply_jump_torque},
    tick::{CarTickConfig, FlipPhase, TickRotation},
};
use crate::{
    CarBodyConfig, CarControls, CarCore, CarState, GameMode, MutatorConfig, PhysState, Team,
    bullet::{
        collision::{broadphase::CollisionFilterGroups, shapes::collision_shape::CollisionShapes},
        dynamics::{
            discrete_dynamics_world::DiscreteDynamicsWorld,
            rigid_body::{CollisionFlags, Impulse, RigidBody, RigidBodyConstructionInfo},
            vehicle::{NUM_WHEELS, VehicleRL, WheelInfo},
        },
    },
    consts::{BT_TO_UU, TICK_TIME, UU_TO_BT, car as car_consts, uu_to_bt_round_trip_vec},
    shared::{round_ties_even, round_ties_even_vec3a},
    sim::{UserInfoType, car::car_info::CarInfo, ue3},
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
    pub(super) refresh_sticky_on_step: bool,
    /// Sum and count of measured world wheel normals for the next step.
    pub(super) seeded_world_wheels: Option<(Vec3A, u8)>,
    /// A flip starts the clock. Landing can reset its time without stopping it.
    flip_clock_started: bool,
    quantized_controls: QuantizedControls,
}

/// Quantized driver axes and the raw axes that produced them.
///
/// A NaN key forces a new calculation. Both signs of zero quantize to
/// positive zero, so they can share a stored result.
#[derive(Clone, Copy, Default)]
struct QuantizedControls {
    throttle_key: f32,
    steer_key: f32,
    pyr_key: Vec3A,
    throttle: f32,
    steer: f32,
    pyr: Vec3A,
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
        let hitbox = config.collision_shape();
        let local_inertia = hitbox
            .child_shape
            .calculate_local_intertia(mutator_config.car_mass);
        let min_hit_dist_sq = config.wheel_ray_min_hit_dist_sq();
        let collision_shape = CollisionShapes::Compound(hitbox);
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

        let wheel_pairs = config.wheel_setup();
        let mut wheels = [WheelInfo::DEFAULT; NUM_WHEELS];
        for (i, wheel) in wheels.iter_mut().enumerate() {
            let pair = wheel_pairs[i / 2];
            let mut connection = pair.connection_point_offset;
            if i.is_multiple_of(2) {
                connection.y = -connection.y;
            }

            wheel.set_params(
                connection * UU_TO_BT,
                pair.suspension_rest_length * UU_TO_BT,
                pair.wheel_radius * UU_TO_BT,
                strengths[i],
            );
        }

        Self {
            info: CarInfo { idx, team, config },
            rigid_body_idx,
            bullet_vehicle: VehicleRL::new(rigid_body_idx, wheels, min_hit_dist_sq),
            vel_impulse_cache: Vec3A::ZERO,
            sticky_gate_prev: false,
            refresh_sticky_on_step: false,
            seeded_world_wheels: None,
            flip_clock_started: false,
            quantized_controls: QuantizedControls::default(),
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
    ///
    /// A collision demolition during a tick still finishes that tick. The car
    /// reports the solved position, linear velocity, and angular velocity of
    /// the demolition tick. The rotation stays at the tick-start basis. Later
    /// demo ticks keep that state.
    pub(crate) const fn demolish(&mut self, respawn_delay: f32) {
        self.state.is_demoed = true;
        self.state.demo_respawn_timer = respawn_delay + TICK_TIME;
        self.seeded_world_wheels = None;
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
            self.info.config.demo_respawn_height_uu()
        } else {
            car_consts::spawn::RESPAWN_Z
        };

        let phys = PhysState {
            pos: Vec3A::new(spawn_pos.x, spawn_pos.y * -self.team.get_y_dir(), respawn_z),
            rot_mat: if self.state.is_demoed {
                // Demo respawns use the engine spawn rotator basis.
                ue3::spawn_basis(spawn_pos.yaw_ang, self.team == Team::Orange)
            } else {
                // The first placement keeps the geometric yaw basis.
                Mat3A::from_euler(
                    EulerRot::ZYX,
                    spawn_pos.yaw_ang + if self.team == Team::Orange { PI } else { 0.0 },
                    0.0,
                    0.0,
                )
            },
            vel: Vec3A::ZERO,
            ang_vel: Vec3A::ZERO,
        };
        let mut new_state = CarState::from(CarCore::grounded(phys, boost_amount));
        // The engine clears the ground state on a demo respawn. The first
        // placement keeps the grounded spawn state.
        new_state.cache.is_on_ground = !self.state.is_demoed;

        self.set_state(rb, &new_state);
        self.refresh_sticky_on_step = true;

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

    /// Hitbox/suspension preset (same as `info.config`).
    #[must_use]
    pub const fn get_config(&self) -> &CarBodyConfig {
        &self.info.config
    }

    /// Queues inputs for the next tick (same as `Arena::set_car_controls`).
    pub const fn set_controls(&mut self, new_controls: CarControls) {
        self.state.controls = new_controls;
    }

    /// Quantized throttle and steer for the current controls.
    ///
    /// The quantizers are pure functions of the raw axes. Reuse the stored
    /// bytes while an axis keeps its value.
    pub(super) fn quantized_axes(&mut self) -> (f32, f32) {
        let (throttle, steer) = (self.state.controls.throttle, self.state.controls.steer);
        let cache = &mut self.quantized_controls;

        if cache.throttle_key != throttle {
            cache.throttle_key = throttle;
            cache.throttle = quantize_axis_input(throttle);
        }

        if cache.steer_key != steer {
            cache.steer_key = steer;
            cache.steer = quantize_axis_input(steer);
        }

        (cache.throttle, cache.steer)
    }

    /// Quantized pitch, yaw, and roll for the current controls.
    pub(super) fn quantized_pyr(&mut self) -> Vec3A {
        let pyr = self.state.controls.pyr();
        let cache = &mut self.quantized_controls;

        if cache.pyr_key != pyr {
            cache.pyr_key = pyr;
            cache.pyr = quantize_axis_inputs(pyr);
        }

        cache.pyr
    }

    pub(crate) fn set_state(&mut self, rb: &mut RigidBody, state: &CarState) {
        self.state = *state;
        self.seeded_world_wheels = None;

        // A state set starts a fresh jump timer and block from the supplied
        // jump flags, as an imported state does.
        self.state.cache.jump_inactive = if state.is_jumping || state.has_jumped {
            state.jump_ticks as f32 * TICK_TIME
        } else {
            0.0
        };
        self.state.cache.jump_blocked = state.has_jumped;
        self.state.cache.jump_cached_ground = self.state.cache.is_on_ground;

        // A positive imported clock carries a phase even with no flip flag.
        // Do not start the clock on a zero-time seed with no prior flip.
        self.flip_clock_started = state.flip_time > 0.0 || state.is_flipping || state.has_flipped;
        self.sync_state_to_body(rb);
    }

    pub(crate) fn sync_state_to_body(&mut self, rb: &mut RigidBody) {
        debug_assert_eq!(rb.user_idx, UserInfoType::Car);
        debug_assert_eq!(rb.world_array_idx, self.rigid_body_idx);

        // Report the uu value that maps back to the stored BT value, as the
        // per-tick update does. This keeps an imported state stable.
        let pos_bt = uu_to_bt_round_trip_vec(self.state.phys.pos);
        let vel_bt = uu_to_bt_round_trip_vec(self.state.phys.vel);
        self.state.phys.pos = pos_bt * BT_TO_UU;
        self.state.phys.vel = vel_bt * BT_TO_UU;

        rb.set_world_trans(Affine3A {
            matrix3: self.state.phys.rot_mat,
            translation: pos_bt,
        });
        rb.interp_world_trans = *rb.get_world_trans();

        rb.lin_vel = vel_bt;
        rb.ang_vel = self.state.phys.ang_vel;
        rb.clear_accum_vels();
        rb.update_inertia_tensor();

        self.vel_impulse_cache = Vec3A::ZERO;
    }

    /////////////////////////////

    // The tick-scratch force sum is a separate output. Grouping it with the
    // other per-tick inputs would add another temporary type for one caller.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn update_air_torque(
        &mut self,
        rb: &mut RigidBody,
        mutator_config: &MutatorConfig,
        rotation: &mut TickRotation,
        quant_throttle: f32,
        phase: &FlipPhase,
        linear_force: &mut Vec3A,
    ) {
        use car_consts::flip;

        let num_wheels_in_contact = self.state.num_wheels_in_contact();
        let allow_dodge = num_wheels_in_contact < 3;
        let allow_air = num_wheels_in_contact == 0;

        // A three-wheel body stops air control and air throttle while the
        // previous tick reported a world contact.
        let air_blocked =
            self.config.three_wheels() && self.state.cache.world_contact_normal.is_some();

        // The three-wheel body uses a position-seeded angular acceleration
        // while it is airborne and boosting with no world contact.
        let lead_torque = if self.config.three_wheels()
            && allow_air
            && self.state.is_boosting
            && self.state.cache.world_contact_normal.is_none()
        {
            three_wheel_air_torque(rb.get_world_pos(), rotation.axes()).unwrap_or(Vec3A::ZERO)
        } else {
            Vec3A::ZERO
        };

        let flip_world_torque =
            if self.state.is_flipping && allow_dodge && self.state.flip_rel_torque != Vec3A::ZERO {
                let rel_dodge_torque = self.state.flip_rel_torque;

                let mut pitch_scale = 1.0;

                if rel_dodge_torque.y != 0.0
                    && self.state.controls.pitch != 0.0
                    && rel_dodge_torque.y.signum() == self.state.controls.pitch.signum()
                    && phase.prev_flip_time >= flip::PITCH_CANCEL_GATE_MIN_TIME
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

                let axes = rotation.axes();
                Some(
                    (dodge_torque.y * axes.right + dodge_torque.x * axes.forward)
                        + dodge_torque.z * axes.up,
                )
            } else {
                None
            };

        if allow_air && !air_blocked {
            let inputs = self.quantized_pyr();

            let pitch_locked = phase.prev_is_flipping
                || self.state.is_flipping
                || ((self.state.has_flipped || self.flip_clock_started)
                    && phase.prev_flip_time < flip::PITCHLOCK_EXTRA_TIME);
            let pitch_torque_scale = if pitch_locked { 0.0 } else { 1.0 };

            let axes = rotation.axes();
            // Add the seeded and flip torques to the same inertia round trip
            // as the air control torque. One conversion keeps the low bits.
            air_control::apply(
                rb,
                axes,
                self.state.phys.ang_vel,
                inputs,
                pitch_torque_scale,
                lead_torque,
                flip_world_torque.unwrap_or(Vec3A::ZERO),
            );

            let throttle_scale = if self.state.is_boosting {
                1.0
            } else {
                quant_throttle
            };

            if throttle_scale != 0.0 {
                // Scale the force by the input before converting units.
                let mass = mutator_config.car_mass;
                let force = ((axes.forward * (car_consts::drive::THROTTLE_AIR_ACCEL * mass))
                    * throttle_scale)
                    * UU_TO_BT;
                *linear_force += force;
            }
        } else if let Some(flip_torque) = flip_world_torque {
            air_control::apply_world_torque(rb, flip_torque);
        }
    }

    pub(super) fn update_jump(
        &mut self,
        rb: &mut RigidBody,
        config: &CarTickConfig<'_>,
        rotation: &mut TickRotation,
        jump_pressed: bool,
    ) -> Vec3A {
        use car_consts::jump;

        // Check jump activation
        if !self.state.has_jumped
            && !self.state.cache.jump_blocked
            && self.state.cache.is_on_ground
            && jump_pressed
        {
            self.state.is_jumping = true;
            self.state.has_jumped = true;
            self.state.jump_ticks = 0;
            self.state.jump_hold_broken = false;
            self.state.cache.jump_elapsed = 0.0;
            self.state.cache.jump_inactive = 0.0;
            self.state.cache.jump_blocked = true;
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

        if !self.state.is_jumping {
            return Vec3A::ZERO;
        }

        let axes = rotation.axes();
        let mass = config.mutators.car_mass;

        if self.state.jump_ticks == 1 {
            if self.config.three_wheels() {
                apply_jump_torque(rb, self.state.cache.tick_start_basis, axes);
            }

            // Convert the mass-scaled impulse after applying the up axis.
            let jump_impulse = (axes.up * (config.mutators.jump_immediate_force * mass)) * UU_TO_BT;
            rb.add_impulse(
                Impulse::Linear(jump_impulse * config.inv_mass),
                false,
                false,
            );
            // Clamp speed after the impulse, as after a dodge impulse.
            rb.limit_vels(car_consts::MAX_SPEED * UU_TO_BT, car_consts::MAX_ANG_SPEED);
        }

        // Return the sustained force in Bullet units. The caller adds it to the
        // other pre-tick forces so the total uses one rounding step.
        (axes.up * (config.mutators.jump_accel * mass)) * UU_TO_BT
    }

    pub(super) fn update_double_jump_or_flip(
        &mut self,
        rb: &mut RigidBody,
        config: &CarTickConfig<'_>,
        rotation: &mut TickRotation,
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
                    config.mutators.unlimited_flips
                } else {
                    config.mutators.unlimited_double_jumps
                };

            if can_use {
                self.state.has_jumped = true;
                self.state.cache.jump_blocked = true;

                if is_flip_input {
                    self.state.flip_time = 0.0;
                    self.flip_clock_started = true;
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

                    // Store the flip direction before the zero-length check. A
                    // zero dodge still writes the signed zero components.
                    self.state.flip_rel_torque = Vec3A::new(-dodge_dir.y, dodge_dir.x, 0.0);

                    if deadzone_dodge_dir.length_squared() > f32::EPSILON * f32::EPSILON {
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

                        // Round the mass-scaled backward impulse before
                        // applying the speed ratio.
                        let dodge_imp =
                            car_consts::flip::INITIAL_VEL_SCALE * config.mutators.car_mass;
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

                        let forward_dir_2d = ue3::dodge_direction(rotation.axes().forward);
                        let right_dir_2d = Vec3A::new(-forward_dir_2d.y, forward_dir_2d.x, 0.0);
                        let final_delta_vel = initial_dodge_vel.x * forward_dir_2d
                            + initial_dodge_vel.y * right_dir_2d;

                        let impulse_bt = final_delta_vel * UU_TO_BT;
                        rb.add_impulse(Impulse::Linear(impulse_bt * config.inv_mass), false, false);
                        rb.limit_vels(car_consts::MAX_SPEED * UU_TO_BT, car_consts::MAX_ANG_SPEED);
                    }
                } else {
                    let axes = rotation.axes();
                    if self.config.three_wheels() {
                        apply_jump_torque(rb, self.state.cache.tick_start_basis, axes);
                    }

                    let mass = config.mutators.car_mass;
                    let jump_impulse =
                        (axes.up * (config.mutators.jump_immediate_force * mass)) * UU_TO_BT;
                    rb.add_impulse(
                        Impulse::Linear(jump_impulse * config.inv_mass),
                        false,
                        false,
                    );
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

    pub(super) fn update_auto_roll(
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

        // The auto-roll axes come from the quantized quaternion, not from the
        // quantized basis columns. The two forms differ in the low bits.
        let (forward_dir, right_dir, _) = ue3::quat_axes(rb.get_world_rot());

        let cross_right_dir = ground_up_dir.cross(forward_dir);
        let cross_forward_dir = ground_down_dir.cross(cross_right_dir);

        let right_dot = right_dir.dot(cross_right_dir).clamp(0.0, 1.0);
        let forward_dot = forward_dir.dot(cross_forward_dir).clamp(0.0, 1.0);

        // A zero dot picks the negative axis.
        let forward_axis = if right_dir.dot(ground_up_dir) >= 0.0 {
            -forward_dir
        } else {
            forward_dir
        };
        let right_axis = if forward_dir.dot(ground_up_dir) < 0.0 {
            -right_dir
        } else {
            right_dir
        };

        let right_factor = (1.0 - right_dot) * car_consts::autoroll::TORQUE;
        let forward_factor = (1.0 - forward_dot) * car_consts::autoroll::TORQUE;
        let torque = forward_factor * right_axis + right_factor * forward_axis;

        rb.add_impulse(
            Impulse::Linear(
                ground_down_dir * const { car_consts::autoroll::FORCE * UU_TO_BT * TICK_TIME },
            ),
            false,
            true,
        );

        // The torque passes through an inertia round trip. The final multiply
        // uses the transposed world matrix, so keep that order.
        let delta = torque_delta_transposed(
            self.state.cache.tick_start_basis,
            rb.inv_inertia_local,
            torque,
        ) * TICK_TIME;
        rb.add_impulse(Impulse::Angular(delta), false, true);
    }

    /// Add boost force using the same acceleration in the air and on the ground.
    fn apply_boost_force(
        boost_dir: Vec3A,
        mutator_config: &MutatorConfig,
        linear_force: &mut Vec3A,
    ) {
        let mass = mutator_config.car_mass;
        *linear_force += (boost_dir * (mutator_config.boost_accel_ground * mass)) * UU_TO_BT;
    }

    pub(super) fn update_boost(
        &mut self,
        boost_dir: Vec3A,
        config: &CarTickConfig<'_>,
        linear_force: &mut Vec3A,
    ) {
        let mutator_config = config.mutators;

        // Update the stored fraction before converting to public boost units.
        if self.state.is_boosting {
            let amount = (self.state.car_boost_amount() - config.boost_cost).max(0.0);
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
                    let amount = self.state.car_boost_amount() + config.boost_recharge;
                    self.state.set_car_boost_amount(amount);
                }
            } else {
                self.state.is_boosting = true;
                self.state.boosting_time += TICK_TIME;
                self.state.time_since_boosted = 0.0;

                Self::apply_boost_force(boost_dir, mutator_config, linear_force);
            }
        } else if self.state.controls.boost && self.state.boost > 0.0 {
            self.state.is_boosting = true;
            self.state.boosting_time += TICK_TIME;
            self.state.time_since_boosted = 0.0;

            Self::apply_boost_force(boost_dir, mutator_config, linear_force);
        } else {
            self.state.is_boosting = false;
            self.state.boosting_time = 0.0;
            self.state.time_since_boosted += TICK_TIME;

            if mutator_config.recharge_boost_enabled
                && self.state.time_since_boosted >= mutator_config.recharge_boost_delay
            {
                let amount = self.state.car_boost_amount() + config.boost_recharge;
                self.state.set_car_boost_amount(amount);
            }
        }

        // Recompute the stored fraction only when the tank cap changes it.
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
}
