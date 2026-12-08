use std::f32::consts::TAU;

use glam::{Affine3A, Mat3A, Vec2, Vec3A};

use crate::{
    BallRotationMode, BallState, Car, GameMode, MutatorConfig, Team, TileDamageState, TileStates,
    bullet::{
        collision::{
            broadphase::CollisionFilterGroups,
            shapes::{
                collision_shape::CollisionShapes, convex_hull_shape::ConvexHullShape,
                sphere_shape::SphereShape,
            },
        },
        dynamics::{
            discrete_dynamics_world::DiscreteDynamicsWorld,
            rigid_body::{
                ActivationState, CollisionFlags, Impulse, RigidBody, RigidBodyConstructionInfo,
            },
        },
    },
    consts::{
        BT_TO_UU, TICK_TIME, UU_TO_BT, dropshot, heatseeker, snowday, uu_to_bt_round_trip_vec,
    },
    get_neighbor_indices_1, get_neighbor_indices_2, get_tile_pos,
    shared::{Angle, math::powf},
    sim::{
        UserInfoType, consts,
        quantize::{position_uu, tick_start_quat, velocity_uu},
        ue3,
    },
};

#[derive(Clone, Copy)]
pub(crate) struct Ball {
    pub state: BallState,
    pub rigid_body_idx: usize,
    pub ground_stick_applied: bool,
    rotation_mode: BallRotationMode,
    locked_rot_mat: Mat3A,
}

/// Engine safe-normal: keep a unit vector, reject near-zero, scale otherwise.
#[inline]
#[must_use]
fn ue3_safe_normal(v: Vec3A) -> Vec3A {
    let len_sq = v.length_squared();
    if len_sq == 1.0 {
        return v;
    }
    if len_sq < 1e-8 {
        return Vec3A::ZERO;
    }
    v * (1.0 / len_sq.sqrt())
}

impl Ball {
    pub(crate) fn make_ball_collision_shape(
        game_mode: GameMode,
        mutator_config: &MutatorConfig,
    ) -> (CollisionShapes, Vec3A) {
        if game_mode == GameMode::Snowday {
            let ang_step = TAU / f32::from(snowday::PUCK_CIRCLE_POINT_AMOUNT);
            let mut cur_ang = 0f32;
            let points = (0..snowday::PUCK_CIRCLE_POINT_AMOUNT)
                .flat_map(|_| {
                    const NEG_Z: Vec3A = Vec3A::new(1.0, 1.0, -1.0);

                    let point = Vec3A::new(
                        cur_ang.cos() * mutator_config.ball_radius,
                        cur_ang.sin() * mutator_config.ball_radius,
                        snowday::PUCK_HEIGHT / 2.0,
                    ) * UU_TO_BT;

                    cur_ang += ang_step;

                    [point, point * NEG_Z]
                })
                .collect();

            let shape = ConvexHullShape::new(points);
            let local_inertia = shape.calculate_local_intertia(mutator_config.ball_mass);

            (CollisionShapes::ConvexHull(shape), local_inertia)
        } else {
            let shape = SphereShape::new(mutator_config.ball_radius * UU_TO_BT);
            let local_inertia = shape.calculate_local_inertia(mutator_config.ball_mass);

            (CollisionShapes::Sphere(shape), local_inertia)
        }
    }

    pub fn new(
        game_mode: GameMode,
        bullet_world: &mut DiscreteDynamicsWorld,
        mutator_config: &MutatorConfig,
        no_rot: bool,
        ball_rotation: BallRotationMode,
    ) -> Self {
        let (collision_shape, local_inertia) =
            Self::make_ball_collision_shape(game_mode, mutator_config);

        let mut info = RigidBodyConstructionInfo::new(mutator_config.ball_mass, collision_shape);
        info.start_world_trans.translation.z = consts::ball::REST_Z * UU_TO_BT;
        info.local_inertia = local_inertia;
        info.linear_damping = mutator_config.ball_drag;
        info.linear_sleeping_threshold = 0.8;

        let coefs = if game_mode == GameMode::Snowday {
            snowday::PUCK_COEFS
        } else {
            consts::ball::COEFS
        };
        info.friction = coefs.friction;
        info.restitution = coefs.restitution;

        let mut body = RigidBody::new(info);
        body.user_idx = UserInfoType::Ball;
        body.collision_flags |= CollisionFlags::CanSleep;
        body.collision_flags |= CollisionFlags::CustomMaterialCallback;
        let sphere = matches!(body.get_collision_shape(), CollisionShapes::Sphere(_));
        if sphere {
            if no_rot {
                body.collision_flags |= CollisionFlags::NoAngularMotion;
            } else if ball_rotation == BallRotationMode::Locked {
                body.collision_flags |= CollisionFlags::LockRotation;
            }
        }
        let rotation_mode = if sphere && !no_rot {
            ball_rotation
        } else {
            BallRotationMode::Simulated
        };

        let rigid_body_idx = bullet_world.add_rigid_body(
            body,
            CollisionFilterGroups::Default
                | CollisionFilterGroups::HoopsNet
                | CollisionFilterGroups::DropshotTile,
            CollisionFilterGroups::ALL,
        );

        Self {
            state: BallState::DEFAULT,
            rigid_body_idx,
            ground_stick_applied: false,
            rotation_mode,
            locked_rot_mat: Mat3A::IDENTITY,
        }
    }

    pub fn set_state(&mut self, rb: &mut RigidBody, state: BallState) {
        self.state = state;
        self.sync_state_to_body(rb);
    }

    pub(crate) fn sync_state_to_body(&mut self, rb: &mut RigidBody) {
        debug_assert_eq!(rb.world_array_idx, self.rigid_body_idx);
        debug_assert_eq!(rb.user_idx, UserInfoType::Ball);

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
        self.state.phys.rot_mat = rb.get_world_trans().matrix3;
        rb.interp_world_trans = *rb.get_world_trans();

        rb.set_lin_vel(vel_bt);
        rb.set_ang_vel(self.state.phys.ang_vel);
        rb.clear_accum_vels();
        rb.update_inertia_tensor();

        rb.restore_activation_state(self.state.activation_state);
        rb.deactivation_time = self.state.deactivation_time;
    }

    pub(crate) fn pre_tick_update(&mut self, rb: &mut RigidBody, game_mode: GameMode) {
        if self.rotation_mode == BallRotationMode::Locked {
            self.locked_rot_mat = rb.get_world_trans().matrix3;
        }

        match game_mode {
            GameMode::Heatseeker => {
                if self.state.hs_info.y_target_dir == 0 {
                    return;
                }

                // A wheel can push the ball after the tick-start snap.
                // Use the pushed velocity without snapping it again.
                let body_vel = rb.lin_vel * BT_TO_UU;
                let ball_vel = if body_vel == self.state.phys.vel {
                    velocity_uu(body_vel)
                } else {
                    body_vel
                };
                let ball_pos = position_uu(self.state.phys.pos);
                let vel_angle = Angle::from(ball_vel);

                // Determine angle to goal
                let goal_target_pos = Vec3A::new(
                    0.0,
                    heatseeker::TARGET_Y * f32::from(self.state.hs_info.y_target_dir),
                    heatseeker::TARGET_Z,
                );
                let angle_to_goal = Angle::from(goal_target_pos - ball_pos);

                // Find difference between target angle and current angle
                let mut delta_angle = angle_to_goal - vel_angle;
                delta_angle.normalize_fix();

                // Determine speed ratio
                let cur_speed = ball_vel.length();
                let speed_ratio = cur_speed / heatseeker::MAX_SPEED;

                let mut new_angle = vel_angle;
                let base_interp_factor = speed_ratio * consts::TICK_TIME;
                new_angle.yaw +=
                    delta_angle.yaw * base_interp_factor * heatseeker::HORIZONTAL_BLEND;
                new_angle.pitch +=
                    delta_angle.pitch * base_interp_factor * heatseeker::VERTICAL_BLEND;
                new_angle.normalize_fix();

                // Limit pitch
                new_angle.pitch = new_angle
                    .pitch
                    .clamp(-heatseeker::MAX_TURN_PITCH, heatseeker::MAX_TURN_PITCH);

                // Apply aggressive UE3 rotator rounding
                // (This is surprisingly important for accuracy)
                new_angle = new_angle.round_ue3();

                // Determine new interpolated speed
                let new_speed = cur_speed
                    + (self.state.hs_info.cur_target_speed - cur_speed) * heatseeker::SPEED_BLEND;

                // Update velocity
                let new_dir = new_angle.get_forward_vec();
                let new_vel = new_dir * new_speed;
                rb.set_lin_vel(new_vel * UU_TO_BT);
                // Keep the steered velocity for the same-tick world bounce. The
                // next finish overwrites it with the solved velocity.
                self.state.phys.vel = new_vel;

                self.state.hs_info.time_since_hit += consts::TICK_TIME;
            }
            GameMode::Snowday => self.ground_stick_applied = false,
            GameMode::Dropshot | GameMode::Hoops => {
                // Launch ball after a short delay on kickoff
                let is_dropshot = game_mode == GameMode::Dropshot;

                let launch_delay = if is_dropshot {
                    dropshot::BALL_LAUNCH_DELAY
                } else {
                    consts::ball::HOOPS_LAUNCH_DELAY
                };

                let cur_kickoff_time =
                    self.state.tick_count_since_kickoff as f32 * consts::TICK_TIME;
                let prev_kickoff_time = cur_kickoff_time - consts::TICK_TIME;

                if prev_kickoff_time < launch_delay && cur_kickoff_time >= launch_delay {
                    // Launch triggered
                    // Make sure the ball is frozen at the kickoff X and Y.
                    // Use the quantized position. The tick-start velocities
                    // are quantized. The stored position is not. A resting
                    // Dropshot ball can sit a few 1e-18 uu from the center.
                    if self.state.phys.vel == Vec3A::ZERO
                        && self.state.phys.ang_vel == Vec3A::ZERO
                        && position_uu(self.state.phys.pos).truncate() == Vec2::ZERO
                    {
                        // Apply the force
                        let launch_vel_z = if is_dropshot {
                            dropshot::BALL_LAUNCH_Z_VEL
                        } else {
                            consts::ball::HOOPS_LAUNCH_Z_VEL
                        };

                        rb.add_impulse(
                            Impulse::Linear(Vec3A::new(0.0, 0.0, launch_vel_z) * UU_TO_BT),
                            false,
                            false,
                        );
                        rb.set_activation_state(ActivationState::Active);
                    }
                }
            }
            _ => {}
        }
    }

    pub(crate) fn finish_physics_tick(&mut self, rb: &mut RigidBody) {
        self.state.phys.vel = rb.lin_vel * BT_TO_UU;
        self.state.phys.ang_vel = rb.ang_vel;

        let mut trans = *rb.get_world_trans();
        self.state.phys.pos = trans.translation * BT_TO_UU;
        if self.rotation_mode == BallRotationMode::Locked {
            trans.matrix3 = self.locked_rot_mat;
            rb.set_world_trans(trans);
            self.state.phys.rot_mat = self.locked_rot_mat;
        } else {
            self.state.phys.rot_mat = trans.matrix3;
        }
        self.state.activation_state = rb.activation_state();
        self.state.deactivation_time = rb.deactivation_time;

        self.state.tick_count_since_kickoff += 1;
    }

    /// Record the touch and return the extra velocity in uu/s, if any.
    pub(crate) fn on_hit(
        &mut self,
        car: &mut Car,
        game_mode: GameMode,
        mutator_config: &MutatorConfig,
        tick_count: u64,
        ball_tick_start_vel: Vec3A,
    ) -> Option<Vec3A> {
        let mut extra_hit_vel = None;
        // An inferred prior hit blocks only the first step after the seed.
        let can_accel = car.state.last_extra_hit_tick.is_none_or(|last_hit_tick| {
            if car.state.cache.previous_extra_hit == Some(last_hit_tick) {
                last_hit_tick != tick_count
            } else {
                last_hit_tick > tick_count || tick_count - last_hit_tick > 1
            }
        });

        if can_accel {
            let rel_pos = position_uu(self.state.phys.pos) - position_uu(car.state.phys.pos);
            let rel_vel = ball_tick_start_vel - car.state.cache.tick_start_vel;

            let rel_speed = rel_vel
                .length()
                .min(consts::ball::car_hit_impulse::MAX_DELTA_VEL_UU);

            if rel_speed > 0.0 {
                // The rounded body matrix can move the yaw to another sine-table entry.
                let car_forward =
                    ue3::rotator_forward(tick_start_quat(car.state.cache.tick_start_basis));
                let extra_z_scale = game_mode == GameMode::Hoops
                    && car.state.cache.is_on_ground
                    && car.state.phys.rot_mat.z_axis.z
                        > consts::ball::car_hit_impulse::Z_SCALE_HOOPS_NORMAL_Z_THRESH;
                let z_scale = if extra_z_scale {
                    consts::ball::car_hit_impulse::Z_SCALE_HOOPS_GROUND
                } else {
                    consts::ball::car_hit_impulse::Z_SCALE_NORMAL
                };

                // Match the engine safe-normal steps: normalize the relative
                // position, scale Z, normalize again, then normalize the forward
                // adjustment result.
                let mut hit_dir = ue3_safe_normal(rel_pos);
                hit_dir.z *= z_scale;
                let mut hit_dir = ue3_safe_normal(hit_dir);
                let forward_dir_adjustment = car_forward
                    * hit_dir.dot(car_forward)
                    * const { 1.0 - consts::ball::car_hit_impulse::FORWARD_SCALE };
                hit_dir = ue3_safe_normal(hit_dir - forward_dir_adjustment);

                extra_hit_vel = Some(
                    hit_dir
                        * rel_speed
                        * consts::curves::BALL_CAR_EXTRA_IMPULSE_FACTOR.get_output(rel_speed)
                        * mutator_config.ball_hit_extra_force_scale,
                );

                car.state.last_extra_hit_tick = Some(tick_count);
                car.state.cache.previous_extra_hit = None;
            }
        }

        match game_mode {
            GameMode::Heatseeker => {
                let can_increase = self.state.hs_info.time_since_hit
                    > heatseeker::MIN_SPEEDUP_INTERVAL
                    || self.state.hs_info.y_target_dir == 0;

                // Blue -> 1, Orange -> -1
                let new_target_dir = car.team as i8 * -2 + 1;
                if can_increase && new_target_dir != self.state.hs_info.y_target_dir {
                    self.state.hs_info.time_since_hit = 0.0;
                    self.state.hs_info.cur_target_speed = heatseeker::MAX_SPEED.min(
                        self.state.hs_info.cur_target_speed + heatseeker::TARGET_SPEED_INCREMENT,
                    );
                }

                self.state.hs_info.y_target_dir = new_target_dir;
            }
            GameMode::Dropshot => {
                let accumulated_hit_force = &mut self.state.ds_info.accumulated_hit_force;
                let charge_level = &mut self.state.ds_info.charge_level;

                let dir_from_car = (self.state.phys.pos - car.state.phys.pos).normalize_or_zero();
                let rel_vel_from_car = car.state.phys.vel - self.state.phys.vel;
                let vel_info_ball = dir_from_car.dot(rel_vel_from_car);

                if vel_info_ball >= dropshot::MIN_CHARGE_HIT_SPEED {
                    *accumulated_hit_force += vel_info_ball;

                    if *accumulated_hit_force >= dropshot::MIN_ABSORBED_FORCE_FOR_SUPERCHARGE {
                        *charge_level = 3;
                    } else if *accumulated_hit_force >= dropshot::MIN_ABSORBED_FORCE_FOR_CHARGE {
                        *charge_level = 2;
                    }
                }

                // Blue -> 1, Orange -> -1
                self.state.ds_info.y_target_dir = car.team as i8 * -2 + 1;
            }
            _ => {}
        }
        extra_hit_vel
    }

    pub(crate) fn on_world_hit(&mut self, rb: &mut RigidBody, game_mode: GameMode, normal: Vec3A) {
        match game_mode {
            GameMode::Heatseeker => {
                const ARENA_EXTENT: Vec3A = consts::arena::get_aabb(GameMode::Soccar).max;
                if self.state.hs_info.y_target_dir == 0 {
                    return;
                }

                let y_target_dir = f32::from(self.state.hs_info.y_target_dir);
                let rel_normal_y = normal.y * y_target_dir;
                // The per-tick solver sees the tick-start quantized center.
                let ball_pos = position_uu(self.state.phys.pos);
                let rel_y = ball_pos.y * y_target_dir;
                if rel_normal_y <= -heatseeker::WALL_BOUNCE_CHANGE_Y_NORMAL
                    && rel_y >= ARENA_EXTENT.y - heatseeker::WALL_BOUNCE_CHANGE_Y_THRESH
                {
                    // We hit far enough to change direction
                    self.state.hs_info.y_target_dir *= -1;

                    let goal_target_pos = Vec3A::new(
                        0.0,
                        heatseeker::TARGET_Y * f32::from(self.state.hs_info.y_target_dir),
                        heatseeker::TARGET_Z,
                    );

                    // Use the damped steered velocity and the tick-start center,
                    // as the per-tick solver does at the wall contact.
                    let damping_scale = powf((1.0 - rb.linear_damping).max(0.0), consts::TICK_TIME);
                    let ball_vel = self.state.phys.vel * UU_TO_BT * damping_scale * BT_TO_UU;

                    // Add wall bounce impulse
                    let dir_to_goal = (goal_target_pos - ball_pos).normalize_or_zero();

                    let bounce_dir = dir_to_goal * (1.0 - heatseeker::WALL_BOUNCE_UP_FRAC)
                        + Vec3A::Z * heatseeker::WALL_BOUNCE_UP_FRAC;
                    let bounce_impulse =
                        bounce_dir * ball_vel.length() * heatseeker::WALL_BOUNCE_FORCE_SCALE;
                    rb.add_impulse(Impulse::Linear(bounce_impulse * UU_TO_BT), false, false);
                }
            }
            GameMode::Snowday if !self.ground_stick_applied => {
                let force = -normal * snowday::PUCK_GROUND_STICK_FORCE * TICK_TIME;
                rb.add_impulse(Impulse::Linear(force), true, true);
                self.ground_stick_applied = true;
            }
            _ => {}
        }
    }

    pub(crate) fn on_dropshot_tile_collision(
        &mut self,
        tile_states: &mut TileStates,
        tile_total_index: usize,
        tick_count: u64,
    ) {
        let team_idx = tile_total_index / dropshot::NUM_TILES_PER_TEAM;
        let tile_idx = tile_total_index % dropshot::NUM_TILES_PER_TEAM;
        let tile_state = tile_states.states[team_idx][tile_idx];

        // No one has touched the ball yet
        if self.state.ds_info.y_target_dir == 0 {
            return;
        }

        // This should be possible in rare circumstances where two tiles are hit simultaneously
        if tile_state == TileDamageState::Broken {
            return;
        }

        if let Some(last_damage_tick) = self.state.ds_info.last_damage_tick {
            let time_since_damage = (tick_count - last_damage_tick) as f32 * consts::TICK_TIME;
            if time_since_damage <= dropshot::MIN_DAMAGE_INTERVAL {
                return; // Hasn't been long enough since we last damaged
            }
        }

        if self.state.phys.vel.z > -dropshot::MIN_DOWNWARD_SPEED_TO_DAMAGE {
            return; // Not going fast enough downward
        }

        let tile_pos = get_tile_pos(
            Team::try_from(u8::try_from(team_idx).unwrap()).unwrap(),
            tile_idx,
        );

        if tile_pos.y.signum() != f32::from(self.state.ds_info.y_target_dir) {
            return; // Wrong side of the arena
        }

        // All checks passed, break the tile(s)
        let indices_to_break = match self.state.ds_info.charge_level {
            3 => get_neighbor_indices_2(tile_idx),
            2 => get_neighbor_indices_1(tile_idx),
            _ => &[tile_idx],
        };
        for &i in indices_to_break {
            let prev_state = tile_states.states[team_idx][i];
            tile_states.states[team_idx][i] = match prev_state {
                TileDamageState::Full => TileDamageState::Damaged,
                TileDamageState::Damaged => TileDamageState::Broken,
                TileDamageState::Broken => continue, // Already broken, skip
            }
        }

        self.state.ds_info.last_damage_tick = Some(tick_count);
        self.state.ds_info.accumulated_hit_force = 0.0;
        self.state.ds_info.charge_level = 1;
        self.state.ds_info.y_target_dir = 0;
    }
}
