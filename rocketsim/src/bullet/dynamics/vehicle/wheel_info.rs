use glam::{Affine3A, Vec3A};

use super::{NUM_WHEELS, raycaster::VehicleRaycasterResult};
use crate::{
    bullet::{
        dynamics::{
            constraint_solver::contact_constraint::{
                resolve_single_bilateral_fake_ground_at_offset, resolve_single_collision,
            },
            rigid_body::RigidBody,
        },
        linear_math::cross_unfused,
    },
    consts::{BT_TO_UU, UU_TO_BT, bullet_vehicle, curves},
    sim::UserInfoType,
};

/// Apply a wheel impulse at a world point.
///
/// Apply the world inverse inertia in row order to preserve the rounding of
/// the angular impulse.
#[inline]
pub(super) fn apply_wheel_impulse(cb: &mut RigidBody, impulse: Vec3A, rel_pos: Vec3A) {
    cb.lin_vel += impulse * cb.inv_mass;
    let torque = cross_unfused(rel_pos, impulse);
    cb.ang_vel += cb.apply_inverse_inertia_world_bt(torque);
}

/// Effective inverse mass along `normal` at `rel`.
///
/// Uses the column-dot order and rows built from the inertia basis. The
/// stored world tensor is not exactly symmetric in `f32`.
fn impulse_denominator_column(body: &RigidBody, rel: Vec3A, normal: Vec3A) -> f32 {
    let torque_axis = cross_unfused(rel, normal);
    let angular = body.world_inverse_inertia_from_basis() * torque_axis;

    body.inv_mass + normal.dot(cross_unfused(angular, rel))
}

/// Pushback magnitude for a wheel that rests on another car.
#[allow(clippy::too_many_arguments)]
fn car_car_wheel_pushback(
    chassis: &RigidBody,
    chassis_rel: Vec3A,
    chassis_vel_at_contact: Vec3A,
    other: &RigidBody,
    contact_point: Vec3A,
    normal: Vec3A,
    distance: f32,
) -> f32 {
    let other_rel = contact_point - other.get_world_trans().translation;
    let other_vel_at_contact = other.get_vel_in_local_point(other_rel);
    let rel_vel = normal.dot(chassis_vel_at_contact - other_vel_at_contact);

    let denom = impulse_denominator_column(chassis, chassis_rel, normal)
        + impulse_denominator_column(other, other_rel, normal);
    if denom <= 0.0 {
        return 0.0;
    }

    let inv_denom = 1.0 / denom;
    let step = bullet_vehicle::WHEEL_CAR_PUSHBACK_STEP;
    let error_reduction = bullet_vehicle::WHEEL_CAR_PUSHBACK_ERROR_REDUCTION;
    let penetration_impulse = (error_reduction * -distance / step) * inv_denom;
    let velocity_impulse = -rel_vel * inv_denom;
    let magnitude = penetration_impulse + velocity_impulse;
    if magnitude > 0.0 { magnitude } else { 0.0 }
}

#[derive(Clone, Copy)]
pub struct RaycastInfo {
    pub contact_normal: Vec3A,
    pub contact_point: Vec3A,
    pub ground_body_idx: usize,
    pub suspension_length: f32,
    pub impulse: Vec3A,
    pub is_in_contact_with_world: bool,
    pub clipped_inv_contact_dot_suspension: f32,
    pub suspension_relative_vel: f32,
}

#[derive(Clone, Copy)]
pub struct FrictionCurveInput {
    pub chassis_translation: Vec3A,
    pub contact_normal: Vec3A,
    pub handbrake_val: f32,
    pub real_throttle: f32,
    pub three_wheels: bool,
    pub is_dynamic_hit: bool,
}

#[derive(Clone, Copy)]
pub struct WheelInfo {
    pub raycast_info: Option<RaycastInfo>,
    pub hard_point: Vec3A,
    pub axle_dir: Vec3A,
    pub chassis_connection_point_cs: Vec3A,
    pub suspension_rest_length_1: f32,
    pub wheels_radius: f32,
    pub engine_force: f32,
    pub brake: f32,
    pub steer_angle: f32,
    pub vel_at_contact_point: Vec3A,
    pub lat_friction: f32,
    pub long_friction: f32,
    pub suspension_force_scale: f32,
    pub extra_pushback: f32,
    pub real_ray_length: f32,
}

impl WheelInfo {
    pub const DEFAULT: Self = Self {
        raycast_info: None,
        hard_point: Vec3A::ZERO,
        axle_dir: Vec3A::ZERO,
        chassis_connection_point_cs: Vec3A::ZERO,
        suspension_rest_length_1: 0.0,
        wheels_radius: 0.0,
        engine_force: 0.0,
        brake: 0.0,
        steer_angle: 0.0,
        vel_at_contact_point: Vec3A::ZERO,
        lat_friction: 1.0,
        long_friction: 1.0,
        suspension_force_scale: 1.0,
        extra_pushback: 0.0,
        real_ray_length: 0.0,
    };

    pub const fn set_params(
        &mut self,
        chassis_connection_cs: Vec3A,
        suspension_rest_length: f32,
        wheel_radius: f32,
        suspsension_force_scale: f32,
    ) {
        self.chassis_connection_point_cs = chassis_connection_cs;
        self.suspension_rest_length_1 = suspension_rest_length;
        self.wheels_radius = wheel_radius;
        self.suspension_force_scale = suspsension_force_scale;

        let suspension_travel = bullet_vehicle::MAX_SUSPENSION_TRAVEL * UU_TO_BT;
        self.real_ray_length =
            (self.suspension_rest_length_1 + self.wheels_radius) + suspension_travel;
    }

    pub fn prepare_for_raycast(&mut self, chassis_trans: &Affine3A) -> (Vec3A, Vec3A) {
        self.hard_point = chassis_trans.transform_point3a(self.chassis_connection_point_cs);
        let target = self.hard_point - (chassis_trans.matrix3.z_axis * self.real_ray_length);

        (self.hard_point, target)
    }

    pub fn reset_wheel_suspension(&mut self) {
        self.extra_pushback = 0.0;
        self.raycast_info = None;
    }

    /// Apply one wheel ray result to this wheel.
    ///
    /// Returns the contact point offset from the chassis translation. Reuse it
    /// for the suspension and friction impulses in the same tick.
    pub fn apply_ray_cast(
        &mut self,
        chassis: &RigidBody,
        chassis_trans: &Affine3A,
        front_axle_dir: Vec3A,
        ray_results: VehicleRaycasterResult,
        time_step: f32,
        front: bool,
    ) -> Vec3A {
        let contact_point = ray_results.hit_point_in_world;
        let contact_normal = ray_results.hit_normal_in_world;
        let is_in_contact_with_world = ray_results.rigid_body.is_static_obj();

        // `front_axle_dir` is the cached steered axle shared by front
        // wheels with equal steer angles; wheels with a different angle
        // get their own axle from the caller.
        self.axle_dir = if front {
            front_axle_dir
        } else {
            chassis_trans.matrix3.y_axis
        };

        let up = chassis_trans.matrix3.z_axis;
        let wheel_trace_len_sq = (self.hard_point - contact_point).dot(up);

        let suspension_travel = bullet_vehicle::MAX_SUSPENSION_TRAVEL * UU_TO_BT;
        let max_suspension_len = self.suspension_rest_length_1 + suspension_travel;

        let contact_offset = contact_point - chassis_trans.translation;
        self.vel_at_contact_point = chassis.get_vel_in_local_point(contact_offset);

        let proj_vel = contact_normal.dot(self.vel_at_contact_point);
        let denom = contact_normal.dot(up);

        let (suspension_relative_vel, clipped_inv_contact_dot_suspension) = if denom > 0.1 {
            let inv = 1.0 / denom;
            (proj_vel * inv, inv)
        } else {
            (0.0, 10.0)
        };

        let suspension_length = (wheel_trace_len_sq - self.wheels_radius).min(max_suspension_len);

        self.extra_pushback = 0.0;
        let is_car_hit = ray_results.rigid_body.user_idx == UserInfoType::Car;
        if is_in_contact_with_world || is_car_hit {
            let ray_pushback_thresh = self.suspension_rest_length_1 + self.wheels_radius
                - bullet_vehicle::SUSPENSION_SUBTRACTION;
            if wheel_trace_len_sq < ray_pushback_thresh {
                let wheel_trace_dist_delta = wheel_trace_len_sq - ray_pushback_thresh;

                // A car-car wheel pushback uses the transposed inverse inertia
                // in its denominator. Keep the separate path and arithmetic.
                let collision_result = if is_car_hit {
                    car_car_wheel_pushback(
                        chassis,
                        contact_offset,
                        self.vel_at_contact_point,
                        ray_results.rigid_body,
                        contact_point,
                        contact_normal,
                        wheel_trace_dist_delta,
                    )
                } else {
                    resolve_single_collision(
                        chassis,
                        contact_offset,
                        self.vel_at_contact_point,
                        ray_results.rigid_body,
                        (contact_point, contact_normal),
                        time_step,
                        wheel_trace_dist_delta,
                    )
                };

                self.extra_pushback = collision_result / NUM_WHEELS as f32;
            }
        }

        self.raycast_info = Some(RaycastInfo {
            contact_normal,
            contact_point,
            ground_body_idx: ray_results.rigid_body_idx,
            suspension_length,
            impulse: Vec3A::ZERO,
            is_in_contact_with_world,
            clipped_inv_contact_dot_suspension,
            suspension_relative_vel,
        });

        contact_offset
    }

    pub fn refresh_friction_curves(&mut self, chassis: &RigidBody, input: FrictionCurveInput) {
        let lat_dir = self.axle_dir;
        let long_dir = cross_unfused(lat_dir, input.contact_normal);
        let wheel_delta = self.hard_point - input.chassis_translation;
        let cross_vec = (cross_unfused(chassis.ang_vel, wheel_delta) + chassis.lin_vel) * BT_TO_UU;
        let base_friction = cross_vec.dot(lat_dir).abs();
        let friction_curve_input = if base_friction > 5.0 {
            base_friction / (cross_vec.dot(long_dir).abs() + base_friction)
        } else {
            0.0
        };

        let mut lat_friction = if input.three_wheels {
            curves::LAT_FRICTION_THREEWHEEL
        } else {
            curves::LAT_FRICTION
        }
        .get_output(friction_curve_input);

        let mut long_friction = 1.0;
        if input.handbrake_val != 0.0 {
            lat_friction *= 1.0
                + (curves::HANDBRAKE_LAT_FRICTION_FACTOR.get_output(friction_curve_input) - 1.0)
                    * input.handbrake_val;
            long_friction *= 1.0
                + (curves::HANDBRAKE_LONG_FRICTION_FACTOR.get_output(friction_curve_input) - 1.0)
                    * input.handbrake_val;
        }

        if input.real_throttle == 0.0 || input.is_dynamic_hit {
            let non_sticky_scale =
                curves::NON_STICKY_FRICTION_FACTOR.get_output(input.contact_normal.z);
            lat_friction *= non_sticky_scale;
            long_friction *= non_sticky_scale;
        }

        self.lat_friction = lat_friction;
        self.long_friction = long_friction;
    }

    /// Build the world-space friction impulse for one wheel.
    ///
    /// `dt_scale` is the time step multiplied by the friction scale. The result
    /// includes it. `apply_friction_impulses` adds it to the chassis.
    pub fn calc_friction_impulses(
        &mut self,
        chassis: &RigidBody,
        contact_normal: Vec3A,
        contact_offset: Vec3A,
        time_step: f32,
        dt_scale: f32,
    ) -> Vec3A {
        let axle_dir = self.axle_dir;

        let forward_dir = cross_unfused(contact_normal, axle_dir).normalize_or_zero();

        // Lateral friction resolves against a fixed ground body, not the
        // body that the wheel ray hit.
        let side_impulse =
            resolve_single_bilateral_fake_ground_at_offset(chassis, contact_offset, axle_dir);

        let rolling_friction = if self.engine_force == 0.0 {
            if self.brake == 0.0 {
                0.0
            } else {
                const ROLLING_FRICTION_SCALE: f32 = 113.73963;

                let contact_vel = self.vel_at_contact_point;
                let mut rel_vel = contact_vel.dot(forward_dir);

                if time_step > 1.0 / 80.0 {
                    let threshold = 0.8 - (1.0 / (time_step * 150.0));
                    if rel_vel.abs() < threshold {
                        rel_vel = 0.0;
                    }
                }

                (-rel_vel * ROLLING_FRICTION_SCALE).clamp(-self.brake, self.brake) * dt_scale
            }
        } else {
            -self.engine_force * time_step
        };

        let roll = rolling_friction * self.long_friction;
        let side = (side_impulse * dt_scale) * self.lat_friction;
        forward_dir * roll + axle_dir * side
    }

    pub fn update_friction_impulse(
        &mut self,
        chassis: &RigidBody,
        contact_offset: Vec3A,
        time_step: f32,
        dt_scale: f32,
    ) {
        let Some(raycast_info) = self.raycast_info.as_ref() else {
            return;
        };

        let contact_normal = raycast_info.contact_normal;
        let impulse = self.calc_friction_impulses(
            chassis,
            contact_normal,
            contact_offset,
            time_step,
            dt_scale,
        );

        if let Some(raycast_info) = self.raycast_info.as_mut() {
            raycast_info.impulse = impulse;
        }
    }

    /// Add this wheel's suspension impulse to the chassis.
    ///
    /// `contact_offset` is the contact point minus the chassis translation.
    pub fn update_suspension(
        &mut self,
        cb: &mut RigidBody,
        contact_offset: Vec3A,
        delta_time: f32,
    ) {
        let Some(raycast_info) = self.raycast_info.as_ref() else {
            return;
        };

        let force = (self.suspension_rest_length_1 - raycast_info.suspension_length)
            * bullet_vehicle::SUSPENSION_STIFFNESS
            * raycast_info.clipped_inv_contact_dot_suspension;

        let damping_vel_scale = if raycast_info.suspension_relative_vel < 0.0 {
            bullet_vehicle::WHEELS_DAMPING_COMPRESSION
        } else {
            bullet_vehicle::WHEELS_DAMPING_RELAXATION
        };

        let mut wheels_suspension_force =
            force - (damping_vel_scale * raycast_info.suspension_relative_vel);
        wheels_suspension_force *= self.suspension_force_scale;
        if wheels_suspension_force <= 0.0 {
            return;
        }
        let base_force_scale = wheels_suspension_force * delta_time + self.extra_pushback;

        let force = raycast_info.contact_normal * base_force_scale;
        apply_wheel_impulse(cb, force, contact_offset);
    }

    /// Apply the cached friction impulse to the chassis.
    ///
    /// The cached value already includes the time step and friction scale.
    /// This method adds it at the contact lever arm. In three-wheel mode it
    /// moves the lever arm 4 uu down the suspension axis. A zero impulse is
    /// skipped because a vector add would change a signed zero in the chassis
    /// velocity.
    ///
    /// `contact_offset` is the contact point minus the chassis translation.
    pub fn apply_friction_impulses(
        &self,
        cb: &mut RigidBody,
        chassis_trans: &Affine3A,
        contact_offset: Vec3A,
        three_wheels: bool,
    ) {
        let Some(raycast_info) = self.raycast_info.as_ref() else {
            return;
        };

        let impulse = raycast_info.impulse;
        if (impulse.x * impulse.x + impulse.y * impulse.y) + impulse.z * impulse.z == 0.0 {
            return;
        }

        let up = chassis_trans.matrix3.z_axis;
        let contact_up_dot = up.dot(contact_offset);
        let mut wheel_rel_pos = contact_offset - up * contact_up_dot;
        if three_wheels {
            wheel_rel_pos -= up * (4.0 * UU_TO_BT);
        }

        apply_wheel_impulse(cb, raycast_info.impulse, wheel_rel_pos);
    }
}
