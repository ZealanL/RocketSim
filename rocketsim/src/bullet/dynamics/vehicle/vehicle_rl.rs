//! Wheel raycast update and chassis impulse phases.

mod steering;

use std::array::from_fn;

use glam::{Affine3A, Vec3A};

use super::{
    NUM_WHEELS,
    raycaster::{VehicleRaycaster, VehicleRaycasterResult},
    wheel_info::{FrictionCurveInput, WheelInfo, apply_wheel_impulse},
};
use crate::{
    RaycastHitInfo,
    bullet::{
        collision::broadphase::CollisionFilterGroups,
        dynamics::{discrete_dynamics_world::DiscreteDynamicsWorld, rigid_body::RigidBody},
    },
    consts::BT_TO_UU,
    sim::UserInfoType,
};

#[derive(Clone, Copy)]
pub struct VehicleRL {
    raycaster: VehicleRaycaster,
    chassis_body_idx: usize,
    pub wheels: [WheelInfo; NUM_WHEELS],
}

impl VehicleRL {
    pub const fn new(
        chassis_body_idx: usize,
        wheels: [WheelInfo; NUM_WHEELS],
        min_hit_dist_sq: f32,
    ) -> Self {
        Self {
            raycaster: VehicleRaycaster::new(
                CollisionFilterGroups::DropshotFloor as u8,
                min_hit_dist_sq,
            ),
            chassis_body_idx,
            wheels,
        }
    }

    pub(crate) fn remove_body(&mut self, body_idx: usize) {
        debug_assert_ne!(self.chassis_body_idx, body_idx);
        if self.chassis_body_idx > body_idx {
            self.chassis_body_idx -= 1;
        }
        for wheel in &mut self.wheels {
            if let Some(info) = &mut wheel.raycast_info {
                if info.ground_body_idx == body_idx {
                    wheel.reset_wheel_suspension();
                } else if info.ground_body_idx > body_idx {
                    info.ground_body_idx -= 1;
                }
            }
        }
    }

    /// Reset transient wheel contacts for planning reuse. Keeps config.
    pub(crate) fn reset_transient_contacts(&mut self) {
        for wheel in &mut self.wheels {
            wheel.raycast_info = None;
            wheel.hard_point = Vec3A::ZERO;
            wheel.axle_dir = Vec3A::ZERO;
            wheel.engine_force = 0.0;
            wheel.brake = 0.0;
            wheel.steer_angle = 0.0;
            wheel.vel_at_contact_point = Vec3A::ZERO;
            wheel.lat_friction = 1.0;
            wheel.long_friction = 1.0;
            wheel.extra_pushback = 0.0;
            // Keep chassis_connection_point_cs, suspension_rest_length_1,
            // wheels_radius, suspension_force_scale, real_ray_length.
        }
    }

    pub fn get_upwards_dir_from_wheel_contacts(&self, cb: &RigidBody) -> Vec3A {
        let mut sum_contact_dir = Vec3A::ZERO;
        for wheel in &self.wheels {
            if let Some(raycast_info) = wheel.raycast_info.as_ref()
                && raycast_info.is_in_contact_with_world
            {
                sum_contact_dir += raycast_info.contact_normal;
            }
        }

        sum_contact_dir
            .try_normalize()
            .unwrap_or_else(|| cb.get_up_vector())
    }

    /// Query wheel contacts without changing wheel state.
    #[must_use]
    pub(crate) fn query_wheel_contacts(
        &self,
        world: &DiscreteDynamicsWorld,
        chassis: &RigidBody,
    ) -> [Option<RaycastHitInfo>; NUM_WHEELS] {
        let chassis_trans = *chassis.get_world_trans();
        let mut sources = [Vec3A::ZERO; NUM_WHEELS];
        let mut targets = [Vec3A::ZERO; NUM_WHEELS];
        for (i, wheel) in self.wheels.iter().enumerate() {
            let source = chassis_trans.transform_point3a(wheel.chassis_connection_point_cs);
            sources[i] = source;
            targets[i] = source - chassis_trans.matrix3.z_axis * wheel.real_ray_length;
        }

        let hits = self.raycaster.cast_rays(world, &sources, &targets, chassis);
        from_fn(|i| {
            hits[i].map(|info| RaycastHitInfo {
                hit_point: info.hit_point_in_world * BT_TO_UU,
                hit_normal: info.hit_normal_in_world,
                hit_fraction: (sources[i] - info.hit_point_in_world).length()
                    / self.wheels[i].real_ray_length,
                user_info: info.rigid_body.user_idx,
            })
        })
    }

    /// Refresh wheel raycast records for the sticky gate.
    #[must_use]
    pub(crate) fn refresh_wheel_contacts(
        &mut self,
        collision_world: &DiscreteDynamicsWorld,
        chassis: &RigidBody,
        time_step: f32,
    ) -> bool {
        let chassis_trans = *chassis.get_world_trans();
        let mut sources = [Vec3A::ZERO; NUM_WHEELS];
        let mut targets = [Vec3A::ZERO; NUM_WHEELS];
        for (i, wheel) in self.wheels.iter_mut().enumerate() {
            (sources[i], targets[i]) = wheel.prepare_for_raycast(&chassis_trans);
        }

        let ray_results = self
            .raycaster
            .cast_rays(collision_world, &sources, &targets, chassis);

        let mut front_axle_cache: Option<(f32, Vec3A)> = None;
        for (i, wheel) in self.wheels.iter_mut().enumerate() {
            let front = i < 2;
            if let Some(ray_result) = ray_results[i] {
                let steer_angle = wheel.steer_angle;
                let axle_dir = if front {
                    match front_axle_cache {
                        Some((cached_angle, cached_axle)) if cached_angle == steer_angle => {
                            cached_axle
                        }
                        _ => {
                            let axle = steering::steered_right_column(
                                chassis_trans.matrix3.z_axis,
                                chassis_trans.matrix3.y_axis,
                                steer_angle,
                            );
                            front_axle_cache = Some((steer_angle, axle));
                            axle
                        }
                    }
                } else {
                    chassis_trans.matrix3.y_axis
                };

                wheel.apply_ray_cast(
                    chassis,
                    &chassis_trans,
                    axle_dir,
                    ray_result,
                    time_step,
                    front,
                );
            } else {
                wheel.reset_wheel_suspension();
            }
        }

        self.wheels.iter().any(|wheel| {
            wheel
                .raycast_info
                .as_ref()
                .is_some_and(|info| info.is_in_contact_with_world)
        })
    }

    pub const fn get_num_wheels(&self) -> usize {
        self.wheels.len()
    }

    /// Number of wheels whose last raycast hit a world body.
    pub(crate) fn num_world_contacts(&self) -> usize {
        self.wheels
            .iter()
            .filter(|wheel| {
                wheel
                    .raycast_info
                    .as_ref()
                    .is_some_and(|info| info.is_in_contact_with_world)
            })
            .count()
    }

    /// Apply victim impulses before the next wheel reads the victim velocity.
    /// Keep chassis suspension and friction deferred.
    ///
    /// The car-victim pushback comes first. The non-world ground stick comes
    /// second. World-body pushback is a separate write. The order changes the
    /// two adds into the victim velocity, so keep this order.
    fn apply_single_wheel_dynamic_effects(
        wheel: &WheelInfo,
        collision_world: &mut DiscreteDynamicsWorld,
    ) {
        let Some(info) = wheel.raycast_info.as_ref() else {
            return;
        };

        let car_pushback = wheel.extra_pushback > 0.0;
        let ground_stick = !info.is_in_contact_with_world;
        if !car_pushback && !ground_stick {
            return;
        }

        // Both impulses act on the same body pose, so they share the offset.
        let victim = &mut collision_world.bodies_mut()[info.ground_body_idx];
        let applies_pushback = car_pushback && victim.user_idx == UserInfoType::Car;
        if !applies_pushback && !ground_stick {
            return;
        }

        let victim_offset = info.contact_point - victim.get_world_trans().translation;

        if applies_pushback {
            let full_pushback = wheel.extra_pushback * NUM_WHEELS as f32;
            apply_wheel_impulse(victim, -info.contact_normal * full_pushback, victim_offset);
        }

        // The ground-stick vector is the inverted contact normal for a
        // non-world hit. Derive it here so the wheel record does not store a copy.
        if ground_stick {
            apply_wheel_impulse(victim, -info.contact_normal, victim_offset);
        }
    }

    pub fn update(
        &mut self,
        collision_world: &mut DiscreteDynamicsWorld,
        time_step: f32,
        handbrake_val: f32,
        real_throttle: f32,
        three_wheels: bool,
    ) {
        let chassis_trans = *collision_world.bodies()[self.chassis_body_idx].get_world_trans();
        let chassis_translation = chassis_trans.translation;
        let friction_scale = collision_world.bodies()[self.chassis_body_idx].get_mass() / 3.0;

        let mut sources = [Vec3A::ZERO; NUM_WHEELS];
        let mut targets = [Vec3A::ZERO; NUM_WHEELS];

        for (i, wheel) in self.wheels.iter_mut().enumerate() {
            (sources[i], targets[i]) = wheel.prepare_for_raycast(&chassis_trans);
        }

        // Copy hit geometry so later wheel resolves can read updated body velocities.
        struct OwnedHit {
            point: Vec3A,
            normal: Vec3A,
            body_idx: usize,
        }
        let owned_hits: [Option<OwnedHit>; NUM_WHEELS] = {
            let chassis = &collision_world.bodies()[self.chassis_body_idx];
            let ray_results =
                self.raycaster
                    .cast_rays(collision_world, &sources, &targets, chassis);
            ray_results.map(|slot| {
                slot.map(|hit| OwnedHit {
                    point: hit.hit_point_in_world,
                    normal: hit.hit_normal_in_world,
                    body_idx: hit.rigid_body_idx,
                })
            })
        };

        // Front wheels normally share one steer angle, so their steered
        // axle is identical. Compute it lazily and reuse it while the
        // steer angle matches (each build needs a sin/cos pair). If a
        // front wheel ever carries a different angle, fall back to its
        // own axle with the original formula.
        let mut front_axle_cache: Option<(f32, Vec3A)> = None;
        let mut contact_offsets = [Vec3A::ZERO; NUM_WHEELS];
        let mut num_wheels_in_contact = 0;
        // Visit the wheels in array order. The side index mapping is mirrored,
        // so array order matches the physical side order. A multi-wheel push
        // then adds in that order.
        for i in 0..NUM_WHEELS {
            let Some(owned) = owned_hits[i].as_ref() else {
                self.wheels[i].reset_wheel_suspension();
                continue;
            };
            let wheel = &mut self.wheels[i];

            // Drop the body borrows before applying this wheel's victim
            // impulses.
            {
                let chassis = &collision_world.bodies()[self.chassis_body_idx];
                let hit_body = &collision_world.bodies()[owned.body_idx];
                num_wheels_in_contact += 1;
                let front = i < 2;
                let steer_angle = wheel.steer_angle;
                let axle_dir = if front {
                    match front_axle_cache {
                        Some((cached_angle, cached_axle)) if cached_angle == steer_angle => {
                            cached_axle
                        }
                        _ => {
                            let axle = steering::steered_right_column(
                                chassis_trans.matrix3.z_axis,
                                chassis_trans.matrix3.y_axis,
                                steer_angle,
                            );
                            front_axle_cache = Some((steer_angle, axle));
                            axle
                        }
                    }
                } else {
                    chassis_trans.matrix3.y_axis
                };

                let ray_result = VehicleRaycasterResult {
                    hit_point_in_world: owned.point,
                    hit_normal_in_world: owned.normal,
                    rigid_body_idx: owned.body_idx,
                    rigid_body: hit_body,
                };
                contact_offsets[i] = wheel.apply_ray_cast(
                    chassis,
                    &chassis_trans,
                    axle_dir,
                    ray_result,
                    time_step,
                    front,
                );

                let is_dynamic_hit = !hit_body.is_static_obj();
                wheel.refresh_friction_curves(
                    chassis,
                    FrictionCurveInput {
                        chassis_translation,
                        contact_normal: owned.normal,
                        handbrake_val,
                        real_throttle,
                        three_wheels,
                        is_dynamic_hit,
                    },
                );
            }
            Self::apply_single_wheel_dynamic_effects(&self.wheels[i], collision_world);
        }

        if num_wheels_in_contact < 3 {
            for wheel in &mut self.wheels {
                wheel.engine_force /= 4.0;
            }
        }

        if num_wheels_in_contact == 0 {
            return;
        }

        let chassis = &mut collision_world.bodies_mut()[self.chassis_body_idx];
        Self::apply_wheel_impulses(
            chassis,
            &mut self.wheels,
            &chassis_trans,
            &contact_offsets,
            time_step,
            friction_scale,
            three_wheels,
        );
    }

    /// Apply the wheel suspension and friction impulses to the chassis.
    ///
    /// Apply all suspension impulses first. Calculate all friction impulses
    /// from that chassis state before applying any of them. Visit the wheels
    /// in array order to preserve the floating-point sum.
    ///
    /// `contact_offsets` holds the contact point offset from the chassis
    /// translation for each wheel.
    fn apply_wheel_impulses(
        chassis: &mut RigidBody,
        wheels: &mut [WheelInfo; NUM_WHEELS],
        chassis_trans: &Affine3A,
        contact_offsets: &[Vec3A; NUM_WHEELS],
        time_step: f32,
        friction_scale: f32,
        three_wheels: bool,
    ) {
        for (wheel, &contact_offset) in wheels.iter_mut().zip(contact_offsets) {
            wheel.update_suspension(chassis, contact_offset, time_step);
        }

        let dt_scale = time_step * friction_scale;
        for (wheel, &contact_offset) in wheels.iter_mut().zip(contact_offsets) {
            wheel.update_friction_impulse(chassis, contact_offset, time_step, dt_scale);
        }

        for (wheel, &contact_offset) in wheels.iter().zip(contact_offsets) {
            wheel.apply_friction_impulses(chassis, chassis_trans, contact_offset, three_wheels);
        }
    }
}
