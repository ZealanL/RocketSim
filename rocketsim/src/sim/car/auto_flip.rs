use std::f64::consts::PI;

use glam::{Mat3A, Vec3A};

use super::{
    base::Car,
    tick::{CarTickConfig, TickRotation},
};
use crate::{
    bullet::dynamics::rigid_body::{Impulse, RigidBody},
    consts::{TICK_TIME, UU_TO_BT, car as car_consts},
    shared::math::atan2f,
    sim::ue3,
};

impl Car {
    /// True when the cached world contact lets the car auto-flip upright.
    ///
    /// The contact must be floor-like. The tick-start body up axis must point
    /// against its normal.
    fn auto_flip_gate(&self, rb: &RigidBody) -> bool {
        let Some(world_contact_normal) = self.state.cache.world_contact_normal else {
            return false;
        };

        if world_contact_normal.z <= car_consts::autoflip::NORM_Z_THRESH {
            return false;
        }

        // The gate uses the tick-start quantized body quaternion, not the
        // cached matrix up axis.
        let tick_start_up = ue3::auto_flip_up(rb.get_world_rot());
        world_contact_normal.dot(tick_start_up) < car_consts::autoflip::UP_DOT_THRESH
    }

    /// Resolve this jump press against auto-flip recovery.
    ///
    /// Returns `(starts, takes_press)`. When `takes_press` is true, the press
    /// cannot start a jump or a double jump.
    pub(super) fn resolve_auto_flip_press(
        &self,
        rb: &RigidBody,
        jump_pressed: bool,
        is_flipping_at_tick_start: bool,
    ) -> (bool, bool) {
        if !jump_pressed || is_flipping_at_tick_start {
            return (false, false);
        }

        let starts = !self.state.is_auto_flipping && self.auto_flip_gate(rb);
        (starts, self.state.is_auto_flipping || starts)
    }

    pub(super) fn update_auto_flip(
        &mut self,
        rb: &mut RigidBody,
        config: &CarTickConfig<'_>,
        rotation: &mut TickRotation,
        starts: bool,
    ) {
        if starts {
            // Calculate roll from the quantized basis columns.
            let rot_mat = self.state.phys.rot_mat;
            let roll = -atan2f(rot_mat.y_axis.z, rot_mat.z_axis.z);
            let abs_roll = roll.abs();

            let flip_time = if self.config.three_wheels() {
                car_consts::autoflip::THREE_WHEEL_TIME
            } else {
                car_consts::autoflip::TIME
            };

            // Calculate the timer in `f64` before narrowing.
            self.state.auto_flip_timer = (f64::from(flip_time) * (f64::from(abs_roll) / PI)) as f32;

            // Map zero roll to the same direction as negative roll.
            self.state.auto_flip_torque_scale = if roll > 0.0 { 1.0 } else { -1.0 };

            self.state.is_auto_flipping = true;

            // Keep the mass conversion and inverse mass scaling separate.
            // Cancelling them changes rounding.
            let up = rotation.axes().up;
            let impulse =
                ((up * -car_consts::autoflip::IMPULSE) * UU_TO_BT) * config.mutators.car_mass;

            rb.add_impulse(Impulse::Linear(impulse * config.inv_mass), false, false);
        }

        if self.state.is_auto_flipping {
            if self.state.auto_flip_timer <= 0.0 {
                self.state.is_auto_flipping = false;
                self.state.auto_flip_timer = 0.0;
            } else {
                let forward = rotation.axes().forward;
                let delta = auto_flip_delta(
                    rb,
                    self.state.cache.tick_start_basis,
                    forward,
                    self.state.auto_flip_torque_scale,
                );
                rb.ang_vel += delta;

                self.state.auto_flip_timer -= TICK_TIME;
            }
        }
    }
}

/// Auto-flip angular delta with the shared local-inertia round trip.
///
/// The world inverse inertia rows use the tick-start basis columns and the
/// local inverse inertia. The torque path keeps the inertia round trip.
fn auto_flip_delta(rb: &RigidBody, basis: Mat3A, forward: Vec3A, scale: f32) -> Vec3A {
    let torque = Vec3A::new(
        (forward.x * car_consts::autoflip::ANG_VEL_DELTA) * scale,
        (forward.y * car_consts::autoflip::ANG_VEL_DELTA) * scale,
        (forward.z * car_consts::autoflip::ANG_VEL_DELTA) * scale,
    );

    super::inertia::torque_delta(basis, rb.inv_inertia_local, torque)
}
