//! Air control torque for an airborne car.
//!
//! Air control adds a control torque and a damping torque. Both torques are
//! world vectors in torque units. A rigid body turns a torque into an angular
//! velocity delta through the world inertia tensor and the world inverse
//! inertia tensor. Keep both conversions. Skipping them changes the low bits
//! of the angular velocity.

use std::f32::consts::PI;

use glam::Vec3A;

use crate::sim::consts::car::air_control as coefficients;

/// Smallest torque component that reaches the body.
const TORQUE_GATE: f32 = 1.0e-4;

/// One rotator unit in radians.
const ROTATOR_TO_RAD: f32 = 2.0 * PI / 65_536.0;

/// World-space body axes. The axes come from the tick-start rotation.
#[derive(Clone, Copy)]
pub(crate) struct BodyAxes {
    pub forward: Vec3A,
    pub right: Vec3A,
    pub up: Vec3A,
}

/// Return the control and damping torques in world coordinates.
///
/// `ang_vel` and `inputs` are the quantized tick-start angular velocity and
/// driver inputs. A zero `pitch_scale` removes the pitch command.
pub(super) fn torques(
    axes: BodyAxes,
    ang_vel: Vec3A,
    inputs: Vec3A,
    pitch_scale: f32,
) -> [Vec3A; 2] {
    let pitch_input = inputs.x * pitch_scale;

    // Control torque in torque units.
    let pitch_torque = (coefficients::TORQUE.x * -pitch_input) * ROTATOR_TO_RAD;
    let yaw_torque = (coefficients::TORQUE.y * inputs.y) * ROTATOR_TO_RAD;
    let roll_torque = (-coefficients::TORQUE.z * inputs.z) * ROTATOR_TO_RAD;

    let control = (((axes.right * pitch_torque + Vec3A::ZERO) + axes.up * yaw_torque)
        + axes.forward * roll_torque)
        * coefficients::TORQUE_UNIT_SCALE;

    // Damping torque in torque units.
    let pitch_damp =
        (1.0 - pitch_input.abs()) * (axes.right.dot(ang_vel) * coefficients::DAMPING_RAD.x);
    let yaw_damp = (1.0 - inputs.y.abs()) * (axes.up.dot(ang_vel) * coefficients::DAMPING_RAD.y);
    let roll_damp = axes.forward.dot(ang_vel) * coefficients::DAMPING_RAD.z;

    let damping = (((Vec3A::ZERO - axes.right * pitch_damp) - axes.up * yaw_damp)
        - axes.forward * roll_damp)
        * coefficients::TORQUE_UNIT_SCALE;

    [control, damping].map(|torque| {
        if torque.abs().cmpge(Vec3A::splat(TORQUE_GATE)).any() {
            torque
        } else {
            Vec3A::ZERO
        }
    })
}
