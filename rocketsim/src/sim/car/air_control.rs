//! Air control torque for an airborne car.
//!
//! Air control adds a control torque and a damping torque. Both torques are
//! world vectors in torque units. A rigid body turns a torque into an angular
//! velocity delta through the world inertia tensor and the world inverse
//! inertia tensor. Keep both conversions. Skipping them changes the low bits
//! of the angular velocity.

use std::f32::consts::PI;

use glam::{Mat3A, Vec3A};

use crate::{
    bullet::dynamics::rigid_body::{Impulse, RigidBody},
    consts::TICK_TIME,
    sim::consts::car::air_control as coefficients,
};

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

/// Add the air control and damping torque to an airborne body.
///
/// `ang_vel` is the quantized angular velocity at tick start. `inputs` holds
/// the quantized pitch, yaw, and roll commands. A zero `pitch_scale` removes
/// the pitch command.
///
/// The body keeps its world inverse inertia tensor. This function does not
/// rebuild the tensor from the body geometry.
pub(crate) fn apply(
    body: &mut RigidBody,
    axes: BodyAxes,
    ang_vel: Vec3A,
    inputs: Vec3A,
    pitch_scale: f32,
) {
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

    let gate = Vec3A::splat(TORQUE_GATE);
    let apply_control = control.abs().cmpge(gate).any();
    let apply_damping = damping.abs().cmpge(gate).any();

    if !apply_control && !apply_damping {
        return;
    }

    // Convert each torque to body torque units, then back to an angular
    // velocity delta. Keep the two conversions separate. Summing the torques
    // before the first conversion changes the rounding.
    let inverse_inertia = body.inv_inertia_tensor_world;
    let inertia = world_inertia_columns(inverse_inertia);

    let mut torque = Vec3A::ZERO;
    if apply_control {
        torque += inertia * control;
    }

    if apply_damping {
        torque += inertia * damping;
    }

    let angular_delta = inverse_inertia * torque * TICK_TIME;

    body.add_impulse(Impulse::Angular(angular_delta), false, true);
}

/// Return the columns of the world inertia tensor.
///
/// `inverse_inertia` is the world inverse inertia tensor in column-major
/// storage. Each stored column holds one row of the tensor in the torque-path
/// order. A zero determinant gives zero columns.
fn world_inertia_columns(inverse_inertia: Mat3A) -> Mat3A {
    let a = inverse_inertia.x_axis;
    let b = inverse_inertia.y_axis;
    let c = inverse_inertia.z_axis;

    let a_yzx = Vec3A::new(a.y, a.z, a.x);
    let a_zxy = Vec3A::new(a.z, a.x, a.y);
    let b_yzx = Vec3A::new(b.y, b.z, b.x);
    let b_zxy = Vec3A::new(b.z, b.x, b.y);
    let c_yzx = Vec3A::new(c.y, c.z, c.x);
    let c_zxy = Vec3A::new(c.z, c.x, c.y);

    let x0 = b_yzx * c_zxy - b_zxy * c_yzx;
    let x1 = c_yzx * a_zxy - c_zxy * a_yzx;
    let x2 = a_yzx * b_zxy - a_zxy * b_yzx;

    let p = a * x0;
    let det = (p.x + p.y) + p.z;
    let scale = if det != 0.0 { 1.0 / det } else { 0.0 };

    Mat3A::from_cols(x0 * scale, x1 * scale, x2 * scale)
}
