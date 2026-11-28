//! Three-wheel body torque behavior.
//!
//! The three-wheel preset adds two measured angular effects.
//!
//! * A position-seeded impulse applies when a jump starts and when a
//!   double jump starts. It uses the largest absolute position coordinate as
//!   the seed.
//! * A position-seeded angular acceleration applies while the car is
//!   airborne, has no world contact, and is boosting.
//!
//! Four-wheel cars do not use these paths. The callers gate on
//! [`CarBodyConfig::three_wheels`](super::CarBodyConfig::three_wheels) so the
//! normal car update does no extra work.

use glam::{Mat3A, Quat, Vec3A};

#[cfg(feature = "native-math")]
use crate::shared::ucrt_math::sinf;
use crate::{
    bullet::dynamics::rigid_body::RigidBody,
    consts::{BT_TO_UU, TICK_TIME, car::three_wheel as tuning},
    sim::ue3,
};

/// Sine for the seed. The native math build uses the engine sine form.
#[cfg(feature = "native-math")]
#[inline]
fn seed_sin(x: f32) -> f32 {
    sinf(x)
}

/// Sine for the seed. The default build uses platform math.
#[cfg(not(feature = "native-math"))]
#[inline]
fn seed_sin(x: f32) -> f32 {
    x.sin()
}

/// Largest absolute position coordinate, rounded to 0.01 uu.
///
/// The position is in Bullet units; the seed is in Unreal units.
fn position_seed(pos_bt: Vec3A) -> f32 {
    let p = pos_bt * BT_TO_UU;
    let round = |v: f32| (v * tuning::SEED_SCALE + 0.5).floor() * tuning::SEED_INV_SCALE;

    round(p.x).abs().max(round(p.y).abs()).max(round(p.z).abs())
}

/// Build the position-seeded torque from three frequency and amplitude pairs.
///
/// The pair order is pitch, yaw, roll. Pitch turns about the right axis, yaw
/// about the up axis, and roll about the forward axis.
fn seeded_torque(pos_bt: Vec3A, rot: Quat, [pitch, yaw, roll]: [(f32, f32); 3]) -> Option<Vec3A> {
    let seed = position_seed(pos_bt);
    let (forward, right, up) = ue3::quat_axes(rot);

    let pitch_torque = seed_sin(seed * pitch.0) * pitch.1;
    let yaw_torque = seed_sin(seed * yaw.0) * yaw.1;
    let roll_torque = seed_sin(seed * roll.0) * roll.1;

    // Keep the grouping: the up and right terms combine first.
    let torque = (up * yaw_torque + right * pitch_torque) + forward * roll_torque;

    let significant = torque.x.abs() >= tuning::MIN_TORQUE
        || torque.y.abs() >= tuning::MIN_TORQUE
        || torque.z.abs() >= tuning::MIN_TORQUE;
    significant.then_some(torque)
}

/// Apply the jump-start angular impulse.
///
/// The caller must call this only for a three-wheel body. Run it on a ground
/// jump start and on a double jump that is not a directional flip.
///
/// The world inverse inertia rows use the pre-quantization tick-start basis
/// and the local inverse inertia, like the auto-flip torque path. The torque
/// keeps the inertia round trip.
pub(super) fn apply_jump_torque(rb: &mut RigidBody, tick_start_basis: Mat3A) {
    let Some(torque) = seeded_torque(rb.get_world_pos(), rb.get_world_rot(), tuning::JUMP_TORQUE)
    else {
        return;
    };

    let delta = super::inertia::torque_delta(tick_start_basis, rb.inv_inertia_local, torque);
    rb.ang_vel += delta;
}

/// Apply the airborne boost angular acceleration for one tick.
///
/// The caller must call this only for a three-wheel body, only while it is
/// airborne with no world contact, and only while it is boosting.
pub(super) fn apply_air_torque(rb: &mut RigidBody) {
    let Some(torque) = seeded_torque(
        rb.get_world_pos(),
        rb.get_world_rot(),
        tuning::BOOST_AIR_TORQUE,
    ) else {
        return;
    };

    rb.ang_vel += torque * TICK_TIME;
}
