use glam::Vec3A;

use super::contact_solver_info;
use crate::bullet::dynamics::rigid_body::RigidBody;

pub fn resolve_single_collision(
    body1: &RigidBody,
    body2: &RigidBody,
    contact_pos_world: Vec3A,
    contact_normal_on_b: Vec3A,
    time_step: f32,
    distance: f32,
) -> f32 {
    let rel_pos1 = contact_pos_world - body1.get_world_trans().translation;
    let rel_pos2 = contact_pos_world - body2.get_world_trans().translation;

    let vel1 = body1.get_vel_in_local_point(rel_pos1);
    let vel2 = body2.get_vel_in_local_point(rel_pos2);
    let vel = vel1 - vel2;
    let rel_vel = contact_normal_on_b.dot(vel);

    let positional_error = contact_solver_info::WHEEL_PUSHBACK_ERP * -distance / time_step;
    let vel_error = -rel_vel;

    let denom0 = body1.compute_impulse_denominator(contact_pos_world, contact_normal_on_b);
    let denom1 = body2.compute_impulse_denominator(contact_pos_world, contact_normal_on_b);
    let jac_diag_ab_inv = 1.0 / (denom0 + denom1);

    let penetration_impulse = positional_error * jac_diag_ab_inv;
    let vel_impulse = vel_error * jac_diag_ab_inv;

    let normal_impulse = penetration_impulse + vel_impulse;
    normal_impulse.max(0.0)
}

pub fn resolve_single_bilateral_fake_ground(body1: &RigidBody, pos: Vec3A, normal: Vec3A) -> f32 {
    const CONTACT_DAMPING: f32 = -0.2;

    let trans = body1.get_world_trans();
    let rel = pos - trans.translation;
    let lin = body1.lin_vel;
    let ang = body1.ang_vel;

    // Keep the cross products unfused even on FMA targets.
    let ang_cross_rel = Vec3A::new(
        ang.y * rel.z - ang.z * rel.y,
        ang.z * rel.x - ang.x * rel.z,
        ang.x * rel.y - ang.y * rel.x,
    );

    let rel_cross_normal = Vec3A::new(
        rel.y * normal.z - rel.z * normal.y,
        rel.z * normal.x - rel.x * normal.z,
        rel.x * normal.y - rel.y * normal.x,
    );

    let vel = lin + ang_cross_rel;

    let aj = trans.matrix3.transpose_mul_vec3a(rel_cross_normal);
    let weighted = (body1.inv_inertia_local * aj) * aj;
    let a_diag = body1.inv_mass + ((weighted.x + weighted.y) + weighted.z);

    let out_rel_vel = normal.dot(vel);

    (CONTACT_DAMPING * out_rel_vel) * (1.0 / a_diag)
}
