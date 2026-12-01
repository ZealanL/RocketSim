use glam::Vec3A;

#[inline]
pub fn integrate_trans_no_rot(cur_trans: &mut Vec3A, lin_vel: Vec3A, time_step: f32) {
    *cur_trans += lin_vel * time_step;
}
