use glam::Vec3A;

use super::Arena;

/// Combine per-world-object contact normal sums into the world-contact normal.
///
/// Add the raw object sums before normalizing. Returns `None` when the total
/// is too small to specify a direction.
fn combine_world_contact_normal_sums(sums: impl IntoIterator<Item = Vec3A>) -> Option<Vec3A> {
    const MIN_LEN_SQ: f32 = 1e-8;
    let total = sums.into_iter().fold(Vec3A::ZERO, |total, sum| total + sum);
    let len_sq = total.length_squared();
    (len_sq >= MIN_LEN_SQ).then(|| total * len_sq.sqrt().recip())
}

impl Arena {
    /// Normalize the sum of a car's world-contact normals for this tick.
    /// Keep the last contact normal when the sum has no usable direction.
    pub(super) fn update_world_contact_normal(&mut self) {
        let car_count = self.cars.len();
        for car_idx in 0..car_count {
            let combined = combine_world_contact_normal_sums(
                self.contact_tracker
                    .world_contact_normal_groups()
                    .iter()
                    .filter(|group| group.car_idx == car_idx)
                    .map(|group| group.sum),
            );
            if let Some(normal) = combined {
                self.cars[car_idx].state.cache.world_contact_normal = Some(normal);
                self.cars[car_idx].state.cache.world_contact_normal_last = Some(normal);
            }
        }
    }
}
