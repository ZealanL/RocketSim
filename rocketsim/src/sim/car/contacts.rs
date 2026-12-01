//! Refresh car contact reports and the wheel-contact gates.

use glam::Vec3A;

use super::base::Car;
use crate::{
    RaycastHitInfo,
    bullet::dynamics::discrete_dynamics_world::DiscreteDynamicsWorld,
    consts::{BT_TO_UU, TICK_TIME},
};

impl Car {
    pub(crate) fn seed_world_wheel_normals(&mut self, normals: [Option<Vec3A>; 4]) {
        let mut sum = Vec3A::ZERO;
        let mut count = 0;
        for normal in normals.into_iter().flatten() {
            assert!(normal.is_finite(), "world wheel normal must be finite");
            sum += normal;
            count += 1;
        }

        self.seeded_world_wheels = Some((sum, count));
        self.refresh_sticky_on_step = false;
    }

    /// Refresh the prior-tick world wheel-contact gate from the current body.
    pub(crate) fn refresh_sticky_gate(&mut self, bullet_world: &DiscreteDynamicsWorld) {
        self.sticky_gate_prev = self.bullet_vehicle.refresh_wheel_contacts(
            bullet_world,
            &bullet_world.bodies()[self.rigid_body_idx],
            TICK_TIME,
        );
        self.state.cache.world_wheels_prev = self.bullet_vehicle.num_world_contacts() as u8;

        // An explicit refresh supplies the prior gate. Do not replace it with
        // the next tick's contacts, as a newly respawned car would.
        self.refresh_sticky_on_step = false;
        self.seeded_world_wheels = None;
    }

    pub(crate) fn refresh_contacts(&mut self, world: &DiscreteDynamicsWorld) {
        if self.state.is_demoed {
            self.reset_transient_contacts();
            return;
        }

        // The fused contact refresh sets the sticky gate and the previous
        // world-wheel count from these records.
        let _ = self.bullet_vehicle.refresh_wheel_contacts(
            world,
            &world.bodies()[self.rigid_body_idx],
            TICK_TIME,
        );
        self.update_contact_state(world);
        self.state.cache.world_contact_normal = None;
        self.seeded_world_wheels = None;
    }

    pub(crate) fn refresh_contact_state(&mut self, world: &DiscreteDynamicsWorld) {
        self.state.cache.wheels_with_contact = if self.state.is_demoed {
            [None; 4]
        } else {
            self.bullet_vehicle
                .query_wheel_contacts(world, &world.bodies()[self.rigid_body_idx])
        };
        self.state.cache.is_on_ground = self.state.num_wheels_in_contact() >= 3;
    }

    pub(crate) fn reset_transient_contacts(&mut self) {
        self.bullet_vehicle.reset_transient_contacts();
        self.seeded_world_wheels = None;
        self.refresh_sticky_on_step = false;
        self.sticky_gate_prev = false;
        self.state.cache.world_wheels_prev = 0;
        self.state.cache.is_on_ground = false;
        self.state.cache.wheels_with_contact = [None; 4];
        self.state.cache.world_contact_normal = None;
    }

    /// Refresh per-wheel contact reports and the world-contact gates.
    ///
    /// One wheel pass fills `wheels_with_contact`, `is_on_ground`,
    /// `sticky_gate_prev`, and `world_wheels_prev`.
    pub(super) fn update_contact_state(&mut self, world: &DiscreteDynamicsWorld) {
        let mut num_wheels_in_contact = 0u8;
        let mut any_world_contact = false;
        let mut world_contact_count = 0u8;
        for (wheel, contact) in self
            .bullet_vehicle
            .wheels
            .iter()
            .zip(&mut self.state.cache.wheels_with_contact)
        {
            let hit = wheel.raycast_info.as_ref().map(|info| {
                if info.is_in_contact_with_world {
                    any_world_contact = true;
                    world_contact_count += 1;
                }

                // Wheel traces run in Bullet units; report uu like `cast_rays`.
                // Fraction is unitless, so BT lengths divide out.
                let trace_len = (wheel.hard_point - info.contact_point).length();
                RaycastHitInfo {
                    hit_point: info.contact_point * BT_TO_UU,
                    hit_normal: info.contact_normal,
                    hit_fraction: trace_len / wheel.real_ray_length,
                    user_info: world.bodies()[info.ground_body_idx].user_idx,
                }
            });
            *contact = hit;
            num_wheels_in_contact += u8::from(hit.is_some());
        }
        self.state.cache.is_on_ground = num_wheels_in_contact >= 3;
        self.sticky_gate_prev = any_world_contact;
        self.state.cache.world_wheels_prev = world_contact_count;
    }
}
