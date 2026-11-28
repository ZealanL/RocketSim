//! Convert car configuration into collision and wheel setup data.

use glam::{Affine3A, Mat3A, Vec3A};

use crate::{
    CarBodyConfig, WheelPairConfig,
    bullet::collision::shapes::{box_shape::BoxShape, compound_shape::CompoundShape},
    consts::{
        BT_TO_UU, UU_TO_BT,
        bullet_vehicle::{AXLE_REST_HEIGHT_SCALE, MAX_SUSPENSION_TRAVEL},
        car::{HITBOX_PADDING_UU, HITBOX_UNPADDED_SIZES_UU, spawn},
    },
};

impl CarBodyConfig {
    /// Build the same hitbox for the rigid body and for overlap queries.
    pub(crate) fn collision_shape(&self) -> CompoundShape {
        let half = self.preset_index().map_or_else(
            || self.hitbox_size() * UU_TO_BT * 0.5,
            stock_box_half_extent_bt,
        );

        let offset = Affine3A {
            matrix3: Mat3A::IDENTITY,
            translation: self.hitbox_pos_offset() * UU_TO_BT,
        };

        CompoundShape::new(BoxShape::new(half), offset)
    }

    /// Resolve the demo spawn height without changing first placement.
    pub(super) fn demo_respawn_height_uu(&self) -> f32 {
        self.respawn_height_uu()
            .or_else(|| {
                self.preset_index()
                    .map(|i| spawn::BODY_RESPAWN_HEIGHTS_UU[i])
            })
            .unwrap_or(spawn::RESPAWN_Z)
    }

    /// Build front and rear wheel setup in uu. The caller mirrors the Y offset.
    pub(super) fn wheel_setup(&self) -> [WheelPairConfig; 2] {
        let stock = self.preset_index().is_some();
        let hitbox_z = self.hitbox_pos_offset().z;

        [self.front_wheels(), self.back_wheels()].map(|mut pair| {
            pair.suspension_rest_length -= MAX_SUSPENSION_TRAVEL;

            if stock {
                let axle_z = hitbox_z - pair.suspension_rest_length;
                let axle_z =
                    (axle_z * AXLE_REST_HEIGHT_SCALE + 0.5).floor() / AXLE_REST_HEIGHT_SCALE;

                pair.connection_point_offset.z = hitbox_z;
                pair.suspension_rest_length = hitbox_z - axle_z;
            }

            pair
        })
    }

    /// Squared distance in Bullet units below which a wheel ray rejects a hit.
    pub(super) fn wheel_ray_min_hit_dist_sq(&self) -> f32 {
        let min_hit_dist = (self.hitbox_size().z * 0.5 - 2.25) * UU_TO_BT;
        min_hit_dist * min_hit_dist
    }
}

fn stock_box_half_extent_bt(index: usize) -> Vec3A {
    let unpadded = HITBOX_UNPADDED_SIZES_UU[index];
    let half_padding_bt = (HITBOX_PADDING_UU * 0.5) / BT_TO_UU;

    // Apply padding after converting the half extent. Keep the unit round trip.
    let setup_half = (unpadded * UU_TO_BT) * 0.5 + Vec3A::splat(half_padding_bt);
    (setup_half * BT_TO_UU) * UU_TO_BT
}
