use glam::Vec3A;

use crate::{
    shared::LinearPieceCurve,
    sim::consts::{UU_TO_BT, curves},
};

/// Full hitbox sizes in uu for the 7 presets
/// (Octane, Dominus, Plank, Breakout, Hybrid, Merc, Psyclops).
pub const HITBOX_SIZES: [Vec3A; 7] = [
    Vec3A::new(120.507_38, 86.699_41, 38.659_073), // OCTANE
    Vec3A::new(130.426_79, 85.779_95, 33.8),       // DOMINUS
    Vec3A::new(131.319_78, 87.170_364, 31.894_402), // PLANK
    Vec3A::new(133.992_36, 83.021, 32.8),          // BREAKOUT
    Vec3A::new(129.519_2, 84.687_87, 36.659_073),  // HYBRID
    Vec3A::new(123.220_23, 79.210_31, 44.159_073), // MERC
    Vec3A::new(120.641_01, 86.833_405, 38.793_1),  // PSYCLOPS
];

/// Hitbox center offsets in uu (same preset order as [`HITBOX_SIZES`]).
pub const HITBOX_OFFSETS: [Vec3A; 7] = [
    Vec3A::new(13.875_66, 0.0, 20.754_988),
    Vec3A::new(9.0, 0.0, 15.75),
    Vec3A::new(9.008_572, 0.0, 12.0942),
    Vec3A::new(12.5, 0.0, 11.75),
    Vec3A::new(13.875_66, 0.0, 20.754_988),
    Vec3A::new(11.375_66, 0.0, 21.504_988),
    Vec3A::new(13.875_66, 0.0, 15.004_99),
];

pub const FRONT_WHEEL_RADS: [f32; 7] = [12.5, 12.0, 12.5, 13.5, 12.5, 15.0, 12.5];
pub const BACK_WHEEL_RADS: [f32; 7] = [15.0, 13.5, 17.0, 15.0, 15.0, 15.0, 15.0];

pub const FRONT_WHEEL_SUS_REST: [f32; 7] =
    [38.755, 33.95, 31.9242, 29.7, 38.755, 39.505, 33.004_99];
pub const BACK_WHEEL_SUS_REST: [f32; 7] =
    [37.055, 33.85, 27.9242, 29.666, 37.055, 39.105, 31.304_989];

pub const FRONT_WHEELS_OFFSET: [Vec3A; 7] = [
    Vec3A::new(51.25, 25.90, 20.755),
    Vec3A::new(50.30, 31.10, 15.75),
    Vec3A::new(49.97, 27.80, 12.0942),
    Vec3A::new(51.50, 26.67, 11.75),
    Vec3A::new(51.25, 25.90, 20.755),
    Vec3A::new(51.25, 25.90, 21.505),
    Vec3A::new(51.25, 5.0, 15.004_99),
];

pub const BACK_WHEELS_OFFSET: [Vec3A; 7] = [
    Vec3A::new(-33.75, 29.50, 20.755),
    Vec3A::new(-34.75, 33.00, 15.75),
    Vec3A::new(-35.43, 20.28, 12.0942),
    Vec3A::new(-35.75, 35.00, 11.75),
    Vec3A::new(-34.00, 29.50, 20.755),
    Vec3A::new(-33.75, 29.50, 21.505),
    Vec3A::new(-34.25, 29.5, 15.004_99),
];

/// Geometry of a wheel pair. All lengths are in Unreal units (uu).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct WheelPairConfig {
    /// Radius of each wheel.
    pub wheel_radius: f32,
    /// Rest length of the suspension.
    pub suspension_rest_length: f32,
    /// Local offset of the suspension connection point.
    /// Supply a positive Y offset. The simulator mirrors it for the other wheel.
    pub connection_point_offset: Vec3A,
}

/// Named physics preset for a car body.
///
/// The preset is identity metadata. It does not prove that the geometry is
/// stock. A tuning override keeps the preset. Read the selected preset with
/// [`CarBodyConfig::preset`].
///
/// This enum is non-exhaustive. Match other variants with a wildcard arm.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[non_exhaustive]
pub enum CarBodyPreset {
    /// Octane.
    Octane,
    /// Dominus.
    Dominus,
    /// Plank.
    Plank,
    /// Breakout.
    Breakout,
    /// Hybrid.
    Hybrid,
    /// Merc.
    Merc,
    /// Psyclops. This preset uses three-wheel behavior.
    Psyclops,
}

impl CarBodyPreset {
    /// Every known preset in [`HITBOX_SIZES`] order.
    pub const ALL: [Self; 7] = [
        Self::Octane,
        Self::Dominus,
        Self::Plank,
        Self::Breakout,
        Self::Hybrid,
        Self::Merc,
        Self::Psyclops,
    ];

    /// True for the three-wheel Psyclops body.
    #[cfg(any(feature = "serde", test))]
    const fn three_wheels(self) -> bool {
        matches!(self, Self::Psyclops)
    }
}

/// Hitbox, wheel, and handling configuration for a car body.
///
/// All lengths are in Unreal units (uu). Use an associated preset such as
/// [`CarBodyConfig::OCTANE`] or [`CarBodyConfig::DOMINUS`]. Use
/// [`CarBodyConfig::custom`] to supply your own hitbox and wheel pairs.
///
/// The fields are private. Read them with the getter methods. Use the
/// `with_*` builders to change one value. The builders keep the selected
/// [`CarBodyPreset`].
///
/// `dodge_deadzone` is the minimum `|yaw| + |pitch| + |roll|` to flip
/// instead of double-jump. Its default is `0.5`.
///
/// # Serialized data
///
/// Binary formats, including the protocol 1 viewer wire, carry the eight
/// original fields in the 0.3 order. They carry no preset and no respawn
/// height. A binary decoder infers the preset only when the geometry
/// matches one preset exactly. Human-readable formats also carry the preset
/// and an optional demo respawn height.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CarBodyConfig {
    hitbox_size: Vec3A,
    hitbox_pos_offset: Vec3A,
    front_wheels: WheelPairConfig,
    back_wheels: WheelPairConfig,
    three_wheels: bool,
    dodge_deadzone: f32,
    steer_angle_curve: LinearPieceCurve<6>,
    powerslide_steer_angle_curve: LinearPieceCurve<2>,
    preset: Option<CarBodyPreset>,
    respawn_height_uu: Option<f32>,
}

impl Default for CarBodyConfig {
    fn default() -> Self {
        Self::OCTANE
    }
}

impl CarBodyConfig {
    /// Default dodge deadzone for a custom body.
    pub const DEFAULT_DODGE_DEADZONE: f32 = 0.5;

    /// Create a body from a hitbox and both wheel pairs.
    ///
    /// `hitbox_size` is the full size, not the half-extent. The hitbox and
    /// wheel values use uu. `hitbox_pos_offset` is the hitbox center offset.
    /// The wheel connection points use the [`WheelPairConfig`] layout.
    ///
    /// The new body has no preset, four wheels, a dodge deadzone of
    /// [`CarBodyConfig::DEFAULT_DODGE_DEADZONE`], and the default steering
    /// curves. Use the `with_*` builders to change those values.
    ///
    /// ```
    /// use rocketsim::{CarBodyConfig, CarBodyPreset, Vec3A, WheelPairConfig};
    ///
    /// // A tuning override keeps the preset identity.
    /// let tuned = CarBodyConfig::DOMINUS.with_dodge_deadzone(0.35);
    /// assert_eq!(tuned.preset(), Some(CarBodyPreset::Dominus));
    ///
    /// // A custom body starts with no preset.
    /// let custom = CarBodyConfig::custom(
    ///     Vec3A::new(120.0, 80.0, 36.0),
    ///     Vec3A::new(8.0, 0.0, 15.0),
    ///     WheelPairConfig {
    ///         wheel_radius: 12.5,
    ///         suspension_rest_length: 38.755,
    ///         connection_point_offset: Vec3A::new(51.25, 25.9, 20.755),
    ///     },
    ///     WheelPairConfig {
    ///         wheel_radius: 15.0,
    ///         suspension_rest_length: 37.055,
    ///         connection_point_offset: Vec3A::new(-33.75, 29.5, 20.755),
    ///     },
    /// )
    /// .with_respawn_height_uu(36.0);
    /// assert_eq!(custom.preset(), None);
    /// ```
    #[must_use]
    pub const fn custom(
        hitbox_size: Vec3A,
        hitbox_pos_offset: Vec3A,
        front_wheels: WheelPairConfig,
        back_wheels: WheelPairConfig,
    ) -> Self {
        Self {
            hitbox_size,
            hitbox_pos_offset,
            front_wheels,
            back_wheels,
            three_wheels: false,
            dodge_deadzone: Self::DEFAULT_DODGE_DEADZONE,
            steer_angle_curve: curves::STEER_ANGLE_FROM_SPEED,
            powerslide_steer_angle_curve: curves::POWERSLIDE_STEER_ANGLE_FROM_SPEED,
            preset: None,
            respawn_height_uu: None,
        }
    }

    /// Full hitbox size in uu. This is not the half-extent.
    #[must_use]
    pub const fn hitbox_size(&self) -> Vec3A {
        self.hitbox_size
    }

    /// Hitbox center offset from the car origin in uu.
    /// The center of mass stays at the local origin.
    #[must_use]
    pub const fn hitbox_pos_offset(&self) -> Vec3A {
        self.hitbox_pos_offset
    }

    /// Front wheel pair.
    #[must_use]
    pub const fn front_wheels(&self) -> WheelPairConfig {
        self.front_wheels
    }

    /// Back wheel pair.
    #[must_use]
    pub const fn back_wheels(&self) -> WheelPairConfig {
        self.back_wheels
    }

    /// True for three-wheel behavior (Psyclops).
    /// All cars simulate four wheels. The two front wheels share control
    /// behavior on the Psyclops.
    #[must_use]
    pub const fn three_wheels(&self) -> bool {
        self.three_wheels
    }

    /// Minimum `|yaw| + |pitch| + |roll|` to flip instead of double-jump.
    #[must_use]
    pub const fn dodge_deadzone(&self) -> f32 {
        self.dodge_deadzone
    }

    /// Steering angle curve in radians for forward speed in uu/s.
    #[must_use]
    pub const fn steer_angle_curve(&self) -> &LinearPieceCurve<6> {
        &self.steer_angle_curve
    }

    /// Steering angle curve in radians during powerslide for forward speed in
    /// uu/s.
    #[must_use]
    pub const fn powerslide_steer_angle_curve(&self) -> &LinearPieceCurve<2> {
        &self.powerslide_steer_angle_curve
    }

    /// Selected preset. `None` means custom or unknown.
    ///
    /// The preset is identity metadata. It does not prove that the geometry is
    /// stock.
    #[must_use]
    pub const fn preset(&self) -> Option<CarBodyPreset> {
        self.preset
    }

    /// Demo respawn height override in uu. `None` keeps the mode height.
    ///
    /// The simulation reads this value only when it respawns a demolished
    /// car. It does not change kickoff or the first placement. The protocol 1
    /// wire does not carry this value.
    #[must_use]
    pub const fn respawn_height_uu(&self) -> Option<f32> {
        self.respawn_height_uu
    }

    /// Set the full hitbox size in uu.
    #[must_use]
    pub const fn with_hitbox_size(mut self, hitbox_size: Vec3A) -> Self {
        self.hitbox_size = hitbox_size;
        self
    }

    /// Set the hitbox center offset in uu.
    #[must_use]
    pub const fn with_hitbox_pos_offset(mut self, hitbox_pos_offset: Vec3A) -> Self {
        self.hitbox_pos_offset = hitbox_pos_offset;
        self
    }

    /// Set the front wheel pair.
    #[must_use]
    pub const fn with_front_wheels(mut self, front_wheels: WheelPairConfig) -> Self {
        self.front_wheels = front_wheels;
        self
    }

    /// Set the back wheel pair.
    #[must_use]
    pub const fn with_back_wheels(mut self, back_wheels: WheelPairConfig) -> Self {
        self.back_wheels = back_wheels;
        self
    }

    /// Enable or disable three-wheel behavior.
    #[must_use]
    pub const fn with_three_wheels(mut self, three_wheels: bool) -> Self {
        self.three_wheels = three_wheels;
        self
    }

    /// Set the dodge deadzone.
    #[must_use]
    pub const fn with_dodge_deadzone(mut self, dodge_deadzone: f32) -> Self {
        self.dodge_deadzone = dodge_deadzone;
        self
    }

    /// Set the steering angle curve.
    #[must_use]
    pub const fn with_steer_angle_curve(mut self, steer_angle_curve: LinearPieceCurve<6>) -> Self {
        self.steer_angle_curve = steer_angle_curve;
        self
    }

    /// Set the powerslide steering angle curve.
    #[must_use]
    pub const fn with_powerslide_steer_angle_curve(
        mut self,
        powerslide_steer_angle_curve: LinearPieceCurve<2>,
    ) -> Self {
        self.powerslide_steer_angle_curve = powerslide_steer_angle_curve;
        self
    }

    /// Set the preset identity. This does not change the geometry.
    #[must_use]
    pub const fn with_preset(mut self, preset: CarBodyPreset) -> Self {
        self.preset = Some(preset);
        self
    }

    /// Clear the preset identity. The body becomes custom or unknown.
    #[must_use]
    pub const fn without_preset(mut self) -> Self {
        self.preset = None;
        self
    }

    /// Set the demo respawn height override in uu.
    ///
    /// The simulation reads this value only when it respawns a demolished
    /// car. `None` keeps the mode height. Use [`Self::without_respawn_height_uu`]
    /// to remove the override.
    #[must_use]
    pub const fn with_respawn_height_uu(mut self, height_uu: f32) -> Self {
        self.respawn_height_uu = Some(height_uu);
        self
    }

    /// Remove the demo respawn height override.
    #[must_use]
    pub const fn without_respawn_height_uu(mut self) -> Self {
        self.respawn_height_uu = None;
        self
    }

    /// Return the wheel-ray minimum hit distance in `BT` squared.
    ///
    /// The hitbox height is in uu. The value is squared after conversion to BT.
    /// Wheel rays reject only smaller squared distances. Equal distances pass.
    pub(super) fn wheel_ray_min_hit_dist_sq(&self) -> f32 {
        let min_hit_dist = (self.hitbox_size.z * 0.5 - 2.25) * UU_TO_BT;
        min_hit_dist * min_hit_dist
    }

    /// Infer a preset when the geometry matches exactly one preset.
    ///
    /// This ignores the dodge deadzone, the steering curves, and the stored
    /// preset. It returns `None` when no preset matches or when more than one
    /// preset matches.
    #[cfg(any(feature = "serde", test))]
    fn infer_preset(&self) -> Option<CarBodyPreset> {
        let mut found = None;
        let mut idx = 0;
        while idx < CarBodyPreset::ALL.len() {
            let preset = CarBodyPreset::ALL[idx];
            let candidate = Self::make_car_config(idx, preset.three_wheels());
            if self.same_geometry(&candidate) {
                if found.is_some() {
                    return None;
                }
                found = Some(preset);
            }
            idx += 1;
        }
        found
    }

    /// Compare only the fields that describe the body geometry.
    #[cfg(any(feature = "serde", test))]
    fn same_geometry(&self, other: &Self) -> bool {
        self.hitbox_size == other.hitbox_size
            && self.hitbox_pos_offset == other.hitbox_pos_offset
            && self.front_wheels == other.front_wheels
            && self.back_wheels == other.back_wheels
            && self.three_wheels == other.three_wheels
    }

    const fn make_car_config(idx: usize, three_wheels: bool) -> Self {
        Self {
            hitbox_size: HITBOX_SIZES[idx],
            hitbox_pos_offset: HITBOX_OFFSETS[idx],
            front_wheels: WheelPairConfig {
                wheel_radius: FRONT_WHEEL_RADS[idx],
                suspension_rest_length: FRONT_WHEEL_SUS_REST[idx],
                connection_point_offset: FRONT_WHEELS_OFFSET[idx],
            },
            back_wheels: WheelPairConfig {
                wheel_radius: BACK_WHEEL_RADS[idx],
                suspension_rest_length: BACK_WHEEL_SUS_REST[idx],
                connection_point_offset: BACK_WHEELS_OFFSET[idx],
            },
            three_wheels,
            dodge_deadzone: Self::DEFAULT_DODGE_DEADZONE,
            steer_angle_curve: if idx == 2 {
                curves::PLANK_STEER_ANGLE_FROM_SPEED
            } else if idx == 6 {
                curves::STEER_ANGLE_FROM_SPEED_THREEWHEEL
            } else {
                curves::STEER_ANGLE_FROM_SPEED
            },
            powerslide_steer_angle_curve: if idx == 2 {
                curves::PLANK_POWERSLIDE_STEER_ANGLE_FROM_SPEED
            } else {
                curves::POWERSLIDE_STEER_ANGLE_FROM_SPEED
            },
            preset: Some(CarBodyPreset::ALL[idx]),
            respawn_height_uu: None,
        }
    }

    pub const OCTANE: Self = Self::make_car_config(0, false);
    pub const DOMINUS: Self = Self::make_car_config(1, false);
    pub const PLANK: Self = Self::make_car_config(2, false);
    pub const BREAKOUT: Self = Self::make_car_config(3, false);
    pub const HYBRID: Self = Self::make_car_config(4, false);
    pub const MERC: Self = Self::make_car_config(5, false);
    pub const PSYCLOPS: Self = Self::make_car_config(6, true);
}

#[cfg(feature = "serde")]
mod serde_impls {
    use glam::Vec3A;
    use serde::{Deserialize, Deserializer, Serializer, ser::SerializeStruct};

    use super::{CarBodyConfig, CarBodyPreset, WheelPairConfig};
    use crate::shared::LinearPieceCurve;

    impl serde::Serialize for CarBodyConfig {
        fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
        where
            S: Serializer,
        {
            let human_readable = serializer.is_human_readable();
            let field_count = if human_readable {
                9 + usize::from(self.respawn_height_uu.is_some())
            } else {
                8
            };
            let mut state = serializer.serialize_struct("CarBodyConfig", field_count)?;
            state.serialize_field("hitbox_size", &self.hitbox_size)?;
            state.serialize_field("hitbox_pos_offset", &self.hitbox_pos_offset)?;
            state.serialize_field("front_wheels", &self.front_wheels)?;
            state.serialize_field("back_wheels", &self.back_wheels)?;
            state.serialize_field("three_wheels", &self.three_wheels)?;
            state.serialize_field("dodge_deadzone", &self.dodge_deadzone)?;
            state.serialize_field("steer_angle_curve", &self.steer_angle_curve)?;
            state.serialize_field(
                "powerslide_steer_angle_curve",
                &self.powerslide_steer_angle_curve,
            )?;

            if human_readable {
                state.serialize_field("preset", &self.preset)?;
                if let Some(height_uu) = self.respawn_height_uu {
                    state.serialize_field("respawn_height_uu", &height_uu)?;
                }
            }

            state.end()
        }
    }

    /// Human-readable fields. `preset` is `Option<Option<..>>` so that a
    /// missing field differs from an explicit `null`.
    #[derive(Deserialize)]
    #[serde(rename = "CarBodyConfig")]
    struct HumanReadable {
        hitbox_size: Vec3A,
        hitbox_pos_offset: Vec3A,
        front_wheels: WheelPairConfig,
        back_wheels: WheelPairConfig,
        three_wheels: bool,
        dodge_deadzone: f32,
        steer_angle_curve: LinearPieceCurve<6>,
        powerslide_steer_angle_curve: LinearPieceCurve<2>,
        #[serde(default, deserialize_with = "deserialize_preset")]
        preset: Option<Option<CarBodyPreset>>,
        #[serde(default)]
        respawn_height_uu: Option<f32>,
    }

    /// Binary fields. Keep the 0.3 names and order exactly.
    #[derive(Deserialize)]
    #[serde(rename = "CarBodyConfig")]
    struct Binary {
        hitbox_size: Vec3A,
        hitbox_pos_offset: Vec3A,
        front_wheels: WheelPairConfig,
        back_wheels: WheelPairConfig,
        three_wheels: bool,
        dodge_deadzone: f32,
        steer_angle_curve: LinearPieceCurve<6>,
        powerslide_steer_angle_curve: LinearPieceCurve<2>,
    }

    /// Map an explicit field (including `null`) to `Some`, and a missing
    /// field to `None` through the serde default.
    fn deserialize_preset<'de, D>(
        deserializer: D,
    ) -> Result<Option<Option<CarBodyPreset>>, D::Error>
    where
        D: Deserializer<'de>,
    {
        Ok(Some(Option::<CarBodyPreset>::deserialize(deserializer)?))
    }

    impl<'de> serde::Deserialize<'de> for CarBodyConfig {
        fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
        where
            D: Deserializer<'de>,
        {
            if deserializer.is_human_readable() {
                let raw = HumanReadable::deserialize(deserializer)?;
                let config = Self {
                    hitbox_size: raw.hitbox_size,
                    hitbox_pos_offset: raw.hitbox_pos_offset,
                    front_wheels: raw.front_wheels,
                    back_wheels: raw.back_wheels,
                    three_wheels: raw.three_wheels,
                    dodge_deadzone: raw.dodge_deadzone,
                    steer_angle_curve: raw.steer_angle_curve,
                    powerslide_steer_angle_curve: raw.powerslide_steer_angle_curve,
                    preset: None,
                    respawn_height_uu: raw.respawn_height_uu,
                };
                let preset = raw.preset.unwrap_or_else(|| config.infer_preset());
                Ok(Self { preset, ..config })
            } else {
                let raw = Binary::deserialize(deserializer)?;
                let config = Self {
                    hitbox_size: raw.hitbox_size,
                    hitbox_pos_offset: raw.hitbox_pos_offset,
                    front_wheels: raw.front_wheels,
                    back_wheels: raw.back_wheels,
                    three_wheels: raw.three_wheels,
                    dodge_deadzone: raw.dodge_deadzone,
                    steer_angle_curve: raw.steer_angle_curve,
                    powerslide_steer_angle_curve: raw.powerslide_steer_angle_curve,
                    preset: None,
                    respawn_height_uu: None,
                };
                Ok(Self {
                    preset: config.infer_preset(),
                    ..config
                })
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn preset_inference_requires_exact_geometry() {
        assert_eq!(
            CarBodyConfig::OCTANE.infer_preset(),
            Some(CarBodyPreset::Octane)
        );
        // A tuning override does not change the inferred identity.
        let tuned = CarBodyConfig::DOMINUS.with_dodge_deadzone(0.35);
        assert_eq!(tuned.preset(), Some(CarBodyPreset::Dominus));
        assert_eq!(tuned.infer_preset(), Some(CarBodyPreset::Dominus));
        // Changed geometry has no exact preset.
        let changed = CarBodyConfig::DOMINUS.with_hitbox_size(Vec3A::new(1.0, 2.0, 3.0));
        assert_eq!(changed.preset(), Some(CarBodyPreset::Dominus));
        assert_eq!(changed.infer_preset(), None);
    }
}
