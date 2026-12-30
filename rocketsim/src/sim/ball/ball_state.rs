use std::ops::{Deref, DerefMut};

use glam::{Mat3A, Vec3A};

use crate::{
    ActivationState, PhysState, consts,
    consts::{TICK_TIME, dropshot, heatseeker},
};

/// Heatseeker targeting state: which goal is targeted and how fast.
///
/// `y_target_dir`: `0` = no target yet, `1` = Orange goal (`+Y`),
/// `-1` = Blue goal (`-Y`). `cur_target_speed` (uu/s) grows per hit;
/// `time_since_hit` (s) gates the speedup.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct HeatseekerInfo {
    /// Which net the ball should seek towards;
    /// When 0, no net
    pub y_target_dir: i8,
    /// Current seek speed target in uu/s (starts at `INITIAL_TARGET_SPEED`).
    pub cur_target_speed: f32,
    /// Seconds since the last car touch (gates `MIN_SPEEDUP_INTERVAL`).
    pub time_since_hit: f32,
}

impl Default for HeatseekerInfo {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl HeatseekerInfo {
    pub const DEFAULT: Self = Self {
        y_target_dir: 0,
        cur_target_speed: heatseeker::INITIAL_TARGET_SPEED,
        time_since_hit: 0.,
    };
}

/// Dropshot charge/damage state.
///
/// The ball charges on hard hits (`accumulated_hit_force`). Recent hits
/// (`recent_hit_force`) limit how quickly it charges. The ball then damages
/// tiles on a fast downward impact on the target side (`y_target_dir`:
/// `0` = none, `-1` = Blue side, `1` = Orange side). Damage AoE grows with
/// `charge_level` (1/7/19 tiles). `last_damage_tick` rate-limits damage.
///
/// # Serialized data
///
/// Binary formats, including the protocol 1 viewer wire, do not carry
/// `recent_hit_force`, `charge_reset_tick`, and `last_hit_car_idx`.
/// Human-readable formats carry all fields.
#[derive(Clone, Copy, Debug)]
pub struct DropshotInfo {
    /// Charge level number, which controls the radius of damage when hitting tiles
    /// 1 = damages r=1 -> 1 tile
    /// 2 = damages r=2 -> 7 tiles
    /// 3 = damages r=3 -> 19 tiles
    pub charge_level: u8,
    /// Resets when a tile is damaged
    pub accumulated_hit_force: f32,
    /// Force absorbed recently, which limits the force that the next hit can add.
    /// Decays with time. Does not reset when a tile is damaged.
    pub recent_hit_force: f32,
    /// Arena tick when the current charge started: the last tile damage, or the
    /// first hit after a kickoff.
    pub charge_reset_tick: Option<u64>,
    /// Arena index of the last car that hit the ball since the charge started.
    pub last_hit_car_idx: Option<usize>,
    /// Which side of the field the ball can damage (0=none, -1=blue, 1=orange)
    pub y_target_dir: i8,
    /// Last arena tick that damaged tiles (rate-limit), if any.
    pub last_damage_tick: Option<u64>,
}

impl Default for DropshotInfo {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl DropshotInfo {
    pub const DEFAULT: Self = Self {
        charge_level: 1,
        accumulated_hit_force: 0.,
        recent_hit_force: 0.,
        charge_reset_tick: None,
        last_hit_car_idx: None,
        y_target_dir: 0,
        last_damage_tick: None,
    };

    /// Absorb a car hit. `rel_speed` is the relative speed between the car and
    /// the ball in uu/s.
    pub(crate) fn absorb_hit(&mut self, car_idx: usize, rel_speed: f32, tick_count: u64) {
        let reset_tick = *self.charge_reset_tick.get_or_insert(tick_count);
        let is_repeated_hit = self.last_hit_car_idx.replace(car_idx) == Some(car_idx);
        // A state from another arena can have a reset tick in the future. Do not block then.
        let is_blocked = is_repeated_hit
            && tick_count
                .checked_sub(reset_tick)
                .is_some_and(|ticks| ticks <= dropshot::REPEAT_HIT_BLOCK_TICKS);

        if is_blocked || rel_speed < dropshot::MIN_CHARGE_HIT_SPEED {
            return;
        }

        let max_force = (dropshot::MAX_RECENT_HIT_FORCE - self.recent_hit_force).max(0.0);
        let force = rel_speed.min(max_force);
        self.recent_hit_force += force;
        self.accumulated_hit_force += force;

        if self.accumulated_hit_force >= dropshot::MIN_ABSORBED_FORCE_FOR_SUPERCHARGE {
            self.charge_level = 3;
        } else if self.accumulated_hit_force >= dropshot::MIN_ABSORBED_FORCE_FOR_CHARGE {
            self.charge_level = 2;
        }
    }

    /// Start a new charge after tile damage. The recent hit force stays.
    pub(crate) fn reset_charge(&mut self, tick_count: u64) {
        *self = Self {
            recent_hit_force: self.recent_hit_force,
            charge_reset_tick: Some(tick_count),
            last_damage_tick: Some(tick_count),
            ..Self::DEFAULT
        };
    }

    /// Let the recent hit force decay for one tick.
    pub(crate) fn decay_recent_hit_force(&mut self) {
        let decay = dropshot::RECENT_HIT_FORCE_DECAY * TICK_TIME;
        self.recent_hit_force = (self.recent_hit_force - decay).max(0.0);
    }
}

/// Ball motion, activation, and game-mode state.
///
/// Dereferences to [`PhysState`] for direct access to position and velocity.
/// [`Self::DEFAULT`] places an active ball at rest at the arena center.
/// State setters preserve activation and the deactivation timer. Call
/// [`Self::wake`] before you apply a snapshot that must resume motion.
/// The arena computes inertia and interpolation from the supplied pose.
///
/// Named-field serialized snapshots default missing activation fields to
/// `Active` and `0.0`. Sequence formats need the current layout. Rebuild the
/// simulation and viewer together after a serialized state change.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct BallState {
    /// Position, rotation, and velocity in Unreal units and radians.
    pub phys: PhysState,
    /// Heatseeker targeting state.
    pub hs_info: HeatseekerInfo,
    /// Dropshot charge and damage state.
    pub ds_info: DropshotInfo,
    /// Ticks since kickoff. Controls the Hoops and Dropshot launch delay.
    pub tick_count_since_kickoff: u64,
    /// Current activation state. The default is [`ActivationState::Active`].
    ///
    /// A sleeping snapshot can retain nonzero velocity. State setters preserve
    /// that velocity without waking the ball. Use [`crate::Arena::sleep_ball`]
    /// to stop the ball and put it to sleep.
    #[cfg_attr(feature = "serde", serde(default))]
    pub activation_state: ActivationState,
    /// Time below the sleeping speed thresholds, in seconds.
    ///
    /// Supply a finite, nonnegative value. The default is zero.
    /// [`Self::wake`] clears this timer.
    #[cfg_attr(feature = "serde", serde(default))]
    pub deactivation_time: f32,
}

impl Default for BallState {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl BallState {
    pub const DEFAULT: Self = Self {
        phys: PhysState {
            pos: Vec3A::new(0.0, 0.0, consts::ball::REST_Z),
            rot_mat: Mat3A::IDENTITY,
            vel: Vec3A::ZERO,
            ang_vel: Vec3A::ZERO,
        },
        hs_info: HeatseekerInfo::DEFAULT,
        ds_info: DropshotInfo::DEFAULT,
        tick_count_since_kickoff: 0,
        activation_state: ActivationState::Active,
        deactivation_time: 0.0,
    };

    /// Activate the ball and clear its deactivation timer.
    ///
    /// This method keeps the position, rotation, and velocity unchanged.
    /// Apply the state with [`crate::Arena::set_ball_state`] to update an arena.
    pub const fn wake(&mut self) {
        self.activation_state = ActivationState::Active;
        self.deactivation_time = 0.0;
    }
}

impl Deref for BallState {
    type Target = PhysState;
    fn deref(&self) -> &Self::Target {
        &self.phys
    }
}

impl DerefMut for BallState {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.phys
    }
}

#[cfg(feature = "serde")]
mod serde_impls {
    use serde::{Deserialize, Deserializer, Serialize, Serializer};

    use super::DropshotInfo;

    /// Binary fields. Keep the names and order of protocol 1.
    #[derive(Serialize, Deserialize)]
    #[serde(rename = "DropshotInfo")]
    struct Binary {
        charge_level: u8,
        accumulated_hit_force: f32,
        y_target_dir: i8,
        last_damage_tick: Option<u64>,
    }

    /// Human-readable fields. Older data does not have the fields with defaults.
    #[derive(Serialize, Deserialize)]
    #[serde(rename = "DropshotInfo")]
    struct HumanReadable {
        charge_level: u8,
        accumulated_hit_force: f32,
        #[serde(default)]
        recent_hit_force: f32,
        #[serde(default)]
        charge_reset_tick: Option<u64>,
        #[serde(default)]
        last_hit_car_idx: Option<usize>,
        y_target_dir: i8,
        last_damage_tick: Option<u64>,
    }

    impl Serialize for DropshotInfo {
        fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
            if serializer.is_human_readable() {
                HumanReadable {
                    charge_level: self.charge_level,
                    accumulated_hit_force: self.accumulated_hit_force,
                    recent_hit_force: self.recent_hit_force,
                    charge_reset_tick: self.charge_reset_tick,
                    last_hit_car_idx: self.last_hit_car_idx,
                    y_target_dir: self.y_target_dir,
                    last_damage_tick: self.last_damage_tick,
                }
                .serialize(serializer)
            } else {
                Binary {
                    charge_level: self.charge_level,
                    accumulated_hit_force: self.accumulated_hit_force,
                    y_target_dir: self.y_target_dir,
                    last_damage_tick: self.last_damage_tick,
                }
                .serialize(serializer)
            }
        }
    }

    impl<'de> Deserialize<'de> for DropshotInfo {
        fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
            if deserializer.is_human_readable() {
                let raw = HumanReadable::deserialize(deserializer)?;
                Ok(Self {
                    charge_level: raw.charge_level,
                    accumulated_hit_force: raw.accumulated_hit_force,
                    recent_hit_force: raw.recent_hit_force,
                    charge_reset_tick: raw.charge_reset_tick,
                    last_hit_car_idx: raw.last_hit_car_idx,
                    y_target_dir: raw.y_target_dir,
                    last_damage_tick: raw.last_damage_tick,
                })
            } else {
                let raw = Binary::deserialize(deserializer)?;
                Ok(Self {
                    charge_level: raw.charge_level,
                    accumulated_hit_force: raw.accumulated_hit_force,
                    y_target_dir: raw.y_target_dir,
                    last_damage_tick: raw.last_damage_tick,
                    ..Self::DEFAULT
                })
            }
        }
    }
}
