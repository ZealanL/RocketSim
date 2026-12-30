//! Game constants: tick rate, unit scales, per-mode arena/car/ball/goal tuning.
//!
//! Lengths/speeds are Unreal units (uu) unless the name says `_BT` (Bullet
//! meters) or the docs say otherwise. Convert with [`BT_TO_UU`]/[`UU_TO_BT`].

use glam::Vec3A;

use crate::{GameMode, shared::LinearPieceCurve};

/// Friction/restitution pair for a physics interaction.
pub struct PhysicsCoefs {
    pub friction: f32,
    pub restitution: f32,
}

/// Static kickoff/respawn marker: `x/y` position (uu) + facing yaw (rad).
#[derive(Clone, Copy, Debug, Default)]
pub struct CarSpawnPos {
    pub x: f32,
    pub y: f32,
    pub yaw_ang: f32,
}

impl CarSpawnPos {
    /// Builds a spawn marker (`x/y` in uu, `yaw_ang` in radians, Blue side).
    #[inline]
    #[must_use]
    pub const fn new(x: f32, y: f32, yaw_ang: f32) -> Self {
        Self { x, y, yaw_ang }
    }
}

//////////////////////////

/// `BulletPhysics` Units (1m) to Unreal Units (2cm) conversion scale
pub const BT_TO_UU: f32 = 50.0;

/// Unreal Units (2cm) to `BulletPhysics` Units (1m) conversion scale
pub const UU_TO_BT: f32 = 1.0 / 50.0;

/// How many ticks occur in one second
pub const TICK_RATE: f32 = 120.0;

/// The amount of time each tick takes up (inverse of `TICK_RATE`)
pub const TICK_TIME: f32 = 1.0 / TICK_RATE;

/// The z-velocity added by gravity each second
pub const GRAVITY_Z: f32 = -650.0;

/// Convert an imported linear value from Unreal units to Bullet units.
///
/// The direct product can round away low bits, so that multiplying the
/// result by [`BT_TO_UU`] does not return the input. If the direct product
/// does not round-trip, this function tries the two nearest floats and
/// returns the first one that does. If none round-trips, it returns the
/// direct product.
#[inline]
#[must_use]
pub(crate) fn uu_to_bt_round_trip(value: f32) -> f32 {
    let bt = value * UU_TO_BT;
    if bt * BT_TO_UU == value {
        return bt;
    }

    let up = bt.next_up();
    if up * BT_TO_UU == value {
        return up;
    }

    let down = bt.next_down();
    if down * BT_TO_UU == value {
        return down;
    }

    bt
}

/// Apply [`uu_to_bt_round_trip`] to each component.
#[inline]
#[must_use]
pub(crate) fn uu_to_bt_round_trip_vec(value: Vec3A) -> Vec3A {
    Vec3A::new(
        uu_to_bt_round_trip(value.x),
        uu_to_bt_round_trip(value.y),
        uu_to_bt_round_trip(value.z),
    )
}

/// Arena collision, bounds, and goal volumes per game mode.
pub mod arena {
    use glam::{Vec2, Vec3A};

    use super::PhysicsCoefs;
    use crate::{GameMode, shared::Aabb};

    pub const BASE_COEFS: PhysicsCoefs = PhysicsCoefs {
        friction: 0.6,
        restitution: 0.3,
    };

    /// Arena outer bounds (uu) including floor height (Dropshot `z=1.5`).
    #[must_use]
    pub const fn get_aabb(game_mode: GameMode) -> Aabb {
        let (max_x, max_y, max_z) = match game_mode {
            GameMode::Hoops => (8900.0 / 3.0, 3581.0, 1820.0),
            GameMode::Dropshot => (5075.0, 4592.0, 2024.0),

            // Soccar arena
            _ => (4096.0, 5120.0, 2048.0),
        };

        let floor_height = match game_mode {
            GameMode::Dropshot => 1.5,
            _ => 0.0,
        };

        Aabb::new(
            Vec3A::new(-max_x, -max_y, floor_height),
            Vec3A::new(max_x, max_y, max_z),
        )
    }

    /// Contact basis rows for the Soccar ceiling plane.
    ///
    /// Keep the small off-axis components for sphere contacts.
    pub(crate) const SOCCAR_CEILING_BASIS_ROWS: [Vec3A; 3] = [
        Vec3A::new(
            -1.0,
            f32::from_bits(0xb3bb_bd2e),
            f32::from_bits(0xa809_adec),
        ),
        Vec3A::new(
            f32::from_bits(0xb3bb_bd2e),
            1.0,
            f32::from_bits(0x33bb_bd2e),
        ),
        Vec3A::new(
            f32::from_bits(0x9c00_0000),
            f32::from_bits(0x33bb_bd2e),
            -1.0,
        ),
    ];

    /// Contact basis rows for the Soccar wall with an inward +X normal.
    pub(crate) const SOCCAR_POS_X_NORMAL_BASIS_ROWS: [Vec3A; 3] =
        [Vec3A::Z, Vec3A::Y, Vec3A::NEG_X];

    /// Contact basis rows for the Soccar wall with an inward -X normal.
    ///
    /// Keep the small off-axis components for sphere contacts.
    pub(crate) const SOCCAR_NEG_X_NORMAL_BASIS_ROWS: [Vec3A; 3] = [
        Vec3A::new(
            f32::from_bits(0x3440_0000),
            f32::from_bits(0x9cc0_0000),
            f32::from_bits(0xbf7f_ffff),
        ),
        Vec3A::new(f32::from_bits(0x2809_adec), 1.0, 0.0),
        Vec3A::new(
            f32::from_bits(0x3f7f_ffff),
            f32::from_bits(0xa809_adeb),
            f32::from_bits(0x3440_0000),
        ),
    ];

    /// Inward ray normal of the Soccar +X side wall.
    ///
    /// The wall ray carries a small Z component. The contact normal stays
    /// axis aligned. Use the matching basis rows for contacts.
    pub(crate) const SOCCAR_POS_X_WALL_INWARD_NORMAL: Vec3A = Vec3A::new(
        f32::from_bits(0xbf7f_ffff),
        0.0,
        f32::from_bits(0x3440_0000),
    );

    /// Identity contact basis rows for the Soccar floor.
    pub(crate) const SOCCAR_AXIS_ALIGNED_BASIS_ROWS: [Vec3A; 3] = [Vec3A::X, Vec3A::Y, Vec3A::Z];

    /// Origin height of the Soccar side wall planes, in uu.
    pub(crate) const SOCCAR_SIDE_WALL_ORIGIN_Z_UU: f32 = 992.0;

    /// Distance from midfield to each Soccar goal floor center, in uu.
    pub(crate) const SOCCAR_GOAL_FLOOR_Y_UU: f32 = 5584.0;

    /// Half extents of a Soccar goal floor in X and Y, in Bullet units.
    pub(crate) const SOCCAR_GOAL_FLOOR_HALF_EXTENTS_BT: Vec2 = Vec2::new(17.694_72, 8.847_36);
}

/// Car mass, driving, jump/flip, boost, demo/bump, and spawn tuning.
pub mod car {
    use glam::Vec3A;

    use super::PhysicsCoefs;

    pub const MASS_BT: f32 = 180.0;

    /// Increase in each full hitbox dimension, in uu.
    pub(crate) const HITBOX_PADDING_UU: f32 = 2.5;

    /// Full hitbox sizes before padding, in uu.
    /// The order is Octane, Dominus, Plank, Breakout, Hybrid, Merc, Psyclops.
    pub(crate) const HITBOX_UNPADDED_SIZES_UU: [Vec3A; 7] = [
        Vec3A::new(118.007_38, 84.199_41, 36.159_073),
        Vec3A::new(127.926_78, 83.279_95, 31.3),
        Vec3A::new(128.819_78, 84.670_364, 29.394_402),
        Vec3A::new(131.492_36, 80.521, 30.3),
        Vec3A::new(127.019_19, 82.187_87, 34.159_073),
        Vec3A::new(120.720_23, 76.710_31, 41.659_073),
        Vec3A::new(118.007_38, 84.199_41, 36.159_073),
    ];

    pub const BASE_COEFS: PhysicsCoefs = PhysicsCoefs {
        friction: 0.3,
        restitution: 0.1,
    };

    pub const HIT_BALL_COEFS: PhysicsCoefs = PhysicsCoefs {
        friction: 2.0,
        restitution: 0.0,
    };

    pub const HIT_WORLD_COEFS: PhysicsCoefs = PhysicsCoefs {
        friction: 0.3,
        restitution: 0.3,
    };

    pub const HIT_CAR_COEFS: PhysicsCoefs = PhysicsCoefs {
        friction: 0.09,
        restitution: 0.1,
    };

    pub const MAX_SPEED: f32 = 2300.0;

    pub mod boost {
        pub const MAX: f32 = 100.0;
        /// Boost is consumed at 0.333 * 100 per second - not MAX / 3.
        pub const USED_PER_SECOND: f32 = 33.3;
        /// Minimum time we can be boosting for
        pub const MIN_TIME: f32 = 0.1;
        /// uu/s for vel (on the ground, also used airborne)
        pub const ACCEL_GROUND: f32 = 2975.0 / 3.0;
        /// uu/s for vel (airborne, paired with ground)
        pub const ACCEL_AIR: f32 = ACCEL_GROUND;
        /// Spawn boost is a literal 33.3, not `MAX / 3`.
        pub const SPAWN_AMOUNT: f32 = 33.3;
        /// Amount of boost recharged per second when recharging
        pub const RECHARGE_PER_SECOND: f32 = 10.0;
        /// Delay after the car stops boosting
        pub const RECHARGE_DELAY: f32 = 0.25;
    }

    /// Car can never exceed this angular velocity (radians/s)
    pub const MAX_ANG_SPEED: f32 = 5.5;

    pub mod supersonic {
        pub const START_SPEED: f32 = 2200.0;
        pub const MAINTAIN_MIN_SPEED: f32 = START_SPEED - 100.0;
        pub const MAINTAIN_MAX_TIME: f32 = 1.0;
    }

    pub mod demo {
        pub const YAW_LIMIT_DEG: f32 = 45.572994;
        pub const PITCH_LIMIT_DEG: f32 = 36.869896;
    }

    pub mod drive {
        use crate::shared::LinearPieceCurve;

        pub const THROTTLE_TORQUE_AMOUNT: f32 = super::MASS_BT * 400.0;
        pub const BRAKE_TORQUE_AMOUNT: f32 = super::MASS_BT * (14.25 + (1.0 / 3.));

        /// Total engine force before throttle and speed scaling.
        pub(crate) const ENGINE_FORCE_UU: f32 = 288_000.0;
        /// Total brake force at full brake input.
        pub(crate) const BRAKE_FORCE_UU: f32 = 10_500.0;

        /// Drive torque factor by signed forward speed in Unreal units per second.
        ///
        /// Keep the negative-speed segments. Using absolute speed can change
        /// the last bit of the result.
        pub(crate) const DRIVE_SPEED_TORQUE_FACTOR: LinearPieceCurve<5> = LinearPieceCurve::new([
            (-1410.0, 0.0),
            (-1400.0, 0.1),
            (0.0, 1.0),
            (1400.0, 0.1),
            (1410.0, 0.0),
        ]);
        /// If we are costing with less than this forward vel, we full-brake
        pub const STOPPING_FORWARD_VEL: f32 = 25.0;
        /// How much the brake is applied when coasting
        pub const COASTING_BRAKE_FACTOR: f32 = 0.15;
        /// If we are braking and moving faster than this, disable throttle
        pub const BRAKING_NO_THROTTLE_SPEED_THRESH: f32 = 0.01;
        /// Processed throttle input with magnitude up to this is ignored
        pub const THROTTLE_DEADZONE: f32 = 0.01;
        pub const THROTTLE_AIR_ACCEL: f32 = 200.0 / 3.0;

        pub const POWERSLIDE_RISE_RATE: f32 = 5.0;
        pub const POWERSLIDE_FALL_RATE: f32 = 2.0;
    }

    pub mod jump {
        pub const ACCEL: f32 = 4375.0 / 3.0;
        pub const IMMEDIATE_FORCE: f32 = 875.0 / 3.0;
        /// Minimum hold duration: 3 ticks (0.025 s @ 120 Hz)
        pub const MIN_TICKS: u32 = 3;
        /// Maximum hold duration: 24 ticks (0.2 s @ 120 Hz)
        pub const MAX_TICKS: u32 = 24;
        /// Minimum jump hold time in seconds. A grounded jump re-arms after
        /// this time plus the reset pad has elapsed.
        pub const MIN_HOLD_TIME: f32 = 0.0249;
        /// Extra ground time before a jump re-arms, in seconds.
        pub const GROUND_RESET_PAD: f32 = 1.0 / 40.0;
        /// Settled re-arm delay for steep contacts: 15 ticks (0.125 s).
        ///
        /// A jump that ends on a steep surface re-arms once `jump_time`
        /// passes this delay. The end tick counts as 1.
        pub const SETTLED_REARM_TICKS: u32 = 15;
        /// Ground re-arm delay in seconds. A jump that ends without a long
        /// airborne phase re-arms once this time has elapsed.
        pub const GROUND_REARM_TIME: f32 = MIN_HOLD_TIME + GROUND_RESET_PAD;
        /// Up-normal Z above which a wheel contact counts as flat ground for
        /// the short re-arm window. Steeper surfaces use the settled window.
        pub const FLAT_GROUND_NORMAL_Z: f32 = 0.707;
        /// Time after jump hold ends before the jump block can expire.
        pub const JUMP_BLOCK_TIME: f32 = 0.125;
        /// Can be at most 1.25 seconds after the jump is finished
        pub const DOUBLEJUMP_MAX_DELAY: f32 = 1.25;
    }

    pub mod flip {
        use glam::Vec3A;

        pub const Z_DAMP_120: f32 = 0.35;
        pub const Z_DAMP_MIN_SPEED: f32 = 1.0e-4;
        pub const Z_DAMP_START: f32 = 0.15;
        pub const Z_DAMP_END: f32 = 0.21;
        pub const TORQUE_TIME: f32 = 0.65;
        pub const TORQUE_MIN_TIME: f32 = 0.41;
        pub const PITCH_CANCEL_GATE_MIN_TIME: f32 = 0.041;
        pub const PITCHLOCK_TIME: f32 = 1.0;
        pub const PITCHLOCK_EXTRA_TIME: f32 = 0.3;
        pub const INITIAL_VEL_SCALE: f32 = 500.0;
        /// X: Left/Right
        /// Y: Forward/Backward
        pub const TORQUE: Vec3A = Vec3A::new(260.0, 224.0, 0.0);
        pub const FORWARD_IMPULSE_MAX_SPEED_SCALE: f32 = 1.0;
        pub const SIDE_IMPULSE_MAX_SPEED_SCALE: f32 = 1.9;
        pub const BACKWARD_IMPULSE_MAX_SPEED_SCALE: f32 = 2.5;
        pub const BACKWARD_IMPULSE_SCALE_X: f32 = 16.0 / 15.0;
    }

    pub mod air_control {
        use std::f32::consts::PI;

        use glam::Vec3A;

        pub const TORQUE: Vec3A = Vec3A::new(130., 95., 400.);
        pub const DAMPING: Vec3A = Vec3A::new(30., 20., 50.);

        const ROTATOR_TO_RAD: f32 = 2.0 * PI / (1 << 16) as f32;
        pub(crate) const TORQUE_UNIT_SCALE: f32 = 1000.0;
        pub const TORQUE_APPLY_SCALE: f32 = ROTATOR_TO_RAD * TORQUE_UNIT_SCALE;
        pub(crate) const DAMPING_RAD: Vec3A = {
            let [pitch, yaw, roll] = DAMPING.to_array();
            Vec3A::new(
                pitch * ROTATOR_TO_RAD,
                yaw * ROTATOR_TO_RAD,
                roll * ROTATOR_TO_RAD,
            )
        };
    }

    pub(crate) mod three_wheel {
        /// Position seed scale. Each coordinate rounds to 0.01 uu.
        pub(crate) const SEED_SCALE: f32 = 100.0;
        pub(crate) const SEED_INV_SCALE: f32 = 1.0 / SEED_SCALE;

        /// Minimum absolute torque component that changes angular velocity.
        pub(crate) const MIN_TORQUE: f32 = 1.0e-4;

        /// Jump torque frequency and amplitude pairs in pitch, yaw, roll order.
        pub(crate) const JUMP_TORQUE: [(f32, f32); 3] = [(1.0, 1.0); 3];

        /// Air boost torque frequency and amplitude pairs in pitch, yaw, roll order.
        pub(crate) const BOOST_AIR_TORQUE: [(f32, f32); 3] =
            [(1.0e-4, 1.0), (2.0e-4, 1.0), (3.0e-4, 2.0)];
    }

    pub mod autoflip {
        pub const IMPULSE: f32 = 200.0;
        pub const ANG_VEL_DELTA: f32 = 1000.0;
        pub const TIME: f32 = 0.4;

        /// Auto-flip recovery duration for three-wheel cars, in seconds.
        pub(crate) const THREE_WHEEL_TIME: f32 = 0.2;

        pub const NORM_Z_THRESH: f32 = 0.707;
        pub const ROLL_THRESH: f32 = 2.8;
        pub const UP_DOT_THRESH: f32 = -0.966;
    }

    pub mod autoroll {
        pub const FORCE: f32 = 100.0;
        pub const TORQUE: f32 = 80.0;
    }

    pub mod bump {
        pub const COOLDOWN_TIME: f32 = 0.25;
        pub const YAW_LIMIT_DEG: f32 = 70.0;
        pub const PITCH_LIMIT_DEG: f32 = 36.869896;
    }

    pub mod spawn {
        use std::f32::consts::{FRAC_PI_2, FRAC_PI_4};

        use crate::{GameMode, consts::CarSpawnPos};

        pub const REST_Z: f32 = 17.0;
        pub const RESPAWN_Z: f32 = 36.0;

        /// Kickoff spots per mode (Blue side; Orange is mirrored 180°).
        /// Extra cars overflow to [`get_respawn_locations`] with a +250 uu Y shift.
        #[must_use]
        pub const fn get_kickoff_spawn_locations(game_mode: GameMode) -> &'static [CarSpawnPos] {
            pub const LOCATIONS_SOCCAR: [CarSpawnPos; 5] = [
                CarSpawnPos::new(-2048., -2560., FRAC_PI_4 * 1.),
                CarSpawnPos::new(2048., -2560., FRAC_PI_4 * 3.),
                CarSpawnPos::new(-256., -3840., FRAC_PI_4 * 2.),
                CarSpawnPos::new(256., -3840., FRAC_PI_4 * 2.),
                CarSpawnPos::new(0., -4608., FRAC_PI_4 * 2.),
            ];
            pub const LOCATIONS_HOOPS: [CarSpawnPos; 5] = [
                CarSpawnPos::new(-1536., -3072., FRAC_PI_4 * 2.),
                CarSpawnPos::new(1536., -3072., FRAC_PI_4 * 2.),
                CarSpawnPos::new(-256., -2816., FRAC_PI_4 * 2.),
                CarSpawnPos::new(256., -2816., FRAC_PI_4 * 2.),
                CarSpawnPos::new(0., -3200., FRAC_PI_4 * 2.),
            ];
            pub const LOCATIONS_DROPSHOT: [CarSpawnPos; 5] = [
                CarSpawnPos::new(-1867., -2380., FRAC_PI_4 * 1.),
                CarSpawnPos::new(1867., -2380., FRAC_PI_4 * 3.),
                CarSpawnPos::new(-256., -3576., FRAC_PI_4 * 2.),
                CarSpawnPos::new(256., -3576., FRAC_PI_4 * 2.),
                CarSpawnPos::new(0., -4088., FRAC_PI_4 * 2.),
            ];
            pub const LOCATIONS_HEATSEEKER: [CarSpawnPos; 4] = [
                CarSpawnPos::new(-1000., -4620., FRAC_PI_2),
                CarSpawnPos::new(1000., -4620., FRAC_PI_2),
                CarSpawnPos::new(-2000., -4620., FRAC_PI_2),
                CarSpawnPos::new(2000., -4620., FRAC_PI_2),
            ];

            match game_mode {
                GameMode::Hoops => &LOCATIONS_HOOPS,
                GameMode::Dropshot => &LOCATIONS_DROPSHOT,
                GameMode::Heatseeker => &LOCATIONS_HEATSEEKER,
                _ => &LOCATIONS_SOCCAR,
            }
        }

        pub const RESPAWN_TIME: f32 = 3.0;

        /// Demo spawn heights in uu, in stock hitbox order.
        pub(crate) const BODY_RESPAWN_HEIGHTS_UU: [f32; 7] =
            [36.02, 36.01, 38.84, 36.0, 37.53, 35.05, 36.0];

        /// Demo-respawn spots per mode (Blue side; Orange is mirrored 180°).
        #[must_use]
        pub const fn get_respawn_locations(game_mode: GameMode) -> &'static [CarSpawnPos] {
            const LOCATIONS_SOCCAR: [CarSpawnPos; 4] = [
                CarSpawnPos::new(-2304., -4608., FRAC_PI_2),
                CarSpawnPos::new(-2688., -4608., FRAC_PI_2),
                CarSpawnPos::new(2304., -4608., FRAC_PI_2),
                CarSpawnPos::new(2688., -4608., FRAC_PI_2),
            ];
            const LOCATIONS_HOOPS: [CarSpawnPos; 4] = [
                CarSpawnPos::new(-1920., -3072., FRAC_PI_2),
                CarSpawnPos::new(-1152., -3072., FRAC_PI_2),
                CarSpawnPos::new(1920., -3072., FRAC_PI_2),
                CarSpawnPos::new(1152., -3072., FRAC_PI_2),
            ];
            const LOCATIONS_DROPSHOT: [CarSpawnPos; 4] = [
                CarSpawnPos::new(-2176., -3410., FRAC_PI_2),
                CarSpawnPos::new(-1152., -3100., FRAC_PI_2),
                CarSpawnPos::new(2176., -3410., FRAC_PI_2),
                CarSpawnPos::new(1152., -3100., FRAC_PI_2),
            ];

            match game_mode {
                GameMode::Hoops => &LOCATIONS_HOOPS,
                GameMode::Dropshot => &LOCATIONS_DROPSHOT,
                _ => &LOCATIONS_SOCCAR,
            }
        }
    }
}

/// Ball/puck radius, mass, drag, bounce, and kickoff-launch tuning.
pub mod ball {
    use super::PhysicsCoefs;
    use crate::{GameMode, consts::snowday};

    /// Ball radius in uu per mode (Snowday returns the puck radius).
    #[must_use]
    pub const fn get_radius(game_mode: GameMode) -> f32 {
        pub const RADIUS_SOCCAR: f32 = 91.24999;
        pub const RADIUS_HOOPS: f32 = 96.3831;
        pub const RADIUS_DROPSHOT: f32 = 100.2565;
        match game_mode {
            GameMode::Hoops => RADIUS_HOOPS,
            GameMode::Dropshot => RADIUS_DROPSHOT,
            GameMode::Snowday => snowday::PUCK_RADIUS,
            _ => RADIUS_SOCCAR,
        }
    }

    /// Ref: <https://www.reddit.com/r/RocketLeague/comments/bmje9l/comment/emxkwrl/?context=3>
    pub const MASS_BT: f32 = 30.000002; // Ball mass divided by 6
    /// Greater than ball radius because of arena mesh collision margin
    pub const REST_Z: f32 = 93.15;
    /// Ball can never exceed this angular velocity (radians/s)
    pub const MAX_ANG_SPEED: f32 = 6.0;
    /// Net-velocity drag multiplier
    pub const DRAG: f32 = 0.03;
    pub const COEFS: PhysicsCoefs = PhysicsCoefs {
        friction: 0.35,
        restitution: 0.6,
    };

    /// Z impulse applied to hoops ball on kickoff
    pub const HOOPS_LAUNCH_Z_VEL: f32 = 1000.0;
    pub const HOOPS_LAUNCH_DELAY: f32 = 0.265;

    pub const MAX_SPEED: f32 = 6000.0;

    pub mod car_hit_impulse {
        pub const FORWARD_SCALE: f32 = 0.65;
        pub const MAX_DELTA_VEL_UU: f32 = 4600.0;

        pub const Z_SCALE_NORMAL: f32 = 0.35;
        pub const Z_SCALE_HOOPS_GROUND: f32 = Z_SCALE_NORMAL * 1.55;
        pub const Z_SCALE_HOOPS_NORMAL_Z_THRESH: f32 = 0.1;
    }
}

/// Goal dimensions/scoring thresholds (uu) for Soccar and Hoops.
pub mod goal {
    use glam::Vec3A;

    use crate::{Team, shared::Aabb};

    pub const SOCCAR_GOAL_SCORE_BASE_THRESHOLD_Y: f32 = 5124.25;
    pub const SOCCAR_GOAL_HEIGHT: f32 = 642.775; // https://wiki.rlbot.org/v4/botmaking/useful-game-values/
    pub const SOCCAR_GOAL_HALF_WIDTH: f32 = 892.755; // https://wiki.rlbot.org/v4/botmaking/useful-game-values/
    pub const SOCCAR_GOAL_DEPTH: f32 = 880.0; // https://wiki.rlbot.org/v4/botmaking/useful-game-values/

    pub const HOOPS_GOAL_SCORE_THRESHOLD_Z: f32 = 270.0;

    /// Soccar goal volume for `goal_team` (uu, includes depth behind the line).
    #[must_use]
    pub const fn get_goal_aabb(goal_team: Team) -> Aabb {
        const FRONT_Y: f32 = SOCCAR_GOAL_SCORE_BASE_THRESHOLD_Y;
        const DEPTH: f32 = SOCCAR_GOAL_DEPTH;
        let (min_y, max_y) = if goal_team.is_blue() {
            (-FRONT_Y - DEPTH, -FRONT_Y)
        } else {
            (FRONT_Y, FRONT_Y + DEPTH)
        };
        Aabb::new(
            Vec3A::new(-SOCCAR_GOAL_HALF_WIDTH, min_y, 0.0),
            Vec3A::new(SOCCAR_GOAL_HALF_WIDTH, max_y, SOCCAR_GOAL_HEIGHT),
        )
    }

    /// Center of the goal mouth for `goal_team` (uu).
    #[must_use]
    pub const fn get_goal_face_center(goal_team: Team) -> Vec3A {
        Vec3A::new(
            0.0,
            SOCCAR_GOAL_SCORE_BASE_THRESHOLD_Y * goal_team.get_y_dir(),
            SOCCAR_GOAL_HEIGHT / 2.0,
        )
    }
}

/// Bullet vehicle suspension/wheel solver constants (internal tuning).
pub mod bullet_vehicle {
    pub const SUSPENSION_STIFFNESS: f32 = 500.0;
    pub const WHEELS_DAMPING_COMPRESSION: f32 = 25.0;
    pub const WHEELS_DAMPING_RELAXATION: f32 = 40.0;
    pub const MAX_SUSPENSION_TRAVEL: f32 = 12.0;
    /// Stock axle rest height uses a hundredth-of-a-uu grid.
    pub(crate) const AXLE_REST_HEIGHT_SCALE: f32 = 100.0;
    pub const SUSPENSION_SUBTRACTION: f32 = 0.05;
    /// Pushback step in seconds for a wheel on another car.
    pub(crate) const WHEEL_CAR_PUSHBACK_STEP: f32 = 1.0 / 60.0;
    /// Fraction of wheel penetration to correct in one pushback step.
    pub(crate) const WHEEL_CAR_PUSHBACK_ERROR_REDUCTION: f32 = 0.2;
}

/// Piecewise driving/bump curves (sampled with `get_output`, clamped at ends).
pub mod curves {
    use super::LinearPieceCurve;

    pub const STEER_ANGLE_FROM_SPEED: LinearPieceCurve<6> = LinearPieceCurve::new([
        (0., 0.53356),
        (500., 0.31930),
        (1000., 0.18203),
        (1500., 0.10570),
        (1750., 0.08507),
        (3000., 0.03454),
    ]);
    /// Psyclops steering angle in radians for forward speed in uu/s.
    ///
    /// The final point repeats to fill the six-point curve used by car configs.
    pub const STEER_ANGLE_FROM_SPEED_THREEWHEEL: LinearPieceCurve<6> = LinearPieceCurve::new([
        (0., 0.342_473),
        (2300., 0.034_837),
        (2300., 0.034_837),
        (2300., 0.034_837),
        (2300., 0.034_837),
        (2300., 0.034_837),
    ]);
    /// Plank steering angle in radians for forward speed in uu/s.
    ///
    /// The knots match recorded wheel steering.
    pub const PLANK_STEER_ANGLE_FROM_SPEED: LinearPieceCurve<6> = LinearPieceCurve::new([
        (0., 0.529_582),
        (500., 0.317_619),
        (1000., 0.181_425),
        (1500., 0.105_480),
        (1750., 0.084_926),
        (3000., 0.034_519),
    ]);
    pub const POWERSLIDE_STEER_ANGLE_FROM_SPEED: LinearPieceCurve<2> =
        LinearPieceCurve::new([(0., 0.39235), (2500., 0.12610)]);
    /// Plank powerslide steering angle in radians for forward speed in uu/s.
    ///
    /// The knots match recorded wheel steering.
    pub const PLANK_POWERSLIDE_STEER_ANGLE_FROM_SPEED: LinearPieceCurve<2> =
        LinearPieceCurve::new([(0., 0.389_930), (2500., 0.125_785)]);

    type SteeringCurves = (LinearPieceCurve<6>, LinearPieceCurve<2>);

    /// Store radian curves for the public config and exact degree curves for
    /// stock steering. Converting before the steering calculation changes the
    /// result's low bits.
    pub(crate) struct SteeringProfile {
        pub(crate) radians: SteeringCurves,
        degrees: SteeringCurves,
        three_wheels_only: bool,
    }

    impl SteeringProfile {
        const fn four_wheel(steer: [f32; 6], powerslide: [f32; 2]) -> Self {
            let [a, b, c, d, e, f] = steer;
            let steer = [
                (0.0, a),
                (500.0, b),
                (1000.0, c),
                (1500.0, d),
                (1750.0, e),
                (3000.0, f),
            ];
            let powerslide = [(0.0, powerslide[0]), (2500.0, powerslide[1])];
            Self {
                radians: (radian_curve(steer), radian_curve(powerslide)),
                degrees: (
                    LinearPieceCurve::new(steer),
                    LinearPieceCurve::new(powerslide),
                ),
                three_wheels_only: false,
            }
        }
    }

    const fn radian_curve<const N: usize>(mut points: [(f32, f32); N]) -> LinearPieceCurve<N> {
        let mut index = 0;
        while index < N {
            points[index].1 = points[index].1.to_radians();
            index += 1;
        }
        LinearPieceCurve::new(points)
    }

    const DEFAULT_STEERING: SteeringProfile = SteeringProfile {
        radians: (STEER_ANGLE_FROM_SPEED, POWERSLIDE_STEER_ANGLE_FROM_SPEED),
        ..SteeringProfile::four_wheel(
            [
                30.570_51,
                18.294_262,
                10.429_57,
                6.055_888,
                4.874_049,
                1.979_178_7,
            ],
            [22.478_458, 7.224_311_4],
        )
    };
    const PLANK_STEERING: SteeringProfile = SteeringProfile {
        radians: (
            PLANK_STEER_ANGLE_FROM_SPEED,
            PLANK_POWERSLIDE_STEER_ANGLE_FROM_SPEED,
        ),
        ..SteeringProfile::four_wheel(
            [
                30.342_71,
                18.198_126,
                10.394_84,
                6.043_498_5,
                4.865_903_4,
                1.977_787_5,
            ],
            [22.341_326, 7.206_938_7],
        )
    };
    const LEGACY_PSYCLOPS_STEERING: SteeringProfile = {
        let mut steer = [(2300.0, 1.995_935_4); 6];
        steer[0] = (0.0, 19.622_27);
        SteeringProfile {
            radians: (
                STEER_ANGLE_FROM_SPEED_THREEWHEEL,
                POWERSLIDE_STEER_ANGLE_FROM_SPEED,
            ),
            degrees: (LinearPieceCurve::new(steer), DEFAULT_STEERING.degrees.1),
            three_wheels_only: true,
        }
    };
    const PSYCLOPS_STEERING: SteeringProfile = {
        let powerslide = [(0.0, 24.427_292), (2500.0, 7.443_766)];
        SteeringProfile {
            radians: (STEER_ANGLE_FROM_SPEED_THREEWHEEL, radian_curve(powerslide)),
            degrees: (
                LEGACY_PSYCLOPS_STEERING.degrees.0,
                LinearPieceCurve::new(powerslide),
            ),
            ..LEGACY_PSYCLOPS_STEERING
        }
    };

    /// Stock curves in `CarBodyPreset::ALL` order.
    pub(crate) const PRESET_STEERING: [&SteeringProfile; 7] = [
        &DEFAULT_STEERING, // Octane
        &SteeringProfile::four_wheel(
            // Dominus
            [
                29.923_81,
                18.018_766,
                10.329_229,
                6.019_903,
                4.850_355,
                1.975_116_6,
            ],
            [22.086_9, 7.173_928_3],
        ),
        &PLANK_STEERING,
        &SteeringProfile::four_wheel(
            // Breakout
            [
                30.559_761,
                18.289_745,
                10.427_944,
                6.055_31,
                4.873_669,
                1.979_113_8,
            ],
            [22.472_004, 7.223_500_3],
        ),
        &SteeringProfile::four_wheel(
            // Hybrid
            [
                30.580_456,
                18.298_435,
                10.431_071,
                6.056_422,
                4.874_399,
                1.979_238_4,
            ],
            [22.484_425, 7.225_061],
        ),
        &DEFAULT_STEERING, // Merc
        &PSYCLOPS_STEERING,
    ];

    /// Match the stored curve pair, not the preset name. A saved Psyclops
    /// can still use the old shared powerslide curve.
    pub(crate) fn stock_steering_degrees(
        steer: &LinearPieceCurve<6>,
        powerslide: &LinearPieceCurve<2>,
        three_wheels: bool,
    ) -> Option<(&'static LinearPieceCurve<6>, &'static LinearPieceCurve<2>)> {
        PRESET_STEERING
            .iter()
            .copied()
            .chain([&LEGACY_PSYCLOPS_STEERING])
            .find(|profile| {
                (three_wheels || !profile.three_wheels_only)
                    && profile.radians.0 == *steer
                    && profile.radians.1 == *powerslide
            })
            .map(|profile| (&profile.degrees.0, &profile.degrees.1))
    }

    pub const DRIVE_SPEED_TORQUE_FACTOR: LinearPieceCurve<3> =
        LinearPieceCurve::new([(0., 1.0), (1400., 0.1), (1410., 0.0)]);
    pub const NON_STICKY_FRICTION_FACTOR: LinearPieceCurve<3> =
        LinearPieceCurve::new([(0., 0.1), (0.707, 0.5), (1., 1.0)]);
    pub const LAT_FRICTION: LinearPieceCurve<2> = LinearPieceCurve::new([(0., 1.0), (1., 0.2)]);
    pub const LAT_FRICTION_THREEWHEEL: LinearPieceCurve<2> =
        LinearPieceCurve::new([(0., 0.30), (1., 0.25)]);
    pub const HANDBRAKE_LAT_FRICTION_FACTOR: LinearPieceCurve<1> =
        LinearPieceCurve::new([(0., 0.1)]);
    pub const HANDBRAKE_LONG_FRICTION_FACTOR: LinearPieceCurve<2> =
        LinearPieceCurve::new([(0., 0.5), (1., 0.9)]);
    pub const BALL_CAR_EXTRA_IMPULSE_FACTOR: LinearPieceCurve<5> = LinearPieceCurve::new([
        (0., 0.65),
        (500., 0.65),
        (1400., 0.60),
        (2300., 0.55),
        (4600., 0.30),
    ]);

    // Interpolate the impulse before scaling by mass to retain its low bits.
    pub(crate) const BUMP_IMPULSE_GROUND: LinearPieceCurve<3> =
        LinearPieceCurve::new([(0.0, 150.0), (1400.0, 200_000.0), (2200.0, 275_000.0)]);
    pub(crate) const BUMP_IMPULSE_AIR: LinearPieceCurve<3> =
        LinearPieceCurve::new([(0.0, 150.0), (1400.0, 250_000.0), (2200.0, 350_000.0)]);
    pub(crate) const BUMP_IMPULSE_UP: LinearPieceCurve<3> =
        LinearPieceCurve::new([(0.0, 50.0), (1400.0, 50_000.0), (2200.0, 75_000.0)]);

    pub const BUMP_VEL_AMOUNT_GROUND: LinearPieceCurve<3> = LinearPieceCurve::new([
        (0., (150.0 / 180.0)),
        (1400., (200000.0 / 180.0)),
        (2200., (275000.0 / 180.0)),
    ]);
    pub const BUMP_VEL_AMOUNT_AIR: LinearPieceCurve<3> = LinearPieceCurve::new([
        (0., (150.0 / 180.0)),
        (1400., (250000.0 / 180.0)),
        (2200., (350000.0 / 180.0)),
    ]);
    pub const BUMP_UPWARD_VEL_AMOUNT: LinearPieceCurve<3> = LinearPieceCurve::new([
        (0., (50.0 / 180.0)),
        (1400., (50000.0 / 180.0)),
        (2200., (75000.0 / 180.0)),
    ]);
}

/// Heatseeker seek speeds, turn blends, wall-bounce rules, kickoff state.
pub mod heatseeker {
    use std::f32::consts::PI;

    use glam::Vec3A;

    /// Initial target speed from kickoff (goes to 2985 after the first touch)
    pub const INITIAL_TARGET_SPEED: f32 = 2900.0;
    /// Increase of target speed each touch
    pub const TARGET_SPEED_INCREMENT: f32 = 85.0;
    /// Minimum time between touches to speed up
    pub const MIN_SPEEDUP_INTERVAL: f32 = 1.0;
    /// Y of target point in goal
    pub const TARGET_Y: f32 = 5120.0;
    /// Height of target point in goal
    pub const TARGET_Z: f32 = 320.0;
    /// Interpolation of horizontal (X+Y) turning
    pub const HORIZONTAL_BLEND: f32 = 1.45;
    /// Interpolation of vertical (Z) turning
    pub const VERTICAL_BLEND: f32 = 0.78;
    /// Interpolation of acceleration towards target speed
    pub const SPEED_BLEND: f32 = 0.3;
    /// Maximum pitch angle of turning
    pub const MAX_TURN_PITCH: f32 = 7000.0 * PI / (1 << 15) as f32;
    /// Maximum speed the ball can seek at (different from `ball::MAX_SPEED`).
    pub const MAX_SPEED: f32 = 4600.0;
    /// Threshold of wall collision Y backwall distance to change goal targets
    pub const WALL_BOUNCE_CHANGE_Y_THRESH: f32 = 300.0;
    /// Threshold of Y normal to trigger bounce-back
    pub const WALL_BOUNCE_CHANGE_Y_NORMAL: f32 = 0.5;
    /// Scale of the extra wall bounce impulse
    pub const WALL_BOUNCE_FORCE_SCALE: f32 = 1.0 / 3.0;
    /// Fraction of upward bounce impulse that goes straight up
    pub const WALL_BOUNCE_UP_FRAC: f32 = 0.3;
    pub const BALL_START_POS: Vec3A = Vec3A::new(-1000., -2220., 92.75);
    pub const BALL_START_VEL: Vec3A = Vec3A::new(0., -65., 650.);
}

/// Snowday puck shape, mass, stick force, and bounce coefficients.
pub mod snowday {
    use super::PhysicsCoefs;

    /// Real puck radius varies a bit from point to point, but it shouldn't matter
    pub const PUCK_RADIUS: f32 = 114.25;
    pub const PUCK_HEIGHT: f32 = 62.5;
    /// Number of points on each circle of the cylinder
    pub const PUCK_CIRCLE_POINT_AMOUNT: u8 = 20;
    pub const PUCK_MASS_BT: f32 = 50.0;
    pub const PUCK_GROUND_STICK_FORCE: f32 = 70.0;
    pub const PUCK_COEFS: PhysicsCoefs = PhysicsCoefs {
        friction: 0.1,
        restitution: 0.3,
    };
}

/// Dropshot launch, charge thresholds, damage timing, and tile geometry.
pub mod dropshot {
    use super::{BT_TO_UU, Vec3A};

    pub const BALL_LAUNCH_Z_VEL: f32 = 985.0;
    pub const BALL_LAUNCH_DELAY: f32 = 0.26;
    /// Minimum downward speed to damage tiles
    pub const MIN_DOWNWARD_SPEED_TO_DAMAGE: f32 = 250.0;
    /// Minimum relative speed between the car and the ball for a hit to add force
    pub const MIN_CHARGE_HIT_SPEED: f32 = 500.0;
    /// Maximum force that the ball can absorb in a short time
    pub const MAX_RECENT_HIT_FORCE: f32 = 2500.0;
    /// Decrease of the recent hit force per second
    pub const RECENT_HIT_FORCE_DECAY: f32 = 2500.0;
    /// Last tick after a charge reset in which a repeated hit by the same car adds no force
    pub const REPEAT_HIT_BLOCK_TICKS: u64 = 12;
    /// Minimum absorbed force to charge/"break open" the ball
    pub const MIN_ABSORBED_FORCE_FOR_CHARGE: f32 = 2500.0;
    /// Minimum absorbed force to super-charge the ball
    pub const MIN_ABSORBED_FORCE_FOR_SUPERCHARGE: f32 = 11000.0;
    /// Minimum time between damaging tiles
    pub const MIN_DAMAGE_INTERVAL: f32 = 0.1;
    pub const TILE_WIDTH_X: f32 = TILE_HEXAGON_VERTS_BT[1].to_array()[0] * 2.0 * BT_TO_UU;
    pub const ROW_OFFSET_Y: f32 = (TILE_HEXAGON_VERTS_BT[3].to_array()[1]
        + TILE_HEXAGON_VERTS_BT[4].to_array()[1])
        * BT_TO_UU;
    pub const TILE_OFFSET_Y: f32 = 2.54736 * BT_TO_UU;
    pub const NUM_TILES_PER_TEAM: usize = 70;
    pub const TEAM_AMOUNT: i32 = 2;
    /// Number descends each row
    pub const TILES_IN_FIRST_ROW: u8 = 13;
    pub const TILES_IN_LAST_ROW: u8 = 7;
    pub const NUM_TILE_ROWS: u8 = TILES_IN_FIRST_ROW - TILES_IN_LAST_ROW + 1;
    pub const TILE_HEXAGON_AABB_MAX: Vec3A = Vec3A::new(7.6643, 8.85, 0.);
    pub const TILE_HEXAGON_VERTS_BT: [Vec3A; 6] = [
        Vec3A::new(0.0, -8.85, 0.),
        Vec3A::new(7.6643, -4.425, 0.),
        Vec3A::new(7.6643, 4.425, 0.),
        Vec3A::new(0.0, 8.85, 0.),
        Vec3A::new(-7.6643, 4.425, 0.),
        Vec3A::new(-7.6643, -4.425, 0.),
    ];
}

/// Boost-pad hitbox sizes, cooldowns/amounts, and per-mode layouts (uu).
pub mod boost_pads {
    use super::{GameMode, UU_TO_BT, Vec3A};

    // TODO: Do something about repetitive small/big pairs
    /// Pad trigger cylinder height (uu).
    pub const CYL_HEIGHT: f32 = 95.0;
    pub const CYL_RAD_BIG: f32 = 208.0;
    pub const CYL_RAD_SMALL: f32 = 176.0;
    pub const BOX_HEIGHT: f32 = 64.0;
    pub const BOX_RAD_BIG: f32 = 160.0;
    pub const BOX_RAD_SMALL: f32 = 96.0;

    /// Half-height of the pickup sweep cylinder (uu).
    pub(crate) const SWEEP_HALF_HEIGHT: f32 = 96.0;
    /// Half-height of the pickup sweep cylinder (Bullet units).
    pub(crate) const SWEEP_HALF_HEIGHT_BT: f32 = SWEEP_HALF_HEIGHT * UU_TO_BT;
    /// Distance from a big pad position down to the sweep center (uu).
    pub(crate) const SWEEP_CENTER_OFFSET_BIG: f32 = 1.0;
    /// Distance from a small pad position down to the sweep center (uu).
    pub(crate) const SWEEP_CENTER_OFFSET_SMALL: f32 = 5.92;
    /// Maximum travel between samples before the sweep discards history (uu).
    pub(crate) const MAX_SWEEP_TRAVEL: f32 = 240.0;
    /// Maximum travel between samples (Bullet units).
    pub(crate) const MAX_SWEEP_TRAVEL_BT: f32 = MAX_SWEEP_TRAVEL * UU_TO_BT;
    /// Squared maximum travel between samples (squared Bullet units).
    pub(crate) const MAX_SWEEP_TRAVEL_SQ_BT: f32 = MAX_SWEEP_TRAVEL_BT * MAX_SWEEP_TRAVEL_BT;

    pub const COOLDOWN_BIG: f32 = 10.0;
    pub const COOLDOWN_SMALL: f32 = 4.0;
    pub const BOOST_AMOUNT_BIG: f32 = 100.0;
    pub const BOOST_AMOUNT_SMALL: f32 = 12.0;

    /// Pad positions (uu) for a mode/size class. Soccar layouts cover
    /// Heatseeker/Snowday/Dropshot fallbacks; Hoops has its own 14+6.
    /// Order is arena order (do not rely on big/small grouping).
    #[must_use]
    pub const fn get_locations(game_mode: GameMode, is_big: bool) -> &'static [Vec3A] {
        const LOCS_SMALL_SOCCAR: [Vec3A; 28] = [
            Vec3A::new(0., -4240., 70.),
            Vec3A::new(-1792., -4184., 70.),
            Vec3A::new(1792., -4184., 70.),
            Vec3A::new(-940., -3308., 70.),
            Vec3A::new(940., -3308., 70.),
            Vec3A::new(0., -2816., 70.),
            Vec3A::new(-3584., -2484., 70.),
            Vec3A::new(3584., -2484., 70.),
            Vec3A::new(-1788., -2302., 70.),
            Vec3A::new(1788., -2302., 70.),
            Vec3A::new(-2048., -1036., 70.),
            Vec3A::new(0., -1024., 70.),
            Vec3A::new(2048., -1036., 70.),
            Vec3A::new(-1024., 0., 70.),
            Vec3A::new(1024., 0., 70.),
            Vec3A::new(-2048., 1036., 70.),
            Vec3A::new(0., 1024., 70.),
            Vec3A::new(2048., 1036., 70.),
            Vec3A::new(-1788., 2302., 70.),
            Vec3A::new(1788., 2302., 70.),
            Vec3A::new(-3584., 2484., 70.),
            Vec3A::new(3584., 2484., 70.),
            Vec3A::new(0., 2816., 70.),
            Vec3A::new(-940., 3308., 70.),
            Vec3A::new(940., 3308., 70.),
            Vec3A::new(-1792., 4184., 70.),
            Vec3A::new(1792., 4184., 70.),
            Vec3A::new(0., 4240., 70.),
        ];
        const LOCS_BIG_SOCCAR: [Vec3A; 6] = [
            Vec3A::new(-3584., 0., 73.),
            Vec3A::new(3584., 0., 73.),
            Vec3A::new(-3072., 4096., 73.),
            Vec3A::new(3072., 4096., 73.),
            Vec3A::new(-3072., -4096., 73.),
            Vec3A::new(3072., -4096., 73.),
        ];

        const LOCS_SMALL_HOOPS: [Vec3A; 14] = [
            Vec3A::new(1536., -1024., 64.),
            Vec3A::new(-1280., -2304., 64.),
            Vec3A::new(0., -2816., 64.),
            Vec3A::new(-1536., -1024., 64.),
            Vec3A::new(1280., -2304., 64.),
            Vec3A::new(-512., 512., 64.),
            Vec3A::new(-1536., 1024., 64.),
            Vec3A::new(1536., 1024., 64.),
            Vec3A::new(1280., 2304., 64.),
            Vec3A::new(0., 2816., 64.),
            Vec3A::new(512., 512., 64.),
            Vec3A::new(512., -512., 64.),
            Vec3A::new(-512., -512., 64.),
            Vec3A::new(-1280., 2304., 64.),
        ];
        const LOCS_BIG_HOOPS: [Vec3A; 6] = [
            Vec3A::new(-2176., 2944., 72.),
            Vec3A::new(2176., -2944., 72.),
            Vec3A::new(-2176., -2944., 72.),
            Vec3A::new(-2432., 0., 72.),
            Vec3A::new(2432., 0., 72.),
            Vec3A::new(2175.99, 2944., 72.),
        ];

        match game_mode {
            GameMode::Hoops => {
                if is_big {
                    &LOCS_BIG_HOOPS
                } else {
                    &LOCS_SMALL_HOOPS
                }
            }
            _ => {
                if is_big {
                    &LOCS_BIG_SOCCAR
                } else {
                    &LOCS_SMALL_SOCCAR
                }
            }
        }
    }
}

/// Network quantization scales for position/velocity/angular velocity.
pub mod quantize {
    pub const POS_SCALE: f32 = 100.0;
    pub const VEL_SCALE: f32 = 100.0;
    pub const ANG_VEL_SCALE: f32 = 10000.0;
}
