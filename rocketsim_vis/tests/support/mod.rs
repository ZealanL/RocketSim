//! Deterministic protocol 1 frame used to generate and check the wire fixture.
//!
//! The frame uses only public simulation types that the 0.4 API change keeps
//! stable. It contains mixed car presets, later payload fields, scene
//! metadata, and non-default car cache observations.

use glam::EulerRot;
use rocketsim::{
    ActivationState, ArenaState, BallState, BoostPadConfig, BoostPadState, CarBodyConfig,
    CarControls, CarCore, CarInfo, CarState, DropshotInfo, GameMode, HeatseekerInfo, Mat3A,
    PhysState, Team, TileDamageState, TileStates, Vec3A, consts::boost_pads::get_locations,
};
use rocketsim_vis::proto::{MeshData, SceneMetadata, VisFrame};

/// Frame duration in seconds (`TICK_TIME`).
pub const FRAME_DT: f32 = 1.0 / 120.0;
/// Simulation update clock stored after `dt` in the frame.
pub const FRAME_DEBUG_TICK: u64 = 987_654;
/// Arena tick count.
pub const STATE_TICK: u64 = 12_345;

/// Build the representative pre-change frame.
///
/// The caller must encode this value with [`rocketsim_vis::proto::encode_sim`]
/// as `SimMsg::Frame`.
pub fn representative_frame() -> VisFrame {
    let mut state = ArenaState::new_empty(GameMode::Dropshot);
    state.tick_count = STATE_TICK;

    state.cars = vec![
        (
            CarInfo {
                idx: 0,
                team: Team::Blue,
                config: CarBodyConfig::OCTANE,
            },
            car_state(
                CarCore::grounded(
                    phys(
                        [-2048.0, -2560.0, 17.001],
                        0.75,
                        [1200.0, -350.0, 0.0],
                        [0.0, 0.0, 1.25],
                    ),
                    63.5,
                )
                .with_controls(CarControls {
                    throttle: 1.0,
                    steer: 0.25,
                    boost: true,
                    ..CarControls::DEFAULT
                }),
                true,
                [true, true, false, false],
                CarControls {
                    steer: -0.5,
                    ..CarControls::DEFAULT
                },
            ),
        ),
        (
            CarInfo {
                idx: 1,
                team: Team::Orange,
                config: CarBodyConfig::DOMINUS,
            },
            car_state(
                CarCore::jumping(
                    phys(
                        [1024.0, 2048.0, 384.5],
                        -0.5,
                        [350.0, 600.0, 450.0],
                        [1.5, -0.25, 0.75],
                    ),
                    7,
                )
                .with_boost(21.25)
                .with_controls(CarControls {
                    throttle: 0.5,
                    pitch: 0.25,
                    jump: true,
                    boost: true,
                    ..CarControls::DEFAULT
                }),
                false,
                [false, false, false, false],
                CarControls {
                    boost: true,
                    ..CarControls::DEFAULT
                },
            ),
        ),
        (
            CarInfo {
                idx: 2,
                team: Team::Blue,
                config: CarBodyConfig::PSYCLOPS,
            },
            car_state(
                CarCore::flipping(
                    phys(
                        [3072.0, -1024.0, 96.75],
                        1.25,
                        [-800.0, 125.0, -60.0],
                        [-2.0, 0.5, 3.0],
                    ),
                    Vec3A::new(-0.25, 0.5, 0.75),
                )
                .with_boost(0.0)
                .with_controls(CarControls {
                    roll: 0.75,
                    handbrake: true,
                    ..CarControls::DEFAULT
                }),
                false,
                [false, false, true, false],
                CarControls {
                    roll: -0.75,
                    ..CarControls::DEFAULT
                },
            ),
        ),
    ];

    // Public fields that arrive after the cache in the car state layout.
    state.cars[0].1.bump_cooldown_timer = 1.25;
    state.cars[0].1.bump_cooldown_victim = Some(2);
    state.cars[0].1.last_extra_hit_tick = Some(500);
    state.cars[1].1.air_time = 0.625;
    state.cars[2].1.demo_respawn_timer = 2.5;

    state.ball = ball_state();
    state.boost_pads = boost_pads();
    state.tile_states = Some(tile_states());

    VisFrame {
        state,
        dt: FRAME_DT,
        debug_tick: FRAME_DEBUG_TICK,
        scene: Some(scene_metadata()),
    }
}

/// Check the decoded values that the fixture must preserve.
pub fn assert_representative_frame(frame: &VisFrame) {
    assert_eq!(frame.dt.to_bits(), FRAME_DT.to_bits());
    assert_eq!(frame.debug_tick, FRAME_DEBUG_TICK);

    let state = &frame.state;
    assert_eq!(state.game_mode(), GameMode::Dropshot);
    assert_eq!(state.tick_count, STATE_TICK);
    assert_eq!(state.cars.len(), 3);

    let expected = [
        (0, Team::Blue, CarBodyConfig::OCTANE),
        (1, Team::Orange, CarBodyConfig::DOMINUS),
        (2, Team::Blue, CarBodyConfig::PSYCLOPS),
    ];
    for ((info, _), (idx, team, config)) in state.cars.iter().zip(expected) {
        assert_eq!(info.idx, idx);
        assert_eq!(info.team, team);
        assert_eq!(
            serde_json::to_value(info.config).unwrap(),
            serde_json::to_value(config).unwrap(),
            "decoded car config must keep the legacy field layout"
        );
    }

    let car = &state.cars[0].1;
    assert_eq!(car.phys.pos, Vec3A::new(-2048.0, -2560.0, 17.001));
    assert_eq!(car.boost.to_bits(), 63.5f32.to_bits());
    assert!(car.is_on_ground());
    assert_eq!(car.num_wheels_in_contact(), 2);
    assert_eq!(car.prev_controls().steer.to_bits(), (-0.5f32).to_bits());
    assert_eq!(car.bump_cooldown_timer.to_bits(), 1.25f32.to_bits());
    assert_eq!(car.bump_cooldown_victim, Some(2));
    assert_eq!(car.last_extra_hit_tick, Some(500));

    let car = &state.cars[1].1;
    assert!(car.has_jumped);
    assert!(car.is_jumping);
    assert_eq!(car.jump_ticks, 7);
    assert_eq!(car.boost.to_bits(), 21.25f32.to_bits());
    assert!(!car.is_on_ground());
    assert_eq!(car.num_wheels_in_contact(), 0);
    assert_eq!(car.air_time.to_bits(), 0.625f32.to_bits());

    let car = &state.cars[2].1;
    assert!(car.has_flipped);
    assert!(car.is_flipping);
    assert_eq!(car.flip_rel_torque, Vec3A::new(-0.25, 0.5, 0.75));
    assert_eq!(car.num_wheels_in_contact(), 1);
    assert_eq!(car.demo_respawn_timer.to_bits(), 2.5f32.to_bits());

    let ball = &state.ball;
    assert_eq!(ball.phys.pos, Vec3A::new(12.5, -345.25, 93.0));
    assert_eq!(ball.phys.vel, Vec3A::new(750.0, -125.5, 400.25));
    assert_eq!(ball.hs_info.cur_target_speed.to_bits(), 2775.5f32.to_bits());
    assert_eq!(ball.hs_info.y_target_dir, -1);
    assert_eq!(ball.ds_info.charge_level, 2);
    assert_eq!(ball.ds_info.last_damage_tick, Some(4321));
    assert_eq!(ball.tick_count_since_kickoff, 1234);
    assert_eq!(ball.activation_state, ActivationState::WantsDeactivation);
    assert_eq!(ball.deactivation_time.to_bits(), 0.625f32.to_bits());

    assert_eq!(state.boost_pads.len(), 34);
    assert_eq!(state.boost_pads[0].1.touching_car_idxs, vec![0, 2]);
    assert_eq!(state.boost_pads[1].1.cooldown.to_bits(), 3.5f32.to_bits());
    assert_eq!(state.boost_pads[8].1.touching_car_idxs, vec![1]);

    let tiles = state.tile_states.as_ref().expect("tile states");
    assert_eq!(tiles.states[0][0], TileDamageState::Damaged);
    assert_eq!(tiles.states[0][1], TileDamageState::Broken);
    assert_eq!(tiles.states[0][2], TileDamageState::Full);
    assert_eq!(tiles.states[1][69], TileDamageState::Damaged);

    let scene = frame.scene.as_ref().expect("scene metadata");
    assert_eq!(scene.game_mode, GameMode::Dropshot);
    assert!(scene.validate());
    assert_eq!(scene.meshes.len(), 2);
    assert_eq!(scene.meshes[0].vertices.len(), 4);
    assert_eq!(scene.meshes[0].indices, vec![0, 1, 2, 2, 3, 0]);
    assert_eq!(scene.meshes[1].vertices.len(), 3);
    assert_eq!(scene.meshes[1].indices, vec![0, 1, 2]);
}

fn phys(pos: [f32; 3], yaw: f32, vel: [f32; 3], ang_vel: [f32; 3]) -> PhysState {
    PhysState {
        pos: Vec3A::from_array(pos),
        rot_mat: Mat3A::from_euler(EulerRot::XYZ, yaw * 0.25, yaw, yaw * 0.5),
        vel: Vec3A::from_array(vel),
        ang_vel: Vec3A::from_array(ang_vel),
    }
}

fn car_state(
    core: CarCore,
    is_on_ground: bool,
    wheel_contacts: [bool; 4],
    prev_controls: CarControls,
) -> CarState {
    let mut state = CarState::from(core);
    // Import non-default cache observations without a simulation step.
    state.set_contact_flags(is_on_ground, wheel_contacts);
    state.set_prev_controls(prev_controls);
    state
}

fn ball_state() -> BallState {
    let mut ball = BallState::DEFAULT;
    ball.phys = PhysState {
        pos: Vec3A::new(12.5, -345.25, 93.0),
        rot_mat: Mat3A::from_euler(EulerRot::XYZ, 0.125, -0.5, 0.75),
        vel: Vec3A::new(750.0, -125.5, 400.25),
        ang_vel: Vec3A::new(0.5, 1.25, -2.0),
    };
    ball.hs_info = HeatseekerInfo {
        y_target_dir: -1,
        cur_target_speed: 2775.5,
        time_since_hit: 0.375,
    };
    ball.ds_info = DropshotInfo {
        charge_level: 2,
        accumulated_hit_force: 4321.5,
        y_target_dir: 1,
        last_damage_tick: Some(4321),
    };
    ball.tick_count_since_kickoff = 1234;
    ball.activation_state = ActivationState::WantsDeactivation;
    ball.deactivation_time = 0.625;
    ball
}

fn boost_pads() -> Vec<(BoostPadConfig, BoostPadState)> {
    let mut pads = Vec::new();
    for &pos in get_locations(GameMode::Dropshot, false) {
        pads.push((
            BoostPadConfig { pos, is_big: false },
            BoostPadState::default(),
        ));
    }
    for &pos in get_locations(GameMode::Dropshot, true) {
        pads.push((
            BoostPadConfig { pos, is_big: true },
            BoostPadState::default(),
        ));
    }

    pads[0].1 = BoostPadState {
        touching_car_idxs: vec![0, 2],
        cooldown: 1.75,
    };
    pads[1].1.cooldown = 3.5;
    pads[8].1.touching_car_idxs = vec![1];
    pads
}

fn tile_states() -> TileStates {
    let mut tiles = TileStates::DEFAULT;
    tiles.states[0][0] = TileDamageState::Damaged;
    tiles.states[0][1] = TileDamageState::Broken;
    tiles.states[1][69] = TileDamageState::Damaged;
    tiles
}

fn scene_metadata() -> SceneMetadata {
    let mut scene = SceneMetadata::empty(GameMode::Dropshot);
    scene.meshes.push(MeshData {
        vertices: vec![
            [-4096.0, -5120.0, 0.0],
            [4096.0, -5120.0, 0.0],
            [4096.0, 5120.0, 0.0],
            [-4096.0, 5120.0, 0.0],
        ],
        indices: vec![0, 1, 2, 2, 3, 0],
    });
    scene.meshes.push(MeshData {
        vertices: vec![
            [-1024.0, 5120.0, 0.0],
            [1024.0, 5120.0, 0.0],
            [0.0, 5120.0, 512.0],
        ],
        indices: vec![0, 1, 2],
    });
    scene
}
