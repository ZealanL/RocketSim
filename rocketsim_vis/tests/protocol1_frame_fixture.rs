//! Check that protocol 1 still reads and writes a frame from the 0.3 baseline.
//!
//! See `fixtures/PROTOCOL_1_FRAME.md` for the source revision.

use rocketsim::{ActivationState, GameMode, Team, TileDamageState, Vec3A};
use rocketsim_vis::proto::{PROTOCOL_VERSION, SimMsg, VisFrame, decode_sim, encode_sim};

const FIXTURE: &[u8] = include_bytes!("fixtures/protocol1_frame_v1.bin");

#[test]
fn protocol1_frame_fixture_decodes_and_reencodes() {
    assert_eq!(
        u32::from_le_bytes(FIXTURE[..4].try_into().unwrap()) as usize,
        FIXTURE.len() - 4,
        "the length prefix must cover the version and payload"
    );
    assert_eq!(
        u32::from_le_bytes(FIXTURE[4..8].try_into().unwrap()),
        PROTOCOL_VERSION
    );

    let (message, consumed) = decode_sim(FIXTURE)
        .expect("the fixture must decode")
        .expect("the fixture must contain one complete message");
    assert_eq!(consumed, FIXTURE.len());

    let SimMsg::Frame(frame) = &message else {
        panic!("the fixture must contain a frame");
    };
    assert_frame_fields(frame);

    let encoded = encode_sim(&message);
    assert_eq!(encoded.len(), FIXTURE.len());
    assert_eq!(
        encoded.iter().zip(FIXTURE).position(|(a, b)| a != b),
        None,
        "the re-encoded frame differs from the fixture at this byte offset"
    );
}

fn assert_frame_fields(frame: &VisFrame) {
    assert_eq!(frame.dt.to_bits(), (1.0_f32 / 120.0).to_bits());
    assert_eq!(frame.debug_tick, 987_654);

    let state = &frame.state;
    assert_eq!(state.game_mode(), GameMode::Dropshot);
    assert_eq!(state.tick_count, 12_345);
    assert_eq!(state.cars.len(), 3);

    // The wire carries geometry, not the preset identity inferred from it.
    let expected = [
        (Team::Blue, Vec3A::new(120.507_38, 86.699_41, 38.659_073)),
        (Team::Orange, Vec3A::new(130.426_79, 85.779_95, 33.8)),
        (Team::Blue, Vec3A::new(120.641_01, 86.833_405, 38.793_1)),
    ];
    for (idx, ((info, _), (team, hitbox))) in state.cars.iter().zip(expected).enumerate() {
        assert_eq!(info.idx, idx);
        assert_eq!(info.team, team);
        assert_eq!(info.config.hitbox_size(), hitbox);
        assert_eq!(info.config.three_wheels(), idx == 2);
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
