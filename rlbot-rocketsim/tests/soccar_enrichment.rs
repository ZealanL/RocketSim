mod support;

use rlbot_rocketsim::{
    GameStateEnricher,
    rlbot::flat::{AirState, GamePacket, MatchPhase, Physics, PlayerInfo, Vector3},
    rocketsim::{Arena, CarBodyConfig, GameMode},
};

#[test]
fn derives_no_wheel_contacts_instead_of_copying_ground_air_state() {
    support::init_meshes();

    let arena = Arena::new(GameMode::Soccar);
    let mut enricher = GameStateEnricher::new(arena, CarBodyConfig::default());
    let player = PlayerInfo {
        player_id: 7,
        team: 0,
        physics: Physics {
            location: Vector3 {
                x: 0.0,
                y: -2_000.0,
                z: 1_000.0,
            },
            ..Physics::default()
        },
        air_state: AirState::OnGround,
        dodge_timeout: -1.0,
        demolished_timeout: -1.0,
        ..PlayerInfo::default()
    };
    let mut packet = GamePacket::default();
    packet.match_info.frame_num = 1;
    packet.players.push(player);

    enricher.update(&packet).unwrap();
    let state = enricher.car_state(0).unwrap();
    assert_eq!(*state.wheels_with_contact(), [None; 4]);
    assert!(!state.is_on_ground());
    assert_eq!(state.phys.pos.z, 1_000.0);
}

#[test]
fn first_packet_does_not_probe_forward_from_authoritative_state() {
    support::init_meshes();

    let arena = Arena::new(GameMode::Soccar);
    let mut enricher = GameStateEnricher::new(arena, CarBodyConfig::OCTANE);
    let player = PlayerInfo {
        player_id: 7,
        team: 0,
        physics: Physics {
            location: Vector3 {
                x: 0.0,
                y: -2_000.0,
                z: 17.0,
            },
            ..Physics::default()
        },
        air_state: AirState::InAir,
        dodge_timeout: -1.0,
        demolished_timeout: -1.0,
        ..PlayerInfo::default()
    };
    let mut packet = GamePacket::default();
    packet.match_info.frame_num = 1;
    packet.match_info.match_phase = rlbot_rocketsim::rlbot::flat::MatchPhase::Active;
    packet.match_info.world_gravity_z = -650.0;
    packet.players.push(player);

    enricher.update(&packet).unwrap();

    let state = enricher.car_state(0).unwrap();
    assert_eq!(*state.wheels_with_contact(), [None; 4]);
    assert!(!state.is_on_ground());
}

#[test]
fn derives_ground_state_from_wheel_contacts_despite_in_air_state() {
    support::init_meshes();

    let arena = Arena::new(GameMode::Soccar);
    let mut enricher = GameStateEnricher::new(arena, CarBodyConfig::OCTANE);
    let player = PlayerInfo {
        player_id: 7,
        team: 0,
        physics: Physics {
            location: Vector3 {
                x: 0.0,
                y: -2_000.0,
                z: 17.0,
            },
            ..Physics::default()
        },
        air_state: AirState::InAir,
        dodge_timeout: -1.0,
        demolished_timeout: -1.0,
        ..PlayerInfo::default()
    };

    for frame in 1..=2 {
        let mut packet = GamePacket::default();
        packet.match_info.frame_num = frame;
        packet.match_info.match_phase = rlbot_rocketsim::rlbot::flat::MatchPhase::Active;
        packet.match_info.world_gravity_z = -650.0;
        packet.players.push(player.clone());
        enricher.update(&packet).unwrap();
    }

    let state = enricher.car_state(0).unwrap();
    assert!(state.wheels_with_contact().iter().all(Option::is_some));
    assert!(state.is_on_ground());
    assert_eq!(state.phys.pos.z, 17.0);
}

#[test]
fn current_packet_uses_contacts_from_the_prior_interval() {
    support::init_meshes();

    let arena = Arena::new(GameMode::Soccar);
    let mut enricher = GameStateEnricher::new(arena, CarBodyConfig::OCTANE);
    let mut player = PlayerInfo {
        player_id: 7,
        team: 0,
        physics: Physics {
            location: Vector3 {
                x: 0.0,
                y: -2_000.0,
                z: 1_000.0,
            },
            ..Physics::default()
        },
        air_state: AirState::InAir,
        dodge_timeout: -1.0,
        demolished_timeout: -1.0,
        ..PlayerInfo::default()
    };
    let mut first = GamePacket::default();
    first.match_info.frame_num = 1;
    first.match_info.match_phase = rlbot_rocketsim::rlbot::flat::MatchPhase::Active;
    first.match_info.world_gravity_z = -650.0;
    first.players.push(player.clone());
    enricher.update(&first).unwrap();

    player.physics.location.z = 17.0;
    let mut second = GamePacket::default();
    second.match_info.frame_num = 2;
    second.match_info.match_phase = rlbot_rocketsim::rlbot::flat::MatchPhase::Active;
    second.match_info.world_gravity_z = -650.0;
    second.players.push(player);
    enricher.update(&second).unwrap();

    let state = enricher.car_state(0).unwrap();
    assert_eq!(state.phys.pos.z, 17.0);
    assert_eq!(*state.wheels_with_contact(), [None; 4]);
    assert!(!state.is_on_ground());
}

fn roster_packet(frame: u32, phase: MatchPhase, players: Vec<PlayerInfo>) -> GamePacket {
    let mut packet = GamePacket::default();
    packet.match_info.frame_num = frame;
    packet.match_info.match_phase = phase;
    packet.players = players;
    packet
}

fn idle_player(player_id: i32) -> PlayerInfo {
    PlayerInfo {
        player_id,
        team: 0,
        physics: Physics {
            location: Vector3 {
                x: 0.0,
                y: -2_000.0,
                z: 1_000.0,
            },
            ..Physics::default()
        },
        dodge_timeout: -1.0,
        demolished_timeout: -1.0,
        ..PlayerInfo::default()
    }
}

#[test]
fn departing_car_keeps_reordered_survivor_history_and_shifts_index() {
    let mut enricher = GameStateEnricher::new(Arena::new(GameMode::TheVoid), CarBodyConfig::OCTANE);

    // Participant 9 starts at arena index 0; participant 7 starts at index 1.
    let first = roster_packet(1, MatchPhase::Paused, vec![idle_player(9), idle_player(7)]);
    let mappings = enricher.update(&first).unwrap();
    assert_eq!(mappings[1].car_index, 1);

    // Packet order changes, but each car keeps its arena index.
    let reordered = roster_packet(2, MatchPhase::Paused, vec![idle_player(7), idle_player(9)]);
    let mappings = enricher.update(&reordered).unwrap();
    assert_eq!(mappings[0].car_index, 1);
    assert_eq!(mappings[1].car_index, 0);

    // Record RocketSim-derived state that a rebuild or history reset would erase.
    let mut survivor = *enricher.arena().get_car_state(1);
    survivor.handbrake_val = 0.5;
    survivor.set_contact_flags(true, [true; 4]);
    enricher.arena_mut().seed_car_state(1, survivor);
    let tick = enricher.arena().tick_count();

    let departure = roster_packet(3, MatchPhase::Paused, vec![idle_player(7)]);
    let mappings = enricher.update(&departure).unwrap();

    assert_eq!(mappings.len(), 1);
    assert_eq!(mappings[0].player_index, 0);
    assert_eq!(mappings[0].car_index, 0);
    assert_eq!(enricher.arena().num_cars(), 1);
    assert_eq!(enricher.arena().tick_count(), tick);

    let survivor = enricher.car_state_by_player_id(7).unwrap();
    assert_eq!(survivor.handbrake_val, 0.5);
    assert!(survivor.is_on_ground());
    assert!(survivor.wheels_with_contact().iter().all(Option::is_some));
    assert!(enricher.car_state_by_player_id(9).is_none());
}

#[test]
fn departing_middle_car_remaps_later_survivors_without_resetting_them() {
    let mut enricher = GameStateEnricher::new(Arena::new(GameMode::TheVoid), CarBodyConfig::OCTANE);

    let first = roster_packet(
        1,
        MatchPhase::Paused,
        vec![idle_player(7), idle_player(9), idle_player(11)],
    );
    let mappings = enricher.update(&first).unwrap();
    assert_eq!(
        [
            mappings[0].car_index,
            mappings[1].car_index,
            mappings[2].car_index
        ],
        [0, 1, 2]
    );

    let mut last = *enricher.arena().get_car_state(2);
    last.handbrake_val = 0.75;
    last.set_contact_flags(true, [true; 4]);
    enricher.arena_mut().seed_car_state(2, last);

    let departure = roster_packet(2, MatchPhase::Paused, vec![idle_player(7), idle_player(11)]);
    let mappings = enricher.update(&departure).unwrap();

    assert_eq!([mappings[0].car_index, mappings[1].car_index], [0, 1]);
    assert_eq!(enricher.arena().num_cars(), 2);

    let last = enricher.car_state_by_player_id(11).unwrap();
    assert_eq!(last.handbrake_val, 0.75);
    assert!(last.is_on_ground());
    assert!(last.wheels_with_contact().iter().all(Option::is_some));
    assert!(enricher.car_state_by_player_id(9).is_none());
}

#[test]
fn active_departure_steps_the_remaining_cars_once() {
    let mut enricher = GameStateEnricher::new(Arena::new(GameMode::TheVoid), CarBodyConfig::OCTANE);

    let first = roster_packet(1, MatchPhase::Active, vec![idle_player(9), idle_player(7)]);
    enricher.update(&first).unwrap();
    let tick = enricher.arena().tick_count();

    let departure = roster_packet(2, MatchPhase::Active, vec![idle_player(7)]);
    let mappings = enricher.update(&departure).unwrap();

    assert_eq!(enricher.arena().tick_count(), tick + 1);
    assert_eq!(enricher.arena().num_cars(), 1);
    assert_eq!(mappings[0].car_index, 0);
    assert!(enricher.car_state_by_player_id(7).is_some());
    assert!(enricher.car_state_by_player_id(9).is_none());
}
