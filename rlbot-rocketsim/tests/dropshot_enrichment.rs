mod support;

use rlbot_rocketsim::{
    EnrichmentError, GameStateEnricher, MatchContext,
    rlbot::flat::{
        BallInfo, CollisionShape, FieldInfo, GameMode, GamePacket, MatchConfiguration, MatchPhase,
        Physics, PlayerInfo, SphereShape, TileDamageLevel, Touch,
    },
    rocketsim::{self, Arena, CarBodyConfig, Team, TileDamageState, consts::dropshot},
};

const TILE_COUNT: usize = 2 * dropshot::NUM_TILES_PER_TEAM;
// The center tile of the third row on each side.
const TEAM_TILE: usize = 13 + 12 + 5;
const BLUE_TILE: usize = dropshot::NUM_TILES_PER_TEAM - 1 - TEAM_TILE;
const ORANGE_TILE: usize = dropshot::NUM_TILES_PER_TEAM + TEAM_TILE;
const TILE_Y: f32 = dropshot::TILE_OFFSET_Y + 2.0 * dropshot::ROW_OFFSET_Y;

fn enricher() -> GameStateEnricher {
    support::init_meshes();
    let match_config = MatchConfiguration {
        game_mode: GameMode::Dropshot,
        ..MatchConfiguration::default()
    };
    let context = MatchContext::new(&match_config, &FieldInfo::default()).unwrap();
    GameStateEnricher::from_match_context(context)
}

fn packet(frame: u32) -> GamePacket {
    let mut packet = GamePacket::default();
    packet.match_info.frame_num = frame;
    packet.match_info.match_phase = MatchPhase::Active;
    packet.match_info.world_gravity_z = -650.0;
    packet.balls.push(BallInfo {
        physics: Physics::default(),
        shape: CollisionShape::SphereShape(Box::new(SphereShape { diameter: 204.48 })),
        charge_level: 0,
        target_speed: 0.0,
    });
    packet.tiles = vec![TileDamageLevel::Start; TILE_COUNT];
    packet
}

fn scores_on_blue(enricher: &GameStateEnricher) -> bool {
    let mut prediction = enricher.arena().clone();
    (0..45).any(|_| {
        prediction.step_tick();
        prediction.is_ball_scored()
    })
}

#[test]
fn imports_tiles_in_world_order_and_updates_ball_collision() {
    let mut enricher = enricher();
    let mut packet = packet(1);
    packet.tiles[BLUE_TILE] = TileDamageLevel::Broken;
    packet.tiles[ORANGE_TILE] = TileDamageLevel::Damaged;
    packet.balls[0].physics.location.y = -TILE_Y;
    packet.balls[0].physics.location.z = 180.0;
    packet.balls[0].physics.velocity.z = -1_200.0;
    enricher.update(&packet).unwrap();
    assert_eq!(enricher.arena().num_boost_pads(), 0);

    let states = enricher.arena_state().tile_states.unwrap();
    assert_eq!(
        states.get_team_states(Team::Blue)[TEAM_TILE],
        TileDamageState::Broken
    );
    assert_eq!(
        states.get_team_states(Team::Orange)[TEAM_TILE],
        TileDamageState::Damaged
    );
    assert!(scores_on_blue(&enricher));

    // An omitted list keeps the most recent known collision state.
    packet.match_info.frame_num += 1;
    packet.tiles.clear();
    enricher.update(&packet).unwrap();
    assert!(scores_on_blue(&enricher));

    packet.match_info.frame_num += 1;
    packet.tiles = vec![TileDamageLevel::Start; TILE_COUNT];
    enricher.update(&packet).unwrap();
    assert!(!scores_on_blue(&enricher));
}

fn touch(time: f32) -> Option<Box<Touch>> {
    Some(Box::new(Touch {
        game_seconds: time,
        ..Touch::default()
    }))
}

#[test]
fn imports_charge_and_consumes_the_touch_once_on_damage() {
    support::init_meshes();
    let mut enricher = GameStateEnricher::new(
        Arena::new(rocketsim::GameMode::Dropshot),
        CarBodyConfig::OCTANE,
    );
    let mut packet = packet(10);
    packet.balls[0].physics.location.z = 700.0;
    packet.balls[0].charge_level = 1;
    packet.players = vec![
        PlayerInfo {
            player_id: 7,
            team: 0,
            latest_touch: touch(2.0),
            demolished_timeout: -1.0,
            dodge_timeout: -1.0,
            ..PlayerInfo::default()
        },
        PlayerInfo {
            player_id: 12,
            team: 1,
            latest_touch: touch(1.0),
            demolished_timeout: -1.0,
            dodge_timeout: -1.0,
            ..PlayerInfo::default()
        },
    ];
    enricher.update(&packet).unwrap();
    let info = enricher.ball_state().ds_info;
    assert_eq!((info.charge_level, info.y_target_dir), (2, 1));
    assert_eq!(
        info.accumulated_hit_force,
        dropshot::MIN_ABSORBED_FORCE_FOR_CHARGE
    );

    packet.match_info.frame_num += 5;
    packet.players.swap(0, 1);
    packet.balls[0].charge_level = 2;
    enricher.update(&packet).unwrap();
    let info = enricher.ball_state().ds_info;
    assert_eq!((info.charge_level, info.y_target_dir), (3, 1));
    assert_eq!(enricher.arena().tick_count(), 1);

    packet.match_info.frame_num += 1;
    packet.tiles[ORANGE_TILE] = TileDamageLevel::Damaged;
    packet.balls[0].charge_level = -1;
    enricher.update(&packet).unwrap();
    let info = enricher.ball_state().ds_info;
    assert_eq!((info.charge_level, info.y_target_dir), (1, 0));
    assert_eq!(info.accumulated_hit_force, 0.0);
    assert!(info.last_damage_tick.is_some());
    assert_eq!(info.charge_reset_tick, info.last_damage_tick);

    packet.match_info.frame_num += 1;
    packet.balls[0].charge_level = 0;
    enricher.update(&packet).unwrap();
    assert_eq!(enricher.ball_state().ds_info.y_target_dir, 0);

    packet.match_info.frame_num += 1;
    packet.players[0].latest_touch = touch(3.0);
    packet.tiles.clear();
    packet.balls[0].charge_level = -1;
    enricher.update(&packet).unwrap();
    let info = enricher.ball_state().ds_info;
    assert_eq!((info.charge_level, info.y_target_dir), (1, -1));
}

#[test]
fn rejects_malformed_dropshot_data_without_mutating_state() {
    let mut enricher = enricher();
    let mut packet = packet(1);
    packet.tiles[BLUE_TILE] = TileDamageLevel::Broken;
    packet.balls[0].charge_level = 2;
    enricher.update(&packet).unwrap();
    let before = *enricher.arena().get_tile_states();

    packet.match_info.frame_num = 2;
    packet.tiles.truncate(1);
    assert_eq!(
        enricher.update(&packet),
        Err(EnrichmentError::DropshotTileCount {
            actual: 1,
            expected: TILE_COUNT
        })
    );
    packet.tiles = vec![TileDamageLevel::Start; TILE_COUNT];
    packet.balls[0].charge_level = 256;
    assert_eq!(
        enricher.update(&packet),
        Err(EnrichmentError::DropshotCharge { level: 256 })
    );

    assert_eq!(enricher.arena().tick_count(), 0);
    assert_eq!(enricher.arena().get_tile_states(), &before);
    assert_eq!(enricher.ball_state().ds_info.charge_level, 3);
}

#[test]
fn uses_the_packet_kickoff_launch_instead_of_scheduling_one() {
    let mut enricher = enricher();
    let mut packet = packet(29);
    packet.match_info.match_phase = MatchPhase::Countdown;
    packet.balls[0].physics.location.z = rocketsim::consts::ball::REST_Z;
    packet.balls[0].shape =
        CollisionShape::SphereShape(Box::new(SphereShape { diameter: 200.513 }));
    enricher.update(&packet).unwrap();
    let mut prediction = enricher.arena().clone();
    for _ in 0..40 {
        prediction.step_tick();
        assert!(prediction.get_ball_state().phys.vel.z < 50.0);
    }

    packet.match_info.frame_num = 33;
    packet.match_info.match_phase = MatchPhase::Kickoff;
    packet.balls[0].physics.location.z = 108.0;
    packet.balls[0].physics.velocity.z = 985.0;
    enricher.update(&packet).unwrap();
    assert_eq!(enricher.arena().tick_count(), 1);
    assert!((enricher.ball_state().phys.vel.z - 985.0).abs() < 0.01);
}
