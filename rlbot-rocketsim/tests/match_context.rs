mod support;

use rlbot_rocketsim::{
    EnrichmentError, GameStateEnricher, MatchContext, MatchContextError,
    rlbot::flat::{
        BoostPad, BoostPadState, BoxShape, CollisionShape, CustomBot, CylinderShape, FieldInfo,
        GameMode, GamePacket, MatchConfiguration, MatchPhase, Physics, PlayerClass,
        PlayerConfiguration, PlayerInfo, PlayerLoadout, SphereShape, Touch, Vector3,
    },
    rocketsim::{CarBodyConfig, GameMode as SimMode, consts},
};

fn match_config(car_id: u32) -> MatchConfiguration {
    MatchConfiguration {
        game_mode: GameMode::Soccar,
        player_configurations: vec![PlayerConfiguration {
            variety: PlayerClass::CustomBot(Box::new(CustomBot {
                loadout: Some(Box::new(PlayerLoadout {
                    car_id,
                    ..PlayerLoadout::default()
                })),
                ..CustomBot::default()
            })),
            team: 0,
            player_id: 7,
        }],
        ..MatchConfiguration::default()
    }
}

fn field_info() -> FieldInfo {
    FieldInfo {
        boost_pads: vec![BoostPad {
            location: Vector3 {
                x: 100.0,
                y: 200.0,
                z: 70.0,
            },
            is_full_boost: true,
        }],
        ..FieldInfo::default()
    }
}

fn standard_ball() -> rlbot_rocketsim::rlbot::flat::BallInfo {
    rlbot_rocketsim::rlbot::flat::BallInfo {
        physics: Physics::default(),
        shape: CollisionShape::SphereShape(Box::new(SphereShape { diameter: 182.0 })),
        charge_level: -1,
        target_speed: 0.0,
    }
}

fn dominus_player() -> PlayerInfo {
    let config = CarBodyConfig::DOMINUS;
    PlayerInfo {
        physics: Physics {
            location: Vector3 {
                x: 10.0,
                y: 20.0,
                z: 30.0,
            },
            ..Physics::default()
        },
        hitbox: Box::new(BoxShape {
            length: config.hitbox_size().x,
            width: config.hitbox_size().y,
            height: config.hitbox_size().z,
        }),
        hitbox_offset: Vector3 {
            x: config.hitbox_pos_offset().x,
            y: config.hitbox_pos_offset().y,
            z: config.hitbox_pos_offset().z,
        },
        player_id: 7,
        team: 0,
        dodge_timeout: -1.0,
        demolished_timeout: -1.0,
        ..PlayerInfo::default()
    }
}

fn valid_packet(frame: u32) -> GamePacket {
    let mut packet = GamePacket::default();
    packet.match_info.frame_num = frame;
    packet.match_info.match_phase = rlbot_rocketsim::rlbot::flat::MatchPhase::Active;
    packet.match_info.world_gravity_z = -650.0;
    packet.players.push(dominus_player());
    packet.balls.push(standard_ball());
    packet.boost_pads.push(BoostPadState {
        is_active: false,
        timer: 4.25,
    });
    packet
}

fn populated_enricher() -> GameStateEnricher {
    support::init_meshes();

    let context = MatchContext::new(&match_config(29), &field_info()).unwrap();
    let mut enricher = GameStateEnricher::from_match_context(context);
    enricher.update(&valid_packet(1)).unwrap();
    enricher.update(&valid_packet(2)).unwrap();
    enricher
}

fn assert_matches_control_after_invalid_packet(mut invalid: GamePacket, expected: EnrichmentError) {
    let mut enricher = populated_enricher();
    let mut control = populated_enricher();

    let before_arena = format!("{:?}", enricher.arena_state());
    let before_ball = format!("{:?}", enricher.ball_state());
    let before_car = format!("{:?}", enricher.car_state_by_player_id(7).unwrap());
    let before_history = enricher.car_conversion_history_by_player_id(7).unwrap();
    let before_tick = enricher.arena().tick_count();
    let before_gravity = enricher.arena().get_config().mutators.gravity;
    let before_pad = format!("{:?}", enricher.arena().get_boost_pad_state(0));

    assert_eq!(enricher.update(&invalid), Err(expected));
    assert_eq!(format!("{:?}", enricher.arena_state()), before_arena);
    assert_eq!(format!("{:?}", enricher.ball_state()), before_ball);
    assert_eq!(
        format!("{:?}", enricher.car_state_by_player_id(7).unwrap()),
        before_car
    );
    assert_eq!(
        enricher.car_conversion_history_by_player_id(7).unwrap(),
        before_history
    );
    assert_eq!(enricher.arena().tick_count(), before_tick);
    assert_eq!(
        enricher.arena().get_config().mutators.gravity,
        before_gravity
    );
    assert_eq!(
        format!("{:?}", enricher.arena().get_boost_pad_state(0)),
        before_pad
    );

    invalid.match_info.frame_num = 3;
    invalid.match_info.world_gravity_z = -650.0;
    invalid.players = vec![dominus_player()];
    invalid.balls = vec![standard_ball()];
    invalid.boost_pads = vec![BoostPadState {
        is_active: false,
        timer: 4.25,
    }];

    let actual = enricher.update(&invalid).unwrap();
    let expected = control.update(&invalid).unwrap();
    assert_eq!(actual, expected);
    assert_eq!(
        format!("{:?}", enricher.arena_state()),
        format!("{:?}", control.arena_state())
    );
    assert_eq!(
        enricher.car_conversion_history_by_player_id(7),
        control.car_conversion_history_by_player_id(7)
    );
}

#[test]
fn packet_error_with_rollback_gravity_change_and_departure_keeps_populated_enricher_unchanged() {
    let mut invalid = valid_packet(1);
    invalid.match_info.world_gravity_z = -500.0;
    invalid.players.clear();
    invalid.boost_pads.clear();

    assert_matches_control_after_invalid_packet(
        invalid,
        EnrichmentError::MatchContext(MatchContextError::BoostPadCountMismatch {
            packet: 0,
            arena: 1,
        }),
    );
}

#[test]
fn packet_error_after_rebuild_trigger_preserves_populated_state() {
    let mut invalid = valid_packet(1);
    invalid.match_info.world_gravity_z = -500.0;
    invalid.players[0].team = 2;

    assert_matches_control_after_invalid_packet(
        invalid,
        EnrichmentError::InvalidTeam {
            player_index: 0,
            team: 2,
        },
    );
}

#[test]
fn builds_match_from_config_field_and_packet_data() {
    support::init_meshes();

    let context = MatchContext::new(&match_config(29), &field_info()).unwrap();
    let mut enricher = GameStateEnricher::from_match_context(context);
    let mut packet = GamePacket::default();
    packet.match_info.frame_num = 1;
    packet.players.push(dominus_player());
    packet.boost_pads.push(BoostPadState {
        is_active: false,
        timer: 4.25,
    });
    let mut ball = standard_ball();
    ball.physics.location = Vector3 {
        x: 500.0,
        y: -600.0,
        z: 700.0,
    };
    packet.balls.push(ball);

    enricher.update(&packet).unwrap();

    assert_eq!(
        enricher.arena().get_car_info(0).config,
        CarBodyConfig::DOMINUS
    );
    assert_eq!(enricher.arena().get_car_info(0).idx, 0);
    assert_eq!(enricher.ball_state().phys.pos.x, 500.0);
    // RLBot's timer is elapsed since pickup; RocketSim's cooldown is time remaining.
    assert!((enricher.arena().get_boost_pad_state(0).cooldown - 5.75).abs() < 1e-5);
    assert_eq!(enricher.arena().get_boost_pad_config(0).pos.x, 100.0);
}

fn hoops_enricher() -> GameStateEnricher {
    support::init_meshes();
    let mut config = match_config(29);
    config.game_mode = GameMode::Hoops;
    let context = MatchContext::new(&config, &FieldInfo::default()).unwrap();
    GameStateEnricher::from_match_context(context)
}

fn hoops_packet(frame: u32, diameter: f32) -> GamePacket {
    let mut packet = valid_packet(frame);
    packet.players[0].physics.location.y = -2_000.0;
    packet.balls[0].shape = CollisionShape::SphereShape(Box::new(SphereShape { diameter }));
    packet.balls[0].physics.location.z = consts::ball::REST_Z;
    packet.boost_pads = vec![
        BoostPadState {
            is_active: true,
            timer: 0.0
        };
        20
    ];
    packet
}

#[test]
fn hoops_context_uses_hoops_pads_ball_and_goals() {
    let mut enricher = hoops_enricher();
    let arena = enricher.arena();
    assert_eq!(arena.game_mode(), SimMode::Hoops);
    assert_eq!(arena.num_boost_pads(), 20);

    let mut packet = hoops_packet(1, 196.76);
    packet.boost_pads[0] = BoostPadState {
        is_active: false,
        timer: 2.0,
    };
    packet.boost_pads[2] = packet.boost_pads[0];
    packet.balls[0].physics.location = Vector3 {
        x: 0.0,
        y: 3_100.0,
        z: 400.0,
    };
    enricher.update(&packet).unwrap();
    assert!(!enricher.arena().is_ball_scored());
    assert_eq!(enricher.arena().get_boost_pad_state(0).cooldown, 8.0);
    assert_eq!(enricher.arena().get_boost_pad_state(2).cooldown, 2.0);

    let mut packet = hoops_packet(2, 192.7662);
    packet.balls[0].physics.location = Vector3 {
        x: 0.0,
        y: 3_100.0,
        z: 250.0,
    };
    enricher.update(&packet).unwrap();
    assert!(enricher.arena().is_ball_scored());
    assert_eq!(enricher.arena().get_boost_pad_state(0).cooldown, 0.0);

    assert!(matches!(
        enricher.update(&hoops_packet(3, 182.5)),
        Err(EnrichmentError::BallSize { actual: 182.5, .. })
    ));
    assert_eq!(enricher.arena().tick_count(), 1);
    assert!(enricher.arena().is_ball_scored());
}

#[test]
fn hoops_uses_packet_launch_instead_of_starting_a_local_kickoff() {
    let mut enricher = hoops_enricher();
    let mut packet = hoops_packet(29, 196.76);
    packet.match_info.match_phase = MatchPhase::Countdown;
    enricher.update(&packet).unwrap();

    // Step a prediction past the native launch delay without a launch packet.
    let mut prediction = enricher.arena().clone();
    for _ in 0..40 {
        prediction.step_tick();
        assert!(prediction.get_ball_state().phys.vel.z < 50.0);
    }
    assert_eq!(enricher.arena().tick_count(), 0);

    enricher.arena_mut().sleep_ball();
    packet.match_info.frame_num = 33;
    packet.match_info.match_phase = MatchPhase::Kickoff;
    packet.balls[0].physics.location.z = 106.0;
    packet.balls[0].physics.velocity.z = 1_000.0;
    enricher.update(&packet).unwrap();
    assert_eq!(enricher.arena().tick_count(), 1);
    assert_eq!(enricher.ball_state().phys.vel.z, 1_000.0);

    let mut prediction = enricher.arena().clone();
    prediction.step_tick();
    assert!(prediction.get_ball_state().phys.pos.z > 106.0);
}

fn snowday_enricher() -> GameStateEnricher {
    support::init_meshes();
    let mut config = match_config(29);
    config.game_mode = GameMode::Snowday;
    let context = MatchContext::new(&config, &FieldInfo::default()).unwrap();
    GameStateEnricher::from_match_context(context)
}

fn snowday_packet(frame: u32) -> GamePacket {
    let mut packet = valid_packet(frame);
    packet.players[0].physics.location.y = -2_000.0;
    packet.balls[0].shape = puck_shape(228.5, 62.5);
    packet.balls[0].physics.location.z = 200.0;
    packet.boost_pads.resize(
        34,
        BoostPadState {
            is_active: true,
            timer: 0.0,
        },
    );
    packet.boost_pads[0].timer = 1.5;
    packet
}

fn puck_shape(diameter: f32, height: f32) -> CollisionShape {
    CollisionShape::CylinderShape(Box::new(CylinderShape { diameter, height }))
}

#[test]
fn snowday_uses_puck_geometry_and_imports_motion() {
    let mut enricher = snowday_enricher();
    let mut packet = snowday_packet(1);
    packet.match_info.match_phase = MatchPhase::Countdown;
    packet.balls[0].shape = standard_ball().shape;
    enricher.update(&packet).unwrap();
    assert_eq!(enricher.arena().game_mode(), SimMode::Snowday);
    assert_eq!(enricher.arena().num_boost_pads(), 34);
    assert_eq!(enricher.arena().get_boost_pad_state(0).cooldown, 2.5);

    // The placeholder must not make the puck rest at the height of a sphere.
    let mut prediction = enricher.arena().clone();
    for _ in 0..120 {
        prediction.step_tick();
    }
    assert!((25.0..40.0).contains(&prediction.get_ball_state().phys.pos.z));

    // A stationary puck moved by the game must fall from its new pose.
    enricher.arena_mut().sleep_ball();
    packet.match_info.frame_num += 1;
    packet.match_info.match_phase = MatchPhase::Kickoff;
    packet.balls[0].shape = puck_shape(228.5, 62.5);
    packet.balls[0].physics.location.x = 500.0;
    enricher.update(&packet).unwrap();
    let mut prediction = enricher.arena().clone();
    prediction.step_tick();
    assert!(prediction.get_ball_state().phys.pos.z < 200.0);

    enricher.arena_mut().sleep_ball();
    packet.match_info.frame_num += 1;
    packet.match_info.match_phase = MatchPhase::Active;
    packet.balls[0].physics.velocity.x = 600.0;
    packet.balls[0].physics.angular_velocity.z = 2.0;
    packet.balls[0].physics.rotation.yaw = 0.5;
    enricher.update(&packet).unwrap();
    let puck = &enricher.ball_state().phys;
    assert!((puck.vel.x - 600.0).abs() < 0.01);
    assert_eq!(puck.ang_vel.z, 2.0);
    assert!((puck.rot_mat.x_axis.y - 0.5f32.sin()).abs() < 0.001);
    let mut prediction = enricher.arena().clone();
    prediction.step_tick();
    assert!(prediction.get_ball_state().phys.pos.x > 500.0);
}

#[test]
fn snowday_rejects_incompatible_shape_or_dimensions_without_mutating_state() {
    let mut enricher = snowday_enricher();
    enricher.update(&snowday_packet(1)).unwrap();
    let mut packet = snowday_packet(2);
    packet.balls[0].physics.location.z = 400.0;
    for (shape, expected) in [
        (
            standard_ball().shape,
            EnrichmentError::BallShape {
                shape: "sphere",
                mode: SimMode::Snowday,
            },
        ),
        (
            puck_shape(182.5, 62.5),
            EnrichmentError::BallSize {
                actual: 182.5,
                expected: 228.5,
            },
        ),
        (
            puck_shape(228.5, 125.0),
            EnrichmentError::PuckHeight {
                actual: 125.0,
                expected: 62.5,
            },
        ),
    ] {
        packet.balls[0].shape = shape;
        assert_eq!(enricher.update(&packet), Err(expected));
    }
    assert_eq!(enricher.arena().tick_count(), 0);
    assert_eq!(enricher.ball_state().phys.pos.z, 200.0);
}

fn heatseeker_enricher() -> GameStateEnricher {
    support::init_meshes();
    let mut config = match_config(29);
    config.game_mode = GameMode::Heatseeker;
    let mut orange = config.player_configurations[0].clone();
    orange.team = 1;
    orange.player_id = 8;
    config.player_configurations.push(orange);
    let context = MatchContext::new(&config, &FieldInfo::default()).unwrap();
    GameStateEnricher::from_match_context(context)
}

fn heatseeker_packet() -> GamePacket {
    let mut packet = valid_packet(1_200);
    packet.match_info.seconds_elapsed = 10.0;
    packet.players[0].physics.location.y = -2_000.0;
    let mut orange = packet.players[0].clone();
    orange.team = 1;
    orange.player_id = 8;
    orange.physics.location.y = 2_000.0;
    packet.players.push(orange);
    packet.balls[0].physics.location.z = 320.0;
    packet.balls[0].physics.velocity.y = 1_200.0;
    packet.balls[0].target_speed = 2_985.0;
    packet.boost_pads = vec![
        BoostPadState {
            is_active: true,
            timer: 0.0
        };
        34
    ];
    packet
}

fn advance_heatseeker_packet(packet: &mut GamePacket, ticks: u32) {
    packet.match_info.frame_num += ticks;
    packet.match_info.seconds_elapsed += ticks as f32 * consts::TICK_TIME;
}

fn ball_touch(game_seconds: f32, ball_index: u32) -> Option<Box<Touch>> {
    Some(Box::new(Touch {
        game_seconds,
        ball_index,
        ..Touch::default()
    }))
}

#[test]
fn heatseeker_uses_touch_and_observed_rebound_for_homing() {
    let mut enricher = heatseeker_enricher();
    let mut packet = heatseeker_packet();
    packet.players[0].latest_touch = ball_touch(9.75, 0);
    packet.players[1].latest_touch = ball_touch(9.9, 1);
    enricher.update(&packet).unwrap();
    assert_eq!(enricher.arena().game_mode(), SimMode::Heatseeker);
    assert_eq!(enricher.arena().mutator_config().boost_used_per_second, 0.0);
    let ball = enricher.ball_state();
    assert_eq!(ball.hs_info.y_target_dir, 1);
    assert_eq!(ball.hs_info.cur_target_speed, 2_985.0);
    assert_eq!(ball.hs_info.time_since_hit, 0.25);
    assert_eq!(ball.phys.vel.y, 1_200.0);
    let mut prediction = enricher.arena().clone();
    prediction.step_tick();
    assert!(prediction.get_ball_state().phys.vel.y > 1_600.0);

    advance_heatseeker_packet(&mut packet, 1);
    packet.balls[0].physics.location.y = 5_000.0;
    packet.balls[0].physics.velocity.y = -1_400.0;
    enricher.update(&packet).unwrap();
    assert_eq!(enricher.ball_state().hs_info.y_target_dir, -1);

    // The old touch stays in the packet after the rebound and after a slot change.
    advance_heatseeker_packet(&mut packet, 4);
    packet.players.swap(0, 1);
    packet.balls[0].physics.location.y = 4_300.0;
    enricher.update(&packet).unwrap();
    assert_eq!(enricher.ball_state().hs_info.y_target_dir, -1);
    assert_eq!(enricher.arena().tick_count(), 2);

    advance_heatseeker_packet(&mut packet, 1);
    packet.players[1].latest_touch = ball_touch(packet.match_info.seconds_elapsed, 0);
    packet.balls[0].physics.location.y = 3_000.0;
    packet.balls[0].physics.velocity.y = 900.0;
    enricher.update(&packet).unwrap();
    let info = enricher.ball_state().hs_info;
    assert_eq!(info.y_target_dir, 1);
    assert!((info.time_since_hit - 0.30).abs() < 0.001);

    advance_heatseeker_packet(&mut packet, 120);
    packet.players[0].latest_touch = ball_touch(packet.match_info.seconds_elapsed - 0.125, 0);
    packet.balls[0].target_speed = -1.0;
    assert_eq!(
        enricher.update(&packet),
        Err(EnrichmentError::HeatseekerTargetSpeed { speed: -1.0 })
    );
    assert_eq!(enricher.arena().tick_count(), 3);
    assert_eq!(enricher.ball_state().hs_info.y_target_dir, 1);
    packet.balls[0].target_speed = 3_070.0;
    enricher.update(&packet).unwrap();
    let info = enricher.ball_state().hs_info;
    assert_eq!(info.y_target_dir, -1);
    assert_eq!(info.cur_target_speed, 3_070.0);
    assert_eq!(info.time_since_hit, 0.125);
    assert_eq!(enricher.arena().tick_count(), 4);
}

#[test]
fn heatseeker_kickoff_imports_the_serve_without_homing() {
    let mut enricher = heatseeker_enricher();
    let mut packet = heatseeker_packet();
    packet.players[0].latest_touch = ball_touch(9.75, 0);
    enricher.update(&packet).unwrap();
    assert_eq!(enricher.ball_state().hs_info.y_target_dir, 1);

    advance_heatseeker_packet(&mut packet, 1);
    packet.match_info.match_phase = MatchPhase::Countdown;
    packet.balls[0].physics.location.y = -2_220.0;
    packet.balls[0].physics.velocity = Vector3::default();
    packet.balls[0].target_speed = 2_900.0;
    enricher.update(&packet).unwrap();
    assert_eq!(enricher.arena().tick_count(), 0);
    assert_eq!(enricher.ball_state().hs_info.y_target_dir, 0);

    enricher.arena_mut().sleep_ball();
    advance_heatseeker_packet(&mut packet, 1);
    packet.match_info.match_phase = MatchPhase::Kickoff;
    packet.balls[0].physics.velocity.z = 650.0;
    enricher.update(&packet).unwrap();
    assert_eq!(enricher.ball_state().hs_info.y_target_dir, 0);
    let mut prediction = enricher.arena().clone();
    prediction.step_tick();
    let ball = prediction.get_ball_state();
    assert!(ball.phys.pos.z > 320.0);
    assert!(ball.phys.vel.length() < 700.0);

    advance_heatseeker_packet(&mut packet, 1);
    packet.match_info.match_phase = MatchPhase::Active;
    enricher.update(&packet).unwrap();
    assert_eq!(enricher.ball_state().hs_info.y_target_dir, 0);

    advance_heatseeker_packet(&mut packet, 1);
    packet.players[1].latest_touch = ball_touch(packet.match_info.seconds_elapsed, 0);
    packet.balls[0].target_speed = 2_985.0;
    enricher.update(&packet).unwrap();
    assert_eq!(enricher.ball_state().hs_info.y_target_dir, -1);
}

#[test]
fn rejects_unsupported_modes() {
    for mode in [GameMode::Rumble, GameMode::Gridiron, GameMode::Knockout] {
        let mut config = match_config(29);
        config.game_mode = mode;
        assert_eq!(
            MatchContext::new(&config, &field_info()).unwrap_err(),
            MatchContextError::UnsupportedGameMode(mode)
        );
    }
}

#[test]
fn rejects_duplicate_configured_player_ids() {
    let mut config = match_config(29);
    config
        .player_configurations
        .push(config.player_configurations[0].clone());

    assert_eq!(
        MatchContext::new(&config, &field_info()).unwrap_err(),
        MatchContextError::DuplicatePlayerId { player_id: 7 }
    );
}

#[test]
fn requires_all_boost_pad_states() {
    support::init_meshes();

    let context = MatchContext::new(&match_config(29), &field_info()).unwrap();
    let mut enricher = GameStateEnricher::from_match_context(context);
    let mut packet = GamePacket::default();
    packet.players.push(dominus_player());
    packet.balls.push(standard_ball());

    assert_eq!(
        enricher.update(&packet),
        Err(EnrichmentError::MatchContext(
            MatchContextError::BoostPadCountMismatch {
                packet: 0,
                arena: 1,
            }
        ))
    );
}

#[test]
fn requires_exactly_one_ball() {
    support::init_meshes();

    let context = MatchContext::new(&match_config(29), &field_info()).unwrap();
    let mut enricher = GameStateEnricher::from_match_context(context);
    let mut packet = GamePacket::default();
    packet.players.push(dominus_player());

    assert_eq!(
        enricher.update(&packet),
        Err(EnrichmentError::BallCount { count: 0 })
    );

    packet.balls.push(standard_ball());
    packet.balls.push(packet.balls[0].clone());

    assert_eq!(
        enricher.update(&packet),
        Err(EnrichmentError::BallCount { count: 2 })
    );
}

#[test]
fn rejects_incompatible_ball_shape() {
    support::init_meshes();

    let context = MatchContext::new(&match_config(29), &field_info()).unwrap();
    let mut enricher = GameStateEnricher::from_match_context(context);
    let mut packet = GamePacket::default();
    packet.players.push(dominus_player());
    packet.balls.push(rlbot_rocketsim::rlbot::flat::BallInfo {
        physics: Physics::default(),
        shape: CollisionShape::BoxShape(Box::new(BoxShape {
            length: 100.0,
            width: 100.0,
            height: 100.0,
        })),
        charge_level: -1,
        target_speed: 0.0,
    });

    assert!(matches!(
        enricher.update(&packet),
        Err(EnrichmentError::BallShape {
            shape: "box",
            mode: rlbot_rocketsim::rocketsim::GameMode::Soccar,
        })
    ));
    assert_eq!(enricher.arena().num_cars(), 0);
}

#[test]
fn rejects_hitbox_that_disagrees_with_loadout() {
    support::init_meshes();

    let context = MatchContext::new(&match_config(29), &field_info()).unwrap();
    let mut enricher = GameStateEnricher::from_match_context(context);
    let mut player = dominus_player();
    player.hitbox.length = CarBodyConfig::OCTANE.hitbox_size().x;
    let mut packet = GamePacket::default();
    packet.players.push(player);
    packet.balls.push(standard_ball());
    packet.boost_pads.push(BoostPadState {
        is_active: true,
        timer: 0.0,
    });

    assert_eq!(
        enricher.update(&packet),
        Err(EnrichmentError::MatchContext(
            MatchContextError::HitboxMismatch {
                player_index: 0,
                player_id: 7,
            }
        ))
    );
}

#[test]
fn rejects_unknown_car_product_id() {
    assert!(matches!(
        MatchContext::new(&match_config(u32::MAX), &field_info()),
        Err(MatchContextError::UnknownCarProductId {
            player_id: 7,
            product_id: u32::MAX,
        })
    ));
}
