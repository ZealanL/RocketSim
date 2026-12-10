//! Enrich synthetic RLBot packets without an RLBot server.
//!
//! Run from the repository root so RocketSim can find `collision_meshes/`:
//!
//! ```sh
//! cargo run --locked -p rlbot-rocketsim --example offline_enrichment
//! cargo run --locked -p rlbot-rocketsim --example offline_enrichment -- hoops
//! cargo run --locked -p rlbot-rocketsim --example offline_enrichment -- dropshot
//! cargo run --locked -p rlbot-rocketsim --example offline_enrichment -- snowday
//! cargo run --locked -p rlbot-rocketsim --example offline_enrichment -- heatseeker
//! ```
//!
//! This mirrors what a bot does each tick: build a [`MatchContext`] once,
//! feed every [`GamePacket`] to [`GameStateEnricher::update`], then read the
//! RocketSim-derived contacts through the stable `player_id` lookup. The
//! second frame probes RocketSim once, so wheel contacts appear only after two
//! packets at driving height.

use rlbot_rocketsim::{
    GameStateEnricher, MatchContext,
    rlbot::flat::{
        BallInfo, BoostPadState, BoxShape, CollisionShape, CustomBot, CylinderShape, FieldInfo,
        GameMode as RlbotMode, GamePacket, MatchConfiguration, MatchPhase, Physics, PlayerClass,
        PlayerConfiguration, PlayerInfo, PlayerLoadout, SphereShape, TileDamageLevel, Touch,
        Vector3,
    },
    rocketsim::{
        CarBodyConfig,
        consts::{TICK_TIME, heatseeker, snowday::PUCK_HEIGHT},
        init_from_default,
    },
    to_rlbot::car_to_player_info_with_history,
};

fn octane_config(player_id: i32) -> PlayerConfiguration {
    PlayerConfiguration {
        variety: PlayerClass::CustomBot(Box::new(CustomBot {
            name: "Offline Example".into(),
            loadout: Some(Box::new(PlayerLoadout {
                car_id: 23, // Octane
                ..PlayerLoadout::default()
            })),
            ..CustomBot::default()
        })),
        team: 0,
        player_id,
    }
}

fn octane_player(player_id: i32) -> PlayerInfo {
    let body = CarBodyConfig::OCTANE;
    PlayerInfo {
        player_id,
        team: 0,
        physics: Physics {
            location: Vector3 {
                x: 0.0,
                y: -2_000.0,
                z: 17.0, // driving height: the probe finds ground here
            },
            ..Physics::default()
        },
        hitbox: Box::new(BoxShape {
            length: body.hitbox_size().x,
            width: body.hitbox_size().y,
            height: body.hitbox_size().z,
        }),
        hitbox_offset: Vector3 {
            x: body.hitbox_pos_offset().x,
            y: body.hitbox_pos_offset().y,
            z: body.hitbox_pos_offset().z,
        },
        boost: 50.0,
        dodge_timeout: -1.0,
        demolished_timeout: -1.0,
        ..PlayerInfo::default()
    }
}

fn packet_for_frame(
    frame: u32,
    player: PlayerInfo,
    num_pads: usize,
    num_tiles: usize,
    ball_shape: CollisionShape,
) -> GamePacket {
    let mut packet = GamePacket::default();
    packet.match_info.frame_num = frame;
    packet.match_info.seconds_elapsed = frame as f32 * TICK_TIME;
    packet.match_info.match_phase = MatchPhase::Active;
    packet.match_info.world_gravity_z = -650.0;
    packet.players.push(player);
    packet.balls.push(BallInfo {
        physics: Physics {
            location: Vector3 {
                z: 200.0,
                ..Vector3::default()
            },
            ..Physics::default()
        },
        shape: ball_shape,
        charge_level: if num_tiles == 0 { -1 } else { 1 },
        target_speed: 0.0,
    });
    packet.boost_pads = (0..num_pads)
        .map(|_| BoostPadState {
            is_active: true,
            timer: 0.0,
        })
        .collect();
    packet.tiles = vec![TileDamageLevel::Start; num_tiles];
    packet
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let game_mode = match std::env::args().nth(1).as_deref() {
        None | Some("soccar") => RlbotMode::Soccar,
        Some("hoops") => RlbotMode::Hoops,
        Some("dropshot") => RlbotMode::Dropshot,
        Some("snowday") => RlbotMode::Snowday,
        Some("heatseeker") => RlbotMode::Heatseeker,
        Some(_) => return Err("expected soccar, hoops, dropshot, snowday, or heatseeker".into()),
    };
    init_from_default(true)?;

    // 1. Static setup once per match.
    let match_config = MatchConfiguration {
        game_mode,
        player_configurations: vec![octane_config(7)],
        ..MatchConfiguration::default()
    };
    let context = MatchContext::new(&match_config, &FieldInfo::default())?;
    let mut enricher = GameStateEnricher::from_match_context(context);
    let num_pads = enricher.arena().num_boost_pads();
    let num_tiles = enricher.arena().num_tiles();
    let diameter = enricher.arena().mutator_config().ball_radius * 2.0;
    let ball_shape = if game_mode == RlbotMode::Snowday {
        CollisionShape::CylinderShape(Box::new(CylinderShape {
            diameter,
            height: PUCK_HEIGHT,
        }))
    } else {
        CollisionShape::SphereShape(Box::new(SphereShape { diameter }))
    };
    println!("{game_mode:?}: {num_pads} boost pads, {num_tiles} tiles");

    // 2. One `update` per packet. The first packet restores authoritative
    //    state; the second also probes RocketSim once for contacts.
    for frame in 1..=2 {
        let mut packet = packet_for_frame(
            frame,
            octane_player(7),
            num_pads,
            num_tiles,
            ball_shape.clone(),
        );
        if game_mode == RlbotMode::Heatseeker {
            packet.balls[0].physics.velocity.y = 1_200.0;
            packet.balls[0].target_speed =
                heatseeker::INITIAL_TARGET_SPEED + heatseeker::TARGET_SPEED_INCREMENT;
            packet.players[0].latest_touch = Some(Box::new(Touch {
                game_seconds: TICK_TIME,
                ..Touch::default()
            }));
        }
        let mappings = enricher.update(&packet)?;
        println!("frame {frame}: {mappings:?}");
    }

    if num_tiles != 0 {
        let charge = enricher.ball_state().ds_info.charge_level;
        println!("RocketSim Dropshot charge level: {charge} (1=normal, 2=charged, 3=supercharged)");
    }
    if game_mode == RlbotMode::Heatseeker {
        let info = enricher.ball_state().hs_info;
        println!(
            "Heatseeker target: Y direction {}, speed {} uu/s",
            info.y_target_dir, info.cur_target_speed
        );
    }

    // 3. Prefer the `player_id` lookup: packet slots may reorder, IDs do not.
    let car = enricher
        .car_state_by_player_id(7)
        .expect("player 7 is present");
    let contacts = car
        .wheels_with_contact()
        .iter()
        .filter(|w| w.is_some())
        .count();
    println!(
        "wheels in contact: {contacts}/4 (is_on_ground={})",
        car.is_on_ground()
    );
    println!("position kept from packet: {:?}", car.phys.pos);

    // 4. Keep the history when converting back so jump timing survives.
    let history = enricher
        .car_conversion_history_by_player_id(7)
        .expect("history");
    let (info, state) = enricher.arena().get_car_info_and_state(0);
    let back = car_to_player_info_with_history(info, state, &octane_config(7), history)?;
    println!("round-tripped air state: {:?}", back.air_state);
    println!("round-tripped dodge timeout: {}", back.dodge_timeout);

    Ok(())
}
