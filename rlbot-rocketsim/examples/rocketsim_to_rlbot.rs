//! Convert a RocketSim car back into an RLBot `PlayerInfo` (offline).
//!
//! Run from the repository root so RocketSim can find `collision_meshes/`:
//!
//! ```sh
//! cargo run --locked -p rlbot-rocketsim --example rocketsim_to_rlbot
//! ```
//!
//! Keep a `CarObserver` for the simulated car. Update it after each tick to
//! export observed boost and demo timeout. For data from existing RLBot packets,
//! see `examples/offline_enrichment.rs` instead.

use glam::{EulerRot, Mat3A, Vec3A};
use rlbot_rocketsim::{
    CarConversionHistory,
    rlbot::flat::{CustomBot, PlayerClass, PlayerConfiguration, PlayerLoadout},
    rocketsim::{
        Arena, CarBodyConfig, CarControls, CarCore, GameMode, PhysState, Team, init_from_default,
        rlbot::v5::CarObserver,
    },
    to_rlbot::car_to_player_info_with_observation,
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    init_from_default(true)?;
    let mut arena = Arena::new(GameMode::Soccar);
    let body = CarBodyConfig::OCTANE.with_dodge_deadzone(0.35);
    let car_index = arena.add_car(Team::Blue, body);
    let physics = PhysState {
        pos: Vec3A::new(100.0, -2_000.0, 17.0),
        rot_mat: Mat3A::from_euler(EulerRot::ZYX, 0.5, 0.1, -0.2),
        vel: Vec3A::new(1_200.0, 300.0, 0.0),
        ang_vel: Vec3A::new(0.0, 0.0, 1.5),
    };
    let controls = CarControls::default().with_throttle(1.0).with_boost(true);
    arena.place_car(
        car_index,
        CarCore::grounded(physics, 100.0).with_controls(controls),
    );

    let player_config = PlayerConfiguration {
        variety: PlayerClass::CustomBot(Box::new(CustomBot {
            name: "RocketSim Example".into(),
            loadout: Some(Box::new(PlayerLoadout {
                car_id: 23,
                ..PlayerLoadout::default()
            })),
            ..CustomBot::default()
        })),
        team: Team::Blue as u32,
        player_id: 7,
    };

    let mut observer = CarObserver::new();
    for _ in 0..5 {
        arena.step_tick();
        observer.update(arena.get_car_state(car_index), arena.mutator_config());
    }
    let (info, state) = arena.get_car_info_and_state(car_index);
    let player = car_to_player_info_with_observation(
        info,
        state,
        &player_config,
        CarConversionHistory::default(),
        observer.read(),
    )?;

    println!("GamePacket.players index: {car_index}");
    println!("RLBot participant ID metadata: {}", player.player_id);
    println!("team: {}", player.team);
    println!("position: {:?}", player.physics.location);
    println!("rotation: {:?}", player.physics.rotation);
    println!("last input: {:?}", player.last_input);
    println!("air state: {:?}", player.air_state);
    println!(
        "observed boost: {} (physics: {})",
        player.boost, state.boost
    );

    Ok(())
}
