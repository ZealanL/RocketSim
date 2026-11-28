//! The demo respawn height override.
//!
//! The override applies only when the simulation respawns a demolished car.
//! The first placement of a new car keeps the mode spawn height.

use rocketsim::{Arena, CarBodyConfig, GameMode, Team, consts};

#[test]
fn demo_respawn_uses_override_and_first_placement_keeps_mode_height() {
    let mut arena = Arena::new(GameMode::TheVoid);
    let car = arena.add_car(
        Team::Blue,
        CarBodyConfig::OCTANE.with_respawn_height_uu(75.0),
    );

    // The first placement keeps the mode spawn height.
    assert_eq!(
        arena.get_car_state(car).phys.pos.z,
        consts::car::spawn::RESPAWN_Z
    );

    arena.step_tick();
    arena.demolish_car(car);
    arena.step_tick();
    assert!(arena.get_car_state(car).is_demoed);

    // A demo respawn uses the override.
    arena.respawn_car(car);
    assert_eq!(arena.get_car_state(car).phys.pos.z, 75.0);
}

#[test]
fn stock_respawn_keeps_mode_height() {
    let mut arena = Arena::new(GameMode::TheVoid);
    let car = arena.add_car(Team::Blue, CarBodyConfig::OCTANE);

    arena.step_tick();
    arena.demolish_car(car);
    arena.step_tick();
    assert!(arena.get_car_state(car).is_demoed);

    arena.respawn_car(car);
    assert_eq!(
        arena.get_car_state(car).phys.pos.z,
        consts::car::spawn::RESPAWN_Z
    );
}
