//! The demo respawn height override.
//!
//! The override applies only when the simulation respawns a demolished car.
//! The first placement of a new car keeps the mode spawn height.

use rocketsim::{Arena, CarBodyConfig, GameMode, Team, consts};

#[test]
fn demo_respawn_height_override_and_stock_default() {
    for (config, first_z, respawn_z) in [
        (
            CarBodyConfig::OCTANE.with_respawn_height_uu(75.0),
            consts::car::spawn::RESPAWN_Z,
            75.0,
        ),
        (CarBodyConfig::OCTANE, consts::car::spawn::RESPAWN_Z, 36.02),
    ] {
        let mut arena = Arena::new(GameMode::TheVoid);
        let car = arena.add_car(Team::Blue, config);

        // The first placement keeps the mode spawn height.
        assert_eq!(arena.get_car_state(car).phys.pos.z, first_z);

        arena.step_tick();
        arena.demolish_car(car);
        arena.step_tick();
        assert!(arena.get_car_state(car).is_demoed);

        arena.respawn_car(car);
        assert_eq!(arena.get_car_state(car).phys.pos.z, respawn_z);
    }
}
