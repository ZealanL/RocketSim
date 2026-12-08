//! Boost throttle tests.
//!
//! On ground, held boost with boost left forces the effective throttle
//! to 1 for wheel drive. The same drive must result from any raw
//! throttle value. Recorded flip ticks cover the not-on-ground case:
//! the raw throttle stays in effect there.

use std::sync::Once;

use glam::Vec3A;
use rocketsim::{Arena, CarBodyConfig, CarControls, GameMode, Team};

fn ensure_init() {
    static INIT: Once = Once::new();
    INIT.call_once(|| {
        rocketsim::init(
            concat!(env!("CARGO_MANIFEST_DIR"), "/../collision_meshes"),
            true,
        )
        .unwrap();
    });
}

fn drive(throttle: f32, boost: bool, boost_amount: f32) -> (Vec3A, Vec3A, f32) {
    let mut arena = Arena::new(GameMode::Soccar);
    let car = arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
    arena.reset_to_random_kickoff(Some(0));
    arena.set_car_boost(car, boost_amount);
    arena.set_car_controls(
        car,
        CarControls::default()
            .with_throttle(throttle)
            .with_boost(boost),
    );
    for _ in 0..120 {
        arena.step_tick();
    }
    let car = arena.get_car_state(car);
    (car.phys.pos, car.phys.vel, car.boost)
}

#[test]
fn boost_forces_throttle_to_one() {
    ensure_init();

    let reference = drive(1.0, true, 100.0);
    // The reference drive must actually move the car.
    assert!(
        reference.1.length() > 1000.0,
        "reference drive velocity: {:?}",
        reference.1
    );

    for throttle in [0.0, 0.5, -1.0] {
        let driven = drive(throttle, true, 100.0);
        assert_eq!(
            driven, reference,
            "throttle={throttle} with boost must match throttle=1 with boost"
        );
    }
}

#[test]
fn boost_with_empty_tank_does_not_force_throttle() {
    ensure_init();

    let driven = drive(0.0, true, 0.0);
    let reference = drive(0.0, false, 0.0);
    assert_eq!(driven, reference);
}
