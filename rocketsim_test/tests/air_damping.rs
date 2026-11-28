#![cfg(feature = "native-math")]

use rocketsim::{
    Arena, ArenaConfig, CarBodyConfig, CarCore, GameMode, Mat3A, PhysState, Team, Vec3A,
};

#[test]
fn neutral_air_damping_preserves_angular_velocity_bits() {
    let mut arena = Arena::new_with_config(ArenaConfig::new(GameMode::TheVoid).with_rng_seed(0));
    let car = arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
    let phys = PhysState {
        pos: Vec3A::new(500.0, 0.0, 500.0),
        rot_mat: Mat3A::IDENTITY,
        vel: Vec3A::new(100.0, -50.0, 20.0),
        ang_vel: Vec3A::new(0.5, -0.25, 0.75),
    };
    arena.place_car(car, CarCore::aerial(phys));

    // With the old coefficient order, the first exported difference is one
    // bit in the Y component on tick 12.
    for _ in 0..12 {
        arena.step_tick();
    }

    let angular_bits = arena
        .get_car_state(car)
        .ang_vel
        .to_array()
        .map(f32::to_bits);
    assert_eq!(angular_bits, [0x3e9c_90c5, 0xbe42_5140, 0x3f1d_f90d]);
}
