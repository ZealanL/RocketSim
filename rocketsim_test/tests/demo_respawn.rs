//! Demo respawn timing and the respawn tick.
//!
//! A demolition keeps the car out of the physics world for the full respawn
//! delay, including the demolition tick. The car is simulated on the tick its
//! respawn timer reaches zero.

use rocketsim::{Arena, ArenaConfig, CarBodyConfig, CarControls, GameMode, Team, consts};

fn new_arena() -> (Arena, usize) {
    let mut arena = Arena::new_with_config(ArenaConfig::new(GameMode::TheVoid).with_rng_seed(54));
    let car = arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
    (arena, car)
}

/// The timer covers the demolition tick, and the respawn tick is simulated.
#[test]
fn demo_timer_and_respawn_tick() {
    let (mut arena, car) = new_arena();

    // Tick 1 is the demolition tick. Demolish between ticks so the state is
    // observable at tick 1.
    arena.step_tick();
    arena.demolish_car(car);

    let respawn_ticks = (arena.mutator_config().respawn_delay / consts::TICK_TIME).round() as u32;
    let expected_timer = arena.mutator_config().respawn_delay + consts::TICK_TIME;
    let state = arena.get_car_state(car);
    assert!(state.is_demoed, "the car was not demolished");
    assert!(
        (state.demo_respawn_timer - expected_timer).abs() < 1e-6,
        "timer {} != {expected_timer}",
        state.demo_respawn_timer
    );

    // Verified trace: demo tick 1, last demo tick 361, first simulated tick 362.
    let expected_last_demo = 1 + respawn_ticks;
    let expected_respawn = expected_last_demo + 1;
    let mut last_demo_tick = 1;
    let mut respawn_tick = None;

    for tick in 2..=expected_respawn + 4 {
        arena.step_tick();
        let state = arena.get_car_state(car);
        if state.is_demoed {
            last_demo_tick = tick;
            assert!(
                state.demo_respawn_timer > 0.0,
                "demo tick {tick} had a non-positive timer"
            );
        } else {
            respawn_tick = Some(tick);
            assert_eq!(state.demo_respawn_timer, 0.0, "respawn tick {tick} timer");
            // A simulated respawn tick applies gravity. A skipped tick leaves
            // the respawn velocity at zero.
            assert!(
                state.phys.vel.z < 0.0,
                "respawn tick {tick} was not simulated: vel={:?}",
                state.phys.vel
            );
            break;
        }
    }

    assert_eq!(last_demo_tick, expected_last_demo);
    assert_eq!(respawn_tick, Some(expected_respawn));
}

#[test]
fn respawn_tick_uses_queued_controls_and_resets_contact_history() {
    let (mut arena, car) = new_arena();
    let controls = CarControls::default().with_throttle(1.0).with_jump(true);
    let respawn_ticks = (arena.mutator_config().respawn_delay / consts::TICK_TIME).round() as u32;

    arena.set_car_controls(car, controls);
    arena.step_tick();
    assert!(arena.get_car_state(car).prev_controls().jump);
    arena.demolish_car(car);

    // A respawn must not carry the old body's contact flags or jump history.
    arena.edit_car_state(car, |state| state.set_contact_flags(true, [true; 4]));
    for _ in 0..respawn_ticks {
        arena.step_tick();
    }
    let before = arena.get_car_state(car);
    assert!(before.is_demoed);
    assert!(before.prev_controls().jump);
    assert_eq!(before.num_wheels_in_contact(), 4);

    arena.step_tick();
    let respawned = arena.get_car_state(car);
    assert!(!respawned.is_demoed);
    assert_eq!(respawned.controls, controls);
    assert!(respawned.has_double_jumped);
    assert_eq!(respawned.jump_ticks, 1);
    assert!(respawned.phys.vel.z > 0.0);
    assert_eq!(respawned.num_wheels_in_contact(), 0);
}

/// An explicit respawn between ticks is still immediate and simulates on the
/// next tick.
#[test]
fn explicit_respawn_car_stays_immediate() {
    let (mut arena, car) = new_arena();

    arena.step_tick();
    arena.demolish_car(car);
    // One demo tick disables the body.
    arena.step_tick();
    assert!(arena.get_car_state(car).is_demoed);

    arena.respawn_car(car);
    let state = arena.get_car_state(car);
    assert!(!state.is_demoed, "explicit respawn left the car demoed");
    assert_eq!(state.demo_respawn_timer, 0.0);

    arena.step_tick();
    let state = arena.get_car_state(car);
    assert!(
        state.phys.vel.z < 0.0,
        "explicit respawn was not simulated on the next tick: vel={:?}",
        state.phys.vel
    );
}
