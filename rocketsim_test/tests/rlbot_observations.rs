//! Bot observation tests for the `rlbot` feature.
//!
//! The tests use scripted, open-loop input. They do not react to an outcome.
//! They cover the demo timeout sentinel, physics availability, the stateful
//! boost history, roster removal, restore, and physics inertness.

#![cfg(feature = "rlbot")]

use rocketsim::{
    Arena, ArenaConfig, CarBodyConfig, CarControls, CarState, GameMode, Team, consts,
    rlbot::v5::{BoostHistory, CarObserver, NO_DEMO_TIMEOUT, demo_timeout, physics_available},
};

fn approx(a: f32, b: f32) -> bool {
    (a - b).abs() <= 1e-4
}

fn new_void_arena() -> (Arena, usize) {
    let mut arena =
        Arena::new_with_config(ArenaConfig::new(GameMode::TheVoid).with_rng_seed(0x5EED));
    let car = arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
    (arena, car)
}

fn car_with_boost(boost: f32, is_boosting: bool) -> CarState {
    let mut state = CarState::DEFAULT;
    state.boost = boost;
    state.is_boosting = is_boosting;
    state
}

/// Deterministic open-loop controls. The pattern depends on the tick and the
/// car slot only.
fn scripted_controls(tick: u64, car: usize) -> CarControls {
    let phase = (tick / 20) % 4;
    match (car, phase) {
        (0, 0) => CarControls {
            throttle: 1.0,
            ..CarControls::DEFAULT
        },
        (0, 1) => CarControls {
            throttle: 0.4,
            steer: 0.7,
            boost: true,
            ..CarControls::DEFAULT
        },
        (0, 2) => CarControls {
            throttle: -1.0,
            steer: -0.5,
            ..CarControls::DEFAULT
        },
        (0, _) => CarControls {
            throttle: 0.8,
            boost: true,
            jump: tick.is_multiple_of(40),
            ..CarControls::DEFAULT
        },
        (1, 0) => CarControls {
            throttle: 0.6,
            steer: 0.2,
            ..CarControls::DEFAULT
        },
        (1, 1) => CarControls {
            throttle: 1.0,
            steer: -0.4,
            jump: tick.is_multiple_of(35),
            ..CarControls::DEFAULT
        },
        (1, 2) => CarControls {
            throttle: 0.2,
            steer: 0.9,
            boost: true,
            ..CarControls::DEFAULT
        },
        (_, _) => CarControls {
            throttle: -0.3,
            steer: 0.3,
            ..CarControls::DEFAULT
        },
    }
}

/// A deterministic full-arena fingerprint for an inertness comparison.
fn trace(arena: &Arena) -> String {
    let mut out = format!(
        "tick={} ball={:?}",
        arena.tick_count(),
        arena.get_ball_state()
    );
    for car_idx in 0..arena.num_cars() {
        out.push_str(&format!(" car{car_idx}={:?}", arena.get_car_state(car_idx)));
    }
    out.push_str(&format!(
        " manifolds={} events={:?}",
        arena.num_persistent_manifolds(),
        arena.get_last_step_events()
    ));
    out
}

/// The timeout sentinel and physics availability report different facts.
#[test]
fn open_loop_demo_timeout_and_physics_are_separate() {
    let (mut arena, car) = new_void_arena();
    let mutators = *arena.mutator_config();
    let respawn_delay = mutators.respawn_delay;
    arena.set_car_boost(car, 10.0);

    // Tick 1. Demolish between ticks so the state is observable at tick 1.
    arena.step_tick();
    arena.demolish_car(car);
    let demo_tick = arena.tick_count();

    let mut observer = CarObserver::new();
    observer.update(arena.get_car_state(car), &mutators);
    let demolition = observer.read();
    assert!(!demolition.physics_available);
    assert_eq!(demolition.demo_timeout, 0.0);
    assert_eq!(demo_timeout(arena.get_car_state(car), respawn_delay), 0.0);

    let respawn_ticks = (respawn_delay / consts::TICK_TIME).round() as u64;
    let last_demo_tick = demo_tick + respawn_ticks;
    let respawn_tick = last_demo_tick + 1;

    // The last tick with a positive timeout reports one tick of time left.
    while arena.tick_count() < last_demo_tick - 1 {
        arena.step_tick();
        observer.update(arena.get_car_state(car), &mutators);
    }
    let before_last = observer.read();
    assert!(arena.get_car_state(car).is_demoed);
    assert!(!before_last.physics_available);
    assert!(approx(
        before_last.demo_timeout,
        respawn_delay - (respawn_ticks - 1) as f32 * consts::TICK_TIME
    ));

    // The last demo tick reports the sentinel while physics is still off.
    arena.step_tick();
    assert_eq!(arena.tick_count(), last_demo_tick);
    observer.update(arena.get_car_state(car), &mutators);
    let last = observer.read();
    assert!(arena.get_car_state(car).is_demoed);
    assert_eq!(last.demo_timeout, NO_DEMO_TIMEOUT);
    assert!(!last.physics_available);
    assert_eq!(arena.get_car_state(car).boost, 10.0);
    assert_eq!(last.boost, mutators.car_spawn_boost_amount.ceil());

    // The next tick simulates the new body and reports the same sentinel.
    arena.step_tick();
    assert_eq!(arena.tick_count(), respawn_tick);
    observer.update(arena.get_car_state(car), &mutators);
    let respawn = observer.read();
    assert!(!arena.get_car_state(car).is_demoed);
    assert_eq!(respawn.demo_timeout, NO_DEMO_TIMEOUT);
    assert!(respawn.physics_available);
    assert!(
        arena.get_car_state(car).phys.vel.z < 0.0,
        "the respawn tick did not simulate the new body: vel={:?}",
        arena.get_car_state(car).phys.vel
    );
    assert!(physics_available(arena.get_car_state(car)));
}

/// The boost history counts whole boosts and the boosted-tick drain.
#[test]
fn boost_history_counts_whole_changes_and_drain() {
    const DRAIN: f32 = 100.0 / 360.0;

    let mut history = BoostHistory::new_car();
    let spawn = car_with_boost(consts::car::boost::SPAWN_AMOUNT, false);
    assert!(approx(
        history.update(&spawn, consts::car::boost::SPAWN_AMOUNT),
        consts::car::boost::SPAWN_AMOUNT
    ));
    assert!(approx(history.read(), consts::car::boost::SPAWN_AMOUNT));

    let full = car_with_boost(consts::car::boost::MAX, false);
    let mut history = BoostHistory::new_car();
    assert_eq!(
        history.update(&full, consts::car::boost::SPAWN_AMOUNT),
        consts::car::boost::MAX
    );

    let low = car_with_boost(10.0, false);
    let mut history = BoostHistory::new_car();
    assert_eq!(history.update(&low, consts::car::boost::SPAWN_AMOUNT), 10.0);

    // A steady whole boost with a boost held loses one drain step per update.
    let steady = car_with_boost(33.9, true);
    let mut history = BoostHistory::new_car();
    let first = history.update(&steady, consts::car::boost::SPAWN_AMOUNT);
    assert!(approx(first, consts::car::boost::SPAWN_AMOUNT - DRAIN));
    let second = history.update(&steady, consts::car::boost::SPAWN_AMOUNT);
    assert!(
        approx(second, 33.0),
        "a repeated update must count as another tick: {second}"
    );
    assert!(second < first);
}

/// A demolished car reports zero until the last demo tick. It then uses the
/// configured spawn boost, not the destroyed body's boost.
#[test]
fn boost_history_follows_demolition() {
    let mut history = BoostHistory::new_car();

    let mut demoed = car_with_boost(50.0, true);
    demoed.is_demoed = true;
    demoed.demo_respawn_timer = 1.0;
    let spawn_boost = 27.5;
    assert_eq!(history.update(&demoed, spawn_boost), 0.0);

    demoed.demo_respawn_timer = consts::TICK_TIME;
    assert_eq!(history.update(&demoed, spawn_boost), 28.0);

    let spawn = car_with_boost(spawn_boost, false);
    assert_eq!(history.update(&spawn, spawn_boost), 28.0);
}

/// A skipped tick is one update, not a replay of each missed tick.
#[test]
fn skipped_ticks_are_one_update() {
    const DRAIN: f32 = 100.0 / 360.0;
    let steady = car_with_boost(33.9, true);

    let mut every_tick = BoostHistory::new_car();
    for _ in 0..10 {
        every_tick.update(&steady, consts::car::boost::SPAWN_AMOUNT);
    }

    let mut skipped = BoostHistory::new_car();
    skipped.update(&steady, consts::car::boost::SPAWN_AMOUNT);

    assert!(approx(every_tick.read(), 33.0));
    assert!(approx(
        skipped.read(),
        consts::car::boost::SPAWN_AMOUNT - DRAIN
    ));
    assert!(skipped.read() > every_tick.read());
}

/// Removing a car shifts the arena indices. The observer slots must shift with
/// the same removal.
#[test]
fn roster_removal_shift_keeps_observers_bound() {
    let mut arena =
        Arena::new_with_config(ArenaConfig::new(GameMode::TheVoid).with_rng_seed(0x5EED));
    let removed = arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
    let survivor = arena.add_car(Team::Orange, CarBodyConfig::OCTANE);
    arena.set_car_boost(removed, 10.0);
    arena.set_car_boost(survivor, 80.0);

    let mutators = *arena.mutator_config();
    let mut observers = vec![CarObserver::new(); 2];

    observers[removed].update(arena.get_car_state(removed), &mutators);
    let removed_obs = observers[removed].read();
    observers[survivor].update(arena.get_car_state(survivor), &mutators);
    let survivor_obs = observers[survivor].read();
    assert!(approx(removed_obs.boost, 10.0));
    assert!(approx(
        survivor_obs.boost,
        consts::car::boost::SPAWN_AMOUNT + (80.0 - 34.0)
    ));

    // The arena removal also removes the observer at the same index.
    arena.remove_car(removed);
    let _ = observers.remove(removed);
    let survivor_idx = 0;

    observers[survivor_idx].update(arena.get_car_state(survivor_idx), &mutators);
    let rebound = observers[survivor_idx].read();
    assert_eq!(rebound, survivor_obs);
    assert_ne!(
        rebound.boost, 80.0,
        "the removed car's history must not be reused"
    );
}

/// Save the observer with the arena. Both copies then report the same values.
#[test]
fn observer_restore_matches_arena_restore() {
    let (mut arena, car) = new_void_arena();
    let mutators = *arena.mutator_config();
    let mut observer = CarObserver::new();

    for tick in 0..90 {
        arena.set_car_controls(car, scripted_controls(tick, 0));
        arena.step_tick();
        observer.update(arena.get_car_state(car), &mutators);
    }

    let mut restored_arena = arena.clone();
    let mut restored_observer = observer;

    for tick in 90..180 {
        let controls = scripted_controls(tick, 0);
        arena.set_car_controls(car, controls);
        restored_arena.set_car_controls(car, controls);
        arena.step_tick();
        restored_arena.step_tick();

        observer.update(arena.get_car_state(car), &mutators);
        restored_observer.update(restored_arena.get_car_state(car), &mutators);
        let live = observer.read();
        let copy = restored_observer.read();
        assert_eq!(live, copy);
        assert_eq!(trace(&arena), trace(&restored_arena));
    }
}

/// Observation reads and held history must not change the physics trace.
#[test]
fn observations_do_not_change_a_deterministic_trace() {
    let mut observed =
        Arena::new_with_config(ArenaConfig::new(GameMode::TheVoid).with_rng_seed(0x5EED));
    let mut plain =
        Arena::new_with_config(ArenaConfig::new(GameMode::TheVoid).with_rng_seed(0x5EED));

    let observed_blue = observed.add_car(Team::Blue, CarBodyConfig::OCTANE);
    let observed_orange = observed.add_car(Team::Orange, CarBodyConfig::DOMINUS);
    let plain_blue = plain.add_car(Team::Blue, CarBodyConfig::OCTANE);
    let plain_orange = plain.add_car(Team::Orange, CarBodyConfig::DOMINUS);
    assert_eq!(observed_blue, plain_blue);
    assert_eq!(observed_orange, plain_orange);

    let mutators = *observed.mutator_config();
    let mut observers = [CarObserver::new(); 2];
    // Keep every observation so the read cannot be optimized into nothing.
    let mut held: [Vec<_>; 2] = [Vec::new(), Vec::new()];

    // The scripted demolition is open-loop. It does not depend on an event.
    const DEMO_STEP: u64 = 240;

    for tick in 0..700 {
        let blue = scripted_controls(tick, 0);
        let orange = scripted_controls(tick, 1);
        observed.set_car_controls(observed_blue, blue);
        observed.set_car_controls(observed_orange, orange);
        plain.set_car_controls(plain_blue, blue);
        plain.set_car_controls(plain_orange, orange);

        if tick == DEMO_STEP {
            observed.demolish_car(observed_blue);
            plain.demolish_car(plain_blue);
        }

        observed.step_tick();
        plain.step_tick();

        for (car_idx, observer) in observers.iter_mut().enumerate() {
            observer.update(observed.get_car_state(car_idx), &mutators);
            held[car_idx].push(observer.read());
        }

        assert_eq!(
            trace(&observed),
            trace(&plain),
            "physics changed at tick {tick}"
        );
    }

    let blue = &held[observed_blue];
    let last_demo = blue
        .iter()
        .position(|obs| !obs.physics_available && obs.demo_timeout == NO_DEMO_TIMEOUT)
        .expect("the scripted demo did not reach the last demo tick");
    assert!(
        blue.iter().any(|obs| obs.demo_timeout > 0.0),
        "the scripted demo had no timed demo tick"
    );
    assert!(
        blue[last_demo + 1].physics_available,
        "physics did not resume after the last demo tick"
    );
}
