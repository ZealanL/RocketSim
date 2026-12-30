//! Dropshot ball charge tests.
//!
//! The expected results come from controlled car hits in the real game.

use std::sync::Once;

use glam::Vec3A;
use rocketsim::{Arena, CarBodyConfig, CarCore, DropshotInfo, GameMode, Team, consts::dropshot};

/// Height at which the hits occur, away from the arena geometry.
const HIT_HEIGHT: f32 = 1000.0;
/// Ticks that `hit` simulates. The hit occurs in one of these ticks.
const HIT_TICKS: usize = 6;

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

fn make_arena() -> Arena {
    ensure_init();

    let mut arena = Arena::new(GameMode::Dropshot);
    arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
    arena.add_car(Team::Blue, CarBodyConfig::OCTANE);

    let mut mutators = *arena.mutator_config();
    mutators.gravity = Vec3A::new(0.0, 0.0, -0.01);
    arena.set_mutator_config(mutators);
    arena
}

/// Move the cars away from the ball and stop the ball.
fn park(arena: &mut Arena) {
    for car_idx in 0..arena.num_cars() {
        let mut car = CarCore::default();
        car.phys.pos = Vec3A::new(0.0, -3000.0 - 500.0 * car_idx as f32, HIT_HEIGHT);
        arena.place_car(car_idx, car);
    }

    let mut ball = *arena.get_ball_state();
    ball.phys.pos = Vec3A::new(0.0, 0.0, HIT_HEIGHT);
    ball.phys.vel = Vec3A::ZERO;
    ball.phys.ang_vel = Vec3A::ZERO;
    arena.set_ball_state(ball);
}

/// Hit the ball with the front of a car, `side_offset` uu from its center line.
fn hit(arena: &mut Arena, car_idx: usize, speed: f32, side_offset: f32) -> DropshotInfo {
    park(arena);

    let mut car = CarCore::default();
    car.phys.pos = Vec3A::new(-180.0 - speed / 120.0, side_offset, HIT_HEIGHT);
    car.phys.vel = Vec3A::new(speed * 0.5, 0.0, 0.0);
    arena.place_car(car_idx, car);

    let mut ball = *arena.get_ball_state();
    ball.phys.vel = Vec3A::new(-speed * 0.5, 0.0, 0.0);
    arena.set_ball_state(ball);

    for _ in 0..HIT_TICKS {
        arena.step_tick();
    }
    assert!(
        arena.get_ball_state().phys.vel.x > 0.0,
        "the car did not hit the ball"
    );
    arena.get_ball_state().ds_info
}

/// Drive the ball into a tile that the Blue team can damage. Return when a
/// tile takes damage.
fn damage_tile(arena: &mut Arena) -> DropshotInfo {
    park(arena);

    let mut ball = *arena.get_ball_state();
    ball.phys.pos = Vec3A::new(0.0, 1500.0, 130.0);
    ball.phys.vel = Vec3A::new(0.0, 0.0, -1500.0);
    arena.set_ball_state(ball);

    let previous_damage_tick = ball.ds_info.last_damage_tick;
    for _ in 0..HIT_TICKS {
        arena.step_tick();
        if arena.get_ball_state().ds_info.last_damage_tick != previous_damage_tick {
            break;
        }
    }
    arena.get_ball_state().ds_info
}

fn wait(arena: &mut Arena, ticks: usize) {
    park(arena);
    for _ in 0..ticks {
        arena.step_tick();
    }
}

#[track_caller]
fn assert_force(actual: f32, expected: f32) {
    assert!(
        (actual - expected).abs() < 5.0,
        "force is {actual}, expected {expected}"
    );
}

#[test]
fn one_hit_adds_the_relative_speed() {
    let mut arena = make_arena();
    assert_force(
        hit(&mut arena, 0, 1500.0, 0.0).accumulated_hit_force,
        1500.0,
    );
}

#[test]
fn a_glancing_hit_adds_the_full_relative_speed() {
    let mut arena = make_arena();
    let info = hit(&mut arena, 0, 1500.0, 90.0);
    assert_force(info.accumulated_hit_force, 1500.0);
}

#[test]
fn a_slow_hit_adds_no_force() {
    let mut arena = make_arena();
    assert_eq!(hit(&mut arena, 0, 490.0, 0.0).accumulated_hit_force, 0.0);
    assert_force(hit(&mut arena, 1, 510.0, 0.0).accumulated_hit_force, 510.0);
}

#[test]
fn one_hard_hit_charges_the_ball() {
    assert_eq!(hit(&mut make_arena(), 0, 2490.0, 0.0).charge_level, 1);
    assert_eq!(hit(&mut make_arena(), 0, 2510.0, 0.0).charge_level, 2);
}

#[test]
fn one_hit_cannot_add_more_than_the_limit() {
    let mut arena = make_arena();
    let info = hit(&mut arena, 0, 4000.0, 0.0);
    assert_eq!(info.accumulated_hit_force, dropshot::MAX_RECENT_HIT_FORCE);
    assert_eq!(info.charge_level, 2);
}

#[test]
fn a_quick_second_hit_adds_only_the_remaining_force() {
    let mut arena = make_arena();
    hit(&mut arena, 0, 2000.0, 0.0);
    let info = hit(&mut arena, 1, 2000.0, 0.0);

    // The recent force decayed for a few ticks between the two hits.
    let ticks = HIT_TICKS as f32;
    let expected = dropshot::MAX_RECENT_HIT_FORCE
        + ticks * dropshot::RECENT_HIT_FORCE_DECAY / rocketsim::consts::TICK_RATE;
    assert!(
        (info.accumulated_hit_force - expected).abs() < 25.0,
        "force is {}, expected {expected}",
        info.accumulated_hit_force
    );
}

#[test]
fn the_ball_absorbs_a_full_hit_again_after_one_second() {
    let mut arena = make_arena();
    hit(&mut arena, 0, 2600.0, 0.0);
    wait(&mut arena, 120);
    assert_eq!(arena.get_ball_state().ds_info.recent_hit_force, 0.0);
    let info = hit(&mut arena, 0, 2600.0, 0.0);
    assert_eq!(info.accumulated_hit_force, 5000.0);
}

#[test]
fn recent_force_stays_after_tile_damage() {
    let mut arena = make_arena();
    hit(&mut arena, 0, 2600.0, 0.0);
    let info = damage_tile(&mut arena);
    assert!(info.last_damage_tick.is_some(), "no tile was damaged");
    assert_eq!(info.accumulated_hit_force, 0.0);
    assert_eq!(info.charge_level, 1);
    assert!(info.recent_hit_force > 2000.0);

    // The same hit charges a ball that has no recent force.
    assert_eq!(hit(&mut arena, 1, 2600.0, 0.0).charge_level, 1);
}

#[test]
fn five_spaced_hard_hits_supercharge_the_ball() {
    let mut arena = make_arena();
    let levels: Vec<u8> = (0..5)
        .map(|hit_idx| {
            wait(&mut arena, 120);
            hit(&mut arena, hit_idx % 2, 2600.0, 0.0).charge_level
        })
        .collect();
    assert_eq!(levels, [2, 2, 2, 2, 3]);
}

#[test]
fn a_quick_repeated_hit_after_a_kickoff_adds_no_force() {
    let mut arena = make_arena();
    hit(&mut arena, 0, 1000.0, 0.0);
    let info = hit(&mut arena, 0, 1000.0, 0.0);
    assert_force(info.accumulated_hit_force, 1000.0);

    // The third hit occurs 13 ticks after the first one. The hit that added no
    // force did not start the block again.
    wait(&mut arena, 1);
    let info = hit(&mut arena, 0, 1000.0, 0.0);
    assert_force(info.accumulated_hit_force, 2000.0);
}

#[test]
fn a_repeated_hit_adds_force_after_twelve_ticks() {
    let mut gaps = Vec::new();
    for ticks in 0..12 {
        let mut arena = make_arena();
        let reset_tick = hit(&mut arena, 0, 1000.0, 0.0).charge_reset_tick.unwrap();
        wait(&mut arena, ticks);
        let info = hit(&mut arena, 0, 1000.0, 0.0);

        let hit_tick = arena.get_car_state(0).last_extra_hit_tick.unwrap();
        let gap = hit_tick - reset_tick;
        let expected = if gap <= 12 { 1000.0 } else { 2000.0 };
        assert_force(info.accumulated_hit_force, expected);
        gaps.push(gap);
    }
    assert!(gaps.contains(&12) && gaps.contains(&13), "gaps: {gaps:?}");
}

#[test]
fn a_kickoff_clears_the_charge() {
    let mut arena = make_arena();
    hit(&mut arena, 0, 2600.0, 0.0);
    arena.reset_to_random_kickoff(Some(0));

    let info = arena.get_ball_state().ds_info;
    assert_eq!(info.accumulated_hit_force, 0.0);
    assert_eq!(info.recent_hit_force, 0.0);
    assert_eq!(info.charge_reset_tick, None);
    assert_eq!(info.last_hit_car_idx, None);
}

#[test]
fn a_reset_tick_in_the_future_does_not_block_hits() {
    let mut arena = make_arena();
    let mut ball = *arena.get_ball_state();
    ball.ds_info.charge_reset_tick = Some(50_000);
    ball.ds_info.last_hit_car_idx = Some(0);
    arena.set_ball_state(ball);

    let info = hit(&mut arena, 0, 1000.0, 0.0);
    assert_force(info.accumulated_hit_force, 1000.0);
}

#[test]
fn car_removal_updates_the_last_car() {
    // Car 1 becomes car 0. It did not hit the ball before.
    let mut arena = make_arena();
    hit(&mut arena, 0, 1000.0, 0.0);
    arena.remove_car(0);
    let info = hit(&mut arena, 0, 1000.0, 0.0);
    assert_force(info.accumulated_hit_force, 2000.0);

    // Car 1 becomes car 0 and hits the ball again.
    let mut arena = make_arena();
    hit(&mut arena, 1, 1000.0, 0.0);
    arena.remove_car(0);
    let info = hit(&mut arena, 0, 1000.0, 0.0);
    assert_force(info.accumulated_hit_force, 1000.0);

    // A new car gets the index of the removed car.
    let mut arena = make_arena();
    hit(&mut arena, 0, 1000.0, 0.0);
    arena.remove_cars();
    arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
    let info = hit(&mut arena, 0, 1000.0, 0.0);
    assert_force(info.accumulated_hit_force, 2000.0);
}

#[test]
fn a_quick_repeated_hit_after_tile_damage_adds_no_force() {
    let mut arena = make_arena();
    hit(&mut arena, 0, 1000.0, 0.0);
    wait(&mut arena, 120);
    damage_tile(&mut arena);

    // The damage clears the last car, so the first hit counts for either car.
    let info = hit(&mut arena, 0, 1000.0, 0.0);
    assert_force(info.accumulated_hit_force, 1000.0);
    let info = hit(&mut arena, 0, 1000.0, 0.0);
    assert_force(info.accumulated_hit_force, 1000.0);
}

#[test]
fn a_quick_hit_by_another_car_adds_force() {
    let mut arena = make_arena();
    hit(&mut arena, 0, 1000.0, 0.0);
    let info = hit(&mut arena, 1, 1000.0, 0.0);
    assert_force(info.accumulated_hit_force, 2000.0);
}

#[test]
fn only_the_last_car_is_blocked() {
    // The third hit occurs 12 ticks after the first one.
    for (third_car, expected) in [(0, 1800.0), (1, 1200.0)] {
        let mut arena = make_arena();
        hit(&mut arena, 0, 600.0, 0.0);
        hit(&mut arena, 1, 600.0, 0.0);
        let info = hit(&mut arena, third_car, 600.0, 0.0);
        assert_force(info.accumulated_hit_force, expected);
    }
}

#[test]
fn a_quick_repeated_hit_later_in_the_charge_adds_force() {
    let mut arena = make_arena();
    hit(&mut arena, 0, 1000.0, 0.0);
    wait(&mut arena, 120);
    hit(&mut arena, 0, 1000.0, 0.0);
    let info = hit(&mut arena, 0, 1000.0, 0.0);
    assert_force(info.accumulated_hit_force, 3000.0);
}

/// Move the bottom of a car into the ball. Return the state after each tick.
fn land_on_ball(arena: &mut Arena, speed: f32) -> Vec<DropshotInfo> {
    park(arena);

    let mut car = CarCore::default();
    car.phys.pos = Vec3A::new(0.0, 0.0, HIT_HEIGHT + 160.0);
    car.phys.vel = Vec3A::new(0.0, 0.0, -speed * 0.5);
    arena.place_car(0, car);

    let mut ball = *arena.get_ball_state();
    ball.phys.vel = Vec3A::new(0.0, 0.0, speed * 0.5);
    arena.set_ball_state(ball);

    (0..16)
        .map(|_| {
            arena.step_tick();
            arena.get_ball_state().ds_info
        })
        .collect()
}

#[test]
fn wheels_and_body_are_two_hits() {
    let mut arena = make_arena();
    hit(&mut arena, 1, 600.0, 0.0);
    wait(&mut arena, 120);

    let forces: Vec<f32> = land_on_ball(&mut arena, 1300.0)
        .iter()
        .map(|info| info.accumulated_hit_force)
        .collect();

    // The wheels touch first, at the full speed. The body touches later, after
    // the suspension decreased the speed.
    let mut steps = forces.clone();
    steps.dedup();
    assert_eq!(steps.len(), 3, "forces: {forces:?}");
    assert_force(steps[0], 600.0);
    assert_force(steps[1] - steps[0], 1300.0);
    let body_force = steps[2] - steps[1];
    assert!(
        (500.0..1290.0).contains(&body_force),
        "body force is {body_force}"
    );
}

#[test]
fn a_soft_landing_on_the_ball_is_one_hit() {
    let mut arena = make_arena();
    hit(&mut arena, 1, 600.0, 0.0);
    wait(&mut arena, 120);

    // The wheels hit above the minimum speed, and the body below it.
    let states = land_on_ball(&mut arena, 550.0);
    assert_force(states.last().unwrap().accumulated_hit_force, 1150.0);
}

#[test]
fn wheels_set_the_side_that_the_ball_damages() {
    let mut arena = make_arena();
    let states = land_on_ball(&mut arena, 1300.0);

    // Only the wheels touch the ball in the first tick that adds force.
    let info = states
        .iter()
        .find(|info| info.accumulated_hit_force > 0.0)
        .unwrap();
    assert_force(info.accumulated_hit_force, 1300.0);
    assert_eq!(info.y_target_dir, 1);
}

#[test]
fn json_keeps_all_charge_fields_and_reads_older_data() {
    let mut arena = make_arena();
    let info = hit(&mut arena, 0, 1500.0, 0.0);
    let mut json = serde_json::to_value(info).unwrap();
    let restored: DropshotInfo = serde_json::from_value(json.clone()).unwrap();
    assert_eq!(restored.recent_hit_force, info.recent_hit_force);
    assert_eq!(restored.charge_reset_tick, info.charge_reset_tick);
    assert_eq!(restored.last_hit_car_idx, Some(0));

    let fields = json.as_object_mut().unwrap();
    for field in ["recent_hit_force", "charge_reset_tick", "last_hit_car_idx"] {
        assert!(fields.remove(field).is_some());
    }
    let older: DropshotInfo = serde_json::from_value(json).unwrap();
    assert_eq!(older.accumulated_hit_force, info.accumulated_hit_force);
    assert_eq!(older.recent_hit_force, 0.0);
}
