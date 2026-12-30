//! Arena clone continuation tests.
//!
//! A cloned arena must continue as the original arena does. The comparisons
//! cover retained contacts, reused step buffers, sleeping state, boost-pad
//! membership, the random generator, events, and a demo that crosses respawn.

use std::sync::Once;

use glam::{Mat3A, Vec3A};
use rocketsim::{
    ActivationState, Arena, ArenaConfig, ArenaEvent, ArenaStepBuffers, BallState, BoostPadState,
    CarBodyConfig, CarControls, CarCore, CarState, GameMode, PhysState, Team, consts,
};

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

fn f32_bits_eq(a: f32, b: f32) -> bool {
    a.to_bits() == b.to_bits()
}

fn vec3a_bits_eq(a: Vec3A, b: Vec3A) -> bool {
    let aa = a.to_array();
    let bb = b.to_array();
    aa[0].to_bits() == bb[0].to_bits()
        && aa[1].to_bits() == bb[1].to_bits()
        && aa[2].to_bits() == bb[2].to_bits()
}

fn mat3a_bits_eq(a: Mat3A, b: Mat3A) -> bool {
    vec3a_bits_eq(a.x_axis, b.x_axis)
        && vec3a_bits_eq(a.y_axis, b.y_axis)
        && vec3a_bits_eq(a.z_axis, b.z_axis)
}

fn phys_bits_eq(a: &PhysState, b: &PhysState) -> bool {
    vec3a_bits_eq(a.pos, b.pos)
        && mat3a_bits_eq(a.rot_mat, b.rot_mat)
        && vec3a_bits_eq(a.vel, b.vel)
        && vec3a_bits_eq(a.ang_vel, b.ang_vel)
}

fn ball_bits_eq(a: &BallState, b: &BallState) -> bool {
    phys_bits_eq(&a.phys, &b.phys)
        && a.hs_info.y_target_dir == b.hs_info.y_target_dir
        && f32_bits_eq(a.hs_info.cur_target_speed, b.hs_info.cur_target_speed)
        && f32_bits_eq(a.hs_info.time_since_hit, b.hs_info.time_since_hit)
        && a.ds_info.charge_level == b.ds_info.charge_level
        && f32_bits_eq(
            a.ds_info.accumulated_hit_force,
            b.ds_info.accumulated_hit_force,
        )
        && f32_bits_eq(a.ds_info.recent_hit_force, b.ds_info.recent_hit_force)
        && a.ds_info.charge_reset_tick == b.ds_info.charge_reset_tick
        && a.ds_info.last_hit_car_idx == b.ds_info.last_hit_car_idx
        && a.ds_info.y_target_dir == b.ds_info.y_target_dir
        && a.ds_info.last_damage_tick == b.ds_info.last_damage_tick
        && a.tick_count_since_kickoff == b.tick_count_since_kickoff
        && a.activation_state == b.activation_state
        && f32_bits_eq(a.deactivation_time, b.deactivation_time)
}

fn car_bits_eq(a: &CarState, b: &CarState) -> bool {
    phys_bits_eq(a, b)
        && a.controls == b.controls
        && a.prev_controls() == b.prev_controls()
        && a.is_on_ground() == b.is_on_ground()
        && a.wheels_with_contact() == b.wheels_with_contact()
        && a.has_jumped == b.has_jumped
        && a.has_double_jumped == b.has_double_jumped
        && a.has_flipped == b.has_flipped
        && vec3a_bits_eq(a.flip_rel_torque, b.flip_rel_torque)
        && a.jump_ticks == b.jump_ticks
        && f32_bits_eq(a.flip_time, b.flip_time)
        && a.is_flipping == b.is_flipping
        && a.is_jumping == b.is_jumping
        && a.jump_hold_broken == b.jump_hold_broken
        && f32_bits_eq(a.air_time, b.air_time)
        && f32_bits_eq(a.air_time_since_jump, b.air_time_since_jump)
        && f32_bits_eq(a.boost, b.boost)
        && f32_bits_eq(a.time_since_boosted, b.time_since_boosted)
        && a.is_boosting == b.is_boosting
        && f32_bits_eq(a.boosting_time, b.boosting_time)
        && a.is_supersonic == b.is_supersonic
        && f32_bits_eq(a.supersonic_grace_timer, b.supersonic_grace_timer)
        && f32_bits_eq(a.handbrake_val, b.handbrake_val)
        && a.is_auto_flipping == b.is_auto_flipping
        && f32_bits_eq(a.auto_flip_timer, b.auto_flip_timer)
        && f32_bits_eq(a.auto_flip_torque_scale, b.auto_flip_torque_scale)
        && f32_bits_eq(a.bump_cooldown_timer, b.bump_cooldown_timer)
        && a.bump_cooldown_victim == b.bump_cooldown_victim
        && a.last_extra_hit_tick == b.last_extra_hit_tick
        && match (a.world_contact_normal(), b.world_contact_normal()) {
            (Some(x), Some(y)) => vec3a_bits_eq(x, y),
            (None, None) => true,
            _ => false,
        }
        && a.is_demoed == b.is_demoed
        && f32_bits_eq(a.demo_respawn_timer, b.demo_respawn_timer)
}

fn pad_bits_eq(a: &BoostPadState, b: &BoostPadState) -> bool {
    f32_bits_eq(a.cooldown, b.cooldown) && a.touching_car_idxs == b.touching_car_idxs
}

/// Compare every state that a caller can observe, including retained contacts,
/// solver order, low-level body values, and the last-step events.
fn assert_arenas_equal(a: &Arena, b: &Arena) {
    assert_eq!(a.tick_count(), b.tick_count(), "tick count diverged");
    assert_eq!(a.game_mode(), b.game_mode(), "game mode diverged");
    assert_eq!(
        format!("{:?}", a.get_config()),
        format!("{:?}", b.get_config()),
        "config diverged"
    );
    assert_eq!(a.num_cars(), b.num_cars(), "car count diverged");

    let ab = a.get_ball_state();
    let bb = b.get_ball_state();
    assert!(ball_bits_eq(ab, bb), "ball diverged\na={ab:?}\nb={bb:?}");

    for car_idx in 0..a.num_cars() {
        let ca = a.get_car_state(car_idx);
        let cb = b.get_car_state(car_idx);
        assert!(
            car_bits_eq(ca, cb),
            "car {car_idx} diverged\na={ca:?}\nb={cb:?}"
        );
        // The debug form includes the private cache fields.
        assert_eq!(
            format!("{ca:?}"),
            format!("{cb:?}"),
            "car {car_idx} cache diverged"
        );

        let ia = a.get_car_info(car_idx);
        let ib = b.get_car_info(car_idx);
        assert!(
            ia.idx == ib.idx && ia.team == ib.team && ia.config == ib.config,
            "car {car_idx} info diverged: {ia:?} vs {ib:?}"
        );
    }

    assert_eq!(a.num_boost_pads(), b.num_boost_pads(), "pad count diverged");
    for pad_idx in 0..a.num_boost_pads() {
        let pa = a.get_boost_pad_state(pad_idx);
        let pb = b.get_boost_pad_state(pad_idx);
        assert!(
            pad_bits_eq(&pa, &pb),
            "pad {pad_idx} diverged: {pa:?} vs {pb:?}"
        );
        let ca = a.get_boost_pad_config(pad_idx);
        let cb = b.get_boost_pad_config(pad_idx);
        assert!(
            vec3a_bits_eq(ca.pos, cb.pos) && ca.is_big == cb.is_big,
            "pad {pad_idx} config diverged"
        );
    }

    if a.game_mode() == GameMode::Dropshot {
        assert_eq!(a.get_tile_states(), b.get_tile_states(), "tiles diverged");
    }

    let manifolds_a: Vec<_> = a.contact_manifolds().collect();
    let manifolds_b: Vec<_> = b.contact_manifolds().collect();
    assert_eq!(
        manifolds_a.len(),
        manifolds_b.len(),
        "manifold count diverged"
    );
    assert_eq!(
        manifolds_a, manifolds_b,
        "retained contacts or solver order diverged"
    );

    let bodies_a: Vec<_> = a.physics_body_ids().collect();
    let bodies_b: Vec<_> = b.physics_body_ids().collect();
    assert_eq!(bodies_a.len(), bodies_b.len(), "body count diverged");
    for (body_a, body_b) in bodies_a.into_iter().zip(bodies_b) {
        assert_eq!(
            a.body_state(body_a).unwrap(),
            b.body_state(body_b).unwrap(),
            "body state diverged at {}",
            body_a.index()
        );
        assert_eq!(
            format!("{:?}", a.body_info(body_a).unwrap()),
            format!("{:?}", b.body_info(body_b).unwrap()),
            "body info diverged at {}",
            body_a.index()
        );
    }

    assert_eq!(
        format!("{:?}", a.get_last_step_events()),
        format!("{:?}", b.get_last_step_events()),
        "last-step events diverged"
    );
}

#[test]
fn arena_clone_steps_identically_soccar() {
    ensure_init();

    let mut arena = Arena::new_with_config(ArenaConfig::new(GameMode::Soccar).with_rng_seed(1234));
    let c0 = arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
    let c1 = arena.add_car(Team::Orange, CarBodyConfig::DOMINUS);
    arena.reset_to_random_kickoff(Some(42));

    let ctrls = [
        CarControls {
            throttle: 1.0,
            steer: 0.3,
            boost: true,
            ..CarControls::DEFAULT
        },
        CarControls {
            throttle: 0.5,
            steer: -0.5,
            jump: true,
            ..CarControls::DEFAULT
        },
    ];

    // Warm up: drive into contact so manifolds/broadphase are non-trivial
    for tick in 0..120 {
        arena.set_car_controls(c0, ctrls[(tick / 10) % 2]);
        arena.set_car_controls(c1, ctrls[(tick / 7) % 2]);
        arena.step_tick();
    }

    let mut clone = arena.clone();
    assert!(clone.vis.is_none(), "clone vis must be None");
    assert_arenas_equal(&arena, &clone);

    // Step both identically for 240 ticks, compare every tick
    for tick in 0..240 {
        let cc0 = ctrls[(tick / 13) % 2];
        let cc1 = ctrls[(tick / 11) % 2];
        arena.set_car_controls(c0, cc0);
        arena.set_car_controls(c1, cc1);
        clone.set_car_controls(c0, cc0);
        clone.set_car_controls(c1, cc1);
        arena.step_tick();
        clone.step_tick();
        assert_arenas_equal(&arena, &clone);
    }
}

#[test]
fn arena_clone_preserves_rng_and_pads() {
    ensure_init();

    let mut arena = Arena::new_with_config(ArenaConfig::new(GameMode::Soccar).with_rng_seed(999));
    arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
    arena.reset_to_random_kickoff(Some(7));
    for _ in 0..30 {
        arena.step_tick();
    }
    let mut clone = arena.clone();

    // The next generator value must match. A clone that does not keep the
    // generator state returns a different value here.
    assert_eq!(
        arena.rng.u64(..),
        clone.rng.u64(..),
        "clone must keep the generator state"
    );

    // RNG state cloned: next random kickoffs must match exactly
    arena.reset_to_random_kickoff(None);
    clone.reset_to_random_kickoff(None);
    assert_arenas_equal(&arena, &clone);

    // Boost pad timers and membership cloned: drain a pad, clone, verify both.
    let mut arena2 = Arena::new(GameMode::Soccar);
    let car = arena2.add_car(Team::Blue, CarBodyConfig::OCTANE);
    let pad_idx = (0..arena2.num_boost_pads())
        .find(|&idx| arena2.get_boost_pad_config(idx).is_big)
        .expect("Soccar must have a big pad");
    let pad_pos = arena2.get_boost_pad_config(pad_idx).pos;
    let mut st = *arena2.get_car_state(car);
    st.pos = pad_pos;
    // The pad sampler tests for horizontal motion. A small sideways drift
    // keeps a placement eligible on the first step.
    st.vel = Vec3A::new(24.0, 0.0, 0.0);
    st.ang_vel = Vec3A::ZERO;
    st.boost = 0.0;
    arena2.seed_car_state(car, st);
    arena2.step_tick();
    assert!(
        arena2.get_car_state(car).boost > 0.0,
        "should have collected pad"
    );
    assert!(
        arena2
            .get_boost_pad_state(pad_idx)
            .touching_car_idxs
            .contains(&car),
        "fixture must retain pad membership"
    );

    let mut clone2 = arena2.clone();
    assert_arenas_equal(&arena2, &clone2);
    // Step 60 ticks, pads must stay in sync
    for _ in 0..60 {
        arena2.step_tick();
        clone2.step_tick();
        assert_arenas_equal(&arena2, &clone2);
        assert!(
            clone2.get_boost_pad_state(pad_idx).cooldown > 0.0,
            "the cooldown must remain active in the tested span"
        );
    }
}

#[test]
fn arena_clone_dropshot_tiles() {
    ensure_init();
    let mut arena = Arena::new(GameMode::Dropshot);
    arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
    arena.reset_to_random_kickoff(Some(3));
    for _ in 0..60 {
        arena.step_tick();
    }
    let mut clone = arena.clone();
    assert_arenas_equal(&arena, &clone);
    for _ in 0..120 {
        arena.step_tick();
        clone.step_tick();
        assert_arenas_equal(&arena, &clone);
    }
    // Explicit user change diverges (allowed): change only one arena
    let mut tiles = *clone.get_tile_states();
    tiles.states[0][0] = rocketsim::TileDamageState::Broken;
    clone.set_tile_states(tiles);
    assert_ne!(arena.get_tile_states(), clone.get_tile_states());
}

#[test]
fn arena_clone_ball_only_and_mid_contact() {
    ensure_init();
    // Ball resting on floor -> persistent manifold present
    let mut arena = Arena::new(GameMode::Soccar);
    arena.set_ball_state(rocketsim::BallState {
        phys: PhysState {
            pos: Vec3A::new(0.0, 0.0, 93.15),
            rot_mat: Mat3A::IDENTITY,
            vel: Vec3A::ZERO,
            ang_vel: Vec3A::ZERO,
        },
        ..Default::default()
    });
    for _ in 0..30 {
        arena.step_tick();
    }
    assert!(
        arena.num_persistent_manifolds() > 0,
        "expected contact manifold"
    );
    let mut clone = arena.clone();
    assert_arenas_equal(&arena, &clone);
    for _ in 0..60 {
        arena.step_tick();
        clone.step_tick();
        assert_arenas_equal(&arena, &clone);
    }
}

/// A warm starting contact must survive a clone, including reused step
/// buffers. The car must hit the ball, so the events are not all empty.
#[test]
fn arena_clone_warm_contact_with_external_buffers() {
    ensure_init();

    let mut arena = Arena::new_with_config(ArenaConfig::new(GameMode::Soccar).with_rng_seed(2024));
    let blue = arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
    let orange = arena.add_car(Team::Orange, CarBodyConfig::DOMINUS);

    // Put the ball on the floor. The floor contact is retained across the
    // clone.
    let mut ball = BallState::DEFAULT;
    ball.phys.pos = Vec3A::new(0.0, 0.0, consts::ball::REST_Z);
    ball.phys.vel = Vec3A::ZERO;
    ball.phys.ang_vel = Vec3A::ZERO;
    ball.wake();
    arena.set_ball_state(ball);

    // Place the blue car behind the ball and face it down field (+X).
    let blue_phys = PhysState {
        pos: Vec3A::new(-500.0, 0.0, consts::car::spawn::REST_Z),
        rot_mat: Mat3A::IDENTITY,
        vel: Vec3A::ZERO,
        ang_vel: Vec3A::ZERO,
    };
    arena.place_car(blue, CarCore::grounded(blue_phys, 0.0));
    arena.refresh_car_contacts(blue);

    // Let the ball settle onto the floor and keep a retained contact.
    for _ in 0..20 {
        arena.step_tick();
    }

    assert!(
        arena.num_persistent_manifolds() > 0,
        "fixture must retain a contact manifold"
    );

    // The current solver does not write a natural warm-start impulse back to
    // the retained point. Inject one through the physics API so the test
    // covers the value that a clone must keep.
    let ball_body = arena.ball_body_id();
    let mut manifolds: Vec<_> = arena.contact_manifolds().collect();
    let mut injected = false;
    for manifold in &mut manifolds {
        if manifold.body0 == ball_body || manifold.body1 == ball_body {
            for point in &mut manifold.points {
                point.applied_impulse = 2.0;
                injected = true;
            }
        }
    }
    assert!(injected, "fixture must have a ball contact manifold");
    arena.set_contact_manifolds(&manifolds).unwrap();
    assert!(
        arena.contact_manifolds().any(|manifold| manifold
            .points
            .iter()
            .any(|point| point.applied_impulse == 2.0)),
        "fixture must retain the injected warm-start impulse"
    );

    let mut plain = arena.clone();
    let mut buffered = arena.clone();
    assert_arenas_equal(&arena, &plain);
    assert_arenas_equal(&arena, &buffered);

    // Reuse buffers that a different arena filled with retained contacts.
    let mut buffers = ArenaStepBuffers::new();
    arena.clone().step_tick_with_buffers(&mut buffers);

    let alternate_controls = [
        CarControls {
            throttle: 1.0,
            steer: 0.4,
            ..CarControls::DEFAULT
        },
        CarControls {
            throttle: 0.5,
            steer: -0.6,
            jump: true,
            ..CarControls::DEFAULT
        },
        CarControls {
            throttle: 1.0,
            pitch: -0.5,
            ..CarControls::DEFAULT
        },
    ];
    let mut hit_ball = false;
    for tick in 0..180 {
        let blue_controls = if tick < 120 {
            CarControls {
                throttle: 1.0,
                boost: true,
                ..CarControls::DEFAULT
            }
        } else {
            alternate_controls[(tick / 7) % alternate_controls.len()]
        };
        let orange_controls = alternate_controls[(tick / 11) % alternate_controls.len()];

        for stepped in [&mut arena, &mut plain, &mut buffered] {
            stepped.set_car_controls(blue, blue_controls);
            stepped.set_car_controls(orange, orange_controls);
        }

        arena.step_tick();
        plain.step_tick();
        buffered.step_tick_with_buffers(&mut buffers);

        hit_ball |= arena
            .get_last_step_events()
            .iter()
            .any(|event| matches!(event, ArenaEvent::CarHitBall(_)));

        assert_arenas_equal(&arena, &plain);
        assert_arenas_equal(&arena, &buffered);
    }

    assert!(
        hit_ball,
        "the continuation must include a car-ball contact, not a static scene"
    );
}

#[test]
fn arena_clone_preserves_sleeping_ball() {
    let mut arena = Arena::new(GameMode::TheVoid);

    let mut ball = BallState::DEFAULT;
    ball.phys.pos = Vec3A::new(100.0, -50.0, 1000.0);
    ball.activation_state = ActivationState::Sleeping;
    ball.deactivation_time = 1.25;
    arena.set_ball_state(ball);
    arena.sleep_ball();

    let sleeping = *arena.get_ball_state();
    assert_eq!(sleeping.activation_state, ActivationState::Sleeping);
    assert_eq!(
        sleeping.deactivation_time.to_bits(),
        1.25f32.to_bits(),
        "the fixture must keep a nontrivial sleep timer"
    );
    let sleeping_pos = sleeping.phys.pos;

    let mut clone = arena.clone();
    assert_arenas_equal(&arena, &clone);

    for _ in 0..240 {
        arena.step_tick();
        clone.step_tick();
        assert_arenas_equal(&arena, &clone);
        assert_eq!(
            clone.get_ball_state().activation_state,
            ActivationState::Sleeping
        );
    }

    assert_eq!(
        clone.get_ball_state().phys.pos,
        sleeping_pos,
        "a sleeping ball must not move"
    );
}

#[test]
fn arena_clone_crosses_demo_respawn() {
    ensure_init();

    let mut arena = Arena::new_with_config(ArenaConfig::new(GameMode::Soccar).with_rng_seed(55));
    let car = arena.add_car(Team::Blue, CarBodyConfig::OCTANE);

    arena.step_tick();
    arena.demolish_car(car);

    let respawn_ticks = (arena.mutator_config().respawn_delay / consts::TICK_TIME).round() as u64;
    let expected_respawn_tick = 1 + respawn_ticks + 1;
    let checkpoint_tick = expected_respawn_tick - 10;
    while arena.tick_count() < checkpoint_tick {
        arena.step_tick();
    }

    let demoed = arena.get_car_state(car);
    assert!(demoed.is_demoed, "fixture must clone a demoed car");
    assert!(
        demoed.demo_respawn_timer > 0.0,
        "fixture must clone before the respawn"
    );

    let mut clone = arena.clone();
    assert_arenas_equal(&arena, &clone);

    let mut reference_respawn = None;
    let mut clone_respawn = None;
    for _ in checkpoint_tick..=expected_respawn_tick + 5 {
        arena.step_tick();
        clone.step_tick();
        assert_arenas_equal(&arena, &clone);

        let reference_state = arena.get_car_state(car);
        let clone_state = clone.get_car_state(car);
        assert_eq!(reference_state.is_demoed, clone_state.is_demoed);

        if !reference_state.is_demoed && reference_respawn.is_none() {
            reference_respawn = Some(arena.tick_count());
        }
        if !clone_state.is_demoed && clone_respawn.is_none() {
            clone_respawn = Some(clone.tick_count());
        }
    }

    assert_eq!(
        reference_respawn,
        Some(expected_respawn_tick),
        "the reference did not cross the respawn tick"
    );
    assert_eq!(
        clone_respawn,
        Some(expected_respawn_tick),
        "the clone did not cross the respawn tick"
    );
    assert!(
        arena.get_car_state(car).phys.vel.z < 0.0,
        "the respawn tick must simulate the new body"
    );
}
