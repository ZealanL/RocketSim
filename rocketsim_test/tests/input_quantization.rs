//! Consumer-local throttle and steering quantization.
//!
//! Compare independent arenas only.
//! Keep controls raw. Quantize only at force consumers.
//! Sticky force uses the boost-forced throttle. Auto-roll uses the quantized
//! throttle. Avoid gate effects in force tests.

use std::sync::Once;

use glam::{Mat3A, Vec3A};
use rocketsim::{Arena, CarBodyConfig, CarControls, CarCore, CarState, GameMode, PhysState, Team};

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

/// Independent scalar form of the known asymmetric 8-bit rule.
///
/// Negatives use 128. Positives use 127. Zero stays zero.
/// Mirror `shared/quantize.rs` without calling it.
/// Use explicit fixtures below to check this helper.
fn expected_quantized_axis(x: f32) -> f32 {
    let clamped = x.clamp(-1.0, 1.0);
    let scale = if clamped < 0.0 { 128.0 } else { 127.0 };
    let biased = clamped * scale + 128.0;
    let w = biased + biased + 0.5;
    let rounded = w.round();
    let byte = ((rounded as i32 >> 1) & 0xFF) as f32;
    let s = byte - 128.0;
    if s < 0.0 { s / 128.0 } else { s / 127.0 }
}

fn air_start(pos: Vec3A, vel: Vec3A) -> CarState {
    let core = CarCore::aerial(PhysState {
        pos,
        rot_mat: Mat3A::IDENTITY,
        vel,
        ang_vel: Vec3A::ZERO,
    })
    .with_boost(50.0);
    CarState::from(core)
}

fn ground_start(pos: Vec3A, vel: Vec3A) -> CarState {
    let mut state = CarState::DEFAULT;
    state.phys = PhysState {
        pos,
        rot_mat: Mat3A::IDENTITY,
        vel,
        ang_vel: Vec3A::ZERO,
    };
    state.boost = 50.0;
    state
}

fn run_air_case(start: CarState, controls: CarControls, steps: usize) -> CarState {
    ensure_init();
    let mut arena = Arena::new(GameMode::Soccar);
    let idx = arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
    arena.seed_car_state(idx, start);
    arena.reset_car_transient_contacts(idx);
    arena.clear_persistent_manifolds();
    for _ in 0..steps {
        arena.set_car_controls(idx, controls);
        arena.step_tick();
    }
    *arena.get_car_state(idx)
}

fn run_ground_case(start: CarState, controls: CarControls, steps: usize) -> CarState {
    ensure_init();
    let mut arena = Arena::new(GameMode::Soccar);
    let idx = arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
    arena.seed_car_state(idx, start);
    arena.reset_car_transient_contacts(idx);
    arena.clear_persistent_manifolds();
    // Warm up wheels on flat ground with neutral inputs.
    // Both arenas use the same warmup. Test inputs start after warmup.
    for _ in 0..30 {
        arena.set_car_controls(idx, CarControls::DEFAULT);
        arena.step_tick();
    }
    for _ in 0..steps {
        arena.set_car_controls(idx, controls);
        arena.step_tick();
    }
    *arena.get_car_state(idx)
}

fn pos_diff(a: &CarState, b: &CarState) -> f32 {
    (a.pos - b.pos).length()
}

fn vel_diff(a: &CarState, b: &CarState) -> f32 {
    (a.vel - b.vel).length()
}

#[test]
fn quant_rule_fixtures_match_asymmetric_levels() {
    // Explicit levels. Positives use k/127. Negatives use k/128.
    let cases: &[(f32, f32)] = &[
        (0.0, 0.0),
        (1.0, 1.0),
        (-1.0, -1.0),
        (0.002, 0.0),
        (-0.002, 0.0),
        (0.003, 0.0),
        (-0.003, 0.0),
        (0.5, 64.0 / 127.0),
        (-0.5, -64.0 / 128.0),
        (0.6, 76.0 / 127.0),
        (-0.6, -77.0 / 128.0),
        (0.3, 38.0 / 127.0),
        (-0.3, -38.0 / 128.0),
        // Same-bin pairs share one level.
        (0.5005, 64.0 / 127.0),
        (0.507, 64.0 / 127.0),
        (0.503, 64.0 / 127.0),
        (0.505, 64.0 / 127.0),
        (-0.5005, -64.0 / 128.0),
        (-0.503, -64.0 / 128.0),
    ];
    for (raw, expected) in cases {
        let got = expected_quantized_axis(*raw);
        assert!(
            (got - expected).abs() < 1e-7,
            "raw={raw} got={got} expected={expected}"
        );
    }
}

#[test]
fn controls_stay_raw_after_tick() {
    ensure_init();
    let mut arena = Arena::new(GameMode::Soccar);
    let idx = arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
    let start = ground_start(Vec3A::new(0.0, 0.0, 17.0), Vec3A::ZERO);
    arena.seed_car_state(idx, start);
    arena.reset_car_transient_contacts(idx);
    arena.clear_persistent_manifolds();

    let controls = CarControls {
        throttle: 0.5,
        steer: 0.503,
        ..CarControls::DEFAULT
    };
    arena.set_car_controls(idx, controls);
    arena.step_tick();

    let stored = *arena.get_car_controls(idx);
    assert!(
        (stored.throttle - 0.5).abs() < 1e-9,
        "throttle must stay raw, got {}",
        stored.throttle
    );
    assert!(
        (stored.steer - 0.503).abs() < 1e-9,
        "steer must stay raw, got {}",
        stored.steer
    );
    // Quantized levels differ from raw. Stored values must not equal them.
    let q_throttle = expected_quantized_axis(0.5);
    assert!(
        (q_throttle - 0.5).abs() > 1e-4,
        "fixture needs raw != quantized for throttle"
    );
    assert!(
        (stored.throttle - q_throttle).abs() > 1e-4,
        "stored throttle must not be quantized"
    );
}

#[test]
fn tiny_and_nonzero_throttle_match_quantized_levels() {
    // Air and ground, tiny and nonzero: tiny inputs round to zero, nonzero
    // raw inputs match their explicit quantized levels. Boost stays off.
    type RunFn = fn(CarState, CarControls, usize) -> CarState;
    let zero = CarControls::DEFAULT;
    let cases: [(&str, RunFn, CarState, bool); 4] = [
        (
            "air tiny",
            run_air_case,
            air_start(Vec3A::new(0.0, 0.0, 1500.0), Vec3A::ZERO),
            true,
        ),
        (
            "air nonzero",
            run_air_case,
            air_start(Vec3A::new(0.0, 0.0, 1500.0), Vec3A::ZERO),
            false,
        ),
        (
            "ground tiny",
            run_ground_case,
            ground_start(Vec3A::new(0.0, 0.0, 17.0), Vec3A::new(800.0, 0.0, 0.0)),
            true,
        ),
        (
            "ground nonzero",
            run_ground_case,
            ground_start(Vec3A::new(0.0, 0.0, 17.0), Vec3A::new(500.0, 0.0, 0.0)),
            false,
        ),
    ];
    for (label, run, start, tiny) in cases {
        let tol = if label.starts_with("air") { 1e-4 } else { 1e-3 };
        let controls = |throttle: f32| CarControls {
            throttle,
            ..CarControls::DEFAULT
        };
        if tiny {
            let base = run(start, zero, 60);
            for sign in [0.002_f32, -0.002] {
                let got = run(start, controls(sign), 60);
                assert!(
                    pos_diff(&got, &base) < tol && vel_diff(&got, &base) < tol,
                    "{label}: tiny throttle {sign} must match zero"
                );
            }
            // Sanity: full throttle must move the car. This proves the
            // test can see throttle force on this path.
            let full = run(start, controls(1.0), 60);
            if label.starts_with("air") {
                assert!(
                    (full.vel.x - base.vel.x) > 5.0,
                    "full throttle must add forward speed in air"
                );
            } else {
                assert!(
                    (full.vel.x - base.vel.x).abs() > 10.0,
                    "full throttle must change ground speed"
                );
            }
        } else {
            for (raw, quantized) in [(0.5_f32, 64.0_f32 / 127.0), (-0.6, -77.0_f32 / 128.0)] {
                if label.starts_with("air") {
                    assert!((expected_quantized_axis(raw) - quantized).abs() < 1e-7);
                }
                let a = run(start, controls(raw), 60);
                let b = run(start, controls(quantized), 60);
                assert!(
                    pos_diff(&a, &b) < tol && vel_diff(&a, &b) < tol,
                    "{label}: raw {raw} must match quantized {quantized}"
                );
            }
        }
    }
}

#[test]
fn steer_same_bin_matches_on_ground() {
    // Steering force path. Throttle stays at exact 1.0.
    // Both steers in each pair share one quantization bin.
    // Four-wheel contact keeps auto-roll off.
    let start = ground_start(Vec3A::new(0.0, -2000.0, 17.0), Vec3A::new(1000.0, 0.0, 0.0));

    let mk = |steer: f32| CarControls {
        throttle: 1.0,
        steer,
        ..CarControls::DEFAULT
    };

    let a = run_ground_case(start, mk(0.5005), 90);
    let b = run_ground_case(start, mk(0.507), 90);
    assert!(
        pos_diff(&a, &b) < 1e-3 && vel_diff(&a, &b) < 1e-3,
        "steers in same positive bin must match"
    );

    let c = run_ground_case(start, mk(-0.5005), 90);
    let d = run_ground_case(start, mk(-0.503), 90);
    assert!(
        pos_diff(&c, &d) < 1e-3 && vel_diff(&c, &d) < 1e-3,
        "steers in same negative bin must match"
    );

    // Sanity: left and right steers must diverge.
    // This proves the test can see steering.
    let left = run_ground_case(start, mk(0.5), 90);
    let right = run_ground_case(start, mk(-0.5), 90);
    assert!(
        pos_diff(&left, &right) > 10.0,
        "opposite steers must diverge on ground"
    );
}

#[test]
fn boost_overrides_tiny_throttle_in_air() {
    // Start with boost already active to isolate the latched throttle
    // override from the first activation tick.
    let mut start = air_start(Vec3A::new(0.0, 0.0, 1500.0), Vec3A::ZERO);
    start.is_boosting = true;
    start.boosting_time = 0.05;

    let mk = |throttle: f32| CarControls {
        throttle,
        boost: true,
        ..CarControls::DEFAULT
    };

    let tiny = run_air_case(start, mk(0.002), 60);
    let zero = run_air_case(start, mk(0.0), 60);
    let half = run_air_case(start, mk(0.5), 60);

    assert!(
        pos_diff(&tiny, &zero) < 1e-4 && vel_diff(&tiny, &zero) < 1e-4,
        "boost must override tiny vs zero throttle in air"
    );
    assert!(
        pos_diff(&half, &zero) < 1e-4 && vel_diff(&half, &zero) < 1e-4,
        "boost must override half vs zero throttle in air"
    );

    // Sanity: boost must add speed compared with no boost.
    let no_boost = run_air_case(start, CarControls::DEFAULT, 60);
    assert!(
        (zero.vel.x - no_boost.vel.x) > 5.0,
        "boost must add forward speed in air"
    );
}

#[test]
fn boost_forces_ground_throttle_to_one() {
    // Held boost with boost left forces the ground throttle to 1.0.
    // Use speed above the stopping threshold so sticky gates match.
    let start = ground_start(Vec3A::new(0.0, 0.0, 17.0), Vec3A::new(800.0, 0.0, 0.0));

    let mk = |throttle: f32| CarControls {
        throttle,
        boost: true,
        ..CarControls::DEFAULT
    };

    let tiny = run_ground_case(start, mk(0.002), 60);
    let zero = run_ground_case(start, mk(0.0), 60);
    let full = run_ground_case(start, mk(1.0), 60);

    assert!(
        pos_diff(&tiny, &zero) < 1e-3 && vel_diff(&tiny, &zero) < 1e-3,
        "boost must override tiny vs zero throttle on ground"
    );
    assert!(
        pos_diff(&full, &zero) < 1e-3 && vel_diff(&full, &zero) < 1e-3,
        "boost must force the ground throttle to 1.0"
    );

    // Sanity: boost must add speed compared with no boost.
    let no_boost = run_ground_case(start, CarControls::DEFAULT, 60);
    assert!(
        vel_diff(&zero, &no_boost) > 50.0,
        "boost must add forward speed on ground"
    );
}
