//! Kickoff launch tests for Dropshot and Hoops.
//!
//! Both modes launch the ball straight up after a short delay. The launch
//! must not fire if the ball is not at the center.

use std::sync::Once;

use rocketsim::{
    Arena, CarBodyConfig, GameMode, Team,
    consts::{ball, dropshot},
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

#[test]
fn dropshot_and_hoops_launch_ball_upward_after_kickoff_delay() {
    ensure_init();

    // The launch crosses at tick 32 for both delays. The first launched
    // state is the one with tick_count_since_kickoff == 33.
    for (mode, launch_vel_z) in [
        (GameMode::Dropshot, dropshot::BALL_LAUNCH_Z_VEL),
        (GameMode::Hoops, ball::HOOPS_LAUNCH_Z_VEL),
    ] {
        let mut arena = Arena::new(mode);
        arena.add_car(Team::Blue, CarBodyConfig::OCTANE);
        arena.add_car(Team::Orange, CarBodyConfig::OCTANE);
        arena.reset_to_random_kickoff(Some(0));

        let mut peak_z = 0.0f32;
        let mut launched_vel = None;
        for _ in 0..240 {
            arena.step_tick();
            let ball = arena.get_ball_state();
            peak_z = peak_z.max(ball.phys.pos.z);

            if ball.tick_count_since_kickoff == 31 {
                assert!(
                    ball.phys.vel.z.abs() < 1.0,
                    "{mode:?}: ball launched before the delay: vel={:?}",
                    ball.phys.vel
                );
            }
            if ball.tick_count_since_kickoff == 33 {
                launched_vel = Some(ball.phys.vel);
            }
        }

        let vel = launched_vel.unwrap_or_else(|| panic!("{mode:?}: no tick 33 state"));
        assert!(
            vel.x.abs() < 1.0 && vel.y.abs() < 1.0,
            "{mode:?}: launch is not straight up: vel={vel:?}"
        );
        assert!(
            vel.z > launch_vel_z * 0.9,
            "{mode:?}: launch velocity z={} uu/s, expected about {launch_vel_z} uu/s",
            vel.z
        );
        assert!(
            peak_z > 700.0,
            "{mode:?}: ball peak z={peak_z} uu, expected a high launch arc"
        );
    }
}

#[test]
fn kickoff_launch_does_not_fire_when_ball_is_off_center() {
    ensure_init();

    let mut arena = Arena::new(GameMode::Dropshot);
    arena.reset_to_random_kickoff(Some(0));

    let mut ball = *arena.get_ball_state();
    ball.phys.pos.x = 1000.0;
    arena.set_ball_state(ball);

    let mut peak_z = 0.0f32;
    let mut peak_vel_z = 0.0f32;
    for _ in 0..60 {
        arena.step_tick();
        let ball = arena.get_ball_state();
        peak_z = peak_z.max(ball.phys.pos.z);
        peak_vel_z = peak_vel_z.max(ball.phys.vel.z);
    }

    assert!(
        peak_vel_z < 50.0 && peak_z < 150.0,
        "off-center ball launched: peak vel z={peak_vel_z} uu/s, peak z={peak_z} uu"
    );
}
