use glam::Vec3A;
use rocketsim::{Arena, BallState, GameMode, consts::snowday::PUCK_HEIGHT};

const MESH_PATH: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../collision_meshes");
const TICK_RATE: u8 = 120;
const TICKS_PER_SECOND: u32 = TICK_RATE as u32;
const TIMEOUT_TICKS: u32 = 10 * TICKS_PER_SECOND;
const QUIET_TICKS: u32 = TICKS_PER_SECOND / 2;
const DROP_HEIGHT: f32 = 160.0;
const DROP_SPIN: f32 = 1.0;

struct PuckMotion {
    height: f32,
    up_z: f32,
    velocity: Vec3A,
    angular_velocity: Vec3A,
}

fn measure_settle_time(backend: &str, mut step: impl FnMut() -> PuckMotion) -> Option<u32> {
    let mut quiet_ticks = 0;
    let mut last = None;
    for tick in 1..=TIMEOUT_TICKS {
        let motion = step();
        // Accept either flat face. Check motion as well as the pose so a
        // puck passing through level during a tumble does not count.
        if (motion.height - PUCK_HEIGHT / 2.0).abs() < 8.0
            && motion.up_z.abs() > 0.999
            && motion.velocity.length() < 5.0
            && motion.angular_velocity.length() < 0.1
        {
            quiet_ticks += 1;
            if quiet_ticks == QUIET_TICKS {
                let settled_at = tick - QUIET_TICKS + 1;
                println!(
                    "{backend}: settled after {settled_at} ticks ({:.2} simulated seconds)",
                    f64::from(settled_at) / f64::from(TICK_RATE),
                );
                return Some(settled_at);
            }
        } else {
            quiet_ticks = 0;
        }
        last = Some(motion);
    }

    let motion = last.unwrap();
    println!(
        "{backend}: timed out after {TIMEOUT_TICKS} ticks; height {:.2} uu, up.z {:.3}, \
         speed {:.2} uu/s, angular speed {:.2} rad/s",
        motion.height,
        motion.up_z,
        motion.velocity.length(),
        motion.angular_velocity.length(),
    );
    None
}

#[test]
fn snowday_puck_settles_after_a_spinning_drop() {
    rocketsim::init(MESH_PATH, true).unwrap();
    let mut arena = Arena::new(GameMode::Snowday);
    let mut puck = BallState::DEFAULT;
    puck.phys.pos = Vec3A::Z * DROP_HEIGHT;
    puck.phys.ang_vel = Vec3A::Y * DROP_SPIN;
    arena.set_ball_state(puck);

    #[cfg(feature = "v2")]
    measure_v2_drop();

    let settled = measure_settle_time("v3", || {
        arena.step_tick();
        let puck = arena.get_ball_state();
        PuckMotion {
            height: puck.pos.z,
            up_z: puck.rot_mat.z_axis.z,
            velocity: puck.vel,
            angular_velocity: puck.ang_vel,
        }
    });
    assert!(settled.is_some(), "the puck did not settle on a flat face");
}

#[cfg(feature = "v2")]
fn measure_v2_drop() {
    use rocketsim_rs::{
        math::{RotMat, Vec3},
        sim::{Arena, GameMode},
    };

    rocketsim_rs::init(Some(MESH_PATH), true);
    let mut arena = Arena::new(GameMode::Snowday, Default::default(), TICK_RATE);
    let mut puck = arena.pin_mut().get_ball();
    puck.pos = Vec3::new(0.0, 0.0, DROP_HEIGHT);
    puck.vel = Vec3::new(0.0, 0.0, 0.0);
    puck.ang_vel = Vec3::new(0.0, DROP_SPIN, 0.0);
    puck.rot_mat = RotMat {
        forward: Vec3::new(1.0, 0.0, 0.0),
        right: Vec3::new(0.0, 1.0, 0.0),
        up: Vec3::new(0.0, 0.0, 1.0),
    };
    arena.pin_mut().set_ball(puck);

    let to_glam = |v: Vec3| Vec3A::new(v.x, v.y, v.z);
    measure_settle_time("v2", || {
        arena.pin_mut().step(1);
        let puck = arena.pin_mut().get_ball();
        PuckMotion {
            height: puck.pos.z,
            up_z: puck.rot_mat.up.z,
            velocity: to_glam(puck.vel),
            angular_velocity: to_glam(puck.ang_vel),
        }
    });
}
