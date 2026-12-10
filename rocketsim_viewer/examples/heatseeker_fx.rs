//! Send a Heatseeker shot to a running viewer. Hold its final frame for review.

#[path = "support/photo.rs"]
mod photo;

use std::{thread, time::Duration};

use clap::{Parser, ValueEnum};
use glam::Vec3A;
use rocketsim::{
    Arena, GameMode,
    consts::{TICK_TIME, heatseeker},
};
use rocketsim_vis::{NetVis, proto::SceneMetadata};

#[derive(Clone, Copy, ValueEnum)]
enum Shot {
    Neutral,
    Blue,
    Orange,
    TopSpeed,
    Redirect,
}

#[derive(Parser)]
struct Args {
    #[arg(value_enum)]
    shot: Shot,
    #[arg(long, default_value = "127.0.0.1:39201")]
    viewer: String,
}

fn main() -> std::io::Result<()> {
    let args = Args::parse();
    photo::init_meshes();
    let arena = Arena::new(GameMode::Heatseeker);
    let mut state = arena.get_arena_state();
    let vis = NetVis::connect_attached(&args.viewer)?;
    vis.set_scene_metadata(SceneMetadata::try_from_arena(&arena)?);
    let publisher = vis.publisher();
    let interval = Duration::from_secs_f32(2.0 * TICK_TIME);
    const END: u64 = 72;
    for tick in (0..=END).step_by(2) {
        if !publisher.is_active() {
            return Ok(());
        }
        let t = (tick as f32 - END as f32) * TICK_TIME;
        let (pos, target, speed) = sample(args.shot, t);
        state.tick_count = tick;
        state.ball.pos = pos;
        state.ball.vel = (sample(args.shot, t + TICK_TIME).0 - pos) / TICK_TIME;
        state.ball.hs_info.y_target_dir = target;
        state.ball.hs_info.cur_target_speed = speed;
        publisher.publish(&state, TICK_TIME);
        thread::sleep(interval);
    }
    eprintln!("Preview ready");
    while publisher.is_active() {
        thread::sleep(Duration::from_millis(100));
    }
    Ok(())
}

fn sample(shot: Shot, t: f32) -> (Vec3A, i8, f32) {
    let speed = if matches!(shot, Shot::TopSpeed) {
        heatseeker::MAX_SPEED
    } else {
        heatseeker::INITIAL_TARGET_SPEED + 5.0 * heatseeker::TARGET_SPEED_INCREMENT
    };
    let target = match shot {
        Shot::Neutral => {
            return (
                Vec3A::new(100.0, 420.0, 570.0),
                0,
                heatseeker::INITIAL_TARGET_SPEED,
            );
        }
        Shot::Blue | Shot::TopSpeed => 1,
        Shot::Orange => -1,
        Shot::Redirect => {
            let turn = Vec3A::new(100.0, 540.0, 395.0);
            let time = t + 0.18;
            let (offset, target) = if time < 0.0 {
                (
                    Vec3A::new(
                        600.0 * time,
                        0.94 * speed * time,
                        350.0 * time + 600.0 * time * time,
                    ),
                    1,
                )
            } else {
                (
                    Vec3A::new(
                        900.0 * time,
                        -0.90 * speed * time,
                        1800.0 * time - 2400.0 * time * time,
                    ),
                    -1,
                )
            };
            return (turn + offset, target, speed);
        }
    };
    let pos = Vec3A::new(
        100.0 + 560.0 * t + 1400.0 * t * t,
        f32::from(target) * (420.0 + 0.94 * speed * t),
        570.0 + 1000.0 * t + 3200.0 * t * t,
    );
    (pos, target, speed)
}
