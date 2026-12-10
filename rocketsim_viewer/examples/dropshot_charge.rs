//! Send a fixed Dropshot ball state to a running viewer.

#[path = "support/photo.rs"]
mod photo;

use std::{error::Error, thread, time::Duration};

use clap::{Parser, ValueEnum};
use glam::Vec3A;
use rocketsim::{Arena, GameMode, consts::TICK_TIME};
use rocketsim_vis::{
    NetVis,
    debug::{Color, TextAlign},
    proto::SceneMetadata,
};

#[derive(Clone, Copy, ValueEnum)]
enum Touch {
    Neutral,
    Blue,
    Orange,
}

#[derive(Parser)]
struct Args {
    #[arg(value_enum)]
    touch: Touch,
    #[arg(value_parser = clap::value_parser!(u8).range(1..=3))]
    charge: u8,
    #[arg(long, default_value = "127.0.0.1:39201")]
    viewer: String,
    /// Do not send the example's charge label.
    #[arg(long)]
    no_label: bool,
}

fn main() -> Result<(), Box<dyn Error>> {
    let args = Args::parse();
    photo::init_meshes();
    let arena = Arena::new(GameMode::Dropshot);
    let mut state = arena.get_arena_state();
    state.ball.pos = Vec3A::new(0.0, 0.0, 165.0);
    let (target_dir, touch, color) = match args.touch {
        Touch::Blue => (1, "Last touch: Blue", Color::rgb(0.42, 0.73, 1.0)),
        Touch::Orange => (-1, "Last touch: Orange", Color::rgb(1.0, 0.64, 0.32)),
        Touch::Neutral => (0, "Neutral", Color::WHITE),
    };
    let charge = if target_dir == 0 { 1 } else { args.charge };
    state.ball.ds_info.y_target_dir = target_dir;
    state.ball.ds_info.charge_level = charge;

    let vis = NetVis::connect_attached(&args.viewer)?;
    vis.set_scene_metadata(SceneMetadata::try_from_arena(&arena)?);
    if !args.no_label {
        vis.debug_renderer()
            .group("dropshot/preview")
            .draw(|draw| {
                draw.text_2d([0.5, 0.06], format!("Charge {charge}/3 · {touch}"))
                    .align(TextAlign::Center)
                    .color(color)
                    .background(Some(Color::BLACK.with_alpha(0.82)));
            })?;
    }
    let publisher = vis.publisher();
    while publisher.is_active() {
        publisher.publish(&state, TICK_TIME);
        thread::sleep(Duration::from_millis(33));
    }
    Ok(())
}
