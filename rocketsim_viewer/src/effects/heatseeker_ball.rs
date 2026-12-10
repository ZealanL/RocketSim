use std::collections::VecDeque;

use glam::Vec3A;
use rocketsim::{ArenaState, GameMode, consts::heatseeker};

use crate::geometry::lines::{Color, Segment};

const TRAIL_LIFETIME: f32 = 0.45;
const MAX_SAMPLES: usize = 64;

#[derive(Clone, Copy)]
pub(crate) struct HeatseekerBall {
    pub(crate) color: Color,
    pub(crate) pace: f32,
    pub(crate) capped: bool,
}

impl HeatseekerBall {
    pub(crate) fn from_state(state: &ArenaState) -> Option<Self> {
        if state.game_mode() != GameMode::Heatseeker {
            return None;
        }
        let seek = state.ball.hs_info;
        let team_color = match seek.y_target_dir {
            1 => Color::new_rgb(0.04, 0.70, 1.0),
            -1 => Color::new_rgb(1.0, 0.51, 0.045),
            _ => return None,
        };
        let speed = if seek.cur_target_speed.is_finite() {
            seek.cur_target_speed
        } else {
            heatseeker::INITIAL_TARGET_SPEED
        };
        let capped = speed >= heatseeker::MAX_SPEED;
        let pace = ((speed - heatseeker::INITIAL_TARGET_SPEED)
            / (heatseeker::MAX_SPEED - heatseeker::INITIAL_TARGET_SPEED))
            .clamp(0.0, 1.0);
        Some(Self {
            color: if capped {
                Color::new_rgb(0.88, 0.30, 1.0)
            } else {
                team_color
            },
            pace,
            capped,
        })
    }
}

#[derive(Clone, Copy)]
struct Sample {
    pos: Vec3A,
    style: HeatseekerBall,
    age: f32,
}

#[derive(Default)]
pub(crate) struct HeatseekerTrail {
    samples: VecDeque<Sample>,
}

impl HeatseekerTrail {
    pub(crate) fn clear(&mut self) {
        self.samples.clear();
    }

    pub(crate) fn update(&mut self, pos: Vec3A, style: Option<HeatseekerBall>, elapsed: f32) {
        let Some(style) = style else {
            self.clear();
            return;
        };
        for sample in &mut self.samples {
            sample.age += elapsed;
        }
        while self
            .samples
            .front()
            .is_some_and(|sample| sample.age >= TRAIL_LIFETIME)
        {
            self.samples.pop_front();
        }
        let sample = Sample {
            pos,
            style,
            age: 0.0,
        };
        if let Some(last) = self.samples.back_mut()
            && (elapsed == 0.0 || last.pos == pos)
        {
            *last = sample;
        } else {
            if self.samples.len() == MAX_SAMPLES {
                self.samples.pop_front();
            }
            self.samples.push_back(sample);
        }
    }

    pub(crate) fn segments(&self) -> Vec<Segment> {
        let appearance = |sample: Sample| {
            let life = (1.0 - sample.age / TRAIL_LIFETIME).clamp(0.0, 1.0);
            let spread =
                1.0 + 0.23 * sample.style.pace + if sample.style.capped { 0.22 } else { 0.0 };
            (life * life.sqrt(), 210.0 * spread * life.sqrt())
        };
        self.samples
            .iter()
            .zip(self.samples.iter().skip(1))
            .enumerate()
            .map(|(index, (&a, &b))| {
                let (mut alpha_a, mut width_a) = appearance(a);
                let (alpha_b, width_b) = appearance(b);
                if index == 0 {
                    alpha_a = 0.0;
                    width_a = 0.0;
                }
                // A redirect starts a new color without tinting the old segment.
                let color = b.style.color;
                Segment {
                    a: a.pos,
                    b: b.pos,
                    color_a: color.with_alpha(alpha_a),
                    color_b: color.with_alpha(alpha_b),
                    width_a,
                    width_b,
                    ribbon: true,
                }
            })
            .collect()
    }
}
