use rlbot::flat::{BallInfo, GamePacket, MatchPhase};
use rocketsim::{
    GameMode, HeatseekerInfo,
    consts::{TICK_TIME, arena, heatseeker},
};

use crate::{EnrichmentError, common::latest_ball_touch};

const BACK_WALL_Y: f32 = arena::get_aabb(GameMode::Heatseeker).max.to_array()[1]
    - heatseeker::WALL_BOUNCE_CHANGE_Y_THRESH;

pub(crate) struct HeatseekerUpdate {
    target_speed: f32,
    touch: Option<(f32, i8)>,
    seconds_elapsed: f32,
    active_ticks: u32,
    ball_y: f32,
    velocity_y: f32,
}

impl HeatseekerUpdate {
    pub(crate) fn new(
        packet: &GamePacket,
        ball: &BallInfo,
        active_ticks: u32,
    ) -> Result<Self, EnrichmentError> {
        if !ball.target_speed.is_finite() || ball.target_speed < 0.0 {
            return Err(EnrichmentError::HeatseekerTargetSpeed {
                speed: ball.target_speed,
            });
        }
        Ok(Self {
            target_speed: ball.target_speed,
            touch: latest_ball_touch(&packet.players),
            seconds_elapsed: packet.match_info.seconds_elapsed,
            active_ticks,
            ball_y: ball.physics.location.y,
            velocity_y: ball.physics.velocity.y,
        })
    }
}

#[derive(Default)]
pub(crate) struct HeatseekerHistory {
    last_touch: Option<f32>,
    last_speed: Option<f32>,
    target_dir: i8,
    speedup_age: f32,
}

impl HeatseekerHistory {
    pub(crate) fn apply(&mut self, update: HeatseekerUpdate, phase: MatchPhase) -> HeatseekerInfo {
        let new_touch = update
            .touch
            .filter(|(time, _)| self.last_touch.is_none_or(|last| *time > last));
        if let Some((time, _)) = new_touch {
            self.last_touch = Some(time);
        }

        if matches!(
            phase,
            MatchPhase::Inactive | MatchPhase::Countdown | MatchPhase::Kickoff
        ) {
            self.target_dir = 0;
            self.speedup_age = 0.0;
        } else {
            let first_target = self.target_dir == 0 && new_touch.is_some();
            if let Some((_, target)) = new_touch {
                self.target_dir = target;
            } else if phase == MatchPhase::Active {
                let target = f32::from(self.target_dir);
                // Near the targeted back wall, motion back into the field indicates a rebound.
                if update.ball_y * target >= BACK_WALL_Y && update.velocity_y * target < 0.0 {
                    self.target_dir = -self.target_dir;
                }
            }

            // RocketSim gates speed increases on time since the last speedup, not every touch.
            if first_target
                || self
                    .last_speed
                    .is_some_and(|speed| update.target_speed > speed)
            {
                self.speedup_age = new_touch
                    .map(|(time, _)| update.seconds_elapsed - time)
                    .filter(|age| age.is_finite() && *age >= 0.0)
                    .unwrap_or(0.0);
            } else if self.target_dir != 0 {
                self.speedup_age += update.active_ticks as f32 * TICK_TIME;
            }
        }
        self.last_speed = Some(update.target_speed);
        HeatseekerInfo {
            y_target_dir: self.target_dir,
            cur_target_speed: update.target_speed,
            time_since_hit: self.speedup_age,
        }
    }
}
