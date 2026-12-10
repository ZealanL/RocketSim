use std::sync::{Arc, Weak};

use glam::Vec3A;
use rocketsim::GameMode;
use rocketsim_vis::proto::VisFrame;

use super::session;
use crate::{
    effects::{
        fx::CarFx,
        heatseeker_ball::{HeatseekerBall, HeatseekerTrail},
    },
    geometry::lines::{EffectLines, RibbonConfig, RibbonEmitter, Segment, ground_line},
    settings::ViewerSettings,
};

pub(super) struct EffectState {
    ball_ribbon: RibbonEmitter,
    heatseeker_trail: HeatseekerTrail,
    boost_ribbons: Vec<RibbonEmitter>,
    car_fx: CarFx,
    last_tick: Option<u64>,
    last_ball_pos: Option<Vec3A>,
    last_car_positions: Vec<Vec3A>,
    last_fx_segments: Vec<Segment>,
    frame: Weak<VisFrame>,
    layers: EffectLayers,
    segments: Arc<EffectLines>,
}

#[derive(Default, PartialEq, Eq)]
struct EffectLayers {
    trail: bool,
    ground: bool,
    boost: bool,
}

impl Default for EffectState {
    fn default() -> Self {
        Self {
            ball_ribbon: RibbonEmitter::new(RibbonConfig::ball_trail()),
            heatseeker_trail: HeatseekerTrail::default(),
            boost_ribbons: Vec::new(),
            car_fx: CarFx::default(),
            last_tick: None,
            last_ball_pos: None,
            last_car_positions: Vec::new(),
            last_fx_segments: Vec::new(),
            frame: Weak::new(),
            layers: EffectLayers::default(),
            segments: Arc::default(),
        }
    }
}

impl EffectState {
    pub(super) fn reset_session(&mut self) {
        *self = Self::default();
    }

    pub(super) fn update(
        &mut self,
        frame: &Arc<VisFrame>,
        settings: &ViewerSettings,
    ) -> (Arc<EffectLines>, bool) {
        let layers = EffectLayers {
            trail: settings.show_trail,
            ground: settings.show_ground_line,
            boost: settings.show_boost,
        };
        let new_frame = self.frame.as_ptr() != Arc::as_ptr(frame);
        let rewound = new_frame && self.advance(frame);
        if new_frame || self.layers != layers {
            self.frame = Arc::downgrade(frame);
            self.segments = Arc::new(self.build_segments(frame, &layers));
            self.layers = layers;
        }
        (self.segments.clone(), rewound)
    }

    fn advance(&mut self, frame: &VisFrame) -> bool {
        let state = &frame.state;
        let tick_now = state.tick_count;
        let advance = session::tick_advance(self.last_tick, tick_now);
        let ball_pos = state.ball.phys.pos;
        let ball_teleport = self
            .last_ball_pos
            .is_some_and(|previous| previous.distance(ball_pos) > 1200.0);
        if advance.reset || ball_teleport {
            self.ball_ribbon.reset();
            self.heatseeker_trail.clear();
            self.boost_ribbons.clear();
            self.car_fx = CarFx::default();
            self.last_fx_segments.clear();
        }
        if advance.reset {
            self.last_car_positions.clear();
        }
        if state.game_mode() == GameMode::Heatseeker {
            // Age the trail over skipped ticks but emit only observed positions.
            let elapsed =
                self.last_tick
                    .map_or(0, |previous| tick_now.saturating_sub(previous)) as f32
                    * frame.dt;
            self.heatseeker_trail
                .update(ball_pos, HeatseekerBall::from_state(state), elapsed);
        } else {
            for _ in 0..advance.steps {
                self.ball_ribbon
                    .update(true, ball_pos, Vec3A::ZERO, frame.dt);
            }
        }
        self.last_tick = Some(tick_now);
        self.last_ball_pos = Some(ball_pos);
        for _ in 0..advance.steps {
            self.last_fx_segments = self.car_fx.update(state, frame.dt);
        }
        for (index, (_, car)) in state.cars.iter().enumerate() {
            while self.boost_ribbons.len() <= index {
                self.boost_ribbons
                    .push(RibbonEmitter::new(RibbonConfig::boost()));
            }
            let car_pos = car.phys.pos;
            if self
                .last_car_positions
                .get(index)
                .is_some_and(|previous| previous.distance(car_pos) > 1200.0)
            {
                self.boost_ribbons[index] = RibbonEmitter::new(RibbonConfig::boost());
            }
            let forward = car.phys.get_forward_dir();
            let emit_pos = car_pos - forward * 60.0;
            let emit_vel = -forward * 300.0;
            for _ in 0..advance.steps {
                self.boost_ribbons[index].update(car.is_boosting, emit_pos, emit_vel, frame.dt);
            }
        }
        self.last_car_positions.clear();
        self.last_car_positions
            .extend(state.cars.iter().map(|(_, car)| car.phys.pos));
        advance.reset
    }

    fn build_segments(&self, frame: &VisFrame, layers: &EffectLayers) -> EffectLines {
        let state = &frame.state;
        let ball_pos = state.ball.phys.pos;
        let heatseeker = state.game_mode() == GameMode::Heatseeker;
        let mut segments = if !layers.trail {
            Vec::new()
        } else if heatseeker {
            self.heatseeker_trail.segments()
        } else {
            self.ball_ribbon.segments(ball_pos)
        };
        let glow_prefix = if heatseeker { segments.len() } else { 0 };
        if layers.ground {
            let floor_z = rocketsim::consts::arena::get_aabb(state.game_mode()).min.z;
            segments.push(ground_line(ball_pos, floor_z));
        }
        segments.extend_from_slice(&self.last_fx_segments);
        if layers.boost {
            for (ribbon, (_, car)) in self.boost_ribbons.iter().zip(&state.cars) {
                let emit_pos = car.phys.pos - car.phys.get_forward_dir() * 60.0;
                segments.extend(ribbon.segments(emit_pos));
            }
        }
        EffectLines {
            segments,
            glow_prefix,
        }
    }
}

#[cfg(test)]
mod tests {
    use rocketsim::{
        ArenaState,
        consts::{TICK_TIME, heatseeker},
    };

    use super::*;

    #[test]
    fn paused_effects_reuse_geometry_until_the_frame_or_layers_change() {
        let frame = |tick, x| {
            let mut state = ArenaState::new_empty(GameMode::Soccar);
            state.tick_count = tick;
            state.ball.phys.pos = Vec3A::new(x, 0.0, 300.0);
            Arc::new(VisFrame {
                state,
                dt: 1.0 / 120.0,
                debug_tick: tick,
                scene: None,
            })
        };
        let mut effects = EffectState::default();
        let mut settings = ViewerSettings::default();
        settings.show_trail = false;
        settings.show_ground_line = true;
        let first = frame(10, 0.0);
        let (original, _) = effects.update(&first, &settings);
        assert_eq!(original.segments.len(), 1);
        assert!(Arc::ptr_eq(&original, &effects.update(&first, &settings).0));

        settings.show_ground_line = false;
        assert!(effects.update(&first, &settings).0.segments.is_empty());
        settings.show_ground_line = true;
        let (moved, rewound) = effects.update(&frame(10, 100.0), &settings);
        assert!(!rewound);
        assert_ne!(original.segments[0].a.x, moved.segments[0].a.x);

        let earlier = frame(9, 0.0);
        assert!(effects.update(&earlier, &settings).1);
        assert!(!effects.update(&earlier, &settings).1);
    }

    #[test]
    fn heatseeker_trail_keeps_its_old_color_and_expires_on_the_simulation_clock() {
        let frame = |tick: u64, y, dir, capped| {
            let mut state = ArenaState::new_empty(GameMode::Heatseeker);
            state.tick_count = tick;
            state.ball.pos = Vec3A::new(tick.min(20) as f32, y, 300.0);
            state.ball.hs_info.y_target_dir = dir;
            state.ball.hs_info.cur_target_speed = if capped {
                heatseeker::MAX_SPEED
            } else {
                heatseeker::INITIAL_TARGET_SPEED
            };
            // The rally speed, not a momentary change in velocity, selects the palette.
            state.ball.vel.y = if capped { 0.0 } else { heatseeker::MAX_SPEED };
            Arc::new(VisFrame::new(state, TICK_TIME))
        };
        let mut effects = EffectState::default();
        let mut settings = ViewerSettings::default();
        settings.show_ground_line = false;
        let neutral = frame(0, 0.0, 0, false);
        assert!(effects.update(&neutral, &settings).0.segments.is_empty());

        effects.update(&frame(2, 40.0, 1, false), &settings);
        let blue_frame = frame(4, 90.0, 1, false);
        let (blue, _) = effects.update(&blue_frame, &settings);
        assert_eq!(blue.glow_prefix, blue.segments.len());
        let blue_head = blue.segments.last().unwrap().color_b;
        assert!(blue_head.b > blue_head.r);

        let (redirect, _) = effects.update(&frame(6, 55.0, -1, false), &settings);
        let outbound = &redirect.segments[redirect.segments.len() - 2];
        let inbound = redirect.segments.last().unwrap();
        assert_eq!(outbound.b, blue_frame.state.ball.pos);
        assert_eq!(outbound.b, inbound.a);
        assert!(outbound.color_b.b > outbound.color_b.r);
        assert!(inbound.color_a.r > inbound.color_a.b);
        assert!(inbound.color_b.r > inbound.color_b.b);

        let final_frame = frame(8, 10.0, -1, true);
        let (fast, _) = effects.update(&final_frame, &settings);
        let fast_head = fast.segments.last().unwrap();
        assert!(
            fast_head.color_b.r > fast_head.color_b.g && fast_head.color_b.b > fast_head.color_b.g
        );
        assert!(fast_head.width_b > inbound.width_b);
        assert!(Arc::ptr_eq(
            &fast,
            &effects.update(&final_frame, &settings).0
        ));
        settings.show_trail = false;
        assert!(
            effects
                .update(&final_frame, &settings)
                .0
                .segments
                .is_empty()
        );
        settings.show_trail = true;
        assert_eq!(
            effects.update(&final_frame, &settings).0.segments.len(),
            fast.segments.len()
        );

        for (tick, y, target, has_trail) in [
            (70, 9.0, -1, false), // A time gap expires all previous samples.
            (72, 5.0, -1, true),
            (74, 1500.0, -1, false), // A teleport starts a new trail.
            (76, 1480.0, -1, true),
            (78, 1480.0, 0, false), // Kickoff clears the trail.
        ] {
            let (geometry, _) = effects.update(&frame(tick, y, target, true), &settings);
            assert_eq!(!geometry.segments.is_empty(), has_trail, "tick {tick}");
        }
    }
}
