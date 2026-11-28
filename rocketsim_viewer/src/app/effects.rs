use std::sync::{Arc, Weak};

use glam::Vec3A;
use rocketsim_vis::proto::VisFrame;

use super::session;
use crate::{
    effects::fx::CarFx,
    geometry::lines::{RibbonConfig, RibbonEmitter, Segment, ground_line},
    settings::ViewerSettings,
};

pub(super) struct EffectState {
    ball_ribbon: RibbonEmitter,
    boost_ribbons: Vec<RibbonEmitter>,
    car_fx: CarFx,
    last_tick: Option<u64>,
    last_ball_pos: Option<Vec3A>,
    last_car_positions: Vec<Vec3A>,
    last_fx_segments: Vec<Segment>,
    frame: Weak<VisFrame>,
    layers: EffectLayers,
    segments: Arc<Vec<Segment>>,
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
    ) -> (Arc<Vec<Segment>>, bool) {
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
            self.ball_ribbon = RibbonEmitter::new(RibbonConfig::ball_trail());
            self.boost_ribbons.clear();
            self.car_fx = CarFx::default();
            self.last_fx_segments.clear();
        }
        if advance.reset {
            self.last_car_positions.clear();
        }
        self.last_tick = Some(tick_now);
        self.last_ball_pos = Some(ball_pos);
        for _ in 0..advance.steps {
            self.ball_ribbon
                .update(true, ball_pos, Vec3A::ZERO, frame.dt);
        }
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

    fn build_segments(&self, frame: &VisFrame, layers: &EffectLayers) -> Vec<Segment> {
        let state = &frame.state;
        let ball_pos = state.ball.phys.pos;
        let mut segments = if layers.trail {
            self.ball_ribbon.segments(ball_pos)
        } else {
            Vec::new()
        };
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
        segments
    }
}

#[cfg(test)]
mod tests {
    use rocketsim::{ArenaState, GameMode};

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
        assert_eq!(original.len(), 1);
        assert!(Arc::ptr_eq(&original, &effects.update(&first, &settings).0));

        settings.show_ground_line = false;
        assert!(effects.update(&first, &settings).0.is_empty());
        settings.show_ground_line = true;
        let (moved, rewound) = effects.update(&frame(10, 100.0), &settings);
        assert!(!rewound);
        assert_ne!(original[0].a.x, moved[0].a.x);

        let earlier = frame(9, 0.0);
        assert!(effects.update(&earlier, &settings).1);
        assert!(!effects.update(&earlier, &settings).1);
    }
}
