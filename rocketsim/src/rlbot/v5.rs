//! Bot-facing observations for one RocketSim car.
//!
//! An observation reads the state that [`crate::Arena::get_car_state`] reports
//! after a step. It does not change the arena. It is not part of
//! [`crate::Arena`] and it does not run during [`crate::Arena::step_tick`].
//!
//! The demo timeout and the physics availability are separate facts:
//!
//! 1. The tick that accepts a demolition reports a timeout of `0`.
//! 2. The last demo tick reports the timeout sentinel [`NO_DEMO_TIMEOUT`]. The
//!    bot sees the car as present one tick before the new body simulates.
//! 3. The first tick that simulates the new body reports
//!    [`CarObservation::physics_available`] as `true`.
//!
//! The boost amount keeps history. The caller owns one [`CarObserver`] for each
//! arena car. Call [`CarObserver::update`] one time after each
//! [`crate::Arena::step_tick`], then call [`CarObserver::read`] when needed.
//!
//! # Limits
//!
//! This adapter uses the fields that [`crate::CarState`] exposes. It does not
//! model a pending spawn pose, a spawn slot override, or a boost hold from a
//! pad that reappears under a car. Before the body respawns, the boost
//! observation comes from the configured spawn boost, not a future state.

use crate::{CarState, MutatorConfig, consts};

/// Demo timeout value when the car is not on the demolition timer.
///
/// This value also shows on the last demo tick. Use
/// [`CarObservation::physics_available`] to tell that tick apart from a tick
/// with no demolition.
pub const NO_DEMO_TIMEOUT: f32 = -1.0;

/// Boost value that a newly spawned car reports.
const NEW_CAR_BOOST: f32 = consts::car::boost::SPAWN_AMOUNT;

/// Whole-number boost of a newly spawned car. The spawn boost is `33.333`.
const NEW_CAR_WHOLE_BOOST: i32 = 34;

/// Observation of one car.
#[derive(Clone, Copy, Debug, PartialEq)]
#[must_use]
pub struct CarObservation {
    /// True when the observed car state is not demolished.
    ///
    /// The value is false on the demolition tick and on every demo tick,
    /// including the last one. It becomes true on the respawn tick: the first
    /// tick that simulates the new body.
    pub physics_available: bool,
    /// Seconds until the car respawns, or [`NO_DEMO_TIMEOUT`].
    ///
    /// For the default 3-second delay, the value is `0` on the demolition
    /// tick. It then counts down on the tick grid and reports
    /// [`NO_DEMO_TIMEOUT`] on the last demo tick.
    pub demo_timeout: f32,
    /// Boost amount for the bot in `0..100`, from the caller-owned history.
    /// A new observer reports the spawn boost.
    pub boost: f32,
}

impl CarObservation {
    /// Observation of a newly spawned car with no demolition.
    pub const NEW_CAR: Self = Self {
        physics_available: true,
        demo_timeout: NO_DEMO_TIMEOUT,
        boost: NEW_CAR_BOOST,
    };
}

impl Default for CarObservation {
    fn default() -> Self {
        Self::NEW_CAR
    }
}

/// Report if the car has an active physics body in the observed state.
///
/// The result is `!state.is_demoed`. The demolition tick marks the body
/// inactive. The respawn tick sets `is_demoed` to false before it simulates the
/// new body, so this function reports `true` from that tick.
#[inline]
#[must_use]
pub fn physics_available(state: &CarState) -> bool {
    !state.is_demoed
}

/// Report the demo timeout for the bot.
///
/// If the car is active or has at most one tick left, returns
/// [`NO_DEMO_TIMEOUT`]. If no full tick has passed since demolition, returns
/// `0`. Otherwise, subtracts the elapsed time on the tick grid from the
/// configured delay, with a minimum value of `0`.
///
/// `demo_respawn_time` is [`crate::MutatorConfig::respawn_delay`], in seconds.
/// The function uses [`consts::TICK_TIME`] for the tick grid.
#[must_use]
pub fn demo_timeout(state: &CarState, demo_respawn_time: f32) -> f32 {
    let tick_dt = consts::TICK_TIME;

    if !waiting_to_respawn(state) {
        return NO_DEMO_TIMEOUT;
    }

    let ticks = ((demo_respawn_time + tick_dt - state.demo_respawn_timer) / tick_dt + 0.5) as i64;

    if ticks <= 0 {
        return 0.0;
    }

    let elapsed = (ticks as f64 / f64::from(consts::TICK_RATE)) as f32;
    (demo_respawn_time - elapsed).max(0.0)
}

fn waiting_to_respawn(state: &CarState) -> bool {
    state.is_demoed && state.demo_respawn_timer > consts::TICK_TIME
}

/// Per-car boost history for the bot.
///
/// The count needs one update for each simulated tick. The history does not
/// live in [`crate::Arena`] and cannot be rebuilt from one [`CarState`].
///
/// # Skipped and repeated ticks
///
/// * If a caller skips ticks, one update covers all skipped time as one step.
///   The per-tick boost drain is not replayed for the skipped ticks. The result
///   can differ from an update after every tick.
/// * A repeated update for the same state counts as an extra tick. If the car
///   boosts, the value loses `100/360` again.
///
/// # Demolition
///
/// A demolished car reports `0` boost while more than one tick remains.
/// On the last demo tick, the count uses the configured spawn boost. The
/// physics state still belongs to the demolished car.
///
/// This count uses a fixed `0..=100` scale. It does not model a custom
/// [`crate::MutatorConfig::car_max_boost_amount`].
#[derive(Clone, Copy, Debug, PartialEq)]
#[must_use]
pub struct BoostHistory {
    value: f32,
    whole: i32,
}

impl BoostHistory {
    /// History of a newly spawned car.
    pub const NEW_CAR: Self = Self {
        value: NEW_CAR_BOOST,
        whole: NEW_CAR_WHOLE_BOOST,
    };

    /// Make a history for a newly spawned car.
    pub const fn new_car() -> Self {
        Self::NEW_CAR
    }

    /// Count the boost after one simulated tick and return the new value.
    ///
    /// `state` comes from [`crate::Arena::get_car_state`] after the step.
    /// `spawn_boost` is [`MutatorConfig::car_spawn_boost_amount`] on the
    /// `0..=100` scale.
    pub fn update(&mut self, state: &CarState, spawn_boost: f32) -> f32 {
        let boost = if waiting_to_respawn(state) {
            0.0
        } else if state.is_demoed {
            spawn_boost
        } else {
            state.boost
        };
        let now = boost.clamp(0.0, consts::car::boost::MAX).ceil() as i32;

        if now < self.whole {
            self.value = now as f32;
        } else {
            if now > self.whole {
                self.value = if now >= 100 {
                    100.0
                } else {
                    self.value + (now - self.whole) as f32
                };
            }
            if state.is_boosting && !state.is_demoed {
                let counted = self.value - 100.0 / 360.0;
                let least = if now > 0 { (now - 1) as f32 } else { 0.0 };
                self.value = counted.max(least);
            } else if now >= 100 {
                self.value = 100.0;
            }
        }

        self.whole = now;
        self.value
    }

    /// Return the last value without an update.
    #[must_use]
    pub const fn read(&self) -> f32 {
        self.value
    }

    /// Discard the history. The next update starts as a newly spawned car.
    pub const fn reset(&mut self) {
        *self = Self::NEW_CAR;
    }
}

impl Default for BoostHistory {
    fn default() -> Self {
        Self::NEW_CAR
    }
}

/// Stateful observation of one car.
///
/// The caller owns one observer for each arena car and calls
/// [`Self::update`] one time after each [`crate::Arena::step_tick`]. The
/// observer starts as a newly spawned car. Do not share one observer between
/// two cars or two arenas.
///
/// # Roster changes
///
/// Arena car indices shift when [`crate::Arena::remove_car`] removes a car.
/// Keep the observer slots in the same order as the arena roster. Remove the
/// observer that has the same index as the removed car. The other observers
/// then stay bound to the same cars.
///
/// # Restore
///
/// [`crate::Arena::clone`] does not include this observer. Save a copy of the
/// observer with the cloned arena and continue both. Start a new history
/// when you place or seed a car without matching observation history.
#[derive(Clone, Copy, Debug, PartialEq)]
#[must_use]
pub struct CarObserver {
    boost: BoostHistory,
    observation: CarObservation,
}

impl CarObserver {
    /// Make an observer for a newly spawned car.
    pub const fn new() -> Self {
        Self {
            boost: BoostHistory::NEW_CAR,
            observation: CarObservation::NEW_CAR,
        }
    }

    /// Update the history and the observation with the state after one tick.
    ///
    /// Pass the arena's current mutator configuration. Call this function
    /// once for each simulated tick. Use [`Self::read`] to read the result.
    pub fn update(&mut self, state: &CarState, mutators: &MutatorConfig) {
        self.observation = CarObservation {
            physics_available: physics_available(state),
            demo_timeout: demo_timeout(state, mutators.respawn_delay),
            boost: self.boost.update(state, mutators.car_spawn_boost_amount),
        };
    }

    /// Return the last observation without a new tick.
    ///
    /// A new observer reports [`CarObservation::NEW_CAR`].
    pub const fn read(&self) -> CarObservation {
        self.observation
    }

    /// Start a new history for a newly spawned car.
    pub const fn reset(&mut self) {
        *self = Self::new();
    }

    /// Return the boost history.
    pub const fn boost_history(&self) -> BoostHistory {
        self.boost
    }
}

impl Default for CarObserver {
    fn default() -> Self {
        Self::new()
    }
}
