//! Shared RLPR v12 seed reconstruction and the exact v3 replay adapter.
//!
//! [`ReplayHistory`] reconstructs one seed from a recording. The seed holds
//! plain RocketSim state, so the v3 backend and other backends can import the
//! same bits. It holds no arena and does not step the simulation.
//!
//! The reconstruction reuses the existing v3 restore paths:
//!
//! - the v11 row car mapping, including previous controls, contact flags, and
//!   the world-contact normal;
//! - the v12 car state mapping, including supersonic state;
//! - the prefix-derived auto-flip and airborne clocks;
//! - the prefix-derived completed-flip latch, which separates a finished
//!   flip from a finished double jump;
//! - the derived pad cooldowns, keyed by pad position;
//! - the inferred extra-hit and bump-cooldown gates at or before the seed row;
//! - the extra-hit order from the verified kickoff body array.
//!
//! Seed restoration uses only recording rows at or before the seed. The
//! caller can confirm an ambiguous extra hit by replaying the step into the
//! seed. It can also confirm an earlier bump to carry across one missing
//! live frame. Each confirmation must match the capture bit for bit.
//!
//! # Logical timeline
//!
//! [`ReplayHistory::new`] and [`ReplayHistory::seed`] use the same replay
//! timeline. The `seed` and `run_start` indices refer to that timeline.
//!
//! # Initialization
//!
//! [`ReplayHistory::new`] reads the default Soccar pad layout from an
//! [`Arena`]. Call [`init_at`] or `rocketsim::init` once before the first call.
//!
//! # Extra-hit marker
//!
//! A seed car with `last_extra_hit_tick = Some(_)` asks the importer to block
//! only the next extra hit. The value is not a recorded tick.
//!
//! # Bump victim
//!
//! `CarState::bump_cooldown_victim` in a seed is a recording slot index. The
//! v3 importer maps it to the arena car index.

#![allow(dead_code)]

use std::{array::from_fn, ops::Range, path::Path};

use glam::Vec3A;
use rocketsim::{
    Arena, ArenaConfig, ArenaEvent, BallState, CarBodyConfig, CarState, GameMode, MutatorConfig,
    PhysState, Team,
    consts::{TICK_RATE, TICK_TIME, car::bump::COOLDOWN_TIME},
    physics::BroadphaseBounds,
};
use rocketsim_test::{
    replay::collision::{self, ReplayBodyRef},
    rlpr::{NATIVE_FRAME_UNKNOWN, tick_record::TickRecord},
};

use super::{
    V3Backend, apply_v12_car_state,
    replay_car_history::{CarHistoryTable, apply_car_replay_history},
    replay_car_state::apply_car_replay_state,
    replay_collision_state::{
        CapturedPairBody, extract_for_row_with_availability, native_car_body_order,
        native_proxy_bounds, native_proxy_order,
    },
    replay_pad_state::{PadAvailability, PadCredit, PadReplay},
    v12_activation_state,
};
use crate::common::{
    BUMP_COOLDOWN_TICKS, BumpEvent, ExtraFiring, ReplayBackend, any_teleport, compute_bump_events,
    compute_extra_firings, jump_hold_broken_at, touch_recent,
};

/// Seed for one replay window.
///
/// Cars are in recording-slot order. An unavailable slot holds
/// [`CarState::DEFAULT`] and must not be imported. Pads hold the known
/// cooldowns keyed by pad position, in RocketSim pad order. `row` is the
/// logical seed tick.
pub struct ReplaySeed<'a> {
    /// Car state per recording slot, before import and unit quantization.
    pub cars: Vec<CarState>,
    /// Recorded shared ball state.
    pub ball: BallState,
    /// Derived pad cooldowns as `(position, seconds remaining)`.
    ///
    /// An active pad has a zero cooldown. A positive value is an upper bound.
    /// A pad with unknown availability is absent.
    pub pads: Vec<(Vec3A, f32)>,
    /// Car slots in the last kickoff's verified body order, if it fits the seed.
    pub kickoff_car_order: Option<&'a [usize]>,
    /// Logical seed row.
    pub row: &'a TickRecord,
}

/// Prefix-derived replay data for one deduplicated recording.
///
/// Build once per recording, then call [`ReplayHistory::seed`] for each window.
/// This type does not step the simulation. A caller can confirm extra hits
/// and bumps by replaying steps at or before the seed.
pub struct ReplayHistory {
    car_history: Vec<CarHistoryTable>,
    pad_history: PadReplay,
    pad_positions: Vec<Vec3A>,
    firings: Vec<Vec<ExtraFiring>>,
    bumps: Vec<BumpEvent>,
    contact_bumps: Vec<BumpEvent>,
    confirmed_bumps: Vec<BumpEvent>,
    kickoff_car_orders: Vec<(usize, Option<Vec<usize>>)>,
    notes: Vec<String>,
}

impl ReplayHistory {
    /// Build prefix history for one deduplicated recording.
    ///
    /// `kickoff_rows` lists the logical indices of complete kickoff rows in
    /// ascending order.
    ///
    /// # Panics
    ///
    /// Panics when a kickoff index is outside `ticks` or RocketSim collision
    /// meshes are not initialized. Call [`init_at`] first.
    #[must_use]
    pub fn new(ticks: &[TickRecord], kickoff_rows: impl IntoIterator<Item = usize>) -> Self {
        let num_cars = ticks.first().map_or(0, |tick| tick.car_records.len());
        let car_history = if ticks.iter().any(|tick| tick.replay_state.is_some()) {
            (0..num_cars)
                .map(|slot| CarHistoryTable::from_ticks(ticks, slot))
                .collect()
        } else {
            Vec::new()
        };
        let pad_configs = Arena::new(GameMode::Soccar).get_all_boost_pad_configs();
        let pad_positions = pad_configs.iter().map(|config| config.pos).collect();
        let pad_history = PadReplay::build(ticks, &pad_configs);
        let firings = compute_extra_firings(ticks, true);
        let bumps = compute_bump_events(ticks);
        let kickoff_car_orders = kickoff_rows
            .into_iter()
            .map(|index| {
                let row = &ticks[index];
                let all_slots = vec![true; row.car_records.len()];
                let slots = native_car_body_order(row, &all_slots).map(|order| order.car_slots);
                (index, slots)
            })
            .collect();

        let mut notes = Vec::new();
        if car_history.is_empty() && num_cars > 0 {
            notes.push("no v12 replay state: car clocks are partial".to_string());
        }
        for (slot, history) in car_history.iter().enumerate() {
            if let Some(reason) = history.invalid_reason() {
                notes.push(format!("car slot {slot} history: {reason}"));
            }
        }
        if pad_history.has_mapping() {
            notes.push(format!(
                "pad history (derived, not native): {}",
                pad_history.coverage()
            ));
        } else {
            notes.push("pad history: no recorded pad mapped".to_string());
        }

        Self {
            car_history,
            pad_history,
            pad_positions,
            firings,
            bumps,
            contact_bumps: Vec::new(),
            confirmed_bumps: Vec::new(),
            kickoff_car_orders,
            notes,
        }
    }

    /// Restore notes about partial or refused reconstruction.
    ///
    /// The notes describe this recording. They never print. Callers can show
    /// them or ignore them.
    #[must_use]
    pub fn notes(&self) -> Vec<String> {
        self.notes.clone()
    }

    /// Apply confirmed firings only while replaying the next step of a chain.
    pub fn with_extra_hits<T>(
        &mut self,
        seed: usize,
        row: &TickRecord,
        hits: u8,
        replay: impl FnOnce(&Self) -> T,
    ) -> T {
        if hits == 0 {
            return replay(self);
        }
        let original = self.firings[seed].clone();
        self.confirm_extra_hits(seed, row, hits);
        let result = replay(self);
        self.firings[seed] = original;
        result
    }

    /// Whether the seed has a recent ball touch that lacks extra-hit evidence.
    pub fn needs_extra_hit_confirmation(&self, seed: usize, row: &TickRecord) -> bool {
        row.car_records
            .iter()
            .zip(&self.firings[seed])
            .any(|(car, firing)| {
                *firing == ExtraFiring::Unknown
                    && car.is_available()
                    && touch_recent(car.last_ball_touch_frame, car.phys.physics_frame)
            })
    }

    /// Apply extra hits confirmed by matching the ball and the hitting cars.
    ///
    /// Each bit names one recording slot. Only add hits with a recorded
    /// recent touch. Do not replace a gate that is already known.
    pub fn confirm_extra_hits(&mut self, seed: usize, row: &TickRecord, hits: u8) -> usize {
        let mut count = 0;
        for (slot, (car, firing)) in row
            .car_records
            .iter()
            .zip(&mut self.firings[seed])
            .enumerate()
        {
            if hits & (1 << slot) != 0
                && *firing == ExtraFiring::Unknown
                && car.is_available()
                && touch_recent(car.last_ball_touch_frame, car.phys.physics_frame)
            {
                *firing = ExtraFiring::Fire;
                count += 1;
            }
        }
        count
    }

    /// Inferred bumps to check before a run that starts after one missing frame.
    pub fn bump_candidates_before_gap(
        &self,
        ticks: &[TickRecord],
        run_start: usize,
    ) -> &[BumpEvent] {
        events_in_range(
            &self.bumps,
            bump_prefix_before_gap(ticks, run_start, run_start),
        )
    }

    /// Keep bumps confirmed by exact steps for use across a frame gap.
    pub fn set_confirmed_bumps(&mut self, mut bumps: Vec<BumpEvent>) {
        bumps.sort_by_key(|event| event.tick);
        self.confirmed_bumps = bumps;
    }

    /// Keep new cooldowns from exact contact steps, in row order.
    pub fn set_contact_bumps(&mut self, bumps: Vec<BumpEvent>) {
        self.contact_bumps = bumps;
    }

    /// Build the seed at one logical row.
    ///
    /// `run_start` is the first row in the continuous run that contains `seed`.
    ///
    /// # Panics
    ///
    /// Panics when `seed` is outside `ticks`.
    #[must_use]
    pub fn seed<'a>(
        &'a self,
        ticks: &'a [TickRecord],
        seed: usize,
        run_start: usize,
    ) -> ReplaySeed<'a> {
        let row = &ticks[seed];
        let earlier_bumps = if self.confirmed_bumps.is_empty() {
            &[][..]
        } else {
            events_in_range(
                &self.confirmed_bumps,
                bump_prefix_before_gap(ticks, seed, run_start),
            )
        };
        let mut cars = Vec::with_capacity(row.car_records.len());
        for slot in 0..row.car_records.len() {
            let mut car = self.seed_car(ticks, row, slot, seed, run_start);
            if car.bump_cooldown_victim.is_none()
                && row.car_available(slot)
                && let Some(event) = earlier_bumps.iter().rfind(|event| event.attacker == slot)
            {
                let elapsed =
                    row.ball_record.physics_frame - ticks[event.tick].ball_record.physics_frame;
                // A confirmed bump already spent half a tick of its nominal
                // cooldown when RocketSim wrote its post-step state.
                car.bump_cooldown_timer = rocketsim::consts::car::bump::COOLDOWN_TIME
                    - (elapsed as f32 + 0.5) * TICK_TIME;
                car.bump_cooldown_victim = Some(event.victim);
            }
            cars.push(car);
        }
        let kickoffs = &self.kickoff_car_orders;
        let prior_kickoffs = kickoffs.partition_point(|(index, _)| *index <= seed);
        let kickoff_car_order = kickoffs[..prior_kickoffs]
            .last()
            .and_then(|(_, slots)| slots.as_deref())
            .filter(|slots| slots.len() == row.car_records.len() && row.all_cars_available());
        ReplaySeed {
            cars,
            ball: build_ball(row),
            pads: self.seed_pads(ticks, seed),
            kickoff_car_order,
            row,
        }
    }

    /// Build one car state, or a default value for an unavailable slot.
    fn seed_car(
        &self,
        ticks: &[TickRecord],
        row: &TickRecord,
        slot: usize,
        seed: usize,
        run_start: usize,
    ) -> CarState {
        let car = &row.car_records[slot];
        if !car.is_available() {
            return CarState::DEFAULT;
        }

        let mut state = CarState::DEFAULT;
        state.set_contact_flags(car.is_on_ground, car.wheels.map(|wheel| wheel.has_contact));
        state.set_world_contact_normal(car.phys.has_world_contact.then(|| {
            Vec3A::new(
                car.phys.world_contact_normal.x,
                car.phys.world_contact_normal.y,
                car.phys.world_contact_normal.z,
            )
        }));
        state.set_prev_controls(car.prev_controls.into());
        state.phys = car.phys.into();
        state.is_jumping = car.is_jumping;
        state.is_flipping = car.is_flipping;
        state.jump_ticks = (car.jump_time * TICK_RATE).round() as u32;
        state.flip_time = car.flip_time;
        state.has_jumped = car.has_jumped;
        state.controls = car.prev_controls.into();
        state.flip_rel_torque = car.flip_rel_torque.into();
        state.boost = car.boost_amount * 100.0;
        state.handbrake_val = car.handbrake_val;
        state.is_boosting = car.is_boosting;
        state.boosting_time = if car.is_boosting {
            car.boosting_time
        } else {
            0.0
        };
        state.is_demoed = false;
        state.demo_respawn_timer = 0.0;

        if car.has_flip {
            state.has_double_jumped = false;
            state.has_flipped = false;
        } else if car.is_flipping {
            state.has_double_jumped = false;
            state.has_flipped = true;
        } else if car.double_jumped_or_flipped {
            // A finished flip and a finished double jump look the same in the
            // row: `has_flip = false`, `is_flipping = false`, and
            // `double_jumped_or_flipped = true`. The contiguous airborne
            // prefix separates them. A gap leaves the prefix unknown, so keep
            // the conservative double-jump default.
            state.has_flipped = self
                .car_history
                .get(slot)
                .is_some_and(|history| history.flip_seen_at(car.phys.physics_frame) == Some(true));
            state.has_double_jumped = !state.has_flipped;
        }

        if let Some(ext) = row
            .replay_state
            .as_ref()
            .and_then(|replay| replay.cars.get(slot))
        {
            apply_v12_car_state(&mut state, ext);
            if let Some(history) = self.car_history.get(slot) {
                apply_car_replay_history(&mut state, ext, history, car.phys.physics_frame);
            } else {
                apply_car_replay_state(&mut state, ext);
            }
        }

        state.jump_hold_broken = jump_hold_broken_at(ticks, run_start, seed, slot);
        apply_extra_firing(&self.firings, &mut state, seed, slot);
        apply_bump_cooldown(
            &self.bumps,
            &self.contact_bumps,
            &mut state,
            seed,
            run_start,
            slot,
        );
        state
    }

    /// Read boost credits for the steps after the first row of a window.
    pub fn recorded_pad_credits(&self, rows: &[TickRecord]) -> Option<Vec<Vec<PadCredit>>> {
        self.pad_history.recorded_credits(rows)
    }

    /// Derive pad cooldowns at the seed, keyed by pad position.
    fn seed_pads(&self, ticks: &[TickRecord], seed: usize) -> Vec<(Vec3A, f32)> {
        let states = self.pad_history.state_at(ticks, seed);
        let mut pads = Vec::new();
        for (index, availability) in states.into_iter().enumerate() {
            let Some(&pos) = self.pad_positions.get(index) else {
                continue;
            };
            match availability {
                PadAvailability::Active => pads.push((pos, 0.0)),
                PadAvailability::Cooldown { remaining_s } => pads.push((pos, remaining_s)),
                PadAvailability::Unknown(_) => {}
            }
        }
        pads
    }
}

/// Initialize RocketSim collision meshes from a directory.
///
/// The process loads meshes once. Later calls are no-ops. This wrapper keeps
/// the error as a string for the example CLI.
///
/// # Errors
///
/// Returns the loader error when the directory does not hold the meshes.
pub fn init_at(mesh_dir: &Path) -> Result<(), String> {
    rocketsim::init(mesh_dir, true).map_err(|error| error.to_string())
}

/// Recorded ball state, before import and unit quantization.
fn build_ball(row: &TickRecord) -> BallState {
    let mut ball = BallState::DEFAULT;
    ball.phys = row.ball_record.into();
    ball.wake();
    if let Some(ext) = row
        .replay_state
        .as_ref()
        .and_then(|replay| replay.ball.as_ref())
    {
        if let Some(value) = ext.activation_state {
            ball.activation_state = v12_activation_state(value)
                .expect("v12 activation state was validated before seeding");
        }
        if let Some(value) = ext.deactivation_time_s {
            ball.deactivation_time = value;
        }
    }
    ball
}

/// Set the extra-hit marker for one car at the seed row.
///
/// `Fire` writes a marker value. The importer turns the marker into a
/// one-step block. `NoFire` and `Unknown` leave the gate clear.
fn apply_extra_firing(
    firings: &[Vec<ExtraFiring>],
    state: &mut CarState,
    seed: usize,
    slot: usize,
) {
    state.last_extra_hit_tick = match firings.get(seed).and_then(|row| row.get(slot)) {
        Some(ExtraFiring::Fire) => Some(0),
        _ => None,
    };
}

// A newly registered Soccar cooldown after the first post-tick decrement.
const NEW_BUMP_COOLDOWN: f32 = (COOLDOWN_TIME + TICK_TIME * 0.5) - TICK_TIME;

/// Take the newest bump in the current run. A replay-confirmed registration
/// takes priority over an inferred kick on the same row.
fn apply_bump_cooldown(
    bumps: &[BumpEvent],
    contact_bumps: &[BumpEvent],
    state: &mut CarState,
    seed: usize,
    run_start: usize,
    slot: usize,
) {
    let start = run_start.max(seed.saturating_sub(BUMP_COOLDOWN_TICKS - 1));
    let latest = |events: &[BumpEvent]| {
        events_in_range(events, start..seed + 1)
            .iter()
            .rfind(|event| event.attacker == slot)
            .copied()
    };
    let inferred = latest(bumps);
    let confirmed = latest(contact_bumps);
    let (event, duration) = if let Some(event) = confirmed
        && inferred.is_none_or(|inferred| event.tick >= inferred.tick)
    {
        (event, NEW_BUMP_COOLDOWN)
    } else if let Some(event) = inferred {
        (event, COOLDOWN_TIME)
    } else {
        return;
    };
    let remaining = duration - (seed - event.tick) as f32 * TICK_TIME;
    if remaining > 0.0 {
        state.bump_cooldown_timer = remaining;
        state.bump_cooldown_victim = Some(event.victim);
    }
}

fn events_in_range(events: &[BumpEvent], rows: Range<usize>) -> &[BumpEvent] {
    if rows.is_empty() {
        return &[];
    }
    let start = events.partition_point(|event| event.tick < rows.start);
    let end = events.partition_point(|event| event.tick < rows.end);
    &events[start..end]
}

/// Find recent history before one skipped native frame, without inferring
/// an event on the skipped transition. Stop at any other break.
fn bump_prefix_before_gap(ticks: &[TickRecord], seed: usize, run_start: usize) -> Range<usize> {
    if run_start == 0 || seed - run_start >= BUMP_COOLDOWN_TICKS {
        return run_start..run_start;
    }
    let seed_frame = ticks[seed].ball_record.physics_frame;
    let mut start = seed;
    while let Some(prev) = start.checked_sub(1) {
        let from = &ticks[prev];
        let to = &ticks[start];
        let from_frame = from.ball_record.physics_frame;
        let to_frame = to.ball_record.physics_frame;
        if !seed_frame
            .checked_sub(from_frame)
            .is_some_and(|age| age < BUMP_COOLDOWN_TICKS as u32)
        {
            break;
        }
        let advance = if start == run_start { 2 } else { 1 };
        if to_frame.checked_sub(from_frame) != Some(advance)
            || !live_bump_history_link(from, to, advance)
        {
            break;
        }
        start = prev;
    }
    start.min(run_start)..run_start
}

fn live_bump_history_link(from: &TickRecord, to: &TickRecord, advance: u32) -> bool {
    let live = |row: &TickRecord| {
        row.has_physics()
            && row.ball_available()
            && row.all_cars_available()
            && row.ball_record.physics_frame != NATIVE_FRAME_UNKNOWN
            && row
                .replay_state
                .as_ref()
                .and_then(|replay| replay.global.as_ref())
                .is_some_and(|global| {
                    global.round_active == Some(true) && global.ball_has_been_hit == Some(true)
                })
    };
    from.car_records.len() == to.car_records.len()
        && live(from)
        && live(to)
        && from.car_records.iter().zip(&to.car_records).all(|(a, b)| {
            a.last_demolish_frame == b.last_demolish_frame
                && b.phys.physics_frame != NATIVE_FRAME_UNKNOWN
                && b.phys.physics_frame.checked_sub(a.phys.physics_frame) == Some(advance)
        })
        && !any_teleport(from, to)
}

/// Take the prior world-wheel set from the seed, not from a new raycast.
fn recorded_world_wheel_normals(row: &TickRecord, slot: usize) -> Option<[Option<Vec3A>; 4]> {
    let wheels = &row.car_records[slot].wheels;
    if wheels.iter().all(|wheel| !wheel.has_contact) {
        return Some([None; 4]);
    }

    let contacts = row.replay_state.as_ref()?.cars.get(slot)?.wheel_contacts?;
    if contacts.iter().zip(wheels).any(|(contact, wheel)| {
        contact.has_contact != wheel.has_contact
            || (wheel.has_contact && !Vec3A::from(wheel.contact_normal).is_finite())
    }) {
        return None;
    }

    Some(from_fn(|i| {
        let contact = contacts[i];
        (contact.has_contact && contact.has_contact_world_geometry)
            .then(|| wheels[i].contact_normal.into())
    }))
}

/// Fixed RNG seed for a replay window.
const REPLAY_RNG_SEED: u64 = 0;

impl V3Backend {
    /// Run one replay window from a shared seed.
    ///
    /// Build a fresh Soccar arena with a fixed RNG. Import the seed cars and
    /// ball, then the body internals, pads, and retained collision snapshot
    /// from `seed.row`. Do not step before the first visit.
    ///
    /// `visit` sees the seed state, then the state after each target step.
    /// Each slice holds the available cars in recording-slot order, then the
    /// ball. `targets` holds the recorded controls in order. If `credits` is
    /// present, it replaces simulated pad pickups for the entire window.
    ///
    /// # Errors
    ///
    /// Returns an error when the seed shape does not match its row or when the
    /// visitor returns an error.
    pub fn replay_window(
        &mut self,
        seed: &ReplaySeed<'_>,
        targets: &[&TickRecord],
        credits: Option<&[Vec<PadCredit>]>,
        mut visit: impl FnMut(&[PhysState]) -> Result<(), String>,
    ) -> Result<(), String> {
        let mask = Self::tick_mask(seed.row);
        if mask.len() != seed.cars.len() {
            return Err(format!(
                "seed holds {} cars but its row has {} slots",
                seed.cars.len(),
                mask.len()
            ));
        }

        if credits.is_some_and(|credits| credits.len() != targets.len()) {
            return Err("pad credit step count does not match the window".to_string());
        }
        self.restore_counts = super::RestoreCounts::default();
        let body_order = native_car_body_order(seed.row, &mask);
        // The arena puts the ball before the cars. Rebuild the captured layout
        // only when it has that shape. Keep inputs in recording-slot order.
        let insertion_order = body_order
            .as_ref()
            .filter(|order| order.ball_first)
            .map(|order| order.car_slots.as_slice());
        self.install_replay_arena(&mask, credits.is_none(), insertion_order);

        // A demolition can move a body without changing its extra-hit order.
        // Prefer the kickoff order here, not when installing the car bodies.
        let hit_order = seed.kickoff_car_order.or_else(|| {
            body_order
                .as_ref()
                .filter(|order| !order.ball_first)
                .map(|order| order.car_slots.as_slice())
        });
        if let Some(slots) = hit_order {
            let cars: Vec<_> = slots
                .iter()
                .map(|&slot| self.car_id(slot, "ball extra hit order"))
                .collect();
            if !self.arena.restore_ball_extra_hit_order(&cars) {
                return Err(format!(
                    "seed row {}: extra-hit order does not match the replay arena",
                    seed.row.level_tick
                ));
            }
        }

        // Restore the relative pair order from the seed handles without
        // changing the proxy IDs or motion.
        if let Some(order) = native_proxy_order(seed.row, &mask) {
            let cars: Vec<usize> = order
                .car_slots
                .into_iter()
                .map(|slot| self.car_id(slot, "proxy order"))
                .collect();
            if !self
                .arena
                .restore_dynamic_proxy_order(&cars, order.ball_position)
            {
                return Err(format!(
                    "seed row {}: verified handles do not match the replay arena",
                    seed.row.level_tick
                ));
            }
        }

        for (slot, &available) in mask.iter().enumerate() {
            if !available {
                continue;
            }
            let car_id = self.car_id(slot, "replay_window");
            self.arena.seed_car_state(car_id, seed.cars[slot]);
        }
        for (slot, &available) in mask.iter().enumerate() {
            if !available {
                continue;
            }
            let car_id = self.car_id(slot, "replay_window");
            let state = seed.cars[slot];
            if state.last_extra_hit_tick.is_some() {
                self.arena.seed_car_previous_extra_hit(car_id);
            }
            if let Some(victim) = state.bump_cooldown_victim {
                let victim_id = self.car_id_opt(victim);
                self.arena.edit_car_state(car_id, |live| {
                    live.bump_cooldown_victim = victim_id;
                    if victim_id.is_none() {
                        live.bump_cooldown_timer = 0.0;
                    }
                });
            }
        }

        self.arena.set_ball_state(seed.ball);
        ReplayBackend::restore_body_state(self, seed.row);
        if credits.is_none() {
            self.apply_seed_pads(seed);
        }
        self.apply_collision_snapshot(seed.row, insertion_order.is_some());

        for (slot, &car_id) in self.car_ids.iter().enumerate() {
            let Some(car_id) = car_id else {
                continue;
            };
            if let Some(normals) = recorded_world_wheel_normals(seed.row, slot) {
                self.arena.seed_car_world_wheel_normals(car_id, normals);
            } else {
                self.arena.refresh_car_sticky_gate(car_id);
            }
        }

        let mut states = Vec::with_capacity(seed.cars.len() + 1);
        self.collect_phys_states(&mut states);
        visit(&states)?;
        for (step, target) in targets.iter().enumerate() {
            for (slot, car_id) in self.car_ids.iter().enumerate() {
                let Some(car_id) = car_id else {
                    continue;
                };
                let Some(car) = target.car_records.get(slot) else {
                    continue;
                };
                if car.is_available() {
                    self.arena
                        .set_car_controls(*car_id, car.prev_controls.into());
                }
            }
            let step_credits = credits.map_or(&[][..], |credits| credits[step].as_slice());
            self.apply_pad_credits(step_credits, true);
            self.arena.step_tick();
            self.apply_pad_credits(step_credits, false);
            self.collect_phys_states(&mut states);
            visit(&states)?;
        }
        Ok(())
    }

    fn apply_pad_credits(&mut self, credits: &[PadCredit], before_step: bool) {
        for credit in credits
            .iter()
            .filter(|credit| credit.before_step == before_step)
        {
            let car = self.car_id(usize::from(credit.slot), "recorded pad pickup");
            let amount = self.arena.get_car_state(car).boost / 100.0;
            self.arena
                .set_car_boost(car, (amount + credit.amount).min(1.0) * 100.0);
        }
    }

    /// Replace the current arena with a fresh Soccar arena for a seed mask.
    fn install_replay_arena(
        &mut self,
        mask: &[bool],
        simulate_pads: bool,
        insertion_order: Option<&[usize]>,
    ) {
        let configs: Vec<CarBodyConfig> =
            (0..mask.len()).map(|slot| self.car_config(slot)).collect();
        let teams: Vec<Team> = (0..mask.len())
            .map(|slot| self.team_for_slot(slot))
            .collect();
        let mut mutators = MutatorConfig::new(GameMode::Soccar);
        mutators.boost_pads_enabled = simulate_pads;
        self.arena = Arena::new_with_config(
            ArenaConfig::new(GameMode::Soccar)
                .with_mutators(mutators)
                .with_mem_weight_mode(self.mem_weight_mode)
                .with_rng_seed(REPLAY_RNG_SEED),
        );
        self.car_ids.clear();
        self.car_ids.resize(mask.len(), None);
        let add_car = |slot: usize| {
            self.car_ids[slot] = Some(self.arena.add_car(teams[slot], configs[slot]));
        };
        if let Some(order) = insertion_order {
            order.iter().copied().for_each(add_car);
        } else {
            (0..mask.len()).filter(|&slot| mask[slot]).for_each(add_car);
        }
        self.arena_body = Some(configs);
        self.arena_teams = Some(teams);
        self.arena_mask = Some(mask.to_vec());
    }

    /// Write the seed pad cooldowns to the current arena.
    fn apply_seed_pads(&mut self, seed: &ReplaySeed<'_>) {
        if seed.pads.is_empty() {
            return;
        }
        let configs = self.arena.get_all_boost_pad_configs();
        for &(pos, cooldown) in &seed.pads {
            let index = configs.iter().position(|config| {
                let delta = config.pos - pos;
                delta.x.abs() <= super::replay_pad_state::PAD_POSITION_XY_TOL_UU
                    && delta.y.abs() <= super::replay_pad_state::PAD_POSITION_XY_TOL_UU
            });
            if let Some(index) = index {
                self.arena
                    .edit_boost_pad_state(index, |pad| pad.cooldown = cooldown);
            }
        }
    }

    /// Restore the retained collision snapshot at one row, when present.
    fn apply_collision_snapshot(&mut self, row: &TickRecord, native_body_layout: bool) {
        use CapturedPairBody::{Dynamic, World};

        if row
            .replay_state
            .as_ref()
            .is_none_or(|ext| ext.collision_snapshot.is_none())
        {
            return;
        }
        let available: Vec<bool> = self.car_ids.iter().map(Option::is_some).collect();
        let Ok(extract) = extract_for_row_with_availability(row, &available) else {
            return;
        };
        let ball = self.arena.ball_body_id();
        let resolve = |body: ReplayBodyRef| match body {
            ReplayBodyRef::Ball => ball,
            ReplayBodyRef::Car { slot } => {
                let car = self.car_id(usize::from(slot), "pair order");
                self.arena.car_body_id(car).expect("current car index")
            }
        };
        let mut pairs = Vec::with_capacity(extract.pair_order.len());
        let mut dynamic_pairs = Vec::new();
        for (a, b) in extract.pair_order {
            match (a, b) {
                (Dynamic(a), Dynamic(b))
                    if native_body_layout
                        || a == ReplayBodyRef::Ball
                        || b == ReplayBodyRef::Ball =>
                {
                    let pair = (resolve(a), resolve(b));
                    pairs.push(pair);
                    dynamic_pairs.push(pair);
                }
                (Dynamic(body), World { min, max }) | (World { min, max }, Dynamic(body))
                    if native_body_layout =>
                {
                    if let Some(world) =
                        collision::resolve_captured_world_body(&self.arena, min, max)
                    {
                        pairs.push((resolve(body), world));
                    }
                }
                _ => {}
            }
        }
        // An empty dispatcher can still have stored bounds. Restore them so
        // the next sweep starts from the checkpoint, not the spawn bounds.
        let bounds = native_body_layout
            .then(|| native_proxy_bounds(row, &available))
            .flatten()
            .map(|bounds| {
                bounds
                    .into_iter()
                    .map(|(body, min, max)| BroadphaseBounds {
                        body: resolve(body),
                        min,
                        max,
                    })
                    .collect::<Vec<_>>()
            });
        if !bounds.is_some_and(|bounds| self.arena.restore_broadphase_bounds(&bounds))
            && (pairs.len() > 1 || !extract.state.is_empty() || !extract.world_slots.is_empty())
        {
            self.arena.refresh_collision_bounds();
        }
        if collision::apply_seed(
            &mut self.arena,
            &self.car_ids,
            &extract.state,
            &extract.world_slots,
        )
        .is_err()
        {
            return;
        }
        // A complete dispatcher restore keeps its order even without world
        // slots. An incomplete extract does not prove that order.
        if extract.summary.is_complete_manifold_set() {
            self.arena.preserve_checkpoint_contact_order();
        }
        if pairs.len() < 2 || self.arena.restore_retained_pair_order(&pairs) || !native_body_layout
        {
            return;
        }
        // A captured pair can be absent after the bounds update. Keep the
        // dynamic pair order if a world pair is absent. If a car pair is
        // absent, keep the ball–car pair order when possible.
        if dynamic_pairs.len() < 2
            || (dynamic_pairs.len() < pairs.len()
                && self.arena.restore_retained_pair_order(&dynamic_pairs))
        {
            return;
        }
        dynamic_pairs.retain(|&(a, b)| a == ball || b == ball);
        if dynamic_pairs.len() > 1 {
            self.arena.restore_retained_pair_order(&dynamic_pairs);
        }
    }

    /// Each bit gives the recording slot of a car that added an extra hit.
    pub fn last_step_extra_hits(&self) -> u8 {
        self.arena
            .get_last_step_events()
            .iter()
            .fold(0, |mask, event| {
                let ArenaEvent::CarHitBall(hit) = event else {
                    return mask;
                };
                if hit.extra_hit_vel != Vec3A::ZERO
                    && let Some(slot) = self.car_ids.iter().position(|&id| id == Some(hit.car_idx))
                {
                    mask | (1 << slot)
                } else {
                    mask
                }
            })
    }

    /// Bumps from the last step that still own the attacker's cooldown.
    pub fn last_step_bumps(&self, tick: usize) -> impl Iterator<Item = BumpEvent> + '_ {
        self.arena
            .get_last_step_events()
            .iter()
            .filter_map(move |event| {
                let ArenaEvent::CarHitCar(hit) = event else {
                    return None;
                };
                if hit.is_demo
                    || self
                        .arena
                        .get_car_state(hit.bumper_car_idx)
                        .bump_cooldown_victim
                        != Some(hit.victim_car_idx)
                {
                    return None;
                }
                Some(BumpEvent {
                    tick,
                    attacker: self
                        .car_ids
                        .iter()
                        .position(|&id| id == Some(hit.bumper_car_idx))?,
                    victim: self
                        .car_ids
                        .iter()
                        .position(|&id| id == Some(hit.victim_car_idx))?,
                })
            })
    }

    /// New cooldowns from the last step, including contacts outside the bump
    /// cone. Those contacts set a timer without producing a bump event.
    pub fn last_step_bump_registrations(
        &self,
        tick: usize,
    ) -> impl Iterator<Item = BumpEvent> + '_ {
        self.car_ids
            .iter()
            .enumerate()
            .filter_map(move |(attacker, car_id)| {
                let state = self.arena.get_car_state((*car_id)?);
                if state.bump_cooldown_timer != NEW_BUMP_COOLDOWN {
                    return None;
                }
                let victim_id = state.bump_cooldown_victim?;
                let victim = self.car_ids.iter().position(|&id| id == Some(victim_id))?;
                Some(BumpEvent {
                    tick,
                    attacker,
                    victim,
                })
            })
    }

    /// Read the available cars in recording-slot order, then the ball.
    fn collect_phys_states(&self, states: &mut Vec<PhysState>) {
        states.clear();
        for car_id in self.car_ids.iter().flatten() {
            states.push(self.arena.get_car_state(*car_id).phys);
        }
        states.push(self.arena.get_ball_state().phys);
    }
}

#[cfg(test)]
mod tests {
    use glam::Vec3A;
    use rocketsim_test::rlpr::{
        ROW_FLAGS_BALL_AVAILABLE, RowExt, TOUCH_FRAME_UNKNOWN,
        cpp_records::{CarRecord, ControlsRecord, Mat3Record, PhysRecord, VecRecord, WheelRecord},
        row_ext::{CarExt, GlobalExt},
        tick_record::TickRecord,
    };

    use super::*;

    fn vec3(value: Vec3A) -> VecRecord {
        VecRecord::new(value.x, value.y, value.z)
    }

    fn ident_rot() -> Mat3Record {
        Mat3Record {
            rows: [vec3(Vec3A::X), vec3(Vec3A::Y), vec3(Vec3A::Z)],
        }
    }

    fn blank_phys(frame: u32, pos: Vec3A, vel: Vec3A) -> PhysRecord {
        let mut phys: PhysRecord = unsafe { std::mem::zeroed() };
        phys.physics_frame = frame;
        phys.pos = vec3(pos);
        phys.lin_vel = vec3(vel);
        phys.rot = ident_rot();
        phys
    }

    fn blank_car(frame: u32, pos: Vec3A, vel: Vec3A) -> CarRecord {
        let mut car: CarRecord = unsafe { std::mem::zeroed() };
        car.phys = blank_phys(frame, pos, vel);
        car.last_ball_touch_frame = TOUCH_FRAME_UNKNOWN;
        car.wheels = [WheelRecord {
            susp_length: 0.0,
            susp_rel_vel: 0.0,
            has_contact: false,
            contact_normal: vec3(Vec3A::Z),
            steer_amount: 0.0,
            engine_force: 0.0,
            brake: 0.0,
            lat_friction: 0.0,
            long_friction: 0.0,
            extra_pushback: 0.0,
        }; 4];
        car.physics_available = 1;
        car
    }

    fn tick(frame: u32, cars: Vec<CarRecord>, ball: PhysRecord) -> TickRecord {
        TickRecord {
            level_tick: u64::from(frame),
            row_flags: ROW_FLAGS_BALL_AVAILABLE,
            reserved0: 0,
            car_records: cars,
            ball_record: ball,
            replay_state: None,
        }
    }

    /// One live tick for the flip-latch tests.
    ///
    /// The car and ball move each frame so the run checks do not see a frozen
    /// row. The car carries the recorded flip flags that the seed reads.
    fn flip_tick(
        frame: u32,
        on_ground: bool,
        has_flip: bool,
        is_flipping: bool,
        latched: bool,
    ) -> TickRecord {
        let mut car = blank_car(
            frame,
            Vec3A::new(frame as f32, 0.0, 100.0),
            Vec3A::new(1.0, 0.0, 0.0),
        );
        car.is_on_ground = on_ground;
        car.has_jumped = !on_ground;
        car.has_flip = has_flip;
        car.is_flipping = is_flipping;
        car.double_jumped_or_flipped = latched;
        let ball = blank_phys(frame, Vec3A::new(0.0, frame as f32, 500.0), Vec3A::ZERO);
        let mut row = tick(frame, vec![car], ball);
        row.replay_state = Some(RowExt {
            cars: vec![CarExt::default()],
            ..RowExt::default()
        });
        row
    }

    fn near(a: Vec3A, b: Vec3A) {
        assert!((a - b).length() < 1e-3, "{a:?} is not near {b:?}");
    }

    #[test]
    fn seed_preserves_recorded_car_and_ball_bits() {
        super::super::init();
        let mut car = blank_car(10, Vec3A::new(1.0, 2.0, 100.0), Vec3A::new(3.0, 4.0, 0.0));
        car.prev_controls = ControlsRecord {
            throttle: 0.5,
            steer: -0.25,
            pitch: 0.0,
            yaw: 0.0,
            roll: 0.0,
            jump: true,
            boost: true,
            handbrake: true,
        };
        car.is_on_ground = false;
        car.wheels[0].has_contact = true;
        car.phys.has_world_contact = true;
        car.phys.world_contact_normal = vec3(Vec3A::Y);
        car.boost_amount = 0.42;
        car.handbrake_val = 0.6;
        car.is_boosting = true;
        car.boosting_time = 0.1;
        let ball = blank_phys(10, Vec3A::new(0.0, 0.0, 500.0), Vec3A::new(7.0, 0.0, 0.0));
        let mut ticks = vec![tick(10, vec![car], ball)];
        ticks[0].replay_state = Some(RowExt {
            cars: vec![CarExt::default()],
            ..RowExt::default()
        });

        let history = ReplayHistory::new(&ticks, []);
        let seed = history.seed(&ticks, 0, 0);

        assert_eq!(seed.cars.len(), 1);
        let state = seed.cars[0];
        assert!(state.prev_controls().jump);
        assert_eq!(state.prev_controls().throttle, 0.5);
        assert!(!state.is_on_ground());
        assert!(state.wheels_with_contact()[0].is_some());
        assert_eq!(state.world_contact_normal(), Some(Vec3A::Y));
        assert_eq!(state.boost, 42.0);
        assert_eq!(state.handbrake_val, 0.6);
        assert!(state.is_boosting);
        assert_eq!(state.boosting_time, 0.1);
        near(state.phys.pos, Vec3A::new(1.0, 2.0, 100.0));
        near(state.phys.vel, Vec3A::new(3.0, 4.0, 0.0));
        near(seed.ball.phys.pos, Vec3A::new(0.0, 0.0, 500.0));
        near(seed.ball.phys.vel, Vec3A::new(7.0, 0.0, 0.0));
    }

    #[test]
    fn seed_uses_prefix_history_for_air_time() {
        super::super::init();
        let mut ticks = Vec::new();
        for frame in 0..3u32 {
            let mut car = blank_car(frame, Vec3A::new(frame as f32, 0.0, 100.0), Vec3A::ZERO);
            car.is_on_ground = frame == 0;
            let ball = blank_phys(frame, Vec3A::new(0.0, frame as f32, 500.0), Vec3A::ZERO);
            let mut row = tick(frame, vec![car], ball);
            row.replay_state = Some(RowExt {
                cars: vec![CarExt::default()],
                ..RowExt::default()
            });
            ticks.push(row);
        }

        let history = ReplayHistory::new(&ticks, []);
        let seed = history.seed(&ticks, 2, 0);

        assert_eq!(seed.cars[0].air_time, TICK_TIME);
    }

    #[test]
    fn seed_distinguishes_completed_flip_double_jump_and_history_gaps() {
        super::super::init();

        // Jump, flip, then a post-flip row. The flip row is in the prefix.
        let completed_flip = vec![
            flip_tick(0, true, true, false, false),
            flip_tick(1, false, true, false, false),
            flip_tick(2, false, false, true, true),
            flip_tick(3, false, false, false, true),
        ];
        let history = ReplayHistory::new(&completed_flip, []);
        let seed = history.seed(&completed_flip, 3, 0);
        assert!(
            seed.cars[0].has_flipped,
            "completed flip keeps the flip latch"
        );
        assert!(
            !seed.cars[0].has_double_jumped,
            "a completed flip is not a double jump"
        );

        // Jump, double jump, then a post-double-jump row. No flip row exists.
        let double_jump = vec![
            flip_tick(0, true, true, false, false),
            flip_tick(1, false, true, false, false),
            flip_tick(2, false, false, false, true),
            flip_tick(3, false, false, false, true),
        ];
        let history = ReplayHistory::new(&double_jump, []);
        let seed = history.seed(&double_jump, 3, 0);
        assert!(
            !seed.cars[0].has_flipped,
            "a completed double jump is not a flip"
        );
        assert!(seed.cars[0].has_double_jumped);

        // A native-frame gap starts a new run. The flip before the gap must
        // not classify the post-gap row.
        let frame_gap = vec![
            flip_tick(0, true, true, false, false),
            flip_tick(1, false, false, true, true),
            flip_tick(5, false, false, false, true),
        ];
        let history = ReplayHistory::new(&frame_gap, []);
        let seed = history.seed(&frame_gap, 2, 0);
        assert!(
            !seed.cars[0].has_flipped,
            "a native-frame gap must not carry the flip latch"
        );
        assert!(
            seed.cars[0].has_double_jumped,
            "unknown prefix keeps the conservative default"
        );

        // An unavailable car row also starts a new run for this slot.
        let mut unavailable = flip_tick(2, false, false, false, false);
        unavailable.car_records[0].physics_available = 0;
        let availability_gap = vec![
            flip_tick(0, true, true, false, false),
            flip_tick(1, false, false, true, true),
            unavailable,
            flip_tick(3, false, false, false, true),
        ];
        let history = ReplayHistory::new(&availability_gap, []);
        let seed = history.seed(&availability_gap, 3, 0);
        assert!(
            !seed.cars[0].has_flipped,
            "an availability gap must not carry the flip latch"
        );
        assert!(seed.cars[0].has_double_jumped);
    }

    #[test]
    fn seed_marks_only_validated_extra_firing() {
        super::super::init();
        let mut prev = blank_car(0, Vec3A::new(0.0, 0.0, 100.0), Vec3A::ZERO);
        prev.last_ball_touch_frame = 0;
        let mut cur = blank_car(1, Vec3A::new(0.0, 0.0, 100.0), Vec3A::ZERO);
        cur.last_ball_touch_frame = 1;
        let ball_pos = Vec3A::new(140.0, 0.0, 100.0);
        let ball_prev = blank_phys(0, ball_pos, Vec3A::ZERO);
        let ball_cur = blank_phys(1, ball_pos, Vec3A::X * 200.0);
        let ticks = vec![tick(0, vec![prev], ball_prev), tick(1, vec![cur], ball_cur)];

        let history = ReplayHistory::new(&ticks, []);
        let unknown = history.seed(&ticks, 0, 0);
        let fired = history.seed(&ticks, 1, 0);

        assert_eq!(unknown.cars[0].last_extra_hit_tick, None);
        assert_eq!(fired.cars[0].last_extra_hit_tick, Some(0));
    }

    #[test]
    fn seed_bump_victim_is_a_recording_slot() {
        super::super::init();
        let mut attacker_prev = blank_car(0, Vec3A::new(0.0, 0.0, 100.0), Vec3A::ZERO);
        attacker_prev.is_touching_car = true;
        let mut victim_prev = blank_car(0, Vec3A::new(50.0, 0.0, 100.0), Vec3A::ZERO);
        victim_prev.is_touching_car = true;
        let mut attacker_cur = blank_car(1, Vec3A::new(0.0, 0.0, 100.0), Vec3A::ZERO);
        attacker_cur.is_touching_car = true;
        let mut victim_cur = blank_car(
            1,
            Vec3A::new(50.0, 0.0, 100.0),
            Vec3A::new(1200.0, 0.0, 0.0),
        );
        victim_cur.is_touching_car = true;
        let ball_prev = blank_phys(0, Vec3A::new(0.0, 0.0, 500.0), Vec3A::ZERO);
        let ball_cur = blank_phys(1, Vec3A::new(1.0, 0.0, 500.0), Vec3A::ZERO);
        let ticks = vec![
            tick(0, vec![attacker_prev, victim_prev], ball_prev),
            tick(1, vec![attacker_cur, victim_cur], ball_cur),
        ];

        let history = ReplayHistory::new(&ticks, []);
        let seed = history.seed(&ticks, 1, 0);

        assert_eq!(seed.cars[0].bump_cooldown_victim, Some(1));
        assert!(seed.cars[0].bump_cooldown_timer > 0.0);
        assert_eq!(seed.cars[1].bump_cooldown_victim, None);
    }

    #[test]
    fn bump_prefix_ages_by_native_frame_and_stops_at_resets() {
        let mut ticks = Vec::new();
        for frame in (100..=131).filter(|&frame| frame != 102) {
            let car = blank_car(frame, Vec3A::ZERO, Vec3A::ZERO);
            let ball = blank_phys(frame, Vec3A::Z * 500.0, Vec3A::ZERO);
            let mut row = tick(frame, vec![car], ball);
            row.replay_state = Some(RowExt {
                global: Some(GlobalExt {
                    round_active: Some(true),
                    ball_has_been_hit: Some(true),
                    ..Default::default()
                }),
                ..Default::default()
            });
            ticks.push(row);
        }

        let run_start = 2;
        for (frame, expected) in [(103, 0..2), (129, 0..2), (130, 1..2), (131, 2..2)] {
            let seed = ticks
                .iter()
                .position(|row| row.ball_record.physics_frame == frame)
                .unwrap();
            assert_eq!(
                bump_prefix_before_gap(&ticks, seed, run_start),
                expected,
                "frame {frame}"
            );
        }

        let breaks: [(&str, fn(&mut TickRecord)); 5] = [
            ("inactive round", |row| {
                row.replay_state
                    .as_mut()
                    .unwrap()
                    .global
                    .as_mut()
                    .unwrap()
                    .round_active = Some(false)
            }),
            ("roster unavailable", |row| {
                row.car_records[0].physics_available = 0
            }),
            ("demo", |row| row.car_records[0].last_demolish_frame = 103),
            ("teleport", |row| row.car_records[0].phys.pos.x += 1000.0),
            ("two missing frames", |row| {
                row.ball_record.physics_frame += 1;
                row.car_records[0].phys.physics_frame += 1;
            }),
        ];
        for (reason, change) in breaks {
            let mut prefix = ticks[..=run_start].to_vec();
            change(&mut prefix[run_start]);
            assert!(
                bump_prefix_before_gap(&prefix, run_start, run_start).is_empty(),
                "{reason}"
            );
        }
    }

    #[test]
    fn seed_without_pad_group_has_no_pads() {
        super::super::init();
        let car = blank_car(0, Vec3A::new(0.0, 0.0, 100.0), Vec3A::ZERO);
        let ball = blank_phys(0, Vec3A::new(0.0, 0.0, 500.0), Vec3A::ZERO);
        let ticks = vec![tick(0, vec![car], ball)];

        let history = ReplayHistory::new(&ticks, []);
        let seed = history.seed(&ticks, 0, 0);

        assert!(seed.pads.is_empty());
    }

    #[test]
    fn replay_window_visits_seed_then_steps_deterministically() {
        super::super::init();
        let mut first = blank_car(
            0,
            Vec3A::new(10.0, 20.0, 100.0),
            Vec3A::new(1200.0, 0.0, 0.0),
        );
        first.prev_controls.throttle = 1.0;
        let mut second = blank_car(
            1,
            Vec3A::new(20.0, 20.0, 100.0),
            Vec3A::new(1200.0, 0.0, 0.0),
        );
        second.prev_controls.throttle = 1.0;
        let ball_first = blank_phys(0, Vec3A::new(0.0, 0.0, 500.0), Vec3A::ZERO);
        let ball_second = blank_phys(1, Vec3A::new(0.0, 0.0, 500.0), Vec3A::ZERO);
        let ticks = vec![
            tick(0, vec![first], ball_first),
            tick(1, vec![second], ball_second),
        ];
        let history = ReplayHistory::new(&ticks, []);
        let seed = history.seed(&ticks, 0, 0);

        let run = || {
            let mut backend = V3Backend::new();
            let mut visits: Vec<Vec<PhysState>> = Vec::new();
            let mut visitor = |states: &[PhysState]| {
                visits.push(states.to_vec());
                Ok(())
            };
            backend
                .replay_window(&seed, &[&ticks[1]], None, &mut visitor)
                .expect("window runs");
            visits
        };

        let first_run = run();
        let second_run = run();
        assert_eq!(first_run.len(), 2, "seed plus one step");
        assert_eq!(first_run, second_run, "fixed RNG and fresh arena");
        for states in &first_run {
            assert_eq!(states.len(), 2, "one car plus ball");
            for state in states {
                assert!(state.pos.is_finite() && state.vel.is_finite());
            }
        }
        near(first_run[0][0].pos, Vec3A::new(10.0, 20.0, 100.0));
        near(first_run[0][1].pos, Vec3A::new(0.0, 0.0, 500.0));
    }

    #[test]
    fn replay_window_rejects_mismatched_seed_shape() {
        super::super::init();
        let car = blank_car(0, Vec3A::new(0.0, 0.0, 100.0), Vec3A::ZERO);
        let ball = blank_phys(0, Vec3A::new(0.0, 0.0, 500.0), Vec3A::ZERO);
        let row = tick(0, vec![car], ball);
        let seed = ReplaySeed {
            cars: Vec::new(),
            ball: BallState::DEFAULT,
            pads: Vec::new(),
            kickoff_car_order: None,
            row: &row,
        };
        let mut backend = V3Backend::new();
        let result = backend.replay_window(&seed, &[], None, |_| Ok(()));
        assert!(result.is_err());
    }
}
