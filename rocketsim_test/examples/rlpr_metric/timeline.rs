//! Exact replay timeline for RLPR metrics.
//!
//! The timeline owns the rows that were read from a recording. It removes
//! repeated observations of one native frame and keeps the first observation.
//! It does not compare travel distance or speed. A row pair is a scored step
//! only when the native physics frames advance by one and the round is active.
//!
//! [`Plan::exclusions`] reports every incoming raw transition that is not
//! scored. This includes duplicates and transitions into a dropped prefix or
//! its kickoff seed. Therefore:
//!
//! `sum(exclusions) + scored_steps() == input_len.saturating_sub(1)`.
//!
//! [`Plan::windows`] covers the scored steps. A window starts at a seed row
//! and steps every row from `seed + 1` to `end`. The next window uses the
//! prior `end` as its seed. No scored step is lost or repeated.

use std::num::NonZeroUsize;

use rocketsim_test::rlpr::{
    DEMOLISH_FRAME_UNKNOWN, NATIVE_FRAME_UNKNOWN, row_ext::GlobalExt, tick_record::TickRecord,
};

use crate::{common::MAX_SCORED_CARS, score::recorded_bits};

/// Exclusion label for one removed repeated observation.
const DUPLICATE: usize = 0;
/// Exclusion label for a row without full car or ball availability.
const UNAVAILABLE: usize = 1;
/// Exclusion label for a car-count change between two usable rows.
const ROSTER_CHANGE: usize = 2;
/// Exclusion label for an explicit inactive round or a countdown row.
const ROUND_INACTIVE: usize = 3;
/// Exclusion label for a row without explicit round metadata.
const ROUND_METADATA_MISSING: usize = 4;
/// Exclusion label for native frames that do not advance by one.
const NATIVE_FRAME_GAP: usize = 5;
/// Exclusion label for two different observations of one native frame.
const SAME_FRAME_CONFLICT: usize = 6;
/// Exclusion label for a demo respawn edge.
const DEMO_RESPAWN: usize = 7;
/// Exclusion label for a transition at or before the first kickoff seed.
const BEFORE_FIRST_KICKOFF: usize = 8;

/// Number of exclusion labels.
const EXCLUSION_COUNT: usize = 9;

/// Stable exclusion labels. The iterator order follows this array.
const EXCLUSION_LABELS: [&str; EXCLUSION_COUNT] = [
    "duplicate",
    "unavailable",
    "roster_change",
    "round_inactive",
    "round_metadata_missing",
    "native_frame_gap",
    "same_frame_conflict",
    "demo/respawn",
    "before_first_kickoff",
];

/// One window of scored steps in plan row indices.
///
/// `end` is inclusive. The backend steps `seed + 1..=end`. `run_start` is the
/// first row of the continuous run. It stays fixed across window boundaries
/// so seed history can start at the real run start.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Window {
    /// First row of the continuous run.
    pub run_start: usize,
    /// Row to restore before the steps.
    pub seed: usize,
    /// Last row to score. Inclusive.
    pub end: usize,
}

/// Exact replay plan for one recording.
#[derive(Debug)]
pub struct Plan {
    /// Retained rows with repeated same-frame observations removed.
    pub ticks: Vec<TickRecord>,
    /// Original row index for each entry in [`Self::ticks`].
    pub source_rows: Vec<usize>,
    /// Scored windows. Indices refer to [`Self::ticks`].
    pub windows: Vec<Window>,
    exclusion_counts: [usize; EXCLUSION_COUNT],
    scored_steps_count: usize,
    input_len: usize,
}

impl Plan {
    /// Build a plan from the input rows.
    ///
    /// The plan takes ownership of `ticks` and does not clone them. It keeps
    /// the original row index in [`Self::source_rows`].
    ///
    /// A repeated observation of one native frame is removed when the capture
    /// phase, availability, native frames, and all 18 motion fields match
    /// exactly (`f32::to_bits`). Motion fields are position, rotation, linear
    /// velocity, and angular velocity. Controls and event tags are not part of
    /// the identity.
    ///
    /// `window_ticks` is the maximum number of scored steps in one window.
    pub fn new(ticks: Vec<TickRecord>, window_ticks: NonZeroUsize) -> Self {
        Self::from_source_row(ticks, window_ticks, 0)
    }

    /// Drop the prefix before the first observed kickoff.
    ///
    /// Keep the first complete live row after an inactive round if the ball
    /// has not been hit. An active opening does not prove a fresh kickoff.
    /// Return an error if no kickoff is observed.
    pub fn from_first_kickoff(
        ticks: Vec<TickRecord>,
        window_ticks: NonZeroUsize,
    ) -> Result<Self, String> {
        let first_row = observed_kickoff_rows(&ticks)
            .next()
            .ok_or("no observed kickoff with a complete live row before the first ball touch")?;
        Ok(Self::from_source_row(ticks, window_ticks, first_row))
    }

    fn from_source_row(
        ticks: Vec<TickRecord>,
        window_ticks: NonZeroUsize,
        first_row: usize,
    ) -> Self {
        let input_len = ticks.len();
        let mut kept = Vec::with_capacity(input_len - first_row);
        let mut source_rows = Vec::with_capacity(input_len - first_row);
        let mut exclusion_counts = [0usize; EXCLUSION_COUNT];
        // Count all incoming transitions through the new seed, which does not score.
        exclusion_counts[BEFORE_FIRST_KICKOFF] = first_row;

        for (row, tick) in ticks.into_iter().enumerate().skip(first_row) {
            let duplicate = kept
                .last()
                .is_some_and(|prev| collapses_repeated_observation(prev, &tick));
            if duplicate {
                exclusion_counts[DUPLICATE] += 1;
            } else {
                kept.push(tick);
                source_rows.push(row);
            }
        }

        let mut runs = Vec::new();
        let mut run_start: Option<usize> = None;
        let mut last_complete = kept.first().filter(|row| fully_available(row));
        let mut scored_steps_count = 0usize;

        for index in 1..kept.len() {
            let from = &kept[index - 1];
            let to = &kept[index];
            match transition_cause(from, to) {
                None => {
                    scored_steps_count += 1;
                    if run_start.is_none() {
                        run_start = Some(index - 1);
                    }
                }
                Some(cause) => {
                    if let Some(start) = run_start.take() {
                        runs.push((start, index - 1));
                    }
                    let label = if cause == Cause::Unavailable
                        && !fully_available(from)
                        && fully_available(to)
                        && last_complete.is_some_and(|before_gap| demo_reentry(before_gap, to))
                    {
                        DEMO_RESPAWN
                    } else {
                        cause.label_index()
                    };
                    exclusion_counts[label] += 1;
                }
            }
            if fully_available(to) {
                last_complete = Some(to);
            }
        }
        if let Some(start) = run_start {
            runs.push((start, kept.len() - 1));
        }

        let mut windows = Vec::new();
        let max_steps = window_ticks.get();
        for (start, end) in runs {
            let mut seed = start;
            while seed < end {
                let window_end = seed.saturating_add(max_steps).min(end);
                windows.push(Window {
                    run_start: start,
                    seed,
                    end: window_end,
                });
                seed = window_end;
            }
        }

        debug_assert_eq!(
            exclusion_counts.iter().sum::<usize>() + scored_steps_count,
            input_len.saturating_sub(1)
        );

        Self {
            ticks: kept,
            source_rows,
            windows,
            exclusion_counts,
            scored_steps_count,
            input_len,
        }
    }

    /// Non-zero exclusion counts in stable label order.
    ///
    /// Each count is a number of raw incoming transitions. A removed repeated
    /// observation contributes one `duplicate` transition.
    pub fn exclusions(&self) -> impl Iterator<Item = (&'static str, usize)> + '_ {
        EXCLUSION_LABELS
            .iter()
            .copied()
            .zip(self.exclusion_counts)
            .filter(|(_, count)| *count > 0)
    }

    /// Logical rows that start a fresh kickoff, including the retained opening
    /// kickoff when the plan dropped the prefix.
    pub fn kickoff_rows(&self) -> impl Iterator<Item = usize> + '_ {
        (self.exclusion_counts[BEFORE_FIRST_KICKOFF] != 0)
            .then_some(0)
            .into_iter()
            .chain(observed_kickoff_rows(&self.ticks))
    }

    /// Number of incoming plan transitions that are scored.
    ///
    /// This equals the number of steps covered by all windows.
    pub fn scored_steps(&self) -> usize {
        self.scored_steps_count
    }

    /// Select one scored step into an original source row.
    ///
    /// Use the previous logical row as the seed. Keep the original run start
    /// so the seed has the same history as a one-step run.
    ///
    /// # Errors
    ///
    /// Returns an error when the row is out of range, is in the dropped prefix,
    /// was removed as a duplicate, or is not a scored target.
    pub fn select_step_window(&self, source_row: usize) -> Result<Window, String> {
        if source_row >= self.input_len {
            return Err(format!(
                "step row {source_row} is out of range (recording has {} rows)",
                self.input_len
            ));
        }
        let first_row = self.exclusion_counts[BEFORE_FIRST_KICKOFF];
        if source_row < first_row {
            return Err(format!(
                "step row {source_row} is before the first kickoff at source row {first_row}"
            ));
        }
        let logical = match self.source_rows.binary_search(&source_row) {
            Ok(index) => index,
            Err(_) => {
                return Err(format!(
                    "step row {source_row} was removed as a duplicate observation"
                ));
            }
        };
        if logical == 0 {
            return Err(format!(
                "step row {source_row} is the first logical row and has no preceding seed"
            ));
        }
        let index = self.windows.partition_point(|window| window.end < logical);
        let Some(window) = self.windows.get(index).copied() else {
            return Err(format!(
                "step row {source_row} is not the target of a normally eligible transition"
            ));
        };
        if window.seed < logical && logical <= window.end {
            Ok(Window {
                run_start: window.run_start,
                seed: logical - 1,
                end: logical,
            })
        } else {
            Err(format!(
                "step row {source_row} is not the target of a normally eligible transition"
            ))
        }
    }
}

/// One reason why an incoming plan transition is not scored.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Cause {
    Unavailable,
    RosterChange,
    RoundInactive,
    RoundMetadataMissing,
    NativeFrameGap,
    SameFrameConflict,
}

impl Cause {
    fn label_index(self) -> usize {
        match self {
            Self::Unavailable => UNAVAILABLE,
            Self::RosterChange => ROSTER_CHANGE,
            Self::RoundInactive => ROUND_INACTIVE,
            Self::RoundMetadataMissing => ROUND_METADATA_MISSING,
            Self::NativeFrameGap => NATIVE_FRAME_GAP,
            Self::SameFrameConflict => SAME_FRAME_CONFLICT,
        }
    }
}

/// Round phase captured with the row. Missing metadata is a distinct phase.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CapturePhase {
    Missing,
    Global {
        round_active: Option<bool>,
        seconds_remaining_countdown: Option<i32>,
        countdown_time: Option<i32>,
    },
}

fn global_state(row: &TickRecord) -> Option<&GlobalExt> {
    row.replay_state.as_ref()?.global.as_ref()
}

fn capture_phase(row: &TickRecord) -> CapturePhase {
    match global_state(row) {
        Some(global) => CapturePhase::Global {
            round_active: global.round_active,
            seconds_remaining_countdown: global.seconds_remaining_countdown,
            countdown_time: global.countdown_time,
        },
        None => CapturePhase::Missing,
    }
}

fn same_capture(row: &TickRecord, other: &TickRecord) -> bool {
    row.has_physics() == other.has_physics()
        && row.ball_available() == other.ball_available()
        && row.car_records.len() == other.car_records.len()
        && row.availability_mask() == other.availability_mask()
        && capture_phase(row) == capture_phase(other)
}

/// True when two rows observe the same native frame with the same motion.
///
/// The old metric kept the first row of a same-frame duplicate group even
/// when a later row carried different controls. Keep that policy. Controls,
/// boost, contacts, and event tags are inputs or metadata, not native motion
/// state. A later same-frame control write has no native step to apply to.
/// Using it would make the count depend on recorder retry timing.
fn collapses_repeated_observation(prev: &TickRecord, tick: &TickRecord) -> bool {
    if !prev.has_physics() || !tick.has_physics() || !same_capture(prev, tick) {
        return false;
    }

    let cars_match = prev
        .car_records
        .iter()
        .zip(tick.car_records.iter())
        .all(|(a, b)| {
            !a.is_available()
                || (a.phys.physics_frame == b.phys.physics_frame
                    && recorded_bits(&a.phys) == recorded_bits(&b.phys))
        });
    if !cars_match {
        return false;
    }

    !tick.ball_available()
        || (prev.ball_record.physics_frame == tick.ball_record.physics_frame
            && recorded_bits(&prev.ball_record) == recorded_bits(&tick.ball_record))
}

/// A row that can act as a window endpoint.
fn fully_available(row: &TickRecord) -> bool {
    row.has_physics()
        && row.ball_available()
        && (1..=MAX_SCORED_CARS).contains(&row.car_records.len())
        && row.all_cars_available()
}

fn round_active(row: &TickRecord) -> Option<bool> {
    global_state(row)?.round_active
}

fn observed_kickoff_rows(ticks: &[TickRecord]) -> impl Iterator<Item = usize> + '_ {
    let mut after_inactive_round = false;
    ticks.iter().enumerate().filter_map(move |(index, row)| {
        let global = global_state(row)?;
        match (global.round_active, global.ball_has_been_hit) {
            (Some(false), _) => after_inactive_round = true,
            (Some(true), Some(false)) if after_inactive_round => {
                if fully_available(row)
                    && row.ball_record.physics_frame != NATIVE_FRAME_UNKNOWN
                    && row
                        .car_records
                        .iter()
                        .all(|car| car.phys.physics_frame != NATIVE_FRAME_UNKNOWN)
                {
                    after_inactive_round = false;
                    return Some(index);
                }
            }
            (Some(true), _) => after_inactive_round = false,
            (None, _) => {}
        }
        None
    })
}

fn frames_advance_by_one(from: &TickRecord, to: &TickRecord) -> bool {
    fn next(from: u32, to: u32) -> bool {
        to != NATIVE_FRAME_UNKNOWN && from.checked_add(1) == Some(to)
    }
    from.car_records
        .iter()
        .zip(to.car_records.iter())
        .all(|(a, b)| next(a.phys.physics_frame, b.phys.physics_frame))
        && next(from.ball_record.physics_frame, to.ball_record.physics_frame)
}

fn frames_equal(from: &TickRecord, to: &TickRecord) -> bool {
    from.car_records
        .iter()
        .zip(to.car_records.iter())
        .all(|(a, b)| a.phys.physics_frame == b.phys.physics_frame)
        && from.ball_record.physics_frame == to.ball_record.physics_frame
}

/// Cause for one incoming transition. `None` means the step is scored.
fn transition_cause(from: &TickRecord, to: &TickRecord) -> Option<Cause> {
    let from_ok = fully_available(from);
    let to_ok = fully_available(to);

    if from_ok && to_ok && from.car_records.len() != to.car_records.len() {
        return Some(Cause::RosterChange);
    }
    if !from_ok || !to_ok {
        return Some(Cause::Unavailable);
    }

    let from_round = round_active(from);
    let to_round = round_active(to);
    if from_round == Some(false) || to_round == Some(false) {
        return Some(Cause::RoundInactive);
    }
    if from_round.is_none() || to_round.is_none() {
        return Some(Cause::RoundMetadataMissing);
    }

    if frames_advance_by_one(from, to) {
        return None;
    }
    if frames_equal(from, to) {
        Some(Cause::SameFrameConflict)
    } else {
        Some(Cause::NativeFrameGap)
    }
}

/// Tag the return to full availability when a demo marker changed across the gap.
/// This changes the reason, not the score denominator.
fn demo_reentry(before_gap: &TickRecord, after_gap: &TickRecord) -> bool {
    before_gap.car_records.len() == after_gap.car_records.len()
        && before_gap
            .car_records
            .iter()
            .zip(&after_gap.car_records)
            .any(|(a, b)| {
                b.last_demolish_frame != DEMOLISH_FRAME_UNKNOWN
                    && b.last_demolish_frame != a.last_demolish_frame
            })
}

#[cfg(test)]
mod tests {
    use std::num::NonZeroUsize;

    use rocketsim_test::rlpr::{
        ROW_FLAGS_BALL_AVAILABLE, ROW_FLAGS_NO_PHYSICS, TOUCH_FRAME_UNKNOWN,
        cpp_records::{CarRecord, Mat3Record, PhysRecord, VecRecord},
        row_ext::{GLOBAL_KICKOFF, GROUP_GLOBAL, GlobalExt, RowExt},
    };

    use super::*;

    fn window_ticks(steps: usize) -> NonZeroUsize {
        NonZeroUsize::new(steps).expect("non-zero window")
    }

    fn vec(x: f32, y: f32, z: f32) -> VecRecord {
        VecRecord::new(x, y, z)
    }

    fn ident_rot() -> Mat3Record {
        Mat3Record {
            rows: [vec(1.0, 0.0, 0.0), vec(0.0, 1.0, 0.0), vec(0.0, 0.0, 1.0)],
        }
    }

    fn blank_phys() -> PhysRecord {
        let mut phys: PhysRecord = unsafe { std::mem::zeroed() };
        phys.rot = ident_rot();
        phys
    }

    fn blank_car() -> CarRecord {
        let mut car: CarRecord = unsafe { std::mem::zeroed() };
        car.phys = blank_phys();
        car.physics_available = 1;
        car.last_ball_touch_frame = TOUCH_FRAME_UNKNOWN;
        car.last_demolish_frame = DEMOLISH_FRAME_UNKNOWN;
        car
    }

    fn quiet(frame: u32, x: f32) -> TickRecord {
        let mut car = blank_car();
        car.phys.physics_frame = frame;
        car.phys.pos = vec(x, 0.0, 100.0);
        car.phys.lin_vel = vec(1200.0, 0.0, 0.0);
        let mut ball = blank_phys();
        ball.physics_frame = frame;
        ball.pos = vec(0.0, 0.0, 500.0);
        TickRecord {
            level_tick: u64::from(frame),
            row_flags: ROW_FLAGS_BALL_AVAILABLE,
            reserved0: 0,
            car_records: vec![car],
            ball_record: ball,
            replay_state: None,
        }
    }

    fn multi(frame: u32, base_x: f32, count: usize, mask: u32) -> TickRecord {
        let mut tick = quiet(frame, base_x);
        tick.car_records = (0..count)
            .map(|slot| {
                let available = mask & (1 << slot) != 0;
                let mut car = blank_car();
                car.physics_available = u8::from(available);
                car.phys.physics_frame = if available {
                    frame
                } else {
                    NATIVE_FRAME_UNKNOWN
                };
                car.phys.pos = vec(base_x + slot as f32 * 10.0, 0.0, 100.0);
                car.phys.lin_vel = vec(1200.0, 0.0, 0.0);
                car
            })
            .collect();
        tick
    }

    fn set_round(tick: &mut TickRecord, active: Option<bool>, seconds: i32, countdown: i32) {
        tick.replay_state = Some(RowExt {
            version: 1,
            group_mask: 1 << GROUP_GLOBAL,
            cars: Vec::new(),
            ball: None,
            pads: Vec::new(),
            global: Some(GlobalExt {
                field_mask: if active.is_some() { GLOBAL_KICKOFF } else { 0 },
                ball_has_been_hit: None,
                round_active: active,
                seconds_remaining_countdown: Some(seconds),
                countdown_time: Some(countdown),
            }),
            collision_snapshot: None,
        });
    }

    fn live(mut tick: TickRecord) -> TickRecord {
        set_round(&mut tick, Some(true), 0, 0);
        tick
    }

    fn live_multi(frame: u32, base_x: f32, count: usize, mask: u32) -> TickRecord {
        live(multi(frame, base_x, count, mask))
    }

    fn kickoff_row(frame: u32, active: bool, hit: bool, mask: u32) -> TickRecord {
        let mut tick = multi(frame, 0.0, 2, mask);
        set_round(&mut tick, Some(active), 10, 3);
        tick.replay_state
            .as_mut()
            .unwrap()
            .global
            .as_mut()
            .unwrap()
            .ball_has_been_hit = Some(hit);
        tick
    }

    fn count(plan: &Plan, label: &str) -> usize {
        plan.exclusions()
            .find(|(name, _)| *name == label)
            .map_or(0, |(_, count)| count)
    }

    fn assert_invariant(plan: &Plan, input_len: usize) {
        let excluded: usize = plan.exclusions().map(|(_, count)| count).sum();
        assert_eq!(
            excluded + plan.scored_steps(),
            input_len.saturating_sub(1),
            "exclusions {:?} plus scored {}",
            plan.exclusions().collect::<Vec<_>>(),
            plan.scored_steps()
        );
    }

    fn assert_window_coverage(plan: &Plan) {
        let mut covered = vec![0usize; plan.ticks.len()];
        for window in &plan.windows {
            assert!(window.run_start <= window.seed, "{window:?}");
            assert!(window.seed < window.end, "{window:?}");
            assert!(window.end < plan.ticks.len(), "{window:?}");
            if window.seed > window.run_start {
                assert!(
                    transition_cause(&plan.ticks[window.seed - 1], &plan.ticks[window.seed])
                        .is_none(),
                    "window seed {} is not inside its run",
                    window.seed
                );
            }
            for index in window.seed + 1..=window.end {
                covered[index] += 1;
            }
        }

        let mut scored = 0;
        for index in 1..plan.ticks.len() {
            if transition_cause(&plan.ticks[index - 1], &plan.ticks[index]).is_none() {
                scored += 1;
                assert_eq!(covered[index], 1, "scored step {index} coverage");
            } else {
                assert_eq!(covered[index], 0, "excluded step {index} coverage");
            }
        }
        assert_eq!(scored, plan.scored_steps());
        assert_eq!(covered.iter().sum::<usize>(), plan.scored_steps());
    }

    #[test]
    fn stationary_steps_with_advancing_frames_score() {
        let ticks = (0..5).map(|frame| live(quiet(frame, 10.0))).collect();
        let plan = Plan::new(ticks, window_ticks(10));

        assert_eq!(plan.source_rows, vec![0, 1, 2, 3, 4]);
        assert_eq!(plan.scored_steps(), 4);
        assert_eq!(plan.exclusions().count(), 0);
        assert_eq!(
            plan.windows,
            vec![Window {
                run_start: 0,
                seed: 0,
                end: 4
            }]
        );
        assert_invariant(&plan, 5);
        assert_window_coverage(&plan);
    }

    #[test]
    fn repeated_same_frame_observation_keeps_first_row() {
        let first = live(quiet(0, 0.0));
        let mut repeated = first.clone();
        repeated.level_tick += 1;
        repeated.car_records[0].prev_controls.boost = true;
        repeated.car_records[0].boost_amount = 50.0;
        let mut last = live(quiet(1, 10.0));
        last.car_records[0].last_ball_touch_frame = 3;

        let plan = Plan::new(vec![first, repeated, last], window_ticks(10));

        assert_eq!(plan.source_rows, vec![0, 2]);
        assert_eq!(plan.ticks.len(), 2);
        assert!(!plan.ticks[0].car_records[0].prev_controls.boost);
        assert_eq!(plan.ticks[0].car_records[0].boost_amount, 0.0);
        assert_eq!(count(&plan, "duplicate"), 1);
        assert_eq!(plan.scored_steps(), 1);
        assert_eq!(
            plan.windows,
            vec![Window {
                run_start: 0,
                seed: 0,
                end: 1
            }]
        );
        assert_invariant(&plan, 3);
        assert_window_coverage(&plan);
    }

    #[test]
    fn conflicting_same_frame_observations_stay_distinct() {
        let first = live(quiet(0, 0.0));
        let mut rotated = first.clone();
        rotated.car_records[0].phys.rot.rows[0] = vec(0.0, 1.0, 0.0);
        let mut phase_change = first.clone();
        set_round(&mut phase_change, Some(true), 1, 0);

        let plan = Plan::new(vec![first, rotated, phase_change], window_ticks(10));

        assert_eq!(plan.source_rows, vec![0, 1, 2]);
        assert_eq!(count(&plan, "same_frame_conflict"), 2);
        assert_eq!(plan.scored_steps(), 0);
        assert!(plan.windows.is_empty());
        assert_invariant(&plan, 3);
        assert_window_coverage(&plan);
    }

    #[test]
    fn availability_mask_gap_starts_a_new_seed() {
        let ticks = vec![
            live_multi(0, 0.0, 2, 0b11),
            live_multi(1, 10.0, 2, 0b11),
            live_multi(2, 20.0, 2, 0b01),
            live_multi(3, 30.0, 2, 0b11),
            live_multi(4, 40.0, 2, 0b11),
        ];
        let plan = Plan::new(ticks, window_ticks(10));

        assert_eq!(count(&plan, "unavailable"), 2);
        assert_eq!(plan.scored_steps(), 2);
        assert_eq!(
            plan.windows,
            vec![
                Window {
                    run_start: 0,
                    seed: 0,
                    end: 1
                },
                Window {
                    run_start: 3,
                    seed: 3,
                    end: 4
                }
            ]
        );
        assert_invariant(&plan, 5);
        assert_window_coverage(&plan);
    }

    #[test]
    fn native_frame_gap_seeds_the_first_row_after_the_gap() {
        let ticks = vec![
            live(quiet(0, 0.0)),
            live(quiet(1, 10.0)),
            live(quiet(3, 20.0)),
            live(quiet(4, 30.0)),
        ];
        let plan = Plan::new(ticks, window_ticks(10));

        assert_eq!(count(&plan, "native_frame_gap"), 1);
        assert_eq!(plan.scored_steps(), 2);
        assert_eq!(
            plan.windows,
            vec![
                Window {
                    run_start: 0,
                    seed: 0,
                    end: 1
                },
                Window {
                    run_start: 2,
                    seed: 2,
                    end: 3
                }
            ]
        );
        assert_invariant(&plan, 4);
        assert_window_coverage(&plan);
    }

    #[test]
    fn step_row_selection_uses_original_row_across_duplicate_and_gap() {
        let next = live(quiet(1, 10.0));
        let ticks = vec![
            live(quiet(0, 0.0)),
            next.clone(),
            next,
            live(quiet(3, 30.0)),
            live(quiet(4, 40.0)),
        ];
        let plan = Plan::new(ticks, window_ticks(10));

        assert_eq!(plan.source_rows, vec![0, 1, 3, 4]);
        assert_eq!(
            plan.select_step_window(1).unwrap(),
            Window {
                run_start: 0,
                seed: 0,
                end: 1,
            }
        );
        assert_eq!(
            plan.select_step_window(4).unwrap(),
            Window {
                run_start: 2,
                seed: 2,
                end: 3,
            }
        );
        assert!(plan.select_step_window(0).unwrap_err().contains("first"));
        assert!(
            plan.select_step_window(2)
                .unwrap_err()
                .contains("duplicate")
        );
        assert!(
            plan.select_step_window(3)
                .unwrap_err()
                .contains("not the target")
        );
        assert!(
            plan.select_step_window(5)
                .unwrap_err()
                .contains("out of range")
        );
    }

    #[test]
    fn step_probe_reseeds_immediately_before_the_selected_row() {
        let ticks: Vec<_> = (0..4)
            .map(|frame| live(quiet(frame, frame as f32 * 10.0)))
            .collect();
        let plan = Plan::new(ticks, window_ticks(10));

        assert_eq!(
            plan.select_step_window(2).unwrap(),
            Window {
                run_start: 0,
                seed: 1,
                end: 2,
            }
        );
    }

    #[test]
    fn roster_count_change_is_distinct_from_unavailability() {
        let ticks = vec![
            live_multi(0, 0.0, 2, 0b11),
            live_multi(1, 10.0, 1, 0b1),
            live_multi(2, 20.0, 2, 0b11),
        ];
        let plan = Plan::new(ticks, window_ticks(10));

        assert_eq!(count(&plan, "roster_change"), 2);
        assert_eq!(count(&plan, "unavailable"), 0);
        assert_eq!(plan.scored_steps(), 0);
        assert_invariant(&plan, 3);
        assert_window_coverage(&plan);
    }

    #[test]
    fn round_changes_exclude_and_the_first_live_row_is_the_seed() {
        let mut inactive = quiet(1, 10.0);
        set_round(&mut inactive, Some(false), 2, 3);
        let mut missing = quiet(3, 30.0);
        set_round(&mut missing, None, 0, 0);
        let ticks = vec![
            live(quiet(0, 0.0)),
            inactive,
            live(quiet(2, 20.0)),
            missing,
            live(quiet(4, 40.0)),
            live(quiet(5, 50.0)),
        ];
        let plan = Plan::new(ticks, window_ticks(10));

        assert_eq!(count(&plan, "round_inactive"), 2);
        assert_eq!(count(&plan, "round_metadata_missing"), 2);
        assert_eq!(plan.scored_steps(), 1);
        assert_eq!(
            plan.windows,
            vec![Window {
                run_start: 4,
                seed: 4,
                end: 5
            }]
        );
        assert_invariant(&plan, 6);
        assert_window_coverage(&plan);
    }

    #[test]
    fn first_kickoff_plan_drops_prefix_and_keeps_source_rows() {
        let seed = kickoff_row(5, true, false, 0b11);
        let ticks = vec![
            kickoff_row(0, true, false, 0b11),
            kickoff_row(1, true, true, 0b11),
            kickoff_row(2, false, true, 0b11),
            quiet(3, 0.0), // No phase metadata during a capture gap.
            kickoff_row(4, true, false, 0b01),
            seed.clone(),
            seed,
            kickoff_row(6, true, false, 0b11),
            kickoff_row(7, true, true, 0b11),
            kickoff_row(8, false, true, 0b11),
            kickoff_row(9, true, false, 0b11),
            kickoff_row(10, true, false, 0b11),
        ];
        let plan = Plan::from_first_kickoff(ticks, window_ticks(10)).unwrap();

        assert_eq!(plan.source_rows, [5, 7, 8, 9, 10, 11]);
        assert!(plan.kickoff_rows().eq([0, 4]));
        assert_eq!(count(&plan, "before_first_kickoff"), 5);
        assert_eq!(count(&plan, "duplicate"), 1);
        assert_eq!(
            plan.select_step_window(7).unwrap(),
            Window {
                run_start: 0,
                seed: 0,
                end: 1
            }
        );
        assert!(
            plan.select_step_window(1)
                .unwrap_err()
                .contains("before the first kickoff")
        );
        assert_invariant(&plan, 12);
        assert_window_coverage(&plan);
    }

    #[test]
    fn first_kickoff_plan_rejects_an_unobserved_or_incomplete_start() {
        let ticks = vec![
            kickoff_row(0, true, false, 0b11),
            kickoff_row(1, false, true, 0b11),
            kickoff_row(2, true, false, 0b01),
            kickoff_row(3, true, true, 0b11),
        ];
        assert!(Plan::from_first_kickoff(ticks, window_ticks(10)).is_err());
    }

    #[test]
    fn windows_cover_every_live_step_at_the_cap() {
        let ticks: Vec<_> = (0..10)
            .map(|frame| live(quiet(frame, frame as f32 * 10.0)))
            .collect();

        for max_steps in [1, 3, 4, 100] {
            let plan = Plan::new(ticks.clone(), window_ticks(max_steps));

            assert_eq!(plan.scored_steps(), 9, "cap {max_steps}");
            for (index, window) in plan.windows.iter().enumerate() {
                assert_eq!(window.run_start, 0, "cap {max_steps}");
                assert!(window.end - window.seed <= max_steps, "cap {max_steps}");
                if index > 0 {
                    assert_eq!(
                        window.seed,
                        plan.windows[index - 1].end,
                        "cap {max_steps} seed"
                    );
                }
            }
            assert_eq!(plan.windows.first().unwrap().seed, 0);
            assert_eq!(plan.windows.last().unwrap().end, 9);
            assert_eq!(
                plan.windows
                    .iter()
                    .map(|window| window.end - window.seed)
                    .sum::<usize>(),
                plan.scored_steps(),
                "cap {max_steps}"
            );
            assert_invariant(&plan, 10);
            assert_window_coverage(&plan);
        }
    }

    #[test]
    fn changed_demo_tag_across_an_unavailable_gap_labels_only_the_reentry() {
        let from = live(quiet(0, 0.0));
        let missing = live_multi(1, 0.0, 1, 0);
        let mut arrived = live(quiet(42, 2000.0));
        arrived.car_records[0].last_demolish_frame = 42;
        let mut next = live(quiet(43, 2000.0));
        next.car_records[0].last_demolish_frame = 42;

        let plan = Plan::new(vec![from, missing, arrived, next], window_ticks(10));

        assert_eq!(count(&plan, "demo/respawn"), 1);
        assert_eq!(count(&plan, "unavailable"), 1);
        assert_eq!(plan.scored_steps(), 1);
        assert_eq!(
            plan.windows,
            [Window {
                run_start: 2,
                seed: 2,
                end: 3
            }]
        );
        assert_invariant(&plan, 4);
    }

    #[test]
    fn persistent_demo_tag_and_contiguous_impact_are_not_respawn_exclusions() {
        let mut tagged = live(quiet(0, 0.0));
        tagged.car_records[0].last_demolish_frame = 42;
        let mut leaving = live_multi(1, 10.0, 1, 0b0);
        leaving.car_records[0].last_demolish_frame = 42;

        let mut returned = live(quiet(2, 20.0));
        returned.car_records[0].last_demolish_frame = 42;
        let persistent = Plan::new(vec![tagged, leaving, returned], window_ticks(10));
        assert_eq!(count(&persistent, "demo/respawn"), 0);
        assert_eq!(count(&persistent, "unavailable"), 2);
        assert_invariant(&persistent, 3);

        let mut impact = live(quiet(1, 10.0));
        impact.car_records[0].last_demolish_frame = 42;
        let contiguous = Plan::new(vec![live(quiet(0, 0.0)), impact], window_ticks(10));
        assert_eq!(count(&contiguous, "demo/respawn"), 0);
        assert_eq!(contiguous.scored_steps(), 1);
        assert_invariant(&contiguous, 2);
        assert_window_coverage(&contiguous);
    }

    #[test]
    fn duplicate_count_reconciles_with_removed_rows() {
        let base = live(quiet(0, 0.0));
        let ticks = vec![
            base.clone(),
            base.clone(),
            base.clone(),
            live(quiet(1, 10.0)),
        ];
        let plan = Plan::new(ticks, window_ticks(10));

        assert_eq!(plan.source_rows, vec![0, 3]);
        assert_eq!(count(&plan, "duplicate"), 2);
        assert_eq!(plan.scored_steps(), 1);
        assert_invariant(&plan, 4);
        assert_eq!(plan.windows.len(), 1);
    }

    #[test]
    fn unavailable_rows_are_not_bridged_by_windows() {
        // Uses the raw no-physics sentinel to confirm that an unusable row
        // stays in the plan and breaks both adjacent transitions.
        let mut guard = quiet(1, 10.0);
        guard.row_flags = ROW_FLAGS_NO_PHYSICS;
        guard.ball_record.physics_frame = NATIVE_FRAME_UNKNOWN;
        let ticks = vec![live(quiet(0, 0.0)), guard, live(quiet(2, 20.0))];
        let plan = Plan::new(ticks, window_ticks(10));

        assert_eq!(plan.ticks.len(), 3);
        assert_eq!(count(&plan, "unavailable"), 2);
        assert_eq!(plan.scored_steps(), 0);
        assert!(plan.windows.is_empty());
        assert_invariant(&plan, 3);
    }

    #[test]
    fn source_rows_survive_a_mixed_plan() {
        let mut repeated = live(quiet(1, 10.0));
        repeated.car_records[0].prev_controls.handbrake = true;
        let ticks = vec![
            live(quiet(0, 0.0)),
            live(quiet(1, 10.0)),
            repeated,
            live_multi(2, 20.0, 1, 0b0),
            live(quiet(3, 30.0)),
            live(quiet(4, 40.0)),
        ];
        let plan = Plan::new(ticks, window_ticks(10));

        assert_eq!(plan.source_rows, vec![0, 1, 3, 4, 5]);
        assert_eq!(count(&plan, "duplicate"), 1);
        assert_eq!(count(&plan, "unavailable"), 2);
        assert_eq!(
            plan.exclusions()
                .map(|(label, _)| label)
                .collect::<Vec<_>>(),
            vec!["duplicate", "unavailable"]
        );
        assert_eq!(plan.scored_steps(), 2);
        assert_invariant(&plan, 6);
        assert_window_coverage(&plan);
    }

    #[test]
    fn empty_and_single_inputs_produce_empty_plans() {
        for len in [0usize, 1] {
            let ticks = (0..len)
                .map(|frame| live(quiet(frame as u32, 0.0)))
                .collect();
            let plan = Plan::new(ticks, window_ticks(10));
            assert_eq!(plan.ticks.len(), len);
            assert_eq!(plan.scored_steps(), 0);
            assert_eq!(plan.exclusions().count(), 0);
            assert!(plan.windows.is_empty());
            assert_invariant(&plan, len);
        }
    }

    #[test]
    fn availability_is_part_of_the_duplicate_identity() {
        let available = live(quiet(0, 0.0));
        let mut unavailable_ball = available.clone();
        unavailable_ball.row_flags &= !ROW_FLAGS_BALL_AVAILABLE;

        let plan = Plan::new(vec![available, unavailable_ball], window_ticks(10));

        assert_eq!(plan.ticks.len(), 2);
        assert_eq!(count(&plan, "duplicate"), 0);
        assert_eq!(count(&plan, "unavailable"), 1);
        assert_eq!(plan.scored_steps(), 0);
        assert_invariant(&plan, 2);
    }

    #[test]
    fn rotation_bits_are_part_of_the_duplicate_identity() {
        let first = live(quiet(0, 0.0));
        let mut opposite = first.clone();
        opposite.car_records[0].phys.rot.rows[0].x = -1.0;
        let plan = Plan::new(vec![first, opposite], window_ticks(10));

        assert_eq!(plan.ticks.len(), 2);
        assert_eq!(count(&plan, "duplicate"), 0);
        assert_eq!(count(&plan, "same_frame_conflict"), 1);
        assert_invariant(&plan, 2);
    }
}
