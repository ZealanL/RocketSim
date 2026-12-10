use rocketsim_test::rlpr::tick_record::TickRecord;

use super::{backend::ReplayBackend, rows::reconstruct_handbrake};

/// Restore reconstructed handbrake state at a segment state.
///
/// Use this fallback only for versions v2-v7. Version v8 records the value.
/// Harness only, not physics.
pub fn restore_handbrake_seed<B: ReplayBackend>(
    backend: &mut B,
    ticks: &[TickRecord],
    run_start: usize,
    state_index: usize,
) {
    let Some(state) = ticks.get(state_index) else {
        return;
    };
    for car_idx in 0..state.car_records.len() {
        if let Some(value) = reconstruct_handbrake(ticks, run_start, state_index, car_idx) {
            backend.set_handbrake_value(car_idx, value);
        }
    }
}

/// Whether the jump hold was broken before one recorded state.
///
/// The new jump-sustain latch needs continuous hold since jump start: a
/// release ends the sustain after the minimum ticks and re-pressing never
/// resumes it. RLPR records no release latch, so scan back through the run
/// to the jump start and report whether the button stayed held on every
/// jumping step. At a run boundary, assume unbroken (same approximation as
/// the handbrake seed). Harness only, not physics.
pub fn jump_hold_broken_at(
    ticks: &[TickRecord],
    run_start: usize,
    state_index: usize,
    car_idx: usize,
) -> bool {
    let Some(state) = ticks.get(state_index) else {
        return false;
    };
    let Some(car) = state.car_records.get(car_idx) else {
        return false;
    };
    if !car.is_jumping {
        return false;
    }
    // Walk back over contiguous jumping ticks to the jump start.
    let mut start = state_index;
    while start > run_start
        && ticks[start - 1]
            .car_records
            .get(car_idx)
            .is_some_and(|prev| prev.is_jumping)
    {
        start -= 1;
    }
    // `prev_controls[u]` drove step u-1 -> u: every step since the start
    // step must be held for the hold to be continuous.
    for tick in ticks.iter().take(state_index + 1).skip(start + 1) {
        let held = tick
            .car_records
            .get(car_idx)
            .is_some_and(|tick_car| tick_car.prev_controls.jump);
        if !held {
            return true;
        }
    }
    false
}

/// Restore reconstructed jump-hold continuity after a reset.
///
/// No RLPR version records the release latch. Reconstruct it from control
/// history for restored mid-jump states, and clear it explicitly for
/// restored non-jumping states so stale latch values cannot leak across
/// segment restores. Harness only, not physics.
pub fn restore_jump_hold_continuity<B: ReplayBackend>(
    backend: &mut B,
    ticks: &[TickRecord],
    run_start: usize,
    state_index: usize,
) {
    let Some(state) = ticks.get(state_index) else {
        return;
    };
    for car_idx in 0..state.car_records.len() {
        backend.set_jump_hold_broken(
            car_idx,
            jump_hold_broken_at(ticks, run_start, state_index, car_idx),
        );
    }
}

/// Restore recorded boost latch state after a reset.
///
/// Apply direct recorded state only when the format carries it.
/// Write raw time only when armed. Write zero when disarmed.
/// A stale disarmed time would inflate the next arm and expire the latch early.
/// Older versions keep live-latch evolution: this is a no-op for them.
/// The parser keeps the raw value. This guard is adaptation, not physics.
/// Harness only, not physics.
pub fn restore_recorded_boost_state<B: ReplayBackend>(
    backend: &mut B,
    ticks: &[TickRecord],
    state_index: usize,
    has_boost_state: bool,
) {
    if !has_boost_state {
        return;
    }
    let Some(state) = ticks.get(state_index) else {
        return;
    };
    for (car_idx, car) in state.car_records.iter().enumerate() {
        let time = if car.is_boosting {
            car.boosting_time
        } else {
            0.0
        };
        backend.set_boost_state(car_idx, car.is_boosting, time);
    }
}

/// Restore recorded handbrake integrator state after a reset.
///
/// Apply direct recorded state only when the format carries it.
/// Older versions keep the reconstruction fallback: this is a no-op for them.
/// The backend setter clamps the value. Harness only, not physics.
pub fn restore_recorded_handbrake<B: ReplayBackend>(
    backend: &mut B,
    ticks: &[TickRecord],
    state_index: usize,
    has_handbrake_state: bool,
) {
    if !has_handbrake_state {
        return;
    }
    let Some(state) = ticks.get(state_index) else {
        return;
    };
    for (car_idx, car) in state.car_records.iter().enumerate() {
        backend.set_handbrake_value(car_idx, car.handbrake_val);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::test_support::*;

    #[test]
    fn recorded_boost_state_restores_per_recording() {
        // (is_boosting, boosting_time, supported, row, expected calls)
        let cases: [(bool, f32, bool, usize, Vec<(usize, bool, f32)>); 4] = [
            (true, 0.05, true, 1, vec![(0, true, 0.05)]),
            (false, 5.0, true, 1, vec![(0, false, 0.0)]),
            (true, 0.05, false, 1, vec![]),
            (true, 0.05, true, 99, vec![]),
        ];
        for (is_boosting, boosting_time, supported, row, expected) in cases {
            let mut tick = quiet_tick(1, 10.0);
            tick.car_records[0].is_boosting = is_boosting;
            tick.car_records[0].boosting_time = boosting_time;
            let ticks = vec![quiet_tick(0, 0.0), tick];
            let mut probe = BoostProbe {
                boost_calls: vec![],
            };
            restore_recorded_boost_state(&mut probe, &ticks, row, supported);
            assert_eq!(probe.boost_calls, expected);
        }
    }

    #[test]
    fn recorded_handbrake_restores_per_recording() {
        // (supported, row, expected calls); unsupported and out-of-range
        // rows leave the live value alone.
        let cases: [(bool, usize, Vec<(usize, f32)>); 3] = [
            (true, 1, vec![(0, 0.875)]),
            (false, 1, vec![]),
            (true, 99, vec![]),
        ];
        for (supported, row, expected) in cases {
            let mut tick = quiet_tick(1, 10.0);
            tick.car_records[0].handbrake_val = 0.875;
            let ticks = vec![quiet_tick(0, 0.0), tick];
            let mut probe = HandbrakeProbe {
                brake_calls: vec![],
            };
            restore_recorded_handbrake(&mut probe, &ticks, row, supported);
            assert_eq!(probe.brake_calls, expected);
        }
    }

    #[test]
    fn jump_hold_patterns_report_broken_per_history() {
        // (history, run_start, state row, expected broken). The last pair
        // shares one history: a release before the run start is invisible
        // from the run start but visible from run start 0.
        let boundary = [
            (true, true),
            (true, false),
            (true, true),
            (true, true),
            (true, true),
            (true, true),
        ];
        let cases: [(&[(bool, bool)], usize, usize, bool); 6] = [
            // The jump start tick itself has no prior step to release on.
            (&[(true, true)], 0, 0, false),
            // Press, release on the step into tick 1, re-press.
            (
                &[(true, true), (true, false), (true, true), (true, true)],
                0,
                3,
                true,
            ),
            (
                &[(true, true), (true, true), (true, true), (true, true)],
                0,
                3,
                false,
            ),
            (&[(true, true), (false, false)], 0, 1, false),
            (&boundary, 0, 5, true),
            (&boundary, 3, 5, false),
        ];
        for (history, run_start, state_index, expected) in cases {
            let ticks = jump_history(history);
            assert_eq!(
                jump_hold_broken_at(&ticks, run_start, state_index, 0),
                expected
            );
        }
    }

    #[test]
    fn jump_hold_no_cross_car_bleed() {
        let mut ticks = jump_history(&[(true, true), (true, false), (true, true)]);
        for tick in ticks.iter_mut() {
            let mut peer = tick.car_records[0];
            peer.prev_controls.jump = true;
            tick.car_records.push(peer);
        }
        assert!(jump_hold_broken_at(&ticks, 0, 2, 0));
        assert!(!jump_hold_broken_at(&ticks, 0, 2, 1));
    }
    #[test]
    fn restore_jump_hold_writes_every_car_explicitly() {
        let mut ticks = jump_history(&[(true, true), (true, false), (true, true)]);
        // Second car never jumps: restore must clear it explicitly so stale
        // latch values cannot leak across segment restores.
        for tick in ticks.iter_mut() {
            tick.car_records.push(tick.car_records[0]);
            tick.car_records[1].is_jumping = false;
        }
        let mut backend = LatchProbe { calls: Vec::new() };
        restore_jump_hold_continuity(&mut backend, &ticks, 0, 2);
        assert_eq!(backend.calls, vec![(0, true), (1, false)]);
    }
}
