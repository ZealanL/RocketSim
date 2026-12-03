use std::{fmt, iter};

use rocketsim::PhysState;
use rocketsim_test::rlpr::{cpp_records::PhysRecord, tick_record::TickRecord};

const FIELDS: [&str; 18] = [
    "pos.x",
    "pos.y",
    "pos.z",
    "vel.x",
    "vel.y",
    "vel.z",
    "ang_vel.x",
    "ang_vel.y",
    "ang_vel.z",
    "rot.forward.x",
    "rot.forward.y",
    "rot.forward.z",
    "rot.right.x",
    "rot.right.y",
    "rot.right.z",
    "rot.up.x",
    "rot.up.y",
    "rot.up.z",
];

pub fn recorded_bits(record: &PhysRecord) -> [u32; 18] {
    [
        record.pos,
        record.lin_vel,
        record.ang_vel,
        record.rot.forward(),
        record.rot.right(),
        record.rot.up(),
    ]
    .map(|v| [v.x.to_bits(), v.y.to_bits(), v.z.to_bits()])
    .as_flattened()
    .try_into()
    .unwrap()
}

fn simulated_bits(phys: &PhysState) -> [u32; 18] {
    [
        phys.pos,
        phys.vel,
        phys.ang_vel,
        phys.rot_mat.x_axis,
        phys.rot_mat.y_axis,
        phys.rot_mat.z_axis,
    ]
    .map(|v| v.to_array().map(f32::to_bits))
    .as_flattened()
    .try_into()
    .unwrap()
}

/// Match the recorded and simulated motion bits for one body.
pub fn motion_matches(recorded: &PhysRecord, simulated: &PhysState) -> bool {
    recorded_bits(recorded) == simulated_bits(simulated)
}

/// One motion field that differs between the recorded target and the
/// simulated body.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MotionFieldDiff {
    /// Field name in [`FIELDS`] order.
    pub field: &'static str,
    /// Recorded `f32` bits.
    pub recorded: u32,
    /// Simulated `f32` bits.
    pub simulated: u32,
}

impl MotionFieldDiff {
    /// Recorded value.
    #[must_use]
    pub fn recorded_value(self) -> f32 {
        f32::from_bits(self.recorded)
    }

    /// Simulated value.
    #[must_use]
    pub fn simulated_value(self) -> f32 {
        f32::from_bits(self.simulated)
    }
}

/// Every differing motion field for one recorded body.
///
/// The fields follow [`FIELDS`] order. The caller prints the values and bits.
/// This helper never normalizes or tolerates a difference.
#[must_use]
pub fn motion_field_diffs(truth: &PhysRecord, simulated: &PhysState) -> Vec<MotionFieldDiff> {
    let recorded = recorded_bits(truth);
    let simulated = simulated_bits(simulated);
    FIELDS
        .iter()
        .copied()
        .zip(recorded)
        .zip(simulated)
        .filter_map(|((field, recorded), simulated)| {
            (recorded != simulated).then_some(MotionFieldDiff {
                field,
                recorded,
                simulated,
            })
        })
        .collect()
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Count {
    pub exact: usize,
    pub total: usize,
}

impl Count {
    fn add_sample(&mut self, exact: bool) {
        self.total += 1;
        self.exact += usize::from(exact);
    }

    pub fn merge(&mut self, other: Self) {
        self.exact += other.exact;
        self.total += other.total;
    }
}

impl fmt::Display for Count {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.total == 0 {
            return f.write_str("n/a (0 samples)");
        }
        let percent = 100.0 * self.exact as f64 / self.total as f64;
        write!(f, "{}/{} ({percent:.4}%)", self.exact, self.total)
    }
}

#[derive(Debug)]
struct Mismatch {
    row: usize,
    native_frame: u32,
    car_slot: Option<usize>,
    field: &'static str,
    expected: u32,
    actual: u32,
}

impl fmt::Display for Mismatch {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "row {} (native frame {}), ", self.row, self.native_frame)?;
        match self.car_slot {
            Some(slot) => write!(f, "car {slot}")?,
            None => f.write_str("ball")?,
        }
        write!(
            f,
            ".{}: expected 0x{:08x}, got 0x{:08x}",
            self.field, self.expected, self.actual
        )
    }
}

#[derive(Debug, Default)]
pub struct Score {
    pub frames: Count,
    pub cars: Count,
    pub ball: Count,
    // Position, linear velocity, angular velocity, rotation. Each sample is one body.
    groups: [Count; 4],
    first: [Option<Mismatch>; 2],
    pub non_finite_bodies: usize,
}

impl Score {
    pub fn record(
        &mut self,
        row: usize,
        target: &TickRecord,
        simulated: &[PhysState],
    ) -> Result<(), String> {
        let car_count = target.car_records.len();
        if simulated.len() != car_count + 1 {
            return Err(format!(
                "row {row}: expected {} simulated bodies, got {}",
                car_count + 1,
                simulated.len()
            ));
        }
        let recorded = target
            .car_records
            .iter()
            .map(|car| &car.phys)
            .chain(iter::once(&target.ball_record));
        let mut frame_exact = true;
        for (index, (truth, sim)) in recorded.zip(simulated).enumerate() {
            let expected = recorded_bits(truth);
            let actual = simulated_bits(sim);
            let mut body_exact = true;
            for ((group, expected), actual) in self
                .groups
                .iter_mut()
                .zip([
                    &expected[..3],
                    &expected[3..6],
                    &expected[6..9],
                    &expected[9..],
                ])
                .zip([&actual[..3], &actual[3..6], &actual[6..9], &actual[9..]])
            {
                let exact = expected == actual;
                group.add_sample(exact);
                body_exact &= exact;
            }
            let car_slot = (index < car_count).then_some(index);
            let first = &mut self.first[usize::from(car_slot.is_none())];
            if !body_exact && first.is_none() {
                let field = expected
                    .iter()
                    .zip(actual)
                    .position(|(&a, b)| a != b)
                    .unwrap();
                *first = Some(Mismatch {
                    row,
                    native_frame: truth.physics_frame,
                    car_slot,
                    field: FIELDS[field],
                    expected: expected[field],
                    actual: actual[field],
                });
            }
            if car_slot.is_some() {
                self.cars.add_sample(body_exact);
            } else {
                self.ball.add_sample(body_exact);
            }
            self.non_finite_bodies +=
                usize::from(actual.iter().any(|&b| !f32::from_bits(b).is_finite()));
            frame_exact &= body_exact;
        }
        self.frames.add_sample(frame_exact);
        Ok(())
    }

    pub fn first_mismatches(&self) -> impl Iterator<Item = impl fmt::Display + '_> {
        self.first.iter().flatten()
    }
}

impl fmt::Display for Score {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "frames {}; car-ticks {}; ball-ticks {}",
            self.frames, self.cars, self.ball
        )
    }
}

impl Score {
    pub fn field_counts(&self) -> impl fmt::Display + '_ {
        struct Fields<'a>(&'a [Count; 4]);
        impl fmt::Display for Fields<'_> {
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                let [p, v, a, r] = self.0;
                write!(f, "pos {p}; vel {v}; ang_vel {a}; rot {r}")
            }
        }
        Fields(&self.groups)
    }
}

#[cfg(test)]
mod tests {
    use glam::{Mat3A, Vec3A};

    use super::*;
    use crate::common::restore_test_tick;

    #[test]
    fn raw_bits_include_signed_zero_and_every_rotation_column() {
        let mut tick = restore_test_tick(23, Vec3A::ZERO, Vec3A::Z);
        tick.car_records[0].phys.rot.rows[0].y = -0.0;
        let car = PhysState::from(tick.car_records[0].phys);
        let ball = PhysState::from(tick.ball_record);
        let mut score = Score::default();
        score.record(45, &tick, &[car, ball]).unwrap();
        assert_eq!(score.frames, Count { exact: 1, total: 1 });

        let mut changed = car;
        changed.rot_mat = Mat3A::IDENTITY;
        score.record(46, &tick, &[changed, ball]).unwrap();
        assert_eq!(score.frames, Count { exact: 1, total: 2 });
        assert_eq!(score.cars, Count { exact: 1, total: 2 });
        assert_eq!(score.ball, Count { exact: 2, total: 2 });
        assert_eq!(
            score.first_mismatches().next().unwrap().to_string(),
            "row 46 (native frame 23), car 0.rot.right.x: expected 0x80000000, got 0x00000000"
        );
    }

    #[test]
    fn one_ball_mismatch_fails_the_frame_but_not_the_cars() {
        let mut tick = restore_test_tick(3, Vec3A::ZERO, Vec3A::Z);
        tick.car_records.push(tick.car_records[0]);
        let car = PhysState::from(tick.car_records[0].phys);
        let mut ball = PhysState::from(tick.ball_record);
        ball.ang_vel.z = 1.0;
        let mut score = Score::default();
        score.record(2, &tick, &[car, car, ball]).unwrap();
        assert_eq!(score.frames, Count { exact: 0, total: 1 });
        assert_eq!(score.cars, Count { exact: 2, total: 2 });
        assert_eq!(score.ball, Count { exact: 0, total: 1 });
        assert!(score.record(2, &tick, &[car, ball]).is_err());
        assert_eq!(score.frames.total, 1);
    }
}
