//! Validate available replay state before simulator conversion.

use glam::Vec3A;
use rocketsim_test::rlpr::{
    cpp_records::{PhysRecord, VecRecord},
    tick_record::TickRecord,
};

/// Reject invalid recorded state with its row, native frame, and car slot.
///
/// Unavailable bodies contain placeholders. Do not validate those placeholders.
/// Do not repair rotations or remove invalid rows from the score denominator.
/// The rotation checks include the checks made by `PhysRecord::into`.
/// The determinant check also rejects a reflected basis.
pub fn validate_recorded_state(ticks: &[TickRecord]) -> Result<(), String> {
    for (row, tick) in ticks.iter().enumerate() {
        if !tick.has_physics() {
            continue;
        }
        if tick.ball_available() {
            validate_body(&tick.ball_record)
                .map_err(|error| body_error(row, "ball", &tick.ball_record, error))?;
        }
        for (slot, car) in tick.car_records.iter().enumerate() {
            if !car.is_available() {
                continue;
            }
            let validate = || -> Result<(), String> {
                validate_body(&car.phys)?;
                for (name, value) in [
                    ("throttle", car.prev_controls.throttle),
                    ("steer", car.prev_controls.steer),
                    ("pitch", car.prev_controls.pitch),
                    ("yaw", car.prev_controls.yaw),
                    ("roll", car.prev_controls.roll),
                    ("jump time", car.jump_time),
                    ("flip time", car.flip_time),
                    ("boost amount", car.boost_amount),
                    ("boosting time", car.boosting_time),
                    ("handbrake value", car.handbrake_val),
                ] {
                    if !value.is_finite() {
                        return Err(format!("{name} is not finite"));
                    }
                }
                if !vector_is_finite(car.flip_rel_torque) {
                    return Err("flip relative torque is not finite".to_string());
                }
                Ok(())
            };
            validate()
                .map_err(|error| body_error(row, &format!("car slot {slot}"), &car.phys, error))?;
        }
    }
    validate_v12_body_state(ticks)
}

fn body_error(row: usize, body: &str, phys: &PhysRecord, error: String) -> String {
    format!(
        "RLPR row {row} {body} native frame {}: {error}",
        phys.physics_frame
    )
}

fn vector_is_finite(vector: VecRecord) -> bool {
    vector.x.is_finite() && vector.y.is_finite() && vector.z.is_finite()
}

/// Validate recorded v12 body state before replay.
///
/// The native body setters return errors. Check the applied fields here so
/// a bad recording fails before the replay starts a tick. Activation values
/// other than 1, 2, and 3 are rejected. Do not replace them with a default.
pub fn validate_v12_body_state(ticks: &[TickRecord]) -> Result<(), String> {
    for (row, tick) in ticks.iter().enumerate() {
        let Some(ext) = &tick.replay_state else {
            continue;
        };
        for (slot, car) in ext.cars.iter().enumerate() {
            if let Some(rows) = car.inv_inertia_world
                && !matrix_is_finite(rows)
            {
                return Err(format!(
                    "RLPR v12 row {row} car slot {slot}: inverse inertia tensor is not finite"
                ));
            }
        }
        let Some(ball) = &ext.ball else {
            continue;
        };
        if let Some(rows) = ball.inv_inertia_world
            && !matrix_is_finite(rows)
        {
            return Err(format!(
                "RLPR v12 row {row} ball: inverse inertia tensor is not finite"
            ));
        }
        if let Some(rows) = ball.interp_basis
            && !matrix_is_finite(rows)
        {
            return Err(format!(
                "RLPR v12 row {row} ball: interpolation basis is not finite"
            ));
        }
        if let Some(value) = ball.activation_state
            && !matches!(value, 1..=3)
        {
            return Err(format!(
                "RLPR v12 row {row} ball: unsupported activation state {value}; expected 1, 2, or 3"
            ));
        }
        for (name, value) in [
            ("deactivation time", ball.deactivation_time_s),
            ("linear sleeping threshold", ball.linear_sleeping_threshold),
            (
                "angular sleeping threshold",
                ball.angular_sleeping_threshold,
            ),
        ] {
            if let Some(value) = value {
                if !value.is_finite() {
                    return Err(format!("RLPR v12 row {row} ball: {name} is not finite"));
                }
                if value < 0.0 {
                    return Err(format!("RLPR v12 row {row} ball: {name} is negative"));
                }
            }
        }
    }
    Ok(())
}

fn matrix_is_finite(rows: [[f32; 3]; 3]) -> bool {
    rows.iter().flatten().all(|value| value.is_finite())
}

fn validate_body(phys: &PhysRecord) -> Result<(), String> {
    for (name, vector) in [
        ("position", phys.pos),
        ("linear velocity", phys.lin_vel),
        ("angular velocity", phys.ang_vel),
    ] {
        if !vector_is_finite(vector) {
            return Err(format!("{name} is not finite"));
        }
    }
    let rows = phys.rot.rows;
    if !rows.iter().all(|&row| vector_is_finite(row)) {
        return Err("rotation is not finite".to_string());
    }
    for i in 0..3 {
        if (1.0 - rows[i].length()).abs() >= 1e-6 {
            return Err(format!("rotation row {i} is not a unit vector"));
        }
        if Vec3A::dot(rows[i].into(), rows[(i + 1) % 3].into()).abs() >= 1e-6 {
            return Err(format!(
                "rotation rows {i} and {} are not orthogonal",
                (i + 1) % 3
            ));
        }
    }
    let [x, y, z] = rows.map(Vec3A::from);
    if x.cross(y).dot(z) <= 0.0 {
        return Err("rotation is not right-handed".to_string());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use rocketsim_test::rlpr::{BallExt, CarExt, RowExt};

    use super::*;
    use crate::common::test_support::{quiet_tick, vec};

    #[test]
    fn recording_validation_rejects_invalid_available_state_with_context() {
        let good = quiet_tick(42, 0.0);
        assert_eq!(validate_recorded_state(std::slice::from_ref(&good)), Ok(()));
        let mut cases = Vec::new();
        let mut tick = good.clone();
        tick.ball_record.pos.x = f32::NAN;
        cases.push((tick, "ball native frame 42: position is not finite"));
        let mut tick = good.clone();
        tick.car_records[0].phys.lin_vel.y = f32::INFINITY;
        cases.push((
            tick,
            "car slot 0 native frame 42: linear velocity is not finite",
        ));
        let mut tick = good.clone();
        tick.car_records[0].phys.rot.rows[0].x = 2.0;
        cases.push((tick, "rotation row 0 is not a unit vector"));
        let mut tick = good.clone();
        tick.car_records[0].phys.rot.rows[0].x = -1.0;
        cases.push((tick, "rotation is not right-handed"));
        let mut tick = good.clone();
        tick.car_records[0].prev_controls.throttle = f32::NAN;
        cases.push((tick, "throttle is not finite"));
        for (tick, expected) in cases {
            let error = validate_recorded_state(&[good.clone(), tick]).unwrap_err();
            assert!(error.contains("RLPR row 1"), "{error}");
            assert!(error.contains(expected), "{error}");
        }
    }

    #[test]
    fn recording_validation_ignores_unavailable_placeholders() {
        let mut tick = quiet_tick(42, 0.0);
        tick.car_records[0].physics_available = 0;
        tick.car_records[0].phys.rot.rows = [vec(0.0, 0.0, 0.0); 3];
        tick.car_records[0].phys.pos.x = f32::NAN;
        tick.ball_record.pos.x = f32::NAN;
        tick.row_flags &= !rocketsim_test::rlpr::ROW_FLAGS_BALL_AVAILABLE;
        assert_eq!(validate_recorded_state(&[tick]), Ok(()));
    }

    fn ball_ext_tick(ball: BallExt) -> TickRecord {
        let mut tick = quiet_tick(0, 0.0);
        tick.replay_state = Some(RowExt {
            version: 1,
            group_mask: 1 << 1,
            ball: Some(ball),
            ..RowExt::default()
        });
        tick
    }

    #[test]
    fn v12_validation_accepts_valid_and_rejects_invalid_body_state() {
        let valid = ball_ext_tick(BallExt {
            inv_inertia_world: Some([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]),
            interp_basis: Some([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]),
            activation_state: Some(2),
            deactivation_time_s: Some(1.0),
            linear_sleeping_threshold: Some(0.8),
            angular_sleeping_threshold: Some(1.0),
            ..BallExt::default()
        });
        assert_eq!(validate_v12_body_state(&[valid]), Ok(()));

        let mut nan_car = quiet_tick(0, 0.0);
        nan_car.replay_state = Some(RowExt {
            version: 1,
            group_mask: 1,
            cars: vec![CarExt {
                inv_inertia_world: Some([[f32::NAN, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]),
                ..CarExt::default()
            }],
            ..RowExt::default()
        });
        let cases = [
            (
                ball_ext_tick(BallExt {
                    activation_state: Some(4),
                    ..BallExt::default()
                }),
                "unsupported activation state 4",
            ),
            (
                ball_ext_tick(BallExt {
                    deactivation_time_s: Some(-0.1),
                    ..BallExt::default()
                }),
                "deactivation time is negative",
            ),
            (
                ball_ext_tick(BallExt {
                    interp_basis: Some([[f32::INFINITY; 3]; 3]),
                    ..BallExt::default()
                }),
                "interpolation basis is not finite",
            ),
            (
                ball_ext_tick(BallExt {
                    inv_inertia_world: Some([[f32::NAN; 3]; 3]),
                    ..BallExt::default()
                }),
                "inverse inertia tensor is not finite",
            ),
            (nan_car, "inverse inertia tensor is not finite"),
        ];
        for (tick, expected) in cases {
            let error = validate_v12_body_state(&[tick]).unwrap_err();
            assert!(error.contains(expected), "{error}");
        }
    }
}
