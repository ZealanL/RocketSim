//! Spectate-only input gate (pure, no IO).
//!
//! "No inputs" blocks only car driving controls. [`gate`] substitutes an
//! invalid car index and neutral `CarControls`, but keeps action requests.
//! Mutators, custom action presses, and the spectated car are added by the
//! caller and also pass through. Simulations must ignore the invalid car index
//! instead of replacing policy controls with neutral controls. Messages still
//! send every tick. Camera selection does not change.

use rocketsim::CarControls;

/// Gate car driving inputs for one frame.
///
/// Spectate-only mode returns `u32::MAX` as the car index and neutral driving
/// controls, but keeps `buttons` so action requests still reach the
/// simulation. A blocked driving frame keeps the car index and clears both
/// controls and buttons. This releases held inputs when the window loses focus
/// or a menu opens.
pub fn gate(
    spectate_only: bool,
    driving: bool,
    car_index: u32,
    controls: CarControls,
    buttons: u8,
) -> (u32, CarControls, u8) {
    if spectate_only {
        (u32::MAX, CarControls::default(), buttons)
    } else if !driving {
        (car_index, CarControls::default(), 0)
    } else {
        (car_index, controls, buttons)
    }
}

/// One-line overlay `Input:` text for spectate vs driving states.
///
/// Spectate-only always reports spectating (even when the frame would
/// otherwise drive); driving reports the live car; anything else reports
/// the follow-a-car hint. The caller picks the unfocused / free-camera /
/// no-sim lines; this helper covers only the spectate-vs-drive wording.
pub fn status_text(spectate_only: bool, driving: bool, driven_car: u32) -> String {
    if spectate_only {
        format!("Input: spectating car {driven_car} — car controls off")
    } else if driving {
        format!("Input: driving car {driven_car} · live")
    } else {
        "Input: watching — follow a car (1-8) to drive it".to_string()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Full keyboard + gamepad blend: axes off neutral, level inputs set,
    /// every button bit set.
    fn hot_input() -> (CarControls, u8) {
        let controls = CarControls {
            throttle: 1.0,
            steer: -0.5,
            pitch: 0.25,
            yaw: -0.5,
            roll: 1.0,
            jump: true,
            boost: true,
            handbrake: true,
        };
        (controls, 0b111)
    }

    #[test]
    fn gate_table() {
        let (controls, buttons) = hot_input();
        for (spectate_only, driving, input, expected_index, expected_controls, expected_buttons) in [
            (false, true, controls, 1, controls, buttons),
            (
                false,
                true,
                CarControls::default(),
                1,
                CarControls::default(),
                buttons,
            ),
            (false, false, controls, 1, CarControls::default(), 0),
            (
                true,
                true,
                controls,
                u32::MAX,
                CarControls::default(),
                buttons,
            ),
            (
                true,
                false,
                controls,
                u32::MAX,
                CarControls::default(),
                buttons,
            ),
        ] {
            let gated = gate(spectate_only, driving, 1, input, buttons);
            assert_eq!(gated, (expected_index, expected_controls, expected_buttons));
        }
    }
}
