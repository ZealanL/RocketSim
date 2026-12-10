use rocketsim::{ArenaState, GameMode, Team};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct DropshotBall {
    pub charge: u8,
    pub team: Option<Team>,
}

impl DropshotBall {
    pub fn from_state(state: &ArenaState) -> Option<Self> {
        if state.game_mode() != GameMode::Dropshot {
            return None;
        }
        let info = &state.ball.ds_info;
        // The damage target is on the opposite side from the last touch.
        let team = match info.y_target_dir {
            1 => Some(Team::Blue),
            -1 => Some(Team::Orange),
            _ => None,
        };
        Some(Self {
            charge: match info.charge_level {
                2 | 3 => info.charge_level,
                _ => 1,
            },
            team,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn visual_state_uses_the_team_opposite_the_damage_target() {
        for (mode, target, charge, expected) in [
            (GameMode::Soccar, 1, 3, None),
            (GameMode::Dropshot, 0, 1, Some((1, None))),
            (GameMode::Dropshot, 1, 3, Some((3, Some(Team::Blue)))),
            (GameMode::Dropshot, -1, 2, Some((2, Some(Team::Orange)))),
        ] {
            let mut state = ArenaState::new_empty(mode);
            state.ball.ds_info.y_target_dir = target;
            state.ball.ds_info.charge_level = charge;
            assert_eq!(
                DropshotBall::from_state(&state).map(|ball| (ball.charge, ball.team)),
                expected
            );
        }
    }
}
