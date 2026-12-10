use rlbot::flat::{BallInfo, GamePacket, MatchPhase, TileDamageLevel};
use rocketsim::{Arena, DropshotInfo, TileDamageState, TileStates, consts::dropshot};

use crate::EnrichmentError;

const TILE_COUNT: usize = 2 * dropshot::NUM_TILES_PER_TEAM;

fn tile_states_from_rlbot(
    tiles: &[TileDamageLevel],
) -> Result<Option<TileStates>, EnrichmentError> {
    if tiles.is_empty() {
        return Ok(None);
    }
    if tiles.len() != TILE_COUNT {
        return Err(EnrichmentError::DropshotTileCount {
            actual: tiles.len(),
            expected: TILE_COUNT,
        });
    }

    let mut states = TileStates::DEFAULT;
    let [blue, orange] = &mut states.states;
    // RLBot sorts by Y, then X. RocketSim indexes Orange in that order and
    // rotates the same tile positions 180 degrees for Blue.
    for (state, level) in blue.iter_mut().rev().chain(orange).zip(tiles) {
        *state = match level {
            TileDamageLevel::Start => TileDamageState::Full,
            TileDamageLevel::Damaged => TileDamageState::Damaged,
            TileDamageLevel::Broken => TileDamageState::Broken,
        };
    }
    Ok(Some(states))
}

pub(crate) struct DropshotUpdate {
    tiles: Option<TileStates>,
    charge: Option<u8>,
    touch: Option<(f32, i8)>,
}

impl DropshotUpdate {
    pub(crate) fn new(
        packet: &GamePacket,
        ball: Option<&BallInfo>,
    ) -> Result<Self, EnrichmentError> {
        let charge = match ball.map(|ball| ball.charge_level) {
            None | Some(-1) => None,
            Some(level @ 0..=2) => Some(level as u8 + 1),
            Some(level) => return Err(EnrichmentError::DropshotCharge { level }),
        };
        let touch = packet
            .players
            .iter()
            .filter_map(|player| {
                let touch = player.latest_touch.as_deref()?;
                (touch.ball_index == 0 && touch.game_seconds.is_finite())
                    .then_some((touch.game_seconds, if player.team == 0 { 1 } else { -1 }))
            })
            .reduce(|a, b| {
                if a.0 > b.0 {
                    a
                } else if a.0 < b.0 || a.1 == b.1 {
                    b
                } else {
                    // The packet does not order simultaneous touches by opposing teams.
                    (a.0, 0)
                }
            });
        Ok(Self {
            tiles: tile_states_from_rlbot(&packet.tiles)?,
            charge,
            touch,
        })
    }
}

#[derive(Default)]
pub(crate) struct DropshotHistory {
    last_tiles: Option<TileStates>,
    last_touch: Option<f32>,
}

impl DropshotHistory {
    pub(crate) fn apply(
        &mut self,
        arena: &mut Arena,
        update: DropshotUpdate,
        before_probe: DropshotInfo,
        phase: MatchPhase,
    ) -> DropshotInfo {
        let compared_tiles = self.last_tiles.zip(update.tiles);
        let damaged_tiles = compared_tiles.is_some_and(|(previous, current)| {
            previous
                .states
                .iter()
                .flatten()
                .zip(current.states.iter().flatten())
                .any(|(previous, current)| current > previous)
        });
        self.last_tiles = update.tiles;
        if let Some(tiles) = update.tiles
            && arena.get_tile_states() != &tiles
        {
            arena.set_tile_states(tiles);
        }

        let new_touch = update
            .touch
            .filter(|(time, _)| self.last_touch.is_none_or(|last| *time > last));
        if let Some((time, _)) = new_touch {
            self.last_touch = Some(time);
        }

        let mut info = arena.get_ball_state().ds_info;
        if matches!(phase, MatchPhase::Countdown | MatchPhase::Kickoff) {
            info = DropshotInfo::DEFAULT;
        } else if damaged_tiles
            || update
                .charge
                .is_some_and(|charge| charge < before_probe.charge_level)
        {
            // Damage consumes the hit. A repeated latest-touch value must not arm it again.
            info.charge_level = DropshotInfo::DEFAULT.charge_level;
            info.accumulated_hit_force = 0.0;
            info.y_target_dir = 0;
            info.last_damage_tick = Some(arena.tick_count().saturating_sub(1));
        } else {
            if compared_tiles.is_some() && info.last_damage_tick != before_probe.last_damage_tick {
                // The probe predicted damage that the packet did not report.
                info = before_probe;
            }
            if let Some((_, target)) = new_touch {
                info.y_target_dir = target;
            }
        }
        if let Some(charge) = update.charge {
            // The packet gives a charge level, not the force within that level.
            if info.charge_level != charge {
                info.accumulated_hit_force = match charge {
                    2 => dropshot::MIN_ABSORBED_FORCE_FOR_CHARGE,
                    3 => dropshot::MIN_ABSORBED_FORCE_FOR_SUPERCHARGE,
                    _ => 0.0,
                };
            }
            info.charge_level = charge;
        }
        info
    }
}
