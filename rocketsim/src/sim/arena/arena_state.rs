use crate::{BallState, BoostPadConfig, BoostPadState, CarInfo, CarState, GameMode, TileStates};

/// Point-in-time snapshot from [`crate::Arena::get_arena_state`].
///
/// `cars` and `boost_pads` are `(info/config, state)` pairs in arena order.
/// Add the cars before you restore pad states. The pad setter drops membership
/// IDs that do not exist yet. `tile_states` is `Some` only in Dropshot.
///
/// Use [`crate::Arena::seed_car_state`] to import the recorded car fields.
/// This snapshot does not include the physics world or internal contact
/// history. Use [`crate::Arena::clone`] for exact continuation.
#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ArenaState {
    pub(crate) game_mode: GameMode,
    pub tick_count: u64,
    pub cars: Vec<(CarInfo, CarState)>,
    pub ball: BallState,
    pub boost_pads: Vec<(BoostPadConfig, BoostPadState)>,
    pub tile_states: Option<TileStates>,
}

impl ArenaState {
    /// Game mode the snapshot was taken in.
    #[must_use]
    pub const fn game_mode(&self) -> GameMode {
        self.game_mode
    }

    /// Empty placeholder (no cars/pads) for a mode; fill via `get_arena_state`.
    #[must_use]
    pub fn new_empty(game_mode: GameMode) -> Self {
        Self {
            game_mode,
            tick_count: 0,
            cars: Vec::new(),
            ball: BallState::default(),
            boost_pads: Vec::new(),
            tile_states: None,
        }
    }

    /// Number of cars in the snapshot.
    #[must_use]
    pub const fn num_cars(&self) -> usize {
        self.cars.len()
    }

    /// Number of boost pads in the snapshot.
    #[must_use]
    pub const fn num_boost_pads(&self) -> usize {
        self.boost_pads.len()
    }
}
