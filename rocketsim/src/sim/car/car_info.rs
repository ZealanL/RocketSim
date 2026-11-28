use crate::{CarBodyConfig, Team};

/// The arena index, team, and body configuration of a car.
///
/// Read it with [`crate::Arena::get_car_info`]. [`crate::Car`] dereferences to
/// this type.
#[derive(Clone, Copy, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct CarInfo {
    /// Position in the arena roster. Indices can change after
    /// [`crate::Arena::remove_car`]. This is not a physics [`crate::physics::BodyId`].
    pub idx: usize,
    /// Team that owns the car.
    pub team: Team,
    /// Physics configuration. Its optional preset is not a vehicle asset ID.
    pub config: CarBodyConfig,
}
