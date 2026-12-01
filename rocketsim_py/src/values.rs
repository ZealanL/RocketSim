//! Native defaults and presets for the Python value objects.
//!
//! The Python module `rocketsim._types` keeps the public value classes. It
//! asks this module for stock values so the Python code does not copy physics
//! constants. Every value crosses the boundary in the human-readable serde
//! shape. The Python classes use the same shape for `_from_native` and
//! `to_native`.

use pyo3::{prelude::*, types::PyDict};
use rocketsim::{
    ArenaConfig, ArenaState, BallState, BoostPadConfig, BoostPadState, CarBodyConfig,
    CarBodyPreset, CarControls, CarCore, CarInfo, CarState, CarTuning, DropshotInfo, GameMode,
    HeatseekerInfo, MutatorConfig, RaycastHitInfo, RaycastQuery, TileStates, Vec3A,
};

use crate::convert::{from_py, to_py};

/// Return the stock body config for a named preset.
fn body_config(preset: CarBodyPreset) -> CarBodyConfig {
    // `CarBodyPreset` is non-exhaustive. The wildcard keeps this code valid
    // when the crate adds a preset before this binding does.
    match preset {
        CarBodyPreset::Octane => CarBodyConfig::OCTANE,
        CarBodyPreset::Dominus => CarBodyConfig::DOMINUS,
        CarBodyPreset::Plank => CarBodyConfig::PLANK,
        CarBodyPreset::Breakout => CarBodyConfig::BREAKOUT,
        CarBodyPreset::Hybrid => CarBodyConfig::HYBRID,
        CarBodyPreset::Merc => CarBodyConfig::MERC,
        CarBodyPreset::Psyclops => CarBodyConfig::PSYCLOPS,
        _ => CarBodyConfig::OCTANE,
    }
}

/// Build the `{preset name: config}` mapping used by the Python class.
fn body_presets(py: Python<'_>) -> PyResult<Bound<'_, PyAny>> {
    let presets = PyDict::new(py);
    for preset in CarBodyPreset::ALL {
        let name = to_py(py, &preset)?;
        let config = to_py(py, &body_config(preset))?;
        presets.set_item(name, config)?;
    }
    Ok(presets.into_any())
}

/// Stock values for the public Python value classes.
///
/// The result is a mapping. Each item uses the same serde shape that the
/// Rust types use. The Python module converts the items one time at import.
#[pyfunction]
fn _value_defaults(py: Python<'_>) -> PyResult<Bound<'_, PyAny>> {
    let defaults = PyDict::new(py);

    defaults.set_item("car_controls", to_py(py, &CarControls::DEFAULT)?)?;
    defaults.set_item("car_tuning", to_py(py, &CarTuning::DEFAULT)?)?;
    defaults.set_item("car_core", to_py(py, &CarCore::DEFAULT)?)?;
    defaults.set_item("car_state", to_py(py, &CarState::DEFAULT)?)?;
    defaults.set_item("car_info", to_py(py, &CarInfo::default())?)?;

    defaults.set_item("phys_state", to_py(py, &CarCore::DEFAULT.phys)?)?;
    defaults.set_item("heatseeker_info", to_py(py, &HeatseekerInfo::DEFAULT)?)?;
    defaults.set_item("dropshot_info", to_py(py, &DropshotInfo::DEFAULT)?)?;
    defaults.set_item("ball_state", to_py(py, &BallState::DEFAULT)?)?;

    defaults.set_item("boost_pad_config", to_py(py, &BoostPadConfig::default())?)?;
    defaults.set_item("boost_pad_state", to_py(py, &BoostPadState::DEFAULT)?)?;
    defaults.set_item("tile_states", to_py(py, &TileStates::DEFAULT)?)?;

    defaults.set_item("arena_config", to_py(py, &ArenaConfig::DEFAULT)?)?;
    defaults.set_item("mutator_config", to_py(py, &MutatorConfig::default())?)?;
    defaults.set_item(
        "arena_state",
        to_py(py, &ArenaState::new_empty(GameMode::Soccar))?,
    )?;

    defaults.set_item(
        "raycast_query",
        to_py(
            py,
            &RaycastQuery {
                from: Vec3A::ZERO,
                to: Vec3A::ZERO,
                include_dynamics: false,
            },
        )?,
    )?;
    defaults.set_item("raycast_hit_info", to_py(py, &RaycastHitInfo::default())?)?;

    defaults.set_item("car_body_presets", body_presets(py)?)?;

    Ok(defaults.into_any())
}

/// Return the mode-specific arena and mutator defaults.
///
/// The `game_mode` argument uses the Rust serde spelling, for example
/// `"Soccar"` or `"Heatseeker"`.
#[pyfunction]
fn _value_mode_defaults<'py>(
    py: Python<'py>,
    game_mode: &Bound<'_, PyAny>,
) -> PyResult<Bound<'py, PyAny>> {
    let game_mode: GameMode = from_py(game_mode)?;
    let defaults = PyDict::new(py);
    defaults.set_item("arena_config", to_py(py, &ArenaConfig::new(game_mode))?)?;
    defaults.set_item("mutator_config", to_py(py, &MutatorConfig::new(game_mode))?)?;
    Ok(defaults.into_any())
}

/// Return the stock car body configs in preset order.
///
/// Keys use the Rust preset spelling. The Python class also reads them from
/// `_value_defaults()["car_body_presets"]`.
#[pyfunction]
fn _value_car_body_presets(py: Python<'_>) -> PyResult<Bound<'_, PyAny>> {
    body_presets(py)
}

/// Register the private default-value helpers on the native module.
pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(_value_defaults, m)?)?;
    m.add_function(wrap_pyfunction!(_value_mode_defaults, m)?)?;
    m.add_function(wrap_pyfunction!(_value_car_body_presets, m)?)?;
    Ok(())
}
