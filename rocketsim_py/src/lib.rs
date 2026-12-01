use pyo3::prelude::*;

mod arena;
mod convert;
mod debug;
mod physics;
mod values;
mod vis;

#[pymodule(gil_used = false)]
fn _native(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add("__version__", env!("CARGO_PKG_VERSION"))?;
    m.add("TICK_RATE", rocketsim::consts::TICK_RATE)?;
    m.add("TICK_TIME", rocketsim::consts::TICK_TIME)?;
    m.add("BT_TO_UU", rocketsim::consts::BT_TO_UU)?;
    m.add("UU_TO_BT", rocketsim::consts::UU_TO_BT)?;
    m.add("GRAVITY_Z", rocketsim::consts::GRAVITY_Z)?;
    arena::register(m)?;
    debug::register(m)?;
    physics::register(m)?;
    values::register(m)?;
    vis::register(m)?;
    Ok(())
}
