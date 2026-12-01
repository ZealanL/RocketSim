//! Shared helpers for the RLPR v3 and v2 backends.
//!
//! The backends implement [`ReplayBackend`]. Each backend steps all available
//! cars in one arena. The shared modules provide body presets, recorded-state
//! validation, row grouping, gating inference, and restore helpers.
//!
//! The exact replay CLI uses [`validation`], [`rows`] constants, and the
//! capture and restore helpers. The stress examples use the same restore
//! helpers and backend trait.

pub mod validation;

mod backend;
mod body;
mod gating;
mod restore;
mod rows;

#[cfg(test)]
mod test_support;

// The metric and stress examples use different parts of this shared module.
#[cfg(test)]
pub use test_support::restore_test_tick;

#[allow(unused_imports)]
pub use self::{backend::*, body::*, gating::*, restore::*, rows::*};
