//! Optional bot-facing observations.
//!
//! The `rlbot` crate feature enables this module. The module adds no
//! dependencies and does not change the physics path.
//!
//! Use `rocketsim = { version = "0.4", default-features = false }` to omit the
//! module. Cargo combines features across dependencies. A build that must omit
//! this module needs `default-features = false` on every dependency that
//! enables `rlbot`.
//!
//! The observation code reads [`crate::CarState`]. It does not add fields to
//! [`crate::Arena`] or [`crate::CarState`]. It does not run inside
//! [`crate::Arena::step_tick`].

pub mod v5;
