//! Scalar math for the physics core.
//!
//! These routines keep a fixed operation order for the operations that affect
//! physics results.

pub(crate) use super::ucrt_math::{
    cosf, sinf, ucrt_acosf as acosf, ucrt_atan2f as atan2f, ucrt_powf as powf,
};
