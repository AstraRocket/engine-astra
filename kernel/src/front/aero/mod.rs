//! The design's aerodynamics: the geometry each part's calculator precomputes, the geometry check and its warnings, the
//! model buffer the kernel evaluates, and the sweep and table reads over it.
pub mod check;
pub mod compile;
pub mod geometry;
pub mod inline_pods;
#[cfg(test)]
mod mmrocket_forces;
pub mod sweep;
pub mod table;
pub mod units;
pub mod warnings;
