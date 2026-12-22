//! The flight simulation: the environment models, the motors and the mass model
//! that moves with them, the vector and geodetic arithmetic, the event queue, and the flight with its recovery,
//! staging and warnings, and the batch runner that flies many samples of one compiled design for their summaries.
// `!(a > b)` is kept where OpenRocket writes it: it is also true for NaN, which the Java relies on.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub(crate) mod batch;
pub(crate) mod clock;
pub(crate) mod environment;
pub(crate) mod events;
pub mod expressions;
pub mod extension;
pub(crate) mod flight;
pub(crate) mod geodetic;
pub(crate) mod mass;
pub(crate) mod motor;
pub mod observer;
pub(crate) mod rasaero_air;
pub(crate) mod summary;
pub(crate) mod vector;
