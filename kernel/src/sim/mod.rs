//! The flight simulation (docs/ENGINE_PROPOSAL.md, Phase 4): the environment models, the motors and the mass model
//! that moves with them, the vector and geodetic arithmetic, the event queue, and the flight with its recovery,
//! staging and warnings, and the batch runner that flies many samples of one compiled design for their summaries.
// `!(a > b)` is kept where OpenRocket writes it: it is also true for NaN, which the Java relies on.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod batch;
pub mod clock;
pub mod environment;
pub mod events;
pub mod expressions;
pub mod flight;
pub mod geodetic;
pub mod mass;
pub mod motor;
pub mod summary;
pub mod vector;
