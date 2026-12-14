//! The flight's inputs and its answer: the motors, the launch guides, the lookup tables, astra's own rules, the options
//! buffer, and the kernel's answer shaped as the facade's FlightResult; a batch's rows shaped as BatchSummary.
pub mod batch;
pub mod extend;
pub mod guides;
pub mod lookup;
pub mod motor_curve;
pub mod motors;
pub mod observe;
pub mod result;
pub mod rules;
pub mod setup;
