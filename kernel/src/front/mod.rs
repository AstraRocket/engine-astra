//! The design front end: the component tree, the mass model and the design session, every operation in OpenRocket's
//! order. engine-java is the reference: tests/java_goldens.rs
//! replays engine-java's recorded calls against this module and holds every figure to 1e-12 relative.
// `!(a > b)` is kept where OpenRocket writes it: it is also true for NaN, which the Java relies on.
#![allow(clippy::neg_cmp_op_on_partial_ord)]
pub mod aero;
pub mod assemblies;
pub mod attachments;
pub mod body;
pub mod crmath;
pub mod design;
pub mod expressions;
pub mod external;
pub mod factory;
pub mod fins;
pub mod mass_calc;
pub mod mass_objects;
pub mod math;
pub mod motor;
pub mod rings;
pub mod sim;
pub mod text;
pub mod tree;
