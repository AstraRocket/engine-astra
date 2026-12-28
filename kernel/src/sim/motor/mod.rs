//! Motors and thrust over a flight: the thrust curve (motor/ThrustCurveMotor), each loaded motor's state
//! (simulation/MotorClusterState and ThrustState), the ignition rules (motor/IgnitionEvent), the motor events
//! BasicEventSimulationEngine.handleEvents queues and handles, the motors' mass at a simulation time
//! (MassCalculator.calculateMotor for a SimulationStatus) and the rocket's (the structure plus the motors, as
//! AbstractRKSimulationStepper.computeAcceleration adds them), the thrust with its air-pressure correction
//! (calculateThrust) and the jet damping coefficient.
//!
//! The front end compiles what is fixed per design (curves, mount placements, stages, the structure) into the model
//! buffer; everything that moves with time is evaluated here.
//!
//! | here                          | OpenRocket                                                        |
//! | ----------------------------- | ----------------------------------------------------------------- |
//! | `Curve`                       | ThrustCurveMotor: getPseudoIndex, getThrust, getTotalMass, getCMx |
//! | `MotorState`                  | MotorClusterState and ThrustState                                 |
//! | `MotorSet::is_activation`     | IgnitionEvent.isActivationEvent                                   |
//! | `MotorSet::for_each_ignition` | handleEvents' ignition check                                      |
//! | `MotorSet::on_*`              | handleEvents' IGNITION, BURNOUT and EJECTION_CHARGE cases         |
//! | `MotorSet::thrust_force`      | AbstractRKSimulationStepper.calculateThrust                       |
//! | `tailoff::Tailoff`            | mmrocket-sim's NozzleTailoff (engine-java's shim)                 |
//! | `MotorSet::motor_mass`        | MassCalculation.calculateMotors and calculateMountData            |
//! | `MotorSet::rocket_mass`       | calculateStructureMass and calculateMotorMass, then RigidBody.add |
//! | `MotorSet::jet_damping`       | AbstractSimulationStepper.computeJetDampingCoefficient            |
//! | `run_timeline`                | the motor events alone, from launch                               |
mod curve;
mod model;
mod set;
mod state;
mod tailoff;
mod timeline;

#[cfg(test)]
mod fixture;

pub use curve::{Curve, mass_expulsion_rate};
pub use model::MotorModel;
pub use set::{MotorSet, Trigger};
pub use state::{MotorState, has_ejection_charge};
pub use timeline::run_timeline;
