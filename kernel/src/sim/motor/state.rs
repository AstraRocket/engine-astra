//! MotorClusterState and ThrustState: one motor's event times and its state machine.
use crate::aero::math::jmax;
use crate::layout::{THRUST_ARMED, THRUST_DELAYING, THRUST_SPENT, THRUST_THRUSTING};

/// ThrustState.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThrustState {
    Armed,
    Thrusting,
    Delaying,
    Spent,
}

impl ThrustState {
    /// The layout's THRUST_* code.
    pub fn code(self) -> u32 {
        match self {
            ThrustState::Armed => THRUST_ARMED,
            ThrustState::Thrusting => THRUST_THRUSTING,
            ThrustState::Delaying => THRUST_DELAYING,
            ThrustState::Spent => THRUST_SPENT,
        }
    }
}

/// MotorClusterState's state: the event times and the ThrustState.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotorState {
    pub ignition_time: f64,
    pub cutoff_time: f64,
    pub ejection_time: f64,
    pub state: ThrustState,
}

impl Default for MotorState {
    fn default() -> Self {
        Self::new()
    }
}

impl MotorState {
    /// The constructor's reset: every event in the future, armed.
    pub fn new() -> Self {
        Self {
            ignition_time: f64::INFINITY,
            cutoff_time: f64::INFINITY,
            ejection_time: f64::INFINITY,
            state: ThrustState::Armed,
        }
    }

    pub fn ignite(&mut self, time: f64) {
        if self.state == ThrustState::Armed {
            self.ignition_time = time;
            self.state = ThrustState::Thrusting;
        }
    }

    /// burnOut: a plugged motor is spent at once.
    pub fn burn_out(&mut self, time: f64, has_ejection_charge: bool) {
        if self.state == ThrustState::Thrusting {
            self.cutoff_time = time;
            self.state = ThrustState::Delaying;
        }
        if !has_ejection_charge {
            self.state = ThrustState::Spent;
        }
    }

    pub fn expend(&mut self, time: f64) {
        if self.state == ThrustState::Delaying {
            self.ejection_time = time;
            self.state = ThrustState::Spent;
        }
    }

    /// getMotorTime: the time since ignition, 0 before it.
    pub fn motor_time(&self, simulation_time: f64) -> f64 {
        jmax(simulation_time - self.ignition_time, 0.0)
    }

    pub fn is_thrusting(&self) -> bool {
        self.state == ThrustState::Thrusting
    }
}

/// MotorClusterState.hasEjectionCharge: a plugged motor's delay is Motor.PLUGGED_DELAY, positive infinity.
pub fn has_ejection_charge(delay: f64) -> bool {
    delay != f64::INFINITY
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_state_machine_follows_thrust_state() {
        let mut s = MotorState::new();
        assert_eq!(s.motor_time(3.0), 0.0);
        s.burn_out(1.0, true);
        assert_eq!(s.state, ThrustState::Armed);
        s.ignite(0.5);
        s.ignite(0.7);
        assert_eq!((s.state, s.ignition_time), (ThrustState::Thrusting, 0.5));
        assert_eq!(s.motor_time(0.25), 0.0);
        assert_eq!(s.motor_time(1.5), 1.0);
        s.expend(1.0);
        assert_eq!(s.state, ThrustState::Thrusting);
        s.burn_out(1.5, true);
        assert_eq!((s.state, s.cutoff_time), (ThrustState::Delaying, 1.5));
        s.expend(4.5);
        assert_eq!((s.state, s.ejection_time), (ThrustState::Spent, 4.5));
        let mut plugged = MotorState::new();
        plugged.ignite(0.0);
        plugged.burn_out(1.0, false);
        assert_eq!(plugged.state, ThrustState::Spent);
        assert!(has_ejection_charge(1e9) && !has_ejection_charge(f64::INFINITY));
    }
}
