//! astra's own flight rules, which the OpenRocket backends never fly: desktop's StopSimulation extension, and the
//! event rules (stop at an event, light a stage or deploy a device once a condition holds). AirStart, desktop's other
//! extension astra flies, only places the rocket where the flight starts (`Flight::new`); RollControl turns its fin
//! set through `control_cant`, which the aerodynamics read.
//!
//! | function                        | desktop OpenRocket                             |
//! | ------------------------------- | ---------------------------------------------- |
//! | `stop_simulation`               | StopSimulation.StopSimulationListener.postStep |
//! | `roll_control`, `control_cant`  | RollControl.RollControlListener                |
//! | `stop_rules`, `condition_rules` | none: astra's own                             |
use super::Flight;
use crate::aero::math::jmax;
use crate::layout::{
    NO_CONTROL_FIN, RULE_ABOVE, RULE_ALTITUDE, RULE_DEPLOY, RULE_IGNITE, RULE_SPEED, RULE_STOP,
};
use core::f64::consts::PI;

/// FinSet.MAX_CANT_RADIANS: the most FinSet.setCantAngle lets a fin set turn.
const MAX_CANT: f64 = 15.0 * PI / 180.0;

/// RollControl.RollControlListener's state: one listener serves every branch.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct RollState {
    prev_time: f64,
    int_state: f64,
    fin_position: f64,
    /// Whether postStep has turned the fin set yet: until then it flies its own cant.
    engaged: bool,
}
use crate::sim::events::{Event, Kind, Source};

impl Flight<'_> {
    /// RollControl.postStep: before the start time only the time is noted; after it, a PI controller on the roll rate
    /// error moves the fin position toward its output at no more than the fin rate, within the largest fin angle, and
    /// turns the fin set to it (FinSet.setCantAngle clamps that to 15°).
    pub(super) fn roll_control(&mut self) {
        let Some(r) = self.settings.roll else {
            return;
        };
        let time = self.branch.time;
        let s = &mut self.roll;
        if time < r.start_time {
            s.prev_time = time;
            return;
        }
        let delta_t = time - s.prev_time;
        s.prev_time = time;
        let error = r.set_point - self.roll_rate;
        let p = r.kp * error;
        s.int_state += error * delta_t;
        let i = r.ki * s.int_state;
        let value = p + i;
        if s.fin_position < value {
            s.fin_position = (s.fin_position + r.fin_rate * delta_t).min(value);
        } else {
            s.fin_position = (s.fin_position - r.fin_rate * delta_t).max(value);
        }
        if s.fin_position.abs() > r.max_fin_angle {
            s.fin_position = s.fin_position.clamp(-r.max_fin_angle, r.max_fin_angle);
        }
        s.engaged = true;
    }

    /// The control fin set's row and the cant it flies, once RollControl has turned it; none before, or in a stage set
    /// without it.
    pub(super) fn control_cant(&self) -> Option<(u32, f64)> {
        let row = self.model.header.control_fin_row;
        (self.roll.engaged && row != NO_CONTROL_FIN)
            .then(|| (row, self.roll.fin_position.clamp(-MAX_CANT, MAX_CANT)))
    }

    /// StopSimulationListener.postStep: one more step over the whole flight, and the flight ends once its time has
    /// reached the stop time or its steps the stop step.
    pub(super) fn stop_simulation(&mut self) {
        let Some((time, steps)) = self.settings.stop else {
            return;
        };
        self.stop_steps = self.stop_steps.saturating_add(1);
        if self.branch.time >= time || self.stop_steps >= steps {
            self.branch
                .queue
                .add(Event::bare(Kind::SimulationEnd, self.branch.time));
        }
    }

    /// A stop rule ends the branch at the first event of its kind the branch handles.
    pub(super) fn stop_rules(&mut self, e: &Event) {
        for (i, r) in self.settings.rules.iter().enumerate() {
            if r.action == RULE_STOP && r.event == e.kind as u32 && !self.branch.rules_fired[i] {
                self.branch.rules_fired[i] = true;
                self.branch
                    .queue
                    .add(Event::bare(Kind::SimulationEnd, self.branch.time));
            }
        }
    }

    /// After each step, once the rocket has left the launch guide: each ignition or deployment rule whose reading
    /// crosses its value (its condition did not hold at the last check and holds now; the first check past the guide
    /// only notes where the reading stands) lights its stage's active motors, or deploys its device if the device's
    /// stage is still in the branch and it has not deployed, after the rule's delay.
    pub(super) fn condition_rules(&mut self) {
        if !self.branch.rod_cleared {
            return;
        }
        let altitude = self.branch.position.z;
        let speed = self.branch.velocity.length();
        let now = self.branch.time;
        for i in 0..self.settings.rules.len() {
            let r = self.settings.rules[i];
            if self.branch.rules_fired[i] || (r.action != RULE_IGNITE && r.action != RULE_DEPLOY) {
                continue;
            }
            let reading = match r.quantity {
                RULE_ALTITUDE => altitude,
                RULE_SPEED => speed,
                _ => continue,
            };
            let holds = if r.comparison == RULE_ABOVE {
                reading > r.value
            } else {
                reading < r.value
            };
            let was = self.branch.rules_held[i].replace(holds);
            if !holds || was != Some(false) {
                continue;
            }
            self.branch.rules_fired[i] = true;
            if r.action == RULE_IGNITE {
                let entries = self.motors.entries();
                for (m, entry) in entries.iter().enumerate() {
                    if entry.stage == r.target && self.motors.is_active(m) {
                        self.branch.queue.add(
                            Event::new(
                                Kind::Ignition,
                                now + r.delay,
                                Source::Mount(m as u32),
                                i64::from(entry.stage),
                            )
                            .with_data(m as u32),
                        );
                    }
                }
            } else if let Some(d) = self.recovery.iter().find(|d| d.id == r.target)
                && !self.branch.deployed.contains(&d.id)
                && self.motors.active.get(d.stage as usize) == Some(&true)
            {
                self.branch.queue.add(Event::new(
                    Kind::RecoveryDeviceDeployment,
                    now + jmax(0.001, r.delay),
                    Source::Device(d.id),
                    i64::from(d.stage),
                ));
            }
        }
    }
}
