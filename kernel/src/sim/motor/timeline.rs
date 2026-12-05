//! The motor events alone, from launch: what the motor timeline and motor state reads see.
use super::MotorSet;
use super::set::Trigger;
use crate::layout::NO_STAGE;
use crate::sim::events::Kind;
use core::cmp::Ordering;

/// A queued motor event.
#[derive(Clone, Copy, Debug)]
struct Queued {
    time: f64,
    kind: Kind,
    /// The source's stage number, NO_STAGE for the rocket.
    stage: u32,
    motor: usize,
    seq: u64,
}

/// FlightEvent.compareTo: time, then the bigger stage number, then the type; queue order last.
fn event_order(a: &Queued, b: &Queued) -> Ordering {
    let stage = |q: &Queued| {
        if q.stage == NO_STAGE {
            -1
        } else {
            i64::from(q.stage)
        }
    };
    a.time
        .partial_cmp(&b.time)
        .unwrap_or(Ordering::Equal)
        .then(stage(b).cmp(&stage(a)))
        .then((a.kind as u32).cmp(&(b.kind as u32)))
        .then(a.seq.cmp(&b.seq))
}

/// A bound on the motor events one timeline handles; every chain of them moves forward in time or ends.
const MAX_EVENTS: usize = 100_000;

/// The motor events alone, from LAUNCH at 0 with lift-off assumed, handled in queue order up to and including
/// `until` (s). The simulation time jumps to each event: before a motor lights as nextEvent does, and after it on the
/// assumption that the integrator's step lands on each event's time. Returns the simulation time reached.
///
/// Its queue is its own, not a flight's `EventQueue`: a linear search for the least event by FlightEvent.compareTo,
/// equal events taken in the order they were queued. It feeds only the motor timeline and motor state reads
/// (`motor_timeline`, `motor_eval`); where a flight's heap would take equal events in another order, those reads can
/// order ties differently from a flight.
pub fn run_timeline(set: &mut MotorSet, until: f64) -> f64 {
    let mut queue: Vec<Queued> = vec![Queued {
        time: 0.0,
        kind: Kind::Launch,
        stage: NO_STAGE,
        motor: usize::MAX,
        seq: 0,
    }];
    let mut seq = 1;
    let mut simulation_time = 0.0;
    for _ in 0..MAX_EVENTS {
        let Some((k, _)) = queue
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| event_order(a, b))
        else {
            break;
        };
        let ev = queue[k];
        if ev.time > until {
            break;
        }
        if ev.time > simulation_time {
            simulation_time = ev.time;
        }
        queue.swap_remove(k);
        let trigger = Trigger {
            kind: ev.kind,
            source_stage: ev.stage,
        };
        set.for_each_ignition(trigger, simulation_time, |motor, time| {
            queue.push(Queued {
                time,
                kind: Kind::Ignition,
                stage: set.entries()[motor].stage,
                motor,
                seq,
            });
            seq += 1;
        });
        let entries = set.entries();
        let stage = |m: usize| entries[m].stage;
        match ev.kind {
            Kind::Ignition => {
                if let Some(burnout) = set.on_ignition(ev.motor, ev.time, simulation_time) {
                    queue.push(Queued {
                        time: burnout,
                        kind: Kind::Burnout,
                        stage: stage(ev.motor),
                        motor: ev.motor,
                        seq,
                    });
                    seq += 1;
                }
            }
            Kind::Burnout => {
                if let Some(ejection) = set.on_burnout(ev.motor, ev.time, simulation_time) {
                    queue.push(Queued {
                        time: ejection,
                        kind: Kind::EjectionCharge,
                        stage: stage(ev.motor),
                        motor: ev.motor,
                        seq,
                    });
                    seq += 1;
                }
            }
            Kind::EjectionCharge => set.on_ejection(ev.motor, ev.time),
            _ => {}
        }
    }
    simulation_time
}

#[cfg(test)]
mod tests {
    use super::super::fixture::{AUTO, curve, fixture};
    use super::super::state::ThrustState;
    use super::*;
    use crate::layout::{
        IGNITION_AUTOMATIC, IGNITION_BURNOUT, IGNITION_EJECTION_CHARGE, IGNITION_LAUNCH,
        IGNITION_NEVER,
    };

    #[test]
    fn automatic_ignition_lights_the_bottom_stage_at_launch_and_each_upper_stage_from_the_charge_below()
     {
        let f = fixture(AUTO, [0.0; 4], [2.0, 3.0, 4.0, 5.0]);
        assert!(f.motors.valid(&f.aero));
        let mut set = MotorSet::new(&f.aero, &f.motors);
        run_timeline(&mut set, f64::INFINITY);
        let s = &set.states;
        // The booster lights at launch, burns 1 s, ejects 2 s later; that charge lights the middle stage, whose
        // charge lights the sustainer.
        assert_eq!(
            (s[0].ignition_time, s[0].cutoff_time, s[0].ejection_time),
            (0.0, 1.0, 3.0)
        );
        assert_eq!(
            (s[1].ignition_time, s[1].cutoff_time, s[1].ejection_time),
            (3.0, 4.0, 7.0)
        );
        // A parallel stage is a launch stage while it flies; its charge comes after the middle stage lit.
        assert_eq!(
            (s[3].ignition_time, s[3].cutoff_time, s[3].ejection_time),
            (0.0, 1.0, 6.0)
        );
        assert_eq!((s[2].ignition_time, s[2].ejection_time), (7.0, 12.0));
        assert!(s.iter().all(|m| m.state == ThrustState::Spent));
    }

    #[test]
    fn explicit_events_delays_and_plugged_motors() {
        let f = fixture(
            [
                IGNITION_LAUNCH,
                IGNITION_BURNOUT,
                IGNITION_EJECTION_CHARGE,
                IGNITION_LAUNCH,
            ],
            [0.5, 0.25, 0.0, 2.0],
            [f64::INFINITY, 1.0, 1.0, f64::INFINITY],
        );
        let mut set = MotorSet::new(&f.aero, &f.motors);
        run_timeline(&mut set, f64::INFINITY);
        let s = &set.states;
        // A delayed launch ignition: the simulation time jumps to it. The plugged booster never ejects.
        assert_eq!(
            (s[0].ignition_time, s[0].cutoff_time, s[0].ejection_time),
            (0.5, 1.5, f64::INFINITY)
        );
        assert_eq!(s[0].state, ThrustState::Spent);
        // The middle stage lights 0.25 s after the booster's burnout.
        assert_eq!(
            (s[1].ignition_time, s[1].cutoff_time, s[1].ejection_time),
            (1.75, 2.75, 3.75)
        );
        assert_eq!((s[2].ignition_time, s[2].cutoff_time), (3.75, 4.75));
        assert_eq!((s[3].ignition_time, s[3].cutoff_time), (2.0, 3.0));
    }

    #[test]
    fn never_and_a_grounded_launch_stage() {
        let mut f = fixture(
            [
                IGNITION_NEVER,
                IGNITION_AUTOMATIC,
                IGNITION_AUTOMATIC,
                IGNITION_NEVER,
            ],
            [0.0; 4],
            [1.0; 4],
        );
        f.motors.stages[2].active = 0;
        f.motors.motors.truncate(3);
        let mut set = MotorSet::new(&f.aero, &f.motors);
        run_timeline(&mut set, f64::INFINITY);
        // With the booster grounded the middle stage is the launch stage.
        assert_eq!(set.states[0].ignition_time, f64::INFINITY);
        assert_eq!(set.states[1].ignition_time, 0.0);
        assert_eq!(set.states[2].ignition_time, 2.0);
        assert!(!set.is_active(0));
        // An inactive motor neither thrusts nor weighs.
        let mut early = MotorSet::new(&f.aero, &f.motors);
        run_timeline(&mut early, 0.05);
        assert_eq!(early.thrust(0.05), curve().thrust(0.05));
        assert_eq!(early.motor_mass(0.05).cm.w, curve().total_mass(0.05) + 0.08);
    }
}
