//! firePostStep's listeners: CustomExpressionSimulationListener (its evaluator is sim/expressions/),
//! GuideClearanceListener and RailSpeedProbe, with the guide's effective rod length and offset.
use super::Flight;
use crate::aero::math::jmax;
use crate::layout::{MODEL_GUIDED, MODEL_UNGUIDED_BUTTONS, ModelHeader};
use crate::sim::events::{Event, Kind};
use crate::sim::expressions::Branch;
use crate::sim::vector::Vec3;

/// RailSpeedProbe's state, which a separation copies with its branch and a coast flight starts from.
#[derive(Clone, Copy, Debug)]
pub(super) struct Probe {
    /// Where the first branch started; the probe measures every distance from it.
    pub(super) origin: Option<Vec3>,
    /// m: what a guided travel adds to make a rod length (GuideClearanceListener.guideOffset), when guide-aware.
    pub(super) offset: f64,
    pub(super) prev_speed: f64,
    pub(super) prev_distance: f64,
    pub(super) max_speed: f64,
    /// m: the farthest travel reached so far.
    pub(super) reach: f64,
    pub(super) done: bool,
}

impl Probe {
    pub(super) fn new() -> Self {
        Self {
            origin: None,
            offset: 0.0,
            prev_speed: f64::NAN,
            prev_distance: f64::NAN,
            max_speed: 0.0,
            reach: 0.0,
            done: false,
        }
    }

    /// RailSpeedProbe.firstPassage: the travel at which this step reached `min_speed` on guide travel never covered
    /// before, or none. A rocket that slides back and climbs again passes travel it already covered, and a speed
    /// reached there does not count. Without a slide-back this is the plain crossing, interpolated between the steps.
    /// The same arithmetic in the same order as the bridge's, so the two answer bit for bit alike.
    fn first_passage(&self, speed: f64, distance: f64, min_speed: f64) -> Option<f64> {
        if self.prev_speed.is_nan() {
            return (speed >= min_speed).then_some(distance);
        }
        if distance <= self.reach {
            return None;
        }
        // Where this step's new travel starts, and the speed there.
        let mut from_distance = self.prev_distance;
        let mut from_speed = self.prev_speed;
        if self.reach > self.prev_distance {
            from_distance = self.reach;
            from_speed = self.prev_speed
                + (speed - self.prev_speed) * (self.reach - self.prev_distance)
                    / (distance - self.prev_distance);
        }
        if from_speed >= min_speed {
            return Some(from_distance);
        }
        if speed < min_speed {
            return None;
        }
        Some(
            from_distance
                + (distance - from_distance) * (min_speed - from_speed) / (speed - from_speed),
        )
    }
}

/// GuideClearanceListener.effectiveRodLength from a configuration's guides: the rod past the airframe's overhang
/// behind its last guide, none when only rail buttons in no line stand on it, the whole rod with no guide.
pub(super) fn effective_rod_length(h: &ModelHeader, rod_length: f64) -> f64 {
    if h.flags & MODEL_GUIDED != 0 {
        jmax(0.0, rod_length - h.guide_overhang)
    } else if h.flags & MODEL_UNGUIDED_BUTTONS != 0 {
        0.0
    } else {
        rod_length
    }
}

/// GuideClearanceListener.guideOffset: the overhang, NaN when no rod guides the rocket, 0 with no guide.
pub(super) fn guide_offset(h: &ModelHeader) -> f64 {
    if h.flags & MODEL_GUIDED != 0 {
        h.guide_overhang
    } else if h.flags & MODEL_UNGUIDED_BUTTONS != 0 {
        f64::NAN
    } else {
        0.0
    }
}

impl Flight<'_> {
    /// firePostStep, the listeners in the order buildConditions and the probe add them:
    /// CustomExpressionSimulationListener sets each custom expression into the branch's last point (sim/expressions/;
    /// it only reads the flight, so its place among them changes nothing); GuideClearanceListener
    /// clears the guide once the rocket is farther from where it started than the guide's rod length;
    /// RailSpeedProbe answers with the distance at which the speed reached its own, interpolated between the steps
    /// around it, plus the guide offset, or with none once the rocket slows with no motor thrusting; either way it
    /// ends the flight.
    pub(super) fn post_step(&mut self) {
        // CustomExpressionSimulationListener calculates each expression into the last point, against the branch as it
        // stands now.
        let evaluating = self.evaluating();
        if evaluating
            && let Some(e) = self.evaluator.as_mut()
            && let Some(last) = self.branch.rows.last()
        {
            let n = self.expression_count;
            let at = (self.branch.rows.len() - 1) * n;
            let branch = Branch {
                last,
                stored: self.branch.stored,
                present: self.branch.expressions,
            };
            e.post(&branch, &mut self.branch.values[at..at + n]);
            self.branch.expressions = true;
        }
        if !self.guide_length.is_nan()
            && self.branch.liftoff
            && !self.branch.rod_cleared
            && self.branch.position.minus(self.guide_origin).length() > self.guide_length
        {
            self.branch
                .queue
                .add(Event::bare(Kind::LaunchRod, self.branch.time));
        }
        // astra's own listeners (sim/flight/rules.rs): desktop's StopSimulation extension, then the event rules.
        self.stop_simulation();
        self.roll_control();
        self.condition_rules();
        let Some(mut p) = self.branch.probe else {
            return;
        };
        let Some(origin) = p.origin else {
            return;
        };
        if p.done || !self.branch.liftoff {
            return;
        }
        let min_speed = self.settings.rail_probe_speed;
        let speed = self.branch.velocity.length();
        let distance = self.branch.position.minus(origin).length();
        if let Some(at) = p.first_passage(speed, distance, min_speed) {
            self.probe_result = at + p.offset;
            self.probe_written = true;
            p.done = true;
            self.branch
                .queue
                .add(Event::bare(Kind::SimulationEnd, self.branch.time));
        } else if speed < min_speed && speed < p.max_speed && !self.motors.any_thrusting() {
            p.done = true;
            self.branch
                .queue
                .add(Event::bare(Kind::SimulationEnd, self.branch.time));
        } else {
            p.max_speed = jmax(p.max_speed, speed);
            p.reach = jmax(p.reach, distance);
            p.prev_speed = speed;
            p.prev_distance = distance;
        }
        self.branch.probe = Some(p);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_guides_shorten_the_rod_by_the_overhang_behind_the_last_one() {
        let header = |flags: u32, guide_overhang: f64| ModelHeader {
            flags,
            guide_overhang,
            ..ModelHeader::default()
        };
        assert_eq!(
            effective_rod_length(&header(MODEL_GUIDED, 0.3), 1.0),
            1.0 - 0.3
        );
        // A rod shorter than the overhang leaves no guided travel; the probe's offset is the whole overhang.
        assert_eq!(effective_rod_length(&header(MODEL_GUIDED, 1.5), 1.0), 0.0);
        assert_eq!(guide_offset(&header(MODEL_GUIDED, 1.5)), 1.5);
        assert_eq!(
            effective_rod_length(&header(MODEL_UNGUIDED_BUTTONS, 0.0), 1.0),
            0.0
        );
        assert!(guide_offset(&header(MODEL_UNGUIDED_BUTTONS, 0.0)).is_nan());
        assert_eq!(effective_rod_length(&header(0, 0.0), 1.0), 1.0);
        assert_eq!(guide_offset(&header(0, 0.0)), 0.0);
    }

    fn probe_at(prev_speed: f64, prev_distance: f64, reach: f64) -> Probe {
        Probe {
            prev_speed,
            prev_distance,
            reach,
            ..Probe::new()
        }
    }

    // The bridge's parity golden pins the same cases: rail.firstPassage.climb|1.5|NaN|0.1.
    #[test]
    fn a_steady_climb_crosses_where_the_speed_does() {
        assert_eq!(
            probe_at(10.0, 1.0, 1.0).first_passage(20.0, 2.0, 15.0),
            Some(1.5)
        );
        assert_eq!(
            probe_at(10.0, 1.0, 1.0).first_passage(14.0, 2.0, 15.0),
            None
        );
        // The first step answers where it is when it is already fast enough.
        assert_eq!(Probe::new().first_passage(16.0, 0.1, 15.0), Some(0.1));
    }

    // rail.firstPassage.slideBack|NaN|2.0|2.5.
    #[test]
    fn a_speed_reached_over_travel_already_covered_does_not_count() {
        // Still behind the farthest point reached: nothing counts yet.
        assert_eq!(
            probe_at(10.0, 1.0, 2.0).first_passage(20.0, 1.5, 15.0),
            None
        );
        // Fast enough by the time it passes the farthest point: the answer is that point.
        assert_eq!(
            probe_at(10.0, 1.0, 2.0).first_passage(30.0, 3.0, 15.0),
            Some(2.0)
        );
        // Crosses the speed in the new travel: interpolated from the farthest point.
        assert_eq!(
            probe_at(10.0, 1.0, 2.0).first_passage(14.0, 3.0, 13.0),
            Some(2.5)
        );
    }
}
