//! FlightData.calculateInterestingValues streamed: the figures `flight::summarize` reads from a branch's recorded
//! points and events, kept as the points arrive so a batch flight records no series. A point is handed over once it
//! is final (the next point has been stored, or the branch has ended), in order, and each event as it is recorded.
//!
//! Most figures are running folds. The rest read a few points near an event or near the highest point:
//!
//! - the speeds at the guide's clearance, the deployment and the ground hit interpolate between the two points around
//!   the event's time, which lie among the last few points when it is recorded or arrive after it;
//! - the time to apogee is the first point whose altitude equals the highest within MathUtil.EPSILON, which is always
//!   a point higher than every one before it, and only those still within EPSILON of the highest can be it;
//! - the largest acceleration stops at the first deployment, which can come a point or two after the points it
//!   excludes.
//!
//! Each keeps a fixed window. A flight that needs a point the window has dropped is not summarized (`finish` gives
//! None) and the caller flies it again with every point recorded, so a summary is always `summarize`'s to the bit.
use super::events::Kind;
use crate::aero::math::{EPSILON, equals};
use crate::layout::{FlightHeader, FlightRow};

/// The last points kept for the interpolations and the deployment's cut.
const WINDOW: usize = 16;
/// The highest points kept for the apogee: the summary's time to apogee, and a batch's expression values there.
const PEAKS: usize = 16;

/// The candidates a batch's expression window (`Reducer`'s `PeakWindow`) holds; the summary's always holds PEAKS.
#[cfg(not(test))]
pub(crate) const fn peaks() -> usize {
    PEAKS
}

#[cfg(test)]
thread_local! {
    /// A test's expression window, smaller than PEAKS so a real flight outgrows it and is flown again in full while
    /// its summary stays exact.
    pub static TEST_PEAKS: core::cell::Cell<usize> = const { core::cell::Cell::new(PEAKS) };
}

#[cfg(test)]
pub(crate) fn peaks() -> usize {
    TEST_PEAKS.with(core::cell::Cell::get)
}

/// The candidates for FlightData's apogee, the first point whose altitude equals the highest within
/// MathUtil.EPSILON: each point higher than every one before it, while still within EPSILON of the highest (those no
/// longer within it never will be again, since the highest only grows), with a payload of its own. A slot is the
/// altitude then the payload, `stride` apart.
#[derive(Clone, Debug)]
pub(crate) struct PeakWindow {
    slots: Vec<f64>,
    stride: usize,
    first: usize,
    end: usize,
}

impl PeakWindow {
    /// A window of `capacity` candidates, each carrying `payload` values.
    pub(crate) fn new(payload: usize, capacity: usize) -> Self {
        let stride = payload + 1;
        Self {
            slots: vec![0.0; capacity * stride],
            stride,
            first: 0,
            end: 0,
        }
    }

    /// The next point, `highest` already the highest altitude including it. False when the window cannot answer for
    /// the apogee any more: a NaN altitude, or a candidate it has no room for.
    pub(crate) fn push(&mut self, altitude: f64, highest: f64, payload: &[f64]) -> bool {
        if altitude.is_nan() {
            return false;
        }
        let stride = self.stride;
        if self.first < self.end && !(altitude > self.slots[(self.end - 1) * stride]) {
            return true;
        }
        let cap = self.slots.len() / stride;
        if self.end == cap {
            self.slots
                .copy_within(self.first * stride..self.end * stride, 0);
            self.end -= self.first;
            self.first = 0;
            if self.end == cap {
                return false;
            }
        }
        let at = self.end * stride;
        self.slots[at] = altitude;
        self.slots[at + 1..at + stride].copy_from_slice(payload);
        self.end += 1;
        // The newest equals the highest, so this stops at it.
        while !equals(self.slots[self.first * stride], highest) {
            self.first += 1;
        }
        true
    }

    /// The apogee's payload: the first candidate's, when it equals the highest.
    pub(crate) fn apogee(&self, highest: f64) -> Option<&[f64]> {
        let at = self.first * self.stride;
        (self.first < self.end && equals(self.slots[at], highest))
            .then(|| &self.slots[at + 1..at + self.stride])
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct Point {
    time: f64,
    velocity: f64,
    acceleration: f64,
}

/// One interpolated speed: not asked for, waiting for the point after its time, or found.
#[derive(Clone, Copy, Debug)]
enum Speed {
    None,
    Waiting(f64),
    Found(f64),
}

/// The interpolated speeds, by the event that asks for each.
const LAUNCH_ROD: usize = 0;
const DEPLOYMENT: usize = 1;
const GROUND_HIT: usize = 2;

/// A branch's summary, kept as its points and events arrive.
#[derive(Clone, Debug)]
pub struct Summary {
    count: usize,
    first_time: f64,
    last_time: f64,
    max_altitude: f64,
    max_velocity: f64,
    max_mach: f64,
    /// The last WINDOW points, point `i` at `i % WINDOW`.
    window: [Point; WINDOW],
    /// The candidates for the time to apogee, each carrying its time.
    peaks: PeakWindow,
    any_acceleration: bool,
    /// The largest acceleration of the points dropped from the window before the first deployment, from 0.
    dropped_acceleration: f64,
    last_dropped_time: f64,
    /// The first deployment's time.
    cut: f64,
    speeds: [Speed; 3],
    last_burnout: Option<f64>,
    exact: bool,
}

impl Default for Summary {
    fn default() -> Self {
        Self::new()
    }
}

/// DataBranch's running maximum: a NaN is taken only while nothing else has been.
fn fold_max(max: &mut f64, v: f64) {
    if max.is_nan() || v > *max {
        *max = v;
    }
}

impl Summary {
    pub fn new() -> Self {
        Self {
            count: 0,
            first_time: f64::NAN,
            last_time: f64::NAN,
            max_altitude: f64::NAN,
            max_velocity: f64::NAN,
            max_mach: f64::NAN,
            window: [Point::default(); WINDOW],
            peaks: PeakWindow::new(1, PEAKS),
            any_acceleration: false,
            dropped_acceleration: 0.0,
            last_dropped_time: f64::NEG_INFINITY,
            cut: f64::MAX,
            speeds: [Speed::None; 3],
            last_burnout: None,
            exact: true,
        }
    }

    /// MathUtil.interpolate's value at `t` between two neighboring points, `t` at or after the first point's time.
    fn between(&self, t: f64, left: Point, right: Point) -> f64 {
        if t < self.first_time {
            return f64::NAN;
        }
        let deltax = right.time - left.time;
        let deltay = right.velocity - left.velocity;
        if deltax.abs() < EPSILON {
            if deltay < -EPSILON {
                return f64::NEG_INFINITY;
            } else if deltay > EPSILON {
                return f64::INFINITY;
            }
            return 0.0;
        }
        left.velocity + (t - left.time) * deltay / deltax
    }

    /// The next point, once it is final.
    pub fn point(&mut self, r: &FlightRow) {
        let i = self.count;
        if i == 0 {
            self.first_time = r.time;
        } else if r.time < self.last_time {
            // The deployment's cut is a prefix of the points only while their times never go back.
            self.exact = false;
        }
        self.last_time = r.time;
        fold_max(&mut self.max_altitude, r.altitude);
        fold_max(&mut self.max_velocity, r.velocity_total);
        fold_max(&mut self.max_mach, r.mach_number);
        if !self.peaks.push(r.altitude, self.max_altitude, &[r.time]) {
            self.exact = false;
        }
        if !r.acceleration_total.is_nan() {
            self.any_acceleration = true;
        }
        if i >= WINDOW {
            let dropped = self.window[i % WINDOW];
            if dropped.time < self.cut && dropped.acceleration > self.dropped_acceleration {
                self.dropped_acceleration = dropped.acceleration;
            }
            self.last_dropped_time = dropped.time;
        }
        let p = Point {
            time: r.time,
            velocity: r.velocity_total,
            acceleration: r.acceleration_total,
        };
        self.window[i % WINDOW] = p;
        if i >= 1 {
            let left = self.window[(i - 1) % WINDOW];
            for k in 0..self.speeds.len() {
                if let Speed::Waiting(t) = self.speeds[k]
                    && t <= p.time + EPSILON
                {
                    self.speeds[k] = Speed::Found(self.between(t, left, p));
                }
            }
        }
        self.count += 1;
    }

    /// An event recorded into the branch, in order.
    pub fn event(&mut self, kind: u32, time: f64) {
        if kind == Kind::Burnout as u32 {
            self.last_burnout = Some(time);
        } else if kind == Kind::LaunchRod as u32 {
            self.speed(LAUNCH_ROD, time);
        } else if kind == Kind::GroundHit as u32 {
            self.speed(GROUND_HIT, time);
        } else if kind == Kind::RecoveryDeviceDeployment as u32 {
            self.speed(DEPLOYMENT, time);
            if time < self.cut {
                self.cut = time;
                if self.last_dropped_time >= time {
                    self.exact = false;
                }
            }
        }
    }

    /// The speed at an event's time: between the first point at or after it (within EPSILON) and the one before,
    /// found among the points so far or waiting for the next.
    fn speed(&mut self, k: usize, t: f64) {
        self.speeds[k] = Speed::Waiting(t);
        let oldest = self.count.saturating_sub(WINDOW);
        let mut j = 1;
        if oldest >= 1 {
            if t <= self.window[oldest % WINDOW].time + EPSILON {
                // The point after the time could be one the window has dropped.
                self.exact = false;
                return;
            }
            j = oldest + 1;
        }
        while j < self.count {
            let right = self.window[j % WINDOW];
            if t <= right.time + EPSILON {
                let left = self.window[(j - 1) % WINDOW];
                self.speeds[k] = Speed::Found(self.between(t, left, right));
                return;
            }
            j += 1;
        }
    }

    /// `flight::summarize`'s figures over every point and event handed over, with the first branch's time to its
    /// optimum; None when a figure needed a point the windows had dropped.
    pub fn finish(&self, time_to_optimum: f64) -> Option<FlightHeader> {
        if !self.exact {
            return None;
        }
        let nan = f64::NAN;
        let mut h = FlightHeader {
            max_altitude: nan,
            max_velocity: nan,
            max_acceleration: nan,
            max_mach: nan,
            time_to_apogee: nan,
            flight_time: nan,
            ground_hit_velocity: nan,
            launch_rod_velocity: nan,
            deployment_velocity: nan,
            optimum_delay: nan,
            ..FlightHeader::default()
        };
        if self.count == 0 {
            return Some(h);
        }
        h.max_altitude = self.max_altitude;
        h.max_velocity = self.max_velocity;
        h.max_mach = self.max_mach;
        h.flight_time = self.last_time;
        if let Some(&[time]) = self.peaks.apogee(self.max_altitude) {
            h.time_to_apogee = time;
        }
        h.optimum_delay = match self.last_burnout {
            Some(b) if !time_to_optimum.is_nan() => time_to_optimum - b,
            _ => nan,
        };
        let found = |s: Speed| match s {
            Speed::Found(v) => v,
            Speed::None | Speed::Waiting(_) => nan,
        };
        h.launch_rod_velocity = found(self.speeds[LAUNCH_ROD]);
        h.deployment_velocity = found(self.speeds[DEPLOYMENT]);
        h.ground_hit_velocity = found(self.speeds[GROUND_HIT]);
        if self.any_acceleration {
            let mut max = self.dropped_acceleration;
            for i in self.count.saturating_sub(WINDOW)..self.count {
                let p = self.window[i % WINDOW];
                if p.time >= self.cut {
                    break;
                }
                if p.acceleration > max {
                    max = p.acceleration;
                }
            }
            h.max_acceleration = max;
        }
        Some(h)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::FlightEventRow;
    use crate::sim::environment::JavaRandom;
    use crate::sim::flight::summarize;

    fn row(time: f64, altitude: f64, velocity: f64, acceleration: f64, mach: f64) -> FlightRow {
        let mut r = FlightRow::nan();
        r.time = time;
        r.altitude = altitude;
        r.velocity_total = velocity;
        r.acceleration_total = acceleration;
        r.mach_number = mach;
        r
    }

    fn same(a: f64, b: f64) -> bool {
        a.to_bits() == b.to_bits()
    }

    /// Every figure of two summaries, bit for bit.
    fn figures(h: &FlightHeader) -> [f64; 10] {
        [
            h.max_altitude,
            h.max_velocity,
            h.max_acceleration,
            h.max_mach,
            h.time_to_apogee,
            h.flight_time,
            h.ground_hit_velocity,
            h.launch_rod_velocity,
            h.deployment_velocity,
            h.optimum_delay,
        ]
    }

    /// Streams the points and events in the order a flight would (each event once the points before its recording
    /// are final) and compares with `summarize` over the whole record.
    fn check(rows: &[FlightRow], events: &[(usize, u32, f64)], optimum: f64) -> bool {
        let mut s = Summary::new();
        let mut recorded = Vec::new();
        let mut next = 0;
        for (i, r) in rows.iter().enumerate() {
            while next < events.len() && events[next].0 <= i {
                let (_, kind, time) = events[next];
                s.event(kind, time);
                recorded.push(FlightEventRow {
                    kind,
                    time,
                    ..FlightEventRow::default()
                });
                next += 1;
            }
            s.point(r);
        }
        for &(_, kind, time) in &events[next..] {
            s.event(kind, time);
            recorded.push(FlightEventRow {
                kind,
                time,
                ..FlightEventRow::default()
            });
        }
        let want = summarize(rows, &recorded, optimum);
        let Some(have) = s.finish(optimum) else {
            return false;
        };
        let (a, b) = (figures(&have), figures(&want));
        assert!(
            a.iter().zip(&b).all(|(x, y)| same(*x, *y)),
            "streamed {a:?}, recorded {b:?}"
        );
        true
    }

    #[test]
    fn streams_the_recorded_summary_bit_for_bit() {
        let mut random = JavaRandom::new(7);
        let kinds = [
            Kind::LaunchRod as u32,
            Kind::Burnout as u32,
            Kind::RecoveryDeviceDeployment as u32,
            Kind::GroundHit as u32,
            Kind::Apogee as u32,
        ];
        let mut summarized = 0;
        for case in 0..400 {
            let n = (random.next_double() * 120.0) as usize;
            let mut rows = Vec::with_capacity(n);
            let mut time = 0.0;
            for i in 0..n {
                // Steps of every size, repeated times (an abort's point), a plateau at the top, NaN accelerations.
                let step = match case % 4 {
                    0 => 0.05,
                    1 => random.next_double() * 0.1,
                    2 if i % 7 == 3 => 0.0,
                    _ => 0.001 + random.next_double() * 0.5,
                };
                time += step;
                let rise = (i as f64) * (n as f64 - i as f64);
                let altitude = if case % 5 == 0 && i > n / 2 {
                    1.0e3
                } else {
                    rise
                };
                let acceleration = if i % 11 == 0 {
                    f64::NAN
                } else {
                    random.next_double() * 100.0
                };
                let velocity = random.next_double() * 200.0;
                rows.push(row(
                    time,
                    altitude,
                    velocity,
                    acceleration,
                    velocity / 340.0,
                ));
            }
            // Events recorded after a point, at that point's time or a share of a step before or after it.
            let mut events = Vec::new();
            for _ in 0..(random.next_double() * 6.0) as usize {
                let at = (random.next_double() * (n as f64 + 1.0)) as usize;
                let base = rows
                    .get(at.saturating_sub(1))
                    .map_or(0.0, |r: &FlightRow| r.time);
                let shift = (random.next_double() - 0.5) * 0.1;
                let kind = kinds[(random.next_double() * kinds.len() as f64) as usize];
                events.push((at, kind, base + shift));
            }
            events.sort_by_key(|e| e.0);
            if check(&rows, &events, random.next_double() * 10.0) {
                summarized += 1;
            }
        }
        // A few need a point further back than the window keeps; the rest stream exactly.
        assert!(summarized > 350, "{summarized} of 400 summarized");
    }

    #[test]
    fn a_long_plateau_at_the_top_keeps_its_first_point() {
        let rows: Vec<FlightRow> = (0..100)
            .map(|i| row(f64::from(i), f64::from(i.min(10)), 1.0, 1.0, 0.0))
            .collect();
        assert!(check(&rows, &[], f64::NAN));
    }

    #[test]
    fn a_deployment_long_after_the_points_it_cuts_is_not_summarized() {
        let rows: Vec<FlightRow> = (0..40)
            .map(|i| row(f64::from(i), f64::from(i), 1.0, f64::from(i), 0.0))
            .collect();
        assert!(!check(
            &rows,
            &[(39, Kind::RecoveryDeviceDeployment as u32, 2.0)],
            f64::NAN
        ));
        assert!(check(
            &rows,
            &[(39, Kind::RecoveryDeviceDeployment as u32, 37.5)],
            f64::NAN
        ));
    }
}
