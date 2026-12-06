//! A batch's expression figures: reduced as the first branch's points become final, or over its recorded points.
use crate::aero::math::{EPSILON, equals};
use crate::layout::{
    EVENT_BURNOUT, EVENT_RECOVERY_DEVICE_DEPLOYMENT, EVENT_STAGE_SEPARATION, FlightEventRow,
    FlightRow, REDUCE_APOGEE, REDUCE_BURNOUT, REDUCE_DEPLOYMENT, REDUCE_FINAL, REDUCE_MAX,
    REDUCE_MIN, REDUCE_SEPARATION,
};
use crate::sim::summary::{PeakWindow, peaks};

/// The last points kept for the values at an event, as the summary keeps its own for the speeds at one.
const WINDOW: usize = 16;

/// The event-based reductions and the event each reads, the first of its kind in the first branch.
const AT_EVENT: [(u32, u32); 3] = [
    (REDUCE_BURNOUT, EVENT_BURNOUT),
    (REDUCE_DEPLOYMENT, EVENT_RECOVERY_DEVICE_DEPLOYMENT),
    (REDUCE_SEPARATION, EVENT_STAGE_SEPARATION),
];

/// Where an event-based reduction stands: its event not yet recorded, recorded at a time no point has reached yet, or
/// read.
#[derive(Clone, Copy, Debug, PartialEq)]
enum AtEvent {
    Unseen,
    Waiting(f64),
    Read,
}

/// A batch's figures for its expressions, each reduced over the first branch's points as they become final: the
/// largest and smallest finite value, the last finite one, the value at the apogee FlightData reads (the first point
/// whose altitude equals the highest within MathUtil.EPSILON), and the value at the first burnout, recovery device
/// deployment or stage separation, interpolated at the event's time as FlightData reads the speed at a deployment.
/// The apogee's candidates are kept in the summary's window (sim/summary.rs `PeakWindow`), each carrying the
/// expressions' values there, and the last WINDOW points for the events; a flight that would need more is flown again
/// in full, as its summary is.
pub struct Reducer {
    kinds: Vec<u32>,
    figures: Vec<f64>,
    max_altitude: f64,
    peaks: PeakWindow,
    /// By AT_EVENT's order; Read for a reduction no expression asks for.
    at_event: [AtEvent; 3],
    count: usize,
    first_time: f64,
    last_time: f64,
    /// The last WINDOW points' times, point `i` at `i % WINDOW`, and their expression values, `kinds.len()` each.
    times: [f64; WINDOW],
    values: Vec<f64>,
    exact: bool,
}

impl Reducer {
    pub fn new(kinds: &[u32]) -> Self {
        let n = kinds.len();
        let at_event = AT_EVENT.map(|(code, _)| {
            if kinds.contains(&code) {
                AtEvent::Unseen
            } else {
                AtEvent::Read
            }
        });
        let tracks = at_event.iter().any(|&a| a != AtEvent::Read);
        Self {
            kinds: kinds.to_vec(),
            figures: vec![f64::NAN; n],
            max_altitude: f64::NAN,
            peaks: PeakWindow::new(n, peaks()),
            at_event,
            count: 0,
            first_time: f64::NAN,
            last_time: f64::NAN,
            times: [f64::NAN; WINDOW],
            values: if tracks {
                vec![f64::NAN; WINDOW * n]
            } else {
                Vec::new()
            },
            exact: true,
        }
    }

    fn tracks_events(&self) -> bool {
        !self.values.is_empty()
    }

    /// The next point of the first branch, once final, with its expression values.
    pub fn point(&mut self, row: &FlightRow, values: &[f64]) {
        for (k, &v) in values.iter().enumerate() {
            fold_figure(self.kinds[k], &mut self.figures[k], v);
        }
        let altitude = row.altitude;
        if self.max_altitude.is_nan() || altitude > self.max_altitude {
            self.max_altitude = altitude;
        }
        if !self.peaks.push(altitude, self.max_altitude, values) {
            self.exact = false;
        }
        if self.tracks_events() {
            self.keep(row.time, values);
        }
    }

    /// A point into the event window, reading each event waiting for it.
    fn keep(&mut self, time: f64, values: &[f64]) {
        let i = self.count;
        if i == 0 {
            self.first_time = time;
        } else if time < self.last_time {
            // The first point at or after an event's time is the recorded one only while times never go back.
            self.exact = false;
        }
        if time.is_nan() {
            self.exact = false;
        }
        self.last_time = time;
        let n = self.kinds.len();
        let slot = i % WINDOW;
        self.times[slot] = time;
        self.values[slot * n..(slot + 1) * n].copy_from_slice(values);
        self.count += 1;
        if i >= 1 {
            for e in 0..AT_EVENT.len() {
                if let AtEvent::Waiting(t) = self.at_event[e]
                    && t <= time + EPSILON
                {
                    self.read(e, t, i - 1, i);
                }
            }
        }
    }

    /// An event recorded into the first branch at `time`, in order: the first of each kind a reduction reads waits for
    /// the point at or after its time (within EPSILON), among the points so far or the next.
    pub fn event_at(&mut self, kind: u32, time: f64) {
        let Some(e) = AT_EVENT.iter().position(|&(_, k)| k == kind) else {
            return;
        };
        if self.at_event[e] != AtEvent::Unseen {
            return;
        }
        self.at_event[e] = AtEvent::Waiting(time);
        let oldest = self.count.saturating_sub(WINDOW);
        let mut j = 1;
        if oldest >= 1 {
            if time <= self.times[oldest % WINDOW] + EPSILON {
                // The point at or after the time could be one the window has dropped.
                self.exact = false;
                return;
            }
            j = oldest + 1;
        }
        while j < self.count {
            if time <= self.times[j % WINDOW] + EPSILON {
                self.read(e, time, j - 1, j);
                return;
            }
            j += 1;
        }
    }

    /// The values at an event's time `t`, between kept points `left` and `right`.
    fn read(&mut self, e: usize, t: f64, left: usize, right: usize) {
        self.at_event[e] = AtEvent::Read;
        let code = AT_EVENT[e].0;
        let n = self.kinds.len();
        let (l, r) = (left % WINDOW, right % WINDOW);
        for k in 0..n {
            if self.kinds[k] == code {
                self.figures[k] = if t < self.first_time {
                    f64::NAN
                } else {
                    finite(between(
                        t,
                        self.times[l],
                        self.values[l * n + k],
                        self.times[r],
                        self.values[r * n + k],
                    ))
                };
            }
        }
    }

    /// The figures, or None when the apogee needed a point the window dropped.
    pub fn finish(&self) -> Option<Vec<f64>> {
        if !self.exact {
            return None;
        }
        let apogee = self.peaks.apogee(self.max_altitude);
        Some(
            self.kinds
                .iter()
                .enumerate()
                .map(|(k, &kind)| match (kind, apogee) {
                    (REDUCE_APOGEE, Some(values)) => finite(values[k]),
                    (REDUCE_APOGEE, None) => f64::NAN,
                    _ => self.figures[k],
                })
                .collect(),
        )
    }
}

fn finite(v: f64) -> f64 {
    if v.is_finite() { v } else { f64::NAN }
}

/// MathUtil.interpolate's value at `t` between two neighboring points, as `flight::summarize` reads the speed at an
/// event; NaN when either value is (an expression with no value there has none at the event).
fn between(t: f64, left_time: f64, left: f64, right_time: f64, right: f64) -> f64 {
    if left.is_nan() || right.is_nan() {
        return f64::NAN;
    }
    let deltax = right_time - left_time;
    let deltay = right - left;
    if deltax.abs() < EPSILON {
        if deltay < -EPSILON {
            return f64::NEG_INFINITY;
        } else if deltay > EPSILON {
            return f64::INFINITY;
        }
        return 0.0;
    }
    left + (t - left_time) * deltay / deltax
}

/// One value into a running figure: the largest, the smallest or the last finite value.
fn fold_figure(kind: u32, figure: &mut f64, v: f64) {
    if !v.is_finite() {
        return;
    }
    let take = match kind {
        REDUCE_MAX => figure.is_nan() || v > *figure,
        REDUCE_MIN => figure.is_nan() || v < *figure,
        REDUCE_FINAL => true,
        _ => false,
    };
    if take {
        *figure = v;
    }
}

/// The figures over a branch's recorded points, their expression values (`n` per point) and its events: what
/// `Reducer` streams.
pub fn reduce(
    kinds: &[u32],
    rows: &[FlightRow],
    values: &[f64],
    events: &[FlightEventRow],
) -> Vec<f64> {
    let n = kinds.len();
    let mut figures = vec![f64::NAN; n];
    let mut max_altitude = f64::NAN;
    for (i, r) in rows.iter().enumerate() {
        for k in 0..n {
            fold_figure(kinds[k], &mut figures[k], values[i * n + k]);
        }
        if max_altitude.is_nan() || r.altitude > max_altitude {
            max_altitude = r.altitude;
        }
    }
    let apogee = rows.iter().position(|r| equals(r.altitude, max_altitude));
    for (k, &kind) in kinds.iter().enumerate() {
        if kind == REDUCE_APOGEE {
            figures[k] = apogee.map_or(f64::NAN, |i| finite(values[i * n + k]));
        } else if let Some(&(_, event)) = AT_EVENT.iter().find(|&&(code, _)| code == kind) {
            figures[k] = events
                .iter()
                .find(|e| e.kind == event)
                .map_or(f64::NAN, |e| at_time(rows, values, n, k, e.time));
        }
    }
    figures
}

/// Expression `k`'s value at time `t` over the recorded points, as `flight::summarize` interpolates a speed there:
/// between the first point at or after it (within EPSILON) and the one before.
fn at_time(rows: &[FlightRow], values: &[f64], n: usize, k: usize, t: f64) -> f64 {
    let length = rows.len();
    if length <= 1 || t < rows[0].time || t > rows[length - 1].time + EPSILON {
        return f64::NAN;
    }
    let mut right = 1;
    while t > rows[right].time + EPSILON {
        right += 1;
    }
    let left = right - 1;
    finite(between(
        t,
        rows[left].time,
        values[left * n + k],
        rows[right].time,
        values[right * n + k],
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::environment::JavaRandom;
    const EVERY_KIND: [u32; 7] = [
        REDUCE_MAX,
        REDUCE_MIN,
        REDUCE_FINAL,
        REDUCE_APOGEE,
        REDUCE_BURNOUT,
        REDUCE_DEPLOYMENT,
        REDUCE_SEPARATION,
    ];

    fn event(kind: u32, time: f64) -> FlightEventRow {
        FlightEventRow {
            kind,
            time,
            ..FlightEventRow::default()
        }
    }

    #[test]
    fn the_streamed_figures_are_the_recorded_ones() {
        let kinds = EVERY_KIND;
        let mut random = JavaRandom::new(3);
        let mut read_at_events = 0;
        for case in 0..400 {
            let n = 1 + (random.next_double() * 80.0) as usize;
            let mut rows = Vec::new();
            let mut values = Vec::new();
            for i in 0..n {
                let mut r = FlightRow::nan();
                // Steps of uneven length, some shorter than EPSILON.
                r.time = i as f64 + if i % 7 == 3 { 1e-9 } else { 0.0 };
                r.altitude = if case % 3 == 0 && i > n / 2 {
                    500.0
                } else {
                    (i * (n - i)) as f64
                };
                rows.push(r);
                for _ in 0..kinds.len() {
                    let v = random.next_double();
                    values.push(if v < 0.1 { f64::NAN } else { v * 100.0 - 50.0 });
                }
            }
            // Events of the kinds the reductions read and one they do not, some repeated, some before the first point
            // or past the last, each recorded `lag` points after the last point before its time was handed over.
            let mut events = Vec::new();
            for _ in 0..(random.next_double() * 6.0) as usize {
                let kind = [
                    EVENT_BURNOUT,
                    EVENT_RECOVERY_DEVICE_DEPLOYMENT,
                    EVENT_STAGE_SEPARATION,
                    3,
                ][(random.next_double() * 4.0) as usize];
                let time = random.next_double() * (n as f64 + 2.0) - 1.0;
                let time = if case % 5 == 0 { time.round() } else { time };
                events.push(event(kind, time));
            }
            events.sort_by(|a, b| a.time.total_cmp(&b.time));
            let lag = if case % 11 == 0 {
                WINDOW + 2
            } else {
                (random.next_double() * 3.0) as usize
            };
            let mut s = Reducer::new(&kinds);
            let mut next = 0;
            for (i, r) in rows.iter().enumerate() {
                while next < events.len() && events[next].time + (lag as f64) < r.time {
                    s.event_at(events[next].kind, events[next].time);
                    next += 1;
                }
                s.point(r, &values[i * kinds.len()..(i + 1) * kinds.len()]);
            }
            for e in &events[next..] {
                s.event_at(e.kind, e.time);
            }
            let want = reduce(&kinds, &rows, &values, &events);
            if let Some(have) = s.finish() {
                let same = have
                    .iter()
                    .zip(&want)
                    .all(|(a, b)| a.to_bits() == b.to_bits());
                assert!(same, "case {case}: streamed {have:?}, recorded {want:?}");
                read_at_events += have[4..].iter().filter(|v| v.is_finite()).count();
            }
        }
        assert!(read_at_events > 100, "{read_at_events} values at events");
    }

    #[test]
    fn a_value_at_an_event_is_interpolated_at_its_time_from_its_first_occurrence() {
        let kinds = [REDUCE_BURNOUT, REDUCE_DEPLOYMENT, REDUCE_SEPARATION];
        let rows: Vec<FlightRow> = (0..4)
            .map(|i| {
                let mut r = FlightRow::nan();
                r.time = f64::from(i);
                r.altitude = f64::from(i);
                r
            })
            .collect();
        // Each expression's value is ten times the time.
        let values: Vec<f64> = (0..4).flat_map(|i| [f64::from(i) * 10.0; 3]).collect();
        let events = [
            event(EVENT_BURNOUT, 1.25),
            event(EVENT_BURNOUT, 2.5),
            event(EVENT_RECOVERY_DEVICE_DEPLOYMENT, 2.5),
        ];
        assert_eq!(&reduce(&kinds, &rows, &values, &events)[..2], &[12.5, 25.0]);
        // No separation was recorded.
        assert!(reduce(&kinds, &rows, &values, &events)[2].is_nan());
    }

    #[test]
    fn an_event_whose_points_the_window_dropped_is_flown_again() {
        let kinds = [REDUCE_BURNOUT];
        let mut s = Reducer::new(&kinds);
        for i in 0..(WINDOW + 4) {
            let mut r = FlightRow::nan();
            r.time = i as f64;
            r.altitude = 0.0;
            s.point(&r, &[1.0]);
        }
        s.event_at(EVENT_BURNOUT, 1.5);
        assert!(s.finish().is_none());
    }

    #[test]
    fn a_reducer_with_no_event_reduction_ignores_events() {
        let kinds = [REDUCE_MAX];
        let mut s = Reducer::new(&kinds);
        for i in 0..(WINDOW + 4) {
            let mut r = FlightRow::nan();
            r.time = i as f64;
            r.altitude = 0.0;
            s.point(&r, &[1.0]);
        }
        s.event_at(EVENT_BURNOUT, 1.5);
        assert_eq!(s.finish(), Some(vec![1.0]));
    }

    /// Points at these altitudes, each with expression values of its own, streamed into a Reducer of every kind.
    fn streamed(altitudes: &[f64]) -> (Reducer, Vec<FlightRow>, Vec<f64>) {
        let kinds = [REDUCE_MAX, REDUCE_MIN, REDUCE_FINAL, REDUCE_APOGEE];
        let mut s = Reducer::new(&kinds);
        let mut rows = Vec::new();
        let mut values = Vec::new();
        for (i, &altitude) in altitudes.iter().enumerate() {
            let mut r = FlightRow::nan();
            r.time = i as f64;
            r.altitude = altitude;
            let v: Vec<f64> = (0..kinds.len()).map(|k| (i * 7 + k) as f64).collect();
            s.point(&r, &v);
            rows.push(r);
            values.extend_from_slice(&v);
        }
        (s, rows, values)
    }

    #[test]
    fn a_window_of_rising_points_all_within_epsilon_of_the_highest_gives_up_at_the_seventeenth() {
        // Each 1e-7 m above the last: 1.6e-6 m apart in all, inside EPSILON's 1e-5 m at 1000 m.
        let altitudes: Vec<f64> = (0..17).map(|i| 1000.0 + f64::from(i) * 1e-7).collect();
        assert!(equals(altitudes[0], altitudes[16]));
        let (s, rows, values) = streamed(&altitudes[..16]);
        let kinds = s.kinds.clone();
        let have = s.finish().expect("sixteen candidates fit the window");
        let want = reduce(&kinds, &rows, &values, &[]);
        assert_eq!(
            have.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
            want.iter().map(|v| v.to_bits()).collect::<Vec<_>>()
        );
        // The apogee is the first point, the first within EPSILON of the highest.
        assert_eq!(want[3], 3.0);
        let (s, _, _) = streamed(&altitudes);
        assert!(
            s.finish().is_none(),
            "a seventeenth candidate overflows the window"
        );
    }

    #[test]
    fn a_nan_altitude_leaves_the_figures_to_the_recorded_points() {
        let (s, rows, values) = streamed(&[0.0, 10.0, f64::NAN, 20.0, 5.0]);
        assert!(s.finish().is_none());
        // What the flight flown again reduces: the highest is read past the NaN, as FlightData does.
        let want = reduce(&s.kinds, &rows, &values, &[]);
        assert_eq!(want, [28.0, 1.0, 30.0, 24.0]);
    }
}
