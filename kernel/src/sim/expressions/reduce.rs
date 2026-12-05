//! A batch's expression figures: reduced as the first branch's points become final, or over its recorded points.
use crate::aero::math::equals;
use crate::layout::{FlightRow, REDUCE_APOGEE, REDUCE_FINAL, REDUCE_MAX, REDUCE_MIN};
use crate::sim::summary::{PeakWindow, peaks};

/// A batch's figures for its expressions, each reduced over the first branch's points as they become final: the
/// largest and smallest finite value, the last finite one, and the value at the apogee FlightData reads (the first
/// point whose altitude equals the highest within MathUtil.EPSILON). The apogee's candidates are kept in the summary's
/// window (sim/summary.rs `PeakWindow`), each carrying the expressions' values there; a flight that would need more is
/// flown again in full, as its summary is.
pub struct Reducer {
    kinds: Vec<u32>,
    figures: Vec<f64>,
    max_altitude: f64,
    peaks: PeakWindow,
    exact: bool,
}

impl Reducer {
    pub fn new(kinds: &[u32]) -> Self {
        let n = kinds.len();
        Self {
            kinds: kinds.to_vec(),
            figures: vec![f64::NAN; n],
            max_altitude: f64::NAN,
            peaks: PeakWindow::new(n, peaks()),
            exact: true,
        }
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

/// The figures over a branch's recorded points and their expression values, `n` per point: what `Reducer` streams.
pub fn reduce(kinds: &[u32], rows: &[FlightRow], values: &[f64]) -> Vec<f64> {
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
        }
    }
    figures
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::environment::JavaRandom;
    #[test]
    fn the_streamed_figures_are_the_recorded_ones() {
        let kinds = [REDUCE_MAX, REDUCE_MIN, REDUCE_FINAL, REDUCE_APOGEE];
        let mut random = JavaRandom::new(3);
        for case in 0..200 {
            let n = 1 + (random.next_double() * 80.0) as usize;
            let mut rows = Vec::new();
            let mut values = Vec::new();
            for i in 0..n {
                let mut r = FlightRow::nan();
                r.time = i as f64;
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
            let mut s = Reducer::new(&kinds);
            for (i, r) in rows.iter().enumerate() {
                s.point(r, &values[i * kinds.len()..(i + 1) * kinds.len()]);
            }
            let want = reduce(&kinds, &rows, &values);
            if let Some(have) = s.finish() {
                let same = have
                    .iter()
                    .zip(&want)
                    .all(|(a, b)| a.to_bits() == b.to_bits());
                assert!(same, "case {case}: streamed {have:?}, recorded {want:?}");
            }
        }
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
        let want = reduce(&kinds, &rows, &values);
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
        let want = reduce(&s.kinds, &rows, &values);
        assert_eq!(want, [28.0, 1.0, 30.0, 24.0]);
    }
}
