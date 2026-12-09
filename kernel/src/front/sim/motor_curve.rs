//! The facade's free motor reads (OpenRocketEngine.getMotorStatistics and getMotorSimilarity): a bare thrust curve
//! built as curveMotor builds it, through ThrustCurveMotor.Builder.build's checks and computeStatistics, and two such
//! curves compared by utils/MotorCorrelation. Every sum and product is in Java's order; an error carries the Java
//! exception's message.
use crate::front::math::{equals, jmax, jmin};
use crate::front::text::java_double;

/// ThrustCurveMotor.MAX_THRUST (N).
const MAX_THRUST: f64 = 10.0e6;

/// Motor.MARGINAL_THRUST: the share of peak thrust that bounds the burn.
const MARGINAL_THRUST: f64 = 0.05;

/// ThrustCurveMotor's snap: a pseudo index this close to a sample is the sample.
const SNAP: f64 = 0.0001;

/// Arrays.toString of a double[].
fn java_array(values: &[f64]) -> String {
    let parts: Vec<String> = values.iter().map(|&v| java_double(v)).collect();
    format!("[{}]", parts.join(", "))
}

/// MathUtil.map: the value's place in one range carried to another.
fn map(value: f64, from_min: f64, from_max: f64, to_min: f64, to_max: f64) -> Result<f64, String> {
    if equals(to_min, to_max) {
        return Ok(to_min);
    }
    if equals(from_min, from_max) {
        return Err(format!(
            "from range is singular and to range is not: value={} fromMin={} fromMax={}toMin={} toMax={}",
            java_double(value),
            java_double(from_min),
            java_double(from_max),
            java_double(to_min),
            java_double(to_max)
        ));
    }
    Ok(((value - from_min) / (from_max - from_min)) * (to_max - to_min) + to_min)
}

/// What getMotorStatistics answers; None is the JSON null a non-finite figure is written as.
#[derive(Clone, Copy, Debug)]
pub struct MotorStatistics {
    pub burn_time: Option<f64>,
    pub average_thrust: Option<f64>,
    pub max_thrust: Option<f64>,
    pub total_impulse: Option<f64>,
}

/// A ThrustCurveMotor reduced to what these reads use: its samples and the statistics build computes.
pub struct ThrustCurve {
    time: Vec<f64>,
    thrust: Vec<f64>,
    pub max_thrust: f64,
    pub burn_time_estimate: f64,
    pub average_thrust: f64,
    pub total_impulse: f64,
}

impl ThrustCurve {
    /// OpenRocketEngine.curveMotor's checks, then ThrustCurveMotor.Builder.build's (its CG points, 0.05 m of a 0.1 m
    /// motor weighing 0.1 kg, pass every CG check), then computeStatistics.
    pub fn build(name: &str, times: &[f64], thrusts: &[f64]) -> Result<ThrustCurve, String> {
        if times.len() < 2 || thrusts.len() != times.len() {
            return Err(format!(
                "motor curve {name}: times/thrusts must be the same length and at least 2"
            ));
        }
        for i in 0..times.len() {
            if !times[i].is_finite() || !thrusts[i].is_finite() || thrusts[i] < 0.0 {
                return Err(format!(
                    "motor curve {name}: non-finite or negative sample at {i}"
                ));
            }
            if i > 0 && times[i] < times[i - 1] {
                return Err(format!(
                    "motor curve {name}: times must be non-decreasing at {i}"
                ));
            }
        }
        for i in 0..times.len() - 1 {
            if times[i + 1] <= times[i] {
                return Err(format!(
                    "Two thrust values for single time point, time[{i}]={}, thrust={}; time[{}]={}, thrust={}",
                    java_double(times[i]),
                    java_double(thrusts[i]),
                    i + 1,
                    java_double(times[i + 1]),
                    java_double(thrusts[i + 1])
                ));
            }
        }
        if !equals(times[0], 0.0) {
            return Err(format!("Curve starts at time {}", java_double(times[0])));
        }
        for &t in thrusts {
            if t < 0.0 {
                return Err("Negative thrust.".into());
            }
            if t > MAX_THRUST || t.is_nan() {
                return Err(format!("Invalid thrust {}", java_double(t)));
            }
        }
        let (max_thrust, burn_time_estimate, average_thrust, total_impulse) =
            compute_statistics(times, thrusts)?;
        Ok(ThrustCurve {
            time: times.to_vec(),
            thrust: thrusts.to_vec(),
            max_thrust,
            burn_time_estimate,
            average_thrust,
            total_impulse,
        })
    }

    /// getThrust at each of a rising run of motor times: getPseudoIndex, then interpolateAtIndex. getIndex scans from
    /// the first sample at every call; with the times rising, the sample it stops at only moves forward, so the scan
    /// resumes where the last one stopped and finds the same index.
    fn thrust_reader(&self) -> impl FnMut(f64) -> f64 + '_ {
        let mut upper = 0;
        move |motor_time| {
            if 0.0 > motor_time {
                return interpolate_at_index(&self.thrust, f64::NAN);
            }
            while upper < self.time.len() && motor_time >= self.time[upper] {
                upper += 1;
            }
            let lower = upper.saturating_sub(1);
            interpolate_at_index(
                &self.thrust,
                lower as f64 + index_fraction(&self.time, motor_time, lower),
            )
        }
    }
}

/// getIndexFraction: the way from the sample to the next, snapped to either end.
fn index_fraction(time: &[f64], motor_time: f64, index: usize) -> f64 {
    let upper = index + 1;
    if upper == time.len() {
        return 0.0;
    }
    let lower_time = time[index];
    let upper_time = time[upper];
    let fraction = (motor_time - lower_time) / (upper_time - lower_time);
    if SNAP > fraction {
        return 0.0;
    }
    if 1.0 - SNAP < fraction {
        return 1.0;
    }
    fraction
}

/// interpolateAtIndex; Java's (int) of a NaN index is 0.
fn interpolate_at_index(values: &[f64], pseudo_index: f64) -> f64 {
    let lower_index = if pseudo_index.is_nan() {
        0
    } else {
        pseudo_index.trunc() as usize
    };
    let upper_index = lower_index + 1;
    let lower_frac = pseudo_index - lower_index as f64;
    let upper_frac = 1.0 - lower_frac;
    if SNAP > lower_frac {
        return values[lower_index];
    }
    if SNAP > upper_frac {
        return values[upper_index];
    }
    values[lower_index] * upper_frac + values[upper_index] * lower_frac
}

/// ThrustCurveMotor.computeStatistics: burn time between the crossings of 5% of peak, the impulse over the whole
/// curve. Answers the peak thrust, the burn time, the average thrust and the total impulse.
fn compute_statistics(time: &[f64], thrust: &[f64]) -> Result<(f64, f64, f64, f64), String> {
    let mut max_thrust = 0.0;
    for &t in thrust {
        if t > max_thrust {
            max_thrust = t;
        }
    }
    let thrust_limit = max_thrust * MARGINAL_THRUST;
    let n = thrust.len();

    let burn_start = if thrust[0] >= thrust_limit {
        time[0]
    } else {
        let Some(start_pos) = (1..n).find(|&i| thrust[i] >= thrust_limit) else {
            return Err(format!(
                "Could not compute burn start time, maxThrust={} limit={} thrust={}",
                java_double(max_thrust),
                java_double(thrust_limit),
                java_array(thrust)
            ));
        };
        if equals(thrust[start_pos - 1], thrust[start_pos]) {
            (time[start_pos - 1] + time[start_pos]) / 2.0
        } else {
            map(
                thrust_limit,
                thrust[start_pos - 1],
                thrust[start_pos],
                time[start_pos - 1],
                time[start_pos],
            )?
        }
    };

    let burn_end = if thrust[n - 1] >= thrust_limit {
        time[time.len() - 1]
    } else {
        let Some(end_pos) = (0..n - 1).rev().find(|&i| thrust[i] >= thrust_limit) else {
            return Err(format!(
                "Could not compute burn end time, maxThrust={} limit={} thrust={}",
                java_double(max_thrust),
                java_double(thrust_limit),
                java_array(thrust)
            ));
        };
        if equals(thrust[end_pos], thrust[end_pos + 1]) {
            (time[end_pos] + time[end_pos + 1]) / 2.0
        } else {
            map(
                thrust_limit,
                thrust[end_pos],
                thrust[end_pos + 1],
                time[end_pos],
                time[end_pos + 1],
            )?
        }
    };

    let burn_time_estimate = jmax(burn_end - burn_start, 0.0);

    let mut total_impulse = 0.0;
    let mut average_thrust = 0.0;
    for i in 0..time.len() - 1 {
        let (t0, t1) = (time[i], time[i + 1]);
        let (f0, f1) = (thrust[i], thrust[i + 1]);
        total_impulse += ((t1 - t0) * (f0 + f1)) / 2.0;
        if t0 < burn_start && t1 > burn_start {
            let f_start = map(burn_start, t0, t1, f0, f1)?;
            average_thrust += ((f_start + f1) / 2.0) * (t1 - burn_start);
        } else if t0 >= burn_start && t1 <= burn_end {
            average_thrust += ((f0 + f1) / 2.0) * (t1 - t0);
        } else if t0 < burn_end && t1 > burn_end {
            let f_end = map(burn_end, t0, t1, f0, f1)?;
            average_thrust += ((f0 + f_end) / 2.0) * (burn_end - t0);
        }
    }
    if burn_time_estimate > 0.0 {
        average_thrust /= burn_time_estimate;
    } else {
        average_thrust = 0.0;
    }
    Ok((
        max_thrust,
        burn_time_estimate,
        average_thrust,
        total_impulse,
    ))
}

fn figure(v: f64) -> Option<f64> {
    v.is_finite().then_some(v)
}

/// getMotorStatistics: Err is the facade's error envelope's message for a curve it cannot read.
pub fn motor_statistics(times: &[f64], thrusts: &[f64]) -> Result<MotorStatistics, String> {
    let m = ThrustCurve::build("statistics", times, thrusts)?;
    Ok(MotorStatistics {
        burn_time: figure(m.burn_time_estimate),
        average_thrust: figure(m.average_thrust),
        max_thrust: figure(m.max_thrust),
        total_impulse: figure(m.total_impulse),
    })
}

/// MotorCorrelation.diff: the smaller over the larger, 1 when both are zero.
fn diff(a: f64, b: f64) -> f64 {
    let min = jmin(a, b);
    let max = jmax(a, b);
    if equals(max, 0.0) {
        return 1.0;
    }
    min / max
}

/// MotorCorrelation.crossCorrelation: both curves sampled every 0.01 s over 1000 s.
fn cross_correlation(m1: &ThrustCurve, m2: &ThrustCurve) -> Result<f64, String> {
    let mut thrust1_at = m1.thrust_reader();
    let mut thrust2_at = m2.thrust_reader();
    let (mut auto1, mut auto2, mut cross) = (0.0, 0.0, 0.0);
    let mut t = 0.0;
    while t < 1000.0 {
        let thrust1 = thrust1_at(t);
        let thrust2 = thrust2_at(t);
        if thrust1 < 0.0 || thrust2 < 0.0 {
            return Err(format!(
                "Negative thrust, t1={} t2={}",
                java_double(thrust1),
                java_double(thrust2)
            ));
        }
        auto1 += thrust1 * thrust1;
        auto2 += thrust2 * thrust2;
        cross += thrust1 * thrust2;
        t += 0.01;
    }
    let auto = jmax(auto1, auto2);
    if equals(auto, 0.0) {
        return Ok(1.0);
    }
    Ok(cross / auto)
}

/// getMotorSimilarity: MotorCorrelation.similarity of the two curves, 0 to 1. Err for a curve it cannot read.
pub fn motor_similarity(
    times1: &[f64],
    thrusts1: &[f64],
    times2: &[f64],
    thrusts2: &[f64],
) -> Result<f64, String> {
    let m1 = ThrustCurve::build("a", times1, thrusts1)?;
    let m2 = ThrustCurve::build("b", times2, thrusts2)?;
    let mut d = cross_correlation(&m1, &m2)?;
    d = jmin(d, diff(m1.average_thrust, m2.average_thrust));
    d = jmin(d, 2.0 * diff(m1.burn_time_estimate, m2.burn_time_estimate));
    d = jmin(d, diff(m1.total_impulse, m2.total_impulse));
    Ok(d)
}
