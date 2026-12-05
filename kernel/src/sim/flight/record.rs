//! What a flight answers: its branches and warnings, why it failed or was refused, and
//! FlightData.calculateInterestingValues over a branch's points and events (`summarize`).
use crate::aero::math::{EPSILON, equals};
use crate::layout::{FlightEventRow, FlightHeader, FlightRow, FlightWarningRow};
use crate::sim::events::Kind;
use crate::sim::vector::Vec3;

/// One branch as it ended: the stage it is named for, what it recorded, and how it stopped.
pub struct BranchRecord {
    pub stage: u32,
    pub rows: Vec<FlightRow>,
    /// The custom expressions' values, the flight's count of them per row, row by row.
    pub values: Vec<f64>,
    /// Whether the branch has the expressions' types: the listener ran in it or in the branch it was copied from.
    pub expressions: bool,
    pub events: Vec<FlightEventRow>,
    pub end: u32,
    pub abort_cause: u32,
    pub end_time: f64,
}

/// A whole flight: the first branch's summary, every branch, and the flight's warnings.
pub struct FlightRecord {
    pub header: FlightHeader,
    pub branches: Vec<BranchRecord>,
    pub warnings: Vec<FlightWarningRow>,
    /// The custom expressions calculated, each branch's values holding this many per row.
    pub expression_count: usize,
}

/// A flight that failed: a NaN or a value out of range, as SimulationCalculationException and BugException report;
/// the FAIL_* check, and the value or vector its message prints, with the weight of a coordinate it prints.
#[derive(Clone, Copy, Debug)]
pub struct Failed {
    pub code: u32,
    pub value: Vec3,
    /// The printed coordinate's weight (FAIL_NAN_MOTOR_CG), NaN for the others.
    pub weight: f64,
}

impl Failed {
    pub(super) fn at(code: u32) -> Self {
        Self::with(code, Vec3::new(f64::NAN, f64::NAN, f64::NAN))
    }

    pub(super) fn with(code: u32, value: Vec3) -> Self {
        Self::weighted(code, value, f64::NAN)
    }

    pub(super) fn weighted(code: u32, value: Vec3, weight: f64) -> Self {
        Self {
            code,
            value,
            weight,
        }
    }
}

/// MathUtil.interpolate over two recorded columns.
fn interpolate(rows: &[FlightRow], range: fn(&FlightRow) -> f64, t: f64) -> f64 {
    let length = rows.len();
    if length <= 1 || t < rows[0].time || t > rows[length - 1].time + EPSILON {
        return f64::NAN;
    }
    let mut right = 1;
    while t > rows[right].time + EPSILON {
        right += 1;
    }
    let left = right - 1;
    let deltax = rows[right].time - rows[left].time;
    let deltay = range(&rows[right]) - range(&rows[left]);
    if deltax.abs() < EPSILON {
        if deltay < -EPSILON {
            return f64::NEG_INFINITY;
        } else if deltay > EPSILON {
            return f64::INFINITY;
        }
        return 0.0;
    }
    range(&rows[left]) + (t - rows[left].time) * deltay / deltax
}

/// DataBranch's running maximum: every stored value, a NaN taken only while nothing else has been.
fn maximum(rows: &[FlightRow], column: fn(&FlightRow) -> f64) -> f64 {
    let mut max = f64::NAN;
    for r in rows {
        let v = column(r);
        if max.is_nan() || v > max {
            max = v;
        }
    }
    max
}

/// FlightData.calculateInterestingValues over the recorded points and events.
pub fn summarize(
    rows: &[FlightRow],
    events: &[FlightEventRow],
    time_to_optimum: f64,
) -> FlightHeader {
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
    if rows.is_empty() {
        return h;
    }
    h.max_altitude = maximum(rows, |r| r.altitude);
    h.max_velocity = maximum(rows, |r| r.velocity_total);
    h.max_mach = maximum(rows, |r| r.mach_number);
    h.flight_time = rows[rows.len() - 1].time;
    let index = rows.iter().position(|r| equals(r.altitude, h.max_altitude));
    h.time_to_apogee = index.map_or(nan, |i| rows[i].time);
    let burnout = events.iter().rev().find(|e| e.kind == Kind::Burnout as u32);
    h.optimum_delay = match burnout {
        Some(b) if !time_to_optimum.is_nan() => time_to_optimum - b.time,
        _ => nan,
    };
    for e in events {
        if e.kind == Kind::LaunchRod as u32 {
            h.launch_rod_velocity = interpolate(rows, |r| r.velocity_total, e.time);
        } else if e.kind == Kind::RecoveryDeviceDeployment as u32 {
            h.deployment_velocity = interpolate(rows, |r| r.velocity_total, e.time);
        } else if e.kind == Kind::GroundHit as u32 {
            h.ground_hit_velocity = interpolate(rows, |r| r.velocity_total, e.time);
        }
    }
    // calculateMaxAcceleration, when the acceleration was ever recorded: up to the first deployment.
    if rows.iter().any(|r| !r.acceleration_total.is_nan()) {
        let mut end = f64::MAX;
        for e in events {
            if e.kind == Kind::RecoveryDeviceDeployment as u32 && e.time < end {
                end = e.time;
            }
        }
        let mut max = 0.0;
        for r in rows {
            if r.time >= end {
                break;
            }
            let a = r.acceleration_total;
            if a > max {
                max = a;
            }
        }
        h.max_acceleration = max;
    }
    h
}

/// Why a flight gave no answer: the status, and for STATUS_FLIGHT_FAILED the check that stopped it.
#[derive(Clone, Copy, Debug)]
pub struct Refused {
    pub status: u32,
    pub failure: Option<Failed>,
}

impl Refused {
    pub fn status(status: u32) -> Self {
        Self {
            status,
            failure: None,
        }
    }

    /// The answer's header: the status, and the failed check with what it printed.
    pub fn header(&self) -> FlightHeader {
        let mut h = FlightHeader {
            status: self.status,
            ..FlightHeader::default()
        };
        if let Some(f) = self.failure {
            h.failure = f.code;
            h.failure_x = f.value.x;
            h.failure_y = f.value.y;
            h.failure_z = f.value.z;
            h.failure_w = f.weight;
        }
        h
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn row(time: f64, altitude: f64, velocity: f64, acceleration: f64) -> FlightRow {
        let mut r = FlightRow::nan();
        r.time = time;
        r.altitude = altitude;
        r.velocity_total = velocity;
        r.acceleration_total = acceleration;
        r.mach_number = velocity / 340.0;
        r
    }

    #[test]
    fn the_summary_reads_the_recorded_points_as_flight_data_does() {
        let rows = [
            row(0.0, 0.0, 0.0, f64::NAN),
            row(0.5, 10.0, 40.0, 80.0),
            row(1.0, 30.0, 30.0, 20.0),
            row(1.5, 31.0, 5.0, 9.8),
            row(2.0, 30.5, 4.0, 9.8),
        ];
        let events = [
            FlightEventRow {
                kind: Kind::LaunchRod as u32,
                time: 0.25,
                ..FlightEventRow::default()
            },
            FlightEventRow {
                kind: Kind::Burnout as u32,
                time: 0.8,
                ..FlightEventRow::default()
            },
        ];
        let h = summarize(&rows, &events, 1.5);
        assert_eq!(h.max_altitude, 31.0);
        assert_eq!(h.time_to_apogee, 1.5);
        assert_eq!(h.max_velocity, 40.0);
        assert_eq!(h.max_acceleration, 80.0);
        assert_eq!(h.launch_rod_velocity, 20.0);
        assert_eq!(h.optimum_delay, 1.5 - 0.8);
        assert_eq!(h.flight_time, 2.0);
        assert!(h.ground_hit_velocity.is_nan());
        assert_eq!(maximum(&rows, |r| r.acceleration_total), 80.0);
    }

    #[test]
    fn the_summary_stops_the_acceleration_at_the_first_deployment_and_reads_the_last_one() {
        let rows = [
            row(0.0, 0.0, 0.0, 5.0),
            row(1.0, 10.0, 20.0, 30.0),
            row(2.0, 15.0, 10.0, 90.0),
            row(3.0, 12.0, 6.0, 40.0),
        ];
        let deploy = |time: f64| FlightEventRow {
            kind: Kind::RecoveryDeviceDeployment as u32,
            time,
            ..FlightEventRow::default()
        };
        let h = summarize(&rows, &[deploy(1.5), deploy(2.5)], f64::NAN);
        // The 90 at t = 2 comes after the first deployment (1.5), so it is not the flight's maximum.
        assert_eq!(h.max_acceleration, 30.0);
        // The deployment velocity is the last deployment event's, interpolated at its time.
        assert_eq!(h.deployment_velocity, 8.0);
    }
}
