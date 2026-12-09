//! The thrust-curve motor the facade builds from a MotorSpec (OpenRocketEngine.applyMotor and
//! motor/ThrustCurveMotor.java): mass and CG come from the curve's CG points, read at a motor time.
use super::math::{Coord, equals};
use super::text::js_number;

/// ThrustCurveMotor.MAX_THRUST.
const MAX_THRUST: f64 = 10e6;

#[derive(Clone, Debug)]
pub struct CurveMotor {
    pub designation: String,
    pub diameter: f64,
    pub length: f64,
    pub time: Vec<f64>,
    pub thrust: Vec<f64>,
    pub cg: Vec<Coord>,
}

/// A MotorSpec's fields, as the contract carries them.
pub struct MotorSpec<'a> {
    pub designation: &'a str,
    pub diameter: f64,
    pub length: f64,
    pub times: &'a [f64],
    pub thrusts: &'a [f64],
    pub masses: &'a [f64],
    pub cg_x: f64,
}

impl CurveMotor {
    /// OpenRocketEngine.applyMotor's checks, then ThrustCurveMotor.Builder.build's.
    pub fn from_spec(spec: &MotorSpec) -> Result<CurveMotor, String> {
        let MotorSpec {
            designation,
            diameter,
            length,
            times,
            thrusts,
            masses,
            cg_x,
        } = *spec;
        if times.len() < 2 || thrusts.len() != times.len() || masses.len() != times.len() {
            return Err(format!(
                "motor {designation}: times/thrusts/masses must be the same length and at least 2 (got {}/{}/{})",
                times.len(),
                thrusts.len(),
                masses.len()
            ));
        }
        if !(diameter > 0.0) || !(length > 0.0) || !cg_x.is_finite() {
            return Err(format!(
                "motor {designation}: diameter/length must be > 0 and cgX finite"
            ));
        }
        for i in 0..times.len() {
            if !times[i].is_finite()
                || !thrusts[i].is_finite()
                || !masses[i].is_finite()
                || masses[i] < 0.0
            {
                return Err(format!(
                    "motor {designation}: non-finite or negative sample at {i}"
                ));
            }
            if i > 0 && times[i] < times[i - 1] {
                return Err(format!(
                    "motor {designation}: times must be non-decreasing at {i}"
                ));
            }
        }
        for i in 0..times.len() - 1 {
            if times[i + 1] <= times[i] {
                return Err(format!(
                    "Two thrust values for single time point, time[{i}]={}",
                    js_number(times[i])
                ));
            }
        }
        if !equals(times[0], 0.0) {
            return Err(format!("Curve starts at time {}", js_number(times[0])));
        }
        for &t in thrusts {
            if t < 0.0 {
                return Err("Negative thrust.".into());
            }
            if t > MAX_THRUST || t.is_nan() {
                return Err(format!("Invalid thrust {}", js_number(t)));
            }
        }
        let cg: Vec<Coord> = masses
            .iter()
            .map(|&m| Coord::new(cg_x, 0.0, 0.0, m))
            .collect();
        for c in &cg {
            if c.x < 0.0 {
                return Err(format!(
                    "Invalid CG position {}: CG is below the start of the motor.",
                    js_number(c.x)
                ));
            }
            if c.x > length {
                return Err(format!(
                    "Invalid CG position: {}: CG is above the end of the motor.",
                    js_number(c.x)
                ));
            }
        }
        Ok(CurveMotor {
            designation: designation.to_string(),
            diameter,
            length,
            time: times.to_vec(),
            thrust: thrusts.to_vec(),
            cg,
        })
    }

    /// getPseudoIndex: the index of the sample at or before the time, plus the fraction to the next.
    fn pseudo_index(&self, motor_time: f64) -> f64 {
        if self.time.is_empty() || 0.0 > motor_time {
            return f64::NAN;
        }
        let lower = self.index(motor_time);
        lower as f64 + self.index_fraction(motor_time, lower)
    }

    fn index(&self, motor_time: f64) -> usize {
        let (mut lower, mut upper) = (0, 0);
        while upper < self.time.len() && motor_time >= self.time[upper] {
            lower = upper;
            upper += 1;
        }
        lower
    }

    fn index_fraction(&self, motor_time: f64, index: usize) -> f64 {
        const SNAP_DISTANCE: f64 = 0.0001;
        let upper = index + 1;
        if upper == self.time.len() {
            return 0.0;
        }
        let lower_time = self.time[index];
        let upper_time = self.time[upper];
        let fraction = (motor_time - lower_time) / (upper_time - lower_time);
        if SNAP_DISTANCE > fraction {
            return 0.0;
        }
        if 1.0 - SNAP_DISTANCE < fraction {
            return 1.0;
        }
        fraction
    }

    fn interpolate_center_of_mass(&self, pseudo_index: f64) -> Coord {
        const SNAP_TOLERANCE: f64 = 0.0001;
        let upper_frac = pseudo_index % 1.0;
        let lower_frac = 1.0 - upper_frac;
        let lower_index = pseudo_index.trunc();
        let upper_index = lower_index + 1.0;
        let at = |i: f64| -> Coord {
            if i.is_nan() || i < 0.0 || i as usize >= self.cg.len() {
                Coord::NAN
            } else {
                self.cg[i as usize]
            }
        };
        if SNAP_TOLERANCE > 1.0 - lower_frac {
            return at(lower_index);
        }
        if SNAP_TOLERANCE > upper_frac {
            return at(upper_index);
        }
        at(lower_index)
            .multiply(lower_frac)
            .add(&at(upper_index).multiply(upper_frac))
    }

    pub fn total_mass(&self, motor_time: f64) -> f64 {
        self.interpolate_center_of_mass(self.pseudo_index(motor_time))
            .w
    }

    pub fn cm_x(&self, motor_time: f64) -> f64 {
        self.interpolate_center_of_mass(self.pseudo_index(motor_time))
            .x
    }
}
