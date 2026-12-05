//! The flight stepper: currentStepper.step's choice of stepper, AbstractRKSimulationStepper.computeTimeStep, and
//! RK4SimulationStepper's and RK6SimulationStepper's steps.
use super::record::Failed;
use super::state::{Derivatives, Kinematics};
use super::{Flight, MIN_TIME_STEP, RK, Stepper};
use crate::aero::conditions::Conditions;
use crate::aero::math::mmax;
use crate::layout::{FAIL_BACKWARDS, FAIL_NAN_TIME_STEP, FAIL_VALUES_TOO_LARGE, STEPPER_RK6};
use crate::sim::vector::{Quat, Vec3};
use core::f64::consts::PI;

fn max_roll_step_angle() -> f64 {
    2.0 * 28.32 * PI / 180.0
}

fn max_roll_rate_change() -> f64 {
    2.0 * PI / 180.0
}

fn max_pitch_yaw_change() -> f64 {
    4.0 * PI / 180.0
}

impl Flight<'_> {
    /// currentStepper.step.
    pub(super) fn step(&mut self, max_time_step: f64) -> Result<(), Failed> {
        match self.stepper {
            Stepper::Flight if self.settings.stepper == STEPPER_RK6 => self.rk6_step(max_time_step),
            Stepper::Flight => self.rk4_step(max_time_step),
            Stepper::Landing | Stepper::Tumble => self.euler_step(max_time_step),
            Stepper::Ground => self.ground_step(max_time_step),
        }
    }

    /// computeTimeStep: the smallest of the step limits, snapped to the next event when close to it. It reads the
    /// first stage's evaluation at the status `k0`: the flight conditions' roll rate (`c`, which depends on `k0` alone,
    /// so any evaluation at it gives the same), the store's lateral pitch rate and last step, and the angular
    /// acceleration `k1.ra` turned into rocket coordinates by the status' orientation.
    fn time_step(
        &self,
        max_time_step: f64,
        c: &Conditions,
        k0: &Kinematics,
        k1: &Derivatives,
    ) -> f64 {
        let s = &self.stores[RK];
        let rot_rc = k0.orientation.inv_rotate(k1.ra);
        let mut dt = [f64::MAX; 8];
        dt[0] = mmax(self.settings.time_step, MIN_TIME_STEP);
        dt[1] = max_time_step;
        dt[2] = self.settings.max_angle_step / s.lateral_pitch_rate;
        dt[3] = (max_roll_step_angle() / c.roll_rate).abs();
        dt[4] = (max_roll_rate_change() / rot_rc.z).abs();
        dt[5] = (max_pitch_yaw_change() / mmax(rot_rc.x.abs(), rot_rc.y.abs())).abs();
        if !self.branch.rod_cleared {
            dt[0] /= 5.0;
            dt[6] = self.settings.rod_length / k1.v.length() / 10.0;
        }
        dt[7] = 1.5 * s.time_step;
        let mut time_step = f64::MAX;
        for d in dt {
            if d < time_step {
                time_step = d;
            }
        }
        let min_time_step = self.settings.time_step / 20.0;
        if (max_time_step - time_step).abs() < min_time_step {
            time_step = max_time_step;
        }
        if time_step < min_time_step {
            time_step = min_time_step;
        }
        time_step
    }

    /// The start of an RK step, RK4's and RK6's alike: the point stored, the first stage evaluated at the status, and
    /// the step decided and stored. None when a NaN step has recorded the point and settled the rocket on the ground.
    fn begin_rk_step(
        &mut self,
        max_time_step: f64,
    ) -> Result<Option<(Kinematics, Derivatives, f64)>, Failed> {
        self.store_status();
        let k0 = self.kinematics();
        let c = self.conditions(&k0)?;
        let k1 = self.acceleration(&k0)?;
        if max_time_step.is_nan() {
            self.stores[RK].time_step = max_time_step;
            self.store_data();
            self.landed_values()?;
            return Ok(None);
        }
        let h = self.time_step(max_time_step, &c, &k0, &k1);
        self.stores[RK].time_step = h;
        self.store_data();
        if h.is_nan() {
            return Err(Failed::at(FAIL_NAN_TIME_STEP));
        }
        Ok(Some((k0, k1, h)))
    }

    /// RK4SimulationStepper.step; a NaN step records the point and settles the rocket on the ground.
    fn rk4_step(&mut self, max_time_step: f64) -> Result<(), Failed> {
        let Some((k0, k1, h)) = self.begin_rk_step(max_time_step)? else {
            return Ok(());
        };

        let half = |k: &Derivatives, scale: f64| Kinematics {
            time: k0.time + scale,
            position: k0.position.add_scaled(k.v, scale),
            velocity: k0.velocity.add_scaled(k.a, scale),
            orientation: k0
                .orientation
                .multiply_left(Quat::rotation(k.rv.multiply(scale))),
            rotation: k0.rotation.add_scaled(k.ra, scale),
        };
        let k2 = self.acceleration(&half(&k1, h / 2.0))?;
        let k3 = self.acceleration(&half(&k2, h / 2.0))?;
        let k4 = self.acceleration(&half(&k3, h))?;

        let delta = Derivatives {
            a: Vec3::rk4(k1.a, k2.a, k3.a, k4.a, h / 6.0),
            v: Vec3::rk4(k1.v, k2.v, k3.v, k4.v, h / 6.0),
            ra: Vec3::rk4(k1.ra, k2.ra, k3.ra, k4.ra, h / 6.0),
            rv: Vec3::rk4(k1.rv, k2.rv, k3.rv, k4.rv, h / 6.0),
        };
        self.end_rk_step(&delta, h)
    }

    /// The end of an RK step, RK4's and RK6's alike: the step's change (each derivative's weighted sum times the
    /// step) added to the velocity, position and rotation, the orientation turned by it, then the world position,
    /// the time moved on, and the range check.
    fn end_rk_step(&mut self, delta: &Derivatives, h: f64) -> Result<(), Failed> {
        self.branch.velocity = self.branch.velocity.plus(delta.a);
        self.branch.position = self.branch.position.plus(delta.v);
        self.branch.rotation = self.branch.rotation.plus(delta.ra);
        self.branch.orientation = self
            .branch
            .orientation
            .multiply_left(Quat::rotation(delta.rv))
            .normalize_if_necessary();
        self.branch.world = self
            .settings
            .geodetic
            .add_coordinate(self.settings.site, self.branch.position);
        if !(0.0 <= h) {
            return Err(Failed::with(
                FAIL_BACKWARDS,
                Vec3::new(h, f64::NAN, f64::NAN),
            ));
        }
        self.branch.time += h;
        if self.branch.velocity.length2() > 1.0e18
            || self.branch.position.length2() > 1.0e18
            || self.branch.rotation.length2() > 1.0e18
        {
            return Err(Failed::at(FAIL_VALUES_TOO_LARGE));
        }
        Ok(())
    }

    /// One RK6 point: the status at `time` with each term's derivatives, scaled by the step times its weight,
    /// added in turn, the orientation turned by each in turn (RK6SimulationStepper's `addScaled` chains).
    fn rk6_point(k0: &Kinematics, time: f64, h: f64, terms: &[(&Derivatives, f64)]) -> Kinematics {
        let mut k = Kinematics { time, ..*k0 };
        for &(d, w) in terms {
            k.position = k.position.add_scaled(d.v, h * w);
            k.velocity = k.velocity.add_scaled(d.a, h * w);
            k.orientation = k
                .orientation
                .multiply_left(Quat::rotation(d.rv.multiply(h * w)));
            k.rotation = k.rotation.add_scaled(d.ra, h * w);
        }
        k
    }

    /// RK6SimulationStepper.step: Mechee and Rajihy's seven-stage method, the step decided after the first stage.
    fn rk6_step(&mut self, max_time_step: f64) -> Result<(), Failed> {
        let Some((k0, k1, h)) = self.begin_rk_step(max_time_step)? else {
            return Ok(());
        };
        let t = k0.time;
        let k2 = self.acceleration(&Self::rk6_point(&k0, t + h / 3.0, h, &[(&k1, 1.0 / 3.0)]))?;
        let k3 = self.acceleration(&Self::rk6_point(
            &k0,
            t + h * 2.0 / 3.0,
            h,
            &[(&k2, 2.0 / 3.0)],
        ))?;
        let k4 = self.acceleration(&Self::rk6_point(
            &k0,
            t + h * 1.0 / 3.0,
            h,
            &[(&k1, 1.0 / 12.0), (&k2, 1.0 / 3.0), (&k3, -1.0 / 12.0)],
        ))?;
        let k5 = self.acceleration(&Self::rk6_point(
            &k0,
            t + h * 1.0 / 2.0,
            h,
            &[
                (&k1, -1.0 / 16.0),
                (&k2, 9.0 / 8.0),
                (&k3, -3.0 / 16.0),
                (&k4, -3.0 / 8.0),
            ],
        ))?;
        let k6 = self.acceleration(&Self::rk6_point(
            &k0,
            t + h * 1.0 / 2.0,
            h,
            &[
                (&k2, 9.0 / 8.0),
                (&k3, -3.0 / 8.0),
                (&k4, -3.0 / 4.0),
                (&k5, 1.0 / 2.0),
            ],
        ))?;
        let k7 = self.acceleration(&Self::rk6_point(
            &k0,
            t + h,
            h,
            &[
                (&k1, 9.0 / 44.0),
                (&k2, -9.0 / 11.0),
                (&k3, 63.0 / 44.0),
                (&k4, 18.0 / 11.0),
                (&k6, -16.0 / 11.0),
            ],
        ))?;
        // y + h (11/120 k1 + 27/40 k3 + 27/40 k4 - 4/15 k5 - 4/15 k6 + 11/120 k7), summed in that order from zero.
        let sum = |f: fn(&Derivatives) -> Vec3| {
            Vec3::ZERO
                .add_scaled(f(&k1), 11.0 / 120.0)
                .add_scaled(f(&k3), 27.0 / 40.0)
                .add_scaled(f(&k4), 27.0 / 40.0)
                .add_scaled(f(&k5), -4.0 / 15.0)
                .add_scaled(f(&k6), -4.0 / 15.0)
                .add_scaled(f(&k7), 11.0 / 120.0)
                .multiply(h)
        };
        let delta = Derivatives {
            a: sum(|d| d.a),
            v: sum(|d| d.v),
            ra: sum(|d| d.ra),
            rv: sum(|d| d.rv),
        };
        self.end_rk_step(&delta, h)
    }
}
