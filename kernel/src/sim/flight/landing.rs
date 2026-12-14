//! The steppers after the flight phase: BasicLandingStepper and BasicTumbleStepper (AbstractEulerStepper),
//! GroundStepper, and landedValues, which settles the rocket on the ground.
use super::dynamics::Forces;
use super::record::Failed;
use super::{Flight, MIN_TIME_STEP, Stepper};
use crate::aero::conditions::Conditions;
use crate::aero::math::{EPSILON, jmax, jmin, pow2};
use crate::layout::ABORT_ACTIVE_MASS_ZERO;
use crate::sim::vector::{Quat, Vec3};

/// AbstractEulerStepper.RECOVERY_TIME_STEP (s).
const RECOVERY_TIME_STEP: f64 = 0.5;
/// BasicTumbleStepper's drag coefficients of a tumbling fin and body (the technical documentation).
const TUMBLE_CD_FIN: f64 = 1.42;
const TUMBLE_CD_BODY: f64 = 0.56;

impl Flight<'_> {
    /// landedValues: the current stepper's store holds a rocket sitting on the ground, and the rocket is put there.
    pub(super) fn landed_values(&mut self) -> Result<(), Failed> {
        let k = self.kinematics();
        let slot = self.slot();
        self.stores[slot].time_step = f64::NAN;
        let mut c = self.conditions(&k)?;
        c.set_aoa(f64::NAN);
        c.set_roll_rate(0.0);
        c.set_pitch_rate(0.0);
        c.set_yaw_rate(0.0);
        self.check_structure()?;
        let (mut rocket, motor) = self.motors.rocket_mass(self.branch.time);
        Self::check_motor(&motor)?;
        self.extend_mass(&k, &mut rocket);
        let gravity = self
            .settings
            .gravity
            .gravity(self.branch.world.lat, self.branch.world.alt);
        let store = &mut self.stores[slot];
        store.conditions = Some(c);
        store.forces = Some(Forces::fresh(
            f64::NAN,
            f64::NAN,
            f64::NAN,
            f64::NAN,
            f64::NAN,
        ));
        store.motor_mass = Some(motor);
        store.rocket_mass = Some(rocket);
        store.gravity = gravity;
        store.thrust_force = 0.0;
        store.thrust_correction = 0.0;
        store.drag_force = 0.0;
        store.coriolis = Some(Vec3::ZERO);
        store.acceleration = Some((Vec3::ZERO, Vec3::ZERO, Quat::IDENTITY));
        self.branch.position = Vec3::new(self.branch.position.x, self.branch.position.y, 0.0);
        self.branch.velocity = Vec3::ZERO;
        Ok(())
    }

    /// BasicLandingStepper.computeCD over the deployed devices, in deployment order, or BasicTumbleStepper.computeCD.
    fn euler_cd(&self) -> f64 {
        let ref_area = self.model.header.reference_area;
        if self.stepper == Stepper::Tumble {
            let h = &self.model.header;
            return (TUMBLE_CD_FIN * h.tumble_fin_area + TUMBLE_CD_BODY * h.tumble_body_area)
                / ref_area;
        }
        // A device of a stage this branch left has no copies in its instance map, and adds nothing.
        let mut cd = 0.0;
        for &d in &self.branch.deployed {
            if let Some(r) = self.recovery.iter().find(|r| r.id == d) {
                cd += f64::from(r.instances) * r.cd * r.area / ref_area;
            }
        }
        cd
    }

    /// AbstractEulerStepper.calculateAcceleration at the status: drag against the air velocity, gravity and
    /// Coriolis, into the Euler store; the linear acceleration out.
    fn euler_acceleration(&mut self, c: &Conditions) -> Result<Vec3, Failed> {
        let cd = self.euler_cd();
        let forces = Forces::fresh(cd, cd, 0.0, cd, 0.0);
        let store = &mut self.stores[self.slot()];
        store.thrust_force = 0.0;
        store.forces = Some(forces);
        let air = self.branch.velocity.plus(store.wind);
        let length = air.length();
        let cda = cd * self.model.header.reference_area;
        store.drag_force = 0.5 * cda * c.atmosphere.density() * air.length2();
        let drag = store.drag_force;
        self.check_structure()?;
        let (mut rocket, motor) = self.motors.rocket_mass(self.branch.time);
        Self::check_motor(&motor)?;
        self.extend_mass(&self.kinematics(), &mut rocket);
        let store = &mut self.stores[self.slot()];
        store.motor_mass = Some(motor);
        store.rocket_mass = Some(rocket);
        let mass = rocket.cm.w;
        if mass < EPSILON {
            self.add_abort(ABORT_ACTIVE_MASS_ZERO);
        }
        let mut linear = Vec3::ZERO;
        if length > EPSILON {
            linear = normalize(air).multiply(-drag / mass);
        }
        let gravity = self
            .settings
            .gravity
            .gravity(self.branch.world.lat, self.branch.world.alt);
        linear = Vec3::new(linear.x - 0.0, linear.y - 0.0, linear.z - gravity);
        let coriolis = self
            .settings
            .geodetic
            .coriolis(&self.branch.world, self.branch.velocity);
        linear = linear.plus(coriolis);
        let store = &mut self.stores[self.slot()];
        store.gravity = gravity;
        store.coriolis = Some(coriolis);
        store.acceleration = Some((linear, Vec3::ZERO, self.branch.orientation));
        Ok(linear)
    }

    /// AbstractEulerStepper.step: a step at the status' acceleration, at most half a second and 1/|a|, shortened to
    /// land on a ground hit, an apogee or a turn of the vertical acceleration. A NaN step records the point and
    /// settles the rocket on the ground.
    pub(super) fn euler_step(&mut self, max_time_step: f64) -> Result<(), Failed> {
        self.store_status();
        let k = self.kinematics();
        let mut c = self.conditions(&k)?;
        c.set_aoa(f64::NAN);
        c.set_roll_rate(f64::NAN);
        c.set_pitch_rate(f64::NAN);
        c.set_yaw_rate(f64::NAN);
        self.stores[self.slot()].conditions = Some(c);
        let linear = self.euler_acceleration(&c)?;
        if max_time_step.is_nan() {
            self.stores[self.slot()].time_step = f64::NAN;
            self.store_data();
            self.landed_values()?;
            return Ok(());
        }
        let mut time_step = RECOVERY_TIME_STEP;
        let abs_accel = linear.length();
        if abs_accel > EPSILON {
            time_step = jmin(time_step, 1.0 / abs_accel);
        }
        // Up to just before the next event, to catch a discontinuity such as a chute opening.
        if max_time_step < time_step {
            time_step = if max_time_step > MIN_TIME_STEP {
                max_time_step - MIN_TIME_STEP
            } else {
                max_time_step
            };
        }
        time_step = jmax(time_step, MIN_TIME_STEP);
        let (mut pos, mut vel) = euler_integrate(
            self.branch.position,
            self.branch.velocity,
            linear,
            time_step,
        );

        // Shorten the step to a sign change of z (ground hit), z' (apogee) or z'' (a building oscillation).
        let a = linear.z;
        let v = self.branch.velocity.z;
        let z = self.branch.position.z;
        let mut t = time_step;
        if pos.z < 0.0 {
            t = (-v - f64::sqrt(v * v - 2.0 * a * z)) / a;
        } else if v * vel.z < 0.0 {
            t = (v / a).abs();
        } else {
            let store = &self.stores[self.slot()];
            let cd = store.forces.map_or(f64::NAN, |f| f.drag.total);
            let rho = c.atmosphere.density();
            let mass = store.rocket_mass.map_or(f64::NAN, |m| m.cm.w);
            let cda = cd * self.model.header.reference_area;
            let air = self.branch.velocity.plus(store.wind);
            let force_rate = cda * rho * air.length();
            let mut accel_rate = Vec3::ZERO;
            if air.length() > EPSILON {
                accel_rate = normalize(air).multiply(force_rate / mass);
            }
            let jerk = Vec3::new(
                linear.x * accel_rate.x,
                linear.y * accel_rate.y,
                linear.z * accel_rate.z,
            );
            let next = linear.plus(jerk.multiply(time_step));
            if next.z * linear.z < -EPSILON {
                t = (a / jerk.z).abs();
            }
        }
        t = jmax(t, MIN_TIME_STEP);
        if (t - time_step).abs() > EPSILON {
            time_step = t;
            if max_time_step - time_step < MIN_TIME_STEP {
                time_step = max_time_step;
            }
            (pos, vel) = euler_integrate(
                self.branch.position,
                self.branch.velocity,
                linear,
                time_step,
            );
            // On landing, the rounding error is cut off.
            if pos.z.abs() < EPSILON {
                pos = Vec3::new(pos.x, pos.y, 0.0);
            }
        }
        self.branch.time += time_step;
        self.branch.position = pos;
        self.branch.velocity = vel;
        self.branch.world = self
            .settings
            .geodetic
            .add_coordinate(self.settings.site, self.branch.position);
        self.stores[self.slot()].time_step = time_step;
        self.store_data();
        Ok(())
    }

    /// GroundStepper.step: on the ground, a point a millisecond on and one at the end of the step.
    pub(super) fn ground_step(&mut self, mut time_step: f64) -> Result<(), Failed> {
        self.landed_values()?;
        if time_step > 2.0 * MIN_TIME_STEP {
            if let Some(last) = self.branch.rows.last_mut() {
                last.time_step = MIN_TIME_STEP;
            }
            time_step -= MIN_TIME_STEP;
            self.branch.time += MIN_TIME_STEP;
            self.store_status();
            self.store_data();
        }
        self.branch.time += time_step;
        if let Some(last) = self.branch.rows.last_mut() {
            last.time_step = time_step;
        }
        self.store_status();
        self.store_data();
        Ok(())
    }
}

/// AbstractEulerStepper.eulerIntegrate: the velocity and position a step on.
fn euler_integrate(pos: Vec3, v: Vec3, a: Vec3, time_step: f64) -> (Vec3, Vec3) {
    let vel = v.plus(a.multiply(time_step));
    let pos = pos
        .plus(v.multiply(time_step))
        .plus(a.multiply(pow2(time_step) / 2.0));
    (pos, vel)
}

/// CoordinateIF.normalize: each component over the length.
fn normalize(c: Vec3) -> Vec3 {
    let l = c.length();
    Vec3::new(c.x / l, c.y / l, c.z / l)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn euler_integration_is_the_constant_acceleration_step() {
        let (pos, vel) = euler_integrate(
            Vec3::new(1.0, 2.0, 100.0),
            Vec3::new(0.0, 0.0, -10.0),
            Vec3::new(0.0, 0.0, -9.81),
            0.5,
        );
        assert_eq!(vel.z, -10.0 + -9.81 * 0.5);
        assert_eq!(pos.z, (100.0 + -10.0 * 0.5) + -9.81 * (0.25 / 2.0));
        assert_eq!((pos.x, pos.y), (1.0, 2.0));
        let n = normalize(Vec3::new(3.0, 0.0, -4.0));
        assert_eq!((n.x, n.y, n.z), (0.6, 0.0, -0.8));
    }
}
