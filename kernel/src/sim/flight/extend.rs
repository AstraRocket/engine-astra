//! The flight's hooks for an extension (sim/extension.rs): each a test of a flag unless one is installed. A coast flight
//! never calls them, and an extended flight flies no coast flight.
use super::Flight;
use super::dynamics::Forces;
use super::record::Failed;
use super::state::Kinematics;
use crate::aero::conditions::Conditions;
use crate::aero::drag::{axial_cd, lookup_axial_cd};
use crate::aero::math::jmax;
use crate::layout::{FAIL_EXTENSION, FlightEventRow, NO_STAGE};
use crate::sim::events::{Event, Kind, Source};
use crate::sim::extension::{
    self, ACTION_DEPLOY, ACTION_END, ACTION_IGNITE, ACTION_SEPARATE, EXTEND_AERO, EXTEND_END,
    EXTEND_EVENT, EXTEND_MASS, EXTEND_START, EXTEND_THRUST, EXTEND_WIND, POINT, Reply, aero, mass,
    step, thrust, wind,
};
use crate::sim::mass::RigidBody;
use crate::sim::vector::{Quat, Vec3};

/// A point's values (extension::POINT).
fn point(k: &Kinematics, out: &mut [f64]) {
    let q = k.orientation;
    out[..POINT].copy_from_slice(&[
        k.time,
        k.position.x,
        k.position.y,
        k.position.z,
        k.velocity.x,
        k.velocity.y,
        k.velocity.z,
        q.w,
        q.x,
        q.y,
        q.z,
        k.rotation.x,
        k.rotation.y,
        k.rotation.z,
    ]);
}

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

/// Whether two values differ to the bit: what a hook left alone stays exactly as it was.
fn changed(a: f64, b: f64) -> bool {
    a.to_bits() != b.to_bits()
}

impl Flight<'_> {
    /// Whether the hook is called in this flight.
    fn extending(&self, hook: u32) -> bool {
        extension::flags() & hook != 0 && !self.coast
    }

    /// Whether an extension is installed: the flights it cannot follow are not flown.
    pub(super) fn extended(&self) -> bool {
        extension::flags() != 0
    }

    fn branch_number(&self) -> u32 {
        self.finished.len() as u32
    }

    /// A flight begins.
    pub(super) fn extend_start(&self) {
        if self.extending(EXTEND_START) {
            extension::start();
        }
    }

    /// The flight has ended.
    pub(super) fn extend_end(&self, failed: bool) {
        if self.extending(EXTEND_END) {
            extension::end(failed);
        }
    }

    /// FAIL_EXTENSION once a hook has stopped the flight.
    pub(super) fn extension_check(&self) -> Result<(), Failed> {
        if extension::flags() != 0 && extension::stopped() {
            return Err(Failed::at(FAIL_EXTENSION));
        }
        Ok(())
    }

    /// The step values (extension::step) of the branch as it stands.
    fn step_values(&self) -> [f64; step::SERIES] {
        let mut v = [0.0; step::SERIES];
        point(&self.kinematics(), &mut v);
        let b = &self.branch;
        let flags = [
            b.liftoff,
            b.rod_cleared,
            b.apogee_reached,
            b.tumbling,
            b.landed,
            !b.deployed.is_empty(),
        ]
        .iter()
        .enumerate()
        .fold(0u32, |f, (i, &on)| f | (u32::from(on) << i));
        v[step::FLAGS] = f64::from(flags);
        v[step::STAGE] = if b.stage == NO_STAGE {
            -1.0
        } else {
            f64::from(b.stage)
        };
        v
    }

    /// What a step or event hook wrote: the branch's state where it changed, then its actions.
    fn apply_step(&mut self, given: &[f64; step::SERIES], v: &[f64; step::SERIES]) {
        let b = &mut self.branch;
        if (1..4).any(|i| changed(given[i], v[i])) {
            b.position = vec3(&v[1..4]);
            b.world = self
                .settings
                .geodetic
                .add_coordinate(self.settings.site, b.position);
        }
        if (4..7).any(|i| changed(given[i], v[i])) {
            b.velocity = vec3(&v[4..7]);
        }
        if (7..11).any(|i| changed(given[i], v[i])) {
            b.orientation = Quat {
                w: v[7],
                x: v[8],
                y: v[9],
                z: v[10],
            }
            .normalize_if_necessary();
        }
        if (11..14).any(|i| changed(given[i], v[i])) {
            b.rotation = vec3(&v[11..14]);
        }
        let count = (v[step::ACTION_COUNT] as usize).min(step::MAX_ACTIONS);
        for a in 0..count {
            let at = step::ACTIONS + 3 * a;
            self.act(v[at] as u32, v[at + 1], v[at + 2]);
        }
    }

    /// One action a hook queued: an event at the branch's time plus the delay. A target the flight cannot act on (a
    /// device already out or of a stage gone, a stage not in the branch) is passed over.
    fn act(&mut self, code: u32, target: f64, delay: f64) {
        let now = self.branch.time;
        let at = now
            + if delay.is_finite() {
                jmax(0.0, delay)
            } else {
                0.0
            };
        if code == ACTION_END {
            self.branch.queue.add(Event::bare(Kind::SimulationEnd, now));
            return;
        }
        if !(target >= 0.0 && target < f64::from(u32::MAX)) {
            return;
        }
        let target = target as u32;
        match code {
            ACTION_DEPLOY => {
                if let Some(d) = self.recovery.iter().find(|d| d.id == target)
                    && !self.branch.deployed.contains(&d.id)
                    && self.motors.active.get(d.stage as usize) == Some(&true)
                {
                    self.branch.queue.add(Event::new(
                        Kind::RecoveryDeviceDeployment,
                        at,
                        Source::Device(d.id),
                        i64::from(d.stage),
                    ));
                }
            }
            ACTION_IGNITE => {
                let entries = self.motors.entries();
                for (m, entry) in entries.iter().enumerate() {
                    if entry.stage == target && self.motors.is_active(m) {
                        self.branch.queue.add(
                            Event::new(
                                Kind::Ignition,
                                at,
                                Source::Mount(m as u32),
                                i64::from(entry.stage),
                            )
                            .with_data(m as u32),
                        );
                    }
                }
            }
            ACTION_SEPARATE
                if target >= 1 && self.motors.active.get(target as usize) == Some(&true) =>
            {
                self.branch.queue.add(Event::new(
                    Kind::StageSeparation,
                    at,
                    Source::Stage(target),
                    i64::from(target),
                ));
            }
            _ => {}
        }
    }

    /// A step hook (EXTEND_PRE_STEP or EXTEND_POST_STEP).
    pub(super) fn extend_step(&mut self, hook: u32) {
        if !self.extending(hook) {
            return;
        }
        let given = self.step_values();
        let mut v = given;
        let reply = extension::step(hook, self.branch_number(), &mut v, self.branch.rows.last());
        if reply != Reply::Stop {
            self.apply_step(&given, &v);
        }
    }

    /// The event hook, for an event about to be handled: false skips it. The ALTITUDE events each step queues pass by.
    pub(super) fn extend_event(&mut self, e: &Event, row: &FlightEventRow) -> bool {
        if !self.extending(EXTEND_EVENT) || e.kind == Kind::Altitude {
            return true;
        }
        let given = self.step_values();
        let mut v = given;
        let reply = extension::event(self.branch_number(), row, &mut v, self.branch.rows.last());
        if reply != Reply::Stop {
            self.apply_step(&given, &v);
        }
        reply != Reply::Skip
    }

    /// The wind hook: the wind at a point, at an altitude above sea level.
    pub(super) fn extend_wind(&self, k: &Kinematics, altitude: f64, w: &mut [f64; 3]) {
        if !self.extending(EXTEND_WIND) {
            return;
        }
        let mut v = [0.0; wind::LEN];
        point(k, &mut v);
        v[wind::ALTITUDE] = altitude;
        v[wind::WIND..wind::WIND + 3].copy_from_slice(w);
        if extension::hook(EXTEND_WIND, self.branch_number(), &mut v) == Reply::Go {
            w.copy_from_slice(&v[wind::WIND..wind::WIND + 3]);
        }
    }

    /// The thrust hook: the thrust at a point, under a pressure.
    pub(super) fn extend_thrust(&self, k: &Kinematics, pressure: f64, force: f64) -> f64 {
        if !self.extending(EXTEND_THRUST) {
            return force;
        }
        let mut v = [0.0; thrust::LEN];
        point(k, &mut v);
        v[thrust::PRESSURE] = pressure;
        v[thrust::THRUST] = force;
        match extension::hook(EXTEND_THRUST, self.branch_number(), &mut v) {
            Reply::Go => v[thrust::THRUST],
            _ => force,
        }
    }

    /// The mass hook: the rocket's mass, CG and inertias at a point.
    pub(super) fn extend_mass(&self, k: &Kinematics, rocket: &mut RigidBody) {
        if !self.extending(EXTEND_MASS) {
            return;
        }
        let mut v = [0.0; mass::LEN];
        point(k, &mut v);
        v[mass::MASS] = rocket.cm.w;
        v[mass::CG] = rocket.cm.x;
        v[mass::IYY] = rocket.iyy;
        v[mass::IXX] = rocket.ixx;
        if extension::hook(EXTEND_MASS, self.branch_number(), &mut v) == Reply::Go {
            rocket.cm.w = v[mass::MASS];
            rocket.cm.x = v[mass::CG];
            rocket.iyy = v[mass::IYY];
            rocket.ixx = v[mass::IXX];
        }
    }

    /// The aero hook: the coefficients at a point, under its flight conditions. A changed CD gives the axial drag
    /// coefficient as the flight's own CD does.
    pub(super) fn extend_aero(&self, k: &Kinematics, c: &Conditions, f: &mut Forces) {
        if !self.extending(EXTEND_AERO) {
            return;
        }
        let mut v = [0.0; aero::LEN];
        point(k, &mut v);
        v[aero::MACH] = c.mach;
        v[aero::AOA] = c.aoa;
        v[aero::AIRSPEED] = c.velocity();
        v[aero::CN] = f.non_axial.cn;
        v[aero::CM] = f.cm;
        v[aero::CSIDE] = f.cside;
        v[aero::CYAW] = f.cyaw;
        v[aero::CROLL] = f.non_axial.croll;
        v[aero::CD] = f.drag.total;
        if extension::hook(EXTEND_AERO, self.branch_number(), &mut v) != Reply::Go {
            return;
        }
        f.non_axial.cn = v[aero::CN];
        f.cm = v[aero::CM];
        f.cside = v[aero::CSIDE];
        f.cyaw = v[aero::CYAW];
        f.non_axial.croll = v[aero::CROLL];
        if changed(v[aero::CD], f.drag.total) {
            f.drag.total = v[aero::CD];
            f.cd_axial = if self.settings.drag_table.is_some() {
                lookup_axial_cd(c.aoa, f.drag.total)
            } else {
                axial_cd(c.aoa, f.drag.total)
            };
        }
    }
}
