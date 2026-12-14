//! Recovery: DeploymentConfiguration.isActivationEvent, the RECOVERY_DEVICE_DEPLOYMENT case, and the coast flight
//! (computeCoastTime with OptimumCoastListener) that finds the optimum delay.
use super::record::{Failed, summarize};
use super::{Flight, Stepper, UNDER_THRUST_CONDITION};
use crate::layout::{
    ABORT_DEPLOY_UNDER_THRUST, DEPLOY_ALTITUDE, DEPLOY_APOGEE, DEPLOY_EJECTION, DEPLOY_LAUNCH,
    DEPLOY_LOWER_STAGE_SEPARATION, FAIL_COAST, FAIL_NAN_RESULT, FAIL_VALUES_TOO_LARGE, NO_PART,
    RecoveryEntry, WARN_MAIN_HIGH_SPEED, WARN_MAIN_LOW_SPEED, WARN_RECOVERY_HIGH_SPEED,
    WARN_RECOVERY_LAUNCH_ROD,
};
use crate::sim::events::{Event, Kind};

#[cfg(test)]
thread_local! {
    /// How a test has a coast flight flown: forked from the flight (the default), flown again from launch as
    /// OpenRocket does, or both and held equal.
    pub(crate) static TEST_COAST: core::cell::Cell<CoastTest> = const { core::cell::Cell::new(CoastTest::Fork) };
    /// The coast flights flown since the count was cleared: forked, flown from launch, and forked ones checked
    /// against a flight from launch.
    pub(crate) static TEST_COAST_COUNTS: core::cell::Cell<[usize; 3]> = const { core::cell::Cell::new([0; 3]) };
}

/// See TEST_COAST.
#[cfg(test)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CoastTest {
    Fork,
    Rerun,
    Check,
}

impl<'a> Flight<'a> {
    /// A probe still measuring, which a coast flight carries a copy of.
    fn probe_live(&self) -> bool {
        self.branch.probe.is_some_and(|p| !p.done)
    }

    /// Whether a deployment flies a coast flight that can be forked from this flight: the first one, before the first
    /// branch's apogee, with no live probe.
    fn forks_coast(&self) -> bool {
        #[cfg(test)]
        if TEST_COAST.with(core::cell::Cell::get) == CoastTest::Rerun {
            return false;
        }
        self.coast_apogee_time.is_none()
            && !self.branch.apogee_reached
            && self.finished.is_empty()
            && !self.probe_live()
    }

    /// The coast flight (computeCoastTime) forked from this flight at the top of its first deployment, where the
    /// flight from launch that OpenRocket flies stands at the same instant: that flight has flown the same steps
    /// (nothing has deployed, so OptimumCoastListener has ignored nothing; the expressions only read the flight and
    /// draw from a generator of their own), handled the same events and skipped this deployment, so it holds this
    /// flight's state but for what it never records. It warns of nothing, so its events have no SIM_WARN and its
    /// warnings none; it calculates no expression and reads no clock; it carries no separated stage's branch, which
    /// it never flies; and any probe it carries is spent. The rest is copied as it stands: the settings with the wind's
    /// noise, the motors' states, the branch with its queue, the steppers' stores, the generator, the guide and the
    /// loop's locals.
    fn fork(&mut self) -> Flight<'a> {
        let values = core::mem::take(&mut self.branch.values);
        let mut branch = self.branch.clone();
        self.branch.values = values;
        branch.events.retain(|e| e.kind != Kind::SimWarn as u32);
        branch.expressions = false;
        if !self.clock_start.is_nan() {
            for r in &mut branch.rows {
                r.computation_time = f64::NAN;
            }
        }
        Flight {
            sets: self.sets,
            model: self.model,
            options: self.options,
            settings: self.settings.clone(),
            motors: self.motors.clone(),
            coast: true,
            coast_apogee_time: None,
            summary: self.summary.clone(),
            inexact: false,
            clock_start: f64::NAN,
            recovery: self.recovery,
            damping_body: self.damping_body,
            damping_fins: self.damping_fins,
            missing_set: self.missing_set,
            stop_steps: self.stop_steps,
            roll_rate: self.roll_rate,
            roll: self.roll,
            ruled_stages: self.ruled_stages.clone(),
            ruled_devices: self.ruled_devices.clone(),
            branch,
            evaluator: None,
            expression_count: 0,
            reducer: None,
            probe_result: f64::NAN,
            probe_written: false,
            guide_origin: self.guide_origin,
            guide_length: self.guide_length,
            lap: self.lap,
            pending: Vec::new(),
            finished: Vec::new(),
            first_optimum: self.first_optimum,
            warnings: Vec::new(),
            stepper: self.stepper,
            stores: self.stores.clone(),
            random: self.random.clone(),
            rod_direction: self.rod_direction,
            parts: self.parts.clone(),
            part_drag: self.part_drag.clone(),
            noses: self.noses.clone(),
            nozzle_areas: self.nozzle_areas.clone(),
        }
    }

    /// computeCoastTime's flight as OpenRocket flies it: from launch, with a copy of the probe.
    fn coast_from_launch(&self) -> Result<(Flight<'a>, Result<(), Failed>), Failed> {
        // Unreachable error: this flight was set up from the same stage sets and options, and Flight::new reads them
        // the same way every time (Settings::read is a pure function of the bytes). The code is a placeholder.
        let mut coast = Flight::new(self.sets, self.options, true, self.summary.is_some())
            .map_err(|_| Failed::at(FAIL_NAN_RESULT))?;
        coast.branch.probe = self.branch.probe;
        let flown = coast.simulate();
        Ok((coast, flown))
    }

    /// computeCoastTime: the same flight with every deployment ignored, to its apogee; the time of its first branch's
    /// highest point (FlightData.getTimeToApogee). OpenRocket flies it from launch; here it carries on from `fork`,
    /// this flight's state where it stands, when it could be forked (`forks_coast`). A live probe's copy measures in
    /// the coast flight and may answer there: the copy is taken as the probe stands at the deployment, then flown again
    /// from launch, which a fork from the middle of the flight cannot reproduce, so with one the flight is flown from
    /// launch. Flown once: a second fly would repeat it exactly.
    fn coast_apogee(&mut self, fork: Option<Flight<'a>>) -> Result<f64, Failed> {
        // A live probe's copy measures in the coast flight and may answer there, so that flight is flown each time.
        if let Some(t) = self.coast_apogee_time
            && !self.probe_live()
        {
            return Ok(t);
        }
        #[cfg(test)]
        let forked = fork.is_some();
        let (mut coast, flown) = match fork {
            Some(mut coast) => {
                let flown = coast.laps(true);
                (coast, flown)
            }
            None => self.coast_from_launch()?,
        };
        #[cfg(test)]
        self.check_coast(forked, &coast, &flown);
        if coast.missing_set {
            self.missing_set = true;
        }
        if coast.probe_written {
            self.probe_result = coast.probe_result;
            self.probe_written = true;
        }
        // computeCoastTime rethrows a SimulationException; anything else it logs and answers null for, which the
        // deployment then dereferences.
        flown.map_err(|f| match f.code {
            FAIL_NAN_RESULT | FAIL_VALUES_TOO_LARGE => f,
            _ => Failed::at(FAIL_COAST),
        })?;
        let t = coast.coast_time();
        if t.is_none() || coast.inexact {
            self.inexact = true;
        }
        let t = t.unwrap_or(f64::NAN);
        self.coast_apogee_time = Some(t);
        Ok(t)
    }

    /// A flown coast flight's time to apogee; None when its summary needed a point it no longer kept.
    fn coast_time(&mut self) -> Option<f64> {
        match self.summary.as_mut() {
            None => {
                Some(summarize(&self.branch.rows, &self.branch.events, f64::NAN).time_to_apogee)
            }
            Some(s) => {
                if let Some(last) = self.branch.rows.last() {
                    s.point(last);
                }
                s.finish(f64::NAN).map(|h| h.time_to_apogee)
            }
        }
    }

    /// A test's check of a forked coast flight: under CoastTest::Check, the flight from launch flown beside it, every
    /// point, event and figure the same to the bit.
    #[cfg(test)]
    fn check_coast(&self, forked: bool, coast: &Flight<'a>, flown: &Result<(), Failed>) {
        let mut counts = TEST_COAST_COUNTS.with(core::cell::Cell::get);
        counts[usize::from(!forked)] += 1;
        if forked && TEST_COAST.with(core::cell::Cell::get) == CoastTest::Check {
            let (other, other_flown) = self.coast_from_launch().expect("a coast flight");
            tests::assert_same_coast(coast, flown, &other, &other_flown);
            counts[2] += 1;
        }
        TEST_COAST_COUNTS.with(|c| c.set(counts));
    }

    /// DeploymentConfiguration.isActivationEvent for a recovery device.
    pub(super) fn deploys(&self, r: &RecoveryEntry, e: &Event) -> bool {
        match r.deploy_event {
            DEPLOY_LAUNCH => e.kind == Kind::Launch,
            DEPLOY_EJECTION => {
                // The charge pressurizes only its motor's own stage or pod set.
                e.kind == Kind::EjectionCharge && {
                    let assembly = self.motors.entries()[e.data as usize].assembly;
                    assembly != NO_PART && assembly == r.assembly
                }
            }
            DEPLOY_APOGEE => e.kind == Kind::Apogee,
            DEPLOY_ALTITUDE => match (e.kind, e.altitudes) {
                (Kind::Altitude, Some((before, after))) => {
                    before >= r.deploy_altitude && after <= r.deploy_altitude
                }
                _ => false,
            },
            // The stage just below the device's separating.
            DEPLOY_LOWER_STAGE_SEPARATION => {
                e.kind == Kind::StageSeparation && i64::from(r.stage) + 1 == e.stage
            }
            _ => false,
        }
    }

    /// The RECOVERY_DEVICE_DEPLOYMENT case for a device of an active stage not deployed yet: under thrust the flight
    /// aborts; on the launch guide, and at a deployment speed past the limits (a main chute's two when its stage has
    /// a drogue, a drogue's none, otherwise the one), it warns; then the device is out and the landing stepper takes
    /// over. Before the first branch's apogee, its optimum comes from a flight that never deployed.
    pub(super) fn deploy(&mut self, event: &Event, r: &RecoveryEntry) -> Result<(), Failed> {
        // The coast flight forks here, before this deployment changes anything: the flight from launch skips it.
        // An extended flight flies none: an extension's state cannot be copied, and its optimum delay is NaN.
        let fork = (!self.extended() && self.forks_coast()).then(|| self.fork());
        if self.stepper == Stepper::Flight && self.thrust_now() > UNDER_THRUST_CONDITION {
            self.add_abort(ABORT_DEPLOY_UNDER_THRUST);
        }
        if !self.branch.rod_cleared {
            self.warn(WARN_RECOVERY_LAUNCH_ROD);
        }
        let speed = self.branch.velocity.length();
        if r.stage_has_drogue != 0 {
            if r.drogue == 0 {
                if speed > self.settings.main_high_speed_warning {
                    self.add_warning(WARN_MAIN_HIGH_SPEED, r.id, speed, self.branch.time);
                }
                if speed < self.settings.main_low_speed_warning {
                    self.add_warning(WARN_MAIN_LOW_SPEED, r.id, speed, self.branch.time);
                }
            }
        } else if speed > self.settings.recovery_speed_warning {
            self.add_warning(WARN_RECOVERY_HIGH_SPEED, r.id, speed, self.branch.time);
        }
        self.branch.liftoff = true;
        self.branch.deployed.push(r.id);
        // A separated stage's optimum is never read, so its coast flight is flown only for a live probe's copy.
        if !self.branch.apogee_reached
            && !self.extended()
            && (self.finished.is_empty() || self.probe_live())
        {
            let t = self.coast_apogee(fork)?;
            if self.finished.is_empty() {
                self.branch.time_to_optimum = t;
            }
        }
        if !self.branch.landed {
            self.stepper = Stepper::Landing;
        }
        self.record(event);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::super::recorded;
    use super::*;
    use crate::layout::{
        ABORT_DEPLOY_UNDER_THRUST, BatchHeader, DEPLOY_NEVER, FlightHeader, STATUS_OK,
        WARN_RECOVERY_LAUNCH_ROD,
    };
    use crate::sim::batch::sample;
    use crate::sim::events::Source;
    use crate::sim::flight::{StageSet, fly, fly_summary};
    use std::path::PathBuf;

    /// A slice of plain repr(C) numbers as its bytes, which compares NaNs by their bits.
    fn bytes<T: Copy>(v: &[T]) -> &[u8] {
        // SAFETY: every T here is a repr(C) layout row of f64s and u32s with no padding.
        unsafe { core::slice::from_raw_parts(v.as_ptr().cast::<u8>(), core::mem::size_of_val(v)) }
    }

    fn failure_bits(f: &Result<(), Failed>) -> Option<(u32, [u64; 4])> {
        f.err().map(|f| {
            (
                f.code,
                [
                    f.value.x.to_bits(),
                    f.value.y.to_bits(),
                    f.value.z.to_bits(),
                    f.weight.to_bits(),
                ],
            )
        })
    }

    /// A forked coast flight and the one flown from launch, flown: the same points, events, state and figures.
    pub(super) fn assert_same_coast(
        a: &Flight<'_>,
        a_flown: &Result<(), Failed>,
        b: &Flight<'_>,
        b_flown: &Result<(), Failed>,
    ) {
        assert_eq!(failure_bits(a_flown), failure_bits(b_flown), "how it ended");
        let (x, y) = (&a.branch, &b.branch);
        assert_eq!(bytes(&x.rows), bytes(&y.rows), "points");
        assert_eq!(bytes(&x.events), bytes(&y.events), "events");
        assert_eq!(bytes(&x.values), bytes(&y.values), "values");
        let scalars = |f: &Flight<'_>| {
            let s = &f.branch;
            [
                s.time,
                s.position.x,
                s.position.y,
                s.position.z,
                s.velocity.x,
                s.velocity.y,
                s.velocity.z,
                s.max_alt,
                s.max_alt_time,
                s.max_z_velocity,
                s.start_warnings_time,
                s.time_to_optimum,
                f.probe_result,
            ]
            .map(f64::to_bits)
        };
        assert_eq!(scalars(a), scalars(b), "state");
        let flags = |f: &Flight<'_>| {
            let s = &f.branch;
            (
                [
                    s.motor_ignited,
                    s.liftoff,
                    s.rod_cleared,
                    s.apogee_reached,
                    s.tumbling,
                    s.landed,
                    s.expressions,
                    f.missing_set,
                    f.probe_written,
                    f.inexact,
                ],
                (s.set, s.stage, s.stored, s.end, s.abort_cause, f.stepper),
                s.deployed.clone(),
                f.warnings.len(),
            )
        };
        assert_eq!(flags(a), flags(b), "flags");
        assert_eq!(
            format!("{:?}", a.summary),
            format!("{:?}", b.summary),
            "summary"
        );
        assert_eq!(
            format!("{:?}", a.random),
            format!("{:?}", b.random),
            "generator"
        );
    }

    /// The coast flight flown each way: what `run` gives with TEST_COAST set to it, and the coast flights it flew
    /// (forked, from launch, checked).
    fn each_way<T>(mut run: impl FnMut() -> T) -> Vec<(CoastTest, T, [usize; 3])> {
        [CoastTest::Fork, CoastTest::Rerun, CoastTest::Check]
            .into_iter()
            .map(|mode| {
                TEST_COAST.with(|c| c.set(mode));
                TEST_COAST_COUNTS.with(|c| c.set([0; 3]));
                let out = run();
                let counts = TEST_COAST_COUNTS.with(core::cell::Cell::get);
                TEST_COAST.with(|c| c.set(CoastTest::Fork));
                (mode, out, counts)
            })
            .collect()
    }

    /// The answers each way the same to the bit, every coast flight forked checked against the one from launch, and
    /// none forked when flying from launch: the coast flights forked.
    fn assert_each_way_same(name: &str, ways: &[(CoastTest, Vec<u8>, [usize; 3])]) -> usize {
        let [(_, fork, f), (_, rerun, r), (_, check, c)] = ways else {
            unreachable!()
        };
        assert!(fork == rerun, "{name}: forked and flown from launch differ");
        assert!(fork == check, "{name}: checked differs");
        assert_eq!(r[0], 0, "{name}: forked when flying from launch");
        assert_eq!(f[0] + f[1], r[1], "{name}: coast flights each way");
        assert_eq!(
            (c[0], c[2]),
            (f[0], f[0]),
            "{name}: forked coast flights checked"
        );
        f[0]
    }

    fn record_bytes(
        r: &Result<super::super::record::FlightRecord, super::super::Refused>,
    ) -> Vec<u8> {
        let mut out = Vec::new();
        match r {
            Ok(r) => {
                out.extend_from_slice(bytes(core::slice::from_ref(&r.header)));
                for b in &r.branches {
                    out.extend_from_slice(bytes(&[
                        b.stage,
                        b.end,
                        b.abort_cause,
                        u32::from(b.expressions),
                    ]));
                    out.extend_from_slice(bytes(&[b.end_time]));
                    out.extend_from_slice(bytes(&b.rows));
                    out.extend_from_slice(bytes(&b.values));
                    out.extend_from_slice(bytes(&b.events));
                }
                out.extend_from_slice(bytes(&r.warnings));
            }
            Err(e) => out.extend_from_slice(bytes(core::slice::from_ref(&e.header()))),
        }
        out
    }

    fn summary_bytes(
        r: &(
            Result<(FlightHeader, Vec<f64>), super::super::Refused>,
            bool,
        ),
    ) -> Vec<u8> {
        let mut out = vec![u8::from(r.1)];
        match &r.0 {
            Ok((h, v)) => {
                out.extend_from_slice(bytes(core::slice::from_ref(h)));
                out.extend_from_slice(bytes(v));
            }
            Err(e) => out.extend_from_slice(bytes(core::slice::from_ref(&e.header()))),
        }
        out
    }

    /// A flight flown in full and as the batch runner flies it, each way.
    fn flown_each_way(name: &str, sets: &[StageSet], options: &[u8]) -> usize {
        let full = each_way(|| record_bytes(&fly(sets, options)));
        let n = fly(sets, options).map_or(0, |r| r.expression_count);
        let kinds = vec![crate::layout::REDUCE_MAX; n];
        let summary = each_way(|| summary_bytes(&fly_summary(sets, options, &kinds)));
        let batch = each_way(|| {
            let (row, figures) = sample(sets, options, None, 0x3ff, &kinds);
            let mut out = bytes(core::slice::from_ref(&row)).to_vec();
            out.extend_from_slice(bytes(&figures));
            out
        });
        assert_each_way_same(&format!("{name} (full)"), &full)
            + assert_each_way_same(&format!("{name} (summary)"), &summary)
            + assert_each_way_same(&format!("{name} (batch sample)"), &batch)
    }

    fn recorded_names(dir: &PathBuf, suffix: &str) -> Vec<String> {
        let mut names: Vec<String> = std::fs::read_dir(dir)
            .expect("recorded buffers")
            .filter_map(|e| {
                e.ok()?
                    .file_name()
                    .into_string()
                    .ok()?
                    .strip_suffix(suffix)
                    .map(str::to_string)
            })
            .collect();
        names.sort();
        names
    }

    #[test]
    fn every_recorded_flight_s_forked_coast_flight_is_the_one_flown_from_launch() {
        let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/flights");
        let (mut flights, mut forked) = (0, 0);
        for name in recorded_names(&dir, ".model.bin") {
            let (sets, options) = recorded(&name);
            let n = flown_each_way(&name, &sets, &options);
            flights += usize::from(n > 0);
            forked += n;
        }
        eprintln!("recorded flights: {flights} fork a coast flight, {forked} forked and checked");
        assert!(
            flights >= 5,
            "too few recorded flights fork a coast flight: {flights}"
        );
    }

    #[test]
    fn every_recorded_batch_s_forked_coast_flights_are_the_ones_flown_from_launch() {
        let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/batches");
        let (mut batches, mut forked) = (0, 0);
        for name in recorded_names(&dir, ".samples.bin") {
            let model = std::fs::read(dir.join(format!("{name}.models.bin"))).expect("models");
            let samples = std::fs::read(dir.join(format!("{name}.samples.bin"))).expect("samples");
            let h: BatchHeader = unsafe { core::ptr::read_unaligned(samples.as_ptr().cast()) };
            let size = crate::batch_size(h.sample_count as usize, h.expression_count as usize)
                .expect("a size");
            let ways = each_way(|| {
                let mut out = vec![0u8; size];
                assert_eq!(
                    crate::batch(&model, &samples, &mut out),
                    STATUS_OK,
                    "{name}"
                );
                out
            });
            let n = assert_each_way_same(&name, &ways);
            batches += usize::from(n > 0);
            forked += n;
        }
        eprintln!("recorded batches: {batches} fork coast flights, {forked} forked and checked");
        assert!(
            batches >= 3,
            "too few recorded batches fork a coast flight: {batches}"
        );
    }

    /// Every device of every stage set deploying at launch plus `delay`.
    fn deploying_at(name: &str, delay: f64) -> (Vec<StageSet>, Vec<u8>) {
        let (mut sets, options) = recorded(name);
        for s in &mut sets {
            for r in &mut s.tables.recovery {
                r.deploy_event = DEPLOY_LAUNCH;
                r.deploy_delay = delay;
            }
        }
        (sets, options)
    }

    /// The first branch's first time of an event kind.
    fn first_time(record: &super::super::record::FlightRecord, kind: Kind) -> Option<f64> {
        let events = &record.branches[0].events;
        events
            .iter()
            .find(|e| e.kind == kind as u32)
            .map(|e| e.time)
    }

    #[test]
    fn a_coast_flight_forks_at_launch_on_the_guide_under_thrust_across_a_separation_and_in_gusts() {
        let (
            mut at_launch,
            mut on_guide,
            mut under_thrust,
            mut before_sep,
            mut after_sep,
            mut gusts,
        ) = (0, 0, 0, 0, 0, 0);
        let delays = [0.0, 0.01, 0.05, 0.1, 0.2, 0.5, 1.0, 2.0, 3.0, 4.0, 6.0, 9.0];
        for name in [
            "a-simple-model-rocket",
            "dual-parachute-deployment",
            "two-stage-high-power-rocket",
            "three-stage-low-power-rocket",
            "site-atmosphere-gusts-a-tilted-rod-wgs84-and-a-finer-step",
            "forecast-and-wind-levels-a-flat-earth-constant-gravity-an-angle-step-and-another-seed",
        ] {
            // The flight as recorded separates where the one deploying does until it deploys.
            let (sets, options) = recorded(name);
            let separated = fly(&sets, &options)
                .ok()
                .and_then(|r| first_time(&r, Kind::StageSeparation));
            for delay in delays {
                let (sets, options) = deploying_at(name, delay);
                let label = format!("{name} deploying {delay} s after launch");
                let forked = flown_each_way(&label, &sets, &options);
                let Ok(record) = fly(&sets, &options) else {
                    continue;
                };
                let deployed = first_time(&record, Kind::RecoveryDeviceDeployment);
                if forked == 0 || deployed.is_none() {
                    continue;
                }
                let deployed = deployed.unwrap_or(f64::NAN);
                at_launch += usize::from(delay == 0.0);
                let warned = |kind: u32| record.warnings.iter().any(|w| w.kind == kind);
                on_guide += usize::from(warned(WARN_RECOVERY_LAUNCH_ROD));
                under_thrust += usize::from(record.header.abort_cause == ABORT_DEPLOY_UNDER_THRUST);
                // Before it, the coast flight flies across the separation.
                if let Some(separated) = separated {
                    before_sep += usize::from(deployed < separated);
                    after_sep += usize::from(deployed > separated);
                }
                gusts += usize::from(name.contains("gusts") || name.contains("wind-levels"));
            }
        }
        eprintln!(
            "forked: {at_launch} at launch, {on_guide} on the guide, {under_thrust} under thrust, {before_sep} before \
             and {after_sep} after a separation, {gusts} in gusts"
        );
        for (what, n) in [
            ("at launch", at_launch),
            ("on the guide", on_guide),
            ("under thrust", under_thrust),
            ("before a separation", before_sep),
            ("after a separation", after_sep),
            ("in gusts", gusts),
        ] {
            assert!(n > 0, "no coast flight forked {what}");
        }
    }

    #[test]
    fn a_device_deploys_on_its_configured_event() {
        let (sets, options) = recorded("two-stage-high-power-rocket");
        let f = Flight::new(&sets, &options, false, false).expect("a flight");
        let device = |deploy_event: u32, assembly: u32| RecoveryEntry {
            deploy_event,
            assembly,
            stage: 0,
            deploy_altitude: 100.0,
            ..RecoveryEntry::default()
        };
        let rocket = |kind: Kind| Event::new(kind, 1.0, Source::Rocket, -1);
        let altitude = |before: f64, after: f64| {
            let mut e = rocket(Kind::Altitude);
            e.altitudes = Some((before, after));
            e
        };
        let launch = device(DEPLOY_LAUNCH, 0);
        assert!(f.deploys(&launch, &rocket(Kind::Launch)));
        assert!(!f.deploys(&launch, &rocket(Kind::Apogee)));
        assert!(f.deploys(&device(DEPLOY_APOGEE, 0), &rocket(Kind::Apogee)));
        // Descending through the altitude, the altitude itself included.
        let at = device(DEPLOY_ALTITUDE, 0);
        assert!(f.deploys(&at, &altitude(110.0, 90.0)));
        assert!(f.deploys(&at, &altitude(100.0, 100.0)));
        assert!(!f.deploys(&at, &altitude(90.0, 110.0)));
        assert!(!f.deploys(&at, &rocket(Kind::Altitude)));
        // The separation of the stage just below the device's.
        let separation = device(DEPLOY_LOWER_STAGE_SEPARATION, 0);
        let separating = |stage: u32| {
            Event::new(
                Kind::StageSeparation,
                1.0,
                Source::Stage(stage),
                i64::from(stage),
            )
        };
        assert!(f.deploys(&separation, &separating(1)));
        assert!(!f.deploys(&separation, &separating(0)));
        // A charge pressurizes only its own motor's stage or pod set.
        let assembly = f.motors.entries()[0].assembly;
        assert_ne!(assembly, NO_PART);
        let charge = Event::new(Kind::EjectionCharge, 1.0, Source::Stage(0), 0).with_data(0);
        assert!(f.deploys(&device(DEPLOY_EJECTION, assembly), &charge));
        assert!(!f.deploys(&device(DEPLOY_EJECTION, assembly + 1), &charge));
        let never = device(DEPLOY_NEVER, 0);
        for kind in [Kind::Launch, Kind::Apogee, Kind::EjectionCharge] {
            assert!(!f.deploys(&never, &rocket(kind)));
        }
    }
}
