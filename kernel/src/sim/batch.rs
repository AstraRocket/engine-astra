//! The batch runner: many samples of one compiled design, each with its
//! own options, flown for the summary figures alone. A sample is what the single flight flies for the same options,
//! with every point streamed into its summary instead of recorded (`flight::fly_summary`), so each figure is the
//! single flight's to the bit. The stage sets are read once per model and shared by every sample that flies it.
//!
//! A batch can also reduce custom expressions, which each sample's options carry and which are calculated during its
//! flight as a single flight calculates them (sim/expressions/): each to one figure of the first branch (REDUCE_*),
//! no series recorded. A batch without expressions flies exactly as before them.
//!
//! A sample fails as `simulate` does: its flight's refusal or failed check, then, when it asks for the rail exit
//! probe, the probe flight's (OpenRocketEngine.simulateJson flies both and fails the read when either fails).
use super::flight::{Refused, StageSet, fly_summary};
use crate::layout::{
    BATCH_DEPLOYMENT_VELOCITY, BATCH_FLIGHT_TIME, BATCH_GROUND_HIT_VELOCITY,
    BATCH_LAUNCH_ROD_VELOCITY, BATCH_MAX_ACCELERATION, BATCH_MAX_ALTITUDE, BATCH_MAX_MACH,
    BATCH_MAX_VELOCITY, BATCH_OPTIMUM_DELAY, BATCH_TIME_TO_APOGEE, BatchResultRow, FlightHeader,
    STATUS_OK,
};

/// A sample that gave no figures: the status and failed check its flight's header carries.
pub fn refused(r: &Refused) -> BatchResultRow {
    let h = r.header();
    BatchResultRow {
        status: h.status,
        failure: h.failure,
        failure_x: h.failure_x,
        failure_y: h.failure_y,
        failure_z: h.failure_z,
        failure_w: h.failure_w,
        ..figures(&FlightHeader::default(), 0)
    }
}

/// The figures the metrics ask for from a flight's summary; NaN for the rest.
fn figures(h: &FlightHeader, metrics: u32) -> BatchResultRow {
    let pick = |bit: u32, v: f64| if metrics & bit != 0 { v } else { f64::NAN };
    BatchResultRow {
        status: STATUS_OK,
        failure: 0,
        flown_again: 0,
        reserved: 0,
        failure_x: f64::NAN,
        failure_y: f64::NAN,
        failure_z: f64::NAN,
        failure_w: f64::NAN,
        max_altitude: pick(BATCH_MAX_ALTITUDE, h.max_altitude),
        max_velocity: pick(BATCH_MAX_VELOCITY, h.max_velocity),
        max_acceleration: pick(BATCH_MAX_ACCELERATION, h.max_acceleration),
        max_mach: pick(BATCH_MAX_MACH, h.max_mach),
        time_to_apogee: pick(BATCH_TIME_TO_APOGEE, h.time_to_apogee),
        flight_time: pick(BATCH_FLIGHT_TIME, h.flight_time),
        ground_hit_velocity: pick(BATCH_GROUND_HIT_VELOCITY, h.ground_hit_velocity),
        launch_rod_velocity: pick(BATCH_LAUNCH_ROD_VELOCITY, h.launch_rod_velocity),
        deployment_velocity: pick(BATCH_DEPLOYMENT_VELOCITY, h.deployment_velocity),
        optimum_delay: pick(BATCH_OPTIMUM_DELAY, h.optimum_delay),
    }
}

/// One sample: its flight under `options` and, when given, its probe flight, the figures the metrics ask for, and its
/// expressions' figures as `reductions` asks (NaN for each when the sample gave no figures).
pub fn sample(
    sets: &[StageSet],
    options: &[u8],
    probe: Option<&[u8]>,
    metrics: u32,
    reductions: &[u32],
) -> (BatchResultRow, Vec<f64>) {
    let (flown, mut flown_again) = fly_summary(sets, options, reductions);
    let (mut row, mut expressions) = match flown {
        Ok((h, e)) => (figures(&h, metrics), e),
        Err(r) => (refused(&r), Vec::new()),
    };
    if row.status == STATUS_OK
        && let Some(p) = probe
    {
        // The probe flight is no flight of the sample's an observer watches.
        let (probed, again) = crate::sim::observer::paused(|| fly_summary(sets, p, &[]));
        flown_again |= again;
        if let Err(r) = probed {
            row = refused(&r);
            expressions.clear();
        }
    }
    expressions.resize(reductions.len(), f64::NAN);
    row.flown_again = u32::from(flown_again);
    (row, expressions)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::{REDUCE_APOGEE, REDUCE_FINAL, REDUCE_MAX, REDUCE_MIN};
    use crate::sim::expressions::reduce;
    use crate::sim::flight::{fly, streamed_exact};
    use crate::sim::summary::TEST_PEAKS;

    fn bits(v: &[f64]) -> Vec<u64> {
        v.iter().map(|x| x.to_bits()).collect()
    }

    #[test]
    fn a_sample_that_outgrows_the_window_is_flown_again_and_reduces_its_first_branch() {
        let dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/flights");
        for name in [
            "custom-expressions-two-stage-high-power-rocket",
            "custom-expressions-dual-parachute-deployment",
        ] {
            let model = std::fs::read(dir.join(format!("{name}.model.bin"))).expect("model");
            let options = std::fs::read(dir.join(format!("{name}.options.bin"))).expect("options");
            let sets = crate::read_stage_sets(&model).expect("stage sets");
            let full = fly(&sets, &options).expect("a flight");
            let n = full.expression_count;
            assert!(n > 0, "{name}: calculates no expression");
            let first = &full.branches[0];
            for kind in [REDUCE_MAX, REDUCE_MIN, REDUCE_FINAL, REDUCE_APOGEE] {
                let kinds = vec![kind; n];
                let want = reduce(&kinds, &first.rows, &first.values, &first.events);
                assert!(want.iter().any(|v| v.is_finite()), "{name}: no figure");
                let (streamed, streamed_figures) = sample(&sets, &options, None, 0x3ff, &kinds);
                assert_eq!(streamed.flown_again, 0, "{name}: streamed");
                // An expression window of one candidate: the second rising point overflows it. The summary keeps
                // its own window, so the sample's summary alone is exact and only the reducer sends it to be flown
                // again.
                TEST_PEAKS.with(|p| p.set(1));
                let exact = streamed_exact(&sets, &options, &kinds);
                let (again, figures) = sample(&sets, &options, None, 0x3ff, &kinds);
                TEST_PEAKS.with(|p| p.set(16));
                assert_eq!(exact, (true, false), "{name}: (summary, reducer) exact");
                assert_eq!(again.status, STATUS_OK, "{name}");
                assert_eq!(again.flown_again, 1, "{name}: not flown again");
                assert_eq!(bits(&figures), bits(&want), "{name}: reduction {kind}");
                assert_eq!(
                    bits(&figures),
                    bits(&streamed_figures),
                    "{name}: reduction {kind}"
                );
                // The summary figures are the full flight's too.
                let h = &full.header;
                let pairs = [
                    (again.max_altitude, h.max_altitude),
                    (again.max_velocity, h.max_velocity),
                    (again.max_acceleration, h.max_acceleration),
                    (again.max_mach, h.max_mach),
                    (again.time_to_apogee, h.time_to_apogee),
                    (again.flight_time, h.flight_time),
                    (again.ground_hit_velocity, h.ground_hit_velocity),
                    (again.launch_rod_velocity, h.launch_rod_velocity),
                    (again.deployment_velocity, h.deployment_velocity),
                    (again.optimum_delay, h.optimum_delay),
                ];
                for (i, (have, want)) in pairs.iter().enumerate() {
                    assert_eq!(have.to_bits(), want.to_bits(), "{name}: figure {i}");
                }
            }
        }
    }
}
