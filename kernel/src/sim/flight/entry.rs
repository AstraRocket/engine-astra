//! The flight's entry points: `fly`, a flight with every point recorded, and `fly_summary`, the batch runner's flight
//! streamed into its summary and flown again in full when that summary needs a point it dropped.
use super::record::{FlightRecord, Refused, summarize};
use super::{Flight, StageSet};
use crate::layout::{
    FlightHeader, STATUS_BAD_INDEX, STATUS_BAD_OPTIONS, STATUS_FLIGHT_FAILED, STATUS_OK,
};
use crate::sim::clock;
use crate::sim::expressions::{Reducer, reduce};

impl Flight<'_> {
    /// BasicEventSimulationEngine.simulate: the checks and LAUNCH, then every branch, the separated stages' last
    /// first. A coast flight flies its first branch alone, the only one computeCoastTime reads.
    pub fn run(mut self) -> Result<FlightRecord, Refused> {
        self.fly_all()?;
        let first = &self.finished[0];
        let mut header = summarize(&first.rows, &first.events, self.first_optimum);
        header.status = STATUS_OK;
        header.rail_length = self.probe_result;
        header.end = first.end;
        header.abort_cause = first.abort_cause;
        header.end_time = first.end_time;
        header.branch_count = self.finished.len() as u32;
        header.row_count = self.finished.iter().map(|b| b.rows.len() as u32).sum();
        header.event_count = self.finished.iter().map(|b| b.events.len() as u32).sum();
        header.warning_count = self.warnings.len() as u32;
        header.expression_count = self.expression_count as u32;
        Ok(FlightRecord {
            header,
            branches: self.finished,
            warnings: self.warnings,
            expression_count: self.expression_count,
        })
    }

    /// Every branch flown, or why the flight gave no answer.
    fn fly_all(&mut self) -> Result<(), Refused> {
        self.extend_start();
        let flown = self.simulate();
        self.extend_end(flown.is_err() || self.missing_set);
        if self.missing_set {
            return Err(Refused::status(STATUS_BAD_INDEX));
        }
        flown.map_err(|f| Refused {
            status: STATUS_FLIGHT_FAILED,
            failure: Some(f),
        })
    }

    /// A summarized flight flown: the first branch's summary as `summarize` gives it, or why the flight gave no
    /// answer; None when the summary needed a point it no longer kept.
    fn run_summary(mut self) -> Option<Result<(FlightHeader, Vec<f64>), Refused>> {
        let flown = self.fly_all();
        if self.inexact {
            return None;
        }
        if let Err(r) = flown {
            return Some(Err(r));
        }
        let mut header = self.summary.as_ref()?.finish(self.first_optimum)?;
        header.status = STATUS_OK;
        header.rail_length = self.probe_result;
        let figures = match &self.reducer {
            Some(r) => r.finish()?,
            None => Vec::new(),
        };
        Some(Ok((header, figures)))
    }
}

impl Flight<'_> {
    /// SimulationStatus' constructor reads the clock once the flight is set up, before its checks and LAUNCH; only the
    /// computation time reads it, so a flight whose expressions never do reads no clock.
    fn start_clock(&mut self) {
        if self.evaluator.as_ref().is_some_and(|e| e.reads_clock()) {
            self.clock_start = clock::now_ms();
        }
    }
}

/// A flight of the stage sets (the launch configuration's first) under the options in an options buffer, or why it
/// gave no answer.
pub fn fly(sets: &[StageSet], options: &[u8]) -> Result<FlightRecord, Refused> {
    let mut flight = Flight::new(sets, options, false, false).map_err(Refused::status)?;
    flight.start_clock();
    flight.observe_begin();
    flight.run()
}

/// `fly_summary`'s streamed flight flown once: whether its summary and its reducer could each answer, for a test that
/// needs the reducer alone to give up.
#[cfg(test)]
pub(crate) fn streamed_exact(
    sets: &[StageSet],
    options: &[u8],
    reductions: &[u32],
) -> (bool, bool) {
    let mut f = Flight::new(sets, options, false, true).expect("a flight");
    f.reducer = Some(Reducer::new(reductions));
    f.fly_all().expect("flown");
    assert!(!f.inexact, "the flight itself gave up");
    let summary = f
        .summary
        .as_ref()
        .is_some_and(|s| s.finish(f.first_optimum).is_some());
    let reducer = f.reducer.as_ref().is_some_and(|r| r.finish().is_some());
    (summary, reducer)
}

/// A flight's summary alone (FlightHeader's figures, status and rail length), its points not recorded, with its
/// expressions reduced as `reductions` (REDUCE_*, one per expression the options calculate) asks: the batch runner's
/// flight. Each figure is `fly`'s to the bit: a flight whose streamed figures would need a point it no longer kept is
/// flown again with every point recorded. The flag says whether it was.
pub fn fly_summary(
    sets: &[StageSet],
    options: &[u8],
    reductions: &[u32],
) -> (Result<(FlightHeader, Vec<f64>), Refused>, bool) {
    let streamed = Flight::new(sets, options, false, true)
        .map_err(Refused::status)
        .and_then(|mut f| {
            if f.expression_count != reductions.len() {
                return Err(Refused::status(STATUS_BAD_OPTIONS));
            }
            if !reductions.is_empty() {
                f.reducer = Some(Reducer::new(reductions));
            }
            f.start_clock();
            f.observe_begin();
            Ok(f.run_summary())
        });
    match streamed {
        Err(r) => (Err(r), false),
        Ok(Some(result)) => (result, false),
        Ok(None) => (
            fly(sets, options).map(|record| {
                let first = &record.branches[0];
                (
                    record.header,
                    reduce(reductions, &first.rows, &first.values, &first.events),
                )
            }),
            true,
        ),
    }
}
