//! Watching a flight as it flies: a host's observer, called when the flight handles an event and, when asked, at each
//! point it stores. It only reads: nothing it is given flows back into the flight, so an observed flight is the
//! unobserved one to the bit.
//!
//! An observer is installed for one call (`observe`) and sees the flights flown inside it, each announced by `begin`:
//! a batch sample flown again in full (`fly_summary`) begins again. A coast flight (computeCoastTime) never reaches
//! it, and a probe flight is flown `paused`. With none installed, each hook is one test of a flag.
//!
//! Branches arrive in the order the flight flies them: each separated stage's after the stack's, each announced by
//! `branch`. A branch after the first repeats the stack's points up to its separation; those are not stepped again.
use crate::layout::{FlightEventRow, FlightRow};
use std::cell::{Cell, RefCell};

/// Call `event` at each event the flight handles.
pub const OBSERVE_EVENTS: u32 = 1;
/// Call `step` at each point the flight stores, once it is final.
pub const OBSERVE_STEPS: u32 = 2;

/// What a host is told as a flight flies.
pub trait FlightObserver {
    /// A flight begins.
    fn begin(&mut self);
    /// A branch begins: its index in the answer's branches, and its stage (NO_STAGE for none).
    fn branch(&mut self, branch: u32, stage: u32);
    /// An event handled, as the answer records it, and the branch's last point as it stands then.
    fn event(&mut self, branch: u32, event: &FlightEventRow, row: Option<&FlightRow>);
    /// A point stored and final.
    fn step(&mut self, branch: u32, row: &FlightRow);
}

thread_local! {
    static FLAGS: Cell<u32> = const { Cell::new(0) };
    static OBSERVER: RefCell<Option<Box<dyn FlightObserver>>> = const { RefCell::new(None) };
    /// The time the branch being flown starts at; its points up to it were the stack's.
    static AFTER: Cell<f64> = const { Cell::new(f64::NEG_INFINITY) };
}

/// Takes the observer out again however `observe`'s call ends.
struct Installed(u32);

impl Drop for Installed {
    fn drop(&mut self) {
        FLAGS.set(self.0);
        OBSERVER.with_borrow_mut(Option::take);
    }
}

/// Runs `run` with the observer watching the flights in it, as `flags` (OBSERVE_*) asks; flags 0 watches nothing.
pub fn observe<R>(flags: u32, observer: Box<dyn FlightObserver>, run: impl FnOnce() -> R) -> R {
    if flags == 0 {
        return run();
    }
    OBSERVER.set(Some(observer));
    let _installed = Installed(FLAGS.replace(flags));
    run()
}

/// Runs `run` unwatched: a probe flight inside an observed call.
pub fn paused<R>(run: impl FnOnce() -> R) -> R {
    struct Restore(u32);
    impl Drop for Restore {
        fn drop(&mut self) {
            FLAGS.set(self.0);
        }
    }
    let _restore = Restore(FLAGS.replace(0));
    run()
}

/// The OBSERVE_* flags of the observer watching now; 0 for none.
#[inline]
pub fn flags() -> u32 {
    FLAGS.get()
}

fn with(call: impl FnOnce(&mut dyn FlightObserver)) {
    OBSERVER.with_borrow_mut(|o| {
        if let Some(o) = o.as_mut() {
            call(o.as_mut());
        }
    });
}

pub(crate) fn begin() {
    with(|o| o.begin());
}

pub(crate) fn branch(branch: u32, stage: u32, time: f64) {
    AFTER.set(if branch == 0 { f64::NEG_INFINITY } else { time });
    with(|o| o.branch(branch, stage));
}

pub(crate) fn event(branch: u32, event: &FlightEventRow, row: Option<&FlightRow>) {
    with(|o| o.event(branch, event, row));
}

pub(crate) fn step(branch: u32, row: &FlightRow) {
    if row.time > AFTER.get() {
        with(|o| o.step(branch, row));
    }
}
