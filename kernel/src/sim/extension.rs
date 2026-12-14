//! Extending a flight as it flies: a host's extension, called at the hooks OpenRocket's SimulationListener has (the
//! flight's start and end, before and after each step, each event handled, and the wind, thrust, mass and aerodynamic
//! coefficients at each evaluation), where what it writes back flows into the flight. An extended flight is no longer
//! the unextended one, so it falls outside the goldens and its answer says `extended`.
//!
//! An extension is installed for one call (`extend`) and called only at the hooks its flags (EXTEND_*) name. With none
//! installed, each hook is one test of a flag. What each hook is given and may change is the `values` layout below;
//! front/sim/extend.rs passes it to the host as it stands.
//!
//! The flights an extension's state cannot follow are not flown when extended: the coast flight that finds the optimum
//! delay (whose figure is then NaN) and the rail exit probe's flight (whose rod length is then NaN). A hook's `Stop`
//! ends the flight as failed (FAIL_EXTENSION) at the next step, and no hook is called after it.
use crate::layout::{FlightEventRow, FlightRow};
use std::cell::{Cell, RefCell};

/// The flight begins.
pub const EXTEND_START: u32 = 1;
/// The flight has ended, every branch flown or the flight failed.
pub const EXTEND_END: u32 = 2;
/// Before each step: the branch's state may change, and actions may be queued.
pub const EXTEND_PRE_STEP: u32 = 4;
/// After each step, past astra's own listeners: the branch's state may change, and actions may be queued.
pub const EXTEND_POST_STEP: u32 = 8;
/// Each event the flight handles (but the ALTITUDE events each step queues), before it acts: it may be skipped.
pub const EXTEND_EVENT: u32 = 16;
/// The wind at each evaluation.
pub const EXTEND_WIND: u32 = 32;
/// The thrust at each evaluation.
pub const EXTEND_THRUST: u32 = 64;
/// The rocket's mass, CG and inertias at each evaluation.
pub const EXTEND_MASS: u32 = 128;
/// The aerodynamic coefficients at each evaluation of the flight stepper (not under recovery or tumbling).
pub const EXTEND_AERO: u32 = 256;

/// What a hook answers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reply {
    /// Carry on, with whatever the hook wrote.
    Go,
    /// Skip the event (the event hook only; elsewhere it is `Go`).
    Skip,
    /// Stop the flight: it fails as FAIL_EXTENSION.
    Stop,
}

impl Reply {
    /// The host's code: 0 go, 1 skip, anything else stop.
    pub fn from_code(code: i32) -> Reply {
        match code {
            0 => Reply::Go,
            1 => Reply::Skip,
            _ => Reply::Stop,
        }
    }
}

/// The point every hook but start and end is given first: the time, position (m), velocity (m/s), orientation
/// quaternion (w, x, y, z) and rotation (rad/s), world frame. At a step hook it is the branch's state, which the hook
/// may change (all but the time); at an evaluation, the point the stepper evaluates at (an RK4 step evaluates four),
/// read only.
pub const POINT: usize = 14;

/// The step hooks' and the event hook's values: POINT, then these, then the branch's last stored point's series
/// (the `seriesKeys` order; NaN for each when it has none).
pub mod step {
    /// Bits: 1 liftoff, 2 launch guide cleared, 4 apogee reached, 8 tumbling, 16 landed, 32 a device deployed.
    pub const FLAGS: usize = super::POINT;
    /// The branch's stage, -1 for none.
    pub const STAGE: usize = FLAGS + 1;
    /// How many actions the hook queued: 0 when called.
    pub const ACTION_COUNT: usize = STAGE + 1;
    /// The actions, each (code, target, delay s): ACTION_END, ACTION_DEPLOY a device id, ACTION_IGNITE a stage's
    /// motors, ACTION_SEPARATE a stage.
    pub const ACTIONS: usize = ACTION_COUNT + 1;
    pub const MAX_ACTIONS: usize = 8;
    /// Where the last stored point's series start.
    pub const SERIES: usize = ACTIONS + 3 * MAX_ACTIONS;
}

pub const ACTION_END: u32 = 1;
pub const ACTION_DEPLOY: u32 = 2;
pub const ACTION_IGNITE: u32 = 3;
pub const ACTION_SEPARATE: u32 = 4;

/// The wind hook's values after POINT: the altitude above sea level (m), then the wind (m/s, world frame), which it
/// may change.
pub mod wind {
    pub const ALTITUDE: usize = super::POINT;
    pub const WIND: usize = ALTITUDE + 1;
    pub const LEN: usize = WIND + 3;
}

/// The thrust hook's values after POINT: the air pressure (Pa), then the thrust (N), which it may change.
pub mod thrust {
    pub const PRESSURE: usize = super::POINT;
    pub const THRUST: usize = PRESSURE + 1;
    pub const LEN: usize = THRUST + 1;
}

/// The mass hook's values after POINT, each of which it may change: the rocket's mass (kg), its CG's distance from
/// the nose (m), and its longitudinal (Iyy) and rotational (Ixx) inertias (kg m²).
pub mod mass {
    pub const MASS: usize = super::POINT;
    pub const CG: usize = MASS + 1;
    pub const IYY: usize = CG + 1;
    pub const IXX: usize = IYY + 1;
    pub const LEN: usize = IXX + 1;
}

/// The aero hook's values after POINT: the Mach number, angle of attack (rad) and airspeed (m/s), then the
/// coefficients it may change: normal force, pitch moment, side force, yaw moment, roll moment and drag (CD).
pub mod aero {
    pub const MACH: usize = super::POINT;
    pub const AOA: usize = MACH + 1;
    pub const AIRSPEED: usize = AOA + 1;
    pub const CN: usize = AIRSPEED + 1;
    pub const CM: usize = CN + 1;
    pub const CSIDE: usize = CM + 1;
    pub const CYAW: usize = CSIDE + 1;
    pub const CROLL: usize = CYAW + 1;
    pub const CD: usize = CROLL + 1;
    pub const LEN: usize = CD + 1;
}

/// What a host does at each hook.
pub trait FlightExtension {
    /// A flight begins.
    fn start(&mut self) -> Reply;
    /// The flight has ended; `failed` when it gave no answer.
    fn end(&mut self, failed: bool);
    /// An event about to be handled, with the step values (`step`, up to SERIES) of the branch it is handled in and
    /// the branch's last stored point, whose series follow them.
    fn event(
        &mut self,
        branch: u32,
        event: &FlightEventRow,
        values: &mut [f64],
        row: Option<&FlightRow>,
    ) -> Reply;
    /// A step hook (EXTEND_PRE_STEP or EXTEND_POST_STEP), as `event` gives its values.
    fn step(
        &mut self,
        hook: u32,
        branch: u32,
        values: &mut [f64],
        row: Option<&FlightRow>,
    ) -> Reply;
    /// An evaluation's hook (EXTEND_WIND, EXTEND_THRUST, EXTEND_MASS or EXTEND_AERO), with its values.
    fn hook(&mut self, hook: u32, branch: u32, values: &mut [f64]) -> Reply;
}

thread_local! {
    static FLAGS: Cell<u32> = const { Cell::new(0) };
    static STOPPED: Cell<bool> = const { Cell::new(false) };
    static EXTENSION: RefCell<Option<Box<dyn FlightExtension>>> = const { RefCell::new(None) };
}

/// Takes the extension out again however `extend`'s call ends.
struct Installed(u32, bool);

impl Drop for Installed {
    fn drop(&mut self) {
        FLAGS.set(self.0);
        STOPPED.set(self.1);
        EXTENSION.with_borrow_mut(Option::take);
    }
}

/// Runs `run` with the extension called at the hooks `flags` (EXTEND_*) names; flags 0 extends nothing.
pub fn extend<R>(flags: u32, extension: Box<dyn FlightExtension>, run: impl FnOnce() -> R) -> R {
    if flags == 0 {
        return run();
    }
    EXTENSION.set(Some(extension));
    let _installed = Installed(FLAGS.replace(flags), STOPPED.replace(false));
    run()
}

/// The EXTEND_* flags of the extension installed now; 0 for none.
#[inline]
pub fn flags() -> u32 {
    FLAGS.get()
}

/// Whether a hook has stopped the flight.
#[inline]
pub fn stopped() -> bool {
    STOPPED.get()
}

/// A hook's reply noted: a stop holds for the rest of the call.
fn noted(reply: Reply) -> Reply {
    if reply == Reply::Stop {
        STOPPED.set(true);
    }
    reply
}

fn with(call: impl FnOnce(&mut dyn FlightExtension) -> Reply) -> Reply {
    if STOPPED.get() {
        return Reply::Go;
    }
    noted(EXTENSION.with_borrow_mut(|e| match e.as_mut() {
        Some(e) => call(e.as_mut()),
        None => Reply::Go,
    }))
}

pub(crate) fn start() {
    with(|e| e.start());
}

pub(crate) fn end(failed: bool) {
    EXTENSION.with_borrow_mut(|e| {
        if let Some(e) = e.as_mut() {
            e.end(failed);
        }
    });
}

pub(crate) fn event(
    branch: u32,
    event: &FlightEventRow,
    values: &mut [f64],
    row: Option<&FlightRow>,
) -> Reply {
    with(|e| e.event(branch, event, values, row))
}

pub(crate) fn step(hook: u32, branch: u32, values: &mut [f64], row: Option<&FlightRow>) -> Reply {
    with(|e| e.step(hook, branch, values, row))
}

pub(crate) fn hook(hook: u32, branch: u32, values: &mut [f64]) -> Reply {
    with(|e| e.hook(hook, branch, values))
}
