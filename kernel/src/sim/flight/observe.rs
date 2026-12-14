//! The flight's hooks for an observer (sim/observer.rs): each a test of a flag unless one is watching. A coast flight
//! never calls them.
use super::Flight;
use crate::layout::FlightEventRow;
use crate::sim::observer::{self, OBSERVE_EVENTS, OBSERVE_STEPS};

impl Flight<'_> {
    fn observed(&self, what: u32) -> bool {
        observer::flags() & what != 0 && !self.coast
    }

    /// The index the branch being flown has in the answer.
    fn branch_index(&self) -> u32 {
        self.finished.len() as u32
    }

    /// A flight begins.
    pub(super) fn observe_begin(&self) {
        if self.observed(OBSERVE_EVENTS | OBSERVE_STEPS) {
            observer::begin();
        }
    }

    /// A branch begins, at the time it stands at.
    pub(super) fn observe_branch(&self) {
        if self.observed(OBSERVE_EVENTS | OBSERVE_STEPS) {
            observer::branch(self.branch_index(), self.branch.stage, self.branch.time);
        }
    }

    /// An event just recorded in the branch.
    pub(super) fn observe_event(&self, row: &FlightEventRow) {
        if self.observed(OBSERVE_EVENTS) {
            observer::event(self.branch_index(), row, self.branch.rows.last());
        }
    }

    /// The branch's last point, final now: the next is about to be stored, or the branch has ended.
    pub(super) fn observe_step(&self) {
        if self.observed(OBSERVE_STEPS)
            && let Some(last) = self.branch.rows.last()
        {
            observer::step(self.branch_index(), last);
        }
    }
}
