//! Flight events and the queue that orders them: simulation/FlightEvent (its types, their ordinals and compareTo)
//! and EventQueue, a java.util.PriorityQueue. The queue is that class's binary heap, sift for sift, because events
//! that compare equal come out in the order its heap gives them, not the order they went in, and that order is the
//! order a flight records them in.
use core::cmp::Ordering;

/// FlightEvent.Type, in its declaration order (the ordinal is compareTo's last key).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Kind {
    Launch = 0,
    Ignition = 1,
    Liftoff = 2,
    LaunchRod = 3,
    Burnout = 4,
    EjectionCharge = 5,
    StageSeparation = 6,
    Apogee = 7,
    RecoveryDeviceDeployment = 8,
    GroundHit = 9,
    SimulationEnd = 10,
    Altitude = 11,
    Tumble = 12,
    SimWarn = 13,
    SimAbort = 14,
    /// Never raised here (a failed flight returns `Failed`); kept so the ordinals are FlightEvent.Type's.
    #[allow(dead_code)]
    Exception = 15,
}

/// What an event came from: FlightEvent.getSource, and the index into the model's table it names.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    None,
    /// The rocket itself, whose stage number is -1.
    Rocket,
    /// A loaded motor's mount, by motor index.
    Mount(u32),
    /// A stage, by stage number.
    Stage(u32),
    /// A recovery device, by its row in the recovery table.
    Device(u32),
}

/// One FlightEvent: its type, time, source, and what the handlers read of its data.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Event {
    pub kind: Kind,
    pub time: f64,
    pub source: Source,
    /// The source's stage number, -1 for the rocket; unread for an event with no source.
    pub stage: i64,
    /// The motor an IGNITION, BURNOUT or EJECTION_CHARGE event carries, or a SIM_ABORT's cause.
    pub data: u32,
    /// An ALTITUDE event's (before, after) altitudes; none for the thrust curve's step markers.
    pub altitudes: Option<(f64, f64)>,
    /// The event's identity in its queue (Java compares the objects), given when it is queued.
    pub id: u64,
}

impl Event {
    pub fn new(kind: Kind, time: f64, source: Source, stage: i64) -> Self {
        Self {
            kind,
            time,
            source,
            stage,
            data: 0,
            altitudes: None,
            id: 0,
        }
    }

    /// An event with no source.
    pub fn bare(kind: Kind, time: f64) -> Self {
        Self::new(kind, time, Source::None, 0)
    }

    pub fn with_data(mut self, data: u32) -> Self {
        self.data = data;
        self
    }

    /// FlightEvent.compareTo: time, then sourceless first, then the bigger stage number, then the type's ordinal.
    pub fn compare(&self, o: &Event) -> Ordering {
        if self.time < o.time {
            return Ordering::Less;
        }
        if self.time > o.time {
            return Ordering::Greater;
        }
        let mine = self.source != Source::None;
        let theirs = o.source != Source::None;
        if !mine && theirs {
            return Ordering::Less;
        }
        if mine && !theirs {
            return Ordering::Greater;
        }
        if mine && theirs {
            if self.stage > o.stage {
                return Ordering::Less;
            }
            if self.stage < o.stage {
                return Ordering::Greater;
            }
        }
        (self.kind as u32).cmp(&(o.kind as u32))
    }
}

/// java.util.PriorityQueue over FlightEvent.compareTo.
#[derive(Clone, Debug, Default)]
pub struct EventQueue {
    heap: Vec<Event>,
    /// The next event's identity.
    next_id: u64,
}

impl EventQueue {
    pub fn with_capacity(n: usize) -> Self {
        Self {
            heap: Vec::with_capacity(n),
            next_id: 1,
        }
    }

    pub fn is_empty(&self) -> bool {
        self.heap.is_empty()
    }

    pub fn peek(&self) -> Option<&Event> {
        self.heap.first()
    }

    /// offer: a new event, given its identity, sifted up from the end.
    pub fn add(&mut self, mut e: Event) {
        e.id = self.next_id;
        self.next_id += 1;
        self.offer(e);
    }

    /// offer: siftUp from the end, the event keeping its identity.
    fn offer(&mut self, e: Event) {
        let k = self.heap.len();
        self.heap.push(e);
        self.sift_up(k, e);
    }

    fn sift_up(&mut self, mut k: usize, x: Event) {
        while k > 0 {
            let parent = (k - 1) >> 1;
            if x.compare(&self.heap[parent]) != Ordering::Less {
                break;
            }
            self.heap[k] = self.heap[parent];
            k = parent;
        }
        self.heap[k] = x;
    }

    /// siftDown over the heap's first `n` slots.
    fn sift_down(&mut self, mut k: usize, x: Event, n: usize) {
        let half = n >> 1;
        while k < half {
            let mut child = 2 * k + 1;
            let right = child + 1;
            if right < n && self.heap[child].compare(&self.heap[right]) == Ordering::Greater {
                child = right;
            }
            if x.compare(&self.heap[child]) != Ordering::Greater {
                break;
            }
            self.heap[k] = self.heap[child];
            k = child;
        }
        self.heap[k] = x;
    }

    /// poll: the head out, the last element sifted down from the root.
    pub fn poll(&mut self) -> Option<Event> {
        let n = self.heap.len();
        if n == 0 {
            return None;
        }
        let result = self.heap[0];
        let x = self.heap[n - 1];
        self.heap.pop();
        let n = n - 1;
        if n > 0 {
            self.sift_down(0, x, n);
        }
        Some(result)
    }

    /// removeAt: the event at `i` out, the last one moved into its place and sifted; the moved event when it went up,
    /// past `i`, which an iterator then has to visit from its forget-me-not list.
    fn remove_at(&mut self, i: usize) -> Option<Event> {
        let s = self.heap.len() - 1;
        if s == i {
            self.heap.pop();
            return None;
        }
        let moved = self.heap[s];
        self.heap.pop();
        self.sift_down(i, moved, s);
        if self.heap[i].id == moved.id {
            self.sift_up(i, moved);
            if self.heap[i].id != moved.id {
                return Some(moved);
            }
        }
        None
    }

    /// A copy as `new SimulationStatus(orig)` makes it: addAll over the original's iterator, which is its array order.
    pub fn copy(&self) -> Self {
        let mut out = Self {
            heap: Vec::with_capacity(self.heap.capacity()),
            next_id: self.next_id,
        };
        for &e in &self.heap {
            out.offer(e);
        }
        out
    }

    /// Every event `keep` refuses taken out through the queue's iterator (SimulationStatus.removeUnattachedEvents):
    /// in array order, an element a removal moves behind the cursor visited last, as PriorityQueue.Itr does.
    pub fn retain(&mut self, keep: impl Fn(&Event) -> bool) {
        let mut cursor = 0;
        let mut forget_me_not: Vec<Event> = Vec::new();
        let mut next_forgotten = 0;
        loop {
            if cursor < self.heap.len() {
                let last = cursor;
                let e = self.heap[cursor];
                cursor += 1;
                if !keep(&e) {
                    match self.remove_at(last) {
                        None => cursor -= 1,
                        Some(moved) => forget_me_not.push(moved),
                    }
                }
            } else if next_forgotten < forget_me_not.len() {
                let e = forget_me_not[next_forgotten];
                next_forgotten += 1;
                if !keep(&e)
                    && let Some(i) = self.heap.iter().position(|q| q.id == e.id)
                {
                    self.remove_at(i);
                }
            } else {
                break;
            }
        }
    }

    /// Whether any queued event matches.
    pub fn any(&self, f: impl Fn(&Event) -> bool) -> bool {
        self.heap.iter().any(f)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn events_order_by_time_source_stage_and_type() {
        let launch = Event::new(Kind::Launch, 0.0, Source::Rocket, -1);
        let ignition = Event::new(Kind::Ignition, 0.0, Source::Mount(0), 0);
        let liftoff = Event::bare(Kind::Liftoff, 0.0);
        let upper = Event::new(Kind::Ignition, 0.0, Source::Mount(1), 1);
        assert_eq!(liftoff.compare(&launch), Ordering::Less);
        assert_eq!(upper.compare(&ignition), Ordering::Less);
        assert_eq!(ignition.compare(&launch), Ordering::Less);
        assert_eq!(
            Event::bare(Kind::Apogee, 1.0).compare(&launch),
            Ordering::Greater
        );
    }

    #[test]
    fn the_queue_polls_in_order() {
        let mut q = EventQueue::default();
        for t in [3.0, 1.0, 2.0, 0.5, 2.5] {
            q.add(Event::bare(Kind::Altitude, t));
        }
        let mut out = vec![];
        while let Some(e) = q.poll() {
            out.push(e.time);
        }
        assert_eq!(out, vec![0.5, 1.0, 2.0, 2.5, 3.0]);
    }

    #[test]
    fn a_copy_keeps_the_heap_and_removal_keeps_it_a_heap() {
        let mut q = EventQueue::with_capacity(8);
        for (t, stage) in [(5.0, 0), (1.0, 2), (3.0, 1), (0.5, 0), (2.0, 2), (4.0, 1)] {
            q.add(Event::new(
                Kind::Burnout,
                t,
                Source::Stage(stage),
                i64::from(stage),
            ));
        }
        // addAll over the iterator re-offers each event in array order, which leaves a heap as it was.
        let copy = q.copy();
        assert_eq!(copy.heap, q.heap);
        // Removing stage 1's events through the iterator leaves the others, still polled in order.
        q.retain(|e| e.stage != 1);
        let times: Vec<f64> = core::iter::from_fn(|| q.poll()).map(|e| e.time).collect();
        assert_eq!(times, vec![0.5, 1.0, 2.0, 5.0]);
    }

    #[test]
    fn iterator_removal_visits_an_event_moved_behind_the_cursor() {
        // removeAt at 3 moves the last event (time 1) up past the cursor; Itr keeps it in forgetMeNot and visits it
        // last, so the predicate still sees it.
        let mut q = EventQueue::with_capacity(8);
        for t in [0.0, 5.0, 2.0, 6.0, 7.0, 3.0, 4.0, 1.0] {
            q.add(Event::bare(Kind::Altitude, t));
        }
        let seen = core::cell::RefCell::new(Vec::new());
        q.retain(|e| {
            seen.borrow_mut().push(e.time);
            e.time != 6.0 && e.time != 1.0
        });
        let mut visited = seen.into_inner();
        visited.sort_by(f64::total_cmp);
        assert_eq!(visited, vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0]);
        let times: Vec<f64> = core::iter::from_fn(|| q.poll()).map(|e| e.time).collect();
        assert_eq!(times, vec![0.0, 2.0, 3.0, 4.0, 5.0, 7.0]);
    }

    #[test]
    fn equal_events_leave_in_the_heap_order_not_the_insertion_order() {
        // java.util.PriorityQueue: offer a, b, c with equal keys behind a smaller one, then poll. The heap after the
        // offers is [s, a, b, c]; polling s moves c to the root, where an equal key stops the sift, and polling c
        // then moves b there: c, b, a.
        let mut q = EventQueue::default();
        let s = Event::bare(Kind::Altitude, 0.0);
        q.add(s);
        for d in 1..=3 {
            q.add(Event::new(Kind::Ignition, 1.0, Source::Mount(d), 0).with_data(d));
        }
        q.poll();
        let order: Vec<u32> = core::iter::from_fn(|| q.poll()).map(|e| e.data).collect();
        assert_eq!(order, vec![3, 2, 1]);
    }
}
