//! BranchSeries: a type's points against time, read at a time or over a range.

/// A type's points against time as BranchSeries keeps them: a time repeated keeps the later value.
#[derive(Clone, Debug, Default)]
pub(super) struct Series {
    x: Vec<f64>,
    y: Vec<f64>,
}

impl Series {
    pub(super) fn clear(&mut self) {
        self.x.clear();
        self.y.clear();
    }

    pub(super) fn add(&mut self, t: f64, v: f64) {
        let n = self.x.len();
        if n > 0 && t == self.x[n - 1] {
            self.y[n - 1] = v;
        } else {
            // A branch's time never runs back: the flight fails such a step (FAIL_BACKWARDS).
            self.x.push(t);
            self.y.push(v);
        }
    }

    /// The branch's last point laid over the final ones: the earlier value it replaces, if its time repeats one.
    pub(super) fn lay(&mut self, t: f64, v: f64) -> Option<f64> {
        let n = self.x.len();
        if n > 0 && t == self.x[n - 1] {
            Some(core::mem::replace(&mut self.y[n - 1], v))
        } else {
            self.x.push(t);
            self.y.push(v);
            None
        }
    }

    pub(super) fn lift(&mut self, laid: Option<f64>) {
        match laid {
            Some(v) => {
                let n = self.y.len();
                self.y[n - 1] = v;
            }
            None => {
                self.x.pop();
                self.y.pop();
            }
        }
    }

    /// `at` is the first point not before t: that point's value at its own time, linear from the point before it
    /// otherwise, and the last value past them all.
    fn between(&self, at: usize, t: f64) -> f64 {
        let n = self.x.len();
        if at == n {
            return self.y[n - 1];
        }
        if at == 0 || self.x[at] == t {
            return self.y[at];
        }
        let x1 = self.x[at - 1];
        let y1 = self.y[at - 1];
        (t - x1) / (self.x[at] - x1) * (self.y[at] - y1) + y1
    }

    /// The first point at or after t; a NaN is after them all, as in the interpolator.
    pub(super) fn value_at(&self, t: f64) -> f64 {
        let (mut lo, mut hi) = (0, self.x.len());
        while lo < hi {
            let mid = (lo + hi) >> 1;
            if self.x[mid] >= t {
                hi = mid;
            } else {
                lo = mid + 1;
            }
        }
        self.between(lo, t)
    }

    /// At ascending times, as ArrayUtils.range makes them.
    pub(super) fn values_at(&self, times: &[f64], out: &mut Vec<f64>) {
        let mut at = 0;
        for &t in times {
            out.push(self.sample(&mut at, t));
        }
    }

    /// The value at t, one of ascending times: the search for the first point at or after it starts at `at`, where the
    /// time before it left off, and stays there for the next.
    pub(super) fn sample(&self, at: &mut usize, t: f64) -> f64 {
        while *at < self.x.len() && !(self.x[*at] >= t) {
            *at += 1;
        }
        self.between(*at, t)
    }

    /// The time of the point before the last: a value at a time no later than it reads only points before the last,
    /// which never change again (a point stored at the last one's time replaces only that one's value).
    pub(super) fn settled(&self) -> f64 {
        let n = self.x.len();
        if n >= 2 {
            self.x[n - 2]
        } else {
            f64::NEG_INFINITY
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn a_series_keeps_the_later_value_of_a_repeated_time_and_interpolates() {
        let mut s = Series::default();
        s.add(0.0, 0.0);
        s.add(1.0, 10.0);
        s.add(1.0, 20.0);
        s.add(2.0, 40.0);
        assert_eq!(s.value_at(0.5), 10.0);
        assert_eq!(s.value_at(1.0), 20.0);
        assert_eq!(s.value_at(1.5), 30.0);
        assert_eq!(s.value_at(9.0), 40.0);
        assert_eq!(s.value_at(f64::NAN), 40.0);
        assert_eq!(s.value_at(-1.0), 0.0);
        let laid = s.lay(2.0, 50.0);
        assert_eq!(s.value_at(2.0), 50.0);
        s.lift(laid);
        assert_eq!(s.value_at(2.0), 40.0);
        let laid = s.lay(3.0, 60.0);
        assert_eq!(s.value_at(2.5), 50.0);
        s.lift(laid);
        assert_eq!(s.x.len(), 3);
        let mut out = Vec::new();
        s.values_at(&[0.0, 0.5, 1.5, 5.0], &mut out);
        assert_eq!(out, vec![0.0, 10.0, 30.0, 40.0]);
    }
}
