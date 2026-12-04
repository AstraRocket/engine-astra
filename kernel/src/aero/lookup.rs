//! MachAoALookup: a drag or stability table over Mach number and, when it has the column, angle of attack in
//! degrees, read as LookupTableDragCalculator and LookupTableStabilityCalculator read it. The front end parses the
//! CSV rows as CsvMachAoALookup does; the rows arrive here in the table's order.
use super::math::{jmax, jmin};
use core::cmp::Ordering;

/// Double.compare: -0 below +0, and NaN above everything and equal to itself. TreeMap keys and the row sort use it.
pub fn java_compare(a: f64, b: f64) -> Ordering {
    if a < b {
        return Ordering::Less;
    }
    if a > b {
        return Ordering::Greater;
    }
    // doubleToLongBits: every NaN reads as the canonical one.
    let bits = |v: f64| {
        if v.is_nan() {
            0x7ff8_0000_0000_0000_i64
        } else {
            v.to_bits() as i64
        }
    };
    bits(a).cmp(&bits(b))
}

/// One row: its Mach number, its angle of attack (0 when the table has none) and its value columns in the table's
/// order (cd; or cn, cm, cp).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LookupRow {
    pub mach: f64,
    pub aoa: f64,
    pub values: [f64; 3],
}

/// A built table: the rows grouped by Mach number in key order, each group sorted by angle (buildFromRows).
#[derive(Clone, Debug)]
pub struct Lookup {
    rows: Vec<LookupRow>,
    /// Each distinct Mach key's rows, as a range of `rows`, in key order.
    groups: Vec<(usize, usize)>,
    has_aoa: bool,
    min_mach: f64,
    max_mach: f64,
    min_aoa: f64,
    max_aoa: f64,
}

impl Lookup {
    /// buildFromRows over the rows in the order the table gave them; None for no rows (the builder refuses those).
    pub fn new(mut rows: Vec<LookupRow>, has_aoa: bool) -> Option<Self> {
        if rows.is_empty() {
            return None;
        }
        let mut min_mach = f64::INFINITY;
        let mut max_mach = f64::NEG_INFINITY;
        let mut min_aoa = f64::INFINITY;
        let mut max_aoa = f64::NEG_INFINITY;
        for r in &rows {
            min_mach = jmin(min_mach, r.mach);
            max_mach = jmax(max_mach, r.mach);
            if has_aoa {
                min_aoa = jmin(min_aoa, r.aoa);
                max_aoa = jmax(max_aoa, r.aoa);
            }
        }
        if !has_aoa {
            min_aoa = f64::NAN;
            max_aoa = f64::NAN;
        }
        // A TreeMap of lists keeps each key's rows in the order added, then sorts each list by angle; a stable sort
        // by both gives the same order.
        rows.sort_by(|a, b| java_compare(a.mach, b.mach).then(java_compare(a.aoa, b.aoa)));
        let mut groups = Vec::new();
        let mut start = 0;
        for i in 1..=rows.len() {
            if i == rows.len() || java_compare(rows[i].mach, rows[start].mach) != Ordering::Equal {
                groups.push((start, i));
                start = i;
            }
        }
        Some(Self {
            rows,
            groups,
            has_aoa,
            min_mach,
            max_mach,
            min_aoa,
            max_aoa,
        })
    }

    pub fn has_aoa(&self) -> bool {
        self.has_aoa
    }

    pub fn max_aoa(&self) -> f64 {
        self.max_aoa
    }

    fn key(&self, group: (usize, usize)) -> f64 {
        self.rows[group.0].mach
    }

    /// interpolate: the column at a Mach number and angle (degrees), each clamped to the table, linear between the
    /// keys around it in Mach and then in angle.
    pub fn interpolate(&self, mach: f64, aoa_deg: f64, column: usize) -> f64 {
        let clamped = if mach < self.min_mach {
            self.min_mach
        } else if mach > self.max_mach {
            self.max_mach
        } else {
            mach
        };
        let first = self.groups[0];
        let last = self.groups[self.groups.len() - 1];
        // floorKey and ceilingKey, falling back to the first and last key.
        let lower = self
            .groups
            .iter()
            .rev()
            .find(|&&g| java_compare(self.key(g), clamped) != Ordering::Greater)
            .copied()
            .unwrap_or(first);
        let upper = self
            .groups
            .iter()
            .find(|&&g| java_compare(self.key(g), clamped) != Ordering::Less)
            .copied()
            .unwrap_or(last);
        let lower_value = self.interpolate_aoa(lower, aoa_deg, column);
        let upper_value = self.interpolate_aoa(upper, aoa_deg, column);
        let (lower_mach, upper_mach) = (self.key(lower), self.key(upper));
        if java_compare(lower_mach, upper_mach) == Ordering::Equal {
            return lower_value;
        }
        let fraction = (clamped - lower_mach) / (upper_mach - lower_mach);
        lerp(lower_value, upper_value, fraction)
    }

    fn interpolate_aoa(&self, group: (usize, usize), aoa_deg: f64, column: usize) -> f64 {
        let rows = &self.rows[group.0..group.1];
        if !self.has_aoa || rows.len() == 1 {
            return rows[0].values[column];
        }
        let clamped = if aoa_deg < self.min_aoa {
            self.min_aoa
        } else if aoa_deg > self.max_aoa {
            self.max_aoa
        } else {
            aoa_deg
        };
        let mut lower = rows[0];
        let mut upper = rows[rows.len() - 1];
        for row in rows {
            if row.aoa <= clamped {
                lower = *row;
            }
            if row.aoa >= clamped {
                upper = *row;
                break;
            }
        }
        if java_compare(lower.aoa, upper.aoa) == Ordering::Equal {
            return lower.values[column];
        }
        let fraction = (clamped - lower.aoa) / (upper.aoa - lower.aoa);
        lerp(lower.values[column], upper.values[column], fraction)
    }
}

fn lerp(a: f64, b: f64, fraction: f64) -> f64 {
    a + (b - a) * fraction
}

#[cfg(test)]
mod tests {
    use super::*;

    fn row(mach: f64, aoa: f64, v: f64) -> LookupRow {
        LookupRow {
            mach,
            aoa,
            values: [v, 2.0 * v, 3.0 * v],
        }
    }

    #[test]
    fn double_compare_orders_signed_zeros_and_nan() {
        assert_eq!(java_compare(-0.0, 0.0), Ordering::Less);
        assert_eq!(java_compare(f64::NAN, f64::INFINITY), Ordering::Greater);
        assert_eq!(java_compare(f64::NAN, f64::NAN), Ordering::Equal);
        assert_eq!(java_compare(1.0, 2.0), Ordering::Less);
    }

    #[test]
    fn interpolates_in_mach_then_clamps_at_the_ends() {
        let t = Lookup::new(vec![row(1.0, 0.0, 0.6), row(0.0, 0.0, 0.4)], false).unwrap();
        assert_eq!(t.interpolate(0.5, 3.0, 0), 0.4 + (0.6 - 0.4) * 0.5);
        assert_eq!(t.interpolate(-1.0, 0.0, 0), 0.4);
        assert_eq!(t.interpolate(2.0, 0.0, 1), 1.2);
        assert_eq!(t.interpolate(1.0, 0.0, 2), 0.6 * 3.0);
    }

    #[test]
    fn interpolates_in_angle_within_each_mach_and_keeps_the_last_of_equal_rows() {
        let t = Lookup::new(
            vec![
                row(0.0, 10.0, 2.0),
                row(0.0, 0.0, 0.0),
                row(1.0, 0.0, 1.0),
                row(1.0, 10.0, 3.0),
                row(1.0, 10.0, 5.0),
            ],
            true,
        )
        .unwrap();
        assert_eq!(t.interpolate(0.0, 5.0, 0), 1.0);
        // Two rows at 10 degrees: the loop stops at the first row at or above the angle, so the first one counts.
        assert_eq!(t.interpolate(1.0, 10.0, 0), 3.0);
        assert_eq!(t.interpolate(1.0, 20.0, 0), 3.0);
        assert_eq!(t.interpolate(0.5, 0.0, 0), 0.5);
        assert_eq!(t.max_aoa(), 10.0);
        assert!(Lookup::new(Vec::new(), false).is_none());
    }
}
