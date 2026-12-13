//! The aero table and the design's aeroTable: the grid (crate::aero::table, `mach_grid` and `grid`), uniform nodes with
//! every branch point of the terms inserted, the Mach band below LOW_MACH four times finer and BRIDGE_BAND twice as fine, then the kernel's table
//! over it with direct evaluation beside it. Its interpolation bound is stated for the default steps (`FORCE_BOUND` and
//! `DRAG_BOUND` there); a coarser grid has a larger one.
use crate::bytes::{read_at, write_at};
use crate::layout::{STATUS_OK, TableGrid, TableRow};
use core::mem::size_of;

/// Mach numbers and angles (degrees) where a term changes branch, kept as nodes.
const MACH_BREAKS: [f64; 7] = [0.05, 0.5, 0.9, 1.0, 1.1, 1.5, 2.0];
const AOA_BREAKS_DEG: [f64; 4] = [10.0, 17.5, 20.0, 45.0];
const LOW_MACH: f64 = 0.1;
/// The supersonic model's fin CNa bridge runs from Mach 0.9 to its top, as low as 1.2, and bends hardest there.
const BRIDGE_BAND: (f64, f64) = (0.9, 1.5);
const BRIDGE_REFINE: f64 = 2.0;

/// The steps the stated bound holds for.
pub const TABLE_MACH_STEP: f64 = 0.01;
pub const TABLE_AOA_STEP_DEG: f64 = 0.25;

fn grid(max: f64, step: f64, breaks: &[f64]) -> Vec<f64> {
    let n = libm::ceil(max / step);
    let inside: Vec<f64> = breaks
        .iter()
        .copied()
        .filter(|&b| b > 0.0 && b < max)
        .collect();
    let mut nodes = Vec::new();
    let mut i = 0.0;
    while i <= n {
        let x = crate::front::math::jmin(i * step, max);
        if inside.iter().all(|&b| (x - b).abs() >= step * 1e-6) {
            nodes.push(x);
        }
        i += 1.0;
    }
    nodes.extend_from_slice(&inside);
    nodes.sort_by(|a, b| a.total_cmp(b));
    (0..nodes.len())
        .filter(|&i| i == 0 || (nodes[i] - nodes[i - 1]).abs() >= step * 1e-6)
        .map(|i| nodes[i])
        .collect()
}

/// The Mach nodes up to `max`.
pub fn mach_grid(max: f64, step: f64) -> Vec<f64> {
    let fine = step / 4.0;
    let n = libm::floor(crate::front::math::jmin(LOW_MACH, max) / fine);
    let mut breaks = Vec::new();
    let mut i = 1.0;
    while i <= n {
        breaks.push(i * fine);
        i += 1.0;
    }
    let band = step / BRIDGE_REFINE;
    let first = libm::ceil(BRIDGE_BAND.0 / band);
    let mut k = first;
    while k * band < BRIDGE_BAND.1 && k * band < max {
        breaks.push(k * band);
        k += 1.0;
    }
    breaks.extend_from_slice(&MACH_BREAKS);
    grid(max, step, &breaks)
}

/// The angle nodes up to `max_deg`, in radians, converted as java.lang.Math.toRadians does.
pub fn aoa_grid(max_deg: f64, step_deg: f64) -> Vec<f64> {
    grid(max_deg, step_deg, &AOA_BREAKS_DEG)
        .into_iter()
        .map(|d| d * 0.017453292519943295)
        .collect()
}

/// A design's aero table and, beside it, direct evaluation at any point. Angles in radians.
pub struct AeroTable {
    model: Vec<u8>,
    grid: Vec<u8>,
    rows: Vec<u8>,
}

fn refused(call: &str, status: u32) -> String {
    format!("astra kernel refused {call} (status {status})")
}

impl AeroTable {
    /// The kernel's table of a model over these Mach numbers and angles (rad).
    pub fn build(model: Vec<u8>, machs: &[f64], aoas: &[f64]) -> Result<AeroTable, String> {
        let mut grid = vec![0u8; size_of::<TableGrid>() + (machs.len() + aoas.len()) * 8];
        write_at(
            &mut grid,
            0,
            TableGrid {
                mach_count: machs.len() as u32,
                aoa_count: aoas.len() as u32,
            },
        );
        for (i, v) in machs.iter().chain(aoas).enumerate() {
            write_at(&mut grid, size_of::<TableGrid>() + i * 8, *v);
        }
        let mut rows = vec![0u8; machs.len() * aoas.len() * size_of::<TableRow>()];
        let status = crate::aero_table(&model, &grid, &mut rows);
        if status != STATUS_OK {
            return Err(refused("the table", status));
        }
        Ok(AeroTable { model, grid, rows })
    }

    /// The table interpolated at a Mach number and angle (rad).
    pub fn lookup(&self, mach: f64, aoa: f64) -> Result<TableRow, String> {
        let mut out = [0u8; size_of::<TableRow>()];
        let status = crate::aero_table_lookup(&self.grid, &self.rows, mach, aoa, &mut out);
        if status != STATUS_OK {
            return Err(refused("the table lookup", status));
        }
        Ok(read_at(&out, 0).expect("a TableRow"))
    }

    /// Direct evaluation of the model at a Mach number and angle (rad), what a table node holds.
    pub fn direct(&self, mach: f64, aoa: f64) -> Result<TableRow, String> {
        let mut out = [0u8; size_of::<TableRow>()];
        let status = crate::aero_point(&self.model, mach, aoa, &mut out);
        if status != STATUS_OK {
            return Err(refused("the point", status));
        }
        Ok(read_at(&out, 0).expect("a TableRow"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grids_keep_every_branch_point() {
        let machs = mach_grid(2.0, TABLE_MACH_STEP);
        for b in MACH_BREAKS {
            assert!(machs.contains(&b), "{b}");
        }
        assert_eq!(machs[0], 0.0);
        assert_eq!(*machs.last().unwrap(), 2.0);
        assert!(machs.windows(2).all(|w| w[0] < w[1]));
        let aoas = aoa_grid(10.0, TABLE_AOA_STEP_DEG);
        assert_eq!(aoas.len(), 41);
        assert_eq!(*aoas.last().unwrap(), 10.0 * 0.017453292519943295);
    }
}
