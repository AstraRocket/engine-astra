//! Aero tables: a design's CP, CNa, CN and drag tabulated once over a
//! Mach by angle-of-attack grid and interpolated bilinearly, with direct evaluation (`direct`) kept beside them. Every
//! node is a direct evaluation at the fresh FlightConditions defaults (standard 20 °C sea-level air, zero roll angle
//! and roll rate), so a table is exact at its nodes.
//!
//! Error bound. Inside a cell where a coefficient is twice differentiable, bilinear interpolation is off by at most
//! (dM² max|f_MM| + dα² max|f_αα|) / 8. The terms are only piecewise smooth in Mach (the subsonic, transonic and
//! supersonic branches meet at Mach 0.5, 0.9, 1.0, 1.5 and 2) and in angle (10 and 17.5 to 20 degrees), and across a
//! kink the error grows to a quarter of the cell width times the jump in slope. `grid` therefore puts a node on every
//! branch point, so no cell straddles one, and the bound is stated for that grid, as measured against `direct` (the
//! kernel tests check it): with Mach nodes 0.01 apart and angle nodes
//! a quarter degree apart (four times finer in Mach below `LOW_MACH`, twice as fine across `BRIDGE_BAND`), CP, CNa and CN stay within `FORCE_BOUND` of
//! direct evaluation and the drag coefficients within `DRAG_BOUND`, each relative to the coefficient's largest
//! magnitude in the table.
use super::body_drag::NoseTable;
use super::conditions::Conditions;
use super::{Model, rocket_drag, rocket_forces_at};
use crate::layout::TableRow;

// The grids and bounds the accuracy tests hold a table to.

/// The stated bounds for `mach_grid(…, 0.01)` by `grid(…, 0.25°)`: interpolated minus direct, over the
/// coefficient's largest magnitude in the table.
#[cfg(test)]
pub const FORCE_BOUND: f64 = 5e-4;
#[cfg(test)]
pub const DRAG_BOUND: f64 = 2e-3;

/// The Mach numbers and angles every grid keeps as nodes, because a term changes branch there.
#[cfg(test)]
pub const MACH_BREAKS: [f64; 7] = [0.05, 0.5, 0.9, 1.0, 1.1, 1.5, 2.0];
#[cfg(test)]
pub const AOA_BREAKS_DEG: [f64; 4] = [10.0, 17.5, 20.0, 45.0];

/// Friction's Reynolds-number fit runs through ln(Re), whose curvature grows without limit toward Mach 0, so the
/// Mach grid is four times finer below this.
#[cfg(test)]
pub const LOW_MACH: f64 = 0.1;

/// The supersonic model's fin CNa bridge runs from Mach 0.9 to its top, as low as 1.2, and bends hardest there, so
/// the Mach grid is finer by this factor across the band.
#[cfg(test)]
pub const BRIDGE_BAND: (f64, f64) = (0.9, 1.5);
#[cfg(test)]
pub const BRIDGE_REFINE: f64 = 2.0;

/// A Mach grid: `grid` with the low-Mach band refined.
#[cfg(test)]
pub fn mach_grid(max: f64, step: f64) -> Vec<f64> {
    let fine = step / 4.0;
    let n = libm::floor(LOW_MACH.min(max) / fine) as usize;
    let mut breaks: Vec<f64> = (1..=n).map(|i| i as f64 * fine).collect();
    let band = step / BRIDGE_REFINE;
    let mut k = libm::ceil(BRIDGE_BAND.0 / band);
    while k * band < BRIDGE_BAND.1 && k * band < max {
        breaks.push(k * band);
        k += 1.0;
    }
    breaks.extend(MACH_BREAKS);
    grid(max, step, &breaks)
}

/// A uniform grid from 0 up to the maximum with the branch points inserted, ascending and without duplicates.
#[cfg(test)]
pub fn grid(max: f64, step: f64, breaks: &[f64]) -> Vec<f64> {
    let n = libm::ceil(max / step) as usize;
    let inside: Vec<f64> = breaks
        .iter()
        .copied()
        .filter(|b| *b > 0.0 && *b < max)
        .collect();
    // A uniform node a rounding away from a branch point gives way to the branch point itself.
    let mut nodes: Vec<f64> = (0..=n)
        .map(|i| (i as f64 * step).min(max))
        .filter(|x| inside.iter().all(|b| (x - b).abs() >= step * 1e-6))
        .collect();
    nodes.extend(inside);
    nodes.sort_by(f64::total_cmp);
    nodes.dedup_by(|a, b| (*a - *b).abs() < step * 1e-6);
    nodes
}

/// Direct evaluation at one Mach number and angle (rad): what a table node holds.
pub fn direct(model: &Model, mach: f64, aoa: f64, noses: &mut [Option<NoseTable>]) -> TableRow {
    let mut c: Conditions = model.conditions();
    c.set_mach(mach);
    c.set_aoa(aoa);
    let f = rocket_forces_at(model, &c);
    let off = rocket_drag(model, &c, noses);
    c.thrusting = true;
    let on = rocket_drag(model, &c, noses);
    TableRow {
        cp: f.cp,
        cna: f.cna,
        cn: f.cn,
        cd_off: off.total,
        cd_on: on.total,
    }
}

/// A tabulated design: nodes in Mach and angle (rad), rows Mach-major.
pub struct AeroTable {
    pub machs: Vec<f64>,
    pub aoas: Vec<f64>,
    pub rows: Vec<TableRow>,
}

impl AeroTable {
    pub fn build(model: &Model, machs: Vec<f64>, aoas: Vec<f64>) -> Self {
        let mut noses: Vec<Option<NoseTable>> = (0..model.bodies.len()).map(|_| None).collect();
        let mut rows = Vec::with_capacity(machs.len() * aoas.len());
        for &mach in &machs {
            for &aoa in &aoas {
                rows.push(direct(model, mach, aoa, &mut noses));
            }
        }
        Self { machs, aoas, rows }
    }

    /// The cell holding x and the fraction across it; clamped to the end nodes.
    fn locate(nodes: &[f64], x: f64) -> (usize, f64) {
        if nodes.len() < 2 || x <= nodes[0] {
            return (0, 0.0);
        }
        let last = nodes.len() - 1;
        if x >= nodes[last] {
            return (last - 1, 1.0);
        }
        let i = nodes.partition_point(|n| *n <= x) - 1;
        (i, (x - nodes[i]) / (nodes[i + 1] - nodes[i]))
    }

    /// Bilinear interpolation at a Mach number and angle (rad), clamped to the table's range.
    pub fn lookup(&self, mach: f64, aoa: f64) -> TableRow {
        let (i, s) = Self::locate(&self.machs, mach);
        let (j, t) = Self::locate(&self.aoas, aoa);
        let n = self.aoas.len();
        let at = |a: usize, b: usize| {
            let a = a.min(self.machs.len() - 1);
            let b = b.min(n - 1);
            self.rows[a * n + b]
        };
        let (r00, r01, r10, r11) = (at(i, j), at(i, j + 1), at(i + 1, j), at(i + 1, j + 1));
        let mix = |f: fn(&TableRow) -> f64| {
            let lo = f(&r00) + t * (f(&r01) - f(&r00));
            let hi = f(&r10) + t * (f(&r11) - f(&r10));
            lo + s * (hi - lo)
        };
        TableRow {
            cp: mix(|r| r.cp),
            cna: mix(|r| r.cna),
            cn: mix(|r| r.cn),
            cd_off: mix(|r| r.cd_off),
            cd_on: mix(|r| r.cd_on),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::aero::fin;
    use crate::aero::models::ModelSet;
    use crate::layout::{
        AeroInstance, AeroPart, BodyAero, FinAero, KIND_BODY, KIND_FIN, ModelHeader, NOSE_OTHER,
        SHAPE_OGIVE,
    };
    use core::f64::consts::PI;

    /// An ogive nose on a tube with three trapezoid fins: every Mach branch and the angle branches are crossed.
    fn rocket() -> Model {
        let r = 0.025;
        let nose = BodyAero {
            nose_shape: NOSE_OTHER,
            shape: SHAPE_OGIVE,
            cna: 2.0 * PI * r * r,
            cp: 0.07,
            planform_area: 0.0025,
            planform_center: 0.09,
            length: 0.15,
            aft_radius: r,
            fineness: 3.0,
            shape_parameter: 1.0,
            frontal_area: PI * r * r,
            wet_area: 0.013,
            disk_area: f64::NAN,
            ..BodyAero::default()
        };
        let tube = BodyAero {
            is_tube: 1,
            planform_area: 0.025,
            planform_center: 0.25,
            length: 0.5,
            fore_radius: r,
            aft_radius: r,
            fineness: f64::INFINITY,
            wet_area: 0.078,
            disk_area: f64::NAN,
            base_area: PI * r * r,
            terminal: 1,
            nozzle_area: 1e-4,
            ..BodyAero::default()
        };
        let fin = FinAero {
            interference_fin_count: 3,
            fin_area: 0.0012,
            span: 0.03,
            mac_span: 0.014,
            mac_lead: 0.009,
            mac_length: 0.041,
            cos_gamma: 0.83,
            cos_gamma_lead: 0.8,
            aspect_ratio: 1.5,
            body_radius: r,
            afterbody_factor: 1.0,
            root_trail: 0.05,
            thickness: 0.003,
            roll_sum: 1e-5,
            ..FinAero::default()
        };
        let part = |kind, index, count| AeroPart {
            kind,
            index,
            active_instances: count,
            instance_count: count,
            roughness: 60e-6,
            ..AeroPart::default()
        };
        let inst = |component, kind, index, tx, roll| AeroInstance {
            component,
            kind,
            index,
            rotation_xx: 1.0,
            translate_x: tx,
            x_rotation: roll,
            ..AeroInstance::default()
        };
        let mut instances = vec![
            inst(0, KIND_BODY, 0, 0.0, 0.0),
            inst(1, KIND_BODY, 1, 0.15, 0.0),
        ];
        for k in 0..3 {
            instances.push(inst(2, KIND_FIN, 0, 0.6, 2.0 * PI * k as f64 / 3.0));
        }
        Model {
            header: ModelHeader {
                reference_length: 2.0 * r,
                reference_area: PI * r * r,
                length_aerodynamic: 0.65,
                body_friction_correction: 1.0 + 1.0 / (2.0 * (0.65 / (2.0 * r))),
                ..ModelHeader::default()
            },
            models: ModelSet::default(),
            model_ids: vec![],
            parts: vec![
                part(KIND_BODY, 0, 1),
                part(KIND_BODY, 1, 1),
                part(KIND_FIN, 0, 3),
            ],
            instances,
            bodies: vec![nose, tube],
            fins: vec![fin],
            tube_fins: vec![],
            lugs: vec![],
            buttons: vec![],
            pool: vec![0.04; fin::DIVISIONS],
            roughness_limits: vec![],
            end: 0,
            body_reference: None,
        }
        .with_roughness_limits()
    }

    #[test]
    fn a_grid_keeps_every_branch_point_once() {
        let g = grid(3.0, 0.01, &MACH_BREAKS);
        assert!(g.windows(2).all(|w| w[0] < w[1]));
        for b in MACH_BREAKS {
            assert!(g.iter().any(|n| (n - b).abs() < 1e-12), "{b}");
        }
        assert_eq!(g[0], 0.0);
        assert_eq!(*g.last().unwrap(), 3.0);
    }

    #[test]
    fn the_table_is_exact_at_its_nodes_and_within_its_bound_between_them() {
        let model = rocket();
        let deg = PI / 180.0;
        let aoa_breaks: Vec<f64> = AOA_BREAKS_DEG.iter().map(|d| d * deg).collect();
        let table = AeroTable::build(
            &model,
            mach_grid(3.0, 0.01),
            grid(30.0 * deg, 0.25 * deg, &aoa_breaks),
        );
        let mut noses = vec![None, None];
        let node = direct(&model, table.machs[57], table.aoas[13], &mut noses);
        assert_eq!(table.lookup(table.machs[57], table.aoas[13]), node);

        let scale =
            |f: fn(&TableRow) -> f64| table.rows.iter().map(|r| f(r).abs()).fold(0.0, f64::max);
        type Field = (&'static str, fn(&TableRow) -> f64, f64);
        let fields: [Field; 5] = [
            ("cp", |r| r.cp, FORCE_BOUND),
            ("cna", |r| r.cna, FORCE_BOUND),
            ("cn", |r| r.cn, FORCE_BOUND),
            ("cd_off", |r| r.cd_off, DRAG_BOUND),
            ("cd_on", |r| r.cd_on, DRAG_BOUND),
        ];
        let mut worst = [0.0f64; 5];
        let mut at = [(0.0f64, 0.0f64); 5];
        // Cell centers, and a deterministic spread of points inside cells.
        let mut state: u64 = 0x2545_f491_4f6c_dd1d;
        let mut next = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state >> 11) as f64 / (1u64 << 53) as f64
        };
        for _ in 0..4000 {
            let mach = 0.02 + next() * 2.96;
            let aoa = next() * 29.0 * deg;
            let got = table.lookup(mach, aoa);
            let want = direct(&model, mach, aoa, &mut noses);
            for (k, (_, f, _)) in fields.iter().enumerate() {
                let rel = (f(&got) - f(&want)).abs() / scale(*f);
                if rel > worst[k] {
                    worst[k] = rel;
                    at[k] = (mach, aoa / deg);
                }
            }
        }
        for (k, (name, _, bound)) in fields.iter().enumerate() {
            assert!(
                worst[k] <= *bound,
                "{name}: {:e} over the bound at Mach {} and {} degrees",
                worst[k],
                at[k].0,
                at[k].1
            );
        }
    }

    #[test]
    fn lookups_outside_the_grid_take_the_edge() {
        let model = rocket();
        let table = AeroTable::build(&model, grid(1.0, 0.5, &[]), grid(0.1, 0.05, &[]));
        assert_eq!(table.lookup(5.0, 1.0), table.rows[table.rows.len() - 1]);
        assert_eq!(table.lookup(-1.0, -1.0), table.rows[0]);
    }
}
