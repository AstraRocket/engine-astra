//! MassCalculator (masscalc/MassCalculator.java, MassCalculation.java, RigidBody.java, CMAnalysisEntry.java): the
//! launch, structure and component-analysis calculations. Each part's CG is carried through its parents' full
//! transformations (translations and rolls), each part's inertia is a RigidBody about its own CG, and the totals are
//! rebased to the overall CG at the end, in OpenRocket's order.
use super::math::{Coord, EPSILON, Transformation, java_string_hash, pow2, sub};
use super::tree::{Cfg, Id, SELECTED, Tree};
use std::collections::HashMap;

/// MassCalculator.MIN_MASS: below this, the running CG is replaced rather than averaged.
const MIN_MASS: f64 = EPSILON;

/// Motor.PSEUDO_TIME_LAUNCH.
const PSEUDO_TIME_LAUNCH: f64 = 0.0;

/// masscalc/RigidBody: a mass at its CG with inertias about that CG.
#[derive(Clone, Copy, Debug)]
pub struct RigidBody {
    pub cm: Coord,
    pub ixx: f64,
    pub iyy: f64,
    pub izz: f64,
}

impl RigidBody {
    pub fn new(cm: Coord, ixx: f64, iyy: f64, izz: f64) -> RigidBody {
        // OpenRocket throws here; no part's geometry can reach it.
        assert!(
            !(0.0 > ixx || 0.0 > iyy || 0.0 > izz),
            "  attempted to initialize an InertiaMatrix with a negative inertia value."
        );
        RigidBody { cm, ixx, iyy, izz }
    }

    fn scale_mass(&self, factor: f64) -> RigidBody {
        RigidBody::new(
            self.cm.set_weight(self.cm.w * factor),
            self.ixx * factor,
            self.iyy * factor,
            self.izz * factor,
        )
    }

    /// RigidBody.rebase: the parallel axis theorem to a new reference point.
    fn rebase(&self, new_location: Coord) -> RigidBody {
        let delta = sub(&self.cm, &new_location).set_weight(0.0);
        let x2 = pow2(delta.x);
        let y2 = pow2(delta.y);
        let z2 = pow2(delta.z);
        let new_ixx = self.ixx + self.cm.w * (y2 + z2);
        let new_iyy = self.iyy + self.cm.w * (x2 + z2);
        let new_izz = self.izz + self.cm.w * (x2 + y2);
        RigidBody::new(new_location, new_ixx, new_iyy, new_izz)
    }
}

/// CMAnalysisEntry.
struct AnalysisEntry {
    name: String,
    source: Option<Id>,
    each_mass: f64,
    total_cm: Coord,
}

impl AnalysisEntry {
    fn new(name: String, source: Option<Id>) -> AnalysisEntry {
        AnalysisEntry {
            name,
            source,
            each_mass: f64::NAN,
            total_cm: Coord::NAN,
        }
    }

    fn update_each_mass(&mut self, new_mass: f64) {
        if self.each_mass.is_nan() {
            self.each_mass = new_mass;
        }
    }

    fn update_average_cm(&mut self, new_cm: Coord) {
        self.total_cm = if self.total_cm.is_nan() {
            new_cm
        } else {
            self.total_cm.average(Some(&new_cm))
        };
    }

    fn update_assembly_mass(&mut self, aggregate_cm: Coord, instance_count: usize) {
        self.update_average_cm(aggregate_cm);
        self.each_mass = self.total_cm.w / instance_count as f64;
    }
}

#[derive(Default)]
struct Analysis {
    parts: HashMap<Id, AnalysisEntry>,
    /// Keyed like OpenRocket's map, by the designation's String.hashCode, so equal hashes share a row.
    motors: Vec<(i32, AnalysisEntry)>,
}

/// MassCalculation.Type: which parts of the rocket a calculation weighs.
#[derive(Clone, Copy)]
struct CalcType {
    structure: bool,
    motors: bool,
}

const LAUNCH: CalcType = CalcType {
    structure: true,
    motors: true,
};
const STRUCTURE: CalcType = CalcType {
    structure: true,
    motors: false,
};

/// What every calculation in one run shares: the tree, the kind, the analysis and the configuration weighed.
struct Run<'a> {
    t: &'a mut Tree,
    ty: CalcType,
    analysis: Option<Analysis>,
    cfg: Cfg,
}

impl Run<'_> {
    fn active(&mut self, c: Id) -> bool {
        self.t.is_component_active(self.cfg, c)
    }
}

/// MassCalculation: a running center of mass and its bodies, for one subtree under one parent transformation.
struct Calc {
    cm: Coord,
    bodies: Vec<RigidBody>,
    root: Id,
    transform: Transformation,
}

impl Calc {
    fn new(root: Id, transform: Transformation) -> Calc {
        Calc {
            cm: Coord::ZERO,
            bodies: Vec::new(),
            root,
            transform,
        }
    }

    fn add_mass(&mut self, point_mass: Coord) {
        if MIN_MASS > self.cm.w {
            self.cm = point_mass;
        } else {
            self.cm = self.cm.average(Some(&point_mass));
        }
    }

    fn merge(&mut self, other: Calc) {
        self.add_mass(other.cm);
        self.bodies.extend(other.bodies);
    }

    /// calculateAssembly: the structure, then the motors, each in a calculation of its own.
    fn calculate_assembly(mut self, run: &mut Run) -> Calc {
        if run.ty.structure {
            let s = Calc::new(self.root, self.transform).calculate_structure(run);
            self.merge(s);
        }
        if run.ty.motors {
            let m = Calc::new(self.root, self.transform).calculate_motors(run);
            self.merge(m);
        }
        self
    }

    fn calculate_structure(mut self, run: &mut Run) -> Calc {
        let component = self.root;
        let parent_transform = self.transform;
        let instance_count = run.t.instance_count(component);
        let all_instance_offsets = run.t.instance_locations(component);
        let all_instance_angles = run.t.instance_angles(component);
        if run.analysis.is_some() && run.active(component) {
            let name = run.t.nodes[component].b.name.clone();
            let parts = &mut run.analysis.as_mut().expect("an analysis").parts;
            parts
                .entry(component)
                .or_insert_with(|| AnalysisEntry::new(name, Some(component)));
        }
        let mut children = Calc::new(component, parent_transform);
        let kids = run.t.nodes[component].children.clone();
        for i in 0..instance_count {
            let offset_transform = Transformation::translation(all_instance_offsets[i]);
            let angle_transform = Transformation::rotate_x(all_instance_angles[i]);
            let current_transform = parent_transform
                .apply_transformation(&offset_transform)
                .apply_transformation(&angle_transform);
            for &child in &kids {
                let c = Calc::new(child, current_transform).calculate_structure(run);
                children.merge(c);
            }
        }
        if run.active(component) {
            let t = &mut *run.t;
            let position = t.get_position(component);
            let mut comp_cm =
                parent_transform.transform(&t.get_component_cg(component).add(&position));
            let comp_zero = parent_transform.transform(&position);
            let component_geometric_mass = comp_cm.w;
            let mut inertia_mass = component_geometric_mass;
            if t.nodes[component].b.mass_overridden {
                if !t.is_massive(component) {
                    comp_cm = children.cm;
                }
                comp_cm = comp_cm.set_weight(t.get_override_mass(component));
                if t.nodes[component].b.override_subcomponents_mass {
                    // The override covers the subtree: its mass distribution is kept, rescaled to the overridden total.
                    let geometric_mass = component_geometric_mass + children.cm.w;
                    let scale = if geometric_mass > MIN_MASS {
                        t.get_override_mass(component) / geometric_mass
                    } else {
                        0.0
                    };
                    children.bodies = children
                        .bodies
                        .iter()
                        .map(|b| b.scale_mass(scale))
                        .collect();
                    children.cm = children.cm.set_weight(0.0);
                    inertia_mass = component_geometric_mass * scale;
                } else {
                    inertia_mass = t.get_override_mass(component);
                }
            }
            if t.nodes[component].b.cg_overridden {
                comp_cm = comp_cm.set_x(comp_zero.x + t.nodes[component].b.override_cgx);
                if t.nodes[component].b.override_subcomponents_cg {
                    children.cm = children.cm.set_x(comp_cm.x);
                }
            }
            self.add_mass(comp_cm);
            let assembly = t.is_assembly(component);
            if let Some(analysis) = run.analysis.as_mut()
                && !assembly
            {
                let entry = analysis.parts.get_mut(&component).expect("mass row");
                entry.update_each_mass(comp_cm.w);
                entry.update_average_cm(comp_cm);
            }
            let t = &mut *run.t;
            let comp_ix = t.rot_unit_inertia(component) * inertia_mass;
            let comp_it = t.long_unit_inertia(component) * inertia_mass;
            self.bodies.push(RigidBody::new(
                comp_cm.set_weight(inertia_mass),
                comp_ix,
                comp_it,
                comp_it,
            ));
        }
        self.merge(children);
        if run.analysis.is_some() && run.active(component) && run.t.is_assembly(component) {
            let n = run.t.instance_count(component);
            let cm = self.cm;
            let parts = &mut run.analysis.as_mut().expect("an analysis").parts;
            parts
                .get_mut(&component)
                .expect("mass row")
                .update_assembly_mass(cm, n);
        }
        self
    }

    /// calculateMotors with no simulation state: every active motor, at launch, once per copy of its mount's parent.
    fn calculate_motors(mut self, run: &mut Run) -> Calc {
        let instances = run.t.get_active_instances(run.cfg);
        for mount in active_motor_mounts(run.t, run.cfg) {
            let Some((_, contexts)) = instances.iter().find(|(c, _)| *c == mount) else {
                continue;
            };
            for context in contexts {
                if context.instance_number != 0 {
                    continue;
                }
                let mut motor = Calc::new(mount, context.parent_transform);
                motor.calculate_mount_data(run, mount);
                let cm = motor.cm;
                self.merge(motor);
                update_assembly_motor_mass(run, mount, cm);
            }
        }
        self
    }

    /// calculateMountData, with the engine's PATCH(offaxis-roll-inertia): every copy of the mount adds its distance
    /// from the parent's axis to the roll inertia, summed as y*y + z*z.
    fn calculate_mount_data(&mut self, run: &mut Run, mount: Id) {
        if !run.active(mount) {
            return;
        }
        let t = &mut *run.t;
        let Some(motor) = t.motor_config(mount).and_then(|c| c.motor.clone()) else {
            return;
        };
        let mount_x_position = t.nodes[mount].b.position_x;
        let instance_count = t.instance_count(mount);
        // MotorConfiguration.getX: the motor's front, from the mount's front.
        let motor_x_position = t.get_length(mount) - motor.length + t.motor_overhang(mount);
        let offsets = t.instance_offsets(mount);
        let each_mass = motor.total_mass(PSEUDO_TIME_LAUNCH);
        let each_cmx = motor.cm_x(PSEUDO_TIME_LAUNCH);
        let cluster_local_cm = Coord::new(
            mount_x_position + motor_x_position + each_cmx,
            0.0,
            0.0,
            each_mass * instance_count as f64,
        );
        // MotorConfiguration's unit inertias: a filled cylinder of the motor's size.
        let unit_rotational = pow2(motor.diameter / 2.0) / 2.0;
        let unit_longitudinal = (3.0 * pow2(motor.diameter / 2.0) + pow2(motor.length)) / 12.0;
        let cluster_base_ir = unit_rotational * instance_count as f64 * each_mass;
        let cluster_it = unit_longitudinal * instance_count as f64 * each_mass;
        let mut cluster_ir = cluster_base_ir;
        for coord in &offsets {
            cluster_ir += each_mass * (coord.y * coord.y + coord.z * coord.z);
        }
        let cluster_cm = self.transform.transform(&cluster_local_cm);
        self.add_mass(cluster_cm);
        if let Some(analysis) = run.analysis.as_mut() {
            let key = java_string_hash(&motor.designation);
            let at = match analysis.motors.iter().position(|(k, _)| *k == key) {
                Some(i) => i,
                None => {
                    analysis
                        .motors
                        .push((key, AnalysisEntry::new(motor.designation.clone(), None)));
                    analysis.motors.len() - 1
                }
            };
            let entry = &mut analysis.motors[at].1;
            entry.update_each_mass(each_mass);
            entry.update_average_cm(cluster_cm);
        }
        self.bodies.push(RigidBody::new(
            cluster_cm, cluster_ir, cluster_it, cluster_it,
        ));
    }

    /// calculateMomentOfInertia: every body rebased to the overall CG, summed.
    fn calculate_moment_of_inertia(&self) -> RigidBody {
        let mut ir = 0.0;
        let mut it = 0.0;
        for each_local in &self.bodies {
            let each_global = each_local.rebase(self.cm);
            ir += each_global.ixx;
            it += each_global.iyy;
        }
        RigidBody::new(self.cm, ir, it, it)
    }
}

/// Each active assembly above the mount carries the motor's mass in its own row.
fn update_assembly_motor_mass(run: &mut Run, mount: Id, motor_cm: Coord) {
    if run.analysis.is_none() || motor_cm.w <= MIN_MASS {
        return;
    }
    let mut component = run.t.parent(mount);
    while let Some(c) = component {
        if run.t.is_assembly(c) && run.active(c) {
            let n = run.t.instance_count(c);
            if let Some(entry) = run
                .analysis
                .as_mut()
                .expect("an analysis")
                .parts
                .get_mut(&c)
            {
                entry.update_assembly_mass(motor_cm, n);
            }
        }
        component = run.t.parent(c);
    }
}

/// FlightConfiguration.updateMotors: mounts in getActiveComponents order (breadth first per active stage) that
/// carry a motor; a motor makes its tube a mount even when the tree did not say so.
pub fn active_motor_mounts(t: &mut Tree, cfg: Cfg) -> Vec<Id> {
    let mut out = Vec::new();
    for c in t.get_active_components(cfg) {
        if t.is_motor_mount_kind(c)
            && t.is_motor_mount(c)
            && t.motor_config(c).is_some_and(|m| m.motor.is_some())
        {
            out.push(c);
        }
    }
    out.retain(|&m| t.is_component_active(cfg, m));
    out
}

fn calculate(t: &mut Tree, ty: CalcType, cfg: Cfg) -> RigidBody {
    let rocket = t.rocket;
    let mut run = Run {
        t,
        ty,
        analysis: None,
        cfg,
    };
    Calc::new(rocket, Transformation::IDENTITY)
        .calculate_assembly(&mut run)
        .calculate_moment_of_inertia()
}

/// MassCalculator.calculateLaunch: structure and motors at launch, with inertia, in the given configuration.
pub fn calculate_launch(t: &mut Tree, cfg: Cfg) -> RigidBody {
    calculate(t, LAUNCH, cfg)
}

/// MassCalculator.calculateStructure: the structure alone, with inertia, in the given configuration.
pub fn calculate_structure(t: &mut Tree, cfg: Cfg) -> RigidBody {
    calculate(t, STRUCTURE, cfg)
}

pub struct MassRow {
    pub component: Option<Id>,
    pub name: String,
    pub each_mass: f64,
    pub mass: f64,
    pub cg: f64,
}

fn finite_or_0(v: f64) -> f64 {
    if v.is_finite() { v } else { 0.0 }
}

fn row(e: &AnalysisEntry) -> MassRow {
    let cm = e.total_cm;
    MassRow {
        component: e.source,
        name: e.name.clone(),
        each_mass: finite_or_0(e.each_mass),
        mass: if cm.is_nan() { 0.0 } else { finite_or_0(cm.w) },
        cg: if cm.is_nan() { 0.0 } else { finite_or_0(cm.x) },
    }
}

/// getCMAnalysis, then OpenRocketEngine.getComponentMassesImpl's ordering: tree order (the rocket first, its row the
/// whole configuration with motors), then one row per motor designation sorted by name. NaN and infinity read 0.
pub fn component_mass_rows(t: &mut Tree) -> Vec<MassRow> {
    let rocket = t.rocket;
    let mut run = Run {
        t,
        ty: LAUNCH,
        analysis: Some(Analysis::default()),
        cfg: SELECTED,
    };
    let top = Calc::new(rocket, Transformation::IDENTITY).calculate_assembly(&mut run);
    let mut analysis = run.analysis.take().expect("an analysis");
    let mut totals = AnalysisEntry::new(t.nodes[rocket].b.name.clone(), Some(rocket));
    totals.total_cm = top.cm;
    totals.each_mass = top.cm.w;
    analysis.parts.insert(rocket, totals);

    let mut out = Vec::new();
    for c in t.iterate(rocket, true) {
        if let Some(e) = analysis.parts.get(&c) {
            out.push(row(e));
        }
    }
    // JavaScript's string order: by UTF-16 code unit.
    let mut motors: Vec<&AnalysisEntry> = analysis.motors.iter().map(|(_, e)| e).collect();
    motors.sort_by(|a, b| a.name.encode_utf16().cmp(b.name.encode_utf16()));
    for e in motors {
        out.push(row(e));
    }
    out
}
