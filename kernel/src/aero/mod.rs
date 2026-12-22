//! The aerodynamic terms, one module per OpenRocket calculator, and the whole-rocket sums over a compiled model.
//!
//! | here                              | OpenRocket                                                      |
//! | --------------------------------- | --------------------------------------------------------------- |
//! | `conditions::Conditions`          | aerodynamics/FlightConditions (setters, beta, velocity)         |
//! | `atmosphere`                      | models/atmosphere/AtmosphericConditions, ExtendedISAModel       |
//! | `fin::fin_cna1`                   | barrowman/FinSetCalc.calculateFinCNa1                           |
//! | `fin::fin_forces`                 | barrowman/FinSetCalc.calculateNonaxialForces                    |
//! | `fin::{friction,pressure,base}_cd` | barrowman/FinSetCalc drag                                      |
//! | `naca1307`                        | barrowman/NACA1307FinBodyInterference                           |
//! | `cp_pos::cp_pos`                  | FinSetCalc / TubeFinSetCalc.calculateCPPos                      |
//! | `damping`                         | BarrowmanStabilityCalculator.calculateDampingMoments            |
//! | `body::body_cp`                   | barrowman/SymmetricComponentCalc.calculateNonaxialForces        |
//! | `body_drag`                       | barrowman/SymmetricComponentCalc drag and nose tables           |
//! | `tube_fin`                        | barrowman/TubeFinSetCalc, TubeCalc, LaunchLugCalc, RailButtonCalc |
//! | `drag`                            | BarrowmanDragCalculator, RASAeroDragCalculator Mach terms       |
//! | `interp`                          | util/LinearInterpolator, util/PolyInterpolator                  |
//! | `rocket_forces`                   | BarrowmanStabilityCalculator.calculateNonAxialForces            |
//! | `rocket_drag`                     | BarrowmanDragCalculator.calculateDrag                           |
//! | `drag::axial_cd`                  | BarrowmanDragCalculator.calculateAxialCD                        |
//! | `lookup`                          | lookup/MachAoALookup, the LookupTable calculators' tables       |
//! | `sweep`                           | the aero sweep and getWorstCP                                   |
// `!(a > b)` is kept where OpenRocket writes it: it is also true for NaN, which the Java relies on.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod atmosphere;
pub mod body;
pub mod body_drag;
pub mod conditions;
pub mod cp_pos;
pub mod damping;
pub mod drag;
pub mod fin;
pub mod interp;
pub mod lookup;
pub mod math;
pub mod models;
pub mod naca1307;
pub mod rasaero;
pub mod sweep;
pub mod table;
pub mod tube_fin;

use crate::bytes::read_table;
use crate::layout::{
    AeroInstance, AeroPart, AeroResult, BodyAero, ButtonAero, CD_BODY_NONE, CD_BODY_RATIO,
    CD_BODY_SCALED, FinAero, KIND_ASSEMBLY, KIND_BODY, KIND_BUTTON, KIND_FIN, KIND_LUG,
    KIND_TUBE_FIN, LugAero, ModelHeader, NOSE_NONE, SHAPE_NONE, STATUS_BAD_INDEX, STATUS_OK,
    TubeFinAero,
};
use body_drag::NoseTable;
use conditions::Conditions;
use math::{equals, jmax, jmin};
use models::{ModelSet, Term};

/// One calculation's non-axial results: the CP it sets (x in the part's frame, weight CNa), CN and roll.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Forces {
    pub cp_x: f64,
    pub cp_w: f64,
    pub cn: f64,
    pub roll_force: f64,
    pub roll_damp: f64,
}

/// A compiled model's tables, read out of its buffer.
pub struct Model {
    pub header: ModelHeader,
    /// The alternative models selected, as the terms they replace.
    pub models: ModelSet,
    pub model_ids: Vec<u32>,
    pub parts: Vec<AeroPart>,
    pub instances: Vec<AeroInstance>,
    pub bodies: Vec<BodyAero>,
    pub fins: Vec<FinAero>,
    pub tube_fins: Vec<TubeFinAero>,
    pub lugs: Vec<LugAero>,
    pub buttons: Vec<ButtonAero>,
    pub pool: Vec<f64>,
    /// Each part's roughness-limited skin friction coefficient before its Mach correction, `0.032 (roughness /
    /// length)^0.2` (calculateFrictionCD): fixed for the model, so worked out once (with_roughness_limits) rather than
    /// at every drag evaluation.
    pub roughness_limits: Vec<f64>,
    /// The byte offset where the aero tables and the pool end in the model buffer, where its motor tables
    /// (`MotorModel::read`) begin.
    pub end: usize,
    /// The body's drag shares at the model's reference conditions (Mach 0.3, sea level, no angle of attack), which a
    /// CD_BODY_SCALED override divides by; worked out once (`with_body_reference`) when a part needs it.
    pub body_reference: Option<BodyDrag>,
}

/// The airframe's own drag, its nose cones, body tubes and transitions' (SymmetricComponent) shares: friction with its
/// fineness correction, pressure with any plain override on them, and base.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BodyDrag {
    pub friction: f64,
    pub pressure: f64,
    pub base: f64,
}

impl BodyDrag {
    fn total(&self, with_base: bool) -> f64 {
        self.friction + self.pressure + if with_base { self.base } else { 0.0 }
    }
}

impl Model {
    /// The model with `roughness_limits` worked out from its header and parts; again after changing either.
    pub fn with_roughness_limits(mut self) -> Self {
        let length = self.header.length_aerodynamic;
        self.roughness_limits = self
            .parts
            .iter()
            .map(|p| 0.032 * libm::pow(p.roughness / length, 0.2))
            .collect();
        self
    }

    /// The tables after a header `check_model` accepted; None when the buffer is too short for the counts.
    pub fn read(header: ModelHeader, bytes: &[u8]) -> Option<Self> {
        let mut at = core::mem::size_of::<ModelHeader>();
        let entries: Vec<crate::layout::ModelEntry> =
            read_table(bytes, &mut at, header.model_count)?;
        let model_ids: Vec<u32> = entries.iter().map(|e| e.id).collect();
        let parts = read_table(bytes, &mut at, header.part_count)?;
        let instances = read_table(bytes, &mut at, header.instance_count)?;
        let bodies = read_table(bytes, &mut at, header.body_count)?;
        let fins = read_table(bytes, &mut at, header.fin_count)?;
        let tube_fins = read_table(bytes, &mut at, header.tube_fin_count)?;
        let lugs = read_table(bytes, &mut at, header.lug_count)?;
        let buttons = read_table(bytes, &mut at, header.button_count)?;
        let pool = read_table(bytes, &mut at, header.pool_count)?;
        Some(
            Self {
                header,
                models: ModelSet::from_ids(&model_ids).unwrap_or_default(),
                model_ids,
                parts,
                instances,
                bodies,
                fins,
                tube_fins,
                lugs,
                buttons,
                pool,
                roughness_limits: Vec::new(),
                end: at,
                body_reference: None,
            }
            .with_roughness_limits(),
        )
    }

    /// The model with `body_reference` worked out, when a part's override follows the body's drag; read only once
    /// the model is valid.
    pub fn with_body_reference(mut self) -> Self {
        if self.parts.iter().any(|p| p.cd_body_mode == CD_BODY_SCALED) {
            let mut noses = vec![None; self.bodies.len()];
            let mut parts = vec![PartDrag::default(); self.parts.len()];
            let t = rocket_drag_into(&self, &self.conditions(), &mut noses, &mut parts, None);
            self.body_reference = Some(t.body);
        }
        self
    }

    /// Every index a calculation follows exists.
    pub fn valid(&self) -> bool {
        let pool = self.pool.len();
        let rows = |kind: u32| match kind {
            KIND_BODY => Some(self.bodies.len()),
            KIND_FIN => Some(self.fins.len()),
            KIND_TUBE_FIN => Some(self.tube_fins.len()),
            KIND_LUG => Some(self.lugs.len()),
            KIND_BUTTON => Some(self.buttons.len()),
            KIND_ASSEMBLY => Some(self.parts.len() + 1),
            _ => None,
        };
        let parts_ok = self
            .parts
            .iter()
            .all(|p| rows(p.kind).is_some_and(|n| (p.index as usize) < n));
        let instances_ok = self.instances.iter().all(|i| {
            (i.component as usize) < self.parts.len()
                && matches!(i.kind, KIND_BODY | KIND_FIN | KIND_TUBE_FIN)
                && rows(i.kind).is_some_and(|n| (i.index as usize) < n)
        });
        let fins_ok = self
            .fins
            .iter()
            .all(|f| (f.chord_offset as usize).saturating_add(fin::DIVISIONS) <= pool);
        let buttons_ok = self.buttons.iter().all(|b| {
            (b.position_offset as usize).saturating_add(b.instance_count as usize) <= pool
        });
        // A body tube (SHAPE_NONE) has equal radii; any other body has a transition shape, whose nose table the
        // pressure drag reads.
        let bodies_ok = self.bodies.iter().all(|b| {
            b.shape < SHAPE_NONE || (b.shape == SHAPE_NONE && equals(b.fore_radius, b.aft_radius))
        });
        let models_ok = ModelSet::from_ids(&self.model_ids).is_some();
        parts_ok && instances_ok && fins_ok && buttons_ok && bodies_ok && models_ok
    }

    pub fn chords(&self, f: &FinAero) -> &[f64] {
        &self.pool[f.chord_offset as usize..f.chord_offset as usize + fin::DIVISIONS]
    }

    pub fn conditions(&self) -> Conditions {
        Conditions::new(self.header.reference_length, self.header.reference_area)
    }
}

/// AerodynamicForces.setCP: stored as the CNa-weighted moment, or zero when the weight is.
fn set_cp(x: f64, w: f64) -> (f64, f64) {
    if equals(0.0, w) {
        (0.0, 0.0)
    } else {
        (x * w, w)
    }
}

/// AerodynamicForces.setCP over a stored CP: a new one within Coordinate.equals of what is stored (MathUtil.equals
/// on the moment and on the weight, which also holds when both moments are below MathUtil.EPSILON / 2) leaves the
/// stored one in place.
fn set_cp_over(stored: (f64, f64), x: f64, w: f64) -> (f64, f64) {
    let new = set_cp(x, w);
    if equals(stored.0, new.0) && equals(stored.1, new.1) {
        stored
    } else {
        new
    }
}

/// AerodynamicForces.getCP: the moment back over the weight, or zero.
fn get_cp(moment: f64, w: f64) -> (f64, f64) {
    if equals(0.0, w) {
        (0.0, 0.0)
    } else {
        (moment / w, w)
    }
}

/// One part's summed non-axial forces (calculateComponentNonAxialForces): its CNa-weighted moment about the nose
/// tip, CNa, CN, pitch moment and roll.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PartForces {
    pub moment: f64,
    pub cna: f64,
    pub cn: f64,
    /// Cm about the nose tip: each copy's CN times its CP over the reference length.
    pub cm: f64,
    /// Croll: each copy's roll forcing less its roll damping.
    pub croll: f64,
    pub roll_force: f64,
    pub roll_damp: f64,
}

impl PartForces {
    /// getCP of the part, NaN replaced by zero as BarrowmanCalculator.getForceAnalysis does.
    pub fn cp(&self) -> (f64, f64) {
        let (x, w) = get_cp(self.moment, self.cna);
        if x.is_nan() || w.is_nan() {
            (0.0, 0.0)
        } else {
            (x, w)
        }
    }
}

/// The whole rocket's non-axial forces: the CP and CNa of the sum, CN, and each part's own.
pub struct RocketForces {
    pub cp: f64,
    pub cna: f64,
    pub cn: f64,
    pub parts: Vec<PartForces>,
}

/// RASAeroStabilityCalculator's sums over every copy of every part: CNa, CNa x and CNa x², x from the nose tip.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CnaMoments {
    pub s0: f64,
    pub s1: f64,
    pub s2: f64,
}

impl CnaMoments {
    /// addLinearDamping.
    fn add(&mut self, cna: f64, x: f64) {
        self.s0 += cna;
        self.s1 += cna * x;
        self.s2 += cna * x * x;
    }
}

/// The whole rocket's non-axial sums, merged part by part as AerodynamicForces.merge merges them.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct NonAxial {
    /// The CNa-weighted CP moment and its weight: the total's stored CP.
    pub moment: f64,
    pub cna: f64,
    pub cn: f64,
    pub cm: f64,
    pub croll: f64,
    pub roll_force: f64,
    pub roll_damp: f64,
    /// What the linear rotary damping reads.
    pub cna_moments: CnaMoments,
}

impl NonAxial {
    /// getCP: (x, CNa), zero when the weight is.
    pub fn cp(&self) -> (f64, f64) {
        get_cp(self.moment, self.cna)
    }
}

/// BarrowmanStabilityCalculator.calculateNonAxialForces at the conditions given.
pub fn rocket_forces_at(model: &Model, c: &Conditions) -> RocketForces {
    let mut parts = vec![PartForces::default(); model.parts.len()];
    let total = non_axial_into(model, c, &mut parts, None);
    let (cp, cna) = total.cp();
    RocketForces {
        cp,
        cna,
        cn: total.cn,
        parts,
    }
}

/// calculateNonAxialForces into a part table the caller keeps, so a flight's steps allocate nothing: each part's own
/// sums (calculateComponentNonAxialForces) and the rocket's. `cant`, when given, is a fin row and the cant it flies
/// in place of its own: desktop's RollControl turning its fin set (FinSet.setCantAngle) mid-flight.
pub fn non_axial_into(
    model: &Model,
    c: &Conditions,
    parts: &mut [PartForces],
    cant: Option<(u32, f64)>,
) -> NonAxial {
    let m = &model.models;
    parts.fill(PartForces::default());
    let lift_k = body::body_lift_k(
        c,
        m,
        model.header.length_aerodynamic,
        c.atmosphere.kinematic_viscosity(),
    );
    // RASAero II's boundary layer on a fin's root runs from the nose's end (aero_1.c_1029): its station and diameter.
    let nose_end = if m.replaces(Term::FinSupersonicLift) {
        model
            .instances
            .iter()
            .find(|inst| {
                inst.kind == KIND_BODY && model.bodies[inst.index as usize].nose_shape != NOSE_NONE
            })
            .map(|inst| {
                let b = &model.bodies[inst.index as usize];
                (inst.translate_x + b.length, 2.0 * b.aft_radius)
            })
    } else {
        None
    };
    let mut total = NonAxial::default();
    let mut i = 0;
    while i < model.instances.len() {
        let component = model.instances[i].component;
        let mut part = PartForces::default();
        // A fin set's terms that do not depend on the fin's roll angle, computed for its first fin and kept for the
        // rest: by fin row, which every instance of the part shares.
        let mut fin_set: Option<(u32, Option<fin::FinSetTerms>)> = None;
        while i < model.instances.len() && model.instances[i].component == component {
            let inst = &model.instances[i];
            let f = match inst.kind {
                KIND_FIN => {
                    let turned;
                    let fin = match cant {
                        Some((row, angle)) if row == inst.index => {
                            turned = FinAero {
                                cant_angle: angle,
                                ..model.fins[inst.index as usize]
                            };
                            &turned
                        }
                        _ => &model.fins[inst.index as usize],
                    };
                    let terms = match fin_set {
                        Some((index, terms)) if index == inst.index => terms,
                        _ => {
                            let delta = nose_end.map_or(0.0, |(end, d)| {
                                let run = inst.translate_x + fin.root_lead - end;
                                libm::tan(1f64.to_radians()) * jmin(jmax(run, 0.0), 10.0 * d)
                            });
                            let terms = fin::fin_set_terms(fin, model.chords(fin), c, m, delta);
                            fin_set = Some((inst.index, terms));
                            terms
                        }
                    };
                    match terms {
                        Some(t) => {
                            fin::fin_forces_from(fin, &t, c, inst.x_rotation, inst.translate_x, m)
                        }
                        None => Forces::default(),
                    }
                }
                KIND_TUBE_FIN => {
                    tube_fin::tube_fin_forces(&model.tube_fins[inst.index as usize], c)
                }
                _ => {
                    let (x, w) = body::body_cp(&model.bodies[inst.index as usize], c, m, lift_k);
                    let stored_w = set_cp(x, w).1;
                    Forces {
                        cp_x: x,
                        cp_w: w,
                        cn: get_cp(0.0, stored_w).1 * c.aoa,
                        ..Forces::default()
                    }
                }
            };
            // calculateComponentNonAxialForces: read the CP back, move it by the instance transformation, keep x.
            let (sx, sw) = set_cp(f.cp_x, f.cp_w);
            let (sy, sz) = (0.0 * f.cp_w, 0.0 * f.cp_w);
            let (gx, gw) = get_cp(sx, sw);
            let (gy, gz) = if equals(0.0, sw) {
                (0.0, 0.0)
            } else {
                (sy / sw, sz / sw)
            };
            let x_abs = inst.rotation_xx * gx
                + inst.rotation_xy * gy
                + inst.rotation_xz * gz
                + inst.translate_x;
            // The copy's CP moved into the rocket's frame; a tiny lift weight can leave the part's own CP stored.
            total.cna_moments.add(gw, x_abs);
            let (ax, aw) = set_cp_over((sx, sw), x_abs, gw);
            // setCm(CN * getCP().getX() / refLength), the CP read back from what was just stored.
            let cm = f.cn * get_cp(ax, aw).0 / c.ref_length;
            part.moment += ax;
            part.cna += aw;
            part.cn += f.cn;
            part.cm += cm;
            part.croll += f.roll_force - f.roll_damp;
            part.roll_force += f.roll_force;
            part.roll_damp += f.roll_damp;
            i += 1;
        }
        total.moment += part.moment;
        total.cna += part.cna;
        total.cn += part.cn;
        total.cm += part.cm;
        total.croll += part.croll;
        total.roll_force += part.roll_force;
        total.roll_damp += part.roll_damp;
        parts[component as usize] = part;
    }
    total
}

/// The whole rocket's CP, CNa and CN at a Mach number, angle of attack and roll angle, as a fresh FlightConditions
/// moved by its setters.
pub fn rocket_forces(model: &Model, mach: f64, aoa: f64, theta: f64) -> AeroResult {
    if !model.valid() {
        return AeroResult {
            status: STATUS_BAD_INDEX,
            ..AeroResult::default()
        };
    }
    let mut c = model.conditions();
    c.set_mach(mach);
    c.set_aoa(aoa);
    c.set_theta(theta);
    let f = rocket_forces_at(model, &c);
    AeroResult {
        status: STATUS_OK,
        instance_count: model.instances.len() as u32,
        cp: f.cp,
        cna: f.cna,
        cn: f.cn,
    }
}

/// One part's drag fields as calculateDrag leaves them in its AerodynamicForces; NaN where nothing was set.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PartDrag {
    pub friction: f64,
    pub pressure: f64,
    pub base: f64,
    pub override_cd: f64,
}

impl Default for PartDrag {
    fn default() -> Self {
        Self {
            friction: f64::NAN,
            pressure: f64::NAN,
            base: f64::NAN,
            override_cd: f64::NAN,
        }
    }
}

/// The whole rocket's drag (BarrowmanDragCalculator.calculateDrag) and each part's fields.
pub struct RocketDrag {
    pub friction: f64,
    pub pressure: f64,
    pub base: f64,
    /// Only the tests read it: no answer carries the overridden parts' share apart.
    #[cfg_attr(not(test), allow(dead_code))]
    pub override_cd: f64,
    pub total: f64,
    pub parts: Vec<PartDrag>,
}

fn aerodynamic(p: &AeroPart) -> bool {
    p.kind != KIND_ASSEMBLY
}

fn overridden(p: &AeroPart) -> bool {
    p.cd_overridden != 0 || p.cd_overridden_by_ancestor != 0
}

/// The whole rocket's drag coefficients, without the per-part table.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DragTotals {
    pub friction: f64,
    pub pressure: f64,
    pub base: f64,
    pub override_cd: f64,
    pub total: f64,
    /// The airframe's own share, which a CD_BODY_* override follows.
    pub body: BodyDrag,
}

/// BarrowmanDragCalculator.calculateDrag at the conditions given. `noses` holds each body's nose table, built on
/// first need and kept, as the calculator keeps its calculation objects.
pub fn rocket_drag(model: &Model, c: &Conditions, noses: &mut [Option<NoseTable>]) -> RocketDrag {
    let mut parts = vec![PartDrag::default(); model.parts.len()];
    let t = rocket_drag_into(model, c, noses, &mut parts, None);
    RocketDrag {
        friction: t.friction,
        pressure: t.pressure,
        base: t.base,
        override_cd: t.override_cd,
        total: t.total,
        parts,
    }
}

/// calculateDrag into a part table the caller keeps. `nozzle_areas`, when given, is
/// FlightConditions.getThrustingNozzleExitArea per assembly, indexed by part: a flight's areas, which follow the motors
/// that are thrusting. Without it the power-on base drag reads each body's compiled area whenever `c.thrusting`.
pub fn rocket_drag_into(
    model: &Model,
    c: &Conditions,
    noses: &mut [Option<NoseTable>],
    parts: &mut [PartDrag],
    nozzle_areas: Option<&[f64]>,
) -> DragTotals {
    let h = &model.header;
    let m = &model.models;
    parts.fill(PartDrag::default());
    let mach = c.mach;

    // calculateFrictionCD
    let re = c.velocity() * h.length_aerodynamic / c.atmosphere.kinematic_viscosity();
    let perfect = h.perfect_finish != 0;
    let cf =
        drag::friction_coefficient(perfect, mach, re, m.replaces(Term::FrictionCompressibility));
    let roughness_correction = drag::roughness_correction(mach);
    // RASAero II's friction runs on the body's Reynolds number at each Mach it bridges, on the aerodynamic length.
    let length = h.length_aerodynamic;
    let re_per_mach = c.atmosphere.mach_speed() * length / c.atmosphere.kinematic_viscosity();
    let rasaero_body = m.replaces(Term::BodyFriction);
    let body_fineness = length / c.ref_length;
    let turbulent = h.fully_turbulent != 0;
    let rasaero_body_friction = |b: &BodyAero, roughness: f64, mm: f64| {
        rasaero::skin_friction(re_per_mach * mm, mm, length, roughness, 1e4, turbulent) * b.wet_area
            / c.ref_area
            * rasaero::body_form_factor(mm, body_fineness)
    };
    let mut other_friction = 0.0;
    let mut body_friction = 0.0;
    for (n, p) in model.parts.iter().enumerate() {
        if !aerodynamic(p) || overridden(p) {
            continue;
        }
        let limited = model.roughness_limits[n] * roughness_correction;
        let component_cf = if perfect {
            if re > 1.0e6 && limited > cf {
                limited
            } else {
                cf
            }
        } else {
            jmax(cf, limited)
        };
        let i = p.index as usize;
        let friction = match p.kind {
            KIND_BODY if rasaero_body => rasaero::bridge(mach, |mm| {
                rasaero_body_friction(&model.bodies[i], p.roughness, mm)
            }),
            KIND_BODY => body_drag::friction_cd(&model.bodies[i], component_cf, c.ref_area),
            KIND_FIN if m.replaces(Term::FinFriction) => rasaero::bridge(mach, |mm| {
                rasaero::fin_friction_cd(
                    &model.fins[i],
                    mm,
                    re_per_mach * mm,
                    length,
                    p.roughness,
                    c.ref_area,
                    turbulent,
                )
            }),
            KIND_FIN => fin::friction_cd(&model.fins[i], component_cf, c.ref_area, m),
            KIND_TUBE_FIN => {
                tube_fin::tube_fin_friction_cd(&model.tube_fins[i], component_cf, c.ref_area)
            }
            _ => 0.0,
        };
        let count = p.active_instances as f64;
        if p.kind == KIND_BODY {
            body_friction += count * friction;
        } else {
            other_friction += count * friction;
        }
        parts[n].friction = friction;
    }
    // RASAero II's form factor is already in its body friction.
    let correction = if rasaero_body {
        1.0
    } else {
        h.body_friction_correction
    };
    for (n, p) in model.parts.iter().enumerate() {
        if p.kind == KIND_BODY {
            // The getter reads 0 for an overridden part, whose field was never set.
            let have = if overridden(p) {
                0.0
            } else {
                parts[n].friction
            };
            parts[n].friction = have * correction;
        }
    }
    let friction = other_friction + correction * body_friction;

    // calculatePressureCD
    let stagnation = drag::stagnation_cd(mach);
    let base = drag::effective_base_cd(
        mach,
        m.replaces(Term::BaseDragCap),
        m.replaces(Term::BaseDragFloor),
    );
    let mut pressure = 0.0;
    let mut body_pressure = 0.0;
    for (n, p) in model.parts.iter().enumerate() {
        if !aerodynamic(p) || overridden(p) {
            continue;
        }
        let i = p.index as usize;
        let count = p.active_instances as f64;
        let cd = match p.kind {
            KIND_BODY => body_drag::pressure_cd(
                &model.bodies[i],
                &mut noses[i],
                m,
                mach,
                stagnation,
                base,
                c.ref_area,
            ),
            KIND_FIN => fin::pressure_cd(&model.fins[i], c, stagnation, base, m),
            KIND_TUBE_FIN => tube_fin::tube_fin_pressure_cd(
                &model.tube_fins[i],
                p.roughness,
                c,
                stagnation,
                base,
            ),
            KIND_LUG => {
                let l = &model.lugs[i];
                tube_fin::tube_pressure_cd(
                    &tube_fin::Tube {
                        length: l.length,
                        diameter: l.inner_diameter,
                        inner_area: l.inner_area,
                        frontal_area: l.frontal_area,
                        epsilon: p.roughness,
                    },
                    c,
                    stagnation,
                    base,
                )
            }
            _ => {
                let b = &model.buttons[i];
                let at = b.position_offset as usize;
                let positions = &model.pool[at..at + b.instance_count as usize];
                if m.replaces(Term::ButtonPressure) {
                    tube_fin::rasaero_button_pressure_cd(b, c)
                } else {
                    tube_fin::button_pressure_cd(b, positions, c, stagnation)
                }
            }
        };
        parts[n].pressure = cd;
        pressure += cd * count;
        if p.kind == KIND_BODY {
            body_pressure += cd * count;
            let disk_area = model.bodies[i].disk_area;
            if !disk_area.is_nan() {
                let disk_cd = stagnation * disk_area / c.ref_area;
                pressure += count * disk_cd;
                body_pressure += count * disk_cd;
                parts[n].pressure += disk_cd;
            }
        }
    }

    // calculateBaseCD. RASAero II's subsonic base drag reads the body's friction and form drag at the Mach it is worked
    // out at.
    let body_friction_at = |mm: f64| {
        if !rasaero_body {
            return correction * body_friction;
        }
        model
            .parts
            .iter()
            .filter(|p| p.kind == KIND_BODY && aerodynamic(p) && !overridden(p))
            .map(|p| {
                p.active_instances as f64
                    * rasaero_body_friction(&model.bodies[p.index as usize], p.roughness, mm)
            })
            .sum::<f64>()
    };
    let mut base_total = 0.0;
    let mut body_base = 0.0;
    for (n, p) in model.parts.iter().enumerate() {
        if overridden(p) {
            continue;
        }
        let i = p.index as usize;
        let count = p.active_instances as f64;
        if p.kind == KIND_BODY {
            let b = &model.bodies[i];
            let area = b.base_area;
            if area > 0.0 {
                let mut area_scale = 1.0;
                if b.terminal != 0 {
                    let total_component_area = count * area;
                    let nozzle = match nozzle_areas {
                        Some(areas) => areas[b.assembly as usize],
                        None if c.thrusting => b.nozzle_area,
                        None => 0.0,
                    };
                    let excluded = math::jmin(nozzle, total_component_area);
                    area_scale = (total_component_area - excluded) / total_component_area;
                }
                let coefficient = if m.replaces(Term::BodyBase) {
                    rasaero::bridge(mach, |mm| {
                        rasaero::body_base_cd(b, mm, area, c.ref_area, body_friction_at(mm))
                    })
                } else {
                    drag::body_base_cd(
                        base,
                        mach,
                        b,
                        m.replaces(Term::BodyBaseLevel),
                        m.replaces(Term::BoatTailBase),
                    )
                };
                let cd = coefficient * area * area_scale / c.ref_area;
                base_total += count * cd;
                body_base += count * cd;
                parts[n].base = cd;
            }
        } else if p.kind == KIND_FIN {
            let cd = if m.replaces(Term::FinBase) {
                rasaero::bridge(mach, |mm| {
                    rasaero::fin_base_cd(&model.fins[i], mm, c.ref_area)
                })
            } else {
                fin::base_cd(&model.fins[i], base, c.ref_area, m)
            };
            if cd > 0.0 {
                base_total += cd * count;
                parts[n].base = cd;
            }
        }
    }

    // calculateOverrideCD. The airframe's own share counts a plain override on one of its parts as pressure drag, as
    // mmrocket-sim's patched calculator does.
    let own = |p: &AeroPart| p.cd_overridden != 0 && p.cd_overridden_by_ancestor == 0;
    let body_overrides: f64 = model
        .parts
        .iter()
        .filter(|p| own(p) && p.kind == KIND_BODY && p.cd_body_mode == CD_BODY_NONE)
        .map(|p| p.active_instances as f64 * p.override_cd)
        .sum();
    let body = BodyDrag {
        friction: correction * body_friction,
        pressure: body_pressure + body_overrides,
        base: body_base,
    };
    let mut override_total = 0.0;
    for (n, p) in model.parts.iter().enumerate() {
        if own(p) {
            let cd = body_override_cd(model, p, &body, c.ref_length);
            parts[n].override_cd = cd;
            override_total += cd;
        }
    }
    DragTotals {
        friction,
        pressure,
        base: base_total,
        override_cd: override_total,
        total: friction + pressure + base_total + override_total,
        body,
    }
}

/// A part's overridden drag. A plain override is the part's CD times its copies. mmrocket-sim's carriers' follow the
/// airframe's drag: a protuberance (CD_BODY_RATIO) is a fixed share of it now; a fairing (CD_BODY_SCALED) is its
/// override scaled by the airframe's drag now over its drag at the model's reference conditions, the plain override
/// when that reference is not a positive number. Either keeps the drag area it was worked out for when a separation
/// changes the reference radius.
fn body_override_cd(model: &Model, p: &AeroPart, body: &BodyDrag, ref_length: f64) -> f64 {
    let count = p.active_instances as f64;
    let with_base = p.cd_body_includes_base != 0;
    let mut cd = match p.cd_body_mode {
        CD_BODY_RATIO => count * p.cd_body_ratio * body.total(with_base),
        CD_BODY_SCALED => match model.body_reference.map(|r| r.total(with_base)) {
            Some(r0) if r0 > 0.0 && r0.is_finite() => {
                count * p.override_cd * body.total(with_base) / r0
            }
            _ => count * p.override_cd,
        },
        _ => count * p.override_cd,
    };
    // None unless positive: the front end writes NaN for a plain override, and never less than 0.005 m.
    if p.cd_reference_radius > 0.0 {
        let mut l0 = 2.0 * p.cd_reference_radius;
        if l0 < 0.001 {
            l0 = 0.01;
        }
        let r_live = ref_length / 2.0;
        if l0 / 2.0 != r_live {
            let k = (l0 / 2.0) / r_live;
            cd *= k * k;
        }
    }
    cd
}

/// A part's drag as getForceAnalysis reports it: NaN fields zeroed, the override getters applied.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PartReport {
    pub cd_total: f64,
    pub cd: f64,
    pub friction: f64,
    pub pressure: f64,
    pub base: f64,
}

/// AerodynamicForces' getters for a part (component set), after getForceAnalysis' NaN fixes and setCD.
pub fn part_report(p: &AeroPart, d: &PartDrag) -> PartReport {
    let own = p.cd_overridden != 0;
    let ancestor = p.cd_overridden_by_ancestor != 0;
    let zeroed = own || ancestor;
    let nan0 = |v: f64| if v.is_nan() { 0.0 } else { v };
    let friction = if zeroed { 0.0 } else { nan0(d.friction) };
    let pressure = if zeroed { 0.0 } else { nan0(d.pressure) };
    let base = if zeroed { 0.0 } else { nan0(d.base) };
    let override_cd = if ancestor || !own {
        0.0
    } else {
        nan0(d.override_cd)
    };
    let cd_field = base + pressure + friction + override_cd;
    let cd = if ancestor {
        0.0
    } else if own {
        p.override_cd
    } else {
        cd_field
    };
    PartReport {
        cd_total: cd * p.instance_count as f64,
        cd,
        friction,
        pressure,
        base,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::{NOSE_OTHER, SHAPE_OGIVE};
    use core::f64::consts::PI;
    use math::pow2;

    fn header(parts: u32, instances: u32, bodies: u32, fins: u32, pool: u32) -> ModelHeader {
        ModelHeader {
            reference_length: 0.05,
            reference_area: PI * pow2(0.05 / 2.0),
            part_count: parts,
            instance_count: instances,
            body_count: bodies,
            fin_count: fins,
            pool_count: pool,
            length_aerodynamic: 0.65,
            body_friction_correction: 1.0 + 1.0 / (2.0 * (0.65 / 0.05)),
            ..ModelHeader::default()
        }
    }

    fn part(kind: u32, index: u32, count: u32) -> AeroPart {
        AeroPart {
            kind,
            index,
            active_instances: count,
            instance_count: count,
            roughness: 60.0e-6,
            ..AeroPart::default()
        }
    }

    fn instance(component: u32, kind: u32, index: u32, tx: f64, roll: f64) -> AeroInstance {
        AeroInstance {
            component,
            kind,
            index,
            instance_number: 0,
            rotation_xx: 1.0,
            rotation_xy: 0.0,
            rotation_xz: 0.0,
            translate_x: tx,
            x_rotation: roll,
        }
    }

    fn nose() -> BodyAero {
        BodyAero {
            nose_shape: NOSE_OTHER,
            shape: SHAPE_OGIVE,
            cna: 2.0 * PI * pow2(0.025),
            cp: 0.07,
            planform_area: 0.005,
            planform_center: 0.09,
            length: 0.15,
            fore_radius: 0.0,
            aft_radius: 0.025,
            fineness: 3.0,
            shape_parameter: 1.0,
            sinphi: 0.0,
            frontal_area: PI * pow2(0.025),
            wet_area: 0.013,
            disk_area: f64::NAN,
            ..BodyAero::default()
        }
    }

    fn fin() -> FinAero {
        FinAero {
            interference_fin_count: 3,
            fin_area: 0.0012,
            span: 0.03,
            mac_span: 0.014,
            mac_lead: 0.009,
            mac_length: 0.041,
            cos_gamma: 0.83,
            cos_gamma_lead: 0.8,
            aspect_ratio: 1.5,
            body_radius: 0.025,
            afterbody_factor: 1.0,
            root_trail: 0.05,
            thickness: 0.003,
            roll_sum: 1e-5,
            cant_angle: 0.02,
            ..FinAero::default()
        }
    }

    fn rocket() -> Model {
        let angles = [0.0, 2.0 * PI / 3.0, 4.0 * PI / 3.0];
        let mut instances = vec![instance(0, KIND_BODY, 0, 0.0, 0.0)];
        instances.extend(angles.iter().map(|&a| instance(1, KIND_FIN, 0, 0.5, a)));
        Model {
            models: ModelSet::default(),
            model_ids: vec![],
            header: header(2, 4, 1, 1, fin::DIVISIONS as u32),
            parts: vec![part(KIND_BODY, 0, 1), part(KIND_FIN, 0, 3)],
            instances,
            bodies: vec![nose()],
            fins: vec![fin()],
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
    fn a_nose_alone_puts_the_cp_at_its_own() {
        let mut m = rocket();
        m.instances.truncate(1);
        m.header.instance_count = 1;
        let r = rocket_forces(&m, 0.3, 0.0, 0.0);
        assert_eq!(r.status, STATUS_OK);
        assert!((r.cp - 0.07).abs() < 1e-15);
        assert!((r.cna - 2.0).abs() < 1e-12);
        assert_eq!(r.cn, 0.0);
    }

    #[test]
    fn fins_move_the_cp_aft_and_add_cna() {
        let r = rocket_forces(&rocket(), 0.3, 0.0, 0.0);
        assert!(r.cp > 0.3 && r.cp < 0.6, "{r:?}");
        assert!(r.cna > 2.0);
        assert_eq!(r.instance_count, 4);
    }

    #[test]
    fn refuses_a_model_the_registry_does_not_know() {
        let mut m = rocket();
        m.model_ids = vec![99];
        assert_eq!(rocket_forces(&m, 0.3, 0.0, 0.0).status, STATUS_BAD_INDEX);
    }

    #[test]
    fn a_model_changes_only_the_terms_it_replaces() {
        let mut m = rocket();
        let mut c = m.conditions();
        c.set_mach(0.5);
        let plain = rocket_drag(&m, &c, &mut [None]);
        m.models = ModelSet::from_ids(&[crate::layout::MODEL_STUBBY_NOSE_FLOOR]).unwrap();
        // The stubby floor touches nose pressure only, and this nose is slender.
        assert_eq!(rocket_drag(&m, &c, &mut [None]).total, plain.total);
        m.models = ModelSet::from_ids(&[crate::layout::MODEL_ROGERS_KBF]).unwrap();
        let kbf = rocket_drag(&m, &c, &mut [None]);
        assert_eq!(kbf.parts[1].friction, plain.parts[1].friction * 1.8);
        assert_eq!(kbf.parts[0].friction, plain.parts[0].friction);
    }

    #[test]
    fn refuses_an_index_outside_its_table() {
        let mut m = rocket();
        m.fins.clear();
        assert_eq!(rocket_forces(&m, 0.3, 0.0, 0.0).status, STATUS_BAD_INDEX);
    }

    #[test]
    fn drag_sums_friction_pressure_and_base_over_copies() {
        let m = rocket();
        let mut c = m.conditions();
        c.set_mach(0.5);
        let mut noses = vec![None];
        let d = rocket_drag(&m, &c, &mut noses);
        assert!(d.friction > 0.0 && d.pressure > 0.0 && d.base > 0.0);
        assert_eq!(d.total, d.friction + d.pressure + d.base + d.override_cd);
        // The fin's friction is per fin; the total carries all three.
        let fin_friction = d.parts[1].friction;
        let body_friction = d.parts[0].friction;
        assert_eq!(d.friction, 3.0 * fin_friction + body_friction);
    }

    #[test]
    fn an_overridden_part_reports_its_override_and_nothing_else() {
        let mut m = rocket();
        m.parts[1].cd_overridden = 1;
        m.parts[1].override_cd = 0.2;
        let mut c = m.conditions();
        c.set_mach(0.5);
        let d = rocket_drag(&m, &c, &mut [None]);
        assert_eq!(d.override_cd, 3.0 * 0.2);
        let r = part_report(&m.parts[1], &d.parts[1]);
        assert_eq!((r.cd, r.cd_total, r.friction), (0.2, 0.2 * 3.0, 0.0));
    }

    #[test]
    fn a_canted_fin_forces_roll_and_a_roll_rate_damps_it() {
        let m = rocket();
        let mut c = m.conditions();
        c.set_mach(0.5);
        let still = rocket_forces_at(&m, &c);
        assert!(still.parts[1].roll_force > 0.0);
        assert_eq!(still.parts[1].roll_damp, 0.0);
        c.set_roll_rate(10.0);
        let spinning = rocket_forces_at(&m, &c);
        assert!(spinning.parts[1].roll_damp > 0.0);
        for mach in [0.95, 1.2, 2.0] {
            c.set_mach(mach);
            assert!(rocket_forces_at(&m, &c).parts[1].roll_damp.is_finite());
        }
        c.set_mach(0.0);
        assert_eq!(rocket_forces_at(&m, &c).parts[1].roll_damp, 0.0);
    }
}
