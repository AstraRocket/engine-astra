//! astra's design: the host's tree built the way the facade builds it, set up through the same setters, and read through
//! the facade's static reads (OpenRocketEngine.getComponentMasses, getComponentInfo and getStaticInfo), and its
//! aerodynamic reads (getAeroSweep, getWorstThetaDeg, the aero table and forces). The design keeps its state between
//! reads, as OpenRocket's does: a read can settle an automatic radius that the next read sees.
use super::aero::check::check_geometry;
use super::aero::compile::compile_aero;
use super::aero::sweep::{AeroSweep, aero_sweep, finite_arg, to_degrees, to_radians};
use super::aero::table::{AeroTable, TABLE_AOA_STEP_DEG, TABLE_MACH_STEP, aoa_grid, mach_grid};
use super::aero::units::is_length_unit;
use super::attachments::with_attachment_carriers;
use super::factory::{Ids, build_rocket, ignition_event_of};
use super::mass_calc::{RigidBody, calculate_launch, calculate_structure, component_mass_rows};
use super::math::{jmax, jmin, mmax};
use super::motor::{CurveMotor, MotorSpec};
use super::text::js_number;
use super::tree::{Cfg, Id, MotorConfig, SELECTED, Tree};
use serde_json::Value;
use std::rc::Rc;

mod batch;
mod flight;
mod motors;
pub use flight::FlightBuffers;
pub use motors::{
    MotorIdentity, MotorState, MotorStateRow, MotorTiming, PlacementState, STANDARD_PRESSURE,
};

/// PLUGGED_DELAY: an ejection delay at or above it means a plugged motor.
const PLUGGED_DELAY: f64 = 1e9;

/// Rocket.DEFAULT_REFERENCE_LENGTH: the reference diameter of a rocket with no body to measure.
const DEFAULT_REFERENCE_LENGTH: f64 = 0.01;

/// The Mach number getStaticInfo evaluates the CP at, at zero angle of attack.
const STATIC_MACH: f64 = 0.3;

/// The angle of attack (radians) getStaticInfo evaluates the CP at on the rasaeroA model: RASAero II's "0 to 4 deg"
/// figures are CN and its CP at 4 degrees (aero_3.c_3619, alpha4), its own value of 4 degrees in radians.
const RASAERO_STATIC_AOA: f64 = 0.0698131111;

/// stageFigures reports this many stages at most.
const STAGE_FIGURES_LIMIT: usize = 3;

/// The term replacements by name, in the kernel registry's order.
pub const AERO_MODEL_NAMES: [&str; 13] = [
    "rogersKbf",
    "supersonicAero",
    "stubbyNoseFloor",
    "rasaeroCrossflow",
    "rasaeroNewtonianFins",
    "rasaeroFinPressure",
    "rasaeroRailGuide",
    "rasaeroFriction",
    "rasaeroBaseDrag",
    "rasaeroNoseWave",
    "rasaeroTransitions",
    "rasaeroModifiedBarrowman",
    "rasaeroSupersonicLift",
];

/// Each aero model's term replacements.
fn aero_model_terms(model: &str) -> Option<&'static [&'static str]> {
    match model {
        "openrocket" => Some(&[]),
        "mmrocket" => Some(&["rogersKbf", "supersonicAero", "stubbyNoseFloor"]),
        // The MMRocket model with RASAero II's viscous crossflow, modified Newtonian fins, Modified Barrowman lift below
        // Mach 1, supersonic lift charts, and drag buildup (friction, base, nose, transition and fin), and its static figures at
        // RASAero's 4 degrees. RASAero II's rail guide is a flight and sweep option of its own (railGuide), off here.
        "rasaeroA" => Some(&[
            "rogersKbf",
            "supersonicAero",
            "stubbyNoseFloor",
            "rasaeroCrossflow",
            "rasaeroNewtonianFins",
            "rasaeroFinPressure",
            "rasaeroFriction",
            "rasaeroBaseDrag",
            "rasaeroNoseWave",
            "rasaeroTransitions",
            "rasaeroModifiedBarrowman",
            "rasaeroSupersonicLift",
        ]),
        _ => None,
    }
}

/// The facade writes NaN and infinity as JSON null, which is what the host receives.
pub fn json_number(v: f64) -> Option<f64> {
    v.is_finite().then_some(v)
}

/// The motor a setMotorById call carries: a MotorSpec's fields the front end reads.
#[derive(Clone, Debug)]
pub struct MotorInput {
    pub designation: String,
    pub diameter: f64,
    pub length: f64,
    pub times: Vec<f64>,
    pub thrusts: Vec<f64>,
    pub masses: Vec<f64>,
    pub cg_x: f64,
    pub ejection_delay: f64,
    pub published_nozzle_exit: Option<f64>,
}

/// ComponentMass: keyed by the host's node id; the rocket and motor rows, which have none, get ''.
#[derive(Clone, Debug)]
pub struct ComponentMass {
    pub key: String,
    pub name: String,
    pub each_mass: f64,
    pub mass: f64,
    pub cg: f64,
}

/// ComponentInfo: None is the JSON null a non-finite figure is written as.
#[derive(Clone, Debug)]
pub struct ComponentInfo {
    pub length: Option<f64>,
    pub mass: Option<f64>,
    pub section_mass: Option<f64>,
    pub cg_x: Option<f64>,
    pub position_x: Option<f64>,
    pub cord_length: Option<Option<f64>>,
    pub line_length: Option<Option<f64>>,
    pub cd: Option<Option<f64>>,
}

#[derive(Clone, Copy, Debug)]
pub struct StageFigure {
    pub mass: Option<f64>,
    pub stack_cg: Option<f64>,
}

/// OpenRocketEngine.getStaticInfo: None is the JSON null a non-finite figure is written as.
#[derive(Clone, Debug)]
pub struct StaticInfo {
    pub length: Option<f64>,
    pub length_aerodynamic: Option<f64>,
    pub stability_percent: Option<f64>,
    pub mass: Option<f64>,
    pub mass_empty: Option<f64>,
    pub cg_empty: Option<f64>,
    pub cg: Option<f64>,
    pub cp: Option<f64>,
    pub cna: Option<f64>,
    pub stability_calibers: Option<f64>,
    pub ref_diameter: Option<f64>,
    pub roll_inertia: Option<f64>,
    pub pitch_inertia: Option<f64>,
    pub warnings: usize,
    pub warning_texts: Vec<String>,
}

/// The whole rocket's CP (m), CNa and CN at one point.
#[derive(Clone, Copy, Debug)]
pub struct AeroForces {
    pub cp: f64,
    pub cna: f64,
    pub cn: f64,
}

/// The mass figures staticInfo reads before and after the aerodynamics, in the facade's order.
#[derive(Clone, Copy, Debug)]
pub struct StaticMass {
    pub launch: RigidBody,
    pub structure: RigidBody,
    pub ref_diameter: f64,
}

pub struct Design {
    pub tree: Tree,
    ids: Ids,
    /// The kernel's term replacements this design evaluates with, by name; none is OpenRocket's Extended Barrowman.
    models: Vec<&'static str>,
    /// Which published nozzle exits fly: only the MMRocket model's (resolveNozzle).
    aero_model: String,
    /// The length unit the geometry check compares text in (OpenRocketEngine.setLengthUnit).
    length_unit: String,
    /// The last flight model compiled, kept while nothing it was compiled from changes.
    flight_model: Option<flight::CachedFlightModel>,
}

/// buildAstraDesign: mmrocket-sim's fairings and drag bumps are built as the carriers mmrocket-sim flies.
pub fn build_design(tree: &Value) -> Result<Design, String> {
    let (mut t, ids) = build_rocket(&with_attachment_carriers(tree))?;
    // appIds: the map's parts, each under the id it holds there.
    for (id, c) in ids.entries() {
        t.nodes[c].app_id = Some(id.to_string());
    }
    Ok(Design {
        tree: t,
        ids,
        models: Vec::new(),
        aero_model: "openrocket".into(),
        length_unit: "cm".into(),
        flight_model: None,
    })
}

/// CaliberUnit.calculateCaliber over the active parts: the widest body diameter, or 1 cm.
fn caliber(t: &mut Tree) -> f64 {
    let mut cal = 0.0;
    for c in t.get_active_components(SELECTED) {
        if t.is_symmetric(c) {
            let r1 = t.get_fore_radius(c) * 2.0;
            let r2 = t.get_aft_radius(c) * 2.0;
            cal = mmax3(cal, r1, r2);
        }
    }
    if cal < 0.0001 {
        cal = 0.01;
    }
    cal
}

/// MathUtil.max(x, y, z).
fn mmax3(x: f64, y: f64, z: f64) -> f64 {
    if x > y || y.is_nan() {
        return mmax(x, z);
    }
    mmax(y, z)
}

/// ReferenceType.MAXIMUM, the facade's: twice the widest body radius among the active parts.
pub fn reference_length(t: &mut Tree, cfg: Cfg) -> f64 {
    let mut r = 0.0;
    for c in t.get_active_components(cfg) {
        if t.is_symmetric(c) {
            r = jmax(r, t.get_fore_radius(c));
            r = jmax(r, t.get_aft_radius(c));
        }
    }
    r *= 2.0;
    if r < 0.001 {
        r = DEFAULT_REFERENCE_LENGTH;
    }
    r
}

impl Design {
    fn mount(&self, component_id: &str) -> Result<Id, String> {
        match self.ids.get(component_id) {
            Some(c) if self.tree.is_motor_mount_kind(c) => Ok(c),
            _ => Err(format!(
                "Component id '{component_id}' is not a motor mount"
            )),
        }
    }

    pub fn set_motor_by_id(
        &mut self,
        component_id: &str,
        motor: &MotorInput,
    ) -> Result<(), String> {
        let mount = self.mount(component_id)?;
        let published = motor.published_nozzle_exit;
        let curve = CurveMotor::from_spec(&MotorSpec {
            designation: &motor.designation,
            diameter: motor.diameter,
            length: motor.length,
            times: &motor.times,
            thrusts: &motor.thrusts,
            masses: &motor.masses,
            cg_x: motor.cg_x,
        })?;
        let config = MotorConfig {
            motor: Some(Rc::new(curve)),
            ignition_event: "automatic".into(),
            ignition_delay: 0.0,
            // The backend's toKernelDelay: the contract's plugged delay is Motor.PLUGGED_DELAY, infinity.
            ejection_delay: if motor.ejection_delay >= PLUGGED_DELAY {
                f64::INFINITY
            } else {
                motor.ejection_delay
            },
            nozzle_exit_diameter: 0.0,
            published_nozzle_exit: match published {
                Some(p) if p.is_finite() && p > 0.0 => p,
                _ => 0.0,
            },
        };
        self.tree.set_motor_config(mount, config);
        self.resolve_nozzle(mount);
        Ok(())
    }

    /// The exit a motor flies: its stage's typed one, else on the MMRocket model its published one, else none (a blank
    /// flies as no nozzle, as desktop does). A nozzle wider than the motor is clamped to it, as the facade does.
    fn resolve_nozzle(&mut self, mount: Id) {
        let stage = self.tree.get_stage(mount);
        let typed = self.tree.stage_data(stage).nozzle_exit_diameter;
        let mmrocket = matches!(self.aero_model.as_str(), "mmrocket" | "rasaeroA");
        let Some(config) = self.tree.motor_config_mut(mount) else {
            return;
        };
        let diameter = config.motor.as_ref().map_or(0.0, |m| m.diameter);
        let published = if mmrocket {
            config.published_nozzle_exit
        } else {
            0.0
        };
        let exit = if typed > 0.0 { typed } else { published };
        config.nozzle_exit_diameter = if exit > 0.0 {
            jmin(exit, diameter)
        } else {
            0.0
        };
    }

    /// Call after setMotorById. Ignition moves no mass at launch, but is checked as OpenRocket checks it.
    pub fn set_motor_ignition_by_id(
        &mut self,
        component_id: &str,
        event: &str,
        delay_s: f64,
    ) -> Result<(), String> {
        if !delay_s.is_finite() {
            return Err(format!("delayS must be finite, got {}", js_number(delay_s)));
        }
        let mount = self.mount(component_id)?;
        if !self
            .tree
            .motor_config(mount)
            .is_some_and(|c| c.motor.is_some())
        {
            return Err(format!(
                "No motor loaded on mount '{component_id}'; call setMotorById first"
            ));
        }
        let event = ignition_event_of(event)?;
        let config = self.tree.motor_config_mut(mount).expect("a motor config");
        config.ignition_event = event;
        config.ignition_delay = delay_s;
        Ok(())
    }

    /// By id, not stage number; the stage's sub-stages follow it.
    pub fn set_stage_active_by_id(
        &mut self,
        component_id: &str,
        active: bool,
    ) -> Result<(), String> {
        match self.ids.get(component_id) {
            Some(stage) if self.tree.is_stage(stage) => {
                let n = self.tree.stage_number(stage);
                self.tree.set_stage_active(SELECTED, n, active);
                Ok(())
            }
            _ => Err(format!("Component id '{component_id}' is not a stage")),
        }
    }

    /// One term replacement on or off.
    fn set_model(&mut self, model: &'static str, enabled: bool) {
        let has = self.models.contains(&model);
        if enabled == has {
            return;
        }
        if enabled {
            self.models.push(model);
        } else {
            self.models.retain(|m| *m != model);
        }
    }

    /// The host's aerodynamic model: exactly its term replacements (`aero_model_terms`), every other one off.
    pub fn set_aero_model(&mut self, model: &str) -> Result<(), String> {
        let terms = aero_model_terms(model)
            .ok_or_else(|| format!("Unknown aerodynamic model '{model}'"))?;
        for m in AERO_MODEL_NAMES {
            self.set_model(m, terms.contains(&m));
        }
        if model == self.aero_model {
            return Ok(());
        }
        self.aero_model = model.to_string();
        let mounts: Vec<Id> = self.ids.entries().map(|(_, c)| c).collect();
        for mount in mounts {
            if self.tree.is_motor_mount_kind(mount) && self.tree.motor_config(mount).is_some() {
                self.resolve_nozzle(mount);
            }
        }
        Ok(())
    }

    /// RASAeroStabilityCalculator.setRogersKbf.
    pub fn set_rogers_kbf(&mut self, enabled: bool) {
        self.set_model("rogersKbf", enabled);
    }

    /// RASAeroStabilityCalculator.setSupersonicAero.
    pub fn set_supersonic_aero(&mut self, enabled: bool) {
        self.set_model("supersonicAero", enabled);
    }

    /// RASAeroDragCalculator.setStubbyNoseFloor.
    pub fn set_stubby_nose_floor(&mut self, enabled: bool) {
        self.set_model("stubbyNoseFloor", enabled);
    }

    /// The replacements set, in the registry's order.
    pub fn aero_models(&self) -> Vec<&'static str> {
        AERO_MODEL_NAMES
            .into_iter()
            .filter(|m| self.models.contains(m))
            .collect()
    }

    /// The replacements a flight or a sweep compiles with: the design's, and RASAero II's rail guide when its options
    /// ask for it (`railGuide: "rasaero"`), in the registry's order.
    pub(crate) fn models_for(&self, rail_guide: bool) -> Vec<&'static str> {
        AERO_MODEL_NAMES
            .into_iter()
            .filter(|m| self.models.contains(m) || (rail_guide && *m == "rasaeroRailGuide"))
            .collect()
    }

    /// RASAero II's rail guide is for comparing the rasaeroA aero model with RASAero II, and goes on nothing else.
    pub(crate) fn check_rail_guide(&self, rail_guide: bool) -> Result<(), String> {
        if rail_guide && self.aero_model != "rasaeroA" {
            return Err(format!(
                "The RASAero II rail guide flies only with the rasaeroA aero model, not {}",
                self.aero_model
            ));
        }
        Ok(())
    }

    /// Rows in OpenRocket's order: every active part in tree order, then one row per motor designation by name.
    pub fn component_masses(&mut self) -> Vec<ComponentMass> {
        component_mass_rows(&mut self.tree)
            .into_iter()
            .map(|r| ComponentMass {
                key: r
                    .component
                    .and_then(|c| self.tree.nodes[c].app_id.clone())
                    .unwrap_or_default(),
                name: r.name,
                each_mass: r.each_mass,
                mass: r.mass,
                cg: r.cg,
            })
            .collect()
    }

    /// OpenRocketEngine.getComponentInfo: cgX from the part's own front, positionX its first copy's front.
    pub fn component_info(&mut self, component_id: &str) -> Result<ComponentInfo, String> {
        let c = self
            .ids
            .get(component_id)
            .ok_or_else(|| format!("Unknown component id: '{component_id}'"))?;
        let t = &mut self.tree;
        // Only getRadius() settles an automatic radius and the length that follows it.
        if t.is_mass_object(c) {
            t.mass_object_radius(c);
        }
        let position_x = t.get_location_x(c);
        let length = json_number(t.get_length(c));
        let mass = json_number(t.get_mass(c));
        let section_mass = json_number(t.get_section_mass(c));
        let cg_x = json_number(t.get_cg(c).x);
        let mut info = ComponentInfo {
            length,
            mass,
            section_mass,
            cg_x,
            position_x: json_number(position_x),
            cord_length: None,
            line_length: None,
            cd: None,
        };
        if t.is_shock_cord(c) {
            info.cord_length = Some(json_number(t.cord_length(c)));
        } else if t.is_parachute(c) {
            info.line_length = Some(json_number(t.parachute_line_length(c)));
        }
        if t.is_recovery_device(c) {
            info.cd = Some(json_number(t.recovery_cd(c)));
        }
        Ok(info)
    }

    /// staticInfo's mass reads, in the facade's order: the launch and structure calculations, then the reference
    /// diameter. The aerodynamics come between these and `static_lengths`.
    pub fn static_mass(&mut self) -> StaticMass {
        let launch = calculate_launch(&mut self.tree, SELECTED);
        let structure = calculate_structure(&mut self.tree, SELECTED);
        let ref_diameter = reference_length(&mut self.tree, SELECTED);
        StaticMass {
            launch,
            structure,
            ref_diameter,
        }
    }

    /// staticInfo's reads after the aerodynamics: the length (refused when not finite, as the mass is), the caliber,
    /// the aerodynamic length and the length again.
    pub fn static_lengths(&mut self, launch: &RigidBody) -> Result<(f64, f64, f64), String> {
        let length = self.tree.get_length(self.tree.rocket);
        require_finite("length", length)?;
        require_finite("mass", launch.cm.w)?;
        let caliber = caliber(&mut self.tree);
        let length_aerodynamic = self.tree.config_length_aerodynamic(SELECTED);
        let length = self.tree.get_length(self.tree.rocket);
        Ok((length, caliber, length_aerodynamic))
    }

    /// OpenRocketEngine.setLengthUnit: a symbol OpenRocket does not know leaves the unit as it was.
    pub fn set_length_unit(&mut self, symbol: &str) {
        if is_length_unit(symbol) {
            self.length_unit = symbol.to_string();
        }
    }

    /// OpenRocketEngine.getStaticInfo: the launch calculation (motors in) and the structure alone, then the CP and CNa
    /// at Mach 0.3 and zero angle of attack (on the rasaeroA model, RASAero's 4 degrees) with the geometry warnings, then the lengths and the margin in calibers and
    /// in percent of the aerodynamic length. Read in the facade's order, because a read can settle an automatic radius.
    pub fn static_info(&mut self) -> Result<StaticInfo, String> {
        let mass = self.static_mass();
        let models = self.aero_models();
        let compiled = compile_aero(&mut self.tree, mass.ref_diameter, &models, STATIC_MACH)?;
        let aoa = if self.aero_model == "rasaeroA" {
            RASAERO_STATIC_AOA
        } else {
            0.0
        };
        let forces = crate::aero_forces(&compiled.model, STATIC_MACH, aoa, 0.0);
        if forces.status != crate::layout::STATUS_OK {
            return Err(format!(
                "astra kernel refused the model (status {})",
                forces.status
            ));
        }
        let mut warnings = compiled.warnings;
        let rocket = self.tree.rocket;
        check_geometry(
            &mut self.tree,
            rocket,
            &self.length_unit,
            &mut warnings,
            SELECTED,
        )?;
        let cg = mass.launch.cm.x;
        let (length, caliber, length_aerodynamic) = self.static_lengths(&mass.launch)?;
        let margin = forces.cp - cg;
        let stability_calibers = margin / caliber;
        let stability_percent = margin / length_aerodynamic / 0.01;
        Ok(StaticInfo {
            length: json_number(length),
            length_aerodynamic: json_number(length_aerodynamic),
            stability_percent: json_number(stability_percent),
            mass: json_number(mass.launch.cm.w),
            mass_empty: json_number(mass.structure.cm.w),
            cg_empty: json_number(mass.structure.cm.x),
            cg: json_number(cg),
            cp: json_number(forces.cp),
            cna: json_number(forces.cna),
            stability_calibers: json_number(stability_calibers),
            ref_diameter: json_number(mass.ref_diameter),
            roll_inertia: json_number(mass.launch.ixx),
            pitch_inertia: json_number(mass.launch.iyy),
            warnings: warnings.len(),
            warning_texts: warnings.texts(&self.tree),
        })
    }

    /// OpenRocketEngine.getAeroSweep. Parts are keyed by the host's node ids, as componentMasses keys them.
    pub fn aero_sweep(&mut self, options: &Value) -> Result<AeroSweep, String> {
        let rail_guide = crate::front::sim::setup::rail_guide_option(options)?;
        self.check_rail_guide(rail_guide)?;
        let ref_length = reference_length(&mut self.tree, SELECTED);
        let models = self.models_for(rail_guide);
        aero_sweep(&mut self.tree, ref_length, &models, options)
    }

    /// The design's CP, CNa, CN and drag tabulated up to a Mach number and angle (degrees), on the stated grid.
    pub fn aero_table(&mut self, max_mach: f64, max_aoa_deg: f64) -> Result<AeroTable, String> {
        let ref_length = reference_length(&mut self.tree, SELECTED);
        let models = self.aero_models();
        let compiled = compile_aero(&mut self.tree, ref_length, &models, 0.0)?;
        AeroTable::build(
            compiled.model,
            &mach_grid(max_mach, TABLE_MACH_STEP),
            &aoa_grid(max_aoa_deg, TABLE_AOA_STEP_DEG),
        )
    }

    /// OpenRocketEngine.getWorstThetaDeg: degrees in and out.
    pub fn worst_theta_deg(&mut self, mach: f64, aoa_deg: f64) -> Result<f64, String> {
        if finite_arg("getWorstThetaDeg mach", mach)? < 0.0 {
            return Err(format!(
                "getWorstThetaDeg mach must not be negative (got {})",
                super::text::java_double(mach)
            ));
        }
        finite_arg("getWorstThetaDeg aoaDeg", aoa_deg)?;
        let ref_length = reference_length(&mut self.tree, SELECTED);
        let models = self.aero_models();
        let compiled = compile_aero(&mut self.tree, ref_length, &models, mach)?;
        let theta = crate::worst_theta(&compiled.model, mach, to_radians(aoa_deg));
        Ok(to_degrees(theta))
    }

    /// The whole rocket's CP (m), CNa and CN from the kernel at a Mach number, angle of attack and roll angle (rad):
    /// what BarrowmanStabilityCalculator.calculateNonAxialForces gives a fresh FlightConditions moved to them.
    pub fn aero_forces(&mut self, mach: f64, aoa: f64, theta: f64) -> Result<AeroForces, String> {
        let ref_length = reference_length(&mut self.tree, SELECTED);
        let models = self.aero_models();
        let compiled = compile_aero(&mut self.tree, ref_length, &models, mach)?;
        let forces = crate::aero_forces(&compiled.model, mach, aoa, theta);
        if forces.status != crate::layout::STATUS_OK {
            return Err(format!(
                "astra kernel refused the model (status {})",
                forces.status
            ));
        }
        Ok(AeroForces {
            cp: forces.cp,
            cna: forces.cna,
            cn: forces.cn,
        })
    }

    /// OpenRocketEngine.getDryMass: the structure weighed with every stage on but the grounded ones, each with its
    /// sub-stages as setStageActiveById turns them off, in a configuration of its own so the selected one is left as it
    /// is. What a build of the configuration that grounds them reads as massEmpty.
    pub fn dry_mass(&mut self, grounded: &[&str]) -> Result<f64, String> {
        let mut numbers = Vec::with_capacity(grounded.len());
        for &id in grounded {
            match self.ids.get(id) {
                Some(stage) if self.tree.is_stage(stage) => {
                    numbers.push(self.tree.stage_number(stage))
                }
                _ => return Err(format!("Component id '{id}' is not a stage")),
            }
        }
        let t = &mut self.tree;
        let keep = t.configs.len();
        let cfg = t.new_config();
        for n in numbers {
            t.set_stage_active(cfg, n, false);
        }
        let mass = calculate_structure(t, cfg).cm.w;
        t.drop_configs(keep);
        Ok(mass)
    }

    /// The first three stages under the rocket, in order: each one's structure weighed alone, and the structure CG of
    /// the stack from the sustainer through it. Each is weighed in a configuration of its own, so the selected
    /// configuration, whose length an automatic shock cord reads, is left as it is.
    pub fn stage_figures(&mut self) -> Vec<StageFigure> {
        let t = &mut self.tree;
        let keep = t.configs.len();
        let stack = t.new_config();
        t.clear_all_stages(stack);
        let mut out = Vec::new();
        for child in t.nodes[t.rocket].children.clone() {
            if !t.is_stage(child) || out.len() == STAGE_FIGURES_LIMIT {
                continue;
            }
            let stage_number = t.stage_number(child);
            let single = t.new_config();
            t.clear_all_stages(single);
            t.set_stage_active(single, stage_number, true);
            t.set_stage_active(stack, stage_number, true);
            let mass = json_number(calculate_structure(t, single).cm.w);
            let stack_cg = json_number(calculate_structure(t, stack).cm.x);
            out.push(StageFigure { mass, stack_cg });
        }
        t.drop_configs(keep);
        out
    }
}

/// OpenRocketEngine.requireFinite.
fn require_finite(what: &str, value: f64) -> Result<(), String> {
    if !value.is_finite() {
        return Err(format!(
            "The design's {what} is not a finite number ({}); a dimension is probably out of range.",
            js_number(value)
        ));
    }
    Ok(())
}
