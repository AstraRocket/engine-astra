//! The compile step for the aerodynamics: every active part in instance-map order, with what its calculation object
//! precomputes, the copies that carry a normal force, and the drag calculator's geometry (base and step areas, the body
//! friction correction, thrusting nozzle areas), written into the model buffer whose layout the kernel defines
//! (crate::layout). Also the warnings the non-axial calculation raises, in the order it raises them.
//!
//! A model for a flight carries the motors too (front::sim::motors), the recovery devices' deployment, the body and fin
//! geometry the pitch and yaw damping reads, and the warnings its configuration raises in flight; a flight compiles one
//! model per set of active stages it can reach, each in that configuration.
use super::check::{check_geometry, has_recovery_device};
use super::geometry::{PartGeometry, part_geometry};
use super::inline_pods::InlinePodBases;
use super::warnings::{FlightWarningList, Warning, WarningSet};
use crate::aero::models::{ModelSet, Term};
use crate::bytes::write_at;
use crate::front::mass_calc::calculate_launch;
use crate::front::math::{EPSILON, jmax, jmin, pow2};
use crate::front::sim::guides::guide_geometry;
use crate::front::sim::motors::{CompiledMotors, compile_motors};
use crate::front::tree::{Cfg, Id, Instances, SELECTED, Tree};
use crate::layout::{
    AeroInstance, AeroPart, BodyAero, ButtonAero, DEPLOY_ALTITUDE, DEPLOY_APOGEE, DEPLOY_EJECTION,
    DEPLOY_LAUNCH, DEPLOY_LOWER_STAGE_SEPARATION, DEPLOY_NEVER, DampingFin, FinAero, KIND_ASSEMBLY,
    KIND_BODY, KIND_BUTTON, KIND_FIN, KIND_LUG, KIND_TUBE_FIN, LAYOUT_VERSION, LugAero,
    MODEL_DROGUE_WITHOUT_MAIN, MODEL_HAS_RECOVERY, MODEL_MAGIC, MODEL_RASAERO_BASE_DRAG,
    MODEL_RASAERO_CROSSFLOW, MODEL_RASAERO_FIN_PRESSURE, MODEL_RASAERO_FRICTION,
    MODEL_RASAERO_MODIFIED_BARROWMAN, MODEL_RASAERO_NEWTONIAN_FINS, MODEL_RASAERO_NOSE_WAVE,
    MODEL_RASAERO_RAIL_GUIDE, MODEL_RASAERO_SUPERSONIC_LIFT, MODEL_RASAERO_TRANSITIONS,
    MODEL_ROGERS_KBF, MODEL_STUBBY_NOSE_FLOOR, MODEL_SUPERSONIC_AERO, MassBody, ModelEntry,
    ModelHeader, ModelWarning, MotorEntry, MotorPlacement, NO_CONTROL_FIN, NO_PART, NO_STAGE,
    RecoveryEntry, StageEntry, TubeFinAero, WARNING_GEOMETRY, WARNING_SUPERSONIC,
};
use core::f64::consts::PI;
use core::mem::size_of;

/// The alternative aero models by name, as the kernel's registry knows them (crate::aero::models).
fn model_id(name: &str) -> Result<u32, String> {
    Ok(match name {
        "rogersKbf" => MODEL_ROGERS_KBF,
        "supersonicAero" => MODEL_SUPERSONIC_AERO,
        "stubbyNoseFloor" => MODEL_STUBBY_NOSE_FLOOR,
        "rasaeroCrossflow" => MODEL_RASAERO_CROSSFLOW,
        "rasaeroNewtonianFins" => MODEL_RASAERO_NEWTONIAN_FINS,
        "rasaeroFinPressure" => MODEL_RASAERO_FIN_PRESSURE,
        "rasaeroRailGuide" => MODEL_RASAERO_RAIL_GUIDE,
        "rasaeroFriction" => MODEL_RASAERO_FRICTION,
        "rasaeroBaseDrag" => MODEL_RASAERO_BASE_DRAG,
        "rasaeroNoseWave" => MODEL_RASAERO_NOSE_WAVE,
        "rasaeroTransitions" => MODEL_RASAERO_TRANSITIONS,
        "rasaeroModifiedBarrowman" => MODEL_RASAERO_MODIFIED_BARROWMAN,
        "rasaeroSupersonicLift" => MODEL_RASAERO_SUPERSONIC_LIFT,
        other => return Err(format!("Unknown aero model '{other}'")),
    })
}

/// One active part, as the sweep names it: false for an assembly, which the sweep's part rows leave out.
#[derive(Clone, Copy, Debug)]
pub struct CompiledPart {
    pub component: Id,
    pub aerodynamic: bool,
}

pub struct CompiledAero {
    pub model: Vec<u8>,
    /// The parts in the model's order.
    pub parts: Vec<CompiledPart>,
    /// Whether any loaded motor has a nozzle exit diameter (the sweep's hasNozzle).
    pub has_nozzle: bool,
    /// The warnings the non-axial calculation raises at `mach`, in order.
    pub warnings: WarningSet,
    /// The motors, when the model was compiled with them.
    pub motors: Option<CompiledMotors>,
    /// The recovery devices in the model's order, when compiled with the motors.
    pub recovery: Vec<Id>,
}

/// FlightConditions.setRefLength on a fresh object: a 1 m reference keeps the default area.
fn reference_area(ref_length: f64) -> f64 {
    if ref_length == 1.0 {
        PI * 0.25
    } else {
        PI * pow2(ref_length / 2.0)
    }
}

/// The sweep's nozzle areas: each loaded motor's exit area, times its cluster, summed per stage or pod set, in the
/// order the assemblies are first met.
fn nozzle_areas(t: &mut Tree) -> Vec<(Id, f64)> {
    let mut areas: Vec<(Id, f64)> = Vec::new();
    for c in t.iterate(t.rocket, true) {
        if !t.is_motor_mount_kind(c) || !t.is_motor_mount(c) {
            continue;
        }
        let Some(d) = t.motor_config(c).map(|m| m.nozzle_exit_diameter) else {
            continue;
        };
        if d <= 0.0 {
            continue;
        }
        // A motor mount that is a ring is an InnerTube, whose copies are its cluster.
        let motor_count = if t.is_ring(c) {
            t.instance_count(c) as f64
        } else {
            1.0
        };
        let area = motor_count * PI * (d / 2.0) * (d / 2.0);
        let assembly = t.get_assembly(c);
        match areas.iter_mut().find(|(a, _)| *a == assembly) {
            Some((_, sum)) => *sum += area,
            None => areas.push((assembly, area)),
        }
    }
    areas
}

/// The drag calculator's reads of a body part: its forward step, its exposed base, and whether it ends the airframe.
/// `pods` is empty unless a model replaces Term::InlinePodBase.
fn body_drag_geometry(t: &mut Tree, s: Id, cfg: Cfg, pods: &InlinePodBases, v: &mut BodyAero) {
    // calculatePressureCD's step over the previous active body part.
    let mut fore_radius = t.get_fore_radius(s);
    let aft_radius_for_step = t.get_aft_radius(s);
    if t.get_length(s) == 0.0 {
        fore_radius = jmax(fore_radius, aft_radius_for_step);
    }
    let mut radius = 0.0;
    if let Some(prev) = t.previous_symmetric(s)
        && t.is_component_active(cfg, prev)
    {
        radius = t.get_aft_radius(prev);
    }
    let disk_area = if radius < fore_radius {
        PI * (pow2(fore_radius) - pow2(radius))
    } else {
        f64::NAN
    };
    // calculateBaseCD: terminal, then the base area.
    let terminal = match t.next_symmetric(s) {
        None => true,
        Some(n) => !t.is_component_active(cfg, n),
    };
    let fore = t.get_fore_radius(s);
    let mut aft = t.get_aft_radius(s);
    if t.get_length(s) == 0.0 {
        aft = jmax(fore, aft);
    }
    let next_radius = match t.next_symmetric(s) {
        Some(n) if t.is_component_active(cfg, n) => t.get_fore_radius(n),
        _ => 0.0,
    };
    let next_radius = pods.cover_radius(t, cfg, s, aft, next_radius);
    let terminal = pods.wake(t, s).map_or(terminal, |(_, owner)| owner);
    let base_area = if next_radius >= aft {
        0.0
    } else {
        PI * (pow2(aft) - pow2(next_radius))
    };
    v.terminal = u32::from(terminal);
    v.assembly = 0;
    v.reserved = 0;
    v.disk_area = disk_area;
    v.base_area = base_area;
    v.nozzle_area = 0.0;
    v.afterbody_length = afterbody_length(t, s, cfg);
    v.tip_radius = t.nodes[s].b.tip_radius;
}

/// The body tube behind a part up to the next change of radius: active parts of constant radius that each start at the
/// radius the one before ends with.
fn afterbody_length(t: &mut Tree, s: Id, cfg: Cfg) -> f64 {
    let mut length = 0.0;
    let mut radius = t.get_aft_radius(s);
    let mut at = s;
    while let Some(n) = t.next_symmetric(at) {
        if !t.is_component_active(cfg, n) {
            break;
        }
        let (fore, aft, l) = (t.get_fore_radius(n), t.get_aft_radius(n), t.get_length(n));
        if !(l > 0.0) || (fore - aft).abs() > EPSILON || (fore - radius).abs() > EPSILON {
            break;
        }
        length += l;
        radius = aft;
        at = n;
    }
    length
}

fn cd_overridden(t: &Tree, c: Id) -> bool {
    t.nodes[c].b.cd_overridden || t.is_cd_overridden_by_ancestor(c)
}

/// calculateBodyFrictionCorrection over the active body parts the friction loop reads.
fn body_friction_correction(t: &mut Tree, parts: &[Id]) -> f64 {
    let mut max_r = 0.0;
    let mut min_x = f64::MAX;
    let mut max_x = 0.0;
    for &c in parts {
        if !t.is_symmetric(c) || cd_overridden(t, c) {
            continue;
        }
        let component_min_x = t.get_axial_offset_as(c, crate::front::tree::AxialMethod::Absolute);
        min_x = jmin(min_x, component_min_x);
        let component_max_x = component_min_x + t.get_length(c);
        max_x = jmax(max_x, component_max_x);
        let fore = t.get_fore_radius(c);
        let component_max_r = jmax(fore, t.get_aft_radius(c));
        max_r = jmax(max_r, component_max_r);
    }
    let body_length = max_x - min_x + 0.0001;
    let body_diameter = 2.0 * max_r;
    let fineness_ratio = body_length / body_diameter;
    1.0 + 1.0 / (2.0 * fineness_ratio)
}

/// The recovery devices of a configuration that ever deploy: whether any is a drogue, and whether any is not.
fn deploying_devices(t: &Tree, devices: &[Id]) -> (bool, bool) {
    let mut drogue = false;
    let mut main = false;
    for &c in devices {
        if !t.is_recovery_device(c) {
            continue;
        }
        let r = t.recovery(c);
        if r.deploy_event == "never" {
            continue;
        }
        if r.drogue {
            drogue = true;
        } else {
            main = true;
        }
    }
    (drogue, main)
}

/// What a flight's model carries beyond the aerodynamics and the motors.
pub struct FlightModelSetup<'a> {
    /// The stage set the model flies: the selected configuration, or one a separation leaves.
    pub cfg: Cfg,
    /// Numbers every warning the flight's stage sets raise.
    pub warnings: &'a mut FlightWarningList,
    /// The length unit checkGeometry compares text in.
    pub unit: &'a str,
    /// Each recovery device's recovery id, its row in the launch configuration's model.
    pub recovery_ids: &'a [Id],
    /// The stage sets that follow this model in the flight buffer: the launch model's count, 0 for the rest.
    pub stage_set_count: u32,
    /// Which lookup tables replace the calculators. A stability table checks no geometry and raises none of the
    /// stability calculator's warnings; a drag table none of the drag calculator's (the tube fins' geometry warnings,
    /// which its pressure drag raises for each part whose drag is not overridden).
    pub drag_table: bool,
    pub stability_table: bool,
    /// The launcher is a rail: the guide geometry follows its buttons, a rod's its lugs (guide_geometry).
    pub rail_launcher: bool,
    /// The fin set desktop's RollControl extension turns, if the flight runs it: its fin row goes in the header.
    pub control_fin: Option<Id>,
}

/// DeploymentConfiguration.DeployEvent as the kernel's DEPLOY_* codes.
fn deploy_code(event: &str) -> Result<u32, String> {
    Ok(match event {
        "launch" => DEPLOY_LAUNCH,
        "ejection" => DEPLOY_EJECTION,
        "apogee" => DEPLOY_APOGEE,
        "altitude" => DEPLOY_ALTITUDE,
        "lowerstageseparation" => DEPLOY_LOWER_STAGE_SEPARATION,
        "never" => DEPLOY_NEVER,
        other => return Err(format!("unknown deploy event {other}")),
    })
}

/// BasicTumbleStepper's fin efficiency by fin count (the technical documentation); index 0 only offsets the table.
const TUMBLE_FIN_EFFICIENCY: [f64; 8] = [0.0, 0.5, 1.0, 1.41, 1.81, 1.73, 1.9, 1.85];

/// What BasicTumbleStepper.computeCD sums over the active instance map, copy by copy in its order: each fin set's
/// planform area times its fin efficiency over its fin count, and each body part's planform area.
fn tumble_areas(t: &mut Tree, instances: &Instances) -> (f64, f64) {
    let mut fins = 0.0;
    let mut body = 0.0;
    for (component, contexts) in instances {
        let component = *component;
        if !t.is_aerodynamic(component) {
            continue;
        }
        for _ in contexts {
            if t.is_fin_set(component) {
                let fin_count = t.fin(component).fin_count;
                let count = fin_count.min(TUMBLE_FIN_EFFICIENCY.len() - 1);
                fins += (t.fin_planform_area(component) * TUMBLE_FIN_EFFICIENCY[count])
                    / fin_count as f64;
            } else if t.is_symmetric(component) {
                body += t.planform_area(component);
            }
        }
    }
    (fins, body)
}

/// What BarrowmanStabilityCalculator.getDampingMultiplier caches of the configuration, over getActiveComponents in its
/// order: the body parts' summed length and planform area, their foremost front and aftmost end, and each fin set's
/// count (at most 4), one fin's area and its first copy's midchord.
struct Damping {
    length: f64,
    diameter: f64,
    fore_x: f64,
    aft_x: f64,
    fins: Vec<DampingFin>,
}

fn damping_geometry(
    t: &mut Tree,
    cfg: Cfg,
    geometry: &[(Id, PartGeometry)],
) -> Result<Damping, String> {
    let mut area = 0.0;
    let mut length = 0.0;
    let mut fore_x = f64::MAX;
    let mut aft_x = -f64::MAX;
    let mut fins = Vec::new();
    for c in t.get_active_components(cfg) {
        if t.is_symmetric(c) {
            area += t.planform_area(c);
            let l = t.get_length(c);
            length += l;
            let x = t.get_location_x(c);
            fore_x = jmin(fore_x, x);
            aft_x = jmax(aft_x, x + l);
        } else if t.is_fin_set(c) {
            let Some(PartGeometry::Fin(g)) =
                geometry.iter().find(|(id, _)| *id == c).map(|(_, g)| g)
            else {
                return Err(format!(
                    "fin set {} has no fin calculation",
                    t.nodes[c].b.name
                ));
            };
            let (mac_lead, mac_length) = (g.values.mac_lead, g.values.mac_length);
            fins.push(DampingFin {
                fins: t.fin(c).fin_count.min(4) as f64,
                planform_area: t.fin_planform_area(c),
                midchord_x: t.get_location_x(c) + (mac_lead + 0.5 * mac_length),
            });
        }
    }
    Ok(Damping {
        length,
        diameter: if length > 0.0 { area / length } else { 0.0 },
        fore_x,
        aft_x,
        fins,
    })
}

/// The calculators are built for every part, active or not (buildCalcMap over getAllComponents), before any is
/// evaluated; only active parts are evaluated and warn.
pub fn compile_aero(
    t: &mut Tree,
    ref_length: f64,
    models: &[&str],
    mach: f64,
) -> Result<CompiledAero, String> {
    compile_aero_with(t, ref_length, models, mach, false, None)
}

/// compile_aero, and with `with_motors` the model carries the motors, their stages and the configuration's structure,
/// for the kernel's flight reads; a flight's model (`flight`) is compiled in its stage set's configuration and lists
/// the warnings that configuration raises.
pub fn compile_aero_with(
    t: &mut Tree,
    ref_length: f64,
    models: &[&str],
    mach: f64,
    with_motors: bool,
    mut flight: Option<&mut FlightModelSetup>,
) -> Result<CompiledAero, String> {
    let mut geometry: Vec<(Id, PartGeometry)> = Vec::new();
    for c in t.iterate(t.rocket, true) {
        if t.is_aerodynamic(c) || t.is_assembly(c) {
            let g = part_geometry(t, c)?;
            geometry.push((c, g));
        }
    }
    let cfg = flight.as_ref().map_or(SELECTED, |f| f.cfg);
    let nozzles = nozzle_areas(t);
    let model_ids = models
        .iter()
        .map(|m| model_id(m))
        .collect::<Result<Vec<_>, _>>()?;
    let replaced = ModelSet::from_ids(&model_ids).unwrap_or_default();
    let pods = if replaced.replaces(Term::InlinePodBase) {
        InlinePodBases::new(t)
    } else {
        InlinePodBases::default()
    };
    // The calculation's warnings in flight, in the order one evaluation raises them; SUPERSONIC only above Mach 1.1.
    // Under a stability table only the drag calculator's are raised.
    let stability_table = flight.as_ref().is_some_and(|f| f.stability_table);
    let drag_table = flight.as_ref().is_some_and(|f| f.drag_table);
    let control_fin = flight.as_ref().and_then(|f| f.control_fin);
    let mut flight_aero: Vec<(Warning, bool)> = Vec::new();

    let mut parts: Vec<AeroPart> = Vec::new();
    let mut compiled_parts: Vec<CompiledPart> = Vec::new();
    let mut control_fin_row = NO_CONTROL_FIN;
    let mut bodies: Vec<BodyAero> = Vec::new();
    let mut body_components: Vec<Id> = Vec::new();
    let mut fins: Vec<FinAero> = Vec::new();
    let mut tube_fins: Vec<TubeFinAero> = Vec::new();
    let mut lugs: Vec<LugAero> = Vec::new();
    let mut buttons: Vec<ButtonAero> = Vec::new();
    let mut pool: Vec<f64> = Vec::new();
    let mut instances: Vec<AeroInstance> = Vec::new();
    let mut warnings = WarningSet::default();
    let mut active_parts: Vec<Id> = Vec::new();
    let mut component_count = 0u32;
    let active_instances = t.get_active_instances(cfg);
    for (component, contexts) in &active_instances {
        let component = *component;
        let Some(g) = geometry
            .iter()
            .find(|(c, _)| *c == component)
            .map(|(_, g)| g.clone())
        else {
            continue;
        };
        active_parts.push(component);
        let (kind, index) = match &g {
            PartGeometry::Body(values) => {
                let mut v = *values;
                body_drag_geometry(t, component, cfg, &pods, &mut v);
                let assembly = match pods.wake(t, component) {
                    Some((stage, _)) => stage,
                    None => t.get_assembly(component),
                };
                // An in-line pod's nozzles come after its stage's, as the flight sums them.
                let of = |a: Id| nozzles.iter().find(|(n, _)| *n == a).map(|(_, area)| *area);
                v.nozzle_area = of(assembly).unwrap_or(0.0);
                for (pod, _) in nozzles
                    .iter()
                    .filter(|(a, _)| pods.wake_stage(*a) == Some(assembly))
                {
                    v.nozzle_area += of(*pod).unwrap_or(0.0);
                }
                bodies.push(v);
                body_components.push(component);
                (KIND_BODY, bodies.len() - 1)
            }
            PartGeometry::Fin(f) => {
                let mut v = f.values;
                v.chord_offset = pool.len() as u32;
                fins.push(v);
                if Some(component) == control_fin {
                    control_fin_row = (fins.len() - 1) as u32;
                }
                pool.extend_from_slice(&f.chord_lengths);
                (KIND_FIN, fins.len() - 1)
            }
            PartGeometry::TubeFin(v, _) => {
                tube_fins.push(*v);
                (KIND_TUBE_FIN, tube_fins.len() - 1)
            }
            PartGeometry::Lug(v) => {
                lugs.push(*v);
                (KIND_LUG, lugs.len() - 1)
            }
            PartGeometry::Button(b) => {
                let mut v = b.values;
                v.position_offset = pool.len() as u32;
                buttons.push(v);
                pool.extend_from_slice(&b.positions);
                (KIND_BUTTON, buttons.len() - 1)
            }
            PartGeometry::Assembly => (KIND_ASSEMBLY, 0),
        };
        let part_index = parts.len();
        let instance_count = t.instance_count(component) as u32;
        let b = &t.nodes[component].b;
        let cd_overridden_here = b.cd_overridden;
        let override_cd = b.override_cd;
        let cd_body = b.cd_body;
        let roughness = if t.is_external(component) {
            b.roughness
        } else {
            0.0
        };
        parts.push(AeroPart {
            kind,
            index: index as u32,
            active_instances: contexts.len() as u32,
            instance_count,
            cd_overridden: u32::from(cd_overridden_here),
            cd_overridden_by_ancestor: u32::from(t.is_cd_overridden_by_ancestor(component)),
            override_cd,
            roughness,
            cd_body_mode: cd_body.mode,
            cd_body_includes_base: u32::from(cd_body.includes_base),
            cd_body_ratio: cd_body.ratio,
            cd_reference_radius: cd_body.reference_radius,
        });
        compiled_parts.push(CompiledPart {
            component,
            aerodynamic: !matches!(g, PartGeometry::Assembly),
        });
        if !matches!(
            g,
            PartGeometry::Body(_) | PartGeometry::Fin(_) | PartGeometry::TubeFin(..)
        ) {
            continue;
        }
        for context in contexts {
            match &g {
                PartGeometry::Fin(f) => {
                    warnings.add_all(&f.warnings);
                    if !stability_table {
                        for w in f.warnings.list() {
                            flight_aero.push((w.clone(), false));
                        }
                    }
                    let degenerate = f.values.fin_area < EPSILON || f.values.mac_span < EPSILON;
                    if !degenerate && f.parallel_fins {
                        warnings.add_unsourced("PARALLEL_FINS");
                        if !stability_table {
                            flight_aero.push((
                                Warning {
                                    key: "PARALLEL_FINS",
                                    sources: None,
                                },
                                false,
                            ));
                        }
                    }
                }
                PartGeometry::TubeFin(_, w) => {
                    warnings.add_all(w);
                    let raised = !stability_table
                        || (flight.is_some() && !drag_table && !cd_overridden(t, component));
                    if raised {
                        for w in w.list() {
                            flight_aero.push((w.clone(), false));
                        }
                    }
                }
                _ => {
                    if mach > 1.1 {
                        warnings.add_unsourced("SUPERSONIC");
                    }
                    if !stability_table {
                        flight_aero.push((
                            Warning {
                                key: "SUPERSONIC",
                                sources: None,
                            },
                            true,
                        ));
                    }
                }
            }
            let [rotation_xx, rotation_xy, rotation_xz] = context.transform.rotation_row_x();
            instances.push(AeroInstance {
                component: part_index as u32,
                kind,
                index: index as u32,
                instance_number: context.instance_number as u32,
                rotation_xx,
                rotation_xy,
                rotation_xz,
                translate_x: context.transform.get_translate().x,
                x_rotation: context.transform.get_x_rotation(),
            });
        }
        component_count += 1;
    }

    // The part-table index of a stage or pod set; NO_PART (u32::MAX, as a DataView writes -1) for none.
    let part_index = |c: Id| {
        compiled_parts
            .iter()
            .position(|p| p.component == c)
            .map_or(NO_PART, |p| p as u32)
    };
    for (i, &c) in body_components.iter().enumerate() {
        let assembly = match pods.wake(t, c) {
            Some((stage, _)) => stage,
            None => t.get_assembly(c),
        };
        bodies[i].assembly = part_index(assembly);
    }
    for (part, compiled) in parts.iter_mut().zip(&compiled_parts) {
        if part.kind == KIND_ASSEMBLY
            && let Some(stage) = pods.wake_stage(compiled.component)
        {
            part.index = part_index(stage).wrapping_add(1);
        }
    }
    let motors = if with_motors {
        Some(compile_motors(t, &mut pool, &part_index, cfg)?)
    } else {
        None
    };
    let mut recovery: Vec<RecoveryEntry> = Vec::new();
    let mut devices: Vec<Id> = Vec::new();
    let damping = if with_motors {
        Some(damping_geometry(t, cfg, &geometry)?)
    } else {
        None
    };
    let (tumble_fins, tumble_body) = if with_motors {
        tumble_areas(t, &active_instances)
    } else {
        (0.0, 0.0)
    };
    let active = t.get_active_components(cfg);
    if with_motors {
        for &c in &active {
            if !t.is_recovery_device(c) {
                continue;
            }
            let stage = t.get_stage(c);
            let of_stage: Vec<Id> = active
                .iter()
                .copied()
                .filter(|&d| t.is_recovery_device(d) && t.get_stage(d) == stage)
                .collect();
            let r = t.recovery(c).clone();
            let assembly = t.get_assembly(c);
            let id = match &flight {
                Some(f) => f
                    .recovery_ids
                    .iter()
                    .position(|&d| d == c)
                    .map_or(u32::MAX, |i| i as u32),
                None => devices.len() as u32,
            };
            let entry = RecoveryEntry {
                deploy_event: deploy_code(&r.deploy_event)?,
                assembly: part_index(assembly),
                stage: t.stage_number(c) as u32,
                instances: active_instances
                    .iter()
                    .find(|(id, _)| *id == c)
                    .map_or(0, |(_, v)| v.len() as u32),
                id,
                drogue: u32::from(r.drogue),
                stage_has_drogue: u32::from(deploying_devices(t, &of_stage).0),
                reserved: 0,
                deploy_delay: r.deploy_delay,
                deploy_altitude: r.deploy_altitude,
                cd: t.recovery_cd(c),
                area: t.recovery_area(c),
            };
            recovery.push(entry);
            devices.push(c);
        }
    }
    // checkGeometry's warnings in the configuration, then the calculation's, each listed once.
    let mut model_warnings: Vec<ModelWarning> = Vec::new();
    if let Some(f) = flight.as_mut() {
        let mut geometry_warnings = WarningSet::default();
        if !f.stability_table {
            let rocket = t.rocket;
            check_geometry(t, rocket, f.unit, &mut geometry_warnings, cfg)?;
        }
        for w in geometry_warnings.list() {
            model_warnings.push(ModelWarning {
                id: f.warnings.id(w) as u32,
                flags: WARNING_GEOMETRY,
            });
        }
        let mut seen: Vec<usize> = Vec::new();
        for (w, supersonic) in &flight_aero {
            let id = f.warnings.id(w);
            if seen.contains(&id) {
                continue;
            }
            seen.push(id);
            model_warnings.push(ModelWarning {
                id: id as u32,
                flags: if *supersonic { WARNING_SUPERSONIC } else { 0 },
            });
        }
    }
    let (drogue, main) = deploying_devices(t, &active);
    let active_stages = t.get_active_stages(cfg);
    let has_recovery = active_stages.iter().any(|&s| has_recovery_device(t, s));
    let (guide_flags, guide_overhang) = if let Some(f) = flight.as_ref() {
        guide_geometry(t, cfg, f.rail_launcher)
    } else {
        (0, 0.0)
    };
    let flags = (if has_recovery { MODEL_HAS_RECOVERY } else { 0 })
        | (if drogue && !main {
            MODEL_DROGUE_WITHOUT_MAIN
        } else {
            0
        })
        | guide_flags;
    let motor_tables = usize::from(motors.is_some());
    let size = size_of::<ModelHeader>()
        + model_ids.len() * size_of::<ModelEntry>()
        + parts.len() * size_of::<AeroPart>()
        + instances.len() * size_of::<AeroInstance>()
        + bodies.len() * size_of::<BodyAero>()
        + fins.len() * size_of::<FinAero>()
        + tube_fins.len() * size_of::<TubeFinAero>()
        + lugs.len() * size_of::<LugAero>()
        + buttons.len() * size_of::<ButtonAero>()
        + pool.len() * 8
        + motors.as_ref().map_or(0, |m| {
            m.stages.len() * size_of::<StageEntry>()
                + m.motors.len() * size_of::<MotorEntry>()
                + m.placements.len() * size_of::<MotorPlacement>()
                + motor_tables * size_of::<MassBody>()
        })
        + recovery.len() * size_of::<RecoveryEntry>()
        + damping.as_ref().map_or(0, |d| d.fins.len()) * size_of::<DampingFin>()
        + model_warnings.len() * size_of::<ModelWarning>();
    let length_aerodynamic = t.config_length_aerodynamic(cfg);
    let body_friction_correction = body_friction_correction(t, &active_parts);
    let top_stage = match active_stages.first() {
        Some(&s) => t.stage_number(s) as u32,
        None => NO_STAGE,
    };
    let launch_cg_x = if flight.is_some() {
        calculate_launch(t, cfg).cm.x
    } else {
        0.0
    };
    let header = ModelHeader {
        magic: MODEL_MAGIC,
        layout_version: LAYOUT_VERSION,
        component_count,
        stage_count: active_stages.len() as u32,
        reference_length: ref_length,
        reference_area: reference_area(ref_length),
        instance_count: instances.len() as u32,
        body_count: bodies.len() as u32,
        fin_count: fins.len() as u32,
        tube_fin_count: tube_fins.len() as u32,
        model_count: model_ids.len() as u32,
        perfect_finish: 0,
        part_count: parts.len() as u32,
        lug_count: lugs.len() as u32,
        button_count: buttons.len() as u32,
        pool_count: pool.len() as u32,
        length_aerodynamic,
        body_friction_correction,
        stage_entry_count: motors.as_ref().map_or(0, |m| m.stages.len() as u32),
        motor_count: motors.as_ref().map_or(0, |m| m.motors.len() as u32),
        placement_count: motors.as_ref().map_or(0, |m| m.placements.len() as u32),
        mass_body_count: motor_tables as u32,
        recovery_count: recovery.len() as u32,
        damping_fin_count: damping.as_ref().map_or(0, |d| d.fins.len() as u32),
        damping_length: damping.as_ref().map_or(0.0, |d| d.length),
        damping_diameter: damping.as_ref().map_or(0.0, |d| d.diameter),
        damping_fore_x: damping.as_ref().map_or(0.0, |d| d.fore_x),
        damping_aft_x: damping.as_ref().map_or(0.0, |d| d.aft_x),
        tumble_fin_area: tumble_fins,
        tumble_body_area: tumble_body,
        stage_set_count: flight.as_ref().map_or(0, |f| f.stage_set_count),
        warning_count: model_warnings.len() as u32,
        launch_cg_x,
        flags,
        top_stage,
        guide_overhang,
        control_fin_row,
        fully_turbulent: u32::from(t.fully_turbulent),
    };
    let mut model = vec![0u8; size];
    let mut at = 0;
    put(&mut model, &mut at, header);
    for id in model_ids {
        put(&mut model, &mut at, ModelEntry { id, reserved: 0 });
    }
    for v in parts {
        put(&mut model, &mut at, v);
    }
    for v in instances {
        put(&mut model, &mut at, v);
    }
    for v in bodies {
        put(&mut model, &mut at, v);
    }
    for v in fins {
        put(&mut model, &mut at, v);
    }
    for v in tube_fins {
        put(&mut model, &mut at, v);
    }
    for v in lugs {
        put(&mut model, &mut at, v);
    }
    for v in buttons {
        put(&mut model, &mut at, v);
    }
    for v in pool {
        put(&mut model, &mut at, v);
    }
    if let Some(m) = &motors {
        for v in &m.stages {
            put(&mut model, &mut at, *v);
        }
        for v in &m.motors {
            put(&mut model, &mut at, *v);
        }
        for v in &m.placements {
            put(&mut model, &mut at, *v);
        }
        put(&mut model, &mut at, m.structure);
    }
    for v in recovery {
        put(&mut model, &mut at, v);
    }
    if let Some(d) = &damping {
        for v in &d.fins {
            put(&mut model, &mut at, *v);
        }
    }
    for v in model_warnings {
        put(&mut model, &mut at, v);
    }
    Ok(CompiledAero {
        model,
        parts: compiled_parts,
        has_nozzle: !nozzles.is_empty(),
        warnings,
        motors,
        recovery: devices,
    })
}

fn put<T: Copy>(out: &mut [u8], at: &mut usize, value: T) {
    write_at(out, *at, value);
    *at += size_of::<T>();
}
