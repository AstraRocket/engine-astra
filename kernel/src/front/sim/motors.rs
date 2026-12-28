//! The compile step for the motors: what a flight reads of each loaded motor once (its curve, its mount's placements
//! and nozzles, its ignition setup), the stages the ignition rules read, and the launch configuration's structure,
//! written into the model buffer after the pool (crate::layout: StageEntry, MotorEntry, MotorPlacement, MassBody).
//! Everything that moves with time is the kernel's (crate::sim::motor).
use crate::front::mass_calc::{active_motor_mounts, calculate_structure};
use crate::front::math::{Coord, pow2};
use crate::front::tree::{Cfg, Id, SELECTED, Tree};
use crate::layout::{
    IGNITION_AUTOMATIC, IGNITION_BURNOUT, IGNITION_EJECTION_CHARGE, IGNITION_LAUNCH,
    IGNITION_NEVER, MassBody, MotorEntry, MotorPlacement, NO_PART, NO_STAGE,
    SEPARATION_ALTITUDE_ASCENDING, SEPARATION_ALTITUDE_DESCENDING, SEPARATION_APOGEE,
    SEPARATION_BURNOUT, SEPARATION_EJECTION, SEPARATION_IGNITION, SEPARATION_LAUNCH,
    SEPARATION_NEVER, SEPARATION_UPPER_IGNITION, StageEntry,
};

/// The factory's ignition event keys as the kernel's IGNITION_* codes.
fn ignition_code(event: &str) -> Result<u32, String> {
    Ok(match event {
        "automatic" => IGNITION_AUTOMATIC,
        "launch" => IGNITION_LAUNCH,
        "ejectioncharge" => IGNITION_EJECTION_CHARGE,
        "burnout" => IGNITION_BURNOUT,
        "never" => IGNITION_NEVER,
        other => return Err(format!("unknown ignition event {other}")),
    })
}

/// The factory's separation event keys as the kernel's SEPARATION_* codes.
pub fn separation_code(event: &str) -> Result<u32, String> {
    Ok(match event {
        "launch" => SEPARATION_LAUNCH,
        "ignition" => SEPARATION_IGNITION,
        "burnout" => SEPARATION_BURNOUT,
        "ejection" => SEPARATION_EJECTION,
        "upperignition" => SEPARATION_UPPER_IGNITION,
        "altitudeascending" => SEPARATION_ALTITUDE_ASCENDING,
        "apogee" => SEPARATION_APOGEE,
        "altitudedescending" => SEPARATION_ALTITUDE_DESCENDING,
        "never" => SEPARATION_NEVER,
        other => return Err(format!("unknown separation event {other}")),
    })
}

/// One compiled motor's mount and designation, in the model's motor order.
#[derive(Clone, Debug)]
pub struct CompiledMotor {
    pub mount: Id,
    pub designation: String,
    /// The motor's first row among the placements.
    pub placement_offset: usize,
    pub placement_count: usize,
}

#[derive(Clone, Debug)]
pub struct CompiledMotors {
    pub stages: Vec<StageEntry>,
    pub motors: Vec<MotorEntry>,
    pub placements: Vec<MotorPlacement>,
    pub structure: MassBody,
    pub compiled: Vec<CompiledMotor>,
}

/// AxialStage.getUpperStage: the stage above a core stage, or the stage a parallel stage hangs from.
fn upper_stage(t: &mut Tree, stage: Id) -> u32 {
    let Some(parent) = t.parent(stage) else {
        return NO_STAGE;
    };
    if parent == t.rocket {
        let index = t.index_in_parent(stage).unwrap_or(0);
        if index == 0 {
            return NO_STAGE;
        }
        let above = t.children(parent)[index - 1];
        return if t.is_stage(above) {
            t.stage_number(above) as u32
        } else {
            NO_STAGE
        };
    }
    let s = t.get_stage(parent);
    t.stage_number(s) as u32
}

/// MotorClusterState.motorCount: getComponentLocations, every copy of the part under every copy of its parents.
fn component_location_count(t: &mut Tree, c: Id) -> u32 {
    let mut count = 1usize;
    let mut p = Some(c);
    while let Some(id) = p {
        count *= t.instance_locations(id).len();
        p = t.parent(id);
    }
    count as u32
}

/// The motors of the selected configuration in FlightConfiguration.getAllMotors order, their samples and per-copy
/// figures appended to `pool`, placed and weighed in `cfg`: the selected one, or a stage set a separation leaves, where
/// a motor whose stage is gone has no copies and no assembly (NO_PART). `assembly_index` gives a stage's or pod set's
/// row in the model's part table.
pub fn compile_motors(
    t: &mut Tree,
    pool: &mut Vec<f64>,
    assembly_index: &dyn Fn(Id) -> u32,
    cfg: Cfg,
) -> Result<CompiledMotors, String> {
    let mut stages = Vec::new();
    for (i, s) in t.get_stages().into_iter().enumerate() {
        if t.stage_number(s) as usize != i {
            return Err(format!(
                "stage {} is numbered out of tree order",
                t.nodes[s].b.name
            ));
        }
        let core = t.parent(s) == Some(t.rocket);
        let active = t.is_stage_active(cfg, i as i32);
        let upper = upper_stage(t, s);
        let d = t.stage_data(s);
        stages.push(StageEntry {
            core: u32::from(core),
            active: u32::from(active),
            upper,
            separation_event: separation_code(&d.separation_event)?,
            separation_delay: d.separation_delay,
            separation_altitude: d.separation_altitude,
        });
    }
    let instances = t.get_active_instances(cfg);
    let mut motors = Vec::new();
    let mut placements = Vec::new();
    let mut compiled = Vec::new();
    for mount in active_motor_mounts(t, SELECTED) {
        let motor_config = t
            .motor_config(mount)
            .cloned()
            .ok_or("active mount motor configuration")?;
        let motor = motor_config.motor.clone().ok_or("active mount motor")?;
        let curve_offset = pool.len() as u32;
        pool.extend_from_slice(&motor.time);
        pool.extend_from_slice(&motor.thrust);
        pool.extend(motor.cg.iter().map(|c| c.x));
        pool.extend(motor.cg.iter().map(|c| c.w));
        let radial_offset = pool.len() as u32;
        for o in t.instance_offsets(mount) {
            pool.push(o.y * o.y + o.z * o.z);
        }
        let contexts = instances
            .iter()
            .find(|(c, _)| *c == mount)
            .map(|(_, v)| v.clone())
            .unwrap_or_default();
        let placement_offset = placements.len();
        for context in &contexts {
            if context.instance_number != 0 {
                continue;
            }
            let [[r00, r01, r02], [r10, r11, r12], [r20, r21, r22]] =
                *context.parent_transform.matrix();
            let tr = context.parent_transform.get_translate();
            placements.push(MotorPlacement {
                r00,
                r01,
                r02,
                r10,
                r11,
                r12,
                r20,
                r21,
                r22,
                tx: tr.x,
                ty: tr.y,
                tz: tr.z,
            });
        }
        // computeJetDampingCoefficient: InstanceContext.getLocation's x, then the mount's length and overhang.
        let nozzle_offset = pool.len() as u32;
        for context in &contexts {
            let x = context.transform.transform(&Coord::ZERO).x;
            let length = t.get_length(mount);
            pool.push(x + length + t.motor_overhang(mount));
        }
        let radius = motor.diameter / 2.0;
        let active = t.is_component_active(cfg, mount);
        let assembly = if active {
            let a = t.get_assembly(mount);
            assembly_index(a)
        } else {
            NO_PART
        };
        let stage = t.stage_number(mount) as u32;
        let motor_count = component_location_count(t, mount);
        let instance_count = t.instance_count(mount) as u32;
        let mount_x = t.get_position(mount).x;
        let length = t.get_length(mount);
        motors.push(MotorEntry {
            point_count: motor.time.len() as u32,
            curve_offset,
            ignition_event: ignition_code(&motor_config.ignition_event)?,
            stage,
            motor_count,
            instance_count,
            radial_offset,
            placement_offset: placement_offset as u32,
            placement_count: (placements.len() - placement_offset) as u32,
            nozzle_offset,
            nozzle_count: contexts.len() as u32,
            assembly,
            ignition_delay: motor_config.ignition_delay,
            ejection_delay: motor_config.ejection_delay,
            nozzle_exit_diameter: motor_config.nozzle_exit_diameter,
            nozzle_throat_diameter: motor_config.nozzle_throat_diameter,
            mount_x,
            // MotorConfiguration.getX: the motor's front, from the mount's front.
            motor_x: length - motor.length + t.motor_overhang(mount),
            // Inertia.filledCylinderRotational and filledCylinderLongitudinal of the motor's size.
            unit_rotational_inertia: pow2(radius) / 2.0,
            unit_longitudinal_inertia: (3.0 * pow2(radius) + pow2(motor.length)) / 12.0,
        });
        compiled.push(CompiledMotor {
            mount,
            designation: motor.designation.clone(),
            placement_offset,
            placement_count: placements.len() - placement_offset,
        });
    }
    let s = calculate_structure(t, cfg);
    Ok(CompiledMotors {
        stages,
        motors,
        placements,
        structure: MassBody {
            x: s.cm.x,
            y: s.cm.y,
            z: s.cm.z,
            mass: s.cm.w,
            ixx: s.ixx,
            iyy: s.iyy,
            izz: s.izz,
        },
        compiled,
    })
}
