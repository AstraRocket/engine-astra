//! OpenRocket's ring assemblies (rocketcomponent/PodSet.java, ParallelStage.java) and the radius methods that place
//! them off their parent's axis (position/RadiusMethod.java). Their copies all sit at the assembly's own axial station,
//! spread round the parent at the assembly's radius and angles.
use super::math::{Coord, jmax, reduce_pi};
use super::tree::{AxialMethod, BOTH_CHANGE, Id, Kind, StageData, Tree};
use core::f64::consts::PI;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RadiusMethod {
    Coaxial,
    Free,
    Relative,
    Surface,
}

impl RadiusMethod {
    pub fn from_key(k: &str) -> Option<RadiusMethod> {
        Some(match k {
            "coaxial" => RadiusMethod::Coaxial,
            "free" => RadiusMethod::Free,
            "relative" => RadiusMethod::Relative,
            "surface" => RadiusMethod::Surface,
            _ => return None,
        })
    }

    /// RadiusMethod.clampToZero: only FREE and RELATIVE keep an offset.
    fn clamp_to_zero(self) -> bool {
        matches!(self, RadiusMethod::Coaxial | RadiusMethod::Surface)
    }
}

/// The state PodSet and ParallelStage share, as RingInstanceable and RadiusPositionable.
#[derive(Clone, Debug)]
pub struct RingAssembly {
    pub instance_count: usize,
    pub radius_method: RadiusMethod,
    pub radius_offset: f64,
    pub angle_separation: f64,
    pub angle_offset: f64,
}

impl RingAssembly {
    fn new() -> RingAssembly {
        RingAssembly {
            instance_count: 2,
            radius_method: RadiusMethod::Relative,
            radius_offset: 0.0,
            angle_separation: PI,
            angle_offset: 0.0,
        }
    }
}

impl Tree {
    fn ring_asm(&self, id: Id) -> &RingAssembly {
        match &self.nodes[id].k {
            Kind::Pod(r) | Kind::Parallel(_, r) => r,
            _ => panic!("not a ring assembly"),
        }
    }

    fn ring_asm_mut(&mut self, id: Id) -> &mut RingAssembly {
        match &mut self.nodes[id].k {
            Kind::Pod(r) | Kind::Parallel(_, r) => r,
            _ => panic!("not a ring assembly"),
        }
    }

    pub fn new_stage(&mut self) -> Id {
        self.alloc(Kind::Stage(stage_data()), AxialMethod::After)
    }

    pub fn new_pod_set(&mut self) -> Id {
        self.alloc(Kind::Pod(RingAssembly::new()), AxialMethod::Bottom)
    }

    pub fn new_parallel_stage(&mut self) -> Id {
        let mut r = RingAssembly::new();
        r.angle_separation = (PI * 2.0) / 2.0;
        let id = self.alloc(Kind::Parallel(stage_data(), r), AxialMethod::After);
        self.nodes[id].b.axial_method = AxialMethod::Bottom;
        id
    }

    /// RadiusMethod.getRadius.
    pub fn radius_of(&mut self, m: RadiusMethod, parent: Option<Id>, c: Id, offset: f64) -> f64 {
        match m {
            RadiusMethod::Coaxial => 0.0,
            RadiusMethod::Free => offset,
            RadiusMethod::Relative | RadiusMethod::Surface => {
                let mut radius = if m == RadiusMethod::Relative {
                    offset
                } else {
                    0.0
                };
                if let Some(p) = parent
                    && self.is_body_tube(p)
                {
                    radius += self.tube_outer_radius(p);
                }
                if let Some(b) = self.bounding_radius(c) {
                    radius += b;
                }
                radius
            }
        }
    }

    /// RadiusMethod.getAsOffset.
    fn as_offset_of(&mut self, m: RadiusMethod, parent: Option<Id>, c: Id, radius: f64) -> f64 {
        match m {
            RadiusMethod::Coaxial | RadiusMethod::Surface => 0.0,
            RadiusMethod::Free => radius,
            RadiusMethod::Relative => {
                let mut offset = radius;
                if let Some(p) = parent
                    && self.is_body_tube(p)
                {
                    offset -= self.tube_outer_radius(p);
                }
                if let Some(b) = self.bounding_radius(c) {
                    offset -= b;
                }
                offset
            }
        }
    }

    /// ComponentAssembly.getBoundingRadius: the widest body tube or transition directly inside.
    pub fn assembly_bounding_radius(&mut self, id: Id) -> f64 {
        let mut outer_radius = 0.0;
        for comp in self.children(id) {
            let mut this_radius = 0.0;
            if self.is_body_tube(comp) {
                this_radius = self.tube_outer_radius(comp);
            } else if self.is_transition(comp) {
                let fore = self.get_fore_radius(comp);
                let aft = self.get_aft_radius(comp);
                this_radius = jmax(fore, aft);
            }
            outer_radius = jmax(outer_radius, this_radius);
        }
        outer_radius
    }

    /// getInstanceAngles: the base angle, then equal steps.
    pub fn ring_assembly_angles(&mut self, id: Id) -> Vec<f64> {
        let a = self.ring_asm(id);
        (0..a.instance_count)
            .map(|i| a.angle_offset + a.angle_separation * i as f64)
            .collect()
    }

    /// getInstanceOffsets: every copy at the assembly's station, at its radius and angle.
    pub fn ring_assembly_offsets(&mut self, id: Id) -> Vec<Coord> {
        let (method, offset) = (
            self.ring_asm(id).radius_method,
            self.ring_asm(id).radius_offset,
        );
        let parent = self.parent(id);
        let radius = self.radius_of(method, parent, id, offset);
        let angles = self.ring_assembly_angles(id);
        let n = self.ring_asm(id).instance_count;
        (0..n)
            .map(|i| {
                Coord::new(
                    0.0,
                    radius * super::crmath::cos(angles[i]),
                    radius * super::crmath::sin(angles[i]),
                    0.0,
                )
            })
            .collect()
    }

    pub fn set_assembly_instance_count(&mut self, id: Id, n: usize) {
        if n < 1 {
            return;
        }
        let a = self.ring_asm_mut(id);
        a.instance_count = n;
        a.angle_separation = (PI * 2.0) / a.instance_count as f64;
        self.fire(id, BOTH_CHANGE);
    }

    /// PodSet keeps the angle as given; ParallelStage reduces it into [-pi, pi].
    pub fn set_assembly_angle_offset(&mut self, id: Id, angle: f64) {
        let angle = if self.is_parallel(id) {
            reduce_pi(angle)
        } else {
            angle
        };
        self.ring_asm_mut(id).angle_offset = angle;
        self.fire(id, BOTH_CHANGE);
    }

    /// ParallelStage.setAngleMethod: only the event.
    pub fn set_angle_method(&mut self, id: Id) {
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_radius_offset(&mut self, id: Id, r: f64) {
        if r == self.ring_asm(id).radius_offset {
            return;
        }
        let a = self.ring_asm_mut(id);
        a.radius_offset = if a.radius_method.clamp_to_zero() {
            0.0
        } else {
            r
        };
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_radius_method(&mut self, id: Id, m: RadiusMethod) {
        if m == self.ring_asm(id).radius_method {
            return;
        }
        let (method, offset) = (
            self.ring_asm(id).radius_method,
            self.ring_asm(id).radius_offset,
        );
        let parent = self.parent(id);
        let radius = self.radius_of(method, parent, id, offset);
        self.set_radius(id, m, radius);
    }

    /// PodSet.setRadius clamps by the method it is leaving; ParallelStage.setRadius by the one requested.
    fn set_radius(&mut self, id: Id, m: RadiusMethod, request_radius: f64) {
        let mut new_radius = request_radius;
        let clamp_by = if self.is_parallel(id) {
            m
        } else {
            self.ring_asm(id).radius_method
        };
        if clamp_by.clamp_to_zero() {
            new_radius = 0.0;
        }
        self.ring_asm_mut(id).radius_method = m;
        let parent = self.parent(id);
        let offset = self.as_offset_of(m, parent, id, new_radius);
        self.ring_asm_mut(id).radius_offset = offset;
        self.fire(id, BOTH_CHANGE);
    }
}

fn stage_data() -> StageData {
    StageData {
        stage_number: 0,
        nozzle_exit_diameter: 0.0,
        nozzle_off: false,
        separation_event: "ejection".into(),
        separation_delay: 0.0,
        separation_altitude: 200.0,
    }
}
