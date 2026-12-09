//! OpenRocket's LaunchLug and RailButton (rocketcomponent/*.java): axial spread, volume and material, and the angle and
//! stand-off that place them off the axis (which inertia sees).
use super::math::{Coord, clamp, equals, jmax, jmin, jpow, pow2};
use super::tree::{AERODYNAMIC_CHANGE, AxialMethod, BOTH_CHANGE, Id, Kind, Material, Tree};
use core::f64::consts::PI;

/// The angle setters clamp to [-pi, pi] and ignore a change within MathUtil.equals.
fn clamp_angle(current: f64, requested: f64) -> Option<f64> {
    let clamped = clamp(requested, -PI, PI);
    if equals(current, clamped) {
        None
    } else {
        Some(clamped)
    }
}

#[derive(Clone, Debug)]
pub struct LugData {
    pub radius: f64,
    pub thickness: f64,
    pub instance_count: usize,
    pub instance_separation: f64,
    pub angle_offset_rad: f64,
    pub radial_offset: f64,
}

#[derive(Clone, Debug)]
pub struct ButtonData {
    pub outer_diameter: f64,
    pub inner_diameter: f64,
    pub total_height: f64,
    pub flange_height: f64,
    pub base_height: f64,
    pub screw_height: f64,
    pub instance_count: usize,
    pub instance_separation: f64,
    pub angle_offset_rad: f64,
    pub radial_distance: f64,
    /// mmrocket-sim's carrier flag: false for a button that only carries a protuberance's drag, which guides nothing.
    pub launch_guide: bool,
}

/// Java's `2.0f / 3`: a float quotient, widened to double.
const TWO_THIRDS_FLOAT: f64 = (2.0f32 / 3.0f32) as f64;

impl Tree {
    pub fn lug(&self, id: Id) -> &LugData {
        match &self.nodes[id].k {
            Kind::Lug(l) => l,
            _ => panic!("not a LaunchLug"),
        }
    }

    pub fn lug_mut(&mut self, id: Id) -> &mut LugData {
        match &mut self.nodes[id].k {
            Kind::Lug(l) => l,
            _ => panic!("not a LaunchLug"),
        }
    }

    pub fn button(&self, id: Id) -> &ButtonData {
        match &self.nodes[id].k {
            Kind::Button(b) => b,
            _ => panic!("not a RailButton"),
        }
    }

    pub fn button_mut(&mut self, id: Id) -> &mut ButtonData {
        match &mut self.nodes[id].k {
            Kind::Button(b) => b,
            _ => panic!("not a RailButton"),
        }
    }

    // ---- LaunchLug ----

    pub fn new_launch_lug(&mut self) -> Id {
        let data = LugData {
            radius: 0.01 / 2.0,
            thickness: 0.001,
            instance_count: 1,
            instance_separation: 0.0,
            angle_offset_rad: PI,
            radial_offset: 0.0,
        };
        let id = self.alloc(Kind::Lug(Box::new(data)), AxialMethod::Middle);
        self.nodes[id].b.length = 0.03;
        let sep = self.nodes[id].b.length * 2.0;
        self.set_lug_instance_separation(id, sep);
        id
    }

    pub fn set_lug_angle_offset(&mut self, id: Id, angle: f64) {
        let Some(next) = clamp_angle(self.lug(id).angle_offset_rad, angle) else {
            return;
        };
        self.lug_mut(id).angle_offset_rad = next;
        self.fire(id, BOTH_CHANGE);
    }

    /// LaunchLug.componentChanged: the stand-off is the body's larger radius over the lug's span, plus its own.
    pub fn lug_standoff(&mut self, id: Id) {
        let mut body = self.parent(id);
        while let Some(b) = body {
            if self.is_symmetric(b) {
                break;
            }
            body = self.parent(b);
        }
        let parent_radius = match body {
            None => 0.0,
            Some(s) => {
                let mut x1 = self.to_relative_x(id, 0.0, s);
                let length = self.nodes[id].b.length;
                let mut x2 = self.to_relative_x(id, length, s);
                let sl = self.get_length(s);
                x1 = clamp(x1, 0.0, sl);
                let sl = self.get_length(s);
                x2 = clamp(x2, 0.0, sl);
                let a = self.get_radius_at(s, x1);
                let b = self.get_radius_at(s, x2);
                jmax(a, b)
            }
        };
        let l = self.lug_mut(id);
        l.radial_offset = parent_radius + l.radius;
    }

    pub fn set_lug_outer_radius(&mut self, id: Id, radius: f64) {
        if equals(self.lug(id).radius, radius) {
            return;
        }
        let l = self.lug_mut(id);
        l.radius = radius;
        l.thickness = jmin(l.thickness, l.radius);
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_lug_thickness(&mut self, id: Id, thickness: f64) {
        if equals(self.lug(id).thickness, thickness) {
            return;
        }
        let l = self.lug_mut(id);
        l.thickness = clamp(thickness, 0.0, l.radius);
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_lug_length(&mut self, id: Id, length: f64) {
        if equals(self.nodes[id].b.length, length) {
            return;
        }
        self.nodes[id].b.length = length;
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_lug_instance_separation(&mut self, id: Id, separation: f64) {
        if equals(self.lug(id).instance_separation, separation) {
            return;
        }
        self.lug_mut(id).instance_separation = separation;
        self.fire(id, AERODYNAMIC_CHANGE);
    }

    pub fn set_lug_instance_count(&mut self, id: Id, n: usize) {
        if n == self.lug(id).instance_count || n == 0 {
            return;
        }
        self.lug_mut(id).instance_count = n;
        self.fire(id, BOTH_CHANGE);
    }

    pub fn lug_instance_offsets(&mut self, id: Id) -> Vec<Coord> {
        let l = self.lug(id);
        let y = super::crmath::cos(l.angle_offset_rad) * l.radial_offset;
        let z = super::crmath::sin(l.angle_offset_rad) * l.radial_offset;
        (0..l.instance_count)
            .map(|i| Coord::new(i as f64 * l.instance_separation, y, z, 0.0))
            .collect()
    }

    fn lug_inner_radius(&self, id: Id) -> f64 {
        let l = self.lug(id);
        l.radius - l.thickness
    }

    pub fn lug_long_unit_inertia(&mut self, id: Id) -> f64 {
        let or = self.lug(id).radius;
        let ir = self.lug_inner_radius(id);
        let length = self.get_length(id);
        (3.0 * (pow2(or) + pow2(ir)) + pow2(length)) / 12.0
    }

    pub fn lug_rot_unit_inertia(&mut self, id: Id) -> f64 {
        let ir = self.lug_inner_radius(id);
        let or = self.lug(id).radius;
        (pow2(ir) + pow2(or)) / 2.0
    }

    pub fn lug_volume(&mut self, id: Id) -> f64 {
        let length = self.nodes[id].b.length;
        let l = self.lug(id);
        length * PI * (pow2(l.radius) - pow2(l.radius - l.thickness)) * l.instance_count as f64
    }

    /// The parent's radius is read at the lug's axial offset value, as OpenRocket does.
    pub fn lug_cg(&mut self, id: Id) -> Coord {
        let parent_radius = match self.parent(id) {
            Some(p) if self.is_symmetric(p) => {
                let x = self.nodes[id].b.axial_offset;
                self.get_radius_at(p, x)
            }
            _ => 0.0,
        };
        let length = self.nodes[id].b.length;
        let l = self.lug(id).clone();
        let cmx = length / 2.0 + (l.instance_separation * (l.instance_count as f64 - 1.0)) / 2.0;
        let cmy = super::crmath::cos(l.angle_offset_rad) * (parent_radius + l.radius);
        let cmz = super::crmath::sin(l.angle_offset_rad) * (parent_radius + l.radius);
        let m = self.get_component_mass(id);
        Coord::new(cmx, cmy, cmz, m)
    }

    // ---- RailButton ----

    pub fn new_rail_button(&mut self) -> Id {
        let data = ButtonData {
            outer_diameter: 0.0097,
            inner_diameter: 0.008,
            total_height: 0.0097,
            flange_height: 0.002,
            base_height: 0.0,
            screw_height: 0.0,
            instance_count: 1,
            instance_separation: 0.0,
            angle_offset_rad: PI,
            radial_distance: 0.0,
            launch_guide: true,
        };
        let id = self.alloc(Kind::Button(Box::new(data)), AxialMethod::Middle);
        self.set_button_base_height(id, 0.002);
        let sep = self.button(id).outer_diameter * 6.0;
        self.set_button_instance_separation(id, sep);
        self.set_material(id, Material::delrin());
        id
    }

    pub fn set_button_angle_offset(&mut self, id: Id, angle: f64) {
        let Some(next) = clamp_angle(self.button(id).angle_offset_rad, angle) else {
            return;
        };
        self.button_mut(id).angle_offset_rad = next;
        self.fire(id, AERODYNAMIC_CHANGE);
    }

    /// RailButton.componentChanged: the stand-off is the outer radius of the nearest body tube above it.
    pub fn button_standoff(&mut self, id: Id) {
        let mut parent_radius = 0.0;
        let mut body = self.parent(id);
        while let Some(b) = body {
            if self.is_body_tube(b) {
                parent_radius = self.tube_outer_radius(b);
                break;
            }
            body = self.parent(b);
        }
        self.button_mut(id).radial_distance = parent_radius;
    }

    /// The button's box spans its diameter along the axis.
    pub fn button_box_x(&self, id: Id) -> (f64, f64) {
        let r = self.button(id).outer_diameter / 2.0;
        (jmin(jmin(0.0, r), -r), jmax(jmax(0.0, r), -r))
    }

    fn button_inner_height(&self, id: Id) -> f64 {
        let b = self.button(id);
        b.total_height - b.flange_height - b.base_height
    }

    pub fn set_button_base_height(&mut self, id: Id, h: f64) {
        let b = self.button_mut(id);
        b.base_height = jmax(h, 0.0);
        b.base_height = jmin(b.base_height, b.total_height - b.flange_height);
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_button_flange_height(&mut self, id: Id, h: f64) {
        let b = self.button_mut(id);
        b.flange_height = jmax(h, 0.0);
        b.flange_height = jmin(b.flange_height, b.total_height - b.base_height);
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_button_total_height(&mut self, id: Id, h: f64) {
        let b = self.button_mut(id);
        b.total_height = jmax(h, b.base_height + b.flange_height);
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_button_screw_height(&mut self, id: Id, h: f64) {
        self.button_mut(id).screw_height = jmax(h, 0.0);
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_button_inner_diameter(&mut self, id: Id, d: f64) {
        let b = self.button_mut(id);
        b.inner_diameter = jmin(d, b.outer_diameter);
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_button_outer_diameter(&mut self, id: Id, d: f64) {
        self.button_mut(id).outer_diameter = d;
        let inner = self.button(id).inner_diameter;
        self.set_button_inner_diameter(id, inner);
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_button_instance_separation(&mut self, id: Id, separation: f64) {
        if equals(self.button(id).instance_separation, separation) {
            return;
        }
        self.button_mut(id).instance_separation = separation;
        self.fire(id, AERODYNAMIC_CHANGE);
    }

    pub fn set_button_instance_count(&mut self, id: Id, n: usize) {
        if n == self.button(id).instance_count || n == 0 {
            return;
        }
        self.button_mut(id).instance_count = n;
        self.fire(id, BOTH_CHANGE);
    }

    pub fn button_instance_offsets(&mut self, id: Id) -> Vec<Coord> {
        let b = self.button(id);
        let y = super::crmath::cos(b.angle_offset_rad) * b.radial_distance;
        let z = super::crmath::sin(b.angle_offset_rad) * b.radial_distance;
        (0..b.instance_count)
            .map(|i| Coord::new(i as f64 * b.instance_separation, y, z, 0.0))
            .collect()
    }

    pub fn button_volume(&mut self, id: Id) -> f64 {
        let inner_height = self.button_inner_height(id);
        let b = self.button(id);
        let vol_outer = PI * jpow(b.outer_diameter / 2.0, 2.0) * b.flange_height;
        let vol_inner = PI * jpow(b.inner_diameter / 2.0, 2.0) * inner_height;
        let vol_standoff = PI * jpow(b.outer_diameter / 2.0, 2.0) * b.base_height;
        let vol_screw = TWO_THIRDS_FLOAT * PI * pow2(b.outer_diameter / 2.0) * b.screw_height;
        let vol_instance = vol_outer + vol_inner + vol_standoff + vol_screw;
        vol_instance * b.instance_count as f64
    }

    /// The CG height above the body comes from the stacked base, inner, flange and screw volumes.
    pub fn button_cg(&mut self, id: Id) -> Coord {
        let inner_height = self.button_inner_height(id);
        let b = self.button(id).clone();
        let mass_base = jpow(b.outer_diameter / 2.0, 2.0) * b.base_height;
        let mass_inner = jpow(b.inner_diameter / 2.0, 2.0) * inner_height;
        let mass_flange = jpow(b.outer_diameter / 2.0, 2.0) * b.flange_height;
        let mass_screw = TWO_THIRDS_FLOAT * pow2(b.outer_diameter / 2.0) * b.screw_height;
        let total_mass = mass_flange + mass_inner + mass_base + mass_screw;
        let base_cm = b.base_height / 2.0;
        let inner_cm = b.base_height + inner_height / 2.0;
        let flange_cm = b.total_height - b.flange_height / 2.0;
        let screw_cm = b.total_height + (4.0 * b.screw_height) / (3.0 * PI);
        let height_cm = (mass_base * base_cm
            + mass_inner * inner_cm
            + mass_flange * flange_cm
            + mass_screw * screw_cm)
            / total_mass;
        let parent_radius = match self.parent(id) {
            Some(p) if self.is_symmetric(p) => {
                let x = self.nodes[id].b.axial_offset;
                self.get_radius_at(p, x)
            }
            _ => 0.0,
        };
        if height_cm > b.total_height + b.screw_height {
            panic!(
                " bug found while computing the CG of a RailButton: {}\n height of CG: {height_cm}",
                self.nodes[id].b.name
            );
        }
        let cmx = (b.instance_separation * (b.instance_count as f64 - 1.0)) / 2.0;
        let cmy = super::crmath::cos(b.angle_offset_rad) * (parent_radius + height_cm);
        let cmz = super::crmath::sin(b.angle_offset_rad) * (parent_radius + height_cm);
        let m = self.get_component_mass(id);
        Coord::new(cmx, cmy, cmz, m)
    }
}
