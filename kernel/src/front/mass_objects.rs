//! OpenRocket's MassObject family (rocketcomponent/MassObject, MassComponent, RecoveryDevice, Parachute, Streamer,
//! ShockCord). An automatic radius keeps the packed volume and stretches the length to match, but only when getRadius()
//! runs: getLength() divides by whatever radius was last stored, so the order of reads is part of the result.
use super::math::{Coord, equals, jmax, jmin, jpow, mmax, mmin, pow2, reduce_pi};
use super::tree::{
    AERODYNAMIC_CHANGE, AxialMethod, BOTH_CHANGE, Id, Kind, MASS_CHANGE, Material, MaterialType,
    Tree,
};
use core::f64::consts::PI;

/// Parachute.DEFAULT_CD, every recovery device's starting Cd.
const DEFAULT_CD: f64 = 0.8;
/// ShockCord.AUTO_CORD_LENGTH_RATIO.
const AUTO_CORD_LENGTH_RATIO: f64 = 3.0;
/// Parachute.AUTO_LINE_LENGTH_RATIO.
const AUTO_LINE_LENGTH_RATIO: f64 = 1.5;

#[derive(Clone, Debug)]
pub enum MassKind {
    Component {
        mass: f64,
    },
    Parachute {
        diameter: f64,
        line_material: Material,
        line_count: usize,
        line_length: f64,
        line_length_automatic: bool,
        /// mmrocket-sim's spill hole (m), 0 for none. Upstream has none; only the MMRocket model flies it
        /// (Term::CanopySpillHole).
        spill_hole_diameter: f64,
    },
    Streamer {
        strip_length: f64,
        strip_width: f64,
    },
    ShockCord {
        cord_length: f64,
        cord_length_automatic: bool,
    },
}

/// A recovery device's own state (RecoveryDevice and its default DeploymentConfiguration).
#[derive(Clone, Debug)]
pub struct Recovery {
    pub cd: f64,
    pub cd_automatic: bool,
    pub deploy_event: String,
    pub deploy_altitude: f64,
    pub deploy_delay: f64,
    /// RecoveryDevice.isDrogue: what the recovery warnings read.
    pub drogue: bool,
}

#[derive(Clone, Debug)]
pub struct MassData {
    pub kind: MassKind,
    pub radius: f64,
    pub auto_radius: bool,
    /// The packed volume, without the factor pi.
    pub volume: f64,
    pub radial_position: f64,
    pub radial_direction: f64,
    pub shift_y: f64,
    pub shift_z: f64,
    pub recovery: Recovery,
}

impl MassData {
    pub fn component_name_key(&self) -> &'static str {
        match self.kind {
            MassKind::Component { .. } => "MassComponent.MassComponent",
            MassKind::Parachute { .. } => "Parachute.Parachute",
            MassKind::Streamer { .. } => "Streamer.Streamer",
            MassKind::ShockCord { .. } => "ShockCord.ShockCord",
        }
    }

    pub fn accepts_internal(&self) -> bool {
        matches!(self.kind, MassKind::Component { .. })
    }

    pub fn material_type(&self) -> MaterialType {
        match self.kind {
            MassKind::Component { .. } => MaterialType::Bulk,
            MassKind::Parachute { .. } | MassKind::Streamer { .. } => MaterialType::Surface,
            MassKind::ShockCord { .. } => MaterialType::Line,
        }
    }

    pub fn is_recovery(&self) -> bool {
        matches!(
            self.kind,
            MassKind::Parachute { .. } | MassKind::Streamer { .. }
        )
    }
}

impl Tree {
    pub fn mass_obj(&self, id: Id) -> &MassData {
        match &self.nodes[id].k {
            Kind::Mass(m) => m,
            _ => panic!("not a MassObject"),
        }
    }

    pub fn mass_obj_mut(&mut self, id: Id) -> &mut MassData {
        match &mut self.nodes[id].k {
            Kind::Mass(m) => m,
            _ => panic!("not a MassObject"),
        }
    }

    pub fn is_recovery_device(&self, id: Id) -> bool {
        matches!(&self.nodes[id].k, Kind::Mass(m) if m.is_recovery())
    }

    pub fn is_parachute(&self, id: Id) -> bool {
        matches!(&self.nodes[id].k, Kind::Mass(m) if matches!(m.kind, MassKind::Parachute { .. }))
    }

    pub fn is_shock_cord(&self, id: Id) -> bool {
        matches!(&self.nodes[id].k, Kind::Mass(m) if matches!(m.kind, MassKind::ShockCord { .. }))
    }

    /// MassObject's constructor, with the defaults of length 0.025 and radius 0.0125.
    fn new_mass_object(&mut self, kind: MassKind) -> Id {
        let material = match kind {
            MassKind::Parachute { .. } | MassKind::Streamer { .. } => Material::default_surface(),
            MassKind::ShockCord { .. } => Material::default_line(),
            MassKind::Component { .. } => Material::default_bulk(),
        };
        let data = MassData {
            kind,
            radius: 0.0125,
            auto_radius: false,
            volume: 0.0,
            radial_position: 0.0,
            radial_direction: 0.0,
            shift_y: 0.0,
            shift_z: 0.0,
            recovery: Recovery {
                cd: DEFAULT_CD,
                cd_automatic: true,
                deploy_event: "ejection".into(),
                deploy_altitude: 200.0,
                deploy_delay: 0.0,
                drogue: false,
            },
        };
        let id = self.alloc(Kind::Mass(Box::new(data)), AxialMethod::Bottom);
        self.nodes[id].b.material = material;
        self.nodes[id].b.length = 0.025;
        self.update_volume(id, 0.0125);
        self.set_axial_method(id, AxialMethod::Top);
        self.set_axial_offset(id, 0.0);
        id
    }

    pub fn new_mass_component(&mut self) -> Id {
        self.new_mass_object(MassKind::Component { mass: 0.0 })
    }

    pub fn new_parachute(&mut self) -> Id {
        self.new_mass_object(MassKind::Parachute {
            diameter: 0.3,
            line_material: Material::default_line(),
            line_count: 6,
            line_length: 0.3,
            line_length_automatic: true,
            spill_hole_diameter: 0.0,
        })
    }

    pub fn new_streamer(&mut self) -> Id {
        self.new_mass_object(MassKind::Streamer {
            strip_length: 0.5,
            strip_width: 0.05,
        })
    }

    pub fn new_shock_cord(&mut self) -> Id {
        self.new_mass_object(MassKind::ShockCord {
            cord_length: 0.4,
            cord_length_automatic: true,
        })
    }

    fn update_volume(&mut self, id: Id, radius: f64) {
        let length = self.nodes[id].b.length;
        self.mass_obj_mut(id).volume = jpow(radius, 2.0) * length;
    }

    pub fn mass_object_length(&mut self, id: Id) -> f64 {
        if self.mass_obj(id).auto_radius {
            let l = self.auto_length(id);
            self.nodes[id].b.length = l;
        }
        self.nodes[id].b.length
    }

    pub fn set_mass_object_length(&mut self, id: Id, length: f64) {
        let length = jmax(length, 0.0);
        if equals(self.nodes[id].b.length, length) {
            return;
        }
        self.nodes[id].b.length = length;
        let r = if self.mass_obj(id).auto_radius {
            self.auto_radius(id)
        } else {
            self.mass_obj(id).radius
        };
        self.update_volume(id, r);
        self.fire(id, MASS_CHANGE);
    }

    fn auto_length(&self, id: Id) -> f64 {
        let m = self.mass_obj(id);
        if equals(m.radius, 0.0) {
            return self.nodes[id].b.length;
        }
        m.volume / jpow(m.radius, 2.0)
    }

    pub fn mass_object_radius(&mut self, id: Id) -> f64 {
        if self.mass_obj(id).auto_radius {
            let r = self.auto_radius(id);
            self.mass_obj_mut(id).radius = r;
            let l = self.auto_length(id);
            self.nodes[id].b.length = l;
        }
        self.mass_obj(id).radius
    }

    fn auto_radius(&mut self, id: Id) -> f64 {
        if self.parent(id).is_none() {
            return self.mass_obj(id).radius;
        }
        let auto = self.max_parent_radius(id);
        if equals(auto, 0.0) {
            self.mass_obj(id).radius
        } else {
            auto
        }
    }

    fn max_parent_radius(&mut self, id: Id) -> f64 {
        let Some(parent) = self.parent(id) else {
            return 0.0;
        };
        if self.is_nose(parent) {
            return self.nose_base_radius(parent);
        }
        if self.is_transition(parent) {
            let fore = self.get_fore_radius(parent);
            let aft = self.get_aft_radius(parent);
            return jmax(fore, aft);
        }
        if self.is_body_tube(parent) {
            return self.tube_inner_radius(parent);
        }
        if self.is_ring(parent) {
            return self.ring_inner_radius(parent);
        }
        0.0
    }

    pub fn set_mass_object_radius(&mut self, id: Id, radius: f64) {
        let radius = jmax(radius, 0.0);
        if equals(self.mass_obj(id).radius, radius) && !self.mass_obj(id).auto_radius {
            return;
        }
        let m = self.mass_obj_mut(id);
        m.auto_radius = false;
        m.radius = radius;
        self.update_volume(id, radius);
        self.fire(id, MASS_CHANGE);
    }

    pub fn set_mass_object_radius_automatic(&mut self, id: Id, auto: bool) {
        if self.mass_obj(id).auto_radius == auto {
            return;
        }
        self.mass_obj_mut(id).auto_radius = auto;
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_mass_object_radial_position(&mut self, id: Id, radial_position: f64) {
        let radial_position = jmax(radial_position, 0.0);
        if equals(self.mass_obj(id).radial_position, radial_position) {
            return;
        }
        let m = self.mass_obj_mut(id);
        m.radial_position = radial_position;
        m.shift_y = radial_position * super::crmath::cos(m.radial_direction);
        m.shift_z = radial_position * super::crmath::sin(m.radial_direction);
        self.fire(id, MASS_CHANGE);
    }

    pub fn set_mass_object_radial_direction(&mut self, id: Id, radial_direction: f64) {
        let radial_direction = reduce_pi(radial_direction);
        if equals(self.mass_obj(id).radial_direction, radial_direction) {
            return;
        }
        let m = self.mass_obj_mut(id);
        m.radial_direction = radial_direction;
        m.shift_y = m.radial_position * super::crmath::cos(radial_direction);
        m.shift_z = m.radial_position * super::crmath::sin(radial_direction);
        self.fire(id, MASS_CHANGE);
    }

    pub fn mass_object_cg(&mut self, id: Id) -> Coord {
        let x = self.get_length(id) / 2.0;
        let (y, z) = (self.mass_obj(id).shift_y, self.mass_obj(id).shift_z);
        let m = self.get_component_mass(id);
        Coord::new(x, y, z, m)
    }

    /// Reads getRadius(), which settles an automatic radius and the length that follows it.
    pub fn mass_object_long_unit_inertia(&mut self, id: Id) -> f64 {
        let r = self.mass_object_radius(id);
        let l = self.get_length(id);
        (3.0 * pow2(r) + pow2(l)) / 12.0
    }

    pub fn mass_object_rot_unit_inertia(&mut self, id: Id) -> f64 {
        let r = self.mass_object_radius(id);
        pow2(r) / 2.0
    }

    /// Not BoxBounded: getComponentBounds, in the part's own frame (which the bounds walk never transforms).
    pub fn mass_object_bounds_x(&mut self, id: Id) -> (f64, f64) {
        self.mass_object_radius(id);
        let length = self.get_length(id);
        self.mass_object_radius(id);
        (jmin(0.0, length), jmax(0.0, length))
    }

    pub fn mass_object_component_mass(&mut self, id: Id) -> f64 {
        let density = self.nodes[id].b.material.density;
        match self.mass_obj(id).kind.clone() {
            MassKind::Component { mass } => mass,
            MassKind::Parachute {
                line_count,
                line_material,
                ..
            } => {
                let area = self.recovery_area(id);
                let base = area * density;
                let line_length = self.parachute_line_length(id);
                base + line_count as f64 * line_length * line_material.density
            }
            MassKind::Streamer { .. } => self.recovery_area(id) * density,
            MassKind::ShockCord { .. } => {
                let l = self.cord_length(id);
                density * l
            }
        }
    }

    pub fn set_component_mass(&mut self, id: Id, mass: f64) {
        let mass = jmax(mass, 0.0);
        let MassKind::Component { mass: m } = &mut self.mass_obj_mut(id).kind else {
            panic!("not a mass component")
        };
        if equals(*m, mass) {
            return;
        }
        *m = mass;
        self.fire(id, MASS_CHANGE);
    }

    // ---- RecoveryDevice ----

    pub fn recovery(&self, id: Id) -> &Recovery {
        &self.mass_obj(id).recovery
    }

    pub fn recovery_mut(&mut self, id: Id) -> &mut Recovery {
        &mut self.mass_obj_mut(id).recovery
    }

    /// DeploymentConfiguration.setDeployAltitude: a value within MathUtil.equals of the current one is not taken.
    pub fn set_deploy_altitude(&mut self, id: Id, altitude: f64) {
        if equals(self.recovery(id).deploy_altitude, altitude) {
            return;
        }
        self.recovery_mut(id).deploy_altitude = altitude;
    }

    pub fn set_deploy_delay(&mut self, id: Id, delay: f64) {
        if equals(self.recovery(id).deploy_delay, delay) {
            return;
        }
        self.recovery_mut(id).deploy_delay = delay;
    }

    pub fn recovery_area(&self, id: Id) -> f64 {
        match self.mass_obj(id).kind {
            MassKind::Parachute { diameter, .. } => PI * pow2(diameter / 2.0),
            MassKind::Streamer {
                strip_length,
                strip_width,
            } => strip_width * strip_length,
            _ => 0.0,
        }
    }

    /// getComponentCD(mach): a parachute's is its stored Cd; a streamer's comes from its material and strip length.
    fn recovery_component_cd(&self, id: Id) -> f64 {
        match self.mass_obj(id).kind {
            MassKind::Streamer { strip_length, .. } => {
                let density = self.nodes[id].b.material.density;
                let cd =
                    (0.034 * ((density + 0.025) / 0.105) * (strip_length + 1.0)) / strip_length;
                mmin(cd, 0.4)
            }
            _ => self.recovery(id).cd,
        }
    }

    /// getCD(): at Mach 0, an automatic Cd is recomputed and stored.
    pub fn recovery_cd(&mut self, id: Id) -> f64 {
        if self.recovery(id).cd_automatic {
            let cd = self.recovery_component_cd(id);
            self.recovery_mut(id).cd = cd;
        }
        self.recovery(id).cd
    }

    pub fn set_recovery_cd(&mut self, id: Id, cd: f64) {
        if equals(self.recovery(id).cd, cd) && !self.recovery(id).cd_automatic {
            return;
        }
        let r = self.recovery_mut(id);
        r.cd = cd;
        r.cd_automatic = false;
        self.fire(id, AERODYNAMIC_CHANGE);
    }

    pub fn set_recovery_cd_automatic(&mut self, id: Id, auto: bool) {
        if self.recovery(id).cd_automatic == auto {
            return;
        }
        self.recovery_mut(id).cd_automatic = auto;
        self.fire(id, AERODYNAMIC_CHANGE);
    }

    // ---- Parachute ----

    pub fn set_parachute_diameter(&mut self, id: Id, d: f64) {
        let MassKind::Parachute { diameter, .. } = &mut self.mass_obj_mut(id).kind else {
            panic!("not a parachute")
        };
        if equals(*diameter, d) {
            return;
        }
        *diameter = d;
        self.fire(id, BOTH_CHANGE);
    }

    /// mmrocket-sim's spill hole: a non-finite or non-positive one is no hole, as its engineTree reads it.
    pub fn set_parachute_spill_hole(&mut self, id: Id, d: f64) {
        let MassKind::Parachute {
            spill_hole_diameter,
            ..
        } = &mut self.mass_obj_mut(id).kind
        else {
            panic!("not a parachute")
        };
        let d = if d.is_finite() && d > 0.0 { d } else { 0.0 };
        if equals(*spill_hole_diameter, d) {
            return;
        }
        *spill_hole_diameter = d;
        self.fire(id, AERODYNAMIC_CHANGE);
    }

    /// The share of a recovery device's Cd that flies with its spill hole: mmrocket-sim's flownCanopyVent, 1 - (h/D)^2
    /// with the hole capped at 0.95 D. 1 for a streamer, a parachute with no hole, or one with no positive diameter
    /// (mmrocket-sim's divide guard).
    pub fn spill_hole_cd_share(&self, id: Id) -> f64 {
        let MassKind::Parachute {
            diameter,
            spill_hole_diameter,
            ..
        } = self.mass_obj(id).kind
        else {
            return 1.0;
        };
        if !(spill_hole_diameter > 0.0 && diameter > 0.0) {
            return 1.0;
        }
        let hole = jmin(spill_hole_diameter, 0.95 * diameter);
        1.0 - pow2(hole / diameter)
    }

    pub fn set_line_count(&mut self, id: Id, n: usize) {
        let MassKind::Parachute { line_count, .. } = &mut self.mass_obj_mut(id).kind else {
            panic!("not a parachute")
        };
        if *line_count == n {
            return;
        }
        *line_count = n;
        self.fire(id, MASS_CHANGE);
    }

    pub fn parachute_line_length(&mut self, id: Id) -> f64 {
        let MassKind::Parachute {
            diameter,
            line_length,
            line_length_automatic,
            ..
        } = &mut self.mass_obj_mut(id).kind
        else {
            panic!("not a parachute")
        };
        if *line_length_automatic {
            *line_length = *diameter * AUTO_LINE_LENGTH_RATIO;
        }
        *line_length
    }

    pub fn set_line_length(&mut self, id: Id, length: f64) {
        let MassKind::Parachute {
            line_length,
            line_length_automatic,
            ..
        } = &mut self.mass_obj_mut(id).kind
        else {
            panic!("not a parachute")
        };
        if equals(*line_length, length) && !*line_length_automatic {
            return;
        }
        *line_length = length;
        *line_length_automatic = false;
        self.fire(id, MASS_CHANGE);
    }

    pub fn set_line_length_automatic(&mut self, id: Id, auto: bool) {
        let MassKind::Parachute {
            diameter,
            line_length,
            line_length_automatic,
            ..
        } = &mut self.mass_obj_mut(id).kind
        else {
            panic!("not a parachute")
        };
        if *line_length_automatic == auto {
            return;
        }
        *line_length_automatic = auto;
        if auto {
            *line_length = *diameter * AUTO_LINE_LENGTH_RATIO;
        }
        self.fire(id, MASS_CHANGE);
    }

    pub fn set_line_material(&mut self, id: Id, mat: Material) {
        assert!(
            mat.kind == MaterialType::Line,
            "Attempted to set non-line material {}",
            mat.name
        );
        let MassKind::Parachute { line_material, .. } = &mut self.mass_obj_mut(id).kind else {
            panic!("not a parachute")
        };
        if mat.equals(line_material) {
            return;
        }
        *line_material = mat;
        self.fire(id, MASS_CHANGE);
    }

    // ---- ShockCord ----

    /// An automatic cord is three rocket lengths (the selected configuration's bounding length).
    pub fn cord_length(&mut self, id: Id) -> f64 {
        if let MassKind::ShockCord {
            cord_length_automatic: true,
            ..
        } = self.mass_obj(id).kind
        {
            let l = self.auto_cord_length(id);
            if let MassKind::ShockCord { cord_length, .. } = &mut self.mass_obj_mut(id).kind {
                *cord_length = l;
            }
        }
        match self.mass_obj(id).kind {
            MassKind::ShockCord { cord_length, .. } => cord_length,
            _ => panic!("not a shock cord"),
        }
    }

    fn auto_cord_length(&mut self, id: Id) -> f64 {
        let root = self.get_root(id);
        if !self.is_rocket(root)
            && let MassKind::ShockCord { cord_length, .. } = self.mass_obj(id).kind
        {
            return cord_length;
        }
        self.get_length(root) * AUTO_CORD_LENGTH_RATIO
    }

    pub fn set_cord_length_automatic(&mut self, id: Id, auto: bool) {
        let MassKind::ShockCord {
            cord_length_automatic,
            ..
        } = &self.mass_obj(id).kind
        else {
            panic!("not a shock cord")
        };
        if *cord_length_automatic == auto {
            return;
        }
        let l = if auto {
            Some(self.auto_cord_length(id))
        } else {
            None
        };
        if let MassKind::ShockCord {
            cord_length,
            cord_length_automatic,
        } = &mut self.mass_obj_mut(id).kind
        {
            *cord_length_automatic = auto;
            if let Some(l) = l {
                *cord_length = l;
            }
        }
        self.fire(id, MASS_CHANGE);
    }

    pub fn set_cord_length(&mut self, id: Id, length: f64) {
        let length = mmax(length, 0.0);
        let MassKind::ShockCord {
            cord_length,
            cord_length_automatic,
        } = &mut self.mass_obj_mut(id).kind
        else {
            panic!("not a shock cord")
        };
        if equals(length, *cord_length) && !*cord_length_automatic {
            return;
        }
        *cord_length = length;
        *cord_length_automatic = false;
        self.fire(id, MASS_CHANGE);
    }

    // ---- Streamer ----

    pub fn set_strip_length(&mut self, id: Id, v: f64) {
        let MassKind::Streamer { strip_length, .. } = &mut self.mass_obj_mut(id).kind else {
            panic!("not a streamer")
        };
        if equals(*strip_length, v) {
            return;
        }
        *strip_length = v;
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_strip_width(&mut self, id: Id, v: f64) {
        let MassKind::Streamer { strip_width, .. } = &mut self.mass_obj_mut(id).kind else {
            panic!("not a streamer")
        };
        if equals(*strip_width, v) {
            return;
        }
        *strip_width = v;
        self.fire(id, BOTH_CHANGE);
    }
}
