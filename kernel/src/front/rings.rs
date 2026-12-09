//! OpenRocket's ring family (rocketcomponent/RingComponent, ThicknessRingComponent, RadiusRingComponent and the
//! TubeCoupler, CenteringRing, Bulkhead, EngineBlock and InnerTube leaves), with their automatic radii, radial shift
//! and inner tube clusters (ClusterConfiguration).
use super::body::{ring_longitudinal_unit_inertia, ring_mass, ring_rotational_unit_inertia};
use super::math::{Coord, clamp, equals, jmax, jmin, reduce_pi};
use super::tree::{AxialMethod, BOTH_CHANGE, Id, Kind, MASS_CHANGE, MotorConfig, Tree};
use core::f64::consts::PI;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RingKind {
    TubeCoupler,
    CenteringRing,
    Bulkhead,
    EngineBlock,
    InnerTube,
}

/// Every ring's fields. The thickness family (coupler, engine block, inner tube) keeps `thickness`; the radius family
/// (centering ring, bulkhead) keeps `inner_radius` and its own instance line.
#[derive(Clone, Debug)]
pub struct RingData {
    pub kind: RingKind,
    pub outer_radius_automatic: bool,
    pub inner_radius_automatic: bool,
    pub radial_direction: f64,
    pub radial_position: f64,
    pub shift_y: f64,
    pub shift_z: f64,
    pub outer_radius: f64,
    pub thickness: f64,
    pub inner_radius: f64,
    pub line_count: usize,
    pub instance_separation: f64,
    pub motor_config: Option<MotorConfig>,
    pub overhang: f64,
    pub acting_mount: bool,
    pub cluster: &'static str,
    pub cluster_scale: f64,
    pub cluster_rotation: f64,
}

impl RingData {
    pub fn is_inner_tube(&self) -> bool {
        self.kind == RingKind::InnerTube
    }

    pub fn is_radial_parent(&self) -> bool {
        matches!(self.kind, RingKind::TubeCoupler | RingKind::InnerTube)
    }

    pub fn accepts_internal(&self) -> bool {
        self.is_radial_parent()
    }

    fn thickness_family(&self) -> bool {
        matches!(
            self.kind,
            RingKind::TubeCoupler | RingKind::EngineBlock | RingKind::InnerTube
        )
    }

    pub fn component_name_key(&self) -> &'static str {
        match self.kind {
            RingKind::TubeCoupler => "TubeCoupler.TubeCoupler",
            RingKind::CenteringRing => "CenteringRing.CenteringRing",
            RingKind::Bulkhead => "Bulkhead.Bulkhead",
            RingKind::EngineBlock => "EngineBlock.EngineBlock",
            RingKind::InnerTube => "InnerTube.InnerTube",
        }
    }

    pub fn instance_count(&self) -> usize {
        match self.kind {
            RingKind::InnerTube => cluster_points(self.cluster).len() / 2,
            RingKind::CenteringRing | RingKind::Bulkhead => self.line_count,
            _ => 1,
        }
    }
}

/// ClusterConfiguration's constants.
const SQRT2: f64 = core::f64::consts::SQRT_2;
const SQRT3: f64 = 1.7320508075688772;

pub const CLUSTER_NAMES: [&str; 15] = [
    "single", "double", "3-row", "4-row", "3-ring", "4-ring", "5-ring", "6-ring", "3-star",
    "4-star", "5-star", "6-star", "9-grid", "9-star", "",
];

/// ClusterConfiguration.CONFIGURATIONS: (y, z) pairs, the nearest tubes one unit apart. None for an unknown name.
pub fn cluster_points_of(name: &str) -> Option<Vec<f64>> {
    let r5 = 1.0 / (2.0 * super::crmath::sin((2.0 * PI) / 10.0));
    let s = |k: f64| super::crmath::sin((2.0 * PI * k) / 5.0);
    let c = |k: f64| super::crmath::cos((2.0 * PI * k) / 5.0);
    Some(match name {
        "single" => vec![0.0, 0.0],
        "double" => vec![-0.5, 0.0, 0.5, 0.0],
        "3-row" => vec![-1.0, 0.0, 0.0, 0.0, 1.0, 0.0],
        "4-row" => vec![-1.5, 0.0, -0.5, 0.0, 0.5, 0.0, 1.5, 0.0],
        "3-ring" => vec![
            -0.5,
            -1.0 / (2.0 * SQRT3),
            0.5,
            -1.0 / (2.0 * SQRT3),
            0.0,
            1.0 / SQRT3,
        ],
        "4-ring" => vec![-0.5, 0.5, 0.5, 0.5, 0.5, -0.5, -0.5, -0.5],
        "5-ring" => vec![
            0.0,
            r5,
            r5 * super::crmath::sin((2.0 * PI) / 5.0),
            r5 * super::crmath::cos((2.0 * PI) / 5.0),
            r5 * s(2.0),
            r5 * c(2.0),
            r5 * s(3.0),
            r5 * c(3.0),
            r5 * s(4.0),
            r5 * c(4.0),
        ],
        "6-ring" => vec![
            0.0,
            1.0,
            SQRT3 / 2.0,
            0.5,
            SQRT3 / 2.0,
            -0.5,
            0.0,
            -1.0,
            -SQRT3 / 2.0,
            -0.5,
            -SQRT3 / 2.0,
            0.5,
        ],
        "3-star" => vec![0.0, 0.0, 0.0, 1.0, SQRT3 / 2.0, -0.5, -SQRT3 / 2.0, -0.5],
        "4-star" => vec![
            0.0,
            0.0,
            -1.0 / SQRT2,
            1.0 / SQRT2,
            1.0 / SQRT2,
            1.0 / SQRT2,
            1.0 / SQRT2,
            -1.0 / SQRT2,
            -1.0 / SQRT2,
            -1.0 / SQRT2,
        ],
        "5-star" => vec![
            0.0,
            0.0,
            0.0,
            1.0,
            super::crmath::sin((2.0 * PI) / 5.0),
            super::crmath::cos((2.0 * PI) / 5.0),
            s(2.0),
            c(2.0),
            s(3.0),
            c(3.0),
            s(4.0),
            c(4.0),
        ],
        "6-star" => vec![
            0.0,
            0.0,
            0.0,
            1.0,
            SQRT3 / 2.0,
            0.5,
            SQRT3 / 2.0,
            -0.5,
            0.0,
            -1.0,
            -SQRT3 / 2.0,
            -0.5,
            -SQRT3 / 2.0,
            0.5,
        ],
        "9-grid" => vec![
            -1.4, 1.4, 0.0, 1.4, 1.4, 1.4, -1.4, 0.0, 0.0, 0.0, 1.4, 0.0, -1.4, -1.4, 0.0, -1.4,
            1.4, -1.4,
        ],
        "9-star" => vec![
            0.0,
            0.0,
            1.4,
            0.0,
            1.4 / SQRT2,
            -1.4 / SQRT2,
            0.0,
            -1.4,
            -1.4 / SQRT2,
            -1.4 / SQRT2,
            -1.4,
            0.0,
            -1.4 / SQRT2,
            1.4 / SQRT2,
            0.0,
            1.4,
            1.4 / SQRT2,
            1.4 / SQRT2,
        ],
        _ => return None,
    })
}

fn cluster_points(name: &str) -> Vec<f64> {
    cluster_points_of(name).expect("a known cluster")
}

/// The cluster name as a static string, for comparing clusters by identity.
pub fn cluster_key(name: &str) -> Option<&'static str> {
    CLUSTER_NAMES
        .iter()
        .copied()
        .find(|k| !k.is_empty() && *k == name)
}

impl Tree {
    pub fn ring(&self, id: Id) -> &RingData {
        match &self.nodes[id].k {
            Kind::Ring(r) => r,
            _ => panic!("not a RingComponent"),
        }
    }

    pub fn ring_mut(&mut self, id: Id) -> &mut RingData {
        match &mut self.nodes[id].k {
            Kind::Ring(r) => r,
            _ => panic!("not a RingComponent"),
        }
    }

    fn new_ring(&mut self, kind: RingKind) -> Id {
        let data = RingData {
            kind,
            outer_radius_automatic: false,
            inner_radius_automatic: false,
            radial_direction: 0.0,
            radial_position: 0.0,
            shift_y: 0.0,
            shift_z: 0.0,
            outer_radius: 0.0,
            thickness: 0.0,
            inner_radius: 0.0,
            line_count: 1,
            instance_separation: 0.0,
            motor_config: None,
            overhang: 0.0,
            acting_mount: false,
            cluster: "single",
            cluster_scale: 1.0,
            cluster_rotation: 0.0,
        };
        self.alloc(Kind::Ring(Box::new(data)), AxialMethod::Bottom)
    }

    pub fn new_tube_coupler(&mut self) -> Id {
        let id = self.new_ring(RingKind::TubeCoupler);
        self.set_ring_outer_radius_automatic(id, true);
        self.set_ring_thickness(id, 0.002);
        self.set_ring_length(id, 0.06);
        id
    }

    pub fn new_centering_ring(&mut self) -> Id {
        let id = self.new_ring(RingKind::CenteringRing);
        self.set_ring_outer_radius_automatic(id, true);
        self.set_ring_inner_radius_automatic(id, true);
        self.set_ring_length(id, 0.002);
        id
    }

    pub fn new_bulkhead(&mut self) -> Id {
        let id = self.new_ring(RingKind::Bulkhead);
        self.set_ring_outer_radius_automatic(id, true);
        self.set_ring_length(id, 0.002);
        id
    }

    pub fn new_engine_block(&mut self) -> Id {
        let id = self.new_ring(RingKind::EngineBlock);
        self.set_ring_outer_radius_automatic(id, true);
        self.set_ring_thickness(id, 0.005);
        self.set_ring_length(id, 0.005);
        id
    }

    pub fn new_inner_tube(&mut self) -> Id {
        let id = self.new_ring(RingKind::InnerTube);
        self.set_ring_outer_radius(id, 0.019 / 2.0);
        self.set_ring_inner_radius(id, 0.018 / 2.0);
        self.set_ring_length(id, 0.07);
        id
    }

    pub fn set_ring_radial_direction(&mut self, id: Id, dir: f64) {
        let dir = reduce_pi(dir);
        let r = self.ring_mut(id);
        if r.radial_direction == dir {
            return;
        }
        r.radial_direction = dir;
        r.shift_y = r.radial_position * super::crmath::cos(r.radial_direction);
        r.shift_z = r.radial_position * super::crmath::sin(r.radial_direction);
        self.fire(id, MASS_CHANGE);
    }

    pub fn set_ring_radial_position(&mut self, id: Id, pos: f64) {
        let pos = jmax(pos, 0.0);
        let r = self.ring_mut(id);
        if r.radial_position == pos {
            return;
        }
        r.radial_position = pos;
        r.shift_y = r.radial_position * super::crmath::cos(r.radial_direction);
        r.shift_z = r.radial_position * super::crmath::sin(r.radial_direction);
        self.fire(id, MASS_CHANGE);
    }

    pub fn ring_long_unit_inertia(&mut self, id: Id) -> f64 {
        let or = self.ring_outer_radius(id);
        let ir = self.ring_inner_radius(id);
        let l = self.get_length(id);
        ring_longitudinal_unit_inertia(or, ir, l)
    }

    /// The ring's own inertia, plus the spread of its copies (and radial shift) about the parent's axis.
    pub fn ring_rot_unit_inertia(&mut self, id: Id) -> f64 {
        let or = self.ring_outer_radius(id);
        let ir = self.ring_inner_radius(id);
        let own = ring_rotational_unit_inertia(or, ir);
        let spread = self.instance_spread_unit_inertia(id);
        if spread != 0.0 { own + spread } else { own }
    }

    fn instance_spread_unit_inertia(&mut self, id: Id) -> f64 {
        let offsets = self.instance_offsets(id);
        let count = offsets.len() as f64;
        let (mut ref_y, mut ref_z) = (0.0, 0.0);
        if 1 < self.instance_count(id) {
            for c in &offsets {
                ref_y += c.y;
                ref_z += c.z;
            }
            ref_y /= count;
            ref_z /= count;
        }
        // An inner tube's cluster offsets already carry its radial shift.
        let r = self.ring(id);
        let (add_y, add_z) = if r.is_inner_tube() {
            (0.0, 0.0)
        } else {
            (r.shift_y, r.shift_z)
        };
        let mut sum = 0.0;
        for c in &offsets {
            let dy = c.y + add_y - ref_y;
            let dz = c.z + add_z - ref_z;
            sum += dy * dy + dz * dz;
        }
        sum / count
    }

    pub fn set_ring_outer_radius_automatic(&mut self, id: Id, auto: bool) {
        if auto == self.ring(id).outer_radius_automatic {
            return;
        }
        self.ring_mut(id).outer_radius_automatic = auto;
        self.fire(id, MASS_CHANGE);
    }

    /// CenteringRing.setInnerRadiusAutomatic.
    pub fn set_ring_inner_radius_automatic(&mut self, id: Id, auto: bool) {
        if auto == self.ring(id).inner_radius_automatic {
            return;
        }
        self.ring_mut(id).inner_radius_automatic = auto;
        self.fire(id, MASS_CHANGE);
    }

    /// RingComponent.setLength.
    pub fn set_ring_length(&mut self, id: Id, length: f64) {
        let l = jmax(length, 0.0);
        if self.nodes[id].b.length == l {
            return;
        }
        self.nodes[id].b.length = l;
        self.fire(id, MASS_CHANGE);
    }

    /// The automatic outer radius: the smaller of the parent's inner radii at this ring's two ends.
    fn auto_ring_outer_radius(&mut self, id: Id) -> Option<f64> {
        let parent = self.parent(id)?;
        if !self.is_radial_parent(parent) {
            return None;
        }
        let mut pos1 = self.to_relative_x(id, 0.0, parent);
        let length = self.get_length(id);
        let mut pos2 = self.to_relative_x(id, length, parent);
        let pl = self.get_length(parent);
        pos1 = clamp(pos1, 0.0, pl);
        let pl = self.get_length(parent);
        pos2 = clamp(pos2, 0.0, pl);
        let a = self.get_inner_radius_at(parent, pos1);
        let b = self.get_inner_radius_at(parent, pos2);
        Some(jmin(a, b))
    }

    pub fn ring_cg(&mut self, id: Id) -> Coord {
        let mut cg = Coord::ZERO;
        let instance_count = self.instance_count(id);
        let or = self.ring_outer_radius(id);
        let ir = self.ring_inner_radius(id);
        let l = self.get_length(id);
        let instance_mass = ring_mass(or, ir, l, self.nodes[id].b.material.density);
        let length = self.nodes[id].b.length;
        if 1 == instance_count {
            cg = Coord::new(length / 2.0, 0.0, 0.0, instance_mass);
        } else {
            for c in self.instance_offsets(id) {
                cg = cg.average(Some(&c.set_weight(instance_mass)));
            }
            let length = self.nodes[id].b.length;
            cg = cg.add_xyz(length / 2.0, 0.0, 0.0);
        }
        cg
    }

    pub fn ring_component_mass(&mut self, id: Id) -> f64 {
        let or = self.ring_outer_radius(id);
        let ir = self.ring_inner_radius(id);
        let l = self.get_length(id);
        let m = ring_mass(or, ir, l, self.nodes[id].b.material.density);
        m * self.instance_count(id) as f64
    }

    pub fn ring_outer_radius(&mut self, id: Id) -> f64 {
        if self.ring(id).outer_radius_automatic
            && let Some(r) = self.auto_ring_outer_radius(id)
        {
            self.ring_mut(id).outer_radius = r;
        }
        self.ring(id).outer_radius
    }

    pub fn ring_inner_radius(&mut self, id: Id) -> f64 {
        match self.ring(id).kind {
            RingKind::TubeCoupler | RingKind::EngineBlock | RingKind::InnerTube => {
                let or = self.ring_outer_radius(id);
                jmax(or - self.ring(id).thickness, 0.0)
            }
            RingKind::Bulkhead => 0.0,
            RingKind::CenteringRing => {
                if self.ring(id).inner_radius_automatic {
                    self.ring_mut(id).inner_radius = 0.0;
                    if let Some(parent) = self.parent(id) {
                        for sibling in self.children(parent) {
                            if !matches!(&self.nodes[sibling].k, Kind::Ring(r) if r.is_inner_tube())
                            {
                                continue;
                            }
                            let pos1 = self.to_relative_x(id, 0.0, sibling);
                            let length = self.get_length(id);
                            let pos2 = self.to_relative_x(id, length, sibling);
                            if pos2 < 0.0 || pos1 > self.get_length(sibling) {
                                continue;
                            }
                            let sr = self.ring_outer_radius(sibling);
                            let ir = self.ring(id).inner_radius;
                            self.ring_mut(id).inner_radius = jmax(ir, sr);
                        }
                        let or = self.ring_outer_radius(id);
                        let ir = self.ring(id).inner_radius;
                        self.ring_mut(id).inner_radius = jmin(ir, or);
                    }
                }
                self.ring(id).inner_radius
            }
        }
    }

    pub fn ring_thickness(&mut self, id: Id) -> f64 {
        if self.ring(id).thickness_family() {
            let or = self.ring_outer_radius(id);
            return jmin(self.ring(id).thickness, or);
        }
        let or = self.ring_outer_radius(id);
        let ir = self.ring_inner_radius(id);
        jmax(or - ir, 0.0)
    }

    pub fn set_ring_outer_radius(&mut self, id: Id, r: f64) {
        let r = jmax(r, 0.0);
        if self.ring(id).thickness_family() {
            if equals(self.ring(id).outer_radius, r) && !self.ring(id).outer_radius_automatic {
                return;
            }
            let d = self.ring_mut(id);
            d.outer_radius = r;
            d.outer_radius_automatic = false;
            if d.thickness > d.outer_radius {
                d.thickness = d.outer_radius;
            }
            self.fire(id, MASS_CHANGE);
            return;
        }
        if equals(self.ring(id).outer_radius, r) && !self.ring(id).outer_radius_automatic {
            return;
        }
        let d = self.ring_mut(id);
        d.outer_radius = r;
        d.outer_radius_automatic = false;
        if self.ring_inner_radius(id) > r {
            let d = self.ring_mut(id);
            d.inner_radius = r;
            d.inner_radius_automatic = false;
        }
        self.fire(id, MASS_CHANGE);
    }

    pub fn set_ring_thickness(&mut self, id: Id, thickness: f64) {
        let outer = self.ring_outer_radius(id);
        let thickness = clamp(thickness, 0.0, outer);
        if self.ring(id).thickness_family() {
            if equals(self.ring_thickness(id), thickness) {
                return;
            }
            self.ring_mut(id).thickness = thickness;
            self.fire(id, MASS_CHANGE);
            return;
        }
        self.set_ring_inner_radius(id, outer - thickness);
    }

    pub fn set_ring_inner_radius(&mut self, id: Id, r: f64) {
        let r = jmax(r, 0.0);
        match self.ring(id).kind {
            RingKind::Bulkhead => {}
            RingKind::CenteringRing => {
                if equals(self.ring(id).inner_radius, r) {
                    return;
                }
                let d = self.ring_mut(id);
                d.inner_radius = r;
                d.inner_radius_automatic = false;
                if self.ring_outer_radius(id) < r {
                    let d = self.ring_mut(id);
                    d.outer_radius = r;
                    d.outer_radius_automatic = false;
                }
                self.fire(id, MASS_CHANGE);
            }
            _ => {
                let or = self.ring_outer_radius(id);
                self.set_ring_thickness(id, or - r);
            }
        }
    }

    pub fn set_ring_instance_separation(&mut self, id: Id, separation: f64) {
        if equals(self.ring(id).instance_separation, separation) {
            return;
        }
        self.ring_mut(id).instance_separation = separation;
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_ring_instance_count(&mut self, id: Id, n: usize) {
        if n == self.ring(id).line_count || n == 0 {
            return;
        }
        self.ring_mut(id).line_count = n;
        self.fire(id, BOTH_CHANGE);
    }

    pub fn ring_instance_offsets(&mut self, id: Id) -> Vec<Coord> {
        match self.ring(id).kind {
            RingKind::CenteringRing | RingKind::Bulkhead => {
                let r = self.ring(id);
                (0..r.line_count)
                    .map(|i| Coord::x(i as f64 * r.instance_separation))
                    .collect()
            }
            RingKind::InnerTube => self.inner_tube_offsets(id),
            _ => vec![Coord::ZERO],
        }
    }

    /// getClusterPoints: the configuration turned by the cluster rotation, scaled, then shifted radially.
    fn inner_tube_offsets(&mut self, id: Id) -> Vec<Coord> {
        let (rotation_base, direction) = (
            self.ring(id).cluster_rotation,
            self.ring(id).radial_direction,
        );
        let rotation = rotation_base - direction;
        let cos = super::crmath::cos(rotation);
        let sin = super::crmath::sin(rotation);
        let or = self.ring_outer_radius(id);
        let r = self.ring(id);
        let separation = 2.0 * or * r.cluster_scale;
        let y_offset = r.radial_position * super::crmath::cos(r.radial_direction);
        let z_offset = r.radial_position * super::crmath::sin(r.radial_direction);
        let cluster = cluster_points(r.cluster);
        let mut list = Vec::new();
        for i in 0..cluster.len() / 2 {
            let x = cluster[2 * i];
            let y = cluster[2 * i + 1];
            let py = x * cos + y * sin;
            let pz = -x * sin + y * cos;
            list.push(Coord::new(
                0.0,
                py * separation + y_offset,
                pz * separation + z_offset,
                0.0,
            ));
        }
        list
    }

    pub fn set_cluster_configuration(&mut self, id: Id, key: &'static str) {
        if self.ring(id).cluster == key {
            return;
        }
        self.ring_mut(id).cluster = key;
        self.fire(id, MASS_CHANGE);
    }

    pub fn set_cluster_scale(&mut self, id: Id, scale: f64) {
        let scale = jmax(scale, 0.0);
        if equals(self.ring(id).cluster_scale, scale) {
            return;
        }
        self.ring_mut(id).cluster_scale = scale;
        self.fire(id, MASS_CHANGE);
    }

    pub fn set_cluster_rotation(&mut self, id: Id, rotation: f64) {
        let rotation = reduce_pi(rotation);
        if self.ring(id).cluster_rotation == rotation {
            return;
        }
        self.ring_mut(id).cluster_rotation = rotation;
        self.fire(id, MASS_CHANGE);
    }
}
