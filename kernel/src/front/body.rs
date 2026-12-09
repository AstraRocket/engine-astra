//! OpenRocket's body components: SymmetricComponent (the 128-division volume and CG integration), Transition and its
//! shapes, NoseCone and BodyTube (rocketcomponent/*.java). Every cache and automatic-radius side effect the mass model
//! can observe is kept.
use super::math::{
    Coord, EPSILON, clamp, equals, hypot, jmax, jmin, jpow, mmax, pow2, pow3, safe_sqrt,
};
use super::tree::{
    AxialMethod, BOTH_CHANGE, Id, Kind, MASS_CHANGE, MOTOR_CHANGE, MotorConfig, Tree,
};
use core::f64::consts::PI;

pub const DEFAULT_RADIUS: f64 = 0.025;
pub const DEFAULT_THICKNESS: f64 = 0.002;
/// SymmetricComponent.DIVISIONS: slices in the volume integration.
const DIVISIONS: i32 = 128;
/// Transition.MINFEATURE.
const MINFEATURE: f64 = 0.001;
const CLIP_PRECISION: f64 = 0.0001;

/// SymmetricComponent's own fields and caches.
#[derive(Clone, Debug)]
pub struct SymData {
    pub filled: bool,
    pub thickness: f64,
    pub volume: f64,
    pub cg: Option<Coord>,
    pub long_unit_inertia: f64,
    pub rot_unit_inertia: f64,
    pub full_volume: f64,
    pub wet_area: f64,
    pub plan_area: f64,
    pub plan_center: f64,
}

impl SymData {
    pub fn new() -> SymData {
        SymData {
            filled: false,
            thickness: DEFAULT_THICKNESS,
            volume: f64::NAN,
            cg: None,
            long_unit_inertia: f64::NAN,
            rot_unit_inertia: f64::NAN,
            full_volume: f64::NAN,
            wet_area: f64::NAN,
            plan_area: f64::NAN,
            plan_center: f64::NAN,
        }
    }
}

impl Default for SymData {
    fn default() -> Self {
        SymData::new()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Shape {
    Conical,
    Ogive,
    Ellipsoid,
    Power,
    Parabolic,
    Haack,
}

impl Shape {
    pub fn from_key(key: &str) -> Option<Shape> {
        Some(match key {
            "conical" => Shape::Conical,
            "ogive" => Shape::Ogive,
            "ellipsoid" => Shape::Ellipsoid,
            "power" => Shape::Power,
            "parabolic" => Shape::Parabolic,
            "haack" => Shape::Haack,
            _ => return None,
        })
    }

    pub fn key(self) -> &'static str {
        match self {
            Shape::Conical => "conical",
            Shape::Ogive => "ogive",
            Shape::Ellipsoid => "ellipsoid",
            Shape::Power => "power",
            Shape::Parabolic => "parabolic",
            Shape::Haack => "haack",
        }
    }

    pub fn can_clip(self) -> bool {
        matches!(self, Shape::Ellipsoid | Shape::Power | Shape::Haack)
    }

    pub fn default_parameter(self) -> f64 {
        match self {
            Shape::Conical | Shape::Ellipsoid | Shape::Haack => 0.0,
            Shape::Ogive | Shape::Parabolic => 1.0,
            Shape::Power => 0.5,
        }
    }

    pub fn min_parameter(self) -> f64 {
        0.0
    }

    pub fn max_parameter(self) -> f64 {
        match self {
            Shape::Haack => 1.0 / 3.0,
            _ => 1.0,
        }
    }

    pub fn get_radius(self, x: f64, radius: f64, length: f64, param: f64) -> f64 {
        match self {
            Shape::Conical => (radius * x) / length,
            Shape::Ogive => {
                let (mut x, mut length) = (x, length);
                if length < radius {
                    x = (x * radius) / length;
                    length = radius;
                }
                if param < MINFEATURE {
                    return Shape::Conical.get_radius(x, radius, length, param);
                }
                let big_r = safe_sqrt(
                    ((pow2(length) + pow2(radius))
                        * (pow2((2.0 - param) * length) + pow2(param * radius)))
                        / (4.0 * pow2(param * radius)),
                );
                let big_l = length / param;
                let y0 = safe_sqrt(big_r * big_r - big_l * big_l);
                safe_sqrt(big_r * big_r - (big_l - x) * (big_l - x)) - y0
            }
            Shape::Ellipsoid => {
                let x = (x * radius) / length;
                safe_sqrt(2.0 * radius * x - x * x)
            }
            Shape::Power => {
                if param <= 0.00001 {
                    if x <= 0.00001 {
                        return 0.0;
                    }
                    return radius;
                }
                radius * jpow(x / length, param)
            }
            // In the Java source's order, radius * (a / (2 - param)).
            Shape::Parabolic => {
                radius * (((2.0 * x) / length - param * pow2(x / length)) / (2.0 - param))
            }
            Shape::Haack => {
                let theta = libm::acos(1.0 - (2.0 * x) / length);
                if equals(param, 0.0) {
                    return radius
                        * safe_sqrt((theta - super::crmath::sin(2.0 * theta) / 2.0) / PI);
                }
                radius
                    * safe_sqrt(
                        (theta - super::crmath::sin(2.0 * theta) / 2.0
                            + param * pow3(super::crmath::sin(theta)))
                            / PI,
                    )
            }
        }
    }
}

/// ringMass (RocketComponent).
pub fn ring_mass(outer_radius: f64, inner_radius: f64, length: f64, density: f64) -> f64 {
    PI * jmax(pow2(outer_radius) - pow2(inner_radius), 0.0) * length * density
}

pub fn ring_volume(outer_radius: f64, inner_radius: f64, length: f64) -> f64 {
    ring_mass(outer_radius, inner_radius, length, 1.0)
}

/// RocketComponent.ringLongitudinalUnitInertia: about a transverse axis through the ring's CG.
pub fn ring_longitudinal_unit_inertia(outer_radius: f64, inner_radius: f64, length: f64) -> f64 {
    (3.0 * (pow2(inner_radius) + pow2(outer_radius)) + pow2(length)) / 12.0
}

/// RocketComponent.ringRotationalUnitInertia.
pub fn ring_rotational_unit_inertia(outer_radius: f64, inner_radius: f64) -> f64 {
    (pow2(inner_radius) + pow2(outer_radius)) / 2.0
}

pub fn ring_cg(outer_radius: f64, inner_radius: f64, x1: f64, x2: f64, density: f64) -> Coord {
    Coord::new(
        (x1 + x2) / 2.0,
        0.0,
        0.0,
        ring_mass(outer_radius, inner_radius, x2 - x1, density),
    )
}

/// NoseCone's own field.
#[derive(Clone, Copy, Debug)]
pub struct NoseData {
    pub flipped: bool,
}

/// Transition's fields; `nose` makes it a NoseCone.
#[derive(Clone, Debug)]
pub struct TransData {
    pub shape: Shape,
    pub shape_parameter: f64,
    pub clipped: bool,
    pub fore_radius: f64,
    pub aft_radius: f64,
    pub auto_fore_radius: bool,
    pub auto_aft_radius: bool,
    pub fore_shoulder_radius: f64,
    pub fore_shoulder_thickness: f64,
    pub fore_shoulder_length: f64,
    pub fore_shoulder_capped: bool,
    pub aft_shoulder_radius: f64,
    pub aft_shoulder_thickness: f64,
    pub aft_shoulder_length: f64,
    pub aft_shoulder_capped: bool,
    pub clip_length: f64,
    pub nose: Option<NoseData>,
}

/// BodyTube's fields.
#[derive(Clone, Debug)]
pub struct TubeData {
    pub outer_radius: f64,
    pub auto_radius: bool,
    pub ref_comp: Option<Id>,
    pub overhang: f64,
    pub acting_mount: bool,
    pub motor_config: Option<MotorConfig>,
}

fn filled_volume(r: f64, l: f64) -> f64 {
    PI * r * r * l
}

/// SymmetricComponent.calculateCG of one slice: a frustum's CG and its volume (without pi / 3).
fn calculate_cg(l: f64, r1: f64, r2: f64) -> Coord {
    let volume = l * (pow2(r1) + r1 * r2 + pow2(r2));
    let cg = if volume < EPSILON {
        l / 2.0
    } else {
        (l * (pow2(r1) + 2.0 * r1 * r2 + 3.0 * pow2(r2))) / (4.0 * (pow2(r1) + r1 * r2 + pow2(r2)))
    };
    Coord::new(cg, 0.0, 0.0, volume)
}

fn calculate_unit_rot_moi(r1: f64, r2: f64) -> f64 {
    if (r1 - r2).abs() < EPSILON {
        return (10.0 * pow2(r1)) / 6.0;
    }
    (jpow(r2, 5.0) - jpow(r1, 5.0)) / (jpow(r2, 3.0) - jpow(r1, 3.0))
}

fn calculate_long_moi_cone(h: f64, r: f64) -> f64 {
    let m = pow2(r) * h;
    3.0 * m * (pow2(r) / 20.0 + pow2(h) / 5.0)
}

/// A frustum's longitudinal inertia about its own CG: the difference of two cones sharing a tip.
fn calculate_long_moi(l: f64, r1: f64, r2: f64, cg: &Coord) -> f64 {
    let (mut r1, mut r2) = (r1, r2);
    if (r1 - r2).abs() < EPSILON {
        return (cg.w * (3.0 * pow2(r1) + pow2(l))) / 12.0;
    }
    let mut shift_cg = cg.x;
    if r1 > r2 {
        core::mem::swap(&mut r1, &mut r2);
        shift_cg = l - cg.x;
    }
    let h2 = (l * r2) / (r2 - r1);
    let h1 = (h2 * r1) / r2;
    let moi1 = calculate_long_moi_cone(h1, r1);
    let moi2 = calculate_long_moi_cone(h2, r2);
    let mut moi = moi2 - moi1;
    moi -= pow2(h1 + shift_cg) * cg.w;
    moi
}

impl Tree {
    // ---- data access ----

    pub fn sym(&self, id: Id) -> &SymData {
        match &self.nodes[id].k {
            Kind::Transition(s, _) | Kind::BodyTube(s, _) => s,
            _ => panic!("not a SymmetricComponent"),
        }
    }

    pub fn sym_mut(&mut self, id: Id) -> &mut SymData {
        match &mut self.nodes[id].k {
            Kind::Transition(s, _) | Kind::BodyTube(s, _) => s,
            _ => panic!("not a SymmetricComponent"),
        }
    }

    pub fn tr(&self, id: Id) -> &TransData {
        match &self.nodes[id].k {
            Kind::Transition(_, t) => t,
            _ => panic!("not a Transition"),
        }
    }

    pub fn tr_mut(&mut self, id: Id) -> &mut TransData {
        match &mut self.nodes[id].k {
            Kind::Transition(_, t) => t,
            _ => panic!("not a Transition"),
        }
    }

    pub fn tube(&self, id: Id) -> &TubeData {
        match &self.nodes[id].k {
            Kind::BodyTube(_, t) => t,
            _ => panic!("not a BodyTube"),
        }
    }

    pub fn tube_mut(&mut self, id: Id) -> &mut TubeData {
        match &mut self.nodes[id].k {
            Kind::BodyTube(_, t) => t,
            _ => panic!("not a BodyTube"),
        }
    }

    // ---- constructors ----

    pub fn new_transition(&mut self) -> Id {
        let t = TransData {
            shape: Shape::Conical,
            shape_parameter: 0.0,
            clipped: true,
            fore_radius: DEFAULT_RADIUS,
            aft_radius: DEFAULT_RADIUS,
            auto_fore_radius: true,
            auto_aft_radius: true,
            fore_shoulder_radius: 0.0,
            fore_shoulder_thickness: 0.0,
            fore_shoulder_length: 0.0,
            fore_shoulder_capped: false,
            aft_shoulder_radius: 0.0,
            aft_shoulder_thickness: 0.0,
            aft_shoulder_length: 0.0,
            aft_shoulder_capped: false,
            clip_length: -1.0,
            nose: None,
        };
        let id = self.alloc(
            Kind::Transition(Box::default(), Box::new(t)),
            AxialMethod::After,
        );
        self.nodes[id].b.length = DEFAULT_RADIUS * 3.0;
        id
    }

    pub fn new_nose_cone(&mut self, shape: Shape, length: f64, radius: f64) -> Id {
        let id = self.new_transition();
        self.tr_mut(id).nose = Some(NoseData { flipped: false });
        self.nodes[id].b.name = self.component_name(id);
        self.set_shape_type(id, shape);
        self.set_sym_thickness(id, 0.002, true);
        self.set_transition_length(id, length);
        self.set_clipped_raw(id, false);
        self.reset_fore_radius(id);
        self.set_aft_radius_automatic(id, false, false);
        self.set_aft_radius(id, radius, true);
        id
    }

    pub fn new_body_tube(&mut self, length: f64, radius: f64, thickness: f64) -> Id {
        let t = TubeData {
            outer_radius: jmax(radius, 0.0),
            auto_radius: false,
            ref_comp: None,
            overhang: 0.0,
            acting_mount: false,
            motor_config: None,
        };
        let mut s = SymData::new();
        s.filled = false;
        s.thickness = thickness;
        let id = self.alloc(Kind::BodyTube(Box::new(s), Box::new(t)), AxialMethod::After);
        self.nodes[id].b.length = jmax(length, 0.0);
        id
    }

    // ---- SymmetricComponent ----

    pub fn get_radius_at(&mut self, id: Id, x: f64) -> f64 {
        match self.nodes[id].k {
            Kind::Transition(..) => self.transition_radius_at(id, x),
            Kind::BodyTube(..) => self.tube_outer_radius(id),
            _ => panic!("getRadiusAt on a part that is not a SymmetricComponent"),
        }
    }

    /// RadialParent.getInnerRadiusAt: a body's, a coupler's or an inner tube's.
    pub fn get_inner_radius_at(&mut self, id: Id, x: f64) -> f64 {
        match self.nodes[id].k {
            Kind::Transition(..) => {
                let r = self.transition_radius_at(id, x);
                jmax(r - self.sym(id).thickness, 0.0)
            }
            Kind::BodyTube(..) => {
                if self.sym(id).filled {
                    return 0.0;
                }
                let r = self.tube_outer_radius(id);
                jmax(r - self.sym(id).thickness, 0.0)
            }
            Kind::Ring(_) => self.ring_inner_radius(id),
            _ => panic!("getInnerRadiusAt on a part that is not a RadialParent"),
        }
    }

    pub fn get_fore_radius(&mut self, id: Id) -> f64 {
        match self.nodes[id].k {
            Kind::Transition(..) => {
                if self.tr(id).auto_fore_radius {
                    let r = self.auto_fore_radius(id);
                    self.tr_mut(id).fore_radius = r;
                }
                self.tr(id).fore_radius
            }
            _ => self.tube_outer_radius(id),
        }
    }

    pub fn get_aft_radius(&mut self, id: Id) -> f64 {
        match self.nodes[id].k {
            Kind::Transition(..) => {
                if self.tr(id).auto_aft_radius {
                    let r = self.auto_aft_radius(id);
                    self.tr_mut(id).aft_radius = r;
                }
                self.tr(id).aft_radius
            }
            _ => self.tube_outer_radius(id),
        }
    }

    pub fn is_fore_radius_automatic(&self, id: Id) -> bool {
        match &self.nodes[id].k {
            Kind::Transition(_, t) => t.auto_fore_radius,
            Kind::BodyTube(_, t) => t.auto_radius,
            _ => false,
        }
    }

    pub fn is_aft_radius_automatic(&self, id: Id) -> bool {
        match &self.nodes[id].k {
            Kind::Transition(_, t) => t.auto_aft_radius,
            Kind::BodyTube(_, t) => t.auto_radius,
            _ => false,
        }
    }

    /// The radius this part offers the part behind it, or -1 when it has none to give.
    pub fn front_auto_radius(&mut self, id: Id) -> f64 {
        match self.nodes[id].k {
            Kind::Transition(..) => {
                if self.is_aft_radius_automatic(id) {
                    return -1.0;
                }
                self.get_aft_radius(id)
            }
            _ => {
                if self.tube(id).auto_radius {
                    return match self.previous_symmetric(id) {
                        Some(c) => self.front_auto_radius(c),
                        None => -1.0,
                    };
                }
                self.tube_outer_radius(id)
            }
        }
    }

    pub fn rear_auto_radius(&mut self, id: Id) -> f64 {
        match self.nodes[id].k {
            Kind::Transition(..) => {
                if self.is_fore_radius_automatic(id) {
                    return -1.0;
                }
                self.get_fore_radius(id)
            }
            _ => {
                if self.tube(id).auto_radius {
                    return match self.next_symmetric(id) {
                        Some(c) => self.rear_auto_radius(c),
                        None => -1.0,
                    };
                }
                self.tube_outer_radius(id)
            }
        }
    }

    pub fn uses_previous_comp_automatic(&mut self, id: Id) -> bool {
        match self.nodes[id].k {
            Kind::Transition(..) => self.is_fore_radius_automatic(id),
            _ => {
                let (auto, reference) = (self.tube(id).auto_radius, self.tube(id).ref_comp);
                auto && reference == self.previous_symmetric(id)
            }
        }
    }

    pub fn uses_next_comp_automatic(&mut self, id: Id) -> bool {
        match self.nodes[id].k {
            Kind::Transition(..) => self.is_aft_radius_automatic(id),
            _ => {
                let (auto, reference) = (self.tube(id).auto_radius, self.tube(id).ref_comp);
                auto && reference == self.next_symmetric(id)
            }
        }
    }

    /// BodyComponent.setLength.
    pub fn set_body_length(&mut self, id: Id, length: f64) {
        if self.nodes[id].b.length == length {
            return;
        }
        self.nodes[id].b.length = jmax(length, 0.0);
        self.fire(id, BOTH_CHANGE);
    }

    pub fn max_radius(&mut self, id: Id) -> f64 {
        let fore = self.get_fore_radius(id);
        let aft = self.get_aft_radius(id);
        mmax(fore, aft)
    }

    pub fn sym_thickness(&mut self, id: Id) -> f64 {
        if self.sym(id).filled {
            let fore = self.get_fore_radius(id);
            let aft = self.get_aft_radius(id);
            return jmax(fore, aft);
        }
        self.sym(id).thickness
    }

    pub fn set_sym_thickness(&mut self, id: Id, thickness: f64, do_clamping: bool) {
        if self.sym(id).thickness == thickness && !self.sym(id).filled {
            return;
        }
        let t = if do_clamping {
            let max = self.max_radius(id);
            clamp(thickness, 0.0, max)
        } else {
            thickness
        };
        let s = self.sym_mut(id);
        s.thickness = t;
        s.filled = false;
        self.fire(id, MASS_CHANGE);
    }

    pub fn set_filled(&mut self, id: Id, filled: bool) {
        if self.sym(id).filled == filled {
            return;
        }
        self.sym_mut(id).filled = filled;
        self.fire(id, MASS_CHANGE);
    }

    pub fn sym_volume(&mut self, id: Id) -> f64 {
        if self.sym(id).volume.is_nan() {
            self.calculate_properties(id);
        }
        self.sym(id).volume
    }

    pub fn sym_cg(&mut self, id: Id) -> Coord {
        if self.sym(id).cg.is_none() {
            self.calculate_properties(id);
        }
        self.sym(id).cg.expect("CG after calculateProperties")
    }

    /// getFullVolume: the volume as if filled, which the slender-body CP reads.
    pub fn full_volume(&mut self, id: Id) -> f64 {
        if self.sym(id).full_volume.is_nan() {
            self.calculate_properties(id);
        }
        self.sym(id).full_volume
    }

    /// getComponentWetArea: the outer surface, for skin friction.
    pub fn wet_area(&mut self, id: Id) -> f64 {
        if self.is_body_tube(id) {
            let r = self.tube_outer_radius(id);
            let l = self.get_length(id);
            return PI * r * 2.0 * l;
        }
        if self.sym(id).wet_area.is_nan() {
            self.calculate_properties(id);
        }
        self.sym(id).wet_area
    }

    /// getComponentPlanformArea: the side silhouette's area.
    pub fn planform_area(&mut self, id: Id) -> f64 {
        if self.is_body_tube(id) {
            let r = self.tube_outer_radius(id);
            let l = self.get_length(id);
            return r * 2.0 * l;
        }
        if self.sym(id).plan_area.is_nan() {
            self.calculate_properties(id);
        }
        self.sym(id).plan_area
    }

    /// getComponentPlanformCenter: the silhouette's centroid along the axis, where body lift acts.
    pub fn planform_center(&mut self, id: Id) -> f64 {
        if self.sym(id).plan_center.is_nan() {
            self.calculate_properties(id);
        }
        self.sym(id).plan_center
    }

    pub fn sym_long_unit_inertia(&mut self, id: Id) -> f64 {
        if self.sym(id).long_unit_inertia.is_nan() {
            self.calculate_properties(id);
        }
        self.sym(id).long_unit_inertia
    }

    pub fn sym_rot_unit_inertia(&mut self, id: Id) -> f64 {
        if self.sym(id).rot_unit_inertia.is_nan() {
            self.calculate_properties(id);
        }
        self.sym(id).rot_unit_inertia
    }

    /// The x extent of getInstanceBoundingBox: the length, after reading both end radii.
    pub fn sym_box_x(&mut self, id: Id) -> (f64, f64) {
        let length = self.get_length(id);
        self.get_fore_radius(id);
        self.get_aft_radius(id);
        (jmin(0.0, length), jmax(0.0, length))
    }

    fn calculate_properties(&mut self, id: Id) {
        self.sym_calculate_properties(id);
        if self.is_transition(id) {
            self.transition_calculate_properties(id);
        }
    }

    /// SymmetricComponent.calculateProperties: volume, CG, unit inertias, and the full volume and planform.
    fn sym_calculate_properties(&mut self, id: Id) {
        {
            let s = self.sym_mut(id);
            s.wet_area = 0.0;
            s.plan_area = 0.0;
            s.plan_center = 0.0;
            s.full_volume = 0.0;
            s.volume = 0.0;
            s.long_unit_inertia = 0.0;
            s.rot_unit_inertia = 0.0;
            s.cg = Some(Coord::ZERO);
        }
        let mut cgx = 0.0;
        if self.get_length(id) < EPSILON {
            return;
        }
        let (mut volume, mut full_volume, mut rot, mut long) = (0.0, 0.0, 0.0, 0.0);
        let (mut wet_area, mut plan_area, mut plan_center) = (0.0, 0.0, 0.0);
        for n in 0..DIVISIONS {
            let length = self.get_length(id);
            let x1 = (f64::from(n) * length) / f64::from(DIVISIONS);
            let length = self.get_length(id);
            let x2 = (f64::from(n + 1) * length) / f64::from(DIVISIONS);
            let l = x2 - x1;
            let r1o = self.get_radius_at(id, x1);
            let r2o = self.get_radius_at(id, x2);
            let hyp = hypot(r2o - r1o, l);
            let height = (self.sym(id).thickness * hyp) / l;
            let (r1i, r2i) = if self.sym(id).filled {
                (0.0, 0.0)
            } else {
                (mmax(r1o - height, 0.0), mmax(r2o - height, 0.0))
            };
            let full_cg = calculate_cg(l, r1o, r2o);
            let inner_cg = calculate_cg(l, r1i, r2i);
            let dv = full_cg.w - inner_cg.w;
            let dcg = if dv == 0.0 {
                l / 2.0
            } else {
                (full_cg.x * full_cg.w - inner_cg.x * inner_cg.w) / dv
            };
            let dcgx = dv * (x1 + dcg);
            let ixx_outer = calculate_unit_rot_moi(r1o, r2o);
            let ixx_inner = calculate_unit_rot_moi(r1i, r2i);
            let ixx = ixx_outer * full_cg.w - ixx_inner * inner_cg.w;
            let mut iyy = calculate_long_moi(l, r1o, r2o, &full_cg)
                - calculate_long_moi(l, r1i, r2i, &inner_cg);
            iyy += dv * pow2(x1 + dcg);
            volume += dv;
            full_volume += full_cg.w;
            cgx += dcgx;
            rot += ixx;
            long += iyy;
            wet_area += (r1o + r2o) * f64::sqrt(pow2(r1o - r2o) + pow2(l));
            let da = l * (r1o + r2o);
            plan_area += da;
            let plan_moment = da * x1 + 2.0 * pow2(l) * (r1o / 6.0 + r2o / 3.0);
            plan_center += plan_moment;
        }
        if plan_area > 0.0 {
            plan_center /= plan_area;
        }
        rot /= volume;
        long /= volume;
        volume *= PI / 3.0;
        full_volume *= PI / 3.0;
        wet_area *= PI;
        cgx *= PI / 3.0;
        rot *= 3.0 / 10.0;
        let cg = if volume < 0.0000000001 {
            volume = 0.0;
            let length = self.get_length(id);
            Coord::new(length / 2.0, 0.0, 0.0, 0.0)
        } else {
            Coord::new(
                cgx / volume,
                0.0,
                0.0,
                self.nodes[id].b.material.density * volume,
            )
        };
        if equals(volume, 0.0) {
            rot = 0.0;
            long = 0.0;
        } else {
            // Shifted to the CG.
            long -= pow2(cg.x);
        }
        let s = self.sym_mut(id);
        s.volume = volume;
        s.full_volume = full_volume;
        s.rot_unit_inertia = rot;
        s.long_unit_inertia = long;
        s.wet_area = wet_area;
        s.plan_area = plan_area;
        s.plan_center = plan_center;
        s.cg = Some(cg);
    }

    pub fn sym_clear_caches(&mut self, id: Id) {
        let s = self.sym_mut(id);
        s.wet_area = f64::NAN;
        s.plan_area = f64::NAN;
        s.plan_center = f64::NAN;
        s.full_volume = f64::NAN;
        s.volume = f64::NAN;
        s.cg = None;
        s.long_unit_inertia = f64::NAN;
        s.rot_unit_inertia = f64::NAN;
    }

    /// getPreviousSymmetricComponent: the nearest in-line body part before this one, looking back through earlier
    /// stages (or earlier children of the tube carrying this part's pod), then into any pod hanging off it.
    pub fn previous_symmetric(&mut self, id: Id) -> Option<Id> {
        let parent = self.parent(id)?;
        let grand_parent = self.parent(parent)?;
        let mut search_parent_index = self.index_in_parent(parent).map_or(-1, |i| i as isize);
        let mut search_sibling_index = self.index_in_parent(id).map_or(-1, |i| i as isize) - 1;
        while 0 <= search_parent_index {
            let search_parent = self.nodes[grand_parent].children[search_parent_index as usize];
            if self.is_assembly(search_parent) {
                while 0 <= search_sibling_index {
                    let sibling = self.nodes[search_parent].children[search_sibling_index as usize];
                    if self.is_symmetric(sibling) && self.inline(id, sibling) {
                        return self.previous_in_assembly(Some(sibling), Some(sibling), 0.0);
                    }
                    search_sibling_index -= 1;
                }
            }
            search_parent_index -= 1;
            if 0 <= search_parent_index {
                let p = self.nodes[grand_parent].children[search_parent_index as usize];
                search_sibling_index = self.child_count(p) as isize - 1;
            }
        }
        // This part may sit in an assembly in line with the body part that carries it.
        if self.is_symmetric(grand_parent) && self.inline(id, grand_parent) {
            let a = self.get_axial_offset_as(parent, AxialMethod::Top);
            let b = self.get_axial_offset_as(id, AxialMethod::Top);
            if a + b > 0.0 {
                return Some(grand_parent);
            }
            return self.previous_symmetric(grand_parent);
        }
        None
    }

    /// getPreviousSymmetricComponentFromComponentAssembly: a wider in-line pod flush with the candidate's end wins.
    fn previous_in_assembly(
        &mut self,
        parent: Option<Id>,
        previous: Option<Id>,
        flush_offset: f64,
    ) -> Option<Id> {
        let Some(previous) = previous else {
            return parent;
        };
        let Some(parent) = parent else {
            return Some(previous);
        };
        let mut max_radius = if self.is_aft_radius_automatic(previous) {
            0.0
        } else {
            self.get_aft_radius(previous)
        };
        let mut previous_component = Some(previous);
        for assembly in self.children(parent) {
            if !self.is_assembly(assembly) || self.child_count(assembly) == 0 {
                continue;
            }
            let last_child = *self.nodes[assembly].children.last().expect("children");
            if !(self.is_symmetric(last_child) && self.inline(parent, last_child)) {
                continue;
            }
            let flush_deviation =
                flush_offset + self.get_axial_offset_as(assembly, AxialMethod::Bottom);
            if equals(flush_deviation, 0.0) && !self.is_aft_radius_automatic(last_child) {
                let aft = self.get_aft_radius(last_child);
                if aft > max_radius {
                    previous_component = Some(last_child);
                    max_radius = self.get_aft_radius(last_child);
                }
            }
            previous_component =
                self.previous_in_assembly(Some(last_child), previous_component, flush_deviation);
            if let Some(pc) = previous_component
                && !self.is_aft_radius_automatic(pc)
            {
                max_radius = self.get_aft_radius(pc);
            }
        }
        previous_component
    }

    pub fn next_symmetric(&mut self, id: Id) -> Option<Id> {
        let parent = self.parent(id)?;
        let grand_parent = self.parent(parent)?;
        let mut search_parent_index = self.index_in_parent(parent).map_or(-1, |i| i as isize);
        let mut search_sibling_index = self.index_in_parent(id).map_or(-1, |i| i as isize) + 1;
        while search_parent_index < self.child_count(grand_parent) as isize {
            let search_parent = self.nodes[grand_parent].children[search_parent_index as usize];
            if self.is_assembly(search_parent) {
                while search_sibling_index < self.child_count(search_parent) as isize {
                    let sibling = self.nodes[search_parent].children[search_sibling_index as usize];
                    if self.is_symmetric(sibling) && self.inline(id, sibling) {
                        return self.next_in_assembly(Some(sibling), Some(sibling), 0.0);
                    }
                    search_sibling_index += 1;
                }
            }
            search_parent_index += 1;
            search_sibling_index = 0;
        }
        // A pod hanging off this part may be in line with it.
        for child in self.children(id) {
            if !self.is_assembly(child) {
                continue;
            }
            for grandchild in self.children(child) {
                if self.is_symmetric(grandchild) && self.inline(id, grandchild) {
                    let a = self.get_axial_offset_as(parent, AxialMethod::Bottom);
                    let b = self.get_axial_offset_as(id, AxialMethod::Bottom);
                    if a + b < 0.0 {
                        return Some(grandchild);
                    }
                    return self.next_symmetric(grandchild);
                }
            }
        }
        None
    }

    /// getNextSymmetricComponentFromComponentAssembly: a wider in-line pod flush with the candidate's front wins.
    fn next_in_assembly(
        &mut self,
        parent: Option<Id>,
        next: Option<Id>,
        flush_offset: f64,
    ) -> Option<Id> {
        let Some(next) = next else { return parent };
        let Some(parent) = parent else {
            return Some(next);
        };
        let mut max_radius = if self.is_fore_radius_automatic(next) {
            0.0
        } else {
            self.get_fore_radius(next)
        };
        let mut next_component = Some(next);
        for assembly in self.children(parent) {
            if !self.is_assembly(assembly) || self.child_count(assembly) == 0 {
                continue;
            }
            let first_child = self.nodes[assembly].children[0];
            if !(self.is_symmetric(first_child) && self.inline(parent, first_child)) {
                continue;
            }
            let flush_deviation =
                flush_offset + self.get_axial_offset_as(assembly, AxialMethod::Top);
            if equals(flush_deviation, 0.0) && !self.is_fore_radius_automatic(first_child) {
                let fore = self.get_fore_radius(first_child);
                if fore > max_radius {
                    next_component = Some(first_child);
                    max_radius = self.get_fore_radius(first_child);
                }
            }
            next_component =
                self.next_in_assembly(Some(first_child), next_component, flush_deviation);
            if let Some(nc) = next_component
                && !self.is_fore_radius_automatic(nc)
            {
                max_radius = self.get_fore_radius(nc);
            }
        }
        next_component
    }

    /// SymmetricComponent.inline: siblings are in line; otherwise each side's pod or booster set must sit on the axis.
    /// A candidate in a pod hanging off this automatic-radius part is refused, which keeps the radius search finite.
    fn inline(&mut self, id: Id, candidate: Id) -> bool {
        if self.parent(id) == self.parent(candidate) {
            return true;
        }
        let own = match self.parent(id) {
            Some(p) => self.ring_radius_for(p, id),
            None => None,
        };
        if let Some(own) = own
            && !equals(own, 0.0)
        {
            return false;
        }
        if let Some(cp) = self.parent(candidate)
            && self.is_ring_assembly(cp)
        {
            if self.parent(cp) == Some(id)
                && (self.is_aft_radius_automatic(id) || self.is_fore_radius_automatic(id))
            {
                return false;
            }
            let r = self.ring_radius_for(cp, candidate).expect("ring radius");
            return equals(r, 0.0);
        }
        true
    }

    // ---- Transition ----

    /// Transition.setLength.
    pub fn set_transition_length(&mut self, id: Id, length: f64) {
        if self.nodes[id].b.length == length {
            return;
        }
        self.set_body_length(id, length);
    }

    fn auto_fore_radius(&mut self, id: Id) -> f64 {
        match self.previous_symmetric(id) {
            Some(c) => self.front_auto_radius(c),
            None => DEFAULT_RADIUS,
        }
    }

    fn auto_aft_radius(&mut self, id: Id) -> f64 {
        match self.next_symmetric(id) {
            Some(c) => self.rear_auto_radius(c),
            None => DEFAULT_RADIUS,
        }
    }

    fn auto_fore_thickness(&mut self, id: Id) -> f64 {
        match self.previous_symmetric(id) {
            Some(c) => self.sym_thickness(c),
            None => self.sym_thickness(id),
        }
    }

    fn auto_aft_thickness(&mut self, id: Id) -> f64 {
        match self.next_symmetric(id) {
            Some(c) => self.sym_thickness(c),
            None => self.sym_thickness(id),
        }
    }

    pub fn set_fore_radius(&mut self, id: Id, radius: f64, do_clamping: bool) {
        let t = self.tr(id);
        if t.fore_radius == radius && !t.auto_fore_radius {
            return;
        }
        let t = self.tr_mut(id);
        t.auto_fore_radius = false;
        t.fore_radius = jmax(radius, 0.0);
        let (fore, aft) = (t.fore_radius, t.aft_radius);
        let s = self.sym_mut(id);
        if do_clamping && s.thickness > fore && s.thickness > aft {
            s.thickness = jmax(fore, aft);
        }
        self.fire(id, BOTH_CHANGE);
        let r = self.tr(id).fore_shoulder_radius;
        self.set_fore_shoulder_radius(id, r, do_clamping);
    }

    pub fn set_fore_radius_automatic(&mut self, id: Id, auto: bool, sanity_check: bool) {
        let auto = if sanity_check {
            auto && self.can_use_previous_comp_automatic(id)
        } else {
            auto
        };
        if self.tr(id).auto_fore_radius == auto {
            return;
        }
        self.tr_mut(id).auto_fore_radius = auto;
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_aft_radius(&mut self, id: Id, radius: f64, do_clamping: bool) {
        let t = self.tr(id);
        if t.aft_radius == radius && !t.auto_aft_radius {
            return;
        }
        let t = self.tr_mut(id);
        t.auto_aft_radius = false;
        t.aft_radius = jmax(radius, 0.0);
        let (fore, aft) = (t.fore_radius, t.aft_radius);
        let s = self.sym_mut(id);
        if do_clamping && s.thickness > fore && s.thickness > aft {
            s.thickness = jmax(fore, aft);
        }
        self.fire(id, BOTH_CHANGE);
        let r = self.tr(id).aft_shoulder_radius;
        self.set_aft_shoulder_radius(id, r, true);
    }

    pub fn set_aft_radius_automatic(&mut self, id: Id, auto: bool, sanity_check: bool) {
        let auto = if sanity_check {
            auto && self.can_use_next_comp_automatic(id)
        } else {
            auto
        };
        if self.tr(id).auto_aft_radius == auto {
            return;
        }
        self.tr_mut(id).auto_aft_radius = auto;
        self.fire(id, BOTH_CHANGE);
    }

    fn can_use_previous_comp_automatic(&mut self, id: Id) -> bool {
        match self.previous_symmetric(id) {
            None => false,
            Some(r) => !self.uses_next_comp_automatic(r),
        }
    }

    fn can_use_next_comp_automatic(&mut self, id: Id) -> bool {
        match self.next_symmetric(id) {
            None => false,
            Some(r) => !self.uses_previous_comp_automatic(r),
        }
    }

    pub fn set_shape_type(&mut self, id: Id, shape: Shape) {
        if self.tr(id).shape == shape {
            return;
        }
        let t = self.tr_mut(id);
        t.shape = shape;
        t.clipped = shape.can_clip();
        t.shape_parameter = shape.default_parameter();
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_shape_parameter(&mut self, id: Id, n: f64) {
        let t = self.tr_mut(id);
        if t.shape_parameter == n {
            return;
        }
        t.shape_parameter = clamp(n, t.shape.min_parameter(), t.shape.max_parameter());
        self.fire(id, BOTH_CHANGE);
    }

    pub fn is_clipped(&self, id: Id) -> bool {
        let t = self.tr(id);
        if t.nose.is_some() || !t.shape.can_clip() {
            return false;
        }
        t.clipped
    }

    /// Transition.setClipped; a nose cone's own setter does nothing.
    pub fn set_clipped(&mut self, id: Id, c: bool) {
        if self.tr(id).nose.is_some() {
            return;
        }
        self.set_clipped_raw(id, c);
    }

    fn set_clipped_raw(&mut self, id: Id, c: bool) {
        if self.tr(id).clipped == c {
            return;
        }
        self.tr_mut(id).clipped = c;
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_fore_shoulder_radius(&mut self, id: Id, radius: f64, do_clamping: bool) {
        let mut r = radius;
        if do_clamping {
            let fore = self.get_fore_radius(id);
            r = jmin(r, fore);
        }
        if equals(self.tr(id).fore_shoulder_radius, r) {
            return;
        }
        let t = self.tr_mut(id);
        t.fore_shoulder_radius = r;
        if do_clamping {
            t.fore_shoulder_thickness = jmin(t.fore_shoulder_radius, t.fore_shoulder_thickness);
        }
        self.fire(id, MASS_CHANGE);
    }

    pub fn set_fore_shoulder_thickness(&mut self, id: Id, t: f64) {
        if equals(self.tr(id).fore_shoulder_thickness, t) {
            return;
        }
        self.tr_mut(id).fore_shoulder_thickness = t;
        self.fire(id, MASS_CHANGE);
    }

    /// A shoulder grown from zero is seeded with the neighbor's radius and wall.
    pub fn set_fore_shoulder_length(&mut self, id: Id, length: f64) {
        if equals(self.tr(id).fore_shoulder_length, length) {
            return;
        }
        if equals(length, 0.0) {
            self.tr_mut(id).fore_shoulder_length = 0.0;
            self.set_fore_shoulder_radius(id, 0.0, true);
            self.set_fore_shoulder_thickness(id, 0.0);
            self.set_fore_shoulder_capped(id, false);
        } else if equals(self.tr(id).fore_shoulder_length, 0.0) {
            let wall_thickness = self.auto_fore_thickness(id);
            let radius = self.auto_fore_radius(id);
            self.tr_mut(id).fore_shoulder_length = length;
            if equals(self.tr(id).fore_shoulder_radius, 0.0) {
                self.set_fore_shoulder_radius(id, radius - wall_thickness, true);
            }
            if equals(self.tr(id).fore_shoulder_thickness, 0.0) {
                self.set_fore_shoulder_thickness(id, wall_thickness);
            }
            self.set_fore_shoulder_capped(id, true);
        } else {
            self.tr_mut(id).fore_shoulder_length = length;
        }
        self.fire(id, MASS_CHANGE);
    }

    pub fn set_fore_shoulder_capped(&mut self, id: Id, capped: bool) {
        if self.tr(id).fore_shoulder_capped == capped {
            return;
        }
        self.tr_mut(id).fore_shoulder_capped = capped;
        self.fire(id, MASS_CHANGE);
    }

    pub fn set_aft_shoulder_radius(&mut self, id: Id, radius: f64, do_clamping: bool) {
        let mut r = radius;
        if do_clamping {
            let aft = self.get_aft_radius(id);
            r = jmin(r, aft);
        }
        if equals(self.tr(id).aft_shoulder_radius, r) {
            return;
        }
        let t = self.tr_mut(id);
        t.aft_shoulder_radius = r;
        if do_clamping {
            t.aft_shoulder_thickness = jmin(t.aft_shoulder_radius, t.aft_shoulder_thickness);
        }
        self.fire(id, MASS_CHANGE);
    }

    pub fn set_aft_shoulder_thickness(&mut self, id: Id, t: f64) {
        if equals(self.tr(id).aft_shoulder_thickness, t) {
            return;
        }
        self.tr_mut(id).aft_shoulder_thickness = t;
        self.fire(id, MASS_CHANGE);
    }

    pub fn set_aft_shoulder_length(&mut self, id: Id, length: f64) {
        if equals(self.tr(id).aft_shoulder_length, length) {
            return;
        }
        if equals(length, 0.0) {
            self.tr_mut(id).aft_shoulder_length = 0.0;
            self.set_aft_shoulder_radius(id, 0.0, true);
            self.set_aft_shoulder_thickness(id, 0.0);
            self.set_aft_shoulder_capped(id, false);
        } else if equals(self.tr(id).aft_shoulder_length, 0.0) {
            let wall_thickness = self.auto_aft_thickness(id);
            let radius = self.auto_aft_radius(id);
            self.tr_mut(id).aft_shoulder_length = length;
            if equals(self.tr(id).aft_shoulder_radius, 0.0) {
                self.set_aft_shoulder_radius(id, radius - wall_thickness, true);
            }
            if equals(self.tr(id).aft_shoulder_thickness, 0.0) {
                self.set_aft_shoulder_thickness(id, wall_thickness);
            }
            self.set_aft_shoulder_capped(id, true);
        } else {
            self.tr_mut(id).aft_shoulder_length = length;
        }
        self.fire(id, MASS_CHANGE);
    }

    pub fn set_aft_shoulder_capped(&mut self, id: Id, capped: bool) {
        if self.tr(id).aft_shoulder_capped == capped {
            return;
        }
        self.tr_mut(id).aft_shoulder_capped = capped;
        self.fire(id, MASS_CHANGE);
    }

    fn transition_radius_at(&mut self, id: Id, x: f64) -> f64 {
        if x < 0.0 {
            return self.get_fore_radius(id);
        }
        let length = self.nodes[id].b.length;
        if x >= length {
            return self.get_aft_radius(id);
        }
        let mut r1 = self.get_fore_radius(id);
        let mut r2 = self.get_aft_radius(id);
        if r1 == r2 {
            return r1;
        }
        let mut x = x;
        if r1 > r2 {
            x = length - x;
            core::mem::swap(&mut r1, &mut r2);
        }
        if self.is_clipped(id) {
            if self.tr(id).clip_length < 0.0 {
                self.calculate_clip(id, r1, r2);
            }
            let t = self.tr(id);
            return t.shape.get_radius(
                t.clip_length + x,
                r2,
                t.clip_length + length,
                t.shape_parameter,
            );
        }
        let t = self.tr(id);
        r1 + t.shape.get_radius(x, r2 - r1, length, t.shape_parameter)
    }

    fn calculate_clip(&mut self, id: Id, r1: f64, r2: f64) {
        let length = self.nodes[id].b.length;
        let (mut r1, mut r2) = (r1, r2);
        let mut min = 0.0;
        let mut max = length;
        if r1 >= r2 {
            core::mem::swap(&mut r1, &mut r2);
        }
        let t = self.tr_mut(id);
        if r1 == 0.0 || length <= 0.0 {
            t.clip_length = 0.0;
            return;
        }
        let mut n = 0;
        while t.shape.get_radius(max, r2, max + length, t.shape_parameter) - r1 < 0.0 {
            min = max;
            max *= 2.0;
            n += 1;
            if n > 10 {
                break;
            }
        }
        loop {
            t.clip_length = (min + max) / 2.0;
            if max - min < CLIP_PRECISION {
                return;
            }
            let val =
                t.shape
                    .get_radius(t.clip_length, r2, t.clip_length + length, t.shape_parameter);
            if val - r1 > 0.0 {
                max = t.clip_length;
            } else {
                min = t.clip_length;
            }
        }
    }

    /// Transition.calculateProperties after SymmetricComponent's: the body, then shoulders and caps, by mass.
    fn transition_calculate_properties(&mut self, id: Id) {
        let t = self.tr(id).clone();
        if !(t.fore_shoulder_length > MINFEATURE || t.aft_shoulder_length > MINFEATURE) {
            return;
        }
        let density = self.nodes[id].b.material.density;
        let length = self.get_length(id);
        let s = self.sym(id);
        let trans_volume = s.volume;
        let mut trans_long_moi = s.long_unit_inertia * trans_volume;
        let trans_rot_moi = s.rot_unit_inertia * trans_volume;
        let trans_cg = s.cg.expect("transition CG");

        let (mut fore_cap_volume, mut fore_cap_cg, mut fore_cap_long, mut fore_cap_rot) =
            (0.0, Coord::ZERO, 0.0, 0.0);
        if t.fore_shoulder_capped {
            let ir = jmax(t.fore_shoulder_radius - t.fore_shoulder_thickness, 0.0);
            fore_cap_cg = ring_cg(
                ir,
                0.0,
                -t.fore_shoulder_length,
                t.fore_shoulder_thickness - t.fore_shoulder_length,
                density,
            );
            fore_cap_volume = ring_volume(ir, 0.0, t.fore_shoulder_thickness);
            fore_cap_long = ring_longitudinal_unit_inertia(ir, 0.0, t.fore_shoulder_thickness)
                * fore_cap_volume;
            fore_cap_rot += ring_rotational_unit_inertia(ir, 0.0) * fore_cap_volume;
        }

        let (mut fore_sh_volume, mut fore_sh_cg, mut fore_sh_long, mut fore_sh_rot) =
            (0.0, Coord::ZERO, 0.0, 0.0);
        if t.fore_shoulder_length > MINFEATURE {
            let or = t.fore_shoulder_radius;
            let ir = jmax(t.fore_shoulder_radius - t.fore_shoulder_thickness, 0.0);
            fore_sh_cg = ring_cg(
                t.fore_shoulder_radius,
                ir,
                -t.fore_shoulder_length,
                0.0,
                density,
            );
            fore_sh_volume = ring_volume(or, ir, t.fore_shoulder_length);
            fore_sh_long =
                ring_longitudinal_unit_inertia(or, ir, t.fore_shoulder_length) * fore_sh_volume;
            fore_sh_rot = ring_rotational_unit_inertia(or, ir) * fore_sh_volume;
        }

        let (mut aft_sh_volume, mut aft_sh_cg, mut aft_sh_long, mut aft_sh_rot) =
            (0.0, Coord::ZERO, 0.0, 0.0);
        if t.aft_shoulder_length > MINFEATURE {
            let or = t.aft_shoulder_radius;
            let ir = jmax(t.aft_shoulder_radius - t.aft_shoulder_thickness, 0.0);
            aft_sh_cg = ring_cg(
                t.aft_shoulder_radius,
                ir,
                length,
                length + t.aft_shoulder_length,
                density,
            );
            aft_sh_volume = ring_volume(or, ir, t.aft_shoulder_length);
            aft_sh_long =
                ring_longitudinal_unit_inertia(or, ir, t.aft_shoulder_length) * aft_sh_volume;
            aft_sh_rot = ring_rotational_unit_inertia(or, ir) * aft_sh_volume;
        }

        let (mut aft_cap_volume, mut aft_cap_cg, mut aft_cap_long, mut aft_cap_rot) =
            (0.0, Coord::ZERO, 0.0, 0.0);
        if t.aft_shoulder_capped {
            let ir = jmax(t.aft_shoulder_radius - t.aft_shoulder_thickness, 0.0);
            aft_cap_cg = ring_cg(
                ir,
                0.0,
                length + t.aft_shoulder_length - t.aft_shoulder_thickness,
                length + t.aft_shoulder_length,
                density,
            );
            aft_cap_volume = ring_volume(ir, 0.0, t.aft_shoulder_thickness);
            // OpenRocket takes the aft cap's longitudinal inertia with the fore shoulder's thickness.
            aft_cap_long =
                ring_longitudinal_unit_inertia(ir, 0.0, t.fore_shoulder_thickness) * aft_cap_volume;
            aft_cap_rot = ring_rotational_unit_inertia(ir, 0.0) * aft_cap_volume;
        }

        let volume =
            fore_cap_volume + fore_sh_volume + trans_volume + aft_sh_volume + aft_cap_volume;
        let cgx = fore_cap_cg.x * fore_cap_cg.w
            + fore_sh_cg.x * fore_sh_cg.w
            + trans_cg.x * trans_cg.w
            + aft_sh_cg.x * aft_sh_cg.w
            + aft_cap_cg.x * aft_cap_cg.w;
        let mass = fore_cap_cg.w + fore_sh_cg.w + trans_cg.w + aft_sh_cg.w + aft_cap_cg.w;
        let s = self.sym_mut(id);
        s.volume = volume;
        if mass < EPSILON {
            s.cg = Some(Coord::ZERO);
            s.long_unit_inertia = 0.0;
            s.rot_unit_inertia = 0.0;
            return;
        }
        let cg = Coord::new(cgx / mass, 0.0, 0.0, mass);
        s.cg = Some(cg);
        fore_cap_long += pow2(cg.x - fore_cap_cg.x) * fore_cap_volume;
        fore_sh_long += pow2(cg.x - fore_sh_cg.x) * fore_sh_volume;
        trans_long_moi += pow2(cg.x - trans_cg.x) * trans_volume;
        aft_sh_long += pow2(cg.x - aft_sh_cg.x) * aft_sh_volume;
        aft_cap_long += pow2(cg.x - aft_cap_cg.x) * aft_cap_volume;
        let long_moi = fore_cap_long + fore_sh_long + trans_long_moi + aft_sh_long + aft_cap_long;
        s.long_unit_inertia = long_moi / volume;
        let rot_moi = fore_cap_rot + fore_sh_rot + trans_rot_moi + aft_sh_rot + aft_cap_rot;
        s.rot_unit_inertia = rot_moi / volume;
    }

    // ---- NoseCone ----

    fn flipped(&self, id: Id) -> bool {
        self.tr(id).nose.is_some_and(|n| n.flipped)
    }

    pub fn nose_base_radius(&mut self, id: Id) -> f64 {
        if self.flipped(id) {
            self.get_fore_radius(id)
        } else {
            self.get_aft_radius(id)
        }
    }

    pub fn set_base_radius_automatic(&mut self, id: Id, auto: bool) {
        if self.flipped(id) {
            self.set_fore_radius_automatic(id, auto, false);
        } else {
            self.set_aft_radius_automatic(id, auto, false);
        }
    }

    pub fn set_shoulder_length(&mut self, id: Id, length: f64) {
        if self.flipped(id) {
            self.set_fore_shoulder_length(id, length);
        } else {
            self.set_aft_shoulder_length(id, length);
        }
    }

    pub fn set_shoulder_radius(&mut self, id: Id, radius: f64, do_clamping: bool) {
        if self.flipped(id) {
            self.set_fore_shoulder_radius(id, radius, do_clamping);
        } else {
            self.set_aft_shoulder_radius(id, radius, do_clamping);
        }
    }

    pub fn set_shoulder_thickness(&mut self, id: Id, thickness: f64) {
        if self.flipped(id) {
            self.set_fore_shoulder_thickness(id, thickness);
        } else {
            self.set_aft_shoulder_thickness(id, thickness);
        }
    }

    pub fn set_shoulder_capped(&mut self, id: Id, capped: bool) {
        if self.flipped(id) {
            self.set_fore_shoulder_capped(id, capped);
        } else {
            self.set_aft_shoulder_capped(id, capped);
        }
    }

    pub fn is_flipped(&self, id: Id) -> bool {
        self.flipped(id)
    }

    /// NoseCone.setFlipped: moves the base and shoulder to the other end through the clamping setters.
    pub fn set_flipped(&mut self, id: Id, flipped: bool, sanity_check: bool) {
        if self.flipped(id) == flipped {
            return;
        }
        let previous_bypass = self.nodes[id].b.bypass;
        self.nodes[id].b.bypass = true;
        if flipped {
            let r = self.get_aft_radius(id);
            self.set_fore_radius(id, r, true);
            let auto = self.is_aft_radius_automatic(id);
            self.set_fore_radius_automatic(id, auto, sanity_check);
            let v = self.tr(id).aft_shoulder_length;
            self.set_fore_shoulder_length(id, v);
            let v = self.tr(id).aft_shoulder_radius;
            self.set_fore_shoulder_radius(id, v, true);
            let v = self.tr(id).aft_shoulder_thickness;
            self.set_fore_shoulder_thickness(id, v);
            let v = self.tr(id).aft_shoulder_capped;
            self.set_fore_shoulder_capped(id, v);
            self.reset_aft_radius(id);
        } else {
            let r = self.get_fore_radius(id);
            self.set_aft_radius(id, r, true);
            let auto = self.is_fore_radius_automatic(id);
            self.set_aft_radius_automatic(id, auto, sanity_check);
            let v = self.tr(id).fore_shoulder_length;
            self.set_aft_shoulder_length(id, v);
            let v = self.tr(id).fore_shoulder_radius;
            self.set_aft_shoulder_radius(id, v, true);
            let v = self.tr(id).fore_shoulder_thickness;
            self.set_aft_shoulder_thickness(id, v);
            let v = self.tr(id).fore_shoulder_capped;
            self.set_aft_shoulder_capped(id, v);
            self.reset_fore_radius(id);
        }
        self.nodes[id].b.bypass = previous_bypass;
        if let Some(n) = self.tr_mut(id).nose.as_mut() {
            n.flipped = flipped;
        }
        self.fire(id, BOTH_CHANGE);
    }

    fn reset_fore_radius(&mut self, id: Id) {
        self.set_fore_radius(id, 0.0, true);
        self.set_fore_radius_automatic(id, false, false);
        self.set_fore_shoulder_length(id, 0.0);
        self.set_fore_shoulder_radius(id, 0.0, true);
        self.set_fore_shoulder_thickness(id, 0.0);
        self.set_fore_shoulder_capped(id, false);
    }

    fn reset_aft_radius(&mut self, id: Id) {
        self.set_aft_radius(id, 0.0, true);
        self.set_aft_radius_automatic(id, false, false);
        self.set_aft_shoulder_length(id, 0.0);
        self.set_aft_shoulder_radius(id, 0.0, true);
        self.set_aft_shoulder_thickness(id, 0.0);
        self.set_aft_shoulder_capped(id, false);
    }

    // ---- BodyTube ----

    pub fn tube_outer_radius(&mut self, id: Id) -> f64 {
        if self.tube(id).auto_radius {
            let r = self.auto_outer_radius(id);
            self.tube_mut(id).outer_radius = r;
        }
        self.tube(id).outer_radius
    }

    fn auto_outer_radius(&mut self, id: Id) -> f64 {
        let mut r = -1.0;
        let c = self.previous_symmetric(id);
        if let Some(c) = c
            && !self.uses_next_comp_automatic(c)
        {
            r = self.front_auto_radius(c);
            if r >= 0.0 {
                self.tube_mut(id).ref_comp = Some(c);
            }
        }
        if r < 0.0 {
            let c = self.next_symmetric(id);
            if let Some(c) = c
                && !self.uses_previous_comp_automatic(c)
            {
                r = self.rear_auto_radius(c);
                if r >= 0.0 {
                    self.tube_mut(id).ref_comp = Some(c);
                }
            }
        }
        if r < 0.0 {
            self.tube_mut(id).ref_comp = None;
            r = DEFAULT_RADIUS;
        }
        r
    }

    pub fn set_tube_outer_radius(&mut self, id: Id, radius: f64) {
        let t = self.tube(id);
        if t.outer_radius == radius && !t.auto_radius {
            return;
        }
        let t = self.tube_mut(id);
        t.auto_radius = false;
        t.outer_radius = jmax(radius, 0.0);
        let r = t.outer_radius;
        let s = self.sym_mut(id);
        if s.thickness > r {
            s.thickness = r;
        }
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_tube_outer_radius_automatic(&mut self, id: Id, auto: bool) {
        if self.tube(id).auto_radius == auto {
            return;
        }
        self.tube_mut(id).auto_radius = auto;
        self.fire(id, BOTH_CHANGE);
    }

    pub fn tube_inner_radius(&mut self, id: Id) -> f64 {
        if self.sym(id).filled {
            return 0.0;
        }
        let r = self.tube_outer_radius(id);
        jmax(r - self.sym(id).thickness, 0.0)
    }

    pub fn tube_cg(&mut self, id: Id) -> Coord {
        let length = self.nodes[id].b.length;
        let m = self.get_component_mass(id);
        Coord::new(length / 2.0, 0.0, 0.0, m)
    }

    pub fn tube_long_unit_inertia(&mut self, id: Id) -> f64 {
        let or = self.tube_outer_radius(id);
        let ir = self.tube_inner_radius(id);
        let l = self.get_length(id);
        (3.0 * (pow2(or) + pow2(ir)) + pow2(l)) / 12.0
    }

    pub fn tube_rot_unit_inertia(&mut self, id: Id) -> f64 {
        let ir = self.tube_inner_radius(id);
        let or = self.tube_outer_radius(id);
        (pow2(ir) + pow2(or)) / 2.0
    }

    pub fn tube_box_x(&mut self, id: Id) -> (f64, f64) {
        let length = self.get_length(id);
        self.tube_outer_radius(id);
        (jmin(0.0, length), jmax(0.0, length))
    }

    pub fn tube_volume(&mut self, id: Id) -> f64 {
        let r = self.tube_outer_radius(id);
        let length = self.nodes[id].b.length;
        if self.sym(id).filled {
            return filled_volume(r, length);
        }
        let inner = self.get_inner_radius_at(id, 0.0);
        filled_volume(r, length) - filled_volume(inner, length)
    }

    // ---- motor mounts (BodyTube and InnerTube) ----

    pub fn motor_config(&self, id: Id) -> Option<&MotorConfig> {
        match &self.nodes[id].k {
            Kind::BodyTube(_, t) => t.motor_config.as_ref(),
            Kind::Ring(r) => r.motor_config.as_ref(),
            _ => None,
        }
    }

    pub fn motor_config_mut(&mut self, id: Id) -> Option<&mut MotorConfig> {
        match &mut self.nodes[id].k {
            Kind::BodyTube(_, t) => t.motor_config.as_mut(),
            Kind::Ring(r) => r.motor_config.as_mut(),
            _ => None,
        }
    }

    pub fn is_motor_mount(&self, id: Id) -> bool {
        match &self.nodes[id].k {
            Kind::BodyTube(_, t) => t.acting_mount,
            Kind::Ring(r) => r.acting_mount,
            _ => false,
        }
    }

    pub fn set_motor_mount(&mut self, id: Id, active: bool) {
        if self.is_motor_mount(id) == active {
            return;
        }
        match &mut self.nodes[id].k {
            Kind::BodyTube(_, t) => t.acting_mount = active,
            Kind::Ring(r) => r.acting_mount = active,
            _ => return,
        }
        self.fire(id, MOTOR_CHANGE);
    }

    /// setMotorConfig: a loaded motor makes the part a mount, with no change event.
    pub fn set_motor_config(&mut self, id: Id, config: MotorConfig) {
        match &mut self.nodes[id].k {
            Kind::BodyTube(_, t) => {
                t.motor_config = Some(config);
                t.acting_mount = true;
            }
            Kind::Ring(r) => {
                r.motor_config = Some(config);
                r.acting_mount = true;
            }
            _ => {}
        }
    }

    pub fn motor_overhang(&self, id: Id) -> f64 {
        match &self.nodes[id].k {
            Kind::BodyTube(_, t) => t.overhang,
            Kind::Ring(r) => r.overhang,
            _ => 0.0,
        }
    }

    pub fn set_motor_overhang(&mut self, id: Id, overhang: f64) {
        if equals(self.motor_overhang(id), overhang) {
            return;
        }
        match &mut self.nodes[id].k {
            Kind::BodyTube(_, t) => t.overhang = overhang,
            Kind::Ring(r) => r.overhang = overhang,
            _ => return,
        }
        self.fire(id, BOTH_CHANGE);
    }
}
