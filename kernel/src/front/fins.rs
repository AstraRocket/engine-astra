//! OpenRocket's fin sets (rocketcomponent/FinSet.java and the TrapezoidFinSet, EllipticalFinSet, FreeformFinSet and
//! TubeFinSet leaves): the planform, tab and fillet centroids, integrated over the parent body's surface points the way
//! FinSet does it, root cant and all.
use super::body::Shape;
use super::math::{
    Coord, EPSILON, Transformation, clamp, equals, jmax, jmin, jpow, mmax, mmin, pow2, reduce_2pi,
    reduce_pi, safe_sqrt,
};
use super::tree::{
    AERODYNAMIC_CHANGE, AxialMethod, BOTH_CHANGE, Id, Kind, MASS_CHANGE, Material,
    NONFUNCTIONAL_CHANGE, Tree, as_offset, as_position,
};
use core::f64::consts::PI;
use std::sync::OnceLock;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CrossSection {
    Square,
    Rounded,
    Airfoil,
}

impl CrossSection {
    /// FinSet.CrossSection.getRelativeVolume.
    fn relative_volume(self) -> f64 {
        match self {
            CrossSection::Square => 1.0,
            CrossSection::Rounded => 0.99,
            CrossSection::Airfoil => 0.85,
        }
    }

    pub fn key(self) -> &'static str {
        match self {
            CrossSection::Square => "square",
            CrossSection::Rounded => "rounded",
            CrossSection::Airfoil => "airfoil",
        }
    }
}

const MAX_CANT_RADIANS: f64 = (15.0 * PI) / 180.0;
const MAX_ROOT_DIVISIONS: f64 = 100.0;
/// FinSet.minimumTabArea.
const MINIMUM_TAB_AREA: f64 = 1.0e-8;

/// A fin outline point; FinSet works in coordinates with no weight.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pt {
    pub x: f64,
    pub y: f64,
}

const fn pt(x: f64, y: f64) -> Pt {
    Pt { x, y }
}

#[derive(Clone, Debug)]
pub enum FinShape {
    Trapezoid {
        tip_chord: f64,
        height: f64,
        sweep: f64,
    },
    Elliptical {
        height: f64,
    },
    Freeform {
        points: Vec<Pt>,
        outline_refused: bool,
    },
}

#[derive(Clone, Debug)]
pub struct FinData {
    pub shape: FinShape,
    pub fin_count: usize,
    pub first_fin_offset_radians: f64,
    pub cant_radians: f64,
    pub thickness: f64,
    pub cross_section: CrossSection,
    pub tab_height: f64,
    pub tab_length: f64,
    pub tab_position: f64,
    pub tab_offset_method: AxialMethod,
    pub tab_offset: f64,
    pub fillet_material: Material,
    pub fillet_radius: f64,
    /// The airfoil section, lower case; None when none is set.
    pub airfoil_section: Option<String>,
    pub airfoil_le_diamond: f64,
    pub airfoil_te_diamond: f64,
    pub fin_le_radius: f64,
    pub total_volume: f64,
    pub single_planform_area: f64,
    pub center_of_mass: Coord,
}

impl FinData {
    pub fn is_freeform(&self) -> bool {
        matches!(self.shape, FinShape::Freeform { .. })
    }

    pub fn component_name_key(&self) -> &'static str {
        match self.shape {
            FinShape::Trapezoid { .. } => "TrapezoidFinSet.TrapezoidFinSet",
            FinShape::Elliptical { .. } => "EllipticalFinSet.Ellipticalfinset",
            FinShape::Freeform { .. } => "FreeformFinSet.FreeformFinSet",
        }
    }
}

#[derive(Clone, Debug)]
pub struct TubeFinData {
    pub auto_radius: bool,
    pub outer_radius: f64,
    pub thickness: f64,
    pub fins: usize,
    pub first_fin_offset_radians: f64,
}

fn translate_points(inp: &[Pt], x_delta: f64, y_delta: f64) -> Vec<Pt> {
    inp.iter()
        .map(|p| pt(p.x + x_delta, p.y + y_delta))
        .collect()
}

/// The first curve forward, then the second backward: one closed outline.
fn combine_curves(c1: &[Pt], c2: &[Pt]) -> Vec<Pt> {
    let mut out = c1.to_vec();
    out.extend(c2.iter().rev().copied());
    out
}

fn insert_point_by_x(points: &mut Vec<Pt>, x: f64, y: f64) {
    if points.iter().any(|p| (p.x - x).abs() < EPSILON) {
        return;
    }
    let mut insert_index = 0;
    while insert_index < points.len() && points[insert_index].x < x {
        insert_index += 1;
    }
    points.insert(insert_index, pt(x, y));
}

/// FinSet.calculateCurveIntegral: the area under a closed outline as trapezoids, and their centroid.
fn calculate_curve_integral(points: &[Pt]) -> Coord {
    let mut centroid_sum = Coord::ZERO;
    if points.is_empty() {
        return centroid_sum;
    }
    let mut prev = points[0];
    for &cur in &points[1..] {
        let delta_x = cur.x - prev.x;
        let y_avg = (cur.y + prev.y) * 0.5;
        let area_increment = delta_x * y_avg;
        if equals(0.0, area_increment) {
            prev = cur;
            continue;
        }
        let common = 1.0 / (3.0 * (cur.y + prev.y));
        let x_ctr = common * (prev.x * (2.0 * prev.y + cur.y) + cur.x * (2.0 * cur.y + prev.y));
        let y_ctr = common * (cur.y * prev.y + jpow(cur.y, 2.0) + jpow(prev.y, 2.0));
        centroid_sum = centroid_sum.average(Some(&Coord::new(x_ctr, y_ctr, 0.0, area_increment)));
        prev = cur;
    }
    if centroid_sum.w < 0.0 {
        centroid_sum = Coord::new(
            centroid_sum.x,
            -centroid_sum.y,
            centroid_sum.z,
            centroid_sum.w.abs(),
        );
    }
    centroid_sum
}

fn calculate_fillet_cross_section(fillet_radius: f64, body_radius: f64) -> Coord {
    let hypotenuse = fillet_radius + body_radius;
    let inner_arc_angle = libm::asin(fillet_radius / hypotenuse);
    let outer_arc_angle = libm::acos(fillet_radius / hypotenuse);
    let triangle_area = (super::crmath::tan(outer_arc_angle) * fillet_radius * fillet_radius) / 2.0;
    let mut cross_section_area = triangle_area
        - (outer_arc_angle * fillet_radius * fillet_radius) / 2.0
        - (inner_arc_angle * body_radius * body_radius) / 2.0;
    if cross_section_area.is_nan() {
        cross_section_area = 0.0;
    } else {
        cross_section_area *= 2.0;
    }
    let y_centroid = body_radius + fillet_radius / 5.0;
    Coord::new(0.0, y_centroid, 0.0, cross_section_area)
}

/// EllipticalFinSet's outline: 31 points on a half ellipse, ends pinned to the root.
const ELLIPSE_POINTS: usize = 31;

fn ellipse() -> &'static ([f64; ELLIPSE_POINTS], [f64; ELLIPSE_POINTS]) {
    static E: OnceLock<([f64; ELLIPSE_POINTS], [f64; ELLIPSE_POINTS])> = OnceLock::new();
    E.get_or_init(|| {
        let mut xs = [0.0; ELLIPSE_POINTS];
        let mut ys = [0.0; ELLIPSE_POINTS];
        for i in 0..ELLIPSE_POINTS {
            let a = (PI * (ELLIPSE_POINTS - 1 - i) as f64) / (ELLIPSE_POINTS - 1) as f64;
            xs[i] = (super::crmath::cos(a) + 1.0) / 2.0;
            ys[i] = super::crmath::sin(a);
        }
        xs[0] = 0.0;
        ys[0] = 0.0;
        xs[ELLIPSE_POINTS - 1] = 1.0;
        ys[ELLIPSE_POINTS - 1] = 0.0;
        (xs, ys)
    })
}

/// The first and last outline points move onto the body surface, as every FinSet.getFinPoints does.
fn pin_ends_to_root(points: &mut [Pt], root_points: &[Pt]) {
    if root_points.len() > 1 {
        let n = points.len();
        points[0] = root_points[0];
        points[n - 1] = root_points[root_points.len() - 1];
    }
}

/// FreeformFinSet's limits: points past 2.5 m are pulled in; shifts under 1e-12 are ignored.
const SNAP_LARGER_THAN: f64 = 2.5;
const IGNORE_SMALLER_THAN: f64 = 1.0e-12;

/// Geo2D.relativeCCW (the engine's shim).
fn relative_ccw(x1: f64, y1: f64, x2: f64, y2: f64, px: f64, py: f64) -> i32 {
    let (x2, y2) = (x2 - x1, y2 - y1);
    let (mut px, mut py) = (px - x1, py - y1);
    let mut ccw = px * y2 - py * x2;
    if ccw == 0.0 {
        ccw = px * x2 + py * y2;
        if ccw > 0.0 {
            px -= x2;
            py -= y2;
            ccw = px * x2 + py * y2;
            if ccw < 0.0 {
                ccw = 0.0;
            }
        }
    }
    if ccw < 0.0 {
        -1
    } else if ccw > 0.0 {
        1
    } else {
        0
    }
}

/// Geo2D.segmentsIntersect.
#[allow(clippy::too_many_arguments)]
fn segments_intersect(
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    x3: f64,
    y3: f64,
    x4: f64,
    y4: f64,
) -> bool {
    relative_ccw(x1, y1, x2, y2, x3, y3) * relative_ccw(x1, y1, x2, y2, x4, y4) <= 0
        && relative_ccw(x3, y3, x4, y4, x1, y1) * relative_ccw(x3, y3, x4, y4, x2, y2) <= 0
}

/// TubeFinSet's default outer radius, before it is set or made automatic.
const TUBE_FIN_DEFAULT_RADIUS: f64 = 0.025;

impl Tree {
    pub fn fin(&self, id: Id) -> &FinData {
        match &self.nodes[id].k {
            Kind::Fins(f) => f,
            _ => panic!("not a FinSet"),
        }
    }

    pub fn fin_mut(&mut self, id: Id) -> &mut FinData {
        match &mut self.nodes[id].k {
            Kind::Fins(f) => f,
            _ => panic!("not a FinSet"),
        }
    }

    pub fn tube_fin(&self, id: Id) -> &TubeFinData {
        match &self.nodes[id].k {
            Kind::TubeFins(f) => f,
            _ => panic!("not a TubeFinSet"),
        }
    }

    pub fn tube_fin_mut(&mut self, id: Id) -> &mut TubeFinData {
        match &mut self.nodes[id].k {
            Kind::TubeFins(f) => f,
            _ => panic!("not a TubeFinSet"),
        }
    }

    fn new_fin_set(&mut self, shape: FinShape) -> Id {
        let data = FinData {
            shape,
            fin_count: 3,
            first_fin_offset_radians: 0.0,
            cant_radians: 0.0,
            thickness: 0.003,
            cross_section: CrossSection::Square,
            tab_height: 0.0,
            tab_length: 0.05,
            tab_position: 0.0,
            tab_offset_method: AxialMethod::Middle,
            tab_offset: 0.0,
            fillet_material: Material::default_bulk(),
            fillet_radius: 0.0,
            airfoil_section: None,
            airfoil_le_diamond: 0.0,
            airfoil_te_diamond: 0.0,
            fin_le_radius: 0.0,
            total_volume: f64::NAN,
            single_planform_area: f64::NAN,
            center_of_mass: Coord::NAN,
        };
        self.alloc(Kind::Fins(Box::new(data)), AxialMethod::Bottom)
    }

    pub fn new_trapezoid_fin_set(
        &mut self,
        fins: usize,
        root_chord: f64,
        tip_chord: f64,
        sweep: f64,
        height: f64,
    ) -> Id {
        let id = self.new_fin_set(FinShape::Trapezoid {
            tip_chord: 0.0,
            height: 0.0,
            sweep: 0.0,
        });
        self.set_fin_count(id, fins);
        self.nodes[id].b.length = root_chord;
        self.fin_mut(id).shape = FinShape::Trapezoid {
            tip_chord,
            height,
            sweep,
        };
        id
    }

    pub fn new_elliptical_fin_set(&mut self) -> Id {
        let id = self.new_fin_set(FinShape::Elliptical { height: 0.05 });
        self.nodes[id].b.length = 0.05;
        id
    }

    pub fn new_freeform_fin_set(&mut self) -> Id {
        let points = vec![
            pt(0.0, 0.0),
            pt(0.025, 0.05),
            pt(0.075, 0.05),
            pt(0.05, 0.0),
        ];
        let id = self.new_fin_set(FinShape::Freeform {
            points,
            outline_refused: false,
        });
        self.nodes[id].b.length = 0.05;
        id
    }

    // ---- outline ----

    /// getSpan: the fin's height above the root.
    pub fn fin_span(&self, id: Id) -> f64 {
        match &self.fin(id).shape {
            FinShape::Trapezoid { height, .. } | FinShape::Elliptical { height } => *height,
            FinShape::Freeform { points, .. } => {
                let mut max = 0.0;
                for c in points {
                    if c.y > max {
                        max = c.y;
                    }
                }
                max - jmin(points[points.len() - 1].y, 0.0)
            }
        }
    }

    pub fn fin_points(&mut self, id: Id) -> Vec<Pt> {
        let length = self.nodes[id].b.length;
        match self.fin(id).shape.clone() {
            FinShape::Trapezoid {
                tip_chord,
                height,
                sweep,
            } => {
                let mut points = vec![pt(0.0, 0.0), pt(sweep, height)];
                if tip_chord > 0.0001 {
                    points.push(pt(sweep + tip_chord, height));
                }
                points.push(pt(mmax(length, 0.0001), 0.0));
                let root = self.fin_root_points(id, MAX_ROOT_DIVISIONS);
                pin_ends_to_root(&mut points, &root);
                points
            }
            FinShape::Elliptical { height } => {
                let len = mmax(length, 0.0001);
                let (xs, ys) = ellipse();
                let mut points: Vec<Pt> = (0..ELLIPSE_POINTS)
                    .map(|i| pt(xs[i] * len, ys[i] * height))
                    .collect();
                let root = self.fin_root_points(id, MAX_ROOT_DIVISIONS);
                pin_ends_to_root(&mut points, &root);
                points
            }
            FinShape::Freeform { points, .. } => {
                let mut points = points;
                let root = self.fin_root_points(id, MAX_ROOT_DIVISIONS);
                pin_ends_to_root(&mut points, &root);
                points
            }
        }
    }

    /// getFinPointsWithRoot: the outline, then the body surface under it back to the front.
    pub fn fin_points_with_root(&mut self, id: Id) -> Vec<Pt> {
        let a = self.fin_points(id);
        let b = self.fin_root_points(id, MAX_ROOT_DIVISIONS);
        combine_curves(&a, &b)
    }

    fn symmetric_parent(&self, id: Id) -> Option<Id> {
        let p = self.parent(id)?;
        if !self.is_symmetric(p) {
            panic!(
                "{} cannot be cast to SymmetricComponent",
                self.component_name(p)
            );
        }
        Some(p)
    }

    /// getFinFront: the fin's front, x in the parent's frame, y the parent's radius there.
    pub fn fin_front(&mut self, id: Id) -> Pt {
        let x_fin_front = self.nodes[id].b.position_x;
        match self.symmetric_parent(id) {
            None => pt(0.0, 0.0),
            Some(p) => {
                let r = self.get_radius_at(p, x_fin_front);
                pt(x_fin_front, r)
            }
        }
    }

    pub fn fin_body_radius(&mut self, id: Id) -> f64 {
        self.fin_front(id).y
    }

    /// getRootPoints: the body surface under the fin, relative to the fin front and the axis.
    pub fn fin_root_points(&mut self, id: Id, max_divisions: f64) -> Vec<Pt> {
        if self.parent(id).is_none() {
            return vec![pt(0.0, 0.0)];
        }
        let fin_lead = self.fin_front(id);
        let x_fin_end = fin_lead.x + self.get_length(id);
        self.mount_points(
            id,
            fin_lead.x,
            x_fin_end,
            -fin_lead.x,
            -fin_lead.y,
            max_divisions,
        )
    }

    fn mount_points(
        &mut self,
        id: Id,
        x_start: f64,
        x_end: f64,
        x_offset: f64,
        y_offset: f64,
        max_div: f64,
    ) -> Vec<Pt> {
        let Some(parent) = self.symmetric_parent(id) else {
            return vec![pt(0.0, 0.0)];
        };
        let mut division_count = 1.0;
        let interval_length = x_end - x_start;
        let curved = self.is_transition(parent) && self.tr(parent).shape != Shape::Conical;
        if !equals(self.fin(id).cant_radians, 0.0) || curved {
            // FinSet's 2.5 mm step on a curved or canted root, capped.
            let x_width = 0.0025;
            division_count = libm::trunc(libm::ceil(interval_length / x_width));
            division_count = jmin(max_div, division_count);
        }
        let x_increment = interval_length / division_count;
        let mut x_curr = x_start;
        let mut points: Vec<Pt> = Vec::new();
        let mut index = 0.0;
        while index < division_count + 1.0 {
            let mut y_curr = self.get_radius_at(parent, x_curr);
            let dy = self.fin_cant_y_offset(id, x_start, x_end, x_curr);
            y_curr += dy;
            points.push(pt(x_curr, y_curr));
            x_curr += x_increment;
            index += 1.0;
        }
        let parent_length = self.get_length(parent);
        if x_start < 0.0 && x_end > 0.0 {
            let y = points[0].y;
            insert_point_by_x(&mut points, 0.0, y);
        }
        if x_end > parent_length && x_start < parent_length {
            let y = points[points.len() - 1].y;
            insert_point_by_x(&mut points, parent_length, y);
        }
        let last_index = points.len() - 1;
        let pl = self.get_length(parent);
        if (points[last_index].x - pl).abs() < EPSILON {
            let pl = self.get_length(parent);
            points[last_index] = pt(pl, points[last_index].y);
        }
        if x_offset.abs() + y_offset.abs() > EPSILON {
            points = translate_points(&points, x_offset, y_offset);
        }
        points
    }

    fn fin_cant_y_offset(&mut self, id: Id, x_start: f64, x_end: f64, x_curr: f64) -> f64 {
        let parent = self.symmetric_parent(id).expect("fin parent body");
        let cant_angle = self.fin(id).cant_radians;
        let parent_length = self.get_length(parent);
        if equals(cant_angle, 0.0)
            || (x_start > parent_length && x_end > parent_length)
            || (x_start < 0.0 && x_end < 0.0)
        {
            return 0.0;
        }
        let mut x = jmax(x_curr, 0.0);
        let pl = self.get_length(parent);
        x = jmin(x, pl);
        let x_center = (x_start + x_end) / 2.0;
        let dx = x - x_center;
        let x_curr_rot = x_center + dx * super::crmath::cos(cant_angle).abs();
        let radius_rot = self.get_radius_at(parent, x_curr_rot);
        let dz = super::crmath::sin(cant_angle).abs() * dx;
        // The second test is not OpenRocket's: it takes the square root of a negative number where the front of a long
        // canted root reaches past the body (DIVERGENCE.md, "A long canted fin root keeps a mass").
        let dy = if dz >= radius_rot || jpow(dz, 2.0) > jpow(radius_rot, 2.0) {
            0.0
        } else {
            radius_rot - f64::sqrt(jpow(radius_rot, 2.0) - jpow(dz, 2.0))
        };
        -dy
    }

    // ---- instances ----

    /// FinSet.getInstanceAngles: the first fin's offset, then equal steps round the body.
    pub fn fin_instance_angles(&mut self, id: Id) -> Vec<f64> {
        let f = self.fin(id);
        let increment = (2.0 * PI) / f.fin_count as f64;
        (0..f.fin_count)
            .map(|n| reduce_2pi(f.first_fin_offset_radians + increment * n as f64))
            .collect()
    }

    /// FinSet.getInstanceOffsets: the root on the body surface, canted about the root's middle, then rolled.
    pub fn fin_instance_offsets(&mut self, id: Id) -> Vec<Coord> {
        let body_radius = self.fin_body_radius(id);
        let angles = self.fin_instance_angles(id);
        let length = self.nodes[id].b.length;
        let local_cant = Transformation::translation(Coord::x(length / 2.0))
            .apply_transformation(&self.cant_rotation(id))
            .apply_transformation(&Transformation::translation(Coord::x(-length / 2.0)));
        let mut out = Vec::new();
        for angle in angles.iter().take(self.fin(id).fin_count) {
            let raw = Coord::new(0.0, body_radius, 0.0, 0.0);
            let canted = local_cant.transform(&raw);
            out.push(Transformation::rotate_x(*angle).transform(&canted));
        }
        out
    }

    fn cant_rotation(&self, id: Id) -> Transformation {
        let cant = self.fin(id).cant_radians;
        if equals(cant, 0.0) {
            Transformation::IDENTITY
        } else {
            Transformation::rotate_y(cant)
        }
    }

    /// The base rotation turns a single fin's CG about the axis.
    fn base_rotation(&self, id: Id) -> Transformation {
        let r = self.fin(id).first_fin_offset_radians;
        if equals(r, 0.0) {
            Transformation::IDENTITY
        } else {
            Transformation::rotate_x(r)
        }
    }

    /// getPlanformArea: one fin's area, from the same integral as its mass.
    pub fn fin_planform_area(&mut self, id: Id) -> f64 {
        if self.fin(id).single_planform_area.is_nan() {
            self.calculate_cm(id);
        }
        self.fin(id).single_planform_area
    }

    /// A rectangular plate of the fin's area, averaged over its two transverse axes, moved to the set's axis.
    pub fn fin_long_unit_inertia(&mut self, id: Id) -> f64 {
        if self.fin(id).single_planform_area.is_nan() {
            self.calculate_cm(id);
        }
        let w = self.get_length(id);
        let h = self.fin_span(id);
        let area = self.fin(id).single_planform_area;
        let (w2, h2) = if equals(h * w, 0.0) {
            (area, area)
        } else {
            ((w * area) / h, (h * area) / w)
        };
        let inertia = (h2 + 2.0 * w2) / 24.0;
        if self.fin(id).fin_count == 1 {
            return inertia;
        }
        let r = self.fin_body_radius(id);
        inertia + pow2(safe_sqrt(h2) / 2.0 + r) / 2.0
    }

    pub fn fin_rot_unit_inertia(&mut self, id: Id) -> f64 {
        if self.fin(id).single_planform_area.is_nan() {
            self.calculate_cm(id);
        }
        let w = self.get_length(id);
        let h = self.fin_span(id);
        let area = self.fin(id).single_planform_area;
        let h2 = if equals(w * h, 0.0) {
            area
        } else {
            (h * area) / w
        };
        let inertia = h2 / 12.0;
        if self.fin(id).fin_count == 1 {
            return inertia;
        }
        let r = self.fin_body_radius(id);
        inertia + pow2(safe_sqrt(h2) / 2.0 + r)
    }

    /// getInstanceBoundingBox: the outline's points and the root's front, x extent only.
    pub fn fin_box_x(&mut self, id: Id) -> (f64, f64) {
        let mut min = f64::MAX;
        let mut max = -f64::MAX;
        for p in self.fin_points(id) {
            if min > p.x {
                min = p.x;
            }
            if max < p.x {
                max = p.x;
            }
        }
        if min > 0.0 {
            min = 0.0;
        }
        if max < 0.0 {
            max = 0.0;
        }
        (min, max)
    }

    // ---- setters ----

    pub fn set_fin_count(&mut self, id: Id, n: usize) {
        if self.fin(id).fin_count == n {
            return;
        }
        self.fin_mut(id).fin_count = n.clamp(1, 8);
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_fin_angle_offset(&mut self, id: Id, angle: f64) {
        let reduced = reduce_pi(angle);
        if equals(reduced, self.fin(id).first_fin_offset_radians) {
            return;
        }
        self.fin_mut(id).first_fin_offset_radians = reduced;
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_cant_angle(&mut self, id: Id, cant: f64) {
        let clamped = clamp(cant, -MAX_CANT_RADIANS, MAX_CANT_RADIANS);
        if equals(clamped, self.fin(id).cant_radians) {
            return;
        }
        self.fin_mut(id).cant_radians = clamped;
        self.fire(id, AERODYNAMIC_CHANGE);
    }

    pub fn set_fin_thickness(&mut self, id: Id, r: f64) {
        if self.fin(id).thickness == r {
            return;
        }
        self.fin_mut(id).thickness = jmax(r, 0.0);
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_cross_section(&mut self, id: Id, cs: CrossSection) {
        if self.fin(id).cross_section == cs {
            return;
        }
        self.fin_mut(id).cross_section = cs;
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_airfoil_section(&mut self, id: Id, section: Option<String>) {
        self.fin_mut(id).airfoil_section = section.filter(|s| !s.is_empty());
    }

    pub fn set_airfoil_le_diamond(&mut self, id: Id, length: f64) {
        let length = jmax(length, 0.0);
        if equals(self.fin(id).airfoil_le_diamond, length) {
            return;
        }
        self.fin_mut(id).airfoil_le_diamond = length;
    }

    pub fn set_airfoil_te_diamond(&mut self, id: Id, length: f64) {
        let length = jmax(length, 0.0);
        if equals(self.fin(id).airfoil_te_diamond, length) {
            return;
        }
        self.fin_mut(id).airfoil_te_diamond = length;
    }

    pub fn set_fin_le_radius(&mut self, id: Id, radius: f64) {
        let radius = jmax(radius, 0.0);
        if equals(self.fin(id).fin_le_radius, radius) {
            return;
        }
        self.fin_mut(id).fin_le_radius = radius;
    }

    // ---- tabs ----

    pub fn set_tab_height(&mut self, id: Id, new_tab_height: f64, validate: bool) {
        if equals(self.fin(id).tab_height, mmax(new_tab_height, 0.0)) {
            return;
        }
        self.fin_mut(id).tab_height = new_tab_height;
        if validate {
            let max = self.max_tab_height(id);
            let f = self.fin_mut(id);
            f.tab_height = jmin(f.tab_height, max);
        }
        self.fire(id, MASS_CHANGE);
    }

    pub fn set_tab_length(&mut self, id: Id, length_request: f64, update_tab_position: bool) {
        if equals(self.fin(id).tab_length, mmax(length_request, 0.0)) {
            return;
        }
        self.fin_mut(id).tab_length = length_request;
        if update_tab_position {
            self.update_tab_position(id);
        }
        self.fire(id, MASS_CHANGE);
    }

    fn update_tab_position(&mut self, id: Id) {
        let length = self.nodes[id].b.length;
        let f = self.fin_mut(id);
        f.tab_position = as_position(f.tab_offset_method, f.tab_offset, f.tab_length, length);
    }

    pub fn set_tab_offset(&mut self, id: Id, offset: f64) {
        self.fin_mut(id).tab_offset = offset;
        self.update_tab_position(id);
        self.fire(id, MASS_CHANGE);
    }

    pub fn set_tab_offset_method(&mut self, id: Id, method: AxialMethod) {
        let length = self.nodes[id].b.length;
        let f = self.fin_mut(id);
        f.tab_offset_method = method;
        f.tab_offset = as_offset(method, f.tab_position, f.tab_length, length);
        self.fire(id, NONFUNCTIONAL_CHANGE);
    }

    fn tab_trailing_edge(&self, id: Id) -> f64 {
        let f = self.fin(id);
        f.tab_position + f.tab_length
    }

    /// The tab may reach no deeper than the parent's radius at either of its ends.
    pub fn max_tab_height(&mut self, id: Id) -> f64 {
        let front = self.parent_radius_at_fin(id, self.fin(id).tab_position);
        let trailing = self.parent_radius_at_fin(id, self.tab_trailing_edge(id));
        match (front, trailing) {
            (Some(a), Some(b)) => mmin(a, b),
            _ => f64::MAX,
        }
    }

    fn parent_radius_at_fin(&mut self, id: Id, x_from_fin_front: f64) -> Option<f64> {
        let p = self.parent(id)?;
        if !self.is_symmetric(p) {
            return None;
        }
        let fin_front = self.fin_front(id);
        Some(self.get_radius_at(p, fin_front.x + x_from_fin_front))
    }

    /// FinSet.validateFinTabLength: a tab may not run past the fin's trailing edge.
    fn validate_fin_tab_length(&mut self, id: Id) {
        let x_tab_back = self.tab_trailing_edge(id);
        let length = self.nodes[id].b.length;
        let f = self.fin_mut(id);
        if length < x_tab_back {
            f.tab_length -= x_tab_back - length;
        }
        f.tab_length = jmax(0.0, f.tab_length);
    }

    fn has_tab(&self, id: Id) -> bool {
        let f = self.fin(id);
        f.tab_height > 0.0 && f.tab_length > 0.0
    }

    fn is_tab_trivial(&self, id: Id) -> bool {
        let f = self.fin(id);
        MINIMUM_TAB_AREA > f.tab_length * f.tab_height
    }

    // ---- fillets ----

    pub fn set_fillet_material(&mut self, id: Id, mat: Material) {
        if self.fin(id).fillet_material.equals(&mat) {
            return;
        }
        self.fin_mut(id).fillet_material = mat;
        self.fire(id, MASS_CHANGE);
    }

    pub fn set_fillet_radius(&mut self, id: Id, r: f64) {
        if equals(self.fin(id).fillet_radius, r) {
            return;
        }
        self.fin_mut(id).fillet_radius = r;
        self.fire(id, MASS_CHANGE);
    }

    // ---- mass ----

    pub fn fin_component_mass(&mut self, id: Id) -> f64 {
        if self.fin(id).center_of_mass.is_nan() {
            self.calculate_cm(id);
        }
        self.fin(id).center_of_mass.w
    }

    pub fn fin_volume(&mut self, id: Id) -> f64 {
        if self.fin(id).total_volume.is_nan() {
            self.calculate_cm(id);
        }
        self.fin(id).total_volume
    }

    /// Every fin's mass at the CG of one fin, x from the fin set's front.
    pub fn fin_cg(&mut self, id: Id) -> Coord {
        if self.fin(id).center_of_mass.is_nan() {
            self.calculate_cm(id);
        }
        self.fin(id).center_of_mass
    }

    pub fn fin_clear_caches(&mut self, id: Id) {
        let f = self.fin_mut(id);
        f.center_of_mass = Coord::NAN;
        f.total_volume = f64::NAN;
        f.single_planform_area = f64::NAN;
    }

    fn calculate_cm(&mut self, id: Id) {
        let density = self.nodes[id].b.material.density;
        let wetted_centroid = self.single_planform_centroid(id);
        self.fin_mut(id).single_planform_area = wetted_centroid.w;
        let f = self.fin(id);
        let wetted_volume = wetted_centroid.w * f.thickness * f.cross_section.relative_volume();
        let fin_bulk_mass = wetted_volume * density;
        let wetted_cm = wetted_centroid.set_weight(fin_bulk_mass);

        let tab_centroid = self.tab_centroid(id);
        let tab_volume = tab_centroid.w * self.fin(id).thickness;
        let tab_mass = tab_volume * density;
        let tab_cm = tab_centroid.set_weight(tab_mass);

        let fillet_centroid = self.fillet_volume_centroid(id);
        let fillet_volume = fillet_centroid.w;
        let fillet_mass = fillet_volume * self.fin(id).fillet_material.density;
        let fillet_cm = fillet_centroid.set_weight(fillet_mass);

        let fin_count = self.fin(id).fin_count;
        self.fin_mut(id).total_volume =
            (wetted_volume + tab_volume + fillet_volume) * fin_count as f64;
        let each_fin_mass = fin_bulk_mass + tab_mass + fillet_mass;
        let each = wetted_cm
            .average(Some(&tab_cm))
            .average(Some(&fillet_cm))
            .set_weight(each_fin_mass);
        // A single fin is turned about the axis by its base rotation; more fins average out to the axis.
        let cm = if fin_count == 1 {
            self.base_rotation(id).transform(&each)
        } else {
            each.set_y(0.0).set_weight(each_fin_mass * fin_count as f64)
        };
        self.fin_mut(id).center_of_mass = cm;
    }

    fn single_planform_centroid(&mut self, id: Id) -> Coord {
        let fin_lead = self.fin_front(id);
        let x_fin_trail = fin_lead.x + self.get_length(id);
        let points = self.fin_points(id);
        let upper = translate_points(&points, 0.0, fin_lead.y);
        let lower = self.mount_points(
            id,
            fin_lead.x,
            x_fin_trail,
            -fin_lead.x,
            0.0,
            MAX_ROOT_DIVISIONS,
        );
        calculate_curve_integral(&combine_curves(&upper, &lower))
    }

    fn tab_centroid(&mut self, id: Id) -> Coord {
        let symmetric_parent = self.parent(id).is_some_and(|p| self.is_symmetric(p));
        if !symmetric_parent || self.is_tab_trivial(id) {
            return Coord::ZERO;
        }
        let x_tab_front_fin = self.fin(id).tab_position;
        let x_tab_trail_fin = self.tab_trailing_edge(id);
        let fin_front = self.fin_front(id);
        let x_fin_front_body = fin_front.x;
        let x_tab_front_body = x_fin_front_body + x_tab_front_fin;
        let x_tab_trail_body = x_fin_front_body + x_tab_trail_fin;
        let upper = self.mount_points(
            id,
            x_tab_front_body,
            x_tab_trail_body,
            -x_fin_front_body,
            0.0,
            MAX_ROOT_DIVISIONS,
        );
        let tab_points = self.tab_points_with_root(id);
        let y = self.fin_front(id).y;
        let lower = translate_points(&tab_points, 0.0, y);
        calculate_curve_integral(&combine_curves(&upper, &lower))
    }

    fn fillet_volume_centroid(&mut self, id: Id) -> Coord {
        let fillet_radius = self.fin(id).fillet_radius;
        let Some(sym) = self.parent(id) else {
            return Coord::ZERO;
        };
        if fillet_radius == 0.0 || !self.is_symmetric(sym) {
            return Coord::ZERO;
        }
        let mount = self.fin_root_points(id, MAX_ROOT_DIVISIONS);
        let fin_lead = self.fin_front(id);
        let x_fin_end = fin_lead.x + self.get_length(id);
        let root = self.mount_points(
            id,
            fin_lead.x,
            x_fin_end,
            -fin_lead.x,
            -fin_lead.y,
            MAX_ROOT_DIVISIONS,
        );
        if root.is_empty() {
            return Coord::ZERO;
        }
        let mut centroid = Coord::ZERO;
        let mut prev = mount[0];
        for &cur in &mount[1..] {
            let x_avg = (prev.x + cur.x) / 2.0;
            let body_radius = self.get_radius_at(sym, x_avg);
            let segment = calculate_fillet_cross_section(fillet_radius, body_radius).set_x(x_avg);
            let dx = cur.x - prev.x;
            let dy = cur.y - prev.y;
            // Geo2D.distance, the engine's shim of it.
            let segment_length = f64::sqrt(dx * dx + dy * dy);
            let segment_volume = segment_length * segment.w;
            centroid = centroid.average(Some(&segment.set_weight(segment_volume)));
            prev = cur;
        }
        if self.fin(id).fin_count == 1 {
            return Transformation::rotate_x(self.fin(id).first_fin_offset_radians)
                .transform(&centroid);
        }
        centroid.set_y(0.0)
    }

    fn tab_points_with_root(&mut self, id: Id) -> Vec<Pt> {
        if !self.has_tab(id) {
            return Vec::new();
        }
        let x_tab_front = self.fin(id).tab_position;
        let x_tab_trail = self.tab_trailing_edge(id);
        let mut root: Vec<Pt> = self
            .fin_root_points(id, MAX_ROOT_DIVISIONS)
            .into_iter()
            .filter(|p| p.x > x_tab_front && p.x < x_tab_trail)
            .collect();
        let tab_points = self.tab_points(id);
        root.insert(0, tab_points[0]);
        combine_curves(&tab_points, &root)
    }

    fn tab_points(&mut self, id: Id) -> Vec<Pt> {
        let x_tab_front = self.fin(id).tab_position;
        let x_tab_trail = self.tab_trailing_edge(id);
        let fin_front = self.fin_front(id);
        let (mut y_front, mut y_trail, mut y_bottom) = (f64::NAN, f64::NAN, f64::NAN);
        if let Some(body) = self.symmetric_parent(id) {
            y_front = self.get_radius_at(body, fin_front.x + x_tab_front) - fin_front.y;
            y_trail = self.get_radius_at(body, fin_front.x + x_tab_trail) - fin_front.y;
            y_bottom = mmin(y_front, y_trail) - self.fin(id).tab_height;
        }
        vec![
            pt(x_tab_front, y_front),
            pt(x_tab_front, y_bottom),
            pt(x_tab_trail, y_bottom),
            pt(x_tab_trail, y_trail),
        ]
    }

    // ---- EllipticalFinSet ----

    pub fn set_elliptical_height(&mut self, id: Id, height: f64) {
        let FinShape::Elliptical { height: h } = &mut self.fin_mut(id).shape else {
            panic!("not elliptical")
        };
        if equals(*h, height) {
            return;
        }
        *h = height;
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_elliptical_length(&mut self, id: Id, length: f64) {
        if equals(self.nodes[id].b.length, length) {
            return;
        }
        self.nodes[id].b.length = length;
        self.validate_fin_tab_length(id);
        self.fire(id, BOTH_CHANGE);
    }

    // ---- FreeformFinSet ----

    fn freeform_points(&self, id: Id) -> &Vec<Pt> {
        match &self.fin(id).shape {
            FinShape::Freeform { points, .. } => points,
            _ => panic!("not a freeform fin set"),
        }
    }

    fn freeform_points_mut(&mut self, id: Id) -> &mut Vec<Pt> {
        match &mut self.fin_mut(id).shape {
            FinShape::Freeform { points, .. } => points,
            _ => panic!("not a freeform fin set"),
        }
    }

    pub fn is_outline_refused(&self, id: Id) -> bool {
        matches!(
            self.fin(id).shape,
            FinShape::Freeform {
                outline_refused: true,
                ..
            }
        )
    }

    /// setPoints: moved so the first point is the origin, snapped, and rolled back if the outline crosses itself.
    pub fn set_points(&mut self, id: Id, new_points: &[Pt], validate_fin_tab: bool) {
        let p0 = new_points[0];
        let dx = -p0.x;
        let dy = -p0.y;
        // Coordinate.length2 of the shift, z included.
        let mut moved: Vec<Pt> = if IGNORE_SMALLER_THAN < dx * dx + dy * dy + 0.0 {
            new_points.iter().map(|p| pt(p.x + dx, p.y + dy)).collect()
        } else {
            new_points.to_vec()
        };
        for m in moved.iter_mut() {
            let p = *m;
            if p.x > SNAP_LARGER_THAN {
                *m = pt(SNAP_LARGER_THAN, p.y);
            }
            // From the unsnapped point, as OpenRocket does: a y snap undoes an x snap.
            if p.y > SNAP_LARGER_THAN {
                *m = pt(p.x, SNAP_LARGER_THAN);
            }
        }
        let points_copy = self.freeform_points(id).clone();
        let length_copy = self.nodes[id].b.length;
        *self.freeform_points_mut(id) = moved;
        self.update_freeform(id, validate_fin_tab);
        let refused = self.intersects(id);
        if let FinShape::Freeform {
            outline_refused, ..
        } = &mut self.fin_mut(id).shape
        {
            *outline_refused = refused;
        }
        if refused {
            *self.freeform_points_mut(id) = points_copy;
            self.nodes[id].b.length = length_copy;
        }
        self.fire(id, BOTH_CHANGE);
    }

    pub fn update_freeform(&mut self, id: Id, validate_fin_tab: bool) {
        let old_length = self.nodes[id].b.length;
        let points = self.freeform_points(id);
        self.nodes[id].b.length = points[points.len() - 1].x - points[0].x;
        let (m, o) = (self.nodes[id].b.axial_method, self.nodes[id].b.axial_offset);
        self.set_axial_offset_with(id, m, o);
        if self.parent(id).is_some() {
            self.clamp_first_point(id);
            let n = self.freeform_points(id).len();
            for i in 1..n.saturating_sub(1) {
                self.clamp_interior_point(id, i);
            }
            self.clamp_last_point(id, 0.0);
            if old_length != self.nodes[id].b.length && validate_fin_tab {
                self.validate_fin_tab_length(id);
            }
        }
    }

    fn freeform_body(&self, id: Id) -> Id {
        match self.parent(id) {
            Some(p) if self.is_symmetric(p) => p,
            Some(p) => panic!(
                "{} cannot be cast to SymmetricComponent",
                self.component_name(p)
            ),
            None => panic!("null cannot be cast to SymmetricComponent"),
        }
    }

    /// A first point off the origin moves the whole outline (and a TOP or MIDDLE fin set) to put it back.
    fn clamp_first_point(&mut self, id: Id) {
        let body = self.freeform_body(id);
        let fin_front = self.fin_front(id);
        let p0 = self.freeform_points(id)[0];
        if !(equals(0.0, p0.x) && equals(0.0, p0.y)) {
            let mut x_delta = p0.x;
            let points = self.freeform_points(id);
            let x_trail = points[points.len() - 1].x;
            if x_delta > x_trail {
                x_delta = x_trail;
            }
            let y_delta = self.get_radius_at(body, fin_front.x + x_delta) - fin_front.y;
            let points = self.freeform_points_mut(id);
            points[0] = pt(0.0, 0.0);
            for p in points.iter_mut().skip(1) {
                *p = pt(p.x + -x_delta, p.y + -y_delta);
            }
            let b = &mut self.nodes[id].b;
            if b.axial_method == AxialMethod::Top {
                b.axial_offset += x_delta;
                b.position_x += x_delta;
            } else if b.axial_method == AxialMethod::Middle {
                b.axial_offset += x_delta / 2.0;
            }
        }
        let points = self.freeform_points(id);
        self.nodes[id].b.length = points[points.len() - 1].x;
    }

    /// An interior point over the body is lifted to its surface.
    fn clamp_interior_point(&mut self, id: Id, index: usize) {
        let sym = self.freeform_body(id);
        let fin_front = self.fin_front(id);
        let x_body_front = -fin_front.x;
        let x_body_back = x_body_front + self.get_length(sym);
        let prior = self.freeform_points(id)[index];
        if x_body_front <= prior.x && prior.x <= x_body_back {
            let y_body = self.get_radius_at(sym, prior.x + fin_front.x) - fin_front.y;
            if y_body > prior.y {
                self.freeform_points_mut(id)[index] = pt(prior.x, y_body);
            }
        }
    }

    /// The last point sits on the body surface.
    fn clamp_last_point(&mut self, id: Id, x_delta: f64) {
        let body = self.freeform_body(id);
        let fin_front = self.fin_front(id);
        let last_index = self.freeform_points(id).len() - 1;
        let last = self.freeform_points(id)[last_index];
        let y_body = self.get_radius_at(body, fin_front.x + last.x) - fin_front.y;
        let y_delta = y_body - last.y;
        if IGNORE_SMALLER_THAN < y_delta.abs() {
            self.freeform_points_mut(id)[last_index] = pt(last.x, y_body);
        }
        if IGNORE_SMALLER_THAN < x_delta.abs() {
            self.nodes[id].b.length = self.freeform_points(id)[last_index].x;
            let b = &mut self.nodes[id].b;
            if b.axial_method == AxialMethod::Middle {
                b.axial_offset += x_delta / 2.0;
            } else if b.axial_method == AxialMethod::Bottom {
                b.axial_offset += x_delta;
            }
        }
    }

    fn intersects(&self, id: Id) -> bool {
        let n = self.freeform_points(id).len();
        (0..n.saturating_sub(1)).any(|i| self.intersects_at(id, i))
    }

    fn intersects_at(&self, id: Id, target_index: usize) -> bool {
        let pts = self.freeform_points(id);
        let t1 = pts[target_index];
        let t2 = pts[target_index + 1];
        for comparison_index in target_index + 1..pts.len() - 1 {
            if 2 > comparison_index.abs_diff(target_index) {
                continue;
            }
            let c1 = pts[comparison_index];
            let c2 = pts[comparison_index + 1];
            // The closing edge may meet the first point (Geo2D.distance under 1e-12).
            if 0 == target_index && pts.len() == comparison_index + 2 {
                let dx = c2.x - t1.x;
                let dy = c2.y - t1.y;
                if IGNORE_SMALLER_THAN > f64::sqrt(dx * dx + dy * dy).abs() {
                    continue;
                }
            }
            if segments_intersect(t1.x, t1.y, t2.x, t2.y, c1.x, c1.y, c2.x, c2.y) {
                return true;
            }
        }
        false
    }

    // ---- TubeFinSet ----

    pub fn new_tube_fin_set(&mut self) -> Id {
        let data = TubeFinData {
            auto_radius: true,
            outer_radius: TUBE_FIN_DEFAULT_RADIUS,
            thickness: f64::NAN,
            fins: 6,
            first_fin_offset_radians: 0.0,
        };
        let id = self.alloc(Kind::TubeFins(Box::new(data)), AxialMethod::Bottom);
        self.nodes[id].b.length = 0.1;
        id
    }

    /// BodyTube.addChild's hook: a tube fin set with no wall of its own takes the tube's.
    pub fn tube_fins_attached(&mut self, id: Id, tube: Id) {
        if self.tube_fin_thickness(id).is_nan() {
            let t = self.sym_thickness(tube);
            self.set_tube_fin_thickness(id, t);
        }
    }

    pub fn set_tube_fin_length(&mut self, id: Id, length: f64) {
        if equals(self.nodes[id].b.length, length) {
            return;
        }
        self.nodes[id].b.length = length;
        self.fire(id, BOTH_CHANGE);
    }

    pub fn tube_fin_outer_radius(&mut self, id: Id) -> f64 {
        let f = self.tube_fin(id);
        if f.auto_radius {
            return if f.fins < 3 {
                self.tube_fin_body_radius(id)
            } else {
                self.touching_radius(id)
            };
        }
        f.outer_radius
    }

    /// Java's `r *= sin / (1 - sin)`, in the source's order: r * (sin / (1 - sin)).
    fn touching_radius(&mut self, id: Id) -> f64 {
        let r = self.tube_fin_body_radius(id);
        let fin_sep = PI / self.tube_fin(id).fins as f64;
        r * (super::crmath::sin(fin_sep) / (1.0 - super::crmath::sin(fin_sep)))
    }

    /// getTubeSeparation: twice the gap to the touching radius; negative when the tubes overlap.
    pub fn tube_fin_separation(&mut self, id: Id) -> f64 {
        2.0 * (self.touching_radius(id) - self.tube_fin_outer_radius(id))
    }

    pub fn set_tube_fin_outer_radius(&mut self, id: Id, radius: f64) {
        let f = self.tube_fin(id);
        if f.outer_radius == radius && !f.auto_radius {
            return;
        }
        let f = self.tube_fin_mut(id);
        f.auto_radius = false;
        f.outer_radius = jmax(radius, 0.0);
        if f.thickness > f.outer_radius {
            f.thickness = f.outer_radius;
        }
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_tube_fin_outer_radius_automatic(&mut self, id: Id, auto: bool) {
        if self.tube_fin(id).auto_radius == auto {
            return;
        }
        self.tube_fin_mut(id).auto_radius = auto;
        self.fire(id, BOTH_CHANGE);
    }

    pub fn tube_fin_inner_radius(&mut self, id: Id) -> f64 {
        let or = self.tube_fin_outer_radius(id);
        jmax(or - self.tube_fin(id).thickness, 0.0)
    }

    pub fn tube_fin_thickness(&mut self, id: Id) -> f64 {
        let t = self.tube_fin(id).thickness;
        let or = self.tube_fin_outer_radius(id);
        jmin(t, or)
    }

    pub fn set_tube_fin_thickness(&mut self, id: Id, thickness: f64) {
        if self.tube_fin(id).thickness == thickness {
            return;
        }
        let or = self.tube_fin_outer_radius(id);
        self.tube_fin_mut(id).thickness = clamp(thickness, 0.0, or);
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_tube_fin_count(&mut self, id: Id, n: usize) {
        if self.tube_fin(id).fins == n {
            return;
        }
        self.tube_fin_mut(id).fins = n.clamp(1, 8);
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_tube_fin_base_rotation(&mut self, id: Id, r: f64) {
        let reduced = reduce_pi(r);
        if equals(reduced, self.tube_fin(id).first_fin_offset_radians) {
            return;
        }
        self.tube_fin_mut(id).first_fin_offset_radians = reduced;
        self.fire(id, BOTH_CHANGE);
    }

    pub fn tube_fin_instance_angles(&mut self, id: Id) -> Vec<f64> {
        let f = self.tube_fin(id);
        let increment = (2.0 * PI) / f.fins as f64;
        (0..f.fins)
            .map(|n| reduce_2pi(f.first_fin_offset_radians + increment * n as f64))
            .collect()
    }

    /// Each tube sits on the body surface, rolled to its angle.
    pub fn tube_fin_instance_offsets(&mut self, id: Id) -> Vec<Coord> {
        let body_radius = self.tube_fin_body_radius(id);
        let angles = self.tube_fin_instance_angles(id);
        angles
            .iter()
            .map(|a| {
                Transformation::rotate_x(*a).transform(&Coord::new(0.0, body_radius, 0.0, 0.0))
            })
            .collect()
    }

    /// TubeFinSet's parallel-axis shift uses its axial offset value, as OpenRocket does.
    pub fn tube_fin_long_unit_inertia(&mut self, id: Id) -> f64 {
        let or = self.tube_fin_outer_radius(id);
        let ir = self.tube_fin_inner_radius(id);
        let l = self.get_length(id);
        let inertia = (3.0 * (pow2(or) + pow2(ir)) + pow2(l)) / 12.0;
        let fins = self.tube_fin(id).fins;
        if fins == 1 {
            return inertia;
        }
        let mut total = 0.0;
        for _ in 0..fins {
            total += inertia + pow2(self.nodes[id].b.axial_offset);
        }
        total
    }

    pub fn tube_fin_rot_unit_inertia(&mut self, id: Id) -> f64 {
        let ir = self.tube_fin_inner_radius(id);
        let or = self.tube_fin_outer_radius(id);
        let i_center_mass = (pow2(ir) + pow2(or)) / 2.0;
        let fins = self.tube_fin(id).fins;
        if fins == 1 {
            return i_center_mass;
        }
        let or = self.tube_fin_outer_radius(id);
        let body = self.tube_fin_body_radius(id);
        fins as f64 * (i_center_mass + pow2(or) + body)
    }

    pub fn tube_fin_box_x(&mut self, id: Id) -> (f64, f64) {
        self.tube_fin_outer_radius(id);
        let length = self.nodes[id].b.length;
        (jmin(0.0, length), jmax(0.0, length))
    }

    /// The radius of the nearest body part above it, at this set's front in its parent's frame.
    pub fn tube_fin_body_radius(&mut self, id: Id) -> f64 {
        let x = self.nodes[id].b.position_x;
        let mut s = self.parent(id);
        while let Some(p) = s {
            if self.is_symmetric(p) {
                return self.get_radius_at(p, x);
            }
            s = self.parent(p);
        }
        0.0
    }

    pub fn tube_fin_volume(&mut self, id: Id) -> f64 {
        let or = self.tube_fin_outer_radius(id);
        let ir = self.tube_fin_inner_radius(id);
        let mut volume = or * or - ir * ir;
        volume *= PI;
        volume *= self.nodes[id].b.length;
        volume *= self.tube_fin(id).fins as f64;
        volume
    }

    /// One tube sits off the axis, turned by the base rotation; more average out to the axis.
    pub fn tube_fin_cg(&mut self, id: Id) -> Coord {
        let mass = self.get_component_mass(id);
        let half_length = self.nodes[id].b.length / 2.0;
        let r = self.tube_fin(id).first_fin_offset_radians;
        let rotation = if equals(r, 0.0) {
            Transformation::IDENTITY
        } else {
            Transformation::rotate_x(r)
        };
        if self.tube_fin(id).fins == 1 {
            let or = self.tube_fin_outer_radius(id);
            let body = self.tube_fin_body_radius(id);
            return rotation.transform(&Coord::new(half_length, or + body, 0.0, mass));
        }
        rotation.transform(&Coord::new(half_length, 0.0, 0.0, mass))
    }
}
