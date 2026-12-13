//! The once-per-design half of OpenRocket's Barrowman calculators: what the *Calc constructors precompute
//! (SymmetricComponentCalc, FinSetCalc with its NACA 1307 model, TubeFinSetCalc) and the geometry warnings they hold.
//! The terms that depend on Mach and angle of attack are the kernel's (crate::aero). Each part's getters are read in
//! the constructor's order, because a read can settle an automatic radius.
use super::warnings::WarningSet;
use crate::front::body::Shape;
use crate::front::fins::{CrossSection, FinShape};
use crate::front::math::{EPSILON, clamp, equals, equals_within, hypot, jmax, jmin, pow2};
use crate::front::tree::{AxialMethod, Id, Tree};
use crate::layout::{
    AIRFOIL_BICONVEX, AIRFOIL_DOUBLEWEDGE, AIRFOIL_HEXAGONAL, AIRFOIL_HEXBLUNTBASE, AIRFOIL_NACA,
    AIRFOIL_NONE, AIRFOIL_SINGLEWEDGE, BodyAero, ButtonAero, CROSS_AIRFOIL, CROSS_ROUNDED,
    CROSS_SQUARE, FinAero, LugAero, NOSE_CONICAL, NOSE_NONE, NOSE_OTHER, SHAPE_CONICAL,
    SHAPE_ELLIPSOID, SHAPE_HAACK, SHAPE_NONE, SHAPE_OGIVE, SHAPE_PARABOLIC, SHAPE_POWER,
    TubeFinAero,
};
use core::f64::consts::PI;

/// A fin set's calculation: its FinAero row (but the pool offset), the chord lengths that go in the pool, its warnings,
/// and whether the interference switch fell to its default branch.
#[derive(Clone, Debug)]
pub struct FinGeometry {
    pub values: FinAero,
    pub chord_lengths: Vec<f64>,
    pub warnings: WarningSet,
    pub parallel_fins: bool,
}

/// A rail button's calculation: its ButtonAero row (but the pool offset) and each button's station from the nose tip.
#[derive(Clone, Debug)]
pub struct ButtonGeometry {
    pub values: ButtonAero,
    pub positions: Vec<f64>,
}

#[derive(Clone, Debug)]
pub enum PartGeometry {
    /// BodyAero but the drag calculator's fields (terminal, assembly, disk, base and nozzle areas).
    Body(BodyAero),
    Fin(Box<FinGeometry>),
    TubeFin(TubeFinAero, WarningSet),
    Lug(LugAero),
    Button(ButtonGeometry),
    Assembly,
}

fn shape_kind(s: Shape) -> u32 {
    match s {
        Shape::Conical => SHAPE_CONICAL,
        Shape::Ogive => SHAPE_OGIVE,
        Shape::Ellipsoid => SHAPE_ELLIPSOID,
        Shape::Power => SHAPE_POWER,
        Shape::Parabolic => SHAPE_PARABOLIC,
        Shape::Haack => SHAPE_HAACK,
    }
}

fn airfoil_kind(section: Option<&str>) -> Result<u32, String> {
    Ok(match section {
        None => AIRFOIL_NONE,
        Some("hexagonal") => AIRFOIL_HEXAGONAL,
        Some("naca") => AIRFOIL_NACA,
        Some("doublewedge") => AIRFOIL_DOUBLEWEDGE,
        Some("biconvex") => AIRFOIL_BICONVEX,
        Some("hexbluntbase") => AIRFOIL_HEXBLUNTBASE,
        Some("singlewedge") => AIRFOIL_SINGLEWEDGE,
        Some(other) => return Err(format!("Unknown airfoil section '{other}'")),
    })
}

/// SymmetricComponentCalc's constructor and the first-call cache of calculateNonaxialForces.
fn body_geometry(t: &mut Tree, c: Id) -> BodyAero {
    let length = t.get_length(c);
    let (fore_radius, aft_radius) = if length > 0.0 {
        let fore = t.get_fore_radius(c);
        (fore, t.get_aft_radius(c))
    } else {
        // A zero-length part is a disk: both ends take the larger radius.
        let fore = t.get_fore_radius(c);
        let r = jmax(fore, t.get_aft_radius(c));
        (r, r)
    };
    let fineness = length / (2.0 * (aft_radius - fore_radius).abs());
    let full_volume = t.full_volume(c);
    let planform_area = t.planform_area(c);
    let planform_center = t.planform_center(c);
    let wet_area = t.wet_area(c);
    let is_nose = {
        let fore = t.get_fore_radius(c);
        fore < 1e-9 && {
            let aft = t.get_aft_radius(c);
            aft > t.get_fore_radius(c)
        }
    };
    let transition = t.is_transition(c).then(|| t.tr(c).shape);
    let mut nose_shape = NOSE_NONE;
    if is_nose {
        nose_shape = if transition == Some(Shape::Conical) {
            NOSE_CONICAL
        } else {
            NOSE_OTHER
        };
    }
    let mut shape = SHAPE_NONE;
    let mut shape_parameter = 0.0;
    let mut frontal_area = 0.0;
    let mut sinphi = 0.0;
    let mut joint_sinphi = 0.0;
    if let Some(s) = transition {
        shape = shape_kind(s);
        shape_parameter = t.tr(c).shape_parameter;
        frontal_area = (PI * (fore_radius * fore_radius - aft_radius * aft_radius)).abs();
        let r = t.get_radius_at(c, 0.99 * length);
        joint_sinphi = (aft_radius - r) / hypot(aft_radius - r, 0.01 * length);
        sinphi = if shape == SHAPE_OGIVE && shape_parameter == 1.0 {
            0.0
        } else {
            joint_sinphi
        };
    }
    let mut v = BodyAero {
        nose_shape,
        shape,
        planform_area,
        planform_center,
        length,
        fore_radius,
        aft_radius,
        fineness,
        shape_parameter,
        sinphi,
        joint_sinphi,
        frontal_area,
        wet_area,
        ..BodyAero::default()
    };
    if equals(fore_radius, aft_radius) {
        v.is_tube = 1;
        v.cna = 0.0;
        v.cp = f64::NAN;
    } else {
        let a0 = PI * pow2(fore_radius);
        let a1 = PI * pow2(aft_radius);
        v.is_tube = 0;
        v.cna = 2.0 * (a1 - a0);
        v.cp = (length * a1 - full_volume) / (a1 - a0);
    }
    v
}

/// FinSetCalc.DIVISIONS.
const DIVISIONS: usize = 48;

/// Java's (int) cast of a double: toward zero, NaN to 0, saturating (Rust's `as` is the same).
fn java_int(x: f64) -> i64 {
    x as i32 as i64
}

struct Chords {
    mac_length: f64,
    mac_span: f64,
    mac_lead: f64,
    cos_gamma: f64,
    cos_gamma_lead: f64,
    cos_gamma_trail: f64,
    roll_sum: f64,
    root_lead: f64,
    root_trail: f64,
    chord_lengths: Vec<f64>,
}

/// calculateFinGeometry: the warnings, and the MAC and sweep from the chords at DIVISIONS stations.
fn fin_chords(
    t: &mut Tree,
    fins: Id,
    span: f64,
    warnings: &mut WarningSet,
    thickness: f64,
    body_radius: f64,
) -> Chords {
    let points = t.fin_points(fins);
    let mut down = false;
    for i in 1..points.len() {
        if points[i].y > points[i - 1].y + 0.001 && down {
            warnings.add("JAGGED_EDGED_FIN", &[fins]);
            break;
        }
        if points[i].y < points[i - 1].y - 0.001 {
            down = true;
        }
    }
    if body_radius > 0.0 && thickness > body_radius / 2.0 {
        warnings.add("THICK_FIN", &[fins]);
    }

    let points = t.fin_points_with_root(fins);
    let mut chord_lead = vec![f64::INFINITY; DIVISIONS];
    let mut chord_trail = vec![f64::NEG_INFINITY; DIVISIONS];
    let mut chord_length = vec![0.0; DIVISIONS];
    let last = (DIVISIONS - 1) as f64;
    for point in 1..points.len() {
        let (x1, y1) = (points[point - 1].x, points[point - 1].y);
        let (x2, y2) = (points[point].x, points[point].y);
        if equals_within(y1, y2, 0.001) {
            continue;
        }
        let mut i1 = java_int(((y1 * 1.0001) / span) * last).clamp(0, DIVISIONS as i64 - 1);
        let mut i2 = java_int(((y2 * 1.0001) / span) * last).clamp(0, DIVISIONS as i64 - 1);
        if i1 > i2 {
            core::mem::swap(&mut i1, &mut i2);
        }
        for i in i1 as usize..=i2 as usize {
            let y = (i as f64 * span) / last;
            let x = clamp(
                ((y - y2) / (y1 - y2)) * x1 + ((y1 - y) / (y1 - y2)) * x2,
                jmin(x1, x2),
                jmax(x1, x2),
            );
            if x < chord_lead[i] {
                chord_lead[i] = x;
            }
            if x > chord_trail[i] {
                chord_trail[i] = x;
            }
            if y1 < y2 {
                chord_length[i] -= x;
            } else {
                chord_length[i] += x;
            }
        }
    }
    for i in 0..DIVISIONS {
        if !chord_lead[i].is_finite() || !chord_trail[i].is_finite() {
            chord_lead[i] = 0.0;
            chord_trail[i] = 0.0;
        }
        if chord_length[i] < 0.0 || chord_length[i].is_nan() {
            chord_length[i] = 0.0;
        }
        if chord_length[i] > chord_trail[i] - chord_lead[i] {
            chord_length[i] = chord_trail[i] - chord_lead[i];
        }
    }

    let mut mac_length = 0.0;
    let mut mac_lead = 0.0;
    let mut mac_span = 0.0;
    let mut cos_gamma = 0.0;
    let mut cos_gamma_lead = 0.0;
    let mut cos_gamma_trail = 0.0;
    let mut roll_sum = 0.0;
    let mut area = 0.0;
    let radius = t.fin_front(fins).y;
    let dy = span / last;
    for i in 0..DIVISIONS {
        let length = chord_trail[i] - chord_lead[i];
        let y = i as f64 * dy;
        mac_length += length * length;
        mac_span += y * length;
        mac_lead += chord_lead[i] * length;
        area += length;
        roll_sum += chord_length[i] * pow2(radius + y);
        if i > 0 {
            let dx = (chord_trail[i] + chord_lead[i]) / 2.0
                - (chord_trail[i - 1] + chord_lead[i - 1]) / 2.0;
            let h = hypot(dx, dy);
            if h != 0.0 {
                cos_gamma += dy / h;
            }
            let dx = chord_lead[i] - chord_lead[i - 1];
            let h = hypot(dx, dy);
            if h != 0.0 {
                cos_gamma_lead += dy / h;
            }
            let dx = chord_trail[i] - chord_trail[i - 1];
            let h = hypot(dx, dy);
            if h != 0.0 {
                cos_gamma_trail += dy / h;
            }
        }
    }
    mac_length *= dy;
    mac_span *= dy;
    mac_lead *= dy;
    area *= dy;
    roll_sum *= dy;
    if area > EPSILON {
        mac_length /= area;
        mac_span /= area;
        mac_lead /= area;
    } else {
        mac_length = 0.0;
        mac_span = 0.0;
        mac_lead = 0.0;
    }
    cos_gamma /= last;
    cos_gamma_lead /= last;
    cos_gamma_trail /= last;
    Chords {
        mac_length,
        mac_span,
        mac_lead,
        cos_gamma,
        cos_gamma_lead,
        cos_gamma_trail,
        roll_sum,
        root_lead: chord_lead[0],
        root_trail: chord_trail[0],
        chord_lengths: chord_length,
    }
}

/// calculateInterferenceFinCount: fins on the same parent whose roots overlap this set's.
fn interference_fin_count(t: &mut Tree, fins: Id) -> Result<usize, String> {
    let parent = t.parent(fins).ok_or("fin set without parent component")?;
    let lead = t.to_relative_x(fins, 0.0, parent);
    let length = t.get_length(fins);
    let trail = t.to_relative_x(fins, length, parent);
    let own = t.fin(fins).fin_count;
    let count = if trail - lead < 0.007 {
        own
    } else {
        let mut count = 0;
        for c in t.children(parent) {
            if !t.is_fin_set(c) {
                continue;
            }
            let fin_lead = t.to_relative_x(c, 0.0, parent);
            let l = t.get_length(c);
            let fin_trail = t.to_relative_x(c, l, parent);
            if fin_lead < trail - 0.005 && fin_trail > lead + 0.005 {
                count += t.fin(c).fin_count;
            }
        }
        count
    };
    if count < own {
        return Err(format!(
            "Counted {count} parallel fins, when component itself has {own}"
        ));
    }
    Ok(count)
}

/// calculateAfterbodyFactor: body behind the trailing edge, in root chords, for the NACA 1307 carryover weight. The
/// parent's siblings are walked in station order from its aft end: a contiguous part adds its length, an overlapping
/// one only its length past the body so far, one wholly inside nothing, and the first gap ends the walk.
fn afterbody_factor(t: &mut Tree, fins: Id) -> f64 {
    let root_chord = t.get_length(fins);
    let parent = match t.parent(fins) {
        Some(p) if root_chord > EPSILON => p,
        _ => return 1.0,
    };
    let fin_top_in_parent = t.get_axial_offset_as(fins, AxialMethod::Top);
    // Signed: negative when the fin root overhangs the parent's aft end.
    let mut after_len = t.get_length(parent) - (fin_top_in_parent + root_chord);
    if after_len < 0.0 && after_len > -AFTERBODY_STATION_TOL {
        after_len = 0.0;
    }
    if let Some(grand) = t.parent(parent) {
        // Stable by fore station: (fore, aft, length).
        let mut parts: Vec<(f64, f64, f64)> = Vec::new();
        for c in t.children(grand) {
            if c == parent || !t.is_symmetric(c) {
                continue;
            }
            let f = t.get_position(c).x;
            let l = t.get_length(c);
            let mut j = parts.len();
            while j > 0 && parts[j - 1].0 > f {
                j -= 1;
            }
            parts.insert(j, (f, f + l, l));
        }
        let mut body_end = t.get_position(parent).x + t.get_length(parent);
        for &(fore, aft, len) in &parts {
            if fore > body_end + AFTERBODY_STATION_TOL {
                break;
            }
            if fore >= body_end - AFTERBODY_STATION_TOL {
                after_len += len;
                body_end = jmax(body_end, aft);
            } else if aft > body_end {
                after_len += jmax(0.0, aft - body_end);
                body_end = aft;
            }
        }
    }
    after_len = jmax(0.0, after_len);
    jmin(1.0, 0.5 + after_len / root_chord)
}

/// Station tolerance (m) for "flush" and "contiguous" in the afterbody walk.
const AFTERBODY_STATION_TOL: f64 = 1e-6;

/// calculateCylindricalAfterbodyEnd: flush, equal-radius body tubes in the same assembly count as one cylinder.
fn cylindrical_afterbody_end(t: &mut Tree, fins: Id, body_tube: Id) -> f64 {
    let fin_front = t.get_axial_offset_as(fins, AxialMethod::Absolute);
    let cylinder_radius = t.get_aft_radius(body_tube);
    let mut body_end =
        t.get_axial_offset_as(body_tube, AxialMethod::Absolute) + t.get_length(body_tube);
    let mut current = body_tube;
    while let Some(candidate) = t.next_symmetric(current) {
        if !t.is_body_tube(candidate) || t.parent(candidate) != t.parent(body_tube) {
            break;
        }
        let next_start = t.get_axial_offset_as(candidate, AxialMethod::Absolute);
        if !equals(body_end, next_start)
            || !equals(t.get_fore_radius(candidate), cylinder_radius)
            || !equals(t.get_aft_radius(candidate), cylinder_radius)
        {
            break;
        }
        body_end = next_start + t.get_length(candidate);
        current = candidate;
    }
    body_end - fin_front
}

const NACA_EDGE_EPSILON: f64 = 1.0e-6;
const NACA_MAX_RADIUS_SEMISPAN_RATIO: f64 = 0.6;

/// NACA1307FinBodyInterference.isApplicable: a trapezoid the charts cover, on enough constant-radius body.
fn naca_applicable(
    body_radius: f64,
    span: f64,
    root_chord: f64,
    tip_chord: f64,
    sweep: f64,
    aspect_ratio: f64,
    body_end: f64,
) -> bool {
    if !(body_radius > EPSILON)
        || !(span > EPSILON)
        || !(root_chord > EPSILON)
        || tip_chord < 0.0
        || tip_chord > root_chord
        || !(aspect_ratio > EPSILON)
        || body_end.is_nan()
        || body_end + NACA_EDGE_EPSILON < root_chord
    {
        return false;
    }
    let radius_semispan_ratio = body_radius / (body_radius + span);
    let trailing_edge_sweep = sweep + tip_chord - root_chord;
    let taper_ratio = tip_chord / root_chord;
    let maximum_sweep = root_chord - tip_chord;
    let leading_edge_fraction = if maximum_sweep <= NACA_EDGE_EPSILON {
        0.0
    } else {
        clamp(sweep / maximum_sweep, 0.0, 1.0)
    };
    let requires_missing_chart_fifteen_panel =
        taper_ratio < 0.5 - NACA_EDGE_EPSILON && leading_edge_fraction < 0.5 - NACA_EDGE_EPSILON;
    radius_semispan_ratio <= NACA_MAX_RADIUS_SEMISPAN_RATIO + NACA_EDGE_EPSILON
        && sweep >= -NACA_EDGE_EPSILON
        && trailing_edge_sweep <= NACA_EDGE_EPSILON
        && !requires_missing_chart_fifteen_panel
}

/// FinSetCalc's constructor.
fn fin_geometry(t: &mut Tree, fins: Id) -> Result<PartGeometry, String> {
    let mut warnings = WarningSet::default();
    let thickness = t.fin(fins).thickness;
    let body_radius = t.fin_body_radius(fins);
    let cant_angle = t.fin(fins).cant_radians;
    t.fin_span(fins);
    t.fin_planform_area(fins);
    let cross_section = match t.fin(fins).cross_section {
        CrossSection::Square => CROSS_SQUARE,
        CrossSection::Rounded => CROSS_ROUNDED,
        CrossSection::Airfoil => CROSS_AIRFOIL,
    };
    let trapezoid = match t.fin(fins).shape {
        FinShape::Trapezoid {
            tip_chord, sweep, ..
        } => Some((tip_chord, sweep)),
        _ => None,
    };
    let root_chord = t.nodes[fins].b.length;
    let rectangular = trapezoid.is_some_and(|(tip, _)| equals(root_chord, tip));
    let airfoil = airfoil_kind(t.fin(fins).airfoil_section.as_deref())?;
    // calculateFinGeometry
    let span = t.fin_span(fins);
    let fin_area = t.fin_planform_area(fins);
    let aspect_ratio = if fin_area < EPSILON {
        warnings.add("ZERO_AREA_FIN", &[fins]);
        0.0
    } else {
        (2.0 * pow2(span)) / fin_area
    };
    let chords = fin_chords(t, fins, span, &mut warnings, thickness, body_radius);
    let interference = interference_fin_count(t, fins)?;
    let afterbody = afterbody_factor(t, fins);

    // createBodyFinInterferenceModel
    let mut naca = (0, 0.0, 0.0, 0.0, 0.0);
    if let (Some((tip_chord, sweep)), Some(parent)) = (trapezoid, t.parent(fins))
        && t.is_body_tube(parent)
    {
        let fin_front = t.nodes[fins].b.position_x;
        if fin_front >= -EPSILON {
            let body_end = cylindrical_afterbody_end(t, fins, parent);
            if naca_applicable(
                body_radius,
                span,
                root_chord,
                tip_chord,
                sweep,
                aspect_ratio,
                body_end,
            ) {
                naca = (1, root_chord, tip_chord, sweep, body_end);
            }
        }
    }
    let f = t.fin(fins);
    let values = FinAero {
        interference_fin_count: interference as u32,
        has_naca: naca.0,
        cross_section,
        airfoil,
        rectangular: u32::from(rectangular),
        chord_offset: 0,
        fin_area,
        span,
        mac_span: chords.mac_span,
        mac_lead: chords.mac_lead,
        mac_length: chords.mac_length,
        cos_gamma: chords.cos_gamma,
        cos_gamma_lead: chords.cos_gamma_lead,
        cos_gamma_trail: chords.cos_gamma_trail,
        aspect_ratio,
        body_radius,
        afterbody_factor: afterbody,
        root_lead: chords.root_lead,
        root_trail: chords.root_trail,
        naca_root_chord: naca.1,
        naca_tip_chord: naca.2,
        naca_sweep: naca.3,
        naca_body_end: naca.4,
        thickness,
        roll_sum: chords.roll_sum,
        cant_angle,
        airfoil_le_diamond: f.airfoil_le_diamond,
        airfoil_te_diamond: f.airfoil_te_diamond,
        fin_le_radius: f.fin_le_radius,
    };
    Ok(PartGeometry::Fin(Box::new(FinGeometry {
        values,
        chord_lengths: chords.chord_lengths,
        warnings,
        // The interference switch's default branch, which also scales CNa by 0.75 in the kernel.
        parallel_fins: !(1..=8).contains(&interference),
    })))
}

/// TubeCalc's and TubeFinSetCalc's constructors.
fn tube_fin_geometry(t: &mut Tree, tubes: Id) -> PartGeometry {
    let length = t.get_length(tubes);
    let inner = t.tube_fin_inner_radius(tubes);
    let outer = t.tube_fin_outer_radius(tubes);
    let tube = lug_geometry_of(length, inner, outer);
    let mut warnings = WarningSet::default();
    if t.tube_fin(tubes).fins == 1 {
        warnings.add("TUBE_ISOLATED", &[tubes]);
    } else if t.tube_fin_separation(tubes) > EPSILON {
        warnings.add("TUBE_SEPARATION", &[tubes]);
    } else if t.tube_fin_separation(tubes) < -EPSILON {
        warnings.add("TUBE_OVERLAP", &[tubes]);
    }
    let body_radius = t.tube_fin_body_radius(tubes);
    let chord = t.get_length(tubes);
    let inner_radius = t.tube_fin_inner_radius(tubes);
    let outer_radius = t.tube_fin_outer_radius(tubes);
    let aspect_ratio = (2.0 * inner_radius) / chord;
    // The interstice between tube and body, and the wetted area, from the tangent triangle.
    let d = f64::sqrt(pow2(body_radius + outer_radius) - pow2(outer_radius));
    let a = d * outer_radius;
    let theta1 = libm::acos(outer_radius / (outer_radius + body_radius));
    let a1 = pow2(outer_radius) * theta1;
    let theta2 = PI / 2.0 - theta1;
    let a2 = pow2(body_radius) * theta2;
    let interstice_area = a - a1 - a2;
    let outer_area = chord * 2.0 * (PI - theta1) * outer_radius;
    let masked_area = chord * 2.0 * theta2 * body_radius;
    let wetted_area = outer_area - masked_area;
    let ar_prime = (2.0 * aspect_ratio) / PI;
    let cna = 2.0 * (ar_prime / (1.0 + ar_prime)) * PI * PI * inner_radius * chord;
    PartGeometry::TubeFin(
        TubeFinAero {
            outer_radius,
            chord,
            aspect_ratio,
            cna,
            body_radius,
            inner_diameter: tube.inner_diameter,
            inner_area: tube.inner_area,
            frontal_area: tube.frontal_area,
            interstice_area,
            wetted_area,
        },
        warnings,
    )
}

/// TubeCalc's constructor: the bore and the frontal ring.
fn lug_geometry_of(length: f64, inner_radius: f64, outer_radius: f64) -> LugAero {
    let inner_diameter = 2.0 * inner_radius;
    let inner_area = PI * pow2(inner_radius);
    let total_area = PI * pow2(outer_radius);
    LugAero {
        length,
        inner_diameter,
        inner_area,
        frontal_area: total_area - inner_area,
    }
}

/// RailButtonCalc's inputs, each button's station measured as toAbsolute does.
fn button_geometry(t: &mut Tree, b: Id) -> ButtonGeometry {
    let instance_count = t.instance_count(b);
    let offsets = t.button_instance_offsets(b);
    let mut positions = Vec::with_capacity(instance_count);
    for o in offsets.iter().take(instance_count) {
        positions.push(t.get_location_x(b) + o.x);
    }
    let d = t.button(b);
    ButtonGeometry {
        values: ButtonAero {
            instance_count: instance_count as u32,
            position_offset: 0,
            total_height: d.total_height,
            outer_diameter: d.outer_diameter,
            inner_diameter: d.inner_diameter,
            inner_height: d.total_height - d.flange_height - d.base_height,
        },
        positions,
    }
}

/// The calculation object createCalcObject builds for one part, with what its constructor reads. Launch lugs, rail
/// buttons and assemblies add no normal force; lugs and buttons carry their drag geometry.
pub fn part_geometry(t: &mut Tree, c: Id) -> Result<PartGeometry, String> {
    if t.is_fin_set(c) {
        return fin_geometry(t, c);
    }
    if t.is_tube_fins(c) {
        return Ok(tube_fin_geometry(t, c));
    }
    if t.is_symmetric(c) {
        return Ok(PartGeometry::Body(body_geometry(t, c)));
    }
    if t.is_lug(c) {
        let length = t.get_length(c);
        let l = t.lug(c);
        return Ok(PartGeometry::Lug(lug_geometry_of(
            length,
            l.radius - l.thickness,
            l.radius,
        )));
    }
    if t.is_button(c) {
        return Ok(PartGeometry::Button(button_geometry(t, c)));
    }
    if t.is_assembly(c) {
        return Ok(PartGeometry::Assembly);
    }
    Err(format!(
        "No aerodynamic calculator for component: {}",
        t.component_name(c)
    ))
}
