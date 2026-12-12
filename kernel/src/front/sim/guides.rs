//! Where a configuration's launch guides sit, as GuideClearanceListener.survey finds them: the launch lugs' aft end,
//! the guiding station of the best rail button line, and the aft end of the airframe. The kernel turns that into the
//! guide-aware rod length and the rail exit probe's offset (crate::sim::flight's listeners, effective_rod_length and
//! guide_offset); this side measures the geometry once per stage set.
use crate::front::math::jmax;
use crate::front::tree::{Cfg, Id, Tree};
use crate::layout::{MODEL_GUIDED, MODEL_UNGUIDED_BUTTONS};
use core::f64::consts::PI;

/// GuideClearanceListener.SAME_LINE_RADIANS (Math.toRadians(1), as java.lang.Math computes it) and SAME_STATION_M.
const SAME_LINE_RADIANS: f64 = 0.017453292519943295;
const SAME_STATION_M: f64 = 0.0005;

/// Two buttons stand on one line when their angles are within a degree, the long way round included.
fn same_line(a: f64, b: f64) -> bool {
    let mut d = (a - b).abs() % (2.0 * PI);
    if d > PI {
        d = 2.0 * PI - d;
    }
    d <= SAME_LINE_RADIANS
}

/// secondStationFromAft: a line guides until its second-to-last station leaves the rail, so the aft edge of the
/// aftmost button more than half a millimeter forward of the last one; NaN for a line of one station.
fn second_station_from_aft(centers: &[f64], aft_edges: &[f64]) -> f64 {
    let mut last = f64::NAN;
    for &c in centers {
        if last.is_nan() || c > last {
            last = c;
        }
    }
    if last.is_nan() {
        return f64::NAN;
    }
    let mut second = f64::NAN;
    let mut second_aft_edge = f64::NAN;
    for (i, &c) in centers.iter().enumerate() {
        if last - c <= SAME_STATION_M {
            continue;
        }
        if second.is_nan() || c > second {
            second = c;
            second_aft_edge = aft_edges[i];
        }
    }
    second_aft_edge
}

/// railGuideX: the buttons grouped into lines by angle, each line's guiding station, the aftmost of them.
fn rail_guide_x(angles: &[f64], centers: &[f64], aft_edges: &[f64]) -> f64 {
    let mut best = f64::NAN;
    let mut taken = vec![false; angles.len()];
    for i in 0..angles.len() {
        if taken[i] {
            continue;
        }
        let mut line_centers = Vec::new();
        let mut line_aft_edges = Vec::new();
        for j in i..angles.len() {
            if taken[j] || !same_line(angles[i], angles[j]) {
                continue;
            }
            taken[j] = true;
            line_centers.push(centers[j]);
            line_aft_edges.push(aft_edges[j]);
        }
        let x = second_station_from_aft(&line_centers, &line_aft_edges);
        if !x.is_nan() && (best.is_nan() || x > best) {
            best = x;
        }
    }
    best
}

/// overhang: how far the airframe reaches aft of a guide, never less than nothing.
fn overhang(max_x: f64, guide_x: f64) -> f64 {
    if max_x >= guide_x {
        max_x - guide_x
    } else {
        0.0
    }
}

/// getComponentLocations' x: every copy's front from the nose tip, each parent copy's own copies in turn (a rotation
/// about the axis leaves x as it is).
pub fn component_locations_x(t: &mut Tree, c: Id) -> Vec<f64> {
    let Some(parent) = t.parent(c) else {
        return t.instance_offsets(c).iter().map(|o| o.x).collect();
    };
    let own: Vec<f64> = t.instance_locations(c).iter().map(|l| l.x).collect();
    let parents = component_locations_x(t, parent);
    parents
        .iter()
        .flat_map(|p| own.iter().map(move |x| p + x))
        .collect()
}

/// A configuration's guides: MODEL_GUIDED with the overhang behind its last guide, MODEL_UNGUIDED_BUTTONS, or none.
/// The launcher's own guide when the design has one (buttons on a rail, lugs on a rod), else whichever it has, as
/// GuideClearanceListener.guideOffset.
pub fn guide_geometry(t: &mut Tree, cfg: Cfg, rail: bool) -> (u32, f64) {
    let mut lug_x = f64::NAN;
    let mut angles = Vec::new();
    let mut centers = Vec::new();
    let mut aft_edges = Vec::new();
    for c in t.get_active_components(cfg) {
        if t.is_lug(c) {
            for x in component_locations_x(t, c) {
                let aft = x + t.get_length(c);
                if lug_x.is_nan() || aft > lug_x {
                    lug_x = aft;
                }
            }
        } else if t.is_button(c) && t.button(c).launch_guide {
            // A button's origin is its axial center, so its aft edge is half its outer diameter behind.
            let radius = t.button(c).outer_diameter / 2.0;
            let angle = t.button(c).angle_offset_rad;
            for x in component_locations_x(t, c) {
                angles.push(angle);
                centers.push(x);
                aft_edges.push(x + radius);
            }
        }
    }
    let bound = t.config_max_x_aerodynamic(cfg);
    let max_x = if bound > 0.0 { bound } else { 0.0 };
    let button_x = rail_guide_x(&angles, &centers, &aft_edges);
    let lug = if lug_x.is_nan() {
        f64::NAN
    } else {
        overhang(max_x, lug_x)
    };
    let button = if button_x.is_nan() {
        f64::NAN
    } else {
        overhang(max_x, button_x)
    };
    if rail && !angles.is_empty() {
        return if button.is_nan() {
            (MODEL_UNGUIDED_BUTTONS, 0.0)
        } else {
            (MODEL_GUIDED, button)
        };
    }
    if !rail && !lug.is_nan() {
        return (MODEL_GUIDED, lug);
    }
    // guideOffset: the farther overhang of the two.
    match (lug.is_nan(), button.is_nan()) {
        (false, false) => (MODEL_GUIDED, jmax(lug, button)),
        (false, true) => (MODEL_GUIDED, lug),
        (true, false) => (MODEL_GUIDED, button),
        (true, true) => (
            if angles.is_empty() {
                0
            } else {
                MODEL_UNGUIDED_BUTTONS
            },
            0.0,
        ),
    }
}
