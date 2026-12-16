//! The exposed bases of a rocket whose centerline runs through in-line pods (one copy, on the axis): engine-java's
//! InlinePodBases, mmrocket-sim's law. OpenRocket asks the next component in the tree what covers a base and misses a
//! part that continues the body from inside an in-line pod; this asks by station. Only pod members, the bodies that
//! carry them and bases within an active pod member's length are answered here; the rest keep OpenRocket's answer.
use crate::front::assemblies::RadiusMethod;
use crate::front::math::{equals, jmax};
use crate::front::tree::{Cfg, Id, Kind, Tree};

/// FinSetCalc's afterbody-walk tolerance (m).
const STATION_TOL: f64 = 1e-6;

struct Station {
    component: Id,
    stage: Id,
    fore: f64,
    aft: f64,
    in_pod: bool,
    hosts_pod: bool,
}

/// Every centerline body in tree order, and the in-line pods with their stages; both empty without such a pod.
#[derive(Default)]
pub struct InlinePodBases {
    stations: Vec<Station>,
    pods: Vec<(Id, Id)>,
}

/// One copy on the axis, carrying a body. RELATIVE and SURFACE add the bodies' radii, so they are off it.
fn is_inline(t: &Tree, c: Id) -> bool {
    let Kind::Pod(r) = &t.nodes[c].k else {
        return false;
    };
    r.instance_count == 1
        && (r.radius_method == RadiusMethod::Coaxial
            || (r.radius_method == RadiusMethod::Free && equals(r.radius_offset, 0.0)))
        && t.children(c).iter().any(|&b| t.is_symmetric(b))
}

fn effective_aft_radius(t: &mut Tree, c: Id) -> f64 {
    let aft = t.get_aft_radius(c);
    if t.get_length(c) == 0.0 {
        jmax(t.get_fore_radius(c), aft)
    } else {
        aft
    }
}

impl InlinePodBases {
    pub fn new(t: &mut Tree) -> InlinePodBases {
        let mut bases = InlinePodBases::default();
        for stage in t.children(t.rocket) {
            if t.is_stage(stage) && !t.is_parallel(stage) {
                bases.add_line(t, stage, stage, false);
            }
        }
        if bases.pods.is_empty() {
            bases.stations.clear();
        }
        bases
    }

    fn add_line(&mut self, t: &mut Tree, line: Id, stage: Id, in_pod: bool) {
        for component in t.children(line) {
            if !t.is_symmetric(component) {
                continue;
            }
            let mut hosted = t.children(component);
            hosted.retain(|&c| is_inline(t, c));
            let fore = t.get_location_x(component);
            self.stations.push(Station {
                component,
                stage,
                fore,
                aft: fore + t.get_length(component),
                in_pod,
                hosts_pod: !hosted.is_empty(),
            });
            for pod in hosted {
                self.pods.push((pod, stage));
                self.add_line(t, pod, stage, true);
            }
        }
    }

    fn answers(&self, t: &mut Tree, cfg: Cfg, station: &Station) -> bool {
        station.in_pod
            || station.hosts_pod
            || self.stations.iter().any(|pod| {
                pod.in_pod
                    && station.aft >= pod.fore - STATION_TOL
                    && station.aft <= pod.aft + STATION_TOL
                    && t.is_component_active(cfg, pod.component)
            })
    }

    /// The radius covering a body's base of `aft_radius`, or `stock` where OpenRocket's answer stands.
    pub fn cover_radius(
        &self,
        t: &mut Tree,
        cfg: Cfg,
        component: Id,
        aft_radius: f64,
        stock: f64,
    ) -> f64 {
        let Some(own) = self.stations.iter().position(|s| s.component == component) else {
            return stock;
        };
        if !self.answers(t, cfg, &self.stations[own]) {
            return stock;
        }
        let base = self.stations[own].aft;
        let mut cover = 0.0;
        for (i, other) in self.stations.iter().enumerate() {
            if i == own || !t.is_component_active(cfg, other.component) {
                continue;
            }
            if (other.fore - base).abs() <= STATION_TOL && other.aft > base + STATION_TOL {
                cover = jmax(cover, t.get_fore_radius(other.component));
            } else if other.fore < base - STATION_TOL && other.aft > base + STATION_TOL {
                cover = jmax(cover, t.get_radius_at(other.component, base - other.fore));
            } else if (other.aft - base).abs() <= STATION_TOL {
                // Bodies ending together expose one base: the widest, then the first in tree order.
                let radius = effective_aft_radius(t, other.component);
                if radius > aft_radius || (radius == aft_radius && i < own) {
                    cover = jmax(cover, radius);
                }
            }
        }
        cover
    }

    /// The stage an in-line pod's nozzles exhaust with; None for any other assembly.
    pub fn wake_stage(&self, assembly: Id) -> Option<Id> {
        let found = self.pods.iter().find(|(pod, _)| *pod == assembly);
        found.map(|(_, stage)| *stage)
    }

    /// For a body on a centerline with in-line pods, its stage and whether its base is the one that stage and those
    /// pods exhaust through: the aftmost, the widest of those ending together. None for any other body.
    pub fn wake(&self, t: &mut Tree, component: Id) -> Option<(Id, bool)> {
        let own = self.stations.iter().find(|s| s.component == component)?;
        let stage = own.stage;
        if !self.pods.iter().any(|(_, s)| *s == stage) {
            return None;
        }
        let line = || self.stations.iter().filter(|s| s.stage == stage);
        let aftmost = line().fold(f64::NEG_INFINITY, |x, s| jmax(x, s.aft));
        let mut owner = None;
        let mut widest = f64::NEG_INFINITY;
        for s in line().filter(|s| s.aft >= aftmost - STATION_TOL) {
            let radius = effective_aft_radius(t, s.component);
            if radius > widest {
                owner = Some(s.component);
                widest = radius;
            }
        }
        Some((stage, owner == Some(component)))
    }
}
