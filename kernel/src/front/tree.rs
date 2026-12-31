//! The base of OpenRocket's component tree (rocketcomponent/RocketComponent.java, ComponentAssembly, AxialStage,
//! Rocket, ExternalComponent, InternalComponent, StructuralComponent, FlightConfiguration).
//!
//! The class hierarchy becomes an arena: every part is a `Node` in `Tree::nodes`, its class a `Kind`, and each virtual
//! method a `Tree` method that matches on the kind. Getters take `&mut self` because OpenRocket's getters write: a read
//! settles an automatic radius or fills a cache, and the next read sees it. Setters keep OpenRocket's early returns and
//! clamps, which are order dependent; change events run the same update pass OpenRocket runs.
use super::assemblies::RingAssembly;
use super::body::{SymData, TransData, TubeData};
use super::external::{ButtonData, LugData};
use super::fins::{FinData, TubeFinData};
use super::mass_objects::MassData;
use super::math::{Coord, Transformation, equals, jmax, jmin};
use super::motor::CurveMotor;
use super::rings::RingData;
use crate::layout::CD_BODY_NONE;
use std::rc::Rc;

pub type Id = usize;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AxialMethod {
    Absolute,
    After,
    Top,
    Middle,
    Bottom,
}

/// position/AxialMethod.getAsPosition, in the Java source's operation order.
pub fn as_position(method: AxialMethod, offset: f64, inner_length: f64, outer_length: f64) -> f64 {
    match method {
        AxialMethod::Absolute | AxialMethod::Top => offset,
        AxialMethod::After => outer_length + offset,
        AxialMethod::Middle => offset + (outer_length - inner_length) / 2.0,
        AxialMethod::Bottom => offset + (outer_length - inner_length),
    }
}

/// position/AxialMethod.getAsOffset.
pub fn as_offset(method: AxialMethod, position: f64, inner_length: f64, outer_length: f64) -> f64 {
    match method {
        AxialMethod::Absolute | AxialMethod::Top => position,
        AxialMethod::After => position - outer_length,
        AxialMethod::Middle => position + (inner_length - outer_length) / 2.0,
        AxialMethod::Bottom => position + (inner_length - outer_length),
    }
}

/// ComponentChangeEvent types, as bit flags.
pub const MASS_CHANGE: u32 = 1;
pub const AERODYNAMIC_CHANGE: u32 = 2;
pub const BOTH_CHANGE: u32 = MASS_CHANGE | AERODYNAMIC_CHANGE;
pub const NONFUNCTIONAL_CHANGE: u32 = 4;
pub const TREE_CHANGE: u32 = 8;
pub const TREE_CHANGE_CHILDREN: u32 = 16;
pub const MOTOR_CHANGE: u32 = 32;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MaterialType {
    Bulk,
    Surface,
    Line,
}

impl MaterialType {
    pub fn key(self) -> &'static str {
        match self {
            MaterialType::Bulk => "bulk",
            MaterialType::Surface => "surface",
            MaterialType::Line => "line",
        }
    }
}

/// material/Material, as far as mass goes.
#[derive(Clone, Debug)]
pub struct Material {
    pub kind: MaterialType,
    pub name: Rc<str>,
    pub density: f64,
}

impl Material {
    pub fn new(kind: MaterialType, name: &str, density: f64) -> Material {
        Material {
            kind,
            name: Rc::from(name),
            density,
        }
    }

    /// Material.equals: same type and name, density within MathUtil.equals.
    pub fn equals(&self, o: &Material) -> bool {
        o.kind == self.kind && o.name == self.name && equals(o.density, self.density)
    }

    /// The shim Databases' densities for the materials OpenRocket's preferences default to.
    pub fn default_bulk() -> Material {
        Material::new(MaterialType::Bulk, "Cardboard", 680.0)
    }

    pub fn default_surface() -> Material {
        Material::new(MaterialType::Surface, "Ripstop nylon", 0.067)
    }

    pub fn default_line() -> Material {
        Material::new(
            MaterialType::Line,
            "Elastic cord (round 2 mm, 1/16 in)",
            0.0018,
        )
    }

    pub fn delrin() -> Material {
        Material::new(MaterialType::Bulk, "Delrin", 1420.0)
    }
}

/// The engine's translator is a bare DebugTranslator, so every default name is its key in brackets.
pub fn default_name(key: &str) -> String {
    format!("[{key}]")
}

/// A motor mount's single flight configuration (motor/MotorConfiguration).
#[derive(Clone, Debug)]
pub struct MotorConfig {
    pub motor: Option<Rc<CurveMotor>>,
    pub ignition_event: String,
    pub ignition_delay: f64,
    /// s: infinity for a plugged motor (Motor.PLUGGED_DELAY).
    pub ejection_delay: f64,
    /// m: the nozzle exit diameter for powered base drag; 0 when unknown.
    pub nozzle_exit_diameter: f64,
    /// m: this configuration's own exit for the motor (desktop's MotorConfiguration.nozzleExitDiameter), flown in place
    /// of a blank stage exit on every model; 0 when none.
    pub own_nozzle_exit: f64,
    /// m: the motor's published exit, flown in place of a blank stage exit on the MMRocket model; 0 when none.
    pub published_nozzle_exit: f64,
    /// m: the throat the MMRocket model's tail-off reads: the published one, for a motor whose exit flies; 0 otherwise.
    pub nozzle_throat_diameter: f64,
    /// m: the motor's published throat; 0 when none.
    pub published_nozzle_throat: f64,
}

/// astra's own: an overridden CD that follows the airframe's drag (AeroPart.cd_body_*).
#[derive(Clone, Copy, Debug)]
pub struct CdBody {
    pub mode: u32,
    pub includes_base: bool,
    pub ratio: f64,
    pub reference_radius: f64,
}

/// ExternalComponent.Finish roughness sizes, m, by the host's finish names.
pub fn finish_roughness(key: &str) -> Option<f64> {
    Some(match key {
        "rough" => 500.0e-6,
        "roughunfinished" => 250.0e-6,
        "unfinished" => 150.0e-6,
        "normal" | "regular" => 60.0e-6,
        "smooth" => 20.0e-6,
        "optimum" => 5.0e-6,
        "polished" => 2.0e-6,
        "finishpolished" => 0.5e-6,
        "mirror" => 0.0e-6,
        _ => return None,
    })
}

/// StageSeparationConfiguration.SeparationEvent, by the facade's key.
#[derive(Clone, Debug)]
pub struct StageData {
    pub stage_number: i32,
    /// m: the stage's nozzle exit diameter, applied to its motors as they are set (0 when unknown).
    pub nozzle_exit_diameter: f64,
    /// The host's `nozzleOff`: on the MMRocket model the stage's motors fly no nozzle (mmrocket-sim's "nozzle effects
    /// off", a stage exit of 0 in its files), unless the stage has a typed exit. No other model reads it.
    pub nozzle_off: bool,
    pub separation_event: String,
    pub separation_delay: f64,
    pub separation_altitude: f64,
}

/// The fields every RocketComponent has, plus the material and finish the material-bearing classes add.
#[derive(Clone, Debug)]
pub struct Base {
    pub name: String,
    pub length: f64,
    pub axial_method: AxialMethod,
    pub axial_offset: f64,
    /// position.getX(), relative to the parent's front.
    pub position_x: f64,
    pub override_mass: f64,
    pub mass_overridden: bool,
    pub override_subcomponents_mass: bool,
    pub override_cgx: f64,
    pub cg_overridden: bool,
    pub override_subcomponents_cg: bool,
    pub override_cd: f64,
    pub cd_overridden: bool,
    pub override_subcomponents_cd: bool,
    pub cd_body: CdBody,
    pub bypass: bool,
    /// getComponentLocations()[0].getX(), cached as OpenRocket caches the locations.
    pub cached_location_x: Option<f64>,
    /// ExternalComponent's, StructuralComponent's, RecoveryDevice's or ShockCord's material; unused elsewhere.
    pub material: Material,
    /// m: an external part's surface finish; regular paint by default.
    pub roughness: f64,
}

/// A part's class. The layered data structs stand in for OpenRocket's abstract classes.
#[derive(Clone, Debug)]
pub enum Kind {
    Rocket,
    Stage(StageData),
    /// ParallelStage: an AxialStage that is also a ring of copies.
    Parallel(StageData, RingAssembly),
    Pod(RingAssembly),
    /// Transition, or NoseCone when `TransData::nose` is set.
    Transition(Box<SymData>, Box<TransData>),
    BodyTube(Box<SymData>, Box<TubeData>),
    /// TrapezoidFinSet, EllipticalFinSet and FreeformFinSet.
    Fins(Box<FinData>),
    TubeFins(Box<TubeFinData>),
    Lug(Box<LugData>),
    Button(Box<ButtonData>),
    /// TubeCoupler, CenteringRing, Bulkhead, EngineBlock and InnerTube.
    Ring(Box<RingData>),
    /// MassComponent, Parachute, Streamer and ShockCord.
    Mass(Box<MassData>),
}

#[derive(Clone, Debug)]
pub struct Node {
    pub parent: Option<Id>,
    pub children: Vec<Id>,
    pub b: Base,
    pub k: Kind,
    /// The host's node id, when the tree gave one.
    pub app_id: Option<String>,
}

/// An InstanceContext: one copy of an active part, where it is, and where its parent's copy is.
#[derive(Clone, Copy, Debug)]
pub struct InstanceContext {
    pub component: Id,
    pub instance_number: usize,
    pub transform: Transformation,
    pub parent_transform: Transformation,
}

/// getActiveInstances' answer: parts in order of first appearance, each with its copies.
pub type Instances = Vec<(Id, Vec<InstanceContext>)>;

#[derive(Clone, Copy, Debug)]
pub struct Bounds {
    pub length: f64,
    pub length_aerodynamic: f64,
    pub max_x_aerodynamic: f64,
}

/// A FlightConfiguration: which stages are inactive, and its bounds cache.
#[derive(Clone, Debug, Default)]
pub struct Config {
    inactive: Vec<i32>,
    bounds: Option<Bounds>,
}

impl Config {
    fn set_inactive(&mut self, n: i32, inactive: bool) {
        let at = self.inactive.iter().position(|&s| s == n);
        match (at, inactive) {
            (None, true) => self.inactive.push(n),
            (Some(i), false) => {
                self.inactive.remove(i);
            }
            _ => {}
        }
    }

    fn is_inactive(&self, n: i32) -> bool {
        self.inactive.contains(&n)
    }
}

/// Which configuration a read weighs: the rocket's selected one, or one of `Tree::configs`.
pub type Cfg = usize;
pub const SELECTED: Cfg = 0;

/// An x extent; min above max means empty (BoundingBox starts inverted).
#[derive(Clone, Copy)]
struct ExtentX {
    min: f64,
    max: f64,
}

impl ExtentX {
    fn empty() -> ExtentX {
        ExtentX {
            min: f64::MAX,
            max: -f64::MAX,
        }
    }

    fn update(&mut self, x: f64) {
        if self.min > x {
            self.min = x;
        }
        if self.max < x {
            self.max = x;
        }
    }

    fn merge(&mut self, other: &ExtentX) {
        if other.min > other.max {
            return;
        }
        self.update(other.min);
        self.update(other.max);
    }

    fn span(&self) -> f64 {
        if self.min > self.max {
            0.0
        } else {
            self.max - self.min
        }
    }
}

/// The rocket and every part built for it.
#[derive(Clone, Debug)]
pub struct Tree {
    pub nodes: Vec<Node>,
    pub rocket: Id,
    pub events_enabled: bool,
    /// [SELECTED] is the rocket's own configuration; reads push temporary ones and drop them.
    pub configs: Vec<Config>,
    /// Every stage in tree order, kept until a part joins the tree.
    stages: Option<Vec<Id>>,
}

impl Default for Tree {
    fn default() -> Self {
        Tree::new()
    }
}

impl Tree {
    /// A tree holding a new Rocket.
    pub fn new() -> Tree {
        let mut t = Tree {
            nodes: Vec::new(),
            rocket: 0,
            events_enabled: false,
            configs: vec![Config::default()],
            stages: None,
        };
        t.rocket = t.alloc(Kind::Rocket, AxialMethod::Absolute);
        t
    }

    /// A new part with no parent: RocketComponent's constructor.
    pub fn alloc(&mut self, k: Kind, method: AxialMethod) -> Id {
        let id = self.nodes.len();
        self.nodes.push(Node {
            parent: None,
            children: Vec::new(),
            b: Base {
                name: String::new(),
                length: 0.0,
                axial_method: method,
                axial_offset: 0.0,
                position_x: 0.0,
                override_mass: 0.0,
                mass_overridden: false,
                override_subcomponents_mass: false,
                override_cgx: 0.0,
                cg_overridden: false,
                override_subcomponents_cg: false,
                override_cd: 0.0,
                cd_overridden: false,
                override_subcomponents_cd: false,
                cd_body: CdBody {
                    mode: CD_BODY_NONE,
                    includes_base: true,
                    ratio: f64::NAN,
                    reference_radius: f64::NAN,
                },
                bypass: false,
                cached_location_x: None,
                material: Material::default_bulk(),
                roughness: 60.0e-6,
            },
            k,
            app_id: None,
        });
        self.nodes[id].b.name = self.component_name(id);
        id
    }

    pub fn n(&self, id: Id) -> &Node {
        &self.nodes[id]
    }

    pub fn nm(&mut self, id: Id) -> &mut Node {
        &mut self.nodes[id]
    }

    pub fn b(&self, id: Id) -> &Base {
        &self.nodes[id].b
    }

    pub fn bm(&mut self, id: Id) -> &mut Base {
        &mut self.nodes[id].b
    }

    pub fn parent(&self, id: Id) -> Option<Id> {
        self.nodes[id].parent
    }

    pub fn children(&self, id: Id) -> Vec<Id> {
        self.nodes[id].children.clone()
    }

    pub fn child_count(&self, id: Id) -> usize {
        self.nodes[id].children.len()
    }

    pub fn index_in_parent(&self, id: Id) -> Option<usize> {
        let p = self.nodes[id].parent?;
        self.nodes[p].children.iter().position(|&c| c == id)
    }

    // ---- class tests ----

    pub fn is_rocket(&self, id: Id) -> bool {
        matches!(self.nodes[id].k, Kind::Rocket)
    }

    /// instanceof AxialStage: ParallelStage included.
    pub fn is_stage(&self, id: Id) -> bool {
        matches!(self.nodes[id].k, Kind::Stage(_) | Kind::Parallel(..))
    }

    pub fn is_parallel(&self, id: Id) -> bool {
        matches!(self.nodes[id].k, Kind::Parallel(..))
    }

    pub fn is_pod(&self, id: Id) -> bool {
        matches!(self.nodes[id].k, Kind::Pod(_))
    }

    /// instanceof ComponentAssembly.
    pub fn is_assembly(&self, id: Id) -> bool {
        matches!(
            self.nodes[id].k,
            Kind::Rocket | Kind::Stage(_) | Kind::Parallel(..) | Kind::Pod(_)
        )
    }

    /// instanceof SymmetricComponent.
    pub fn is_symmetric(&self, id: Id) -> bool {
        matches!(self.nodes[id].k, Kind::Transition(..) | Kind::BodyTube(..))
    }

    /// instanceof Transition: NoseCone included.
    pub fn is_transition(&self, id: Id) -> bool {
        matches!(self.nodes[id].k, Kind::Transition(..))
    }

    pub fn is_nose(&self, id: Id) -> bool {
        matches!(&self.nodes[id].k, Kind::Transition(_, t) if t.nose.is_some())
    }

    pub fn is_body_tube(&self, id: Id) -> bool {
        matches!(self.nodes[id].k, Kind::BodyTube(..))
    }

    /// instanceof FinSet: the trapezoidal, elliptical and freeform sets, not TubeFinSet.
    pub fn is_fin_set(&self, id: Id) -> bool {
        matches!(self.nodes[id].k, Kind::Fins(_))
    }

    pub fn is_freeform(&self, id: Id) -> bool {
        matches!(&self.nodes[id].k, Kind::Fins(f) if f.is_freeform())
    }

    /// getAssembly: the nearest stage or pod set, this part included; the rocket is the last assembly up any branch.
    pub fn get_assembly(&self, id: Id) -> Id {
        let mut cur = Some(id);
        while let Some(c) = cur {
            if self.is_assembly(c) {
                return c;
            }
            cur = self.parent(c);
        }
        self.rocket
    }

    pub fn is_lug(&self, id: Id) -> bool {
        matches!(self.nodes[id].k, Kind::Lug(_))
    }

    pub fn is_button(&self, id: Id) -> bool {
        matches!(self.nodes[id].k, Kind::Button(_))
    }

    pub fn is_tube_fins(&self, id: Id) -> bool {
        matches!(self.nodes[id].k, Kind::TubeFins(_))
    }

    /// instanceof RingComponent.
    pub fn is_ring(&self, id: Id) -> bool {
        matches!(self.nodes[id].k, Kind::Ring(_))
    }

    /// instanceof MassObject.
    pub fn is_mass_object(&self, id: Id) -> bool {
        matches!(self.nodes[id].k, Kind::Mass(_))
    }

    /// ExternalComponent: bodies, fins, lugs and buttons.
    pub fn is_external(&self, id: Id) -> bool {
        matches!(
            self.nodes[id].k,
            Kind::Transition(..)
                | Kind::BodyTube(..)
                | Kind::Fins(_)
                | Kind::TubeFins(_)
                | Kind::Lug(_)
                | Kind::Button(_)
        )
    }

    /// InternalComponent: rings and mass objects.
    pub fn is_internal(&self, id: Id) -> bool {
        matches!(self.nodes[id].k, Kind::Ring(_) | Kind::Mass(_))
    }

    /// BodyComponent.
    pub fn is_body_component(&self, id: Id) -> bool {
        self.is_symmetric(id)
    }

    /// PodSet or ParallelStage: the assemblies a body tube accepts.
    pub fn is_ring_assembly(&self, id: Id) -> bool {
        matches!(self.nodes[id].k, Kind::Pod(_) | Kind::Parallel(..))
    }

    /// MotorMount: BodyTube and InnerTube.
    pub fn is_motor_mount_kind(&self, id: Id) -> bool {
        match &self.nodes[id].k {
            Kind::BodyTube(..) => true,
            Kind::Ring(r) => r.is_inner_tube(),
            _ => false,
        }
    }

    /// RadialParent: the parts automatic rings and mass objects size against.
    pub fn is_radial_parent(&self, id: Id) -> bool {
        match &self.nodes[id].k {
            Kind::Transition(..) | Kind::BodyTube(..) => true,
            Kind::Ring(r) => r.is_radial_parent(),
            _ => false,
        }
    }

    // ---- virtual methods ----

    pub fn component_name(&self, id: Id) -> String {
        let key = match &self.nodes[id].k {
            Kind::Rocket => "Rocket.compname.Rocket",
            Kind::Stage(_) => "Stage.Stage",
            Kind::Parallel(..) => "BoosterSet.BoosterSet",
            Kind::Pod(_) => "PodSet.PodSet",
            Kind::Transition(_, t) => {
                if t.nose.is_some() {
                    "NoseCone.NoseCone"
                } else {
                    "Transition.Transition"
                }
            }
            Kind::BodyTube(..) => "BodyTube.BodyTube",
            Kind::Fins(f) => f.component_name_key(),
            Kind::TubeFins(_) => "TubeFinSet.TubeFinSet",
            Kind::Lug(_) => "LaunchLug.Launchlug",
            Kind::Button(_) => "RailButton.RailButton",
            Kind::Ring(r) => r.component_name_key(),
            Kind::Mass(m) => m.component_name_key(),
        };
        default_name(key)
    }

    pub fn is_compatible(&self, id: Id, c: Id) -> bool {
        match &self.nodes[id].k {
            Kind::Rocket => self.is_stage(c),
            Kind::Stage(_) | Kind::Parallel(..) | Kind::Pod(_) => self.is_body_component(c),
            Kind::Transition(..) => self.is_internal(c) || self.is_freeform(c),
            Kind::BodyTube(..) => {
                self.is_ring_assembly(c)
                    || self.is_internal(c)
                    || (self.is_external(c) && !self.is_body_component(c))
            }
            Kind::Ring(r) => r.accepts_internal() && self.is_internal(c),
            Kind::Mass(m) => m.accepts_internal() && self.is_internal(c),
            _ => false,
        }
    }

    pub fn is_massive(&self, id: Id) -> bool {
        !self.is_assembly(id)
    }

    /// isAerodynamic: outer parts count toward the aerodynamic length.
    pub fn is_aerodynamic(&self, id: Id) -> bool {
        self.is_external(id)
    }

    pub fn is_after(&self, id: Id) -> bool {
        match &self.nodes[id].k {
            Kind::Stage(_) | Kind::Transition(..) | Kind::BodyTube(..) => true,
            Kind::Parallel(..)
            | Kind::Pod(_)
            | Kind::Fins(_)
            | Kind::TubeFins(_)
            | Kind::Lug(_)
            | Kind::Button(_) => false,
            Kind::Mass(_) => false,
            Kind::Ring(r) if r.is_inner_tube() => false,
            _ => self.nodes[id].b.axial_method == AxialMethod::After,
        }
    }

    pub fn get_length(&mut self, id: Id) -> f64 {
        match self.nodes[id].k {
            Kind::Rocket => self.config_length(SELECTED),
            Kind::Mass(_) => self.mass_object_length(id),
            _ => self.nodes[id].b.length,
        }
    }

    pub fn get_component_mass(&mut self, id: Id) -> f64 {
        match self.nodes[id].k {
            Kind::Rocket | Kind::Stage(_) | Kind::Parallel(..) | Kind::Pod(_) => 0.0,
            Kind::Fins(_) => self.fin_component_mass(id),
            Kind::Ring(_) => self.ring_component_mass(id),
            Kind::Mass(_) => self.mass_object_component_mass(id),
            // ExternalComponent: density times volume.
            _ => {
                let v = self.get_component_volume(id);
                self.nodes[id].b.material.density * v
            }
        }
    }

    pub fn get_component_volume(&mut self, id: Id) -> f64 {
        match self.nodes[id].k {
            Kind::Transition(..) => self.sym_volume(id),
            Kind::BodyTube(..) => self.tube_volume(id),
            Kind::Fins(_) => self.fin_volume(id),
            Kind::TubeFins(_) => self.tube_fin_volume(id),
            Kind::Lug(_) => self.lug_volume(id),
            Kind::Button(_) => self.button_volume(id),
            _ => 0.0,
        }
    }

    pub fn get_component_cg(&mut self, id: Id) -> Coord {
        match self.nodes[id].k {
            Kind::Rocket | Kind::Stage(_) | Kind::Parallel(..) | Kind::Pod(_) => Coord::ZERO,
            Kind::Transition(..) => self.sym_cg(id),
            Kind::BodyTube(..) => self.tube_cg(id),
            Kind::Fins(_) => self.fin_cg(id),
            Kind::TubeFins(_) => self.tube_fin_cg(id),
            Kind::Lug(_) => self.lug_cg(id),
            Kind::Button(_) => self.button_cg(id),
            Kind::Ring(_) => self.ring_cg(id),
            Kind::Mass(_) => self.mass_object_cg(id),
        }
    }

    /// Inertia about the part's own axis, per unit mass (getRotationalUnitInertia).
    pub fn rot_unit_inertia(&mut self, id: Id) -> f64 {
        match self.nodes[id].k {
            Kind::Rocket | Kind::Stage(_) | Kind::Parallel(..) | Kind::Pod(_) => 0.0,
            Kind::Transition(..) => self.sym_rot_unit_inertia(id),
            Kind::BodyTube(..) => self.tube_rot_unit_inertia(id),
            Kind::Fins(_) => self.fin_rot_unit_inertia(id),
            Kind::TubeFins(_) => self.tube_fin_rot_unit_inertia(id),
            Kind::Lug(_) => self.lug_rot_unit_inertia(id),
            Kind::Button(_) => 0.0,
            Kind::Ring(_) => self.ring_rot_unit_inertia(id),
            Kind::Mass(_) => self.mass_object_rot_unit_inertia(id),
        }
    }

    /// Inertia about a transverse axis through the part's CG, per unit mass (getLongitudinalUnitInertia).
    pub fn long_unit_inertia(&mut self, id: Id) -> f64 {
        match self.nodes[id].k {
            Kind::Rocket | Kind::Stage(_) | Kind::Parallel(..) | Kind::Pod(_) => 0.0,
            Kind::Transition(..) => self.sym_long_unit_inertia(id),
            Kind::BodyTube(..) => self.tube_long_unit_inertia(id),
            Kind::Fins(_) => self.fin_long_unit_inertia(id),
            Kind::TubeFins(_) => self.tube_fin_long_unit_inertia(id),
            Kind::Lug(_) => self.lug_long_unit_inertia(id),
            Kind::Button(_) => 0.0,
            Kind::Ring(_) => self.ring_long_unit_inertia(id),
            Kind::Mass(_) => self.mass_object_long_unit_inertia(id),
        }
    }

    /// BoxBounded.getInstanceBoundingBox, x extent only, in the part's own frame; None for an empty box.
    pub fn instance_box_x(&mut self, id: Id) -> Option<(f64, f64)> {
        match self.nodes[id].k {
            Kind::Transition(..) => Some(self.sym_box_x(id)),
            Kind::BodyTube(..) => Some(self.tube_box_x(id)),
            Kind::Fins(_) => Some(self.fin_box_x(id)),
            Kind::TubeFins(_) => Some(self.tube_fin_box_x(id)),
            Kind::Lug(_) => {
                let length = self.get_length(id);
                Some((jmin(0.0, length), jmax(0.0, length)))
            }
            Kind::Button(_) => Some(self.button_box_x(id)),
            Kind::Ring(_) => {
                let length = self.get_length(id);
                self.ring_outer_radius(id);
                Some((jmin(0.0, length), jmax(0.0, length)))
            }
            _ => None,
        }
    }

    /// getComponentBounds for the parts that are not BoxBounded (the mass objects); None for a BoxBounded part.
    pub fn legacy_bounds_x(&mut self, id: Id) -> Option<(f64, f64)> {
        match self.nodes[id].k {
            Kind::Mass(_) => Some(self.mass_object_bounds_x(id)),
            _ => None,
        }
    }

    /// For a RingInstanceable assembly: how far its copies sit off its parent's axis as seen from c.
    pub fn ring_radius_for(&mut self, id: Id, c: Id) -> Option<f64> {
        let (method, offset) = match &self.nodes[id].k {
            Kind::Pod(r) | Kind::Parallel(_, r) => (r.radius_method, r.radius_offset),
            _ => return None,
        };
        let parent = self.parent(id);
        Some(self.radius_of(method, parent, c, offset))
    }

    /// RadiusPositionable.getBoundingRadius, or None for a part that is not RadiusPositionable.
    pub fn bounding_radius(&mut self, id: Id) -> Option<f64> {
        match self.nodes[id].k {
            Kind::Pod(_) | Kind::Parallel(..) => Some(self.assembly_bounding_radius(id)),
            Kind::Fins(_) => Some(0.0),
            Kind::TubeFins(_) => {
                let body = self.tube_fin_body_radius(id);
                Some(body + self.tube_fin_outer_radius(id))
            }
            _ => None,
        }
    }

    pub fn instance_count(&mut self, id: Id) -> usize {
        match &self.nodes[id].k {
            Kind::Pod(r) | Kind::Parallel(_, r) => r.instance_count,
            Kind::Fins(f) => f.fin_count,
            Kind::TubeFins(f) => f.fins,
            Kind::Lug(l) => l.instance_count,
            Kind::Button(b) => b.instance_count,
            Kind::Ring(r) => r.instance_count(),
            _ => 1,
        }
    }

    /// getInstanceOffsets: each copy's place relative to this part's reference point.
    pub fn instance_offsets(&mut self, id: Id) -> Vec<Coord> {
        match self.nodes[id].k {
            Kind::Pod(_) | Kind::Parallel(..) => self.ring_assembly_offsets(id),
            Kind::Fins(_) => self.fin_instance_offsets(id),
            Kind::TubeFins(_) => self.tube_fin_instance_offsets(id),
            Kind::Lug(_) => self.lug_instance_offsets(id),
            Kind::Button(_) => self.button_instance_offsets(id),
            Kind::Ring(_) => self.ring_instance_offsets(id),
            _ => vec![Coord::ZERO],
        }
    }

    /// getInstanceAngles: each copy's roll about the axis.
    pub fn instance_angles(&mut self, id: Id) -> Vec<f64> {
        match self.nodes[id].k {
            Kind::Pod(_) | Kind::Parallel(..) => self.ring_assembly_angles(id),
            Kind::Fins(_) => self.fin_instance_angles(id),
            Kind::TubeFins(_) => self.tube_fin_instance_angles(id),
            _ => {
                let n = self.instance_count(id);
                vec![0.0; n]
            }
        }
    }

    /// getPosition(): only ever moved along the axis.
    pub fn get_position(&self, id: Id) -> Coord {
        Coord::new(self.nodes[id].b.position_x, 0.0, 0.0, 0.0)
    }

    /// getInstanceLocations: position plus each offset.
    pub fn instance_locations(&mut self, id: Id) -> Vec<Coord> {
        let center = self.get_position(id);
        self.instance_offsets(id)
            .iter()
            .map(|o| center.add(o))
            .collect()
    }

    // ---- overrides ----

    /// getMass: the override if set, else the part's own mass.
    pub fn get_mass(&mut self, id: Id) -> f64 {
        if self.nodes[id].b.mass_overridden {
            return self.nodes[id].b.override_mass;
        }
        self.get_component_mass(id)
    }

    /// getSectionMass: this part and everything under it, stopping at a subtree mass override.
    pub fn get_section_mass(&mut self, id: Id) -> f64 {
        let mut subtotal = self.get_mass(id);
        let b = &self.nodes[id].b;
        if b.mass_overridden && b.override_subcomponents_mass {
            return subtotal;
        }
        for c in self.children(id) {
            subtotal += self.get_section_mass(c);
        }
        subtotal
    }

    /// getCG: the possibly overridden CG, weighted with the possibly overridden mass.
    pub fn get_cg(&mut self, id: Id) -> Coord {
        if self.nodes[id].b.cg_overridden {
            let cg = self.get_override_cg(id);
            let m = self.get_mass(id);
            return cg.set_weight(m);
        }
        if self.nodes[id].b.mass_overridden {
            let cg = self.get_component_cg(id);
            let m = self.get_mass(id);
            return cg.set_weight(m);
        }
        self.get_component_cg(id)
    }

    pub fn get_override_cg(&mut self, id: Id) -> Coord {
        if !self.nodes[id].b.cg_overridden {
            let x = self.get_component_cg(id).x;
            self.nodes[id].b.override_cgx = x;
        }
        let cg = self.get_component_cg(id);
        cg.set_x(self.nodes[id].b.override_cgx)
    }

    pub fn get_override_mass(&mut self, id: Id) -> f64 {
        if !self.nodes[id].b.mass_overridden {
            let m = self.get_component_mass(id);
            self.nodes[id].b.override_mass = m;
        }
        self.nodes[id].b.override_mass
    }

    pub fn set_override_mass(&mut self, id: Id, m: f64) {
        if equals(m, self.nodes[id].b.override_mass) {
            return;
        }
        self.nodes[id].b.override_mass = jmax(m, 0.0);
        if self.nodes[id].b.mass_overridden {
            self.fire(id, MASS_CHANGE);
        }
    }

    pub fn set_mass_overridden(&mut self, id: Id, o: bool) {
        if self.nodes[id].b.mass_overridden == o {
            return;
        }
        self.nodes[id].b.mass_overridden = o;
        if !o {
            let m = self.get_component_mass(id);
            self.nodes[id].b.override_mass = m;
        }
        self.fire(id, MASS_CHANGE);
    }

    pub fn set_override_cgx(&mut self, id: Id, x: f64) {
        if equals(self.nodes[id].b.override_cgx, x) {
            return;
        }
        self.nodes[id].b.override_cgx = x;
        let t = if self.nodes[id].b.cg_overridden {
            MASS_CHANGE
        } else {
            NONFUNCTIONAL_CHANGE
        };
        self.fire(id, t);
    }

    pub fn set_cg_overridden(&mut self, id: Id, o: bool) {
        if self.nodes[id].b.cg_overridden == o {
            return;
        }
        self.nodes[id].b.cg_overridden = o;
        if !o {
            let x = self.get_component_cg(id).x;
            self.nodes[id].b.override_cgx = x;
        }
        self.fire(id, MASS_CHANGE);
    }

    /// setOverrideCD: a value within tolerance of the current one is ignored.
    pub fn set_override_cd(&mut self, id: Id, x: f64) {
        if equals(self.nodes[id].b.override_cd, x) {
            return;
        }
        self.nodes[id].b.override_cd = x;
    }

    pub fn set_subcomponents_overridden_mass(&mut self, id: Id, o: bool) {
        if self.nodes[id].b.override_subcomponents_mass == o {
            return;
        }
        self.nodes[id].b.override_subcomponents_mass = o;
        self.fire(id, MASS_CHANGE | TREE_CHANGE_CHILDREN);
    }

    pub fn set_subcomponents_overridden_cg(&mut self, id: Id, o: bool) {
        if self.nodes[id].b.override_subcomponents_cg == o {
            return;
        }
        self.nodes[id].b.override_subcomponents_cg = o;
        self.fire(id, MASS_CHANGE | TREE_CHANGE_CHILDREN);
    }

    /// isCDOverriddenByAncestor: an ancestor overrides its CD with its subcomponents'.
    pub fn is_cd_overridden_by_ancestor(&self, id: Id) -> bool {
        let mut p = self.parent(id);
        while let Some(a) = p {
            let b = &self.nodes[a].b;
            if b.cd_overridden && b.override_subcomponents_cd {
                return true;
            }
            p = self.parent(a);
        }
        false
    }

    // ---- tree ----

    pub fn get_root(&self, id: Id) -> Id {
        let mut cur = id;
        while let Some(p) = self.nodes[cur].parent {
            cur = p;
        }
        cur
    }

    /// getStage: the nearest AxialStage, this part included.
    pub fn get_stage(&self, id: Id) -> Id {
        let mut cur = Some(id);
        while let Some(c) = cur {
            if self.is_stage(c) {
                return c;
            }
            cur = self.nodes[c].parent;
        }
        panic!("getStage() called on hierarchy without an AxialStage.");
    }

    pub fn stage_number(&self, id: Id) -> i32 {
        match &self.nodes[id].k {
            Kind::Rocket => -1,
            Kind::Stage(s) | Kind::Parallel(s, _) => s.stage_number,
            _ => self.stage_number(self.get_stage(id)),
        }
    }

    pub fn stage_data(&self, id: Id) -> &StageData {
        match &self.nodes[id].k {
            Kind::Stage(s) | Kind::Parallel(s, _) => s,
            _ => panic!("not a stage"),
        }
    }

    pub fn stage_data_mut(&mut self, id: Id) -> &mut StageData {
        match &mut self.nodes[id].k {
            Kind::Stage(s) | Kind::Parallel(s, _) => s,
            _ => panic!("not a stage"),
        }
    }

    /// RocketComponent.addChild(component): appends, refusing what isCompatible refuses; BodyTube's hook after.
    /// RocketComponent.setName: a blank name falls back to the class's.
    pub fn set_name(&mut self, id: Id, name: &str) {
        if self.nodes[id].b.name == name {
            return;
        }
        let blank = name
            .chars()
            .all(|ch| matches!(ch, ' ' | '\t' | '\n' | '\u{b}' | '\u{c}' | '\r'));
        self.nodes[id].b.name = if blank {
            self.component_name(id)
        } else {
            name.to_string()
        };
        self.fire(id, NONFUNCTIONAL_CHANGE);
    }

    /// RocketComponent.addChild: refuses a part its parent cannot hold, with OpenRocket's message.
    pub fn add_child(&mut self, id: Id, component: Id) -> Result<(), String> {
        assert!(
            self.nodes[component].parent.is_none(),
            "component is already in a tree"
        );
        if !self.is_compatible(id, component) {
            return Err(format!(
                "Component: {} not currently compatible with component: {}",
                self.component_name(component),
                self.component_name(id)
            ));
        }
        self.nodes[id].children.push(component);
        self.nodes[component].parent = Some(id);
        let root = self.get_root(id);
        if self.is_rocket(root) {
            self.stages = None;
            if self.is_stage(component) {
                self.update_stage_numbers();
            }
        }
        if self.is_body_tube(id) && self.is_tube_fins(component) {
            // A tube fin set with no wall of its own takes the tube's.
            self.tube_fins_attached(component, id);
        }
        Ok(())
    }

    /// iterator(returnSelf): depth first, pre-order.
    pub fn iterate(&self, id: Id, return_self: bool) -> Vec<Id> {
        let mut out = Vec::new();
        if return_self {
            out.push(id);
        }
        self.iterate_into(id, &mut out);
        out
    }

    fn iterate_into(&self, id: Id, out: &mut Vec<Id>) {
        for &c in &self.nodes[id].children {
            out.push(c);
            self.iterate_into(c, out);
        }
    }

    // ---- events ----

    pub fn fire(&mut self, id: Id, kind: u32) {
        if self.nodes[id].parent.is_none() || self.nodes[id].b.bypass {
            return;
        }
        let root = self.get_root(id);
        if self.is_rocket(root) {
            self.rocket_fire(kind);
        }
    }

    /// Rocket.fireComponentChangeEvent: every component, in tree order, sees the change.
    pub fn rocket_fire(&mut self, kind: u32) {
        if !self.events_enabled {
            return;
        }
        // A change gives the rocket a new modification id, which voids the configuration's cached bounds.
        self.configs[SELECTED].bounds = None;
        for c in self.iterate(self.rocket, true) {
            self.component_changed(c, kind);
        }
    }

    /// enableEvents(): turns events on and runs one aerodynamic and mass change through the tree.
    pub fn enable_events(&mut self) {
        if self.events_enabled {
            return;
        }
        self.events_enabled = true;
        self.rocket_fire(BOTH_CHANGE);
        let r = self.rocket;
        self.update(r);
    }

    /// Run on every component, in tree order, for each change event the rocket relays.
    pub fn component_changed(&mut self, id: Id, kind: u32) {
        match self.nodes[id].k {
            Kind::Fins(_) => {
                if kind & (AERODYNAMIC_CHANGE | MASS_CHANGE) != 0 {
                    self.fin_clear_caches(id);
                }
                self.base_component_changed(id);
            }
            Kind::Transition(..) | Kind::BodyTube(..) => {
                self.base_component_changed(id);
                if kind & (AERODYNAMIC_CHANGE | MASS_CHANGE) != 0 {
                    self.sym_clear_caches(id);
                }
                if let Kind::Transition(_, t) = &mut self.nodes[id].k {
                    t.clip_length = -1.0;
                }
            }
            Kind::Lug(_) => {
                self.base_component_changed(id);
                self.lug_standoff(id);
                self.nodes[id].b.cached_location_x = None;
            }
            Kind::Button(_) => {
                self.base_component_changed(id);
                self.button_standoff(id);
                self.nodes[id].b.cached_location_x = None;
            }
            _ => self.base_component_changed(id),
        }
    }

    fn base_component_changed(&mut self, id: Id) {
        self.nodes[id].b.cached_location_x = None;
        self.update(id);
    }

    // ---- positioning ----

    /// getAxialOffset(AxialMethod): side-effect free (but for the reads it makes).
    pub fn get_axial_offset_as(&mut self, id: Id, method: AxialMethod) -> f64 {
        if self.is_pod(id) {
            // PodSet.getAxialOffset(method): never AFTER, and snapped to zero under MathUtil.EPSILON.
            if self.is_after(id) {
                panic!(
                    "found a pod positioned via: AFTER, but is not on the centerline?!: {}",
                    self.nodes[id].b.name
                );
            }
            let mut value = self.base_axial_offset_as(id, method);
            if super::math::EPSILON > value.abs() {
                value = 0.0;
            }
            return value;
        }
        self.base_axial_offset_as(id, method)
    }

    fn base_axial_offset_as(&mut self, id: Id, method: AxialMethod) -> f64 {
        let mut parent_length = 0.0;
        if let Some(p) = self.parent(id)
            && !self.is_rocket(p)
        {
            parent_length = self.get_length(p);
        }
        if method == AxialMethod::Absolute {
            return self.get_location_x(id);
        }
        let position = self.nodes[id].b.position_x;
        let length = self.get_length(id);
        as_offset(method, position, length, parent_length)
    }

    /// setAxialMethod, with each class's follow-up event.
    pub fn set_axial_method(&mut self, id: Id, method: AxialMethod) {
        match self.nodes[id].k {
            Kind::Pod(_) | Kind::Parallel(..) => {
                // ComponentAssembly.setAxialMethod: a pod cannot follow its sibling, so AFTER becomes TOP.
                if self.parent(id).is_none() {
                    panic!(" a Stage requires a parent before any positioning! ");
                }
                let m = if method == AxialMethod::After {
                    AxialMethod::Top
                } else {
                    method
                };
                self.base_set_axial_method(id, m);
                self.fire(id, NONFUNCTIONAL_CHANGE);
                self.fire(id, NONFUNCTIONAL_CHANGE);
            }
            Kind::Ring(_) | Kind::Mass(_) | Kind::Button(_) | Kind::TubeFins(_) => {
                self.base_set_axial_method(id, method);
                self.fire(id, NONFUNCTIONAL_CHANGE);
            }
            _ => self.base_set_axial_method(id, method),
        }
    }

    fn base_set_axial_method(&mut self, id: Id, method: AxialMethod) {
        if method == self.nodes[id].b.axial_method {
            return;
        }
        self.nodes[id].b.axial_method = method;
        let offset = self.get_axial_offset_as(id, method);
        self.nodes[id].b.axial_offset = offset;
    }

    pub fn set_axial_offset(&mut self, id: Id, offset: f64) {
        if self.is_assembly(id) {
            // ComponentAssembly.setAxialOffset: the length is refreshed before the offset becomes a position.
            self.update_bounds(id);
        }
        let method = self.nodes[id].b.axial_method;
        self.set_axial_offset_with(id, method, offset);
        self.fire(id, BOTH_CHANGE);
    }

    pub fn set_axial_offset_with(&mut self, id: Id, method: AxialMethod, offset: f64) {
        let mut new_x;
        match self.parent(id) {
            None => new_x = offset,
            Some(p) if method == AxialMethod::Absolute => new_x = offset - self.get_location_x(p),
            Some(_) if self.is_after(id) => {
                self.set_after(id);
                return;
            }
            Some(p) => {
                let length = self.get_length(id);
                let parent_length = self.get_length(p);
                new_x = as_position(method, offset, length, parent_length);
            }
        }
        // Snapped to zero under 1 micron, as RocketComponent.setAxialOffset does.
        const SNAP: f64 = 0.000001;
        if SNAP > new_x.abs() {
            new_x = 0.0;
        } else if new_x.is_nan() {
            panic!(
                "setAxialOffset is broken -- attempted to update as NaN: {}",
                self.nodes[id].b.name
            );
        }
        let b = &mut self.nodes[id].b;
        b.axial_method = method;
        b.axial_offset = offset;
        b.position_x = new_x;
    }

    /// Package-private in OpenRocket: ComponentAssembly.updateChildSequence calls it on its children.
    pub fn set_after(&mut self, id: Id) {
        let Some(parent) = self.parent(id) else {
            return;
        };
        self.nodes[id].b.axial_method = AxialMethod::After;
        self.nodes[id].b.axial_offset = 0.0;
        let this_index = self.index_in_parent(id).expect("child of its parent");
        if this_index == 0 {
            self.nodes[id].b.position_x = 0.0;
        } else {
            let root = self.get_root(id);
            assert!(
                self.is_rocket(root),
                "getRocket() called with root component {}",
                self.component_name(root)
            );
            let mut idx = this_index - 1;
            let mut reference = self.nodes[parent].children[idx];
            while !self.is_component_active(SELECTED, reference) && idx > 0 {
                idx -= 1;
                reference = self.nodes[parent].children[idx];
            }
            if !self.is_component_active(SELECTED, reference) {
                self.nodes[id].b.position_x = 0.0;
                return;
            }
            let ref_length = self.get_length(reference);
            let ref_rel_x = self.nodes[reference].b.position_x;
            self.nodes[id].b.position_x = ref_rel_x + ref_length;
        }
    }

    pub fn update(&mut self, id: Id) {
        match self.nodes[id].k {
            // Rocket.update(): stage numbers, never a position.
            Kind::Rocket => self.update_stage_numbers(),
            Kind::Stage(_) | Kind::Parallel(..) | Kind::Pod(_) => {
                self.update_bounds(id);
                if self.is_after(id) {
                    self.set_after(id);
                } else {
                    let (m, o) = (self.nodes[id].b.axial_method, self.nodes[id].b.axial_offset);
                    self.set_axial_offset_with(id, m, o);
                }
                // updateChildSequence.
                for c in self.children(id) {
                    if self.nodes[c].b.axial_method == AxialMethod::After {
                        self.set_after(c);
                    }
                }
            }
            Kind::Fins(ref f) if f.is_freeform() => self.update_freeform(id, true),
            _ => {
                let (m, o) = (self.nodes[id].b.axial_method, self.nodes[id].b.axial_offset);
                self.set_axial_offset_with(id, m, o);
            }
        }
    }

    /// ComponentAssembly.updateBounds: the length is the sum of the AFTER-placed children.
    pub fn update_bounds(&mut self, id: Id) {
        let mut length = 0.0;
        for c in self.children(id) {
            if self.is_after(c) {
                length += self.get_length(c);
            }
        }
        self.nodes[id].b.length = length;
    }

    /// getComponentLocations()[0].getX(): the first copy's front, from the nose tip.
    pub fn get_location_x(&mut self, id: Id) -> f64 {
        if let Some(x) = self.nodes[id].b.cached_location_x {
            return x;
        }
        let x = match self.parent(id) {
            None => self.instance_offsets(id)[0].x,
            Some(p) => {
                // parentPositions[0].add(rotation.transform(instanceLocations[0])): the rotation leaves x untouched.
                let px = self.get_location_x(p);
                px + self.instance_locations(id)[0].x
            }
        };
        self.nodes[id].b.cached_location_x = Some(x);
        x
    }

    /// toRelative(c, dest)[0].getX() for a point at x along this component.
    pub fn to_relative_x(&mut self, id: Id, x: f64, dest: Id) -> f64 {
        let dest_x = self.get_location_x(dest);
        let source_x = self.get_location_x(id);
        source_x + x - dest_x
    }

    // ---- stages ----

    /// Stages are numbered in tree order (updateStageNumbers).
    fn update_stage_numbers(&mut self) {
        let mut n = 0;
        for c in self.iterate(self.rocket, false) {
            if let Kind::Stage(s) | Kind::Parallel(s, _) = &mut self.nodes[c].k {
                s.stage_number = n;
                n += 1;
            }
        }
    }

    pub fn get_stages(&mut self) -> Vec<Id> {
        if self.stages.is_none() {
            let out: Vec<Id> = self
                .iterate(self.rocket, false)
                .into_iter()
                .filter(|&c| self.is_stage(c))
                .collect();
            self.stages = Some(out);
        }
        self.stages.clone().unwrap_or_default()
    }

    pub fn get_stage_by_number(&mut self, n: i32) -> Option<Id> {
        self.get_stages()
            .into_iter()
            .find(|&s| self.stage_number(s) == n)
    }

    // ---- FlightConfiguration ----

    /// A new configuration with every stage active.
    pub fn new_config(&mut self) -> Cfg {
        self.configs.push(Config::default());
        self.configs.len() - 1
    }

    /// Drops the temporary configurations from `keep` on.
    pub fn drop_configs(&mut self, keep: Cfg) {
        self.configs.truncate(keep);
    }

    pub fn invalidate_bounds(&mut self, cfg: Cfg) {
        self.configs[cfg].bounds = None;
    }

    /// isStageActive: stage -1 is the rocket itself; a stage with no children is never active.
    pub fn is_stage_active(&mut self, cfg: Cfg, stage_number: i32) -> bool {
        if stage_number == -1 {
            return true;
        }
        match self.get_stage_by_number(stage_number) {
            None => false,
            Some(s) => {
                !self.nodes[s].children.is_empty() && !self.configs[cfg].is_inactive(stage_number)
            }
        }
    }

    pub fn is_component_active(&mut self, cfg: Cfg, c: Id) -> bool {
        let n = self.stage_number(c);
        self.is_stage_active(cfg, n)
    }

    /// clearAllStages: every stage inactive.
    pub fn clear_all_stages(&mut self, cfg: Cfg) {
        for s in self.get_stages() {
            let n = self.stage_number(s);
            self.configs[cfg].set_inactive(n, true);
        }
        self.invalidate_bounds(cfg);
    }

    /// _setStageActive(n, active, false): the stage alone.
    pub fn set_stage_flag(&mut self, cfg: Cfg, stage_number: i32, active: bool) {
        self.configs[cfg].set_inactive(stage_number, !active);
        self.invalidate_bounds(cfg);
    }

    /// _setStageActive(n, active, true): sub-stages follow.
    pub fn set_stage_active(&mut self, cfg: Cfg, stage_number: i32, active: bool) {
        let Some(stage) = self.get_stage_by_number(stage_number) else {
            return;
        };
        self.configs[cfg].set_inactive(stage_number, !active);
        for sub in self.iterate(stage, false) {
            if self.is_stage(sub) {
                let n = self.stage_number(sub);
                self.configs[cfg].set_inactive(n, !active);
            }
        }
        self.invalidate_bounds(cfg);
    }

    /// getActiveStages, in stage-number order.
    pub fn get_active_stages(&mut self, cfg: Cfg) -> Vec<Id> {
        let mut out = Vec::new();
        for s in self.get_stages() {
            let n = self.stage_number(s);
            if self.is_stage_active(cfg, n) {
                out.push(s);
            }
        }
        out
    }

    /// getActiveComponents: breadth first from each active stage, never crossing into another stage.
    pub fn get_active_components(&mut self, cfg: Cfg) -> Vec<Id> {
        let mut queue: std::collections::VecDeque<Id> = self.get_active_stages(cfg).into();
        let mut out = Vec::new();
        while let Some(c) = queue.pop_front() {
            out.push(c);
            for &child in &self.nodes[c].children {
                if !self.is_stage(child) {
                    queue.push_back(child);
                }
            }
        }
        out
    }

    /// getActiveInstances: every copy of every active part, in tree order, keyed by part in order of first appearance.
    /// Each step composes parent, then position, then offset, then roll.
    pub fn get_active_instances(&mut self, cfg: Cfg) -> Instances {
        let mut map: Instances = Vec::new();
        let r = self.rocket;
        self.visit_instances(cfg, r, Transformation::IDENTITY, &mut map);
        map
    }

    fn visit_instances(
        &mut self,
        cfg: Cfg,
        component: Id,
        parent_transform: Transformation,
        map: &mut Instances,
    ) {
        let count = self.instance_count(component);
        let offsets = self.instance_offsets(component);
        let angles = self.instance_angles(component);
        let position = self.get_position(component);
        let component_transform =
            parent_transform.apply_transformation(&Transformation::translation(position));
        for i in 0..count {
            let current = component_transform
                .apply_transformation(&Transformation::translation(offsets[i]))
                .apply_transformation(&Transformation::rotate_x(angles[i]));
            if self.is_component_active(cfg, component) {
                let ctx = InstanceContext {
                    component,
                    instance_number: i,
                    transform: current,
                    parent_transform,
                };
                match map.iter_mut().find(|(c, _)| *c == component) {
                    Some((_, list)) => list.push(ctx),
                    None => map.push((component, vec![ctx])),
                }
            }
            for child in self.children(component) {
                self.visit_instances(cfg, child, current, map);
            }
        }
    }

    /// getLength: the x span of every active part's bounds.
    pub fn config_length(&mut self, cfg: Cfg) -> f64 {
        self.calculate_bounds(cfg).length
    }

    pub fn config_length_aerodynamic(&mut self, cfg: Cfg) -> f64 {
        self.calculate_bounds(cfg).length_aerodynamic
    }

    pub fn config_max_x_aerodynamic(&mut self, cfg: Cfg) -> f64 {
        self.calculate_bounds(cfg).max_x_aerodynamic
    }

    /// FlightConfiguration.calculateBounds. A BoxBounded part's box is moved by each copy's transformation. The mass
    /// objects take the legacy path, whose transformed copy is discarded: their own-frame bounds count, once.
    fn calculate_bounds(&mut self, cfg: Cfg) -> Bounds {
        if let Some(b) = self.configs[cfg].bounds {
            return b;
        }
        let mut rocket_aero = ExtentX::empty();
        let mut rocket_all = ExtentX::empty();
        for (component, contexts) in self.get_active_instances(cfg) {
            let mut comp_aero = ExtentX::empty();
            let mut comp_all = ExtentX::empty();
            let aero = self.is_aerodynamic(component);
            match self.legacy_bounds_x(component) {
                None => {
                    let Some(bx) = self.instance_box_x(component) else {
                        continue;
                    };
                    for context in &contexts {
                        let min = context.transform.transform(&Coord::x(bx.0)).x;
                        let max = context.transform.transform(&Coord::x(bx.1)).x;
                        if aero {
                            comp_aero.update(min);
                            comp_aero.update(max);
                        }
                        comp_all.update(min);
                        comp_all.update(max);
                    }
                }
                Some((lo, hi)) => {
                    for x in [lo, hi] {
                        if aero {
                            comp_aero.update(x);
                        }
                        comp_all.update(x);
                    }
                }
            }
            rocket_aero.merge(&comp_aero);
            rocket_all.merge(&comp_all);
        }
        let b = Bounds {
            length: rocket_all.span(),
            length_aerodynamic: rocket_aero.span(),
            // getBoundingBoxAerodynamic: an empty box reads as one from the origin to x = 1.
            max_x_aerodynamic: if rocket_aero.min > rocket_aero.max {
                1.0
            } else {
                rocket_aero.max
            },
        };
        self.configs[cfg].bounds = Some(b);
        b
    }

    // ---- materials ----

    /// setMaterial on an external, structural or recovery part, or a shock cord: the type each class requires.
    pub fn set_material(&mut self, id: Id, mat: Material) {
        let want = match &self.nodes[id].k {
            Kind::Mass(m) => m.material_type(),
            _ => MaterialType::Bulk,
        };
        if mat.kind != want {
            panic!("material {} is not of the {} type", mat.name, want.key());
        }
        if self.nodes[id].b.material.equals(&mat) {
            return;
        }
        self.nodes[id].b.material = mat;
        self.fire(id, MASS_CHANGE);
    }
}
