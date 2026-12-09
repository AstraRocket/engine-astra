//! BarrowmanStabilityCalculator.checkGeometry: the airframe continuity warnings. Diameters and stations are compared as
//! the text they print in the user's length unit, as desktop OpenRocket does, so the unit decides what counts as a step
//! or a gap.
use super::units::length_text;
use super::warnings::WarningSet;
use crate::front::math::{EPSILON, equals};
use crate::front::tree::{Cfg, Id, Tree};
use std::collections::VecDeque;

/// getTopLevelChildStages: the first stages found down each branch.
fn top_level_child_stages(t: &Tree, c: Id, out: &mut Vec<Id>) {
    for child in t.children(c) {
        if t.is_stage(child) {
            out.push(child);
        } else {
            top_level_child_stages(t, child, out);
        }
    }
}

fn add_direct_child_stages_to_queue(t: &mut Tree, cfg: Cfg, queue: &mut VecDeque<Id>, comp: Id) {
    for child in t.children(comp) {
        if t.is_stage(child) {
            let n = t.stage_number(child);
            if !t.is_stage_active(cfg, n) {
                let mut stages = Vec::new();
                top_level_child_stages(t, child, &mut stages);
                for stage in stages {
                    let n = t.stage_number(stage);
                    if t.is_stage_active(cfg, n) {
                        queue.push_back(stage);
                    }
                }
                continue;
            }
        }
        queue.push_back(child);
    }
}

/// AxialStage.hasRecoveryDevice: a recovery device of this stage's own, not of a stage inside it.
pub fn has_recovery_device(t: &Tree, stage: Id) -> bool {
    t.iterate(stage, true)
        .into_iter()
        .any(|c| t.get_stage(c) == stage && t.is_recovery_device(c))
}

/// FlightConfiguration.getBottomStage: the active stage with the highest number.
fn bottom_stage(t: &mut Tree, cfg: Cfg) -> Result<Id, String> {
    t.get_active_stages(cfg)
        .last()
        .copied()
        .ok_or_else(|| "No active stage".to_string())
}

fn fore_x(t: &mut Tree, c: Id) -> f64 {
    t.get_location_x(c)
}

fn aft_x(t: &mut Tree, c: Id) -> f64 {
    t.get_location_x(c) + t.get_length(c)
}

/// A body part's parent: a body part always has one.
fn parent_of(t: &Tree, c: Id) -> Result<Id, String> {
    t.parent(c).ok_or_else(|| "body part parent".to_string())
}

/// Two body parts that overlap other than end to end: a pod set wholly forward of the airframe before it, or into it.
fn pod_set_placement(
    t: &mut Tree,
    prev_comp: Id,
    sym: Id,
    warnings: &mut WarningSet,
) -> Result<(), String> {
    let mut first_comp = prev_comp;
    let mut scout = Some(prev_comp);
    while let Some(s) = scout {
        first_comp = s;
        scout = t.previous_symmetric(s);
    }
    let first_comp_fore_x = fore_x(t, first_comp);
    let mut last_comp = sym;
    let mut scout = Some(sym);
    while let Some(s) = scout {
        last_comp = s;
        scout = t.next_symmetric(s);
    }
    let last_comp_aft_x = aft_x(t, last_comp);
    let parent = parent_of(t, sym)?;
    if last_comp_aft_x <= first_comp_fore_x {
        warnings.add("PODSET_FORWARD", &[parent]);
    } else {
        warnings.add("PODSET_OVERLAP", &[parent]);
    }
    Ok(())
}

/// Two body parts end to end: a pod set's first part flush against the part its pod set follows overlaps it.
fn pod_set_flush(
    t: &mut Tree,
    prev_comp: Id,
    sym: Id,
    warnings: &mut WarningSet,
) -> Result<(), String> {
    let prev_comp_parent = parent_of(t, prev_comp)?;
    let comp_parent = parent_of(t, sym)?;
    let siblings = t.children(prev_comp_parent);
    let prev_comp_pos = siblings.iter().position(|&c| c == prev_comp);
    let next_comp = prev_comp_pos.and_then(|p| siblings.get(p + 1).copied());
    if t.is_ring_assembly(comp_parent) {
        let fore = fore_x(t, sym);
        let aft = aft_x(t, prev_comp);
        if equals(fore, aft) && t.parent(comp_parent) == next_comp {
            warnings.add("PODSET_OVERLAP", &[comp_parent]);
        }
    }
    Ok(())
}

/// In the selected configuration, or in another (a flight's stage set).
pub fn check_geometry(
    t: &mut Tree,
    component: Id,
    unit: &str,
    warnings: &mut WarningSet,
    cfg: Cfg,
) -> Result<(), String> {
    let mut queue = VecDeque::new();
    add_direct_child_stages_to_queue(t, cfg, &mut queue, component);

    let mut prev_comp: Option<Id> = None;
    if t.is_assembly(component)
        && !t.is_rocket(component)
        && let Some(&first_child) = t.nodes[component].children.first()
        && t.is_symmetric(first_child)
    {
        prev_comp = t.previous_symmetric(first_child);
    }

    while let Some(comp) = queue.pop_front() {
        if t.is_symmetric(comp) || (t.is_stage(comp) && !t.is_parallel(comp)) {
            add_direct_child_stages_to_queue(t, cfg, &mut queue, comp);
            if !t.is_symmetric(comp) {
                continue;
            }
            let sym = comp;
            match prev_comp {
                None => {
                    let open = t.get_fore_radius(sym) - t.sym_thickness(sym);
                    if open > EPSILON {
                        // Only the sustainer, or a stage with a recovery device, warns about an open front.
                        let sustainer = t.is_stage_active(cfg, 0);
                        let bottom = bottom_stage(t, cfg)?;
                        let recovery = has_recovery_device(t, bottom);
                        if sustainer || recovery {
                            warnings.add("OPEN_AIRFRAME_FORWARD", &[sym]);
                        }
                    }
                }
                Some(prev) => {
                    let a = length_text(unit, 2.0 * t.get_fore_radius(sym))?;
                    let b = length_text(unit, 2.0 * t.get_aft_radius(prev))?;
                    if a != b {
                        warnings.add("DISCONTINUITY", &[prev, sym]);
                    }
                    let zero_volume = t.get_length(sym) < EPSILON || {
                        t.get_aft_radius(sym) < EPSILON && t.get_fore_radius(sym) < EPSILON
                    };
                    if zero_volume {
                        warnings.add("ZERO_VOLUME_BODY", &[sym]);
                    }
                    let sym_fore_x = fore_x(t, sym);
                    let prev_fore_x = fore_x(t, prev);
                    let sym_aft_x = aft_x(t, sym);
                    let prev_aft_x = aft_x(t, prev);
                    if length_text(unit, sym_fore_x)? != length_text(unit, prev_aft_x)? {
                        if sym_fore_x > prev_aft_x {
                            warnings.add("AIRFRAME_GAP", &[prev, sym]);
                        } else if sym_fore_x >= prev_fore_x
                            && (sym_aft_x >= prev_aft_x || t.next_symmetric(sym).is_none())
                        {
                            warnings.add("AIRFRAME_OVERLAP", &[prev, sym]);
                        } else {
                            pod_set_placement(t, prev, sym, warnings)?;
                        }
                    } else {
                        pod_set_flush(t, prev, sym, warnings)?;
                    }
                }
            }
            prev_comp = Some(sym);
        } else if t.is_ring_assembly(comp) {
            check_geometry(t, comp, unit, warnings, cfg)?;
        }
    }
    Ok(())
}
