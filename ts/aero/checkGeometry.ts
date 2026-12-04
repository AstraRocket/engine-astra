// BarrowmanStabilityCalculator.checkGeometry: the airframe continuity warnings. Diameters and stations are compared as
// the text they print in the user's length unit, as desktop OpenRocket does, so the unit decides what counts as a step
// or a gap.
import { ParallelStage, PodSet } from '../mass/assemblies';
import { SymmetricComponent } from '../mass/body';
import {
  AxialStage,
  ComponentAssembly,
  Rocket,
  type FlightConfiguration,
  type RocketComponent,
} from '../mass/component';
import { EPSILON, equals, must } from '../mass/math';
import { RecoveryDevice } from '../mass/massObjects';
import { lengthText } from './units';
import type { WarningSet } from './warnings';

/** getTopLevelChildStages: the first stages found down each branch. */
function topLevelChildStages(c: RocketComponent): AxialStage[] {
  const out: AxialStage[] = [];
  const walk = (parent: RocketComponent) => {
    for (const child of parent.children) {
      if (child instanceof AxialStage) out.push(child);
      else walk(child);
    }
  };
  walk(c);
  return out;
}

function addDirectChildStagesToQueue(
  config: FlightConfiguration,
  queue: RocketComponent[],
  comp: RocketComponent,
): void {
  for (const child of comp.children) {
    if (child instanceof AxialStage && !config.isStageActive(child.getStageNumber())) {
      for (const stage of topLevelChildStages(child)) {
        if (config.isStageActive(stage.getStageNumber())) queue.push(stage);
      }
      continue;
    }
    queue.push(child);
  }
}

/** AxialStage.hasRecoveryDevice: a recovery device of this stage's own, not of a stage inside it. */
export function hasRecoveryDevice(stage: AxialStage): boolean {
  for (const c of stage.iterate(true)) {
    if (c.getStage() === stage && c instanceof RecoveryDevice) return true;
  }
  return false;
}

/** FlightConfiguration.getBottomStage: the active stage with the highest number. */
function bottomStage(config: FlightConfiguration): AxialStage {
  const active = config.getActiveStages();
  const last = active[active.length - 1];
  if (last === undefined) throw new Error('No active stage');
  return last;
}

const foreX = (c: SymmetricComponent): number => c.getLocationX();
const aftX = (c: SymmetricComponent): number => c.getLocationX() + c.getLength();

/** A body part's parent: a body part always has one. */
const parentOf = (c: SymmetricComponent): RocketComponent => must(c.parent, 'body part parent');

/** Two body parts that overlap other than end to end: a pod set wholly forward of the airframe before it, or into it. */
function podSetPlacement(prevComp: SymmetricComponent, sym: SymmetricComponent, warnings: WarningSet): void {
  let firstComp: SymmetricComponent = prevComp;
  let scout: SymmetricComponent | null = prevComp;
  while (scout !== null) {
    firstComp = scout;
    scout = scout.getPreviousSymmetricComponent();
  }
  const firstCompForeX = foreX(firstComp);
  let lastComp: SymmetricComponent = sym;
  scout = sym;
  while (scout !== null) {
    lastComp = scout;
    scout = scout.getNextSymmetricComponent();
  }
  const lastCompAftX = aftX(lastComp);
  if (lastCompAftX <= firstCompForeX) warnings.add('PODSET_FORWARD', parentOf(sym));
  else warnings.add('PODSET_OVERLAP', parentOf(sym));
}

/** Two body parts end to end: a pod set's first part flush against the part its pod set follows overlaps it. */
function podSetFlush(prevComp: SymmetricComponent, sym: SymmetricComponent, warnings: WarningSet): void {
  const prevCompParent = parentOf(prevComp);
  const compParent = parentOf(sym);
  const prevCompPos = prevCompParent.children.indexOf(prevComp);
  const nextComp = prevCompPos + 1 >= prevCompParent.children.length ? null : prevCompParent.children[prevCompPos + 1]!;
  if (
    (compParent instanceof PodSet || compParent instanceof ParallelStage) &&
    equals(foreX(sym), aftX(prevComp)) &&
    compParent.parent === nextComp
  ) {
    warnings.add('PODSET_OVERLAP', compParent);
  }
}

/** In the selected configuration, or in another (a flight's stage set). */
export function checkGeometry(
  rocket: Rocket,
  component: RocketComponent,
  unit: string,
  warnings: WarningSet,
  config: FlightConfiguration = rocket.config,
): void {
  const text = (v: number) => lengthText(unit, v);
  const queue: RocketComponent[] = [];
  addDirectChildStagesToQueue(config, queue, component);

  let prevComp: SymmetricComponent | null = null;
  const firstChild = component.children[0];
  if (
    component instanceof ComponentAssembly &&
    !(component instanceof Rocket) &&
    firstChild instanceof SymmetricComponent
  ) {
    prevComp = firstChild.getPreviousSymmetricComponent();
  }

  while (queue.length > 0) {
    const comp = must(queue.shift(), 'queued part');
    if (comp instanceof SymmetricComponent || (comp instanceof AxialStage && !(comp instanceof ParallelStage))) {
      addDirectChildStagesToQueue(config, queue, comp);
      if (!(comp instanceof SymmetricComponent)) continue;
      const sym = comp;
      if (prevComp === null) {
        if (sym.getForeRadius() - sym.getThickness() > EPSILON) {
          // Only the sustainer, or a stage with a recovery device, warns about an open front.
          const sustainer = config.isStageActive(0);
          const recovery = hasRecoveryDevice(bottomStage(config));
          if (sustainer || recovery) warnings.add('OPEN_AIRFRAME_FORWARD', sym);
        }
      } else {
        if (text(2.0 * sym.getForeRadius()) !== text(2.0 * prevComp.getAftRadius())) {
          warnings.add('DISCONTINUITY', prevComp, sym);
        }
        if (sym.getLength() < EPSILON || (sym.getAftRadius() < EPSILON && sym.getForeRadius() < EPSILON)) {
          warnings.add('ZERO_VOLUME_BODY', sym);
        }
        const symForeX = foreX(sym);
        const prevForeX = foreX(prevComp);
        const symAftX = aftX(sym);
        const prevAftX = aftX(prevComp);
        if (text(symForeX) !== text(prevAftX)) {
          if (symForeX > prevAftX) {
            warnings.add('AIRFRAME_GAP', prevComp, sym);
          } else if (symForeX >= prevForeX && (symAftX >= prevAftX || sym.getNextSymmetricComponent() === null)) {
            warnings.add('AIRFRAME_OVERLAP', prevComp, sym);
          } else {
            podSetPlacement(prevComp, sym, warnings);
          }
        } else {
          podSetFlush(prevComp, sym, warnings);
        }
      }
      prevComp = sym;
    } else if (comp instanceof PodSet || comp instanceof ParallelStage) {
      checkGeometry(rocket, comp, unit, warnings, config);
    }
  }
}
