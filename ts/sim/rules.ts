// astra's own flight rules written for the kernel (kernel/src/sim/flight/rules.rs): desktop's AirStart and
// StopSimulation extensions as FlightOptions fields, and the event rules as FlightRule rows. The OpenRocket backends
// never fly any of them (web/src/engine/astraOnly.ts).
import type { AirStart, FlightRule, FlightRuleEvent, RollControl, StopSimulation } from '../../../web/src/engine/types';
import {
  EVENT_APOGEE,
  EVENT_BURNOUT,
  EVENT_LAUNCHROD,
  EVENT_RECOVERY_DEVICE_DEPLOYMENT,
  EVENT_STAGE_SEPARATION,
  FlightRule as FlightRuleLayout,
  RULE_ABOVE,
  RULE_ALTITUDE,
  RULE_BELOW,
  RULE_DEPLOY,
  RULE_IGNITE,
  RULE_SPEED,
  RULE_STOP,
} from '../layout.generated';

/** The kernel's numbers for what a rule names: a stage's by its app id, a recovery device's by its app id. */
export interface RuleTargets {
  stage(id: string): number | undefined;
  device(id: string): number | undefined;
  /** Whether the stage is the one the rocket lifts off on. */
  isLaunchStage(id: string): boolean;
}

export type FlightRuleValues = Record<keyof typeof FlightRuleLayout.fields, number>;

const RULE_EVENTS: Record<FlightRuleEvent, number> = {
  LAUNCHROD: EVENT_LAUNCHROD,
  BURNOUT: EVENT_BURNOUT,
  STAGE_SEPARATION: EVENT_STAGE_SEPARATION,
  APOGEE: EVENT_APOGEE,
  RECOVERY_DEVICE_DEPLOYMENT: EVENT_RECOVERY_DEVICE_DEPLOYMENT,
};

const finite = (v: unknown): v is number => typeof v === 'number' && Number.isFinite(v);

/** AirStart's fields, checked: a finite altitude and speed. */
export function airStartFields(a: AirStart | undefined): { airStart: number; altitude: number; velocity: number } {
  if (a === undefined) return { airStart: 0, altitude: 0, velocity: 0 };
  if (!finite(a.altitude) || !finite(a.velocity)) throw new Error('An air start needs a finite altitude and speed');
  return { airStart: 1, altitude: a.altitude, velocity: a.velocity };
}

/** StopSimulation's fields, checked; its time a whole number of seconds, as desktop's config.getInt reads it. */
export function stopFields(s: StopSimulation | undefined): { stop: number; time: number; step: number } {
  if (s === undefined) return { stop: 0, time: 0, step: 0 };
  if (!finite(s.time) || !finite(s.step) || s.step < 0 || s.step > 0xffffffff)
    throw new Error('A stop simulation needs a finite time and a step count of 0 or more');
  return { stop: 1, time: Math.trunc(s.time), step: Math.trunc(s.step) };
}

/** The rules as FlightRule rows, each target resolved; a rule naming a part the flight does not have is refused. */
export function ruleRows(
  rules: readonly FlightRule[] | undefined,
  targets: RuleTargets | undefined,
): FlightRuleValues[] {
  return (rules ?? []).map((r, i) => {
    const which = `flight rule ${i + 1}`;
    if (r.action === 'stop') {
      const event = RULE_EVENTS[r.event];
      if (event === undefined) throw new Error(`${which} stops at an unknown event: ${String(r.event)}`);
      return { action: RULE_STOP, event, target: 0, quantity: 0, comparison: 0, reserved: 0, value: 0, delay: 0 };
    }
    const when = r.when;
    const quantity = when?.quantity === 'altitude' ? RULE_ALTITUDE : when?.quantity === 'speed' ? RULE_SPEED : null;
    const comparison = when?.comparison === 'above' ? RULE_ABOVE : when?.comparison === 'below' ? RULE_BELOW : null;
    if (quantity === null || comparison === null || !finite(when.value))
      throw new Error(`${which} needs an altitude or speed, above or below a finite value`);
    const delay = r.delay ?? 0;
    if (!finite(delay) || delay < 0) throw new Error(`${which} needs a delay of 0 s or more`);
    // A rule acts only once the rocket has left its launch guide, which takes a lit motor: the launch stage's own
    // ignition, which the rule would replace.
    if (r.action === 'ignite' && targets?.isLaunchStage(r.stageId))
      throw new Error(`${which} lights the stage the rocket lifts off on; a rule can light only a stage above it`);
    const target = r.action === 'ignite' ? targets?.stage(r.stageId) : targets?.device(r.deviceId);
    if (target === undefined)
      throw new Error(
        r.action === 'ignite'
          ? `${which} lights a stage this flight does not have`
          : `${which} deploys a recovery device this flight does not have`,
      );
    return {
      action: r.action === 'ignite' ? RULE_IGNITE : RULE_DEPLOY,
      event: 0,
      target,
      quantity,
      comparison,
      reserved: 0,
      value: when.value,
      delay,
    };
  });
}

/** RollControl's fields, checked: finite figures, as desktop's getDouble reads them. */
export function rollFields(r: RollControl | undefined): {
  roll: number;
  startTime: number;
  setPoint: number;
  finRate: number;
  maxFinAngle: number;
  kp: number;
  ki: number;
} {
  if (r === undefined) return { roll: 0, startTime: 0, setPoint: 0, finRate: 0, maxFinAngle: 0, kp: 0, ki: 0 };
  const figures = [r.startTime, r.setPoint, r.finRate, r.maxFinAngle, r.kp, r.ki];
  if (!figures.every(finite)) throw new Error('Roll control needs finite figures');
  return {
    roll: 1,
    startTime: r.startTime,
    setPoint: r.setPoint,
    finRate: r.finRate,
    maxFinAngle: r.maxFinAngle,
    kp: r.kp,
    ki: r.ki,
  };
}
