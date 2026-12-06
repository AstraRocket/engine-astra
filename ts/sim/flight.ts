// The front end of a flight. SimulationOptions are read as OpenRocketEngine.buildConditions reads the JSON the app's
// OpenRocket backend sends it (the same defaults, checks and messages, the lookup tables parsed as lookupOf parses
// them) and written into the kernel's FlightOptions buffer, with a second buffer for the rail exit probe's flight
// (railLengthNeeded's conditions) when one is asked for; the kernel's answer (kernel/src/sim/flight/) is shaped
// into the app's FlightResult as OpenRocketEngine.flightDataToJson and the backend's sanitizeSeries shape
// OpenRocket's: the first branch's summary, events and series, every branch when there are more than one, and the
// flight's warnings with their texts. A flight the kernel stops fails with the message OpenRocket's exception gives.
// Custom expressions are compiled into the options (expressions/expressions.ts) and calculated by the kernel during
// the flight; their values come back beside each branch's points and become its `$` series.
import type {
  EngineWarning,
  FlightEvent,
  FlightEventType,
  FlightResult,
  FlightSeries,
  SimulationOptions,
} from '../../../web/src/engine/types';
import { degreeText, velocityText } from '../aero/units';
import { compileExpressions } from '../expressions/expressions';
import { lookupTable, type LookupTable } from './lookup';
import { airStartFields, rollFields, ruleRows, stopFields, type RuleTargets } from './rules';
import { javaDouble } from '../javaText';
import type { MassBodyValues } from './motors';
import {
  writeStruct,
  type FlightBranchOutput,
  type FlightEventRowValues,
  type FlightOutput,
  type FlightRowValues,
  type FlightWarningRowValues,
} from '../kernel';
import {
  ABORT_ACTIVE_LENGTH_ZERO,
  ABORT_ACTIVE_MASS_ZERO,
  ABORT_DEPLOY_UNDER_THRUST,
  ABORT_NO_ACTIVE_STAGES,
  ABORT_NO_CP,
  ABORT_NO_LIFTOFF,
  ABORT_NO_MOTORS_DEFINED,
  ABORT_NO_MOTORS_FIRED,
  ABORT_TUMBLE_UNDER_THRUST,
  ATMOSPHERE_PROFILE,
  ATMOSPHERE_SITE,
  ATMOSPHERE_STANDARD,
  END_ABORT,
  END_GROUND,
  END_MAX_TIME,
  FAIL_BACKWARDS,
  FAIL_NAN_ACCELERATION,
  FAIL_NAN_ANGULAR_ACCELERATION,
  FAIL_NAN_MOTOR_CG,
  FAIL_NAN_MOTOR_LONGITUDINAL_INERTIA,
  FAIL_NAN_MOTOR_ROTATIONAL_INERTIA,
  FAIL_NAN_PRESSURE,
  FAIL_NAN_RESULT,
  FAIL_NAN_ROTATION,
  FAIL_NAN_STRUCTURE_CG,
  FAIL_NAN_STRUCTURE_LONGITUDINAL_INERTIA,
  FAIL_NAN_STRUCTURE_ROTATIONAL_INERTIA,
  FAIL_NAN_TEMPERATURE,
  FAIL_NAN_THRUST,
  FAIL_NAN_TIME_STEP,
  FAIL_NAN_VELOCITY,
  FAIL_NAN_WIND,
  FAIL_VALUES_TOO_LARGE,
  FlightLevel,
  FlightOptions,
  FlightRule,
  FlightTableRow,
  GEODETIC_FLAT,
  GEODETIC_SPHERICAL,
  GEODETIC_WGS84,
  GRAVITY_CONSTANT,
  GRAVITY_WGS,
  SOURCE_DEVICE,
  SOURCE_MOUNT,
  SOURCE_ROCKET,
  SOURCE_STAGE,
  STEPPER_RK4,
  STEPPER_RK6,
  WARN_DROGUE_WITHOUT_MAIN,
  WARN_EARLY_SEPARATION,
  WARN_EMPTY_BRANCH,
  WARN_EVENT_AFTER_LANDING,
  WARN_LARGE_AOA,
  WARN_LISTED,
  WARN_MAIN_HIGH_SPEED,
  WARN_MAIN_LOW_SPEED,
  WARN_NO_RECOVERY_DEVICE,
  WARN_RECOVERY_HIGH_SPEED,
  WARN_RECOVERY_LAUNCH_ROD,
  WARN_SEPARATION_ORDER,
  WARN_SEPARATION_UNDER_THRUST,
} from '../layout.generated';

/** ExtendedISAModel's standard day. */
const STANDARD_TEMPERATURE = 288.15;
const STANDARD_PRESSURE = 101325;
const STANDARD_RELATIVE_HUMIDITY = 0;
/** ExtendedISAModel's first layer above the site: the site must sit below it (geopotential m). */
const FIRST_LAYER = 11000;
const ISA_EARTH_RADIUS = 6356766;
/** RK4SimulationStepper.RECOMMENDED_ANGLE_STEP. */
const RECOMMENDED_ANGLE_STEP = (3 * Math.PI) / 180;
/** OpenRocketEngine.PROBE_ROD_M and PROBE_MAX_TIME_S: the probe's rod is never cleared, and it answers well before. */
const PROBE_ROD_LENGTH = 1.0e6;
const PROBE_MAX_TIME = 60;

/** JsonLite.dbl: a JSON number, or the fallback for one the app's JSON writes as null (NaN, infinity) or leaves out. */
function dbl(v: unknown, fallback: number): number {
  if (typeof v !== 'number' || !Number.isFinite(v)) return fallback;
  // JSON writes -0 as 0.
  return v === 0 ? 0 : v;
}

/** Java's (int) of a double: truncated, saturated, NaN to 0. */
function javaInt(d: number): number {
  if (Number.isNaN(d)) return 0;
  if (d >= 2147483647) return 2147483647;
  if (d <= -2147483648) return -2147483648;
  return Math.trunc(d);
}

/** OpenRocketEngine.stepperOf: an unknown name is refused. */
function stepperOf(o: SimulationOptions): number {
  const stepper = (o.stepper ?? 'rk4').toLowerCase();
  if (stepper === 'rk4') return STEPPER_RK4;
  if (stepper === 'rk6') return STEPPER_RK6;
  throw new Error(`Unknown stepper: ${o.stepper} (expected rk4 or rk6)`);
}

/** ExtendedISAModel(altitude, temperature, pressure, humidity)'s checks. */
function checkSite(altitude: number, temperature: number, pressure: number, humidity: number): void {
  if ((ISA_EARTH_RADIUS * altitude) / (ISA_EARTH_RADIUS + altitude) >= FIRST_LAYER) {
    throw new Error('Too high first altitude');
  }
  if (temperature <= 0) throw new Error('Temperature must be positive (Kelvin)');
  if (pressure <= 0) throw new Error('Pressure must be positive (Pascals)');
  if (humidity < 0 || humidity > 1) throw new Error('Relative humidity must be between 0 and 1');
}

type Level = [altitude: number, a: number, b: number, c: number];

/** OpenRocketEngine.atmosphereProfileOf, then AtmosphereProfile's checks. */
function atmosphereProfile(
  levels: NonNullable<SimulationOptions['atmosphereLevels']>,
  launchAltitude: number,
  temperature: number,
  pressure: number,
  humidity: number,
): Level[] {
  let rows: Level[] = levels.map((l) => [
    dbl(l.altitude, Number.NaN),
    dbl(l.temperature, Number.NaN),
    dbl(l.pressure, Number.NaN),
    dbl(l.relativeHumidity, STANDARD_RELATIVE_HUMIDITY),
  ]);
  // Double.compare: NaN sorts last; List.sort is stable.
  rows.sort((a, b) => (Number.isNaN(a[0]) ? (Number.isNaN(b[0]) ? 0 : 1) : Number.isNaN(b[0]) ? -1 : a[0] - b[0]));
  if (!Number.isNaN(temperature) && !Number.isNaN(pressure)) {
    rows = rows.filter((r) => !(r[0] <= launchAltitude || !(r[2] < pressure)));
    const siteHumidity = !Number.isNaN(humidity)
      ? humidity
      : rows.length === 0
        ? STANDARD_RELATIVE_HUMIDITY
        : rows[0]![3];
    rows.unshift([launchAltitude, temperature, pressure, siteHumidity]);
  }
  const n = rows.length;
  if (n === 0) throw new Error('an atmosphere profile needs at least one level');
  rows.forEach(([alt, t, p, rh], i) => {
    const which = `atmosphere level ${i + 1} of ${n}`;
    if (!Number.isFinite(alt)) throw new Error(`${which} has no usable altitude`);
    if (i > 0 && !(alt > rows[i - 1]![0])) throw new Error(`${which} is not above the level before it`);
    if (!(t > 0) || !Number.isFinite(t)) throw new Error(`${which} needs a positive temperature in kelvin`);
    if (!(p > 0) || !Number.isFinite(p)) throw new Error(`${which} needs a positive pressure in pascals`);
    if (i > 0 && !(p < rows[i - 1]![2])) throw new Error(`${which} has a pressure no lower than the level below it`);
    if (!(rh >= 0 && rh <= 1)) throw new Error(`${which} needs a relative humidity between 0 and 1`);
  });
  return rows;
}

/** The wind levels as buildConditions adds them, refused as it refuses them. */
function windLevels(levels: NonNullable<SimulationOptions['windLevels']>): Level[] {
  const seen: number[] = [];
  return levels.map((l, i) => {
    const altitude = dbl(l.altitude, Number.NaN);
    if (!Number.isFinite(altitude)) {
      throw new Error(`wind level ${i + 1} of ${levels.length} has no usable altitude`);
    }
    if (seen.includes(altitude)) {
      throw new Error(
        `wind levels repeat the altitude ${javaDouble(altitude)} m (level ${i + 1}); each level needs its own altitude`,
      );
    }
    seen.push(altitude);
    return [altitude, dbl(l.speed, 0), dbl(l.direction, Math.PI / 2), dbl(l.stddev, 0)];
  });
}

export type SeriesMode = 'summary' | 'full';

/** A flight's options buffer, how much of the series it records, and the rail exit probe's flight. */
export interface FlightSetup {
  options: Uint8Array;
  series: SeriesMode;
  /** The probe flight's options, when the options ask for the rail length needed. */
  probe: Uint8Array | null;
  /** Which lookup tables replace the calculated aerodynamics, which drops the calculators' warnings. */
  tables: { drag: boolean; stability: boolean };
  /** The custom expressions the flight was given, when it is given any, and the symbols of those it calculates. */
  expressions: {
    list: NonNullable<SimulationOptions['expressions']>;
    symbols: string[];
  } | null;
}

/** The lookup tables' rows as FlightTableRow rows, the drag table's first. */
function tableRows(tables: readonly (LookupTable | null)[]): FlightTableRowValues[] {
  return tables.flatMap((t) =>
    (t?.rows ?? []).map(({ mach, aoa, values }) => ({
      mach,
      aoa,
      a: values[0] ?? 0,
      b: values[1] ?? 0,
      c: values[2] ?? 0,
    })),
  );
}

type FlightTableRowValues = Record<keyof typeof FlightTableRow.fields, number>;

/**
 * The options as the app's OpenRocket backend and OpenRocketEngine.simulateJson read them, written for the kernel.
 * The backend's own defaults (a 1 m rod, no wind, a 0.05 s step, launch at sea level) are the facade's too.
 * Custom expressions are read once every other option has been checked, as simulateJson reads them after
 * buildConditions; the rail exit probe's flight calculates none.
 */
/**
 * `targets` resolves the stages and recovery devices the event rules name; a flight with rules and no targets is refused.
 */
export function flightSetup(o: SimulationOptions, targets?: RuleTargets): FlightSetup {
  const series = o.series ?? 'summary';
  if (series !== 'summary' && series !== 'full') throw new Error(`Unknown series mode: ${String(series)}`);
  const stepper = stepperOf(o);
  const launchAltitude = dbl(o.launchAltitude, 0);
  const temperature = dbl(o.temperature, Number.NaN);
  const pressure = dbl(o.pressure, Number.NaN);
  const humidity = dbl(o.relativeHumidity, Number.NaN);
  let atmosphere = ATMOSPHERE_STANDARD;
  let atmosphereLevels: Level[] = [];
  const site = {
    temperature: STANDARD_TEMPERATURE,
    pressure: STANDARD_PRESSURE,
    humidity: STANDARD_RELATIVE_HUMIDITY,
  };
  if (o.atmosphereLevels !== undefined && o.atmosphereLevels.length > 0) {
    atmosphere = ATMOSPHERE_PROFILE;
    atmosphereLevels = atmosphereProfile(o.atmosphereLevels, launchAltitude, temperature, pressure, humidity);
  } else if (!Number.isNaN(temperature) || !Number.isNaN(pressure) || !Number.isNaN(humidity)) {
    atmosphere = ATMOSPHERE_SITE;
    if (!Number.isNaN(temperature)) site.temperature = temperature;
    if (!Number.isNaN(pressure)) site.pressure = pressure;
    if (!Number.isNaN(humidity)) site.humidity = humidity;
    checkSite(launchAltitude, site.temperature, site.pressure, site.humidity);
  }
  // flightCalculator, between the atmosphere and the wind levels.
  const drag = lookupTable('dragLookup', o.dragLookup, ['cd']);
  const stability = lookupTable('stabilityLookup', o.stabilityLookup, ['cn', 'cm', 'cp']);
  const wind = o.windLevels !== undefined && o.windLevels.length > 0 ? windLevels(o.windLevels) : [];
  const geodetic = (o.geodetic ?? 'spherical').toLowerCase();
  const maxAngleStep = dbl(o.maxAngleStep, Number.NaN);
  const timeStep = dbl(o.timeStep, 0.05);
  const list = o.expressions ?? [];
  const compiled = compileExpressions(list);
  const expressions = list.length > 0 ? { list, symbols: compiled.symbols } : null;
  const levels = [...atmosphereLevels, ...wind];
  const rows = tableRows([drag, stability]);
  const maxTime = dbl(o.maxTime, 1200);
  const railExitMinSpeed = dbl(o.railExitMinSpeed, Number.NaN);
  // astra's own (sim/rules.ts): desktop's AirStart and StopSimulation, and the event rules; the probe's flight too.
  const air = airStartFields(o.airStart);
  const stop = stopFields(o.stopSimulation);
  const ruled = ruleRows(o.rules, targets);
  const roll = rollFields(o.rollControl);
  const write = (
    rodLength: number,
    flightMaxTime: number,
    railProbeSpeed: number,
    program: Uint8Array | null,
  ): Uint8Array => {
    const tablesEnd =
      FlightOptions.size +
      levels.length * FlightLevel.size +
      rows.length * FlightTableRow.size +
      ruled.length * FlightRule.size;
    const bytes = new Uint8Array(tablesEnd + (program?.byteLength ?? 0));
    const view = new DataView(bytes.buffer);
    writeStruct(view, 0, FlightOptions, {
      geodetic: geodetic === 'flat' ? GEODETIC_FLAT : geodetic === 'wgs84' ? GEODETIC_WGS84 : GEODETIC_SPHERICAL,
      gravityModel: (o.gravityModel ?? 'wgs').toLowerCase() === 'constant' ? GRAVITY_CONSTANT : GRAVITY_WGS,
      atmosphere,
      atmosphereLevelCount: atmosphereLevels.length,
      windLevelCount: wind.length,
      windAgl: (o.windAltitudeReference ?? 'msl').toLowerCase() === 'agl' ? 1 : 0,
      randomSeed: javaInt(dbl(o.randomSeed, 42)) >>> 0,
      stepper,
      guideAware: o.guideAwareRodClearance === true ? 1 : 0,
      dragRowCount: drag?.rows.length ?? 0,
      dragHasAoa: drag?.hasAoa === true ? 1 : 0,
      stabilityRowCount: stability?.rows.length ?? 0,
      stabilityHasAoa: stability?.hasAoa === true ? 1 : 0,
      expressions: program === null ? 0 : 1,
      airStart: air.airStart,
      stopSimulation: stop.stop,
      stopStep: stop.step,
      ruleCount: ruled.length,
      rollControl: roll.roll,
      rollReserved: 0,
      rodLength,
      rodAngle: dbl(o.launchRodAngle, 0),
      rodDirection: dbl(o.launchRodDirection, Math.PI / 2),
      launchLatitude: dbl(o.launchLatitude, 28.61),
      launchLongitude: dbl(o.launchLongitude, -80.6),
      launchAltitude,
      temperature: site.temperature,
      pressure: site.pressure,
      relativeHumidity: site.humidity,
      constantGravity: dbl(o.constantGravity, 9.80665),
      maxAngleStep: !Number.isNaN(maxAngleStep) && maxAngleStep > 0 ? maxAngleStep : RECOMMENDED_ANGLE_STEP,
      timeStep: timeStep > 0 ? timeStep : 0.05,
      maxTime: flightMaxTime,
      windAverage: dbl(o.windAverage, 0),
      windStdDeviation: dbl(o.windStdDeviation, 0),
      windDirection: dbl(o.windDirection, Math.PI / 2),
      recoverySpeedWarning: dbl(o.recoverySpeedWarn, 20.0),
      mainHighSpeedWarning: dbl(o.mainHighSpeedWarn, 30.48),
      mainLowSpeedWarning: dbl(o.mainLowSpeedWarn, 15.24),
      railProbeSpeed,
      airStartAltitude: air.altitude,
      airStartVelocity: air.velocity,
      stopTime: stop.time,
      rollStartTime: roll.startTime,
      rollSetPoint: roll.setPoint,
      rollFinRate: roll.finRate,
      rollMaxFinAngle: roll.maxFinAngle,
      rollKp: roll.kp,
      rollKi: roll.ki,
    });
    let at = FlightOptions.size;
    for (const [altitude, a, b, c] of levels) {
      writeStruct(view, at, FlightLevel, { altitude, a, b, c });
      at += FlightLevel.size;
    }
    for (const row of rows) {
      writeStruct(view, at, FlightTableRow, row);
      at += FlightTableRow.size;
    }
    for (const rule of ruled) {
      writeStruct(view, at, FlightRule, rule);
      at += FlightRule.size;
    }
    if (program !== null) bytes.set(program, tablesEnd);
    return bytes;
  };
  return {
    // A range samples at the simulation's time step, the one written here.
    options: write(dbl(o.launchRodLength, 1.0), maxTime, Number.NaN, compiled.program),
    series,
    // railLengthNeeded: the same conditions on a rod no flight clears, for at most a minute, calculating no expression.
    probe:
      Number.isFinite(railExitMinSpeed) && railExitMinSpeed > 0
        ? write(PROBE_ROD_LENGTH, Math.min(maxTime, PROBE_MAX_TIME), railExitMinSpeed, null)
        : null,
    tables: { drag: drag !== null, stability: stability !== null },
    expressions,
  };
}

/**
 * Formatter's %.5f: the shortest decimal that reads back as the value (Double.toString's digits), rounded half up to
 * five places.
 */
function javaFixed5(v: number): string {
  if (Number.isNaN(v)) return 'NaN';
  if (!Number.isFinite(v)) return v > 0 ? 'Infinity' : '-Infinity';
  const negative = v < 0 || Object.is(v, -0);
  const [mantissa = '0', exponent = '0'] = Math.abs(v).toExponential().split('e');
  const digits = mantissa.replace('.', '');
  // The digits as an integer scaled by 10^-places, then rounded half up at the fifth place.
  const point = Number(exponent) + 1;
  const whole = point > 0 ? digits.slice(0, point).padEnd(point, '0') : '0';
  const fraction = point > 0 ? digits.slice(point) : '0'.repeat(-point) + digits;
  let scaled = BigInt(whole + fraction.padEnd(5, '0').slice(0, 5));
  if ((fraction[5] ?? '0') >= '5') scaled += 1n;
  const text = scaled.toString().padStart(6, '0');
  return `${negative ? '-' : ''}${text.slice(0, -5)}.${text.slice(-5)}`;
}

/**
 * The message of the exception OpenRocket's flight throws where the kernel stopped it (FAIL_*), from the value or
 * vector the kernel printed and the weight of a coordinate it printed. `structures` is each stage set's structure as
 * compiled, in the flight model's set order: a NaN in the structure's CG prints the CG of the set the kernel names.
 */
export function failureMessage(
  failure: number,
  [x, y, z, w = Number.NaN]: readonly [number, number, number, number?],
  structures: readonly (MassBodyValues | undefined)[] = [],
): string {
  // Coordinate.toString of a vector the check printed: String.format("(%.5f,%.5f,%.5f)"), with ",w=%.5f" before the
  // parenthesis when the weight is above zero.
  const fixed = javaFixed5;
  const coordinate = (cx: number, cy: number, cz: number, w = 0) =>
    `(${fixed(cx)},${fixed(cy)},${fixed(cz)}${w > 0 ? `,w=${fixed(w)}` : ''})`;
  // AbstractSimulationStepper.checkNaN throws a BugException, whose message starts "BUG: ".
  const nan = (what: string, vector: string | null) =>
    `BUG: Simulation resulted in not-a-number (NaN) value for ${what}, please report a bug` +
    (vector === null ? '.' : `, c=${vector}`);
  const xyz = coordinate(x, y, z);
  switch (failure) {
    case FAIL_NAN_RESULT:
      return tr('BasicEventSimulationEngine.error.NaNResult');
    case FAIL_VALUES_TOO_LARGE:
      return tr('error.valuesTooLarge');
    case FAIL_BACKWARDS:
      return `Stepping backwards in time, timestep=${javaDouble(x)}`;
    case FAIL_NAN_PRESSURE:
      return nan('conditions.getPressure()', null);
    case FAIL_NAN_TEMPERATURE:
      return nan('conditions.getTemperature()', null);
    case FAIL_NAN_THRUST:
      return nan('thrust', null);
    case FAIL_NAN_TIME_STEP:
      return nan('store.timeStep', null);
    case FAIL_NAN_WIND:
      return nan('wind', xyz);
    case FAIL_NAN_ACCELERATION:
      return nan('params.a', xyz);
    case FAIL_NAN_ANGULAR_ACCELERATION:
      return nan('params.ra', xyz);
    case FAIL_NAN_VELOCITY:
      return nan('params.v', xyz);
    case FAIL_NAN_ROTATION:
      return nan('params.rv', xyz);
    case FAIL_NAN_STRUCTURE_CG: {
      // The kernel names the stage set in x; its structure's CG is a Coordinate weighted by the mass.
      const s = structures[x];
      const cg = s === undefined ? xyz : coordinate(s.x, s.y, s.z, s.mass);
      return nan('structureMass.getCenterOfMass()', cg);
    }
    case FAIL_NAN_STRUCTURE_LONGITUDINAL_INERTIA:
      return nan('structureMass.getLongitudinalInertia()', null);
    case FAIL_NAN_STRUCTURE_ROTATIONAL_INERTIA:
      return nan('structureMass.getRotationalInertia()', null);
    case FAIL_NAN_MOTOR_CG:
      // The motors' CG, a Coordinate weighted by their mass.
      return nan('motorMass.getCenterOfMass()', coordinate(x, y, z, w));
    case FAIL_NAN_MOTOR_LONGITUDINAL_INERTIA:
      return nan('motorMass.getLongitudinalInertia()', null);
    case FAIL_NAN_MOTOR_ROTATIONAL_INERTIA:
      return nan('motorMass.getRotationalInertia()', null);
    default:
      return `astra kernel stopped the flight (failure ${failure})`;
  }
}

/** FlightEvent.Type by its ordinal. */
const EVENT_TYPES: readonly FlightEventType[] = [
  'LAUNCH',
  'IGNITION',
  'LIFTOFF',
  'LAUNCHROD',
  'BURNOUT',
  'EJECTION_CHARGE',
  'STAGE_SEPARATION',
  'APOGEE',
  'RECOVERY_DEVICE_DEPLOYMENT',
  'GROUND_HIT',
  'SIMULATION_END',
  'ALTITUDE',
  'TUMBLE',
  'SIM_WARN',
  'SIM_ABORT',
  'EXCEPTION',
];

/** FlightRow's columns by the series key flightDataToJson writes: the named channels, then each type's symbol. */
const SERIES_KEYS: readonly (readonly [keyof FlightRowValues, string])[] = [
  ['time', 'time'],
  ['altitude', 'altitude'],
  ['velocityTotal', 'velocity'],
  ['accelerationTotal', 'acceleration'],
  ['mass', 'mass'],
  ['thrustForce', 'thrust'],
  ['dragForce', 'drag'],
  ['machNumber', 'mach'],
  ['stability', 'stability'],
  ['cpLocation', 'cpLocation'],
  ['cgLocation', 'cgLocation'],
  ['aoa', 'aoa'],
  ['altitudeAboveSea', 'ha'],
  ['velocityZ', 'Vz'],
  ['accelerationZ', 'Az'],
  ['accelerationX', 'Ax'],
  ['accelerationY', 'Ay'],
  ['accelerationBodyX', 'Abx'],
  ['accelerationBodyY', 'Aby'],
  ['accelerationBodyZ', 'Abz'],
  ['positionX', 'Px'],
  ['positionY', 'Py'],
  ['positionXy', 'Pl'],
  ['positionDirection', 'θl'],
  ['velocityXy', 'Vl'],
  ['accelerationXy', 'Al'],
  ['latitude', 'φ'],
  ['longitude', 'λ'],
  ['rollRate', 'dΦ'],
  ['pitchRate', 'dθ'],
  ['yawRate', 'dΨ'],
  ['orientationTheta', 'Θ'],
  ['orientationPhi', 'Φ'],
  ['motorMass', 'mp'],
  ['longitudinalInertia', 'Il'],
  ['rotationalInertia', 'Ir'],
  ['gravity', 'g'],
  ['dampingRatio', 'ζ'],
  ['naturalFrequency', 'ωn'],
  ['thrustCorrection', 'Fta'],
  ['thrustWeightRatio', 'Twr'],
  ['dragCoeff', 'Cd'],
  ['frictionDragCoeff', 'Cdf'],
  ['pressureDragCoeff', 'Cdp'],
  ['baseDragCoeff', 'Cdb'],
  ['axialDragCoeff', 'Cda'],
  ['normalForceCoeff', 'Cn'],
  ['cna', 'CNα'],
  ['pitchMomentCoeff', 'Cθ'],
  ['yawMomentCoeff', 'CτΨ'],
  ['sideForceCoeff', 'Cτs'],
  ['rollMomentCoeff', 'CτΦ'],
  ['rollForcingCoeff', 'CfΦ'],
  ['rollDampingCoeff', 'CζΦ'],
  ['pitchDampingMomentCoeff', 'Cζθ'],
  ['dampingMomentCoeff', 'Cdm'],
  ['dampingMomentCoeffAerodynamic', 'Cdm_aero'],
  ['dampingMomentCoeffPropulsive', 'Cdm_prop'],
  ['correctiveMomentCoeff', 'Ccm'],
  ['windVelocity', 'Vw'],
  ['windDirection', 'θw'],
  ['airTemperature', 'T'],
  ['airPressure', 'P'],
  ['airDensity', 'ρ'],
  ['speedOfSound', 'Vs'],
  ['reynoldsNumber', 'R'],
  ['referenceLength', 'Lr'],
  ['referenceArea', 'Ar'],
  ['timeStep', 'dt'],
  ['coriolisAcceleration', 'Ac'],
  // computationTime is no series: OpenRocketEngine.appendBranchSeries leaves TYPE_COMPUTATION_TIME out, and only a
  // custom expression reads it (`tc`).
];

/** The named channels, which the app reads as numbers (NaN where the flight stored nothing). */
const NAMED = 12;
/** The symbols flightDataToJson's summary mode keeps beside the named channels. */
const SUMMARY_SYMBOLS = new Set(['Pl', 'θl', 'Px', 'Py', 'dΦ']);

/** How an astra flight ended: on the ground, at the maximum time, or in a SIM_ABORT. */
export type FlightEnd = 'ground' | 'maxTime' | 'abort';

const ENDS: Record<number, FlightEnd> = {
  [END_GROUND]: 'ground',
  [END_MAX_TIME]: 'maxTime',
  [END_ABORT]: 'abort',
};

/** SimulationAbort.Cause by the kernel's ABORT_* code. */
const ABORTS: Record<number, string> = {
  [ABORT_NO_MOTORS_DEFINED]: 'NO_MOTORS_DEFINED',
  [ABORT_NO_LIFTOFF]: 'NO_LIFTOFF',
  [ABORT_NO_MOTORS_FIRED]: 'NO_MOTORS_FIRED',
  [ABORT_ACTIVE_LENGTH_ZERO]: 'ACTIVE_LENGTH_ZERO',
  [ABORT_NO_CP]: 'NO_CP',
  [ABORT_ACTIVE_MASS_ZERO]: 'ACTIVE_MASS_ZERO',
  [ABORT_TUMBLE_UNDER_THRUST]: 'TUMBLE_UNDER_THRUST',
  [ABORT_DEPLOY_UNDER_THRUST]: 'DEPLOY_UNDER_THRUST',
  [ABORT_NO_ACTIVE_STAGES]: 'NO_ACTIVE_STAGES',
};

/** Where and why a flight or one of its branches stopped. */
export interface FlightStop {
  reason: FlightEnd;
  time: number;
  abortCause?: string;
}

/** A flight as astra flies it: OpenRocket's FlightResult over what was flown, and where and why each branch stopped. */
export interface AstraFlight extends FlightResult {
  /** The first branch's. */
  end: FlightStop;
  /** Every branch's, in the branches' order. */
  branchEnds: FlightStop[];
}

/** A part an event names: its name and, for a part from the app's tree, its id. */
export interface EventSource {
  name: string;
  id?: string;
}

/** A warning of the front end's list, as the facade writes it. */
export interface ListedWarning {
  key: string;
  text: string;
  priority: NonNullable<EngineWarning['priority']>;
  sourceIds: string[];
}

/**
 * Who the kernel's sources are: the rocket, each motor's mount, each stage by number, each recovery device by
 * recovery id, and each warning of the front end's list.
 */
export interface FlightSources {
  rocket: string;
  mounts: EventSource[];
  stages: EventSource[];
  devices: EventSource[];
  listed: (id: number) => ListedWarning;
}

/** The facade writes NaN and infinity as JSON null. */
const jsonNumber = (v: number): number => (Number.isFinite(v) ? v : (null as unknown as number));

function event(e: FlightEventRowValues, who: FlightSources): FlightEvent {
  const out: FlightEvent = { type: EVENT_TYPES[e.kind]!, time: e.time };
  let source: EventSource | undefined;
  if (e.source === SOURCE_ROCKET) source = { name: who.rocket };
  else if (e.source === SOURCE_MOUNT) source = who.mounts[e.index];
  else if (e.source === SOURCE_STAGE) source = who.stages[e.index];
  else if (e.source === SOURCE_DEVICE) source = who.devices[e.index];
  if (source !== undefined) {
    out.source = source.name;
    if (source.id !== undefined) out.sourceId = source.id;
  }
  return out;
}

/** The translator's text of a key: a bare DebugTranslator writes the key in brackets. */
const tr = (key: string): string => `[${key}]`;

/** A branch's name: its stage's, or the engine's name for a branch with no active stage. */
const branchName = (stage: number, who: FlightSources): string =>
  who.stages[stage]?.name ?? tr('BasicEventSimulationEngine.nullBranchName');

/** A warning of a speed at deployment, named for the device. */
function speedWarning(key: string, w: FlightWarningRowValues, who: FlightSources): Omit<ListedWarning, 'priority'> {
  const device = who.devices[w.source];
  const text = Number.isNaN(w.value) ? tr(`Warning.${key}`) : `${tr(`Warning.${key}`)} (${velocityText(w.value)})`;
  return {
    key,
    text: device === undefined ? text : `${text}:  "${device.name}"`,
    sourceIds: device?.id === undefined ? [] : [device.id],
  };
}

/**
 * One warning of the flight's WarningSet as OpenRocketEngine.appendWarnings writes it: its key (warningKey), its
 * toString, its priority and its sources' app ids.
 */
function warning(w: FlightWarningRowValues, who: FlightSources): ListedWarning {
  const fixed = (key: string, priority: ListedWarning['priority']): ListedWarning => ({
    key,
    text: tr(`Warning.${key}`),
    priority,
    sourceIds: [],
  });
  switch (w.kind) {
    case WARN_LISTED:
      return who.listed(w.source);
    case WARN_NO_RECOVERY_DEVICE:
      return fixed('NO_RECOVERY_DEVICE', 'HIGH');
    case WARN_DROGUE_WITHOUT_MAIN:
      return fixed('RECOVERY_DROGUE_NO_MAIN', 'HIGH');
    case WARN_SEPARATION_ORDER:
      return fixed('SEPARATION_ORDER', 'NORMAL');
    case WARN_EARLY_SEPARATION:
      return fixed('EARLY_SEPARATION', 'HIGH');
    // astra's own check: OpenRocket does not warn of it.
    case WARN_SEPARATION_UNDER_THRUST:
      return fixed('SEPARATION_UNDER_THRUST', 'HIGH');
    case WARN_RECOVERY_LAUNCH_ROD:
      return fixed('RECOVERY_LAUNCH_ROD', 'HIGH');
    case WARN_LARGE_AOA:
      return {
        key: 'LargeAOA',
        text: Number.isNaN(w.value)
          ? tr('Warning.LargeAOA.str1')
          : `${tr('Warning.LargeAOA.str2')}${degreeText(w.value)})`,
        priority: 'LOW',
        sourceIds: [],
      };
    case WARN_RECOVERY_HIGH_SPEED:
      return {
        ...speedWarning('RECOVERY_HIGH_SPEED', w, who),
        key: 'HighSpeedDeployment',
        priority: 'NORMAL',
      };
    case WARN_MAIN_HIGH_SPEED:
      return {
        ...speedWarning('RECOVERY_MAIN_HIGH_SPEED', w, who),
        priority: 'NORMAL',
      };
    case WARN_MAIN_LOW_SPEED:
      return {
        ...speedWarning('RECOVERY_MAIN_LOW_SPEED', w, who),
        priority: 'NORMAL',
      };
    case WARN_EVENT_AFTER_LANDING:
      return {
        key: 'EventAfterLanding',
        text: `${tr('Warning.EVENT_AFTER_LANDING')}${tr(`FlightEvent.Type.${EVENT_TYPES[w.source]!}`)}`,
        priority: 'HIGH',
        sourceIds: [],
      };
    case WARN_EMPTY_BRANCH:
      return {
        key: 'EMPTY_BRANCH',
        text: `${tr('Warning.EMPTY_BRANCH')}:  "${branchName(w.source, who)}"`,
        priority: 'NORMAL',
        sourceIds: [],
      };
    default:
      throw new Error(`astra kernel reported an unknown warning kind ${w.kind}`);
  }
}

/**
 * The FlightDataTypes DataStore stores only once the launch guide is cleared (the CP and the force and moment
 * coefficients): a branch that never stored them past the guide has no such type, whose named channel is then empty
 * and whose symbol is left out.
 */
const PAST_GUIDE = new Set(['cpLocation', 'stability', 'CNα', 'Cn', 'Cτs', 'CτΦ', 'CfΦ', 'CζΦ', 'Cζθ', 'Cθ', 'CτΨ']);

/**
 * One branch's series as flightDataToJson writes them, then the backend's sanitizeSeries; the custom expressions' last,
 * in either mode.
 */
function seriesOf(b: FlightBranchOutput, mode: SeriesMode, symbols: readonly string[]): FlightSeries {
  const columns = b.columns;
  const series = {} as FlightSeries;
  // Past the guide the CP is always stored, a number even for a fresh AerodynamicForces.
  const pastGuide = columns.cpLocation.some((v) => !Number.isNaN(v));
  SERIES_KEYS.forEach(([column, key], i) => {
    if (i >= NAMED && mode === 'summary' && !SUMMARY_SYMBOLS.has(key)) return;
    if (!pastGuide && PAST_GUIDE.has(key)) {
      if (i < NAMED) series[key] = [];
      return;
    }
    series[key] = shaped(columns[column], i < NAMED ? Number.NaN : null);
  });
  // Each expression calculated, keyed `$` and its symbol, in list order: no series in a branch the listener never ran in.
  if (b.branch.expressions === 1) {
    const own = series as unknown as Record<string, (number | null)[]>;
    symbols.forEach((symbol, k) => {
      own[`$${symbol}`] = shaped(b.expressions[k] ?? new Float64Array(0), null);
    });
  }
  return series;
}

/** A column as a series, made in one pass: each finite value as it is, `missing` for the rest. */
function shaped(column: Float64Array, missing: number | null): (number | null)[] {
  const n = column.length;
  const out = new Array<number | null>(n);
  for (let i = 0; i < n; i++) {
    const v = column[i]!;
    out[i] = Number.isFinite(v) ? v : missing;
  }
  return out;
}

function stopOf(end: number, time: number, abortCause: number): FlightStop {
  const reason = ENDS[end] ?? 'abort';
  return {
    reason,
    time,
    ...(reason === 'abort' ? { abortCause: ABORTS[abortCause] ?? String(abortCause) } : {}),
  };
}

/**
 * The kernel's answer as the app's FlightResult (flightDataToJson, then the backend's sanitizeSeries), with the rail
 * exit probe's rod length (NaN for none) when one was asked for.
 */
export function shapeFlight(
  out: FlightOutput,
  who: FlightSources,
  mode: SeriesMode,
  railLength: number | null = null,
  expressions: FlightSetup['expressions'] = null,
): AstraFlight {
  const symbols = expressions?.symbols ?? [];
  const h = out.header;
  const shaped = out.branches.map((b) => ({
    name: branchName(b.branch.stage, who),
    // A SIM_WARN names no source; its row names its warning.
    events: b.events.map((e) => event(e, who)),
    series: seriesOf(b, mode, symbols),
  }));
  // The WarningSet holds an EMPTY_BRANCH once per text.
  const warnings: EngineWarning[] = [];
  const texts = new Set<string>();
  for (const w of out.warnings) {
    const shapedWarning = warning(w, who);
    if (w.kind === WARN_EMPTY_BRANCH) {
      if (texts.has(shapedWarning.text)) continue;
      texts.add(shapedWarning.text);
    }
    const entry: EngineWarning = {
      key: shapedWarning.key,
      message: shapedWarning.text,
      priority: shapedWarning.priority,
    };
    if (shapedWarning.sourceIds.length > 0) entry.sourceIds = shapedWarning.sourceIds;
    warnings.push(entry);
  }
  const series = seriesOf(out.branches[0]!, mode, symbols);
  return {
    summary: {
      maxAltitude: jsonNumber(h.maxAltitude),
      maxVelocity: jsonNumber(h.maxVelocity),
      maxAcceleration: jsonNumber(h.maxAcceleration),
      maxMachNumber: jsonNumber(h.maxMach),
      timeToApogee: jsonNumber(h.timeToApogee),
      flightTime: jsonNumber(h.flightTime),
      groundHitVelocity: jsonNumber(h.groundHitVelocity),
      launchRodVelocity: jsonNumber(h.launchRodVelocity),
      deploymentVelocity: Number.isFinite(h.deploymentVelocity) ? h.deploymentVelocity : null,
      optimumDelay: Number.isFinite(h.optimumDelay) ? h.optimumDelay : null,
      // No key means not asked; null means no rod is long enough.
      ...(railLength === null
        ? {}
        : {
            railLengthNeeded: Number.isFinite(railLength) ? railLength : null,
          }),
    },
    warnings,
    warningTexts: warnings.map((w) => w.message),
    // Branch 0 again, as the facade writes it twice: its own copy, so editing one leaves the other.
    events: shaped[0]!.events.map((e) => ({ ...e })),
    series,
    ...(shaped.length > 1 ? { branches: shaped } : {}),
    // The app's OpenRocket backend: the expressions the first branch recorded, each symbol once.
    ...(expressions === null
      ? {}
      : {
          expressions: expressions.list
            .filter((e, i, all) => series[`$${e.symbol}`] && all.findIndex((x) => x.symbol === e.symbol) === i)
            .map(({ symbol, name, unit }) => ({ symbol, name, unit })),
        }),
    end: stopOf(h.end, h.endTime, h.abortCause),
    branchEnds: out.branches.map((b) => stopOf(b.branch.end, b.branch.endTime, b.branch.abortCause)),
  };
}
