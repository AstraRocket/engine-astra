//! The flight's conditions: `Settings::read` over a FlightOptions buffer and its levels, tables and expressions
//! (OpenRocketEngine.buildConditions; the front end applies its defaults).
use crate::aero::lookup::{Lookup, LookupRow};
use crate::bytes::{read_at, read_rows, read_table, rows_end};
use crate::layout::{
    ATMOSPHERE_PROFILE, ATMOSPHERE_RASAERO, ATMOSPHERE_SITE, ATMOSPHERE_STANDARD, FlightLevel,
    FlightOptions, FlightRule, FlightTableRow, GRAVITY_CONSTANT, GRAVITY_WGS, RULE_ABOVE,
    RULE_ALTITUDE, RULE_BELOW, RULE_DEPLOY, RULE_IGNITE, RULE_SPEED, RULE_STOP, STATUS_BAD_OPTIONS,
    STEPPER_RK4, STEPPER_RK6,
};
use crate::sim::environment::{
    AtmosphereModel, AtmosphereProfile, ExtendedIsa, Gravity, MultiLevelWind, PinkNoiseWind, Wind,
};
use crate::sim::expressions::Program;
use crate::sim::geodetic::{Geodetic, WorldCoordinate};
use crate::sim::rasaero_air::RasaeroAir;
use core::f64::consts::PI;
use core::mem::size_of;

/// BarrowmanStabilityCalculator.STALL_ANGLE.
fn barrowman_stall_angle() -> f64 {
    17.5 * PI / 180.0
}

/// Math.toRadians as java.lang.Math defines it.
const DEGREES_TO_RADIANS: f64 = 0.017453292519943295;

/// A flight's conditions, read from a FlightOptions buffer.
#[derive(Clone)]
pub struct Settings {
    pub rod_length: f64,
    pub rod_angle: f64,
    pub rod_direction: f64,
    pub site: WorldCoordinate,
    pub geodetic: Geodetic,
    pub gravity: Gravity,
    pub atmosphere: AtmosphereModel,
    pub wind: Wind,
    pub random_seed: i32,
    pub time_step: f64,
    pub max_time: f64,
    pub max_angle_step: f64,
    pub recovery_speed_warning: f64,
    pub main_high_speed_warning: f64,
    pub main_low_speed_warning: f64,
    /// STEPPER_RK4 or STEPPER_RK6.
    pub stepper: u32,
    pub guide_aware: bool,
    /// m/s: the rail exit probe's speed; NaN for no probe.
    pub rail_probe_speed: f64,
    /// LookupTableDragCalculator's table, in place of the calculated drag.
    pub drag_table: Option<Lookup>,
    /// LookupTableStabilityCalculator's table, in place of the calculated stability.
    pub stability_table: Option<Lookup>,
    /// getStallAngle (rad): the table's largest angle when it has angles, none without, else Barrowman's.
    pub stall_angle: f64,
    /// The custom expressions the flight calculates, if any.
    pub expressions: Option<Program>,
    /// AirStart: the start's altitude above the site (m) and speed along the rocket's axis (m/s).
    pub air_start: Option<(f64, f64)>,
    /// StopSimulation: the time (s) and the step count, over every branch, that end the flight.
    pub stop: Option<(f64, u32)>,
    /// The event rules, astra's own.
    pub rules: Vec<FlightRule>,
    /// RollControl's config, when the flight runs it.
    pub roll: Option<RollSettings>,
}

/// Desktop's RollControl extension's config (RollControl.getStartTime and the rest), in SI.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RollSettings {
    pub start_time: f64,
    pub set_point: f64,
    pub fin_rate: f64,
    pub max_fin_angle: f64,
    pub kp: f64,
    pub ki: f64,
}

impl Settings {
    /// The options and their levels; STATUS_BAD_OPTIONS for a short buffer, an unknown model or a refused level.
    pub fn read(bytes: &[u8]) -> Result<Self, u32> {
        let bad = STATUS_BAD_OPTIONS;
        let o: FlightOptions = read_at(bytes, 0).ok_or(bad)?;
        let head = size_of::<FlightOptions>();
        let row = size_of::<FlightLevel>();
        let atmosphere_levels = o.atmosphere_level_count as usize;
        let wind_levels = o.wind_level_count as usize;
        // Past the levels, the atmosphere's then the wind's: where the tables start, if that does not overflow.
        let tables_at = atmosphere_levels
            .checked_add(wind_levels)
            .and_then(|n| rows_end(head, n, row))
            .ok_or(bad)?;
        let atmosphere = match o.atmosphere {
            ATMOSPHERE_STANDARD => AtmosphereModel::Isa(ExtendedIsa::standard()),
            ATMOSPHERE_SITE => AtmosphereModel::Isa(
                ExtendedIsa::new(
                    o.launch_altitude,
                    o.temperature,
                    o.pressure,
                    o.relative_humidity,
                )
                .map_err(|_| STATUS_BAD_OPTIONS)?,
            ),
            ATMOSPHERE_PROFILE => {
                let rows = read_rows::<FlightLevel>(bytes, head, atmosphere_levels).ok_or(bad)?;
                let column = |f: fn(&FlightLevel) -> f64| rows.iter().map(f).collect::<Vec<_>>();
                AtmosphereModel::Profile(
                    AtmosphereProfile::new(
                        &column(|l| l.altitude),
                        &column(|l| l.a),
                        &column(|l| l.b),
                        &column(|l| l.c),
                    )
                    .map_err(|_| STATUS_BAD_OPTIONS)?,
                )
            }
            ATMOSPHERE_RASAERO => AtmosphereModel::Rasaero(
                RasaeroAir::new(o.launch_altitude, o.temperature, o.pressure)
                    .map_err(|_| STATUS_BAD_OPTIONS)?,
            ),
            _ => return Err(STATUS_BAD_OPTIONS),
        };
        let random_seed = o.random_seed as i32;
        let wind = if o.wind_level_count == 0 {
            let mut w = PinkNoiseWind::new(random_seed);
            w.set_average(o.wind_average);
            w.set_standard_deviation(o.wind_std_deviation);
            w.set_direction(o.wind_direction);
            Wind::Single(w)
        } else {
            // Inside tables_at, which did not overflow.
            let wind_at = head + atmosphere_levels * row;
            let levels: Vec<_> = read_rows::<FlightLevel>(bytes, wind_at, wind_levels)
                .ok_or(bad)?
                .iter()
                .map(|l| (l.altitude, l.a, l.b, l.c))
                .collect();
            Wind::Levels(
                MultiLevelWind::new(&levels, random_seed, o.wind_agl != 0)
                    .map_err(|_| STATUS_BAD_OPTIONS)?,
            )
        };
        let gravity = match o.gravity_model {
            GRAVITY_WGS => Gravity::Wgs,
            GRAVITY_CONSTANT => Gravity::Constant(o.constant_gravity),
            _ => return Err(STATUS_BAD_OPTIONS),
        };
        if o.stepper != STEPPER_RK4 && o.stepper != STEPPER_RK6 {
            return Err(STATUS_BAD_OPTIONS);
        }
        let table_row = size_of::<FlightTableRow>();
        // The drag table's rows, then the stability table's, each moving `at` past it.
        let table = |at: &mut usize, count: u32, has_aoa: u32| -> Result<Option<Lookup>, u32> {
            if count == 0 {
                return Ok(None);
            }
            let rows = read_table::<FlightTableRow>(bytes, at, count)
                .ok_or(bad)?
                .iter()
                .map(|r| LookupRow {
                    mach: r.mach,
                    aoa: r.aoa,
                    values: [r.a, r.b, r.c],
                })
                .collect();
            Lookup::new(rows, has_aoa != 0).map(Some).ok_or(bad)
        };
        let mut at = tables_at;
        let drag_table = table(&mut at, o.drag_row_count, o.drag_has_aoa)?;
        let stability_table = table(&mut at, o.stability_row_count, o.stability_has_aoa)?;
        // LookupTableStabilityCalculator: anything past the table's largest angle is taken as stalled.
        let stall_angle = match &stability_table {
            Some(t) if t.has_aoa() => t.max_aoa() * DEGREES_TO_RADIANS,
            Some(_) => f64::INFINITY,
            None => barrowman_stall_angle(),
        };
        // The rules follow the table rows, the expressions follow the rules.
        let rows = (o.drag_row_count as usize)
            .checked_add(o.stability_row_count as usize)
            .ok_or(bad)?;
        let rules_at = rows_end(tables_at, rows, table_row).ok_or(bad)?;
        let rules = read_rows::<FlightRule>(bytes, rules_at, o.rule_count as usize).ok_or(bad)?;
        if !rules.iter().all(valid_rule) {
            return Err(bad);
        }
        let expressions = if o.expressions == 0 {
            None
        } else {
            let program_at =
                rows_end(rules_at, o.rule_count as usize, size_of::<FlightRule>()).ok_or(bad)?;
            Some(Program::read(bytes, program_at)?)
        };
        Ok(Self {
            rod_length: o.rod_length,
            rod_angle: o.rod_angle,
            rod_direction: o.rod_direction,
            site: WorldCoordinate::new(o.launch_latitude, o.launch_longitude, o.launch_altitude),
            geodetic: Geodetic::from_code(o.geodetic).ok_or(STATUS_BAD_OPTIONS)?,
            gravity,
            atmosphere,
            wind,
            random_seed,
            time_step: o.time_step,
            max_time: o.max_time,
            max_angle_step: o.max_angle_step,
            recovery_speed_warning: o.recovery_speed_warning,
            main_high_speed_warning: o.main_high_speed_warning,
            main_low_speed_warning: o.main_low_speed_warning,
            stepper: o.stepper,
            guide_aware: o.guide_aware != 0,
            rail_probe_speed: o.rail_probe_speed,
            drag_table,
            stability_table,
            stall_angle,
            expressions,
            air_start: (o.air_start != 0).then_some((o.air_start_altitude, o.air_start_velocity)),
            stop: (o.stop_simulation != 0).then_some((o.stop_time, o.stop_step)),
            rules,
            roll: (o.roll_control != 0).then_some(RollSettings {
                start_time: o.roll_start_time,
                set_point: o.roll_set_point,
                fin_rate: o.roll_fin_rate,
                max_fin_angle: o.roll_max_fin_angle,
                kp: o.roll_kp,
                ki: o.roll_ki,
            }),
        })
    }
}

/// A rule the flight can act on: a known action, comparison and quantity, and finite figures.
fn valid_rule(r: &FlightRule) -> bool {
    match r.action {
        RULE_STOP => true,
        RULE_IGNITE | RULE_DEPLOY => {
            (r.quantity == RULE_ALTITUDE || r.quantity == RULE_SPEED)
                && (r.comparison == RULE_ABOVE || r.comparison == RULE_BELOW)
                && r.value.is_finite()
                && r.delay.is_finite()
                && r.delay >= 0.0
        }
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::{
        ExpressionEntry, ExpressionOp, ExpressionSet, OP_NUMBER, STATUS_BAD_OPTIONS,
    };

    fn bytes_of<T: Copy>(value: &T) -> Vec<u8> {
        // SAFETY: T is a repr(C) layout struct of plain numbers.
        unsafe { core::slice::from_raw_parts((value as *const T).cast::<u8>(), size_of::<T>()) }
            .to_vec()
    }

    /// An options buffer: the options, then `levels` FlightLevel rows, `rows` FlightTableRow rows and `tail` bytes.
    fn options(o: FlightOptions, levels: usize, rows: usize, tail: &[u8]) -> Vec<u8> {
        let mut out = bytes_of(&o);
        // Rising, with the pressure falling: a profile's levels, or the wind's.
        for i in 0..levels {
            out.extend(bytes_of(&FlightLevel {
                altitude: i as f64 * 1000.0,
                a: 288.15,
                b: 101_325.0 - i as f64 * 10_000.0,
                c: 0.0,
            }));
        }
        for i in 0..rows {
            out.extend(bytes_of(&FlightTableRow {
                mach: i as f64 * 0.1,
                aoa: 0.0,
                a: 0.5,
                b: 0.0,
                c: 0.0,
            }));
        }
        out.extend_from_slice(tail);
        out
    }

    fn refused(bytes: &[u8]) -> bool {
        matches!(Settings::read(bytes), Err(STATUS_BAD_OPTIONS))
    }

    #[test]
    fn reads_plain_options() {
        assert!(Settings::read(&options(FlightOptions::default(), 0, 0, &[])).is_ok());
    }

    #[test]
    fn refuses_options_shorter_than_their_header() {
        let full = options(FlightOptions::default(), 0, 0, &[]);
        for len in [0, 1, 8, full.len() - 1] {
            assert!(refused(&full[..len]), "{len} bytes");
        }
    }

    #[test]
    fn refuses_levels_and_tables_the_buffer_does_not_hold() {
        let profile = FlightOptions {
            atmosphere: ATMOSPHERE_PROFILE,
            atmosphere_level_count: 2,
            ..FlightOptions::default()
        };
        assert!(Settings::read(&options(profile, 2, 0, &[])).is_ok());
        assert!(refused(&options(profile, 1, 0, &[])));
        let wind = FlightOptions {
            wind_level_count: 3,
            ..FlightOptions::default()
        };
        assert!(refused(&options(wind, 2, 0, &[])));
        let drag = FlightOptions {
            drag_row_count: 2,
            stability_row_count: 2,
            ..FlightOptions::default()
        };
        assert!(Settings::read(&options(drag, 0, 4, &[])).is_ok());
        assert!(refused(&options(drag, 0, 3, &[])));
        let expressions = FlightOptions {
            expressions: 1,
            ..FlightOptions::default()
        };
        assert!(refused(&options(expressions, 0, 0, &[])));
        let set = bytes_of(&ExpressionSet {
            expression_count: 1,
            ..ExpressionSet::default()
        });
        assert!(refused(&options(expressions, 0, 0, &set)));
    }

    #[test]
    fn refuses_counts_whose_offsets_overflow_rather_than_wrapping() {
        let most = FlightOptions {
            atmosphere: ATMOSPHERE_PROFILE,
            atmosphere_level_count: u32::MAX,
            wind_level_count: u32::MAX,
            ..FlightOptions::default()
        };
        assert!(refused(&options(most, 4, 0, &[])));
        let wind = FlightOptions {
            wind_level_count: u32::MAX,
            ..FlightOptions::default()
        };
        assert!(refused(&options(wind, 4, 0, &[])));
        // The two tables' counts overflow a u32 together; the expressions after them are never reached.
        let tables = FlightOptions {
            drag_row_count: u32::MAX,
            stability_row_count: u32::MAX,
            expressions: 1,
            ..FlightOptions::default()
        };
        assert!(refused(&options(tables, 0, 4, &[])));
        let program = FlightOptions {
            expressions: 1,
            ..FlightOptions::default()
        };
        let set = bytes_of(&ExpressionSet {
            expression_count: u32::MAX,
            part_count: u32::MAX,
            op_count: u32::MAX,
            constant_count: u32::MAX,
        });
        assert!(refused(&options(program, 0, 0, &set)));
    }

    #[test]
    fn reads_the_options_through() {
        let o = FlightOptions {
            random_seed: (-7i32) as u32,
            stepper: STEPPER_RK6,
            guide_aware: 1,
            gravity_model: GRAVITY_CONSTANT,
            constant_gravity: 9.5,
            rod_length: 1.5,
            rod_angle: 0.1,
            rod_direction: 0.2,
            time_step: 0.01,
            max_time: 600.0,
            max_angle_step: 0.05,
            rail_probe_speed: f64::NAN,
            recovery_speed_warning: 30.0,
            main_high_speed_warning: 25.0,
            main_low_speed_warning: 3.0,
            ..FlightOptions::default()
        };
        let s = Settings::read(&options(o, 0, 0, &[])).expect("read");
        assert_eq!(s.random_seed, -7);
        assert_eq!(s.stepper, STEPPER_RK6);
        assert!(s.guide_aware);
        assert!(matches!(s.gravity, Gravity::Constant(g) if g == 9.5));
        assert_eq!(
            (s.rod_length, s.rod_angle, s.rod_direction),
            (1.5, 0.1, 0.2)
        );
        assert_eq!(
            (s.time_step, s.max_time, s.max_angle_step),
            (0.01, 600.0, 0.05)
        );
        assert_eq!(
            (
                s.recovery_speed_warning,
                s.main_high_speed_warning,
                s.main_low_speed_warning
            ),
            (30.0, 25.0, 3.0)
        );
        assert!(s.rail_probe_speed.is_nan());
        assert!(matches!(s.atmosphere, AtmosphereModel::Isa(_)));
        assert!(matches!(s.wind, Wind::Single(_)));
        assert!(s.drag_table.is_none() && s.stability_table.is_none() && s.expressions.is_none());
        // With no stability table, Barrowman's stall angle.
        assert_eq!(s.stall_angle, barrowman_stall_angle());
    }

    #[test]
    fn reads_wind_levels_and_the_stall_angle_from_a_stability_table() {
        let wind = FlightOptions {
            wind_level_count: 2,
            ..FlightOptions::default()
        };
        let s = Settings::read(&options(wind, 2, 0, &[])).expect("read");
        assert!(matches!(s.wind, Wind::Levels(_)));
        // A stability table with angles: its largest angle, in radians. Without angles: nothing stalls.
        let table = |has_aoa: u32| {
            let o = FlightOptions {
                drag_row_count: 1,
                stability_row_count: 2,
                stability_has_aoa: has_aoa,
                ..FlightOptions::default()
            };
            let mut bytes = bytes_of(&o);
            for (mach, aoa) in [(0.5, 0.0), (0.5, 0.0), (0.5, 12.0)] {
                bytes.extend(bytes_of(&FlightTableRow {
                    mach,
                    aoa,
                    a: 0.5,
                    b: 0.0,
                    c: 0.0,
                }));
            }
            Settings::read(&bytes).expect("read")
        };
        let with = table(1);
        assert!(with.drag_table.is_some() && with.stability_table.is_some());
        assert_eq!(with.stall_angle, 12.0 * DEGREES_TO_RADIANS);
        assert_eq!(table(0).stall_angle, f64::INFINITY);
    }

    #[test]
    fn reads_the_expressions_after_the_tables() {
        let o = FlightOptions {
            drag_row_count: 1,
            expressions: 1,
            ..FlightOptions::default()
        };
        // One expression: the constant 1.
        let mut tail = bytes_of(&ExpressionSet {
            expression_count: 1,
            part_count: 0,
            op_count: 1,
            constant_count: 1,
        });
        tail.extend(bytes_of(&ExpressionEntry {
            op_offset: 0,
            op_count: 1,
            part_offset: 0,
            part_count: 0,
        }));
        tail.extend(bytes_of(&ExpressionOp {
            code: OP_NUMBER,
            arg: 0,
        }));
        tail.extend(1.0f64.to_le_bytes());
        let s = Settings::read(&options(o, 0, 1, &tail)).expect("read");
        assert_eq!(s.expressions.map(|p| p.count()), Some(1));
    }

    #[test]
    fn refuses_unknown_models() {
        for o in [
            FlightOptions {
                geodetic: 9,
                ..FlightOptions::default()
            },
            FlightOptions {
                gravity_model: 9,
                ..FlightOptions::default()
            },
            FlightOptions {
                atmosphere: 9,
                ..FlightOptions::default()
            },
            FlightOptions {
                stepper: 9,
                ..FlightOptions::default()
            },
        ] {
            assert!(refused(&options(o, 0, 0, &[])));
        }
    }
}
