//! The flight's conditions: `Settings::read` over a FlightOptions buffer and its levels, tables and expressions
//! (OpenRocketEngine.buildConditions; the front end applies its defaults).
use crate::aero::lookup::{Lookup, LookupRow};
use crate::layout::{
    ATMOSPHERE_PROFILE, ATMOSPHERE_SITE, ATMOSPHERE_STANDARD, FlightLevel, FlightOptions,
    FlightTableRow, GRAVITY_CONSTANT, GRAVITY_WGS, STATUS_BAD_OPTIONS, STEPPER_RK4, STEPPER_RK6,
};
use crate::sim::environment::{
    AtmosphereModel, AtmosphereProfile, ExtendedIsa, Gravity, MultiLevelWind, PinkNoiseWind, Wind,
};
use crate::sim::expressions::Program;
use crate::sim::geodetic::{Geodetic, WorldCoordinate};
use core::f64::consts::PI;
use core::mem::size_of;

/// BarrowmanStabilityCalculator.STALL_ANGLE.
fn barrowman_stall_angle() -> f64 {
    17.5 * PI / 180.0
}

/// Math.toRadians as java.lang.Math defines it.
const DEGREES_TO_RADIANS: f64 = 0.017453292519943295;

/// A flight's conditions, read from a FlightOptions buffer.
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
}

fn read_at<T: Copy>(bytes: &[u8], at: usize) -> Option<T> {
    if bytes.len() < at.checked_add(size_of::<T>())? {
        return None;
    }
    // SAFETY: the bounds were checked above; read_unaligned needs no alignment; T is repr(C) plain data.
    Some(unsafe { core::ptr::read_unaligned(bytes.as_ptr().add(at).cast::<T>()) })
}

impl Settings {
    /// The options and their levels; STATUS_BAD_OPTIONS for a short buffer, an unknown model or a refused level.
    pub fn read(bytes: &[u8]) -> Result<Self, u32> {
        let o: FlightOptions = read_at(bytes, 0).ok_or(STATUS_BAD_OPTIONS)?;
        let head = size_of::<FlightOptions>();
        let row = size_of::<FlightLevel>();
        let level = |i: usize| -> Result<FlightLevel, u32> {
            read_at(bytes, head + i * row).ok_or(STATUS_BAD_OPTIONS)
        };
        let atmosphere_levels = o.atmosphere_level_count as usize;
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
                let rows = (0..atmosphere_levels)
                    .map(level)
                    .collect::<Result<Vec<_>, _>>()?;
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
            let levels = (0..o.wind_level_count as usize)
                .map(|i| level(atmosphere_levels + i).map(|l| (l.altitude, l.a, l.b, l.c)))
                .collect::<Result<Vec<_>, _>>()?;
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
        let tables_at = head + (atmosphere_levels + o.wind_level_count as usize) * row;
        let table = |first: usize, count: u32, has_aoa: u32| -> Result<Option<Lookup>, u32> {
            if count == 0 {
                return Ok(None);
            }
            let rows = (first..first + count as usize)
                .map(|i| {
                    read_at::<FlightTableRow>(bytes, tables_at + i * size_of::<FlightTableRow>())
                        .map(|r| LookupRow {
                            mach: r.mach,
                            aoa: r.aoa,
                            values: [r.a, r.b, r.c],
                        })
                        .ok_or(STATUS_BAD_OPTIONS)
                })
                .collect::<Result<Vec<_>, _>>()?;
            Lookup::new(rows, has_aoa != 0)
                .map(Some)
                .ok_or(STATUS_BAD_OPTIONS)
        };
        let drag_table = table(0, o.drag_row_count, o.drag_has_aoa)?;
        let stability_table = table(
            o.drag_row_count as usize,
            o.stability_row_count,
            o.stability_has_aoa,
        )?;
        // LookupTableStabilityCalculator: anything past the table's largest angle is taken as stalled.
        let stall_angle = match &stability_table {
            Some(t) if t.has_aoa() => t.max_aoa() * DEGREES_TO_RADIANS,
            Some(_) => f64::INFINITY,
            None => barrowman_stall_angle(),
        };
        let expressions = if o.expressions == 0 {
            None
        } else {
            let rows = (o.drag_row_count + o.stability_row_count) as usize;
            Some(Program::read(
                bytes,
                tables_at + rows * size_of::<FlightTableRow>(),
            )?)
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
        })
    }
}
