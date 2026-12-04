//! Where the rocket is on the Earth: util/WorldCoordinate, and GeodeticComputationStrategy's three ways of adding a
//! displacement to the launch site (flat, spherical, WGS84 with Vincenty's direct solution) and its Coriolis
//! acceleration. Degrees convert as java.lang.Math defines toRadians and toDegrees.
use super::vector::{Vec3, is_zero};
use crate::aero::math::{clamp, hypot, mmax};
use crate::layout::{GEODETIC_FLAT, GEODETIC_SPHERICAL, GEODETIC_WGS84};
use core::f64::consts::PI;

/// WorldCoordinate.REARTH.
pub const REARTH: f64 = 6371000.0;
/// WorldCoordinate.EROT: the Earth's rotation rate (rad/s).
const EROT: f64 = 7.2921150e-5;
const DEGREES_TO_RADIANS: f64 = 0.017453292519943295;
const RADIANS_TO_DEGREES: f64 = 57.29577951308232;

fn to_radians(deg: f64) -> f64 {
    deg * DEGREES_TO_RADIANS
}

fn to_degrees(rad: f64) -> f64 {
    rad * RADIANS_TO_DEGREES
}

/// MathUtil.reducePi: into [-pi, pi] by Math.rint.
fn reduce_pi(x: f64) -> f64 {
    let d = libm::rint(x / (2.0 * PI));
    x - d * 2.0 * PI
}

/// util/WorldCoordinate: latitude and longitude kept in radians, altitude in m.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WorldCoordinate {
    pub lat: f64,
    pub lon: f64,
    pub alt: f64,
}

impl WorldCoordinate {
    /// `new WorldCoordinate(lat, lon, alt)` from degrees: the latitude clamped to the poles, the longitude reduced.
    pub fn new(lat_deg: f64, lon_deg: f64, alt: f64) -> Self {
        Self {
            lat: clamp(to_radians(lat_deg), -PI / 2.0, PI / 2.0),
            lon: reduce_pi(to_radians(lon_deg)),
            alt,
        }
    }

    pub fn latitude_deg(&self) -> f64 {
        to_degrees(self.lat)
    }

    pub fn longitude_deg(&self) -> f64 {
        to_degrees(self.lon)
    }
}

/// GeodeticComputationStrategy: how a displacement from the launch site becomes a world position.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Geodetic {
    Flat,
    Spherical,
    Wgs84,
}

impl Geodetic {
    /// The layout's GEODETIC_* code.
    pub fn from_code(code: u32) -> Option<Self> {
        match code {
            GEODETIC_FLAT => Some(Geodetic::Flat),
            GEODETIC_SPHERICAL => Some(Geodetic::Spherical),
            GEODETIC_WGS84 => Some(Geodetic::Wgs84),
            _ => None,
        }
    }

    /// addCoordinate: the launch site moved by a displacement (x east, y north, z up), in m.
    pub fn add_coordinate(self, location: WorldCoordinate, delta: Vec3) -> WorldCoordinate {
        match self {
            Geodetic::Flat => {
                const METERS_PER_DEGREE_LATITUDE: f64 = 111325.0;
                const METERS_PER_DEGREE_LONGITUDE_EQUATOR: f64 = 111050.0;
                let mut per_lon = METERS_PER_DEGREE_LONGITUDE_EQUATOR * libm::cos(location.lat);
                per_lon = mmax(per_lon, 1.0);
                let new_lat = location.latitude_deg() + delta.y / METERS_PER_DEGREE_LATITUDE;
                let new_lon = location.longitude_deg() + delta.x / per_lon;
                WorldCoordinate::new(new_lat, new_lon, location.alt + delta.z)
            }
            Geodetic::Spherical => {
                let new_alt = location.alt + delta.z;
                let d = hypot(delta.x, delta.y);
                if is_zero(d) {
                    return WorldCoordinate::new(
                        location.latitude_deg(),
                        location.longitude_deg(),
                        new_alt,
                    );
                }
                let bearing = libm::atan2(delta.x, delta.y);
                let sin_lat = libm::sin(location.lat);
                let cos_lat = libm::cos(location.lat);
                let sin_dr = libm::sin(d / REARTH);
                let cos_dr = libm::cos(d / REARTH);
                let new_lat = libm::asin(sin_lat * cos_dr + cos_lat * sin_dr * libm::cos(bearing));
                let new_lon = location.lon
                    + libm::atan2(
                        libm::sin(bearing) * sin_dr * cos_lat,
                        cos_dr - sin_lat * libm::sin(new_lat),
                    );
                WorldCoordinate::new(to_degrees(new_lat), to_degrees(new_lon), new_alt)
            }
            Geodetic::Wgs84 => {
                let new_alt = location.alt + delta.z;
                let d = hypot(delta.x, delta.y);
                if is_zero(d) {
                    return WorldCoordinate::new(
                        location.latitude_deg(),
                        location.longitude_deg(),
                        new_alt,
                    );
                }
                let bearing = libm::atan2(delta.x, delta.y);
                let (new_lat, new_lon) = direct(
                    location.lat,
                    location.lon,
                    bearing,
                    d,
                    6378137.0,
                    1.0 / 298.25722210088,
                );
                WorldCoordinate::new(to_degrees(new_lat), to_degrees(new_lon), new_alt)
            }
        }
    }

    /// getCoriolisAcceleration: none on a flat Earth.
    pub fn coriolis(self, location: &WorldCoordinate, velocity: Vec3) -> Vec3 {
        if self == Geodetic::Flat {
            return Vec3::ZERO;
        }
        let sinlat = libm::sin(location.lat);
        let coslat = libm::cos(location.lat);
        let v_n = velocity.y;
        let v_e = -velocity.x;
        let v_u = velocity.z;
        Vec3::new(
            2.0 * EROT * (v_n * sinlat - v_u * coslat),
            2.0 * EROT * (-v_e * sinlat),
            2.0 * EROT * (v_e * coslat),
        )
    }
}

/// dirct1: Vincenty's direct solution on the ellipsoid, (latitude, longitude) in radians.
fn direct(glat1: f64, glon1: f64, azimuth: f64, dist: f64, axis: f64, flat: f64) -> (f64, f64) {
    const PRECISION_LIMIT: f64 = 0.5e-13;
    const MAX_ITERATIONS: u32 = 100;
    let r = 1.0 - flat;
    let mut tu = r * libm::sin(glat1) / libm::cos(glat1);
    let sf = libm::sin(azimuth);
    let cf = libm::cos(azimuth);
    let mut back_azimuth = 0.0;
    if cf != 0.0 {
        back_azimuth = libm::atan2(tu, cf) * 2.0;
    }
    let cu = 1.0 / libm::sqrt(tu * tu + 1.0);
    let su = tu * cu;
    let sa = cu * sf;
    let c2a = -sa * sa + 1.0;
    let mut x = libm::sqrt((1.0 / r / r - 1.0) * c2a + 1.0) + 1.0;
    x = (x - 2.0) / x;
    let mut c = 1.0 - x;
    c = (x * x / 4.0 + 1.0) / c;
    let mut d = (0.375 * x * x - 1.0) * x;
    tu = dist / r / axis / c;
    let mut y = tu;
    let (mut sy, mut cy, mut cz, mut e);
    let mut iterations = 0;
    loop {
        sy = libm::sin(y);
        cy = libm::cos(y);
        cz = libm::cos(back_azimuth + y);
        e = cz * cz * 2.0 - 1.0;
        c = y;
        x = e * cy;
        y = e + e - 1.0;
        y = (((sy * sy * 4.0 - 3.0) * y * cz * d / 6.0 + x) * d / 4.0 - cz) * sy * d + tu;
        iterations += 1;
        if !((y - c).abs() > PRECISION_LIMIT && iterations < MAX_ITERATIONS) {
            break;
        }
    }
    back_azimuth = cu * cy * cf - su * sy;
    c = r * libm::sqrt(sa * sa + back_azimuth * back_azimuth);
    d = su * cy + cu * sy * cf;
    let glat2 = libm::atan2(d, c);
    c = cu * cy - su * sy * cf;
    x = libm::atan2(sy * sf, c);
    c = ((-3.0 * c2a + 4.0) * flat + 4.0) * c2a * flat / 16.0;
    d = ((e * cy * c + cz) * sy * c + y) * sa;
    let glon2 = glon1 + x - (1.0 - c) * d * flat;
    (glat2, glon2)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_site_keeps_its_degrees_through_radians() {
        let w = WorldCoordinate::new(28.61, -80.6, 10.0);
        assert!((w.latitude_deg() - 28.61).abs() < 1e-12);
        assert!((w.longitude_deg() + 80.6).abs() < 1e-12);
        assert_eq!(WorldCoordinate::new(95.0, 0.0, 0.0).lat, PI / 2.0);
        assert!((WorldCoordinate::new(0.0, 190.0, 0.0).longitude_deg() + 170.0).abs() < 1e-12);
    }

    #[test]
    fn every_strategy_moves_north_by_about_a_degree_per_111_km() {
        let site = WorldCoordinate::new(28.61, -80.6, 0.0);
        for g in [Geodetic::Flat, Geodetic::Spherical, Geodetic::Wgs84] {
            let w = g.add_coordinate(site, Vec3::new(0.0, 111_000.0, 50.0));
            assert!(
                (w.latitude_deg() - 29.61).abs() < 0.02,
                "{g:?} {}",
                w.latitude_deg()
            );
            assert!((w.longitude_deg() + 80.6).abs() < 1e-9, "{g:?}");
            assert_eq!(w.alt, 50.0);
        }
        let east = Geodetic::Spherical.add_coordinate(site, Vec3::new(1000.0, 0.0, 0.0));
        assert!(east.longitude_deg() > -80.6);
    }

    #[test]
    fn coriolis_vanishes_on_a_flat_earth_and_deflects_otherwise() {
        let site = WorldCoordinate::new(45.0, 0.0, 0.0);
        let v = Vec3::new(0.0, 100.0, 0.0);
        assert_eq!(Geodetic::Flat.coriolis(&site, v), Vec3::ZERO);
        let a = Geodetic::Spherical.coriolis(&site, v);
        assert!(a.x > 0.0 && a.y == 0.0);
        assert_eq!(Geodetic::from_code(GEODETIC_WGS84), Some(Geodetic::Wgs84));
        assert_eq!(Geodetic::from_code(99), None);
    }
}
