use std::f64::consts::PI;

use glam::{DVec3, Mat3, Vec3, vec3};

use super::atmosphere::TimeOfDay;

const STARS_BSC5_BYTES: &[u8] = include_bytes!("../../data/stars_bsc5.bin");

const EARTH_RADIUS_KM: f64 = 6378.137;
const MOON_RADIUS_KM: f64 = 1737.4;
/// Solar radius in Astronomical Units (695,700 km / 149,597,870.7 km).
const SUN_RADIUS_AU: f64 = 0.004_650_467;

/// IAU 1958 / Hipparcos J2000 Equatorial -> Galactic 3x3 orthogonal rotation matrix.
/// Rows: Galactic X (l=0°, b=0°), Galactic Y (l=90°, b=0°), Galactic Z (NGP b=+90°).
const J2000_TO_GALACTIC_ROWS: [[f64; 3]; 3] = [
    [-0.054_875_560_4, -0.873_437_090_2, -0.483_835_015_5],
    [0.494_109_427_9, -0.444_829_630_0, 0.746_982_244_5],
    [-0.867_666_149_0, -0.198_076_373_4, 0.455_983_776_2],
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CivilDateTime {
    pub year: i32,
    pub month: u8,
    pub day: u8,
    pub hour: u8,
    pub minute: u8,
    pub second: f64,
    pub utc_offset_min: i16,
}

impl CivilDateTime {
    /// Parse ISO-like string: `YYYY-MM-DDTHH:MM`, `YYYY-MM-DDTHH:MM:SS`, optionally with `Z` or `±HH:MM`.
    pub fn parse_iso(raw: &str, default_utc_offset_min: i16) -> Option<Self> {
        let s = raw.trim();
        let (date_part, rest) = s.split_once('T').or_else(|| s.split_once(' '))?;
        let mut d = date_part.split('-');
        let year: i32 = d.next()?.parse().ok()?;
        let month: u8 = d.next()?.parse().ok()?;
        let day: u8 = d.next()?.parse().ok()?;

        let (time_part, utc_offset_min) = if let Some(t) = rest.strip_suffix('Z').or_else(|| rest.strip_suffix('z')) {
            (t, 0i16)
        } else if let Some(pos) = rest.rfind(['+', '-']) {
            let (t, tz) = rest.split_at(pos);
            let sign: i16 = if tz.starts_with('-') { -1 } else { 1 };
            let tz_body = &tz[1..];
            let (tzh, tzm) = if let Some((h, m)) = tz_body.split_once(':') {
                (h.parse::<i16>().ok()?, m.parse::<i16>().ok()?)
            } else if tz_body.len() == 4 {
                (
                    tz_body[0..2].parse::<i16>().ok()?,
                    tz_body[2..4].parse::<i16>().ok()?,
                )
            } else {
                (tz_body.parse::<i16>().ok()?, 0i16)
            };
            (t, sign * (tzh * 60 + tzm))
        } else {
            (rest, default_utc_offset_min)
        };

        let mut t = time_part.split(':');
        let hour: u8 = t.next()?.parse().ok()?;
        let minute: u8 = t.next()?.parse().ok()?;
        let second: f64 = t.next().and_then(|v| v.parse().ok()).unwrap_or(0.0);
        if !(1..=12).contains(&month) || !(1..=31).contains(&day) || hour > 23 || minute > 59 {
            return None;
        }
        Some(Self {
            year,
            month,
            day,
            hour,
            minute,
            second,
            utc_offset_min,
        })
    }

    pub fn with_local_hour(self, local_hour: f64) -> Self {
        let mut total_s = local_hour * 3600.0;
        let mut day_shift = 0i32;
        while total_s < 0.0 {
            total_s += 86400.0;
            day_shift -= 1;
        }
        while total_s >= 86400.0 {
            total_s -= 86400.0;
            day_shift += 1;
        }
        let hour = (total_s / 3600.0).floor() as u8;
        let rem = total_s - f64::from(hour) * 3600.0;
        let minute = (rem / 60.0).floor() as u8;
        let second = rem - f64::from(minute) * 60.0;
        let mut dt = Self {
            hour,
            minute,
            second,
            ..self
        };
        if day_shift != 0 {
            dt = dt.add_seconds(f64::from(day_shift) * 86400.0);
        }
        dt
    }

    /// Julian Day in UTC (Meeus Ch. 7).
    pub fn julian_day_utc(self) -> f64 {
        let mut y = self.year;
        let mut m = i32::from(self.month);
        if m <= 2 {
            y -= 1;
            m += 12;
        }
        let a = (y as f64 / 100.0).floor();
        let b = 2.0 - a + (a / 4.0).floor();
        let day_frac_utc = (f64::from(self.hour) * 3600.0
            + f64::from(self.minute) * 60.0
            + self.second
            - f64::from(self.utc_offset_min) * 60.0)
            / 86400.0;
        (365.25 * (y as f64 + 4716.0)).floor()
            + (30.6001 * (m as f64 + 1.0)).floor()
            + f64::from(self.day)
            + day_frac_utc
            + b
            - 1524.5
    }

    pub fn add_seconds(self, delta_s: f64) -> Self {
        let jd_local = self.julian_day_utc() + (f64::from(self.utc_offset_min) * 60.0 + delta_s) / 86400.0;
        jd_to_civil(jd_local, self.utc_offset_min)
    }
}

fn jd_to_civil(jd_local: f64, utc_offset_min: i16) -> CivilDateTime {
    let z = (jd_local + 0.5).floor();
    let f = (jd_local + 0.5) - z;
    let a = if z < 2_299_161.0 {
        z
    } else {
        let alpha = ((z - 1_867_216.25) / 36_524.25).floor();
        z + 1.0 + alpha - (alpha / 4.0).floor()
    };
    let b = a + 1524.0;
    let c = ((b - 122.1) / 365.25).floor();
    let d = (365.25 * c).floor();
    let e = ((b - d) / 30.6001).floor();

    let day_f = b - d - (30.6001 * e).floor() + f;
    let day = day_f.floor() as u8;
    let month = if e < 14.0 { (e - 1.0) as u8 } else { (e - 13.0) as u8 };
    let year = if month > 2 { (c - 4716.0) as i32 } else { (c - 4715.0) as i32 };

    let secs = (day_f - day_f.floor()) * 86400.0;
    let hour = (secs / 3600.0).floor().clamp(0.0, 23.0) as u8;
    let rem = secs - f64::from(hour) * 3600.0;
    let minute = (rem / 60.0).floor().clamp(0.0, 59.0) as u8;
    let second = (rem - f64::from(minute) * 60.0).clamp(0.0, 59.9999);
    CivilDateTime {
        year,
        month,
        day,
        hour,
        minute,
        second,
        utc_offset_min,
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ObserverLocation {
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    pub altitude_m: f64,
    /// Clockwise compass azimuth (from North) of world `+Z` axis.
    pub north_yaw_deg: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct PlanetState {
    pub name: &'static str,
    pub dir_j2000: Vec3,
    pub world_dir: Vec3,
    pub magnitude: f32,
    pub color: Vec3,
}

#[derive(Clone, Copy, Debug)]
pub struct CelestialState {
    pub jd_utc: f64,
    pub sun_dir: Vec3,
    pub sun_angular_radius_rad: f32,
    pub moon_dir: Vec3,
    pub moon_angular_radius_rad: f32,
    pub moon_right: Vec3,
    pub moon_up: Vec3,
    pub moon_phase_angle_rad: f32,
    pub moon_phase_fraction: f32,
    /// Realistic opposition-surge luminance factor (Full Moon = 1.0, Quarter ≈ 0.09, New = 0.0).
    pub moon_illumination_factor: f32,
    pub j2000_to_world: Mat3,
    pub world_to_galactic: Mat3,
    pub planets: [PlanetState; 5],
}

#[derive(Clone, Copy, Debug)]
pub struct CatalogStar {
    pub dir_j2000: Vec3,
    pub magnitude: f32,
    pub color: Vec3,
    pub seed: f32,
}

fn wrap_deg(deg: f64) -> f64 {
    deg.rem_euclid(360.0)
}

fn gmst_rad(jd_utc: f64) -> f64 {
    let d = jd_utc - 2_451_545.0;
    let t = d / 36_525.0;
    let gmst_deg = wrap_deg(
        280.460_618_37 + 360.985_647_366_29 * d + 0.000_387_933 * t * t - t * t * t / 38_710_000.0,
    );
    gmst_deg.to_radians()
}

fn mean_obliquity_rad(t: f64) -> f64 {
    (23.439_291_1 - 0.013_004_167 * t - 1.638_9e-7 * t * t + 5.036e-7 * t * t * t).to_radians()
}

fn ecliptic_to_equatorial(v: DVec3, eps: f64) -> DVec3 {
    let ce = eps.cos();
    let se = eps.sin();
    DVec3::new(v.x, v.y * ce - v.z * se, v.y * se + v.z * ce)
}

fn dmat3_mul_vec(rows: [[f64; 3]; 3], v: DVec3) -> DVec3 {
    DVec3::new(
        rows[0][0] * v.x + rows[0][1] * v.y + rows[0][2] * v.z,
        rows[1][0] * v.x + rows[1][1] * v.y + rows[1][2] * v.z,
        rows[2][0] * v.x + rows[2][1] * v.y + rows[2][2] * v.z,
    )
}

/// Build the exact right-handed proper rotation matrix (`det = +1`) from J2000 equatorial
/// Cartesian coordinates `(cos dec cos ra, cos dec sin ra, sin dec)` to engine world space
/// (`+Y` Zenith, `+Z` forward, `+X` left, `Mat4::look_at_rh`).
pub fn j2000_to_world_rows(lat_rad: f64, lst_rad: f64, north_yaw_rad: f64) -> [[f64; 3]; 3] {
    let (sl, cl) = lat_rad.sin_cos();
    let (sh, ch) = lst_rad.sin_cos();
    let (st, ct) = north_yaw_rad.sin_cos();

    // Local ENU basis expressed in world coordinates:
    // North = (sin(theta), 0, cos(theta))
    // East  = North x Up = (-cos(theta), 0, sin(theta))
    // Up    = (0, 1, 0)
    let e_w = DVec3::new(-ct, 0.0, st);
    let n_w = DVec3::new(st, 0.0, ct);
    let u_w = DVec3::Y;

    // Rows of J2000 -> ENU:
    let east_eq = DVec3::new(-sh, ch, 0.0);
    let north_eq = DVec3::new(-sl * ch, -sl * sh, cl);
    let up_eq = DVec3::new(cl * ch, cl * sh, sl);

    // world = (east_eq · u_eq) * e_w + (north_eq · u_eq) * n_w + (up_eq · u_eq) * u_w
    let row_x = e_w.x * east_eq + n_w.x * north_eq + u_w.x * up_eq;
    let row_y = e_w.y * east_eq + n_w.y * north_eq + u_w.y * up_eq;
    let row_z = e_w.z * east_eq + n_w.z * north_eq + u_w.z * up_eq;

    [
        [row_x.x, row_x.y, row_x.z],
        [row_y.x, row_y.y, row_y.z],
        [row_z.x, row_z.y, row_z.z],
    ]
}

fn rows_to_glam_mat3(rows: [[f64; 3]; 3]) -> Mat3 {
    Mat3::from_cols(
        vec3(rows[0][0] as f32, rows[1][0] as f32, rows[2][0] as f32),
        vec3(rows[0][1] as f32, rows[1][1] as f32, rows[2][1] as f32),
        vec3(rows[0][2] as f32, rows[1][2] as f32, rows[2][2] as f32),
    )
}

fn mul_rows(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    out
}

fn transpose_rows(m: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    [
        [m[0][0], m[1][0], m[2][0]],
        [m[0][1], m[1][1], m[2][1]],
        [m[0][2], m[1][2], m[2][2]],
    ]
}

/// Meeus Ch. 25 solar ephemeris (< 0.01° accuracy).
/// Returns `(j2000_unit_dir, earth_sun_distance_au)`.
fn sun_j2000(jd_utc: f64) -> (DVec3, f64) {
    let t = (jd_utc - 2_451_545.0) / 36_525.0;
    let l0 = wrap_deg(280.466_46 + 36_000.769_83 * t + 0.000_303_2 * t * t);
    let m_deg = wrap_deg(357.529_11 + 35_999.050_29 * t - 0.000_153_7 * t * t);
    let m = m_deg.to_radians();
    let e = 0.016_708_634 - 0.000_042_037 * t - 0.000_000_126_7 * t * t;

    let c = (1.914_602 - 0.004_817 * t - 0.000_014 * t * t) * m.sin()
        + (0.019_993 - 0.000_101 * t) * (2.0 * m).sin()
        + 0.000_289 * (3.0 * m).sin();
    let true_lon = l0 + c;
    let true_anom = (m_deg + c).to_radians();
    let r_au = (1.000_001_018 * (1.0 - e * e)) / (1.0 + e * true_anom.cos());

    let omega = (125.04 - 1934.136 * t).to_radians();
    let app_lon = (true_lon - 0.005_69 - 0.004_78 * omega.sin()).to_radians();
    let eps = mean_obliquity_rad(t) + (0.002_56 * omega.cos()).to_radians();

    let dir = DVec3::new(app_lon.cos(), app_lon.sin() * eps.cos(), app_lon.sin() * eps.sin()).normalize();
    (dir, r_au)
}

/// Meeus Ch. 47 lunar ephemeris (principal periodic terms) + topocentric parallax correction.
/// Returns `(topocentric_j2000_unit_dir, topocentric_dist_km, geocentric_j2000_unit_dir)`.
fn moon_topocentric_j2000(jd_utc: f64, lat_rad: f64, lst_rad: f64, alt_m: f64) -> (DVec3, f64, DVec3) {
    let t = (jd_utc - 2_451_545.0) / 36_525.0;
    let t2 = t * t;
    let t3 = t2 * t;
    let t4 = t3 * t;

    let lp = wrap_deg(218.316_447_7 + 481_267.881_234_21 * t - 0.001_578_6 * t2 + t3 / 538_841.0 - t4 / 65_194_000.0);
    let d = wrap_deg(297.850_192_1 + 445_267.111_403_4 * t - 0.001_881_9 * t2 + t3 / 545_868.0 - t4 / 113_065_000.0).to_radians();
    let m = wrap_deg(357.529_109_2 + 35_999.050_290_9 * t - 0.000_153_6 * t2 + t3 / 24_490_000.0).to_radians();
    let mp = wrap_deg(134.963_396_4 + 477_198.867_505_5 * t + 0.008_741_4 * t2 + t3 / 69_699.0 - t4 / 14_712_000.0).to_radians();
    let f = wrap_deg(93.272_095_0 + 483_202.017_523_3 * t - 0.003_653_9 * t2 - t3 / 3_526_000.0 + t4 / 863_310_000.0).to_radians();

    let e = 1.0 - 0.002_516 * t - 0.000_007_4 * t2;

    // Principal longitude terms (in 1e-6 deg)
    let sum_l = 6_288_774.0 * mp.sin()
        + 1_274_027.0 * (2.0 * d - mp).sin()
        + 658_314.0 * (2.0 * d).sin()
        + 213_618.0 * (2.0 * mp).sin()
        - 185_116.0 * e * m.sin()
        - 114_332.0 * (2.0 * f).sin()
        + 58_793.0 * (2.0 * d - 2.0 * mp).sin()
        + 57_066.0 * e * (2.0 * d - m - mp).sin()
        + 53_322.0 * (2.0 * d + mp).sin()
        + 45_758.0 * e * (2.0 * d - m).sin()
        - 40_923.0 * e * (m - mp).sin()
        - 34_720.0 * d.sin()
        - 30_383.0 * e * (m + mp).sin()
        + 15_327.0 * (2.0 * d - 2.0 * f).sin()
        - 12_528.0 * (mp + 2.0 * f).sin()
        + 10_980.0 * (mp - 2.0 * f).sin()
        + 10_675.0 * (4.0 * d - mp).sin()
        + 10_034.0 * (3.0 * mp).sin()
        + 8_548.0 * (4.0 * d - 2.0 * mp).sin()
        - 7_888.0 * e * (2.0 * d + m - mp).sin()
        - 6_766.0 * e * (2.0 * d + m).sin()
        - 5_163.0 * (d - mp).sin()
        + 4_987.0 * e * (d + m).sin()
        + 4_036.0 * e * (2.0 * d - m + mp).sin();

    // Principal latitude terms (in 1e-6 deg)
    let sum_b = 5_128_122.0 * f.sin()
        + 280_602.0 * (mp + f).sin()
        + 277_693.0 * (mp - f).sin()
        + 173_237.0 * (2.0 * d - f).sin()
        + 55_413.0 * (2.0 * d - mp + f).sin()
        + 46_271.0 * (2.0 * d - mp - f).sin()
        + 32_573.0 * (2.0 * d + f).sin()
        + 17_198.0 * (2.0 * mp + f).sin()
        + 9_266.0 * (2.0 * d + mp - f).sin()
        + 8_822.0 * (2.0 * mp - f).sin()
        + 8_216.0 * e * (2.0 * d - m - f).sin()
        + 4_324.0 * (2.0 * d - 2.0 * mp - f).sin()
        + 4_200.0 * (2.0 * d + mp + f).sin();

    // Principal distance terms (in km)
    let sum_r = -20_905.355 * mp.cos()
        - 3_699.111 * (2.0 * d - mp).cos()
        - 2_955.968 * (2.0 * d).cos()
        - 569.925 * (2.0 * mp).cos()
        + 48.888 * e * m.cos()
        - 3.149 * (2.0 * f).cos()
        + 246.158 * (2.0 * d - 2.0 * mp).cos()
        - 152.138 * e * (2.0 * d - m - mp).cos()
        - 170.733 * (2.0 * d + mp).cos()
        - 204.586 * e * (2.0 * d - m).cos()
        - 129.620 * e * (m - mp).cos()
        + 108.743 * d.cos()
        + 104.755 * e * (m + mp).cos()
        + 79.661 * (mp - 2.0 * f).cos();

    let lon = (lp + sum_l * 1e-6).to_radians();
    let lat = (sum_b * 1e-6).to_radians();
    let dist_km = 385_000.56 + sum_r;

    let ecl = DVec3::new(lat.cos() * lon.cos(), lat.cos() * lon.sin(), lat.sin()) * dist_km;
    let eps = mean_obliquity_rad(t);
    let geo_eq = ecliptic_to_equatorial(ecl, eps);
    let geo_unit = geo_eq.normalize();

    // Topocentric parallax correction (up to ~1° near horizon!)
    let r_obs_km = EARTH_RADIUS_KM + alt_m * 1e-3;
    let obs_eq = DVec3::new(
        r_obs_km * lat_rad.cos() * lst_rad.cos(),
        r_obs_km * lat_rad.cos() * lst_rad.sin(),
        r_obs_km * lat_rad.sin(),
    );
    let topo_eq = geo_eq - obs_eq;
    let topo_dist = topo_eq.length();
    (topo_eq / topo_dist, topo_dist, geo_unit)
}

#[derive(Clone, Copy)]
struct PlanetElements {
    name: &'static str,
    a: f64,
    da: f64,
    e: f64,
    de: f64,
    inc: f64,
    dinc: f64,
    ml: f64,
    dml: f64,
    wbar: f64,
    dwbar: f64,
    omega: f64,
    domega: f64,
    v0: f64,
    color: [f32; 3],
}

// JPL Standish J2000 Keplerian elements (valid 1800-2050 AD)
const EARTH_ELEM: PlanetElements = PlanetElements {
    name: "Earth",
    a: 1.000_002_61,
    da: 0.000_005_62,
    e: 0.016_711_23,
    de: -0.000_043_92,
    inc: -0.000_015_31,
    dinc: -0.012_946_68,
    ml: 100.464_571_66,
    dml: 35_999.372_449_81,
    wbar: 102.937_681_93,
    dwbar: 0.323_273_64,
    omega: 0.0,
    domega: 0.0,
    v0: 0.0,
    color: [1.0, 1.0, 1.0],
};

const NAKED_EYE_PLANETS: [PlanetElements; 5] = [
    PlanetElements {
        name: "Mercury",
        a: 0.387_099_27,
        da: 0.000_000_37,
        e: 0.205_635_93,
        de: 0.000_019_06,
        inc: 7.004_979_02,
        dinc: -0.005_947_49,
        ml: 252.250_323_50,
        dml: 149_472.674_111_75,
        wbar: 77.457_796_28,
        dwbar: 0.160_476_89,
        omega: 48.330_765_93,
        domega: -0.125_340_81,
        v0: -0.42,
        color: [0.92, 0.89, 0.84],
    },
    PlanetElements {
        name: "Venus",
        a: 0.723_335_66,
        da: 0.000_003_90,
        e: 0.006_776_72,
        de: -0.000_041_07,
        inc: 3.394_676_05,
        dinc: -0.000_788_90,
        ml: 181.979_099_50,
        dml: 58_517.815_387_29,
        wbar: 131.602_467_18,
        dwbar: 0.002_683_29,
        omega: 76.679_842_55,
        domega: -0.277_694_18,
        v0: -4.40,
        color: [1.00, 0.96, 0.86],
    },
    PlanetElements {
        name: "Mars",
        a: 1.523_710_34,
        da: 0.000_018_47,
        e: 0.093_394_10,
        de: 0.000_078_82,
        inc: 1.849_691_42,
        dinc: -0.008_131_31,
        ml: -4.553_432_05,
        dml: 19_140.302_684_99,
        wbar: -23.943_629_59,
        dwbar: 0.444_410_88,
        omega: 49.559_538_91,
        domega: -0.292_573_43,
        v0: -1.52,
        color: [1.00, 0.64, 0.40],
    },
    PlanetElements {
        name: "Jupiter",
        a: 5.202_887_00,
        da: -0.000_116_07,
        e: 0.048_386_24,
        de: -0.000_132_53,
        inc: 1.304_396_95,
        dinc: -0.001_837_14,
        ml: 34.396_440_51,
        dml: 3_034.746_127_75,
        wbar: 14.728_479_83,
        dwbar: 0.212_526_68,
        omega: 100.473_909_09,
        domega: 0.204_691_06,
        v0: -9.40,
        color: [1.00, 0.95, 0.84],
    },
    PlanetElements {
        name: "Saturn",
        a: 9.536_675_94,
        da: -0.001_250_60,
        e: 0.053_861_79,
        de: -0.000_509_91,
        inc: 2.485_991_87,
        dinc: 0.001_936_09,
        ml: 49.954_244_23,
        dml: 1_222.493_622_01,
        wbar: 92.598_878_31,
        dwbar: -0.418_972_16,
        omega: 113.662_424_48,
        domega: -0.288_677_94,
        v0: -8.88,
        color: [1.00, 0.91, 0.70],
    },
];

fn heliocentric_ecliptic(el: &PlanetElements, t: f64) -> DVec3 {
    let a = el.a + el.da * t;
    let e = el.e + el.de * t;
    let inc = (el.inc + el.dinc * t).to_radians();
    let ml = el.ml + el.dml * t;
    let wbar = el.wbar + el.dwbar * t;
    let omega = (el.omega + el.domega * t).to_radians();
    let arg_peri = (wbar - (el.omega + el.domega * t)).to_radians();

    let m = wrap_deg(ml - wbar).to_radians();
    let mut eccentric = m + e * m.sin();
    for _ in 0..6 {
        let f = eccentric - e * eccentric.sin() - m;
        let fp = 1.0 - e * eccentric.cos();
        eccentric -= f / fp;
    }
    let xp = a * (eccentric.cos() - e);
    let yp = a * (1.0 - e * e).sqrt() * eccentric.sin();

    let (cw, sw) = arg_peri.cos_sin_pair();
    let (co, so) = omega.cos_sin_pair();
    let (ci, si) = inc.cos_sin_pair();

    let x = (cw * co - sw * so * ci) * xp + (-sw * co - cw * so * ci) * yp;
    let y = (cw * so + sw * co * ci) * xp + (-sw * so + cw * co * ci) * yp;
    let z = (sw * si) * xp + (cw * si) * yp;
    DVec3::new(x, y, z)
}

trait CosSinPair {
    fn cos_sin_pair(self) -> (f64, f64);
}
impl CosSinPair for f64 {
    fn cos_sin_pair(self) -> (f64, f64) {
        let (s, c) = self.sin_cos();
        (c, s)
    }
}

fn compute_planets(jd_utc: f64, j2000_rows: [[f64; 3]; 3]) -> [PlanetState; 5] {
    let t = (jd_utc - 2_451_545.0) / 36_525.0;
    let eps = mean_obliquity_rad(t);
    let earth_ecl = heliocentric_ecliptic(&EARTH_ELEM, t);

    let mut out = [PlanetState {
        name: "",
        dir_j2000: Vec3::Z,
        world_dir: Vec3::Z,
        magnitude: 5.0,
        color: Vec3::ONE,
    }; 5];

    for (idx, el) in NAKED_EYE_PLANETS.iter().enumerate() {
        let p_ecl = heliocentric_ecliptic(el, t);
        let geo_ecl = p_ecl - earth_ecl;
        let r = p_ecl.length().max(1e-6);
        let delta = geo_ecl.length().max(1e-6);
        let cos_phase = ((-p_ecl).dot(-geo_ecl) / (r * delta)).clamp(-1.0, 1.0);
        let phase_deg = cos_phase.acos().to_degrees();

        let phase_mag = match idx {
            0 => 0.0380 * phase_deg - 0.000_273 * phase_deg * phase_deg + 2.0e-6 * phase_deg.powi(3),
            1 => 0.000_9 * phase_deg + 0.000_239 * phase_deg * phase_deg - 6.5e-7 * phase_deg.powi(3),
            2 => 0.016 * phase_deg,
            3 => 0.005 * phase_deg,
            4 => 0.044 * phase_deg - 0.40, // Saturn rings wide open in 2000
            _ => 0.0,
        };
        let mag = (el.v0 + 5.0 * (r * delta).log10() + phase_mag) as f32;

        let dir_eq = ecliptic_to_equatorial(geo_ecl, eps).normalize();
        let dir_w = dmat3_mul_vec(j2000_rows, dir_eq).normalize();
        out[idx] = PlanetState {
            name: el.name,
            dir_j2000: vec3(dir_eq.x as f32, dir_eq.y as f32, dir_eq.z as f32),
            world_dir: vec3(dir_w.x as f32, dir_w.y as f32, dir_w.z as f32),
            magnitude: mag,
            color: Vec3::from_array(el.color),
        };
    }
    out
}

pub fn compute_celestial_state(dt: CivilDateTime, loc: ObserverLocation) -> CelestialState {
    let jd_utc = dt.julian_day_utc();
    let lat_rad = loc.latitude_deg.to_radians();
    let lon_rad = loc.longitude_deg.to_radians();
    let lst_rad = gmst_rad(jd_utc) + lon_rad;
    let north_yaw_rad = f64::from(loc.north_yaw_deg).to_radians();

    let j2000_rows = j2000_to_world_rows(lat_rad, lst_rad, north_yaw_rad);
    let world_to_j2000 = transpose_rows(j2000_rows);
    let world_to_gal_rows = mul_rows(J2000_TO_GALACTIC_ROWS, world_to_j2000);

    let (sun_eq, r_au) = sun_j2000(jd_utc);
    let sun_w = dmat3_mul_vec(j2000_rows, sun_eq).normalize();
    let sun_angular_radius_rad = (SUN_RADIUS_AU / r_au).clamp(0.0, 0.1).asin() as f32;

    let (moon_eq, moon_dist_km, moon_geo_eq) =
        moon_topocentric_j2000(jd_utc, lat_rad, lst_rad, loc.altitude_m);
    let moon_w = dmat3_mul_vec(j2000_rows, moon_eq).normalize();
    let moon_angular_radius_rad = (MOON_RADIUS_KM / moon_dist_km).clamp(0.0, 0.1).asin() as f32;

    // Exact phase angle: selenocentric angle between Sun and Earth (180° - elongation)
    let cos_elong = sun_eq.dot(moon_geo_eq).clamp(-1.0, 1.0);
    let elong = cos_elong.acos();
    let phase_angle_rad = (PI - elong).clamp(0.0, PI);
    let phase_deg = phase_angle_rad.to_degrees();
    let moon_phase_fraction = (0.5 * (1.0 + phase_angle_rad.cos())).clamp(0.0, 1.0) as f32;
    // Allen / Krisciunas-Schaefer lunar opposition surge magnitude curve:
    // Full moon (0°) = 1.0, Quarter (90°) ≈ 0.088, Crescent (135°) ≈ 0.012, New (180°) = 0.0
    let moon_illumination_factor = if phase_deg >= 176.0 {
        0.0
    } else {
        let delta_mag = 0.026 * phase_deg + 4.0e-9 * phase_deg.powi(4);
        10.0_f64.powf(-0.4 * delta_mag).clamp(0.0, 1.0) as f32
    };

    // Orient lunar disk using the true Lunar North Pole (close to ecliptic North Pole, IAU J2000:
    // RA ≈ 270.0°, Dec ≈ +66.54°). Project orthogonal to moon_w so maria rotate with latitude
    // and invert naturally in the Southern Hemisphere!
    let t = (jd_utc - 2_451_545.0) / 36_525.0;
    let eps = mean_obliquity_rad(t);
    let lunar_north_eq = DVec3::new(0.0, -eps.sin(), eps.cos()).normalize();
    let lunar_north_w = dmat3_mul_vec(j2000_rows, lunar_north_eq);
    let moon_up_d = (lunar_north_w - moon_w * lunar_north_w.dot(moon_w)).normalize_or_zero();
    let moon_up_d = if moon_up_d.length_squared() < 1e-6 {
        DVec3::Y
    } else {
        moon_up_d
    };
    // Facing the Moon along +moon_w with up = moon_up_d, viewer's Right is moon_w x moon_up_d!
    // Check: facing North (+Z) with Up (+Y): (+Z) x (+Y) = (-1, 0, 0) = East = viewer's Right!
    let moon_right_d = moon_w.cross(moon_up_d).normalize();

    let planets = compute_planets(jd_utc, j2000_rows);

    CelestialState {
        jd_utc,
        sun_dir: vec3(sun_w.x as f32, sun_w.y as f32, sun_w.z as f32),
        sun_angular_radius_rad,
        moon_dir: vec3(moon_w.x as f32, moon_w.y as f32, moon_w.z as f32),
        moon_angular_radius_rad,
        moon_right: vec3(moon_right_d.x as f32, moon_right_d.y as f32, moon_right_d.z as f32),
        moon_up: vec3(moon_up_d.x as f32, moon_up_d.y as f32, moon_up_d.z as f32),
        moon_phase_angle_rad: phase_angle_rad as f32,
        moon_phase_fraction,
        moon_illumination_factor,
        j2000_to_world: rows_to_glam_mat3(j2000_rows),
        world_to_galactic: rows_to_glam_mat3(world_to_gal_rows),
        planets,
    }
}

pub const HORIZON_BINS: usize = 72;

/// 360-degree opaque distant mountain/horizon ridge silhouette (in degrees) per 5° world-azimuth bin.
#[derive(Clone, Debug)]
pub struct HorizonProfile {
    bins_deg: [f32; HORIZON_BINS],
}

impl HorizonProfile {
    pub fn flat() -> Self {
        Self {
            bins_deg: [0.0; HORIZON_BINS],
        }
    }

    pub fn from_bins(raw_bins: [f32; HORIZON_BINS]) -> Self {
        let mut dilated = [0.0_f32; HORIZON_BINS];
        for i in 0..HORIZON_BINS {
            let prev = raw_bins[(i + HORIZON_BINS - 1) % HORIZON_BINS];
            let curr = raw_bins[i];
            let next = raw_bins[(i + 1) % HORIZON_BINS];
            dilated[i] = prev.max(curr).max(next).max(0.0);
        }
        Self { bins_deg: dilated }
    }

    /// Circularly interpolated horizon elevation (degrees) for a world azimuth `atan2(dir.x, dir.z)`.
    pub fn elevation_deg_at(&self, azimuth_rad: f32) -> f32 {
        let az = azimuth_rad.rem_euclid(std::f32::consts::TAU);
        let fbin = (az / std::f32::consts::TAU) * (HORIZON_BINS as f32);
        let b0 = (fbin.floor() as usize) % HORIZON_BINS;
        let b1 = (b0 + 1) % HORIZON_BINS;
        let t = fbin - fbin.floor();
        self.bins_deg[b0] + (self.bins_deg[b1] - self.bins_deg[b0]) * t
    }

    pub fn max_elevation_deg(&self) -> f32 {
        self.bins_deg.iter().copied().fold(0.0_f32, f32::max)
    }
}

/// Resolve a test `TimeOfDay` preset into an exact local clock hour on the rally's real 2000 date
/// & latitude (finding actual solar noon, sunrise, sunset, twilight, and astronomical night),
/// lifting Dawn / GoldenHour cleanly above the stage's real 360° distant mountain ridge when present.
pub fn resolve_preset_datetime(
    base: CivilDateTime,
    loc: ObserverLocation,
    preset: TimeOfDay,
    horizon: Option<&HorizonProfile>,
) -> CivilDateTime {
    if preset == TimeOfDay::Auto {
        return base;
    }

    let lat_rad = loc.latitude_deg.to_radians();
    let lon_rad = loc.longitude_deg.to_radians();
    let north_yaw_rad = f64::from(loc.north_yaw_deg).to_radians();

    // Approximate solar noon in local hours from longitude and UTC offset
    let noon_est = 12.0 + f64::from(base.utc_offset_min) / 60.0 - loc.longitude_deg / 15.0;
    let sun_world_at = |local_h: f64| -> Vec3 {
        let dt = base.with_local_hour(local_h);
        let jd = dt.julian_day_utc();
        let (sun_eq, _) = sun_j2000(jd);
        let lst = gmst_rad(jd) + lon_rad;
        let rows = j2000_to_world_rows(lat_rad, lst, north_yaw_rad);
        let w = dmat3_mul_vec(rows, sun_eq).normalize();
        vec3(w.x as f32, w.y as f32, w.z as f32)
    };
    let sun_elev_at = |local_h: f64| -> f64 {
        let dt = base.with_local_hour(local_h);
        let jd = dt.julian_day_utc();
        let (sun_eq, _) = sun_j2000(jd);
        let lst = gmst_rad(jd) + lon_rad;
        let up = lat_rad.cos() * lst.cos() * sun_eq.x
            + lat_rad.cos() * lst.sin() * sun_eq.y
            + lat_rad.sin() * sun_eq.z;
        up.clamp(-1.0, 1.0).asin().to_degrees()
    };

    // Refine true solar noon within ±1.0 h
    let mut solar_noon = noon_est;
    let mut best_elev = -90.0_f64;
    for i in -24..=24 {
        let h = noon_est + f64::from(i) * (1.0 / 24.0);
        let e = sun_elev_at(h);
        if e > best_elev {
            best_elev = e;
            solar_noon = h;
        }
    }

    // Find target elevation on morning (before noon) or evening (after noon) side via bisection
    let find_hour = |target_deg: f64, evening: bool| -> f64 {
        let mut lo = if evening { solar_noon } else { solar_noon - 11.5 };
        let mut hi = if evening { solar_noon + 11.5 } else { solar_noon };
        let e_lo = sun_elev_at(lo);
        let e_hi = sun_elev_at(hi);
        if !evening && (target_deg <= e_lo || target_deg >= e_hi) {
            return if target_deg <= e_lo { lo } else { hi };
        }
        if evening && (target_deg >= e_lo || target_deg <= e_hi) {
            return if target_deg >= e_lo { lo } else { hi };
        }
        for _ in 0..16 {
            let mid = 0.5 * (lo + hi);
            let e_mid = sun_elev_at(mid);
            if evening {
                if e_mid > target_deg {
                    lo = mid;
                } else {
                    hi = mid;
                }
            } else if e_mid < target_deg {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    };

    // Fixed-point solve for a low sun cleanly above the actual local mountain ridge at its azimuth.
    let find_above_horizon =
        |margin_deg: f64, min_deg: f64, max_frac_noon: f64, max_deg: f64, evening: bool| -> f64 {
            let cap_deg = (best_elev * max_frac_noon).min(max_deg);
            let Some(hp) = horizon else {
                return find_hour(min_deg.min(cap_deg), evening);
            };
            let mut target = (min_deg + 1.0).min(cap_deg);
            for _ in 0..4 {
                let h = find_hour(target, evening);
                let sun_w = sun_world_at(h);
                let az = sun_w.x.atan2(sun_w.z);
                let ridge = f64::from(hp.elevation_deg_at(az)).max(0.0);
                target = (ridge + margin_deg).max(min_deg).min(cap_deg);
            }
            find_hour(target, evening)
        };

    let ridge_cap = horizon.map_or(0.0_f64, |hp| f64::from(hp.max_elevation_deg()));
    let target_h = match preset {
        TimeOfDay::Auto => return base,
        TimeOfDay::Dawn => find_above_horizon(3.0, 4.5, 0.60, 16.0, false),
        TimeOfDay::Morning => {
            let low = (ridge_cap + 6.0).max(8.0).min(best_elev * 0.85);
            find_hour((best_elev * 0.58).clamp(low, 36.0), false)
        }
        TimeOfDay::Midday => solar_noon,
        TimeOfDay::Afternoon => {
            let low = (ridge_cap + 6.0).max(8.0).min(best_elev * 0.85);
            find_hour((best_elev * 0.52).clamp(low, 34.0), true)
        }
        TimeOfDay::GoldenHour => find_above_horizon(3.2, 4.5, 0.65, 18.0, true),
        TimeOfDay::Twilight => find_hour(-6.5, true),
        TimeOfDay::Night => {
            // Deep astronomical night (around local solar midnight / ~22:30-23:30)
            let astro = find_hour(-18.5, true);
            (astro + 0.75).min(solar_noon + 11.5)
        }
    };
    base.with_local_hour(target_h)
}

/// Convert stellar B-V color index to natural linear RGB tint (Ballesteros 2012 temperature
/// approximation, softly desaturated for realistic human night vision).
fn bv_to_linear_rgb(bv: f32) -> Vec3 {
    let bv = bv.clamp(-0.4, 2.0);
    let temp = 4600.0 * (1.0 / (0.92 * bv + 1.7) + 1.0 / (0.92 * bv + 0.62));
    // Tanner Helland blackbody approximation -> sRGB -> linear
    let t = (temp / 100.0).clamp(15.0, 400.0);
    let r = if t <= 66.0 {
        1.0
    } else {
        (1.292936 * (t - 60.0).powf(-0.1332047592)).clamp(0.0, 1.0)
    };
    let g = if t <= 66.0 {
        (0.3900815788 * t.ln() - 0.6318414438).clamp(0.0, 1.0)
    } else {
        (1.129891 * (t - 60.0).powf(-0.0755148492)).clamp(0.0, 1.0)
    };
    let b = if t >= 66.0 {
        1.0
    } else if t <= 19.0 {
        0.0
    } else {
        (0.5432067891 * (t - 10.0).ln() - 1.1962540891).clamp(0.0, 1.0)
    };
    // Subtle saturation attenuation so stars look astronomical rather than neon
    let raw = vec3(
        crate::gfx::color_space::srgb_to_linear_f32(r),
        crate::gfx::color_space::srgb_to_linear_f32(g),
        crate::gfx::color_space::srgb_to_linear_f32(b),
    );
    let luma = raw.dot(vec3(0.2126, 0.7152, 0.0722));
    raw.lerp(Vec3::splat(luma), 0.28).clamp(Vec3::splat(0.15), Vec3::ONE)
}

/// Load the embedded Yale Bright Star Catalog (BSC5, V <= 6.5).
pub fn load_star_catalog() -> Vec<CatalogStar> {
    if STARS_BSC5_BYTES.len() < 8 || &STARS_BSC5_BYTES[0..4] != b"STR1" {
        return Vec::new();
    }
    let count = u32::from_le_bytes([
        STARS_BSC5_BYTES[4],
        STARS_BSC5_BYTES[5],
        STARS_BSC5_BYTES[6],
        STARS_BSC5_BYTES[7],
    ]) as usize;
    let payload = &STARS_BSC5_BYTES[8..];
    let avail = (payload.len() / 12).min(count).min(15_000);
    let mut stars = Vec::with_capacity(avail);
    for i in 0..avail {
        let base = i * 12;
        let ix = i16::from_le_bytes([payload[base], payload[base + 1]]);
        let iy = i16::from_le_bytes([payload[base + 2], payload[base + 3]]);
        let iz = i16::from_le_bytes([payload[base + 4], payload[base + 5]]);
        let imag = i16::from_le_bytes([payload[base + 6], payload[base + 7]]);
        let ibv = i16::from_le_bytes([payload[base + 8], payload[base + 9]]);
        let dir = vec3(
            f32::from(ix) / 32767.0,
            f32::from(iy) / 32767.0,
            f32::from(iz) / 32767.0,
        )
        .normalize_or_zero();
        if dir.length_squared() < 0.5 {
            continue;
        }
        let mag = f32::from(imag) * 0.01;
        let bv = f32::from(ibv) * 0.01;
        let seed = ((i as f32) * 0.618_033_99).fract();
        stars.push(CatalogStar {
            dir_j2000: dir,
            magnitude: mag,
            color: bv_to_linear_rgb(bv),
            seed,
        });
    }
    stars
}

#[cfg(test)]
mod tests {
    use super::*;

    fn eq_dir(ra_deg: f64, dec_deg: f64) -> Vec3 {
        let ra = ra_deg.to_radians();
        let dec = dec_deg.to_radians();
        vec3(
            (dec.cos() * ra.cos()) as f32,
            (dec.cos() * ra.sin()) as f32,
            dec.sin() as f32,
        )
    }

    #[test]
    fn polaris_and_southern_cross_match_hemispheres() {
        let finland = ObserverLocation {
            latitude_deg: 62.24,
            longitude_deg: 25.75,
            altitude_m: 150.0,
            north_yaw_deg: 0.0,
        };
        let australia = ObserverLocation {
            latitude_deg: -31.95,
            longitude_deg: 115.86,
            altitude_m: 20.0,
            north_yaw_deg: 0.0,
        };
        let dt = CivilDateTime {
            year: 2000,
            month: 8,
            day: 19,
            hour: 23,
            minute: 0,
            second: 0.0,
            utc_offset_min: 180,
        };
        let st_fin = compute_celestial_state(dt, finland);
        let st_aus = compute_celestial_state(dt, australia);

        let polaris = eq_dir(37.954, 89.264);
        let p_fin = st_fin.j2000_to_world * polaris;
        let p_aus = st_aus.j2000_to_world * polaris;
        let alt_fin = p_fin.y.asin().to_degrees();
        assert!(
            (alt_fin - 62.24).abs() < 1.2,
            "Polaris altitude in Finland should be ~62.2°, got {alt_fin:.2}°"
        );
        assert!(p_fin.z > 0.3, "Polaris should be due North (+Z when yaw=0)");
        assert!(p_aus.y < -0.4, "Polaris must be below horizon in Australia");

        let acrux = eq_dir(186.650, -63.099);
        let a_fin = st_fin.j2000_to_world * acrux;
        let a_aus = st_aus.j2000_to_world * acrux;
        assert!(a_fin.y < -0.3, "Southern Cross must be invisible in Finland");
        assert!(a_aus.y > 0.0, "Southern Cross must be circumpolar/visible in Australia");
    }

    #[test]
    fn orion_chirality_is_not_mirrored_and_inverts_in_southern_hemisphere() {
        // Betelgeuse (RA 88.79°, Dec +7.41°), Rigel (RA 78.63°, Dec -8.20°)
        let betelgeuse = eq_dir(88.793, 7.407);
        let rigel = eq_dir(78.635, -8.202);

        // France: facing South (-Z when north_yaw=0), East is -X (left when facing South? Wait:
        // Facing South (-Z) with Up (+Y): Right = (-Z) x (+Y) = (+1, 0, 0) = +X (West!).
        // Left = -X (East!). Betelgeuse is East of Rigel, so Betelgeuse should have smaller X (more East)
        // and higher Y (more North) than Rigel!
        let j2000_fr = rows_to_glam_mat3(j2000_to_world_rows(
            42.0_f64.to_radians(),
            84.0_f64.to_radians(), // Orion transiting meridian
            0.0,
        ));
        let b_fr = j2000_fr * betelgeuse;
        let r_fr = j2000_fr * rigel;
        assert!(b_fr.y > r_fr.y, "In France, Betelgeuse must be above Rigel");
        assert!(b_fr.x < r_fr.x, "In France facing South, Betelgeuse (East) must be to the Left (-X) of Rigel (West)");

        // Australia (-32°): Orion transits in the NORTH (+Z). Facing North, Right is -X (East),
        // so Betelgeuse (East, more North -> lower toward Northern horizon) is LOWER and to the RIGHT (-X) of Rigel!
        let j2000_au = rows_to_glam_mat3(j2000_to_world_rows(
            (-32.0_f64).to_radians(),
            84.0_f64.to_radians(),
            0.0,
        ));
        let b_au = j2000_au * betelgeuse;
        let r_au = j2000_au * rigel;
        assert!(b_au.y < r_au.y, "In Australia, Orion is upside down: Betelgeuse below Rigel");
        assert!(b_au.x < r_au.x, "In Australia facing North, Betelgeuse (East) is to the Right (-X) of Rigel");
    }

    #[test]
    fn sun_transits_north_in_australia_and_low_south_in_sweden_2000() {
        // Rally Sweden: Feb 11, 2000 solar noon (~12:20 CET)
        let swe_dt = CivilDateTime::parse_iso("2000-02-11T12:20+01:00", 60).unwrap();
        let swe_loc = ObserverLocation {
            latitude_deg: 60.0,
            longitude_deg: 13.7,
            altitude_m: 200.0,
            north_yaw_deg: 0.0,
        };
        let swe = compute_celestial_state(swe_dt, swe_loc);
        let swe_elev = swe.sun_dir.y.asin().to_degrees();
        assert!(
            (14.0..=18.5).contains(&swe_elev),
            "Sweden Feb 11 noon sun elevation expected ~16°, got {swe_elev:.2}°"
        );
        assert!(swe.sun_dir.z < -0.5, "Sweden noon sun must be due South (-Z)");

        // Rally Australia: Nov 10, 2000 solar noon (~12:00 AWST)
        let aus_dt = CivilDateTime::parse_iso("2000-11-10T12:00+08:00", 480).unwrap();
        let aus_loc = ObserverLocation {
            latitude_deg: -32.0,
            longitude_deg: 116.0,
            altitude_m: 200.0,
            north_yaw_deg: 0.0,
        };
        let aus = compute_celestial_state(aus_dt, aus_loc);
        let aus_elev = aus.sun_dir.y.asin().to_degrees();
        assert!(
            (72.0..=78.0).contains(&aus_elev),
            "Australia Nov 10 noon sun elevation expected ~75°, got {aus_elev:.2}°"
        );
        assert!(aus.sun_dir.z > 0.15, "Australia noon sun must be in the North (+Z)");
    }

    #[test]
    fn real_2000_moon_phases_angular_sizes_and_planets_match_ephemerides() {
        let loc = ObserverLocation {
            latitude_deg: 45.0,
            longitude_deg: 10.0,
            altitude_m: 100.0,
            north_yaw_deg: 0.0,
        };
        // First quarter: Feb 12, 2000 23:21 UTC
        let fq = compute_celestial_state(CivilDateTime::parse_iso("2000-02-12T23:21Z", 0).unwrap(), loc);
        assert!(
            (0.45..=0.56).contains(&fq.moon_phase_fraction),
            "Feb 12 2000 FQ expected ~0.50, got {:.3}",
            fq.moon_phase_fraction
        );
        // Full Moon: Nov 11, 2000 21:15 UTC (Rally Australia!)
        let fm = compute_celestial_state(CivilDateTime::parse_iso("2000-11-11T21:15Z", 0).unwrap(), loc);
        assert!(
            fm.moon_phase_fraction > 0.98 && fm.moon_illumination_factor > 0.80,
            "Nov 11 2000 Full Moon expected >0.98, got {:.3} (lum {:.3})",
            fm.moon_phase_fraction,
            fm.moon_illumination_factor
        );
        // New Moon: Nov 25, 2000 23:11 UTC (Rally GB!)
        let nm = compute_celestial_state(CivilDateTime::parse_iso("2000-11-25T23:11Z", 0).unwrap(), loc);
        assert!(
            nm.moon_phase_fraction < 0.02,
            "Nov 25 2000 New Moon expected <0.02, got {:.3}",
            nm.moon_phase_fraction
        );

        // Exact angular radii
        let sun_deg = fm.sun_angular_radius_rad.to_degrees();
        let moon_deg = fm.moon_angular_radius_rad.to_degrees();
        assert!((0.260..=0.273).contains(&sun_deg), "sun radius {sun_deg}°");
        assert!((0.243..=0.278).contains(&moon_deg), "moon radius {moon_deg}°");

        // Planets
        let venus = fm.planets[1];
        let jupiter = fm.planets[3];
        assert!(venus.magnitude < -3.5, "Venus mag {}", venus.magnitude);
        assert!(jupiter.magnitude < -2.0, "Jupiter mag {}", jupiter.magnitude);
    }

    #[test]
    fn embedded_bsc5_catalog_loads_over_8000_stars() {
        let stars = load_star_catalog();
        assert!(stars.len() > 8000, "expected >8000 BSC5 stars, got {}", stars.len());
        assert!(stars[0].magnitude < -1.0, "brightest star should be Sirius (~-1.46)");
    }
}
