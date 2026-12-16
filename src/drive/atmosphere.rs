use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::sync::{Arc, Mutex, OnceLock};

use crate::gfx::color_space::{linear_to_srgb_color, srgb_u8_to_linear};
use crate::gfx::{Color, SkyCelestialUniforms, SkyLutUniforms, Vec3, vec3};

use super::{
    Stage,
    astronomy::{
        CelestialState, CivilDateTime, HorizonProfile, ObserverLocation, compute_celestial_state,
        resolve_preset_datetime,
    },
    championship_calendar::ChampionshipCalendar,
    effects::Weather,
};

#[allow(dead_code)]
pub const SKY_LUT_WIDTH: u32 = 192;
#[allow(dead_code)]
pub const SKY_LUT_HEIGHT: u32 = 96;

const TRANS_W: usize = 128;
const TRANS_H: usize = 32;
const MS_SIZE: usize = 32;

const R_EARTH: f32 = 6360.0;
const R_ATMO: f32 = 6460.0;
const CAM_ALT_KM: f32 = 0.20;

const RAYLEIGH_SCATTER_KM: Vec3 = vec3(5.802e-3, 13.558e-3, 33.100e-3);
const H_RAYLEIGH_KM: f32 = 8.0;
const MIE_SCATTER_BASE_KM: f32 = 3.996e-3;
const MIE_EXT_RATIO: f32 = 1.11;
const H_MIE_KM: f32 = 1.2;
const TROPO_AEROSOL_SCALE_HEIGHT_M: f32 = 1400.0;
const OZONE_ABS_KM: Vec3 = vec3(0.650e-3, 1.881e-3, 0.085e-3);

#[derive(
    Clone,
    Copy,
    Debug,
    Default,
    PartialEq,
    Eq,
    Hash,
    serde::Serialize,
    serde::Deserialize,
)]
#[serde(rename_all = "snake_case")]
pub enum TimeOfDay {
    #[default]
    Auto,
    Dawn,
    Morning,
    Midday,
    Afternoon,
    GoldenHour,
    Twilight,
    Night,
}

impl TimeOfDay {
    pub const ALL: [Self; 8] = [
        Self::Auto,
        Self::Dawn,
        Self::Morning,
        Self::Midday,
        Self::Afternoon,
        Self::GoldenHour,
        Self::Twilight,
        Self::Night,
    ];

    pub fn from_index(index: usize) -> Self {
        Self::ALL[index.min(Self::ALL.len() - 1)]
    }

    pub fn index(self) -> usize {
        match self {
            Self::Auto => 0,
            Self::Dawn => 1,
            Self::Morning => 2,
            Self::Midday => 3,
            Self::Afternoon => 4,
            Self::GoldenHour => 5,
            Self::Twilight => 6,
            Self::Night => 7,
        }
    }

    pub fn next(self) -> Self {
        Self::from_index((self.index() + 1) % Self::ALL.len())
    }

    pub fn setting_label(language: usize) -> &'static str {
        match language {
            1 => "Heure du jour",
            2 => "Hora del día",
            3 => "Ora del giorno",
            4 => "Tageszeit",
            _ => "Time of Day",
        }
    }

    pub fn label(self, language: usize) -> &'static str {
        let lang = language.min(4);
        match self {
            Self::Auto => "Auto",
            Self::Dawn => ["Dawn", "Aube", "Alba", "Alba", "Dämmerung"][lang],
            Self::Morning => ["Morning", "Matin", "Mañana", "Mattina", "Morgen"][lang],
            Self::Midday => ["Midday", "Midi", "Mediodía", "Mezzogiorno", "Mittag"][lang],
            Self::Afternoon => ["Afternoon", "Après-midi", "Tarde", "Pomeriggio", "Nachmittag"][lang],
            Self::GoldenHour => [
                "Golden Hour",
                "Heure dorée",
                "Hora dorada",
                "Ora d'oro",
                "Goldene Stunde",
            ][lang],
            Self::Twilight => [
                "Twilight",
                "Crépuscule",
                "Crepúsculo",
                "Crepuscolo",
                "Abenddämmerung",
            ][lang],
            Self::Night => ["Night", "Nuit", "Noche", "Notte", "Nacht"][lang],
        }
    }

    #[cfg(not(feature = "demo"))]
    pub fn from_env() -> Option<Self> {
        let raw = std::env::var("CMR2_TIME_OF_DAY").ok()?;
        match raw.trim().to_ascii_lowercase().as_str() {
            "auto" => Some(Self::Auto),
            "dawn" | "aube" => Some(Self::Dawn),
            "morning" | "matin" => Some(Self::Morning),
            "midday" | "noon" | "midi" => Some(Self::Midday),
            "afternoon" | "aprem" => Some(Self::Afternoon),
            "golden" | "golden_hour" | "sunset" => Some(Self::GoldenHour),
            "twilight" | "crepuscule" | "dusk" => Some(Self::Twilight),
            "night" | "nuit" | "midnight" => Some(Self::Night),
            _ => None,
        }
    }
}

#[cfg(not(feature = "demo"))]
pub fn datetime_override_env(default_utc_offset_min: i16) -> Option<CivilDateTime> {
    let raw = std::env::var("CMR2_DATETIME").ok()?;
    CivilDateTime::parse_iso(&raw, default_utc_offset_min)
}

#[cfg(feature = "demo")]
pub fn datetime_override_env(_default_utc_offset_min: i16) -> Option<CivilDateTime> {
    None
}

#[cfg(not(feature = "demo"))]
pub fn time_scale_env() -> f32 {
    std::env::var("CMR2_TIME_SCALE")
        .ok()
        .and_then(|s| s.trim().parse::<f32>().ok())
        .filter(|v| v.is_finite() && *v >= 0.0)
        .unwrap_or(1.0)
}

#[cfg(feature = "demo")]
pub fn time_scale_env() -> f32 {
    1.0
}

#[derive(Clone, Copy, Debug)]
pub(super) struct RallyAtmosphereProfile {
    pub turbidity: f32,
    pub humidity: f32,
    pub mie_g: f32,
    pub mie_tint: Vec3,
    pub aerosol_scale_height_m: f32,
    pub aerial_rayleigh_scale: f32,
    pub aerial_mie_base: f32,
    pub base_cloud_coverage: f32,
    pub backdrop_albedo_srgb: [u8; 3],
    pub location: ObserverLocation,
    pub start_datetime: CivilDateTime,
}

impl RallyAtmosphereProfile {
    pub fn for_stage(stage: Option<Stage>) -> Self {
        let entry = ChampionshipCalendar::wrc_2000().stage_for(stage);
        let a = entry.rally.atmosphere;
        Self {
            turbidity: a.turbidity,
            humidity: entry.stage.humidity,
            mie_g: a.mie_g,
            mie_tint: Vec3::from_array(a.mie_tint),
            aerosol_scale_height_m: a.aerosol_scale_height_m,
            aerial_rayleigh_scale: a.aerial_rayleigh_scale,
            aerial_mie_base: a.aerial_mie_base,
            base_cloud_coverage: a.base_cloud_coverage,
            backdrop_albedo_srgb: a.backdrop_albedo_srgb,
            location: ObserverLocation {
                latitude_deg: entry.stage.latitude_deg,
                longitude_deg: entry.stage.longitude_deg,
                altitude_m: entry.stage.altitude_m,
                north_yaw_deg: entry.stage.north_yaw_deg,
            },
            start_datetime: entry.start_datetime(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct AtmosphereKey {
    pub stage: Option<Stage>,
    pub time_of_day: TimeOfDay,
    pub weather_kind: u8,
    pub weather_level: u8,
    pub clouds_enabled: bool,
    pub volumetric_enabled: bool,
    /// Quantized celestial time bucket (~20 s steps) so the 192x96 LUT updates smoothly without per-frame CPU cost.
    pub time_bucket: i64,
}

impl AtmosphereKey {
    pub fn from(
        stage: Option<Stage>,
        time_of_day: TimeOfDay,
        weather: Weather,
        clouds_enabled: bool,
        volumetric_enabled: bool,
        jd_utc: f64,
    ) -> Self {
        let (weather_kind, weather_level) = match weather {
            Weather::Clear => (0, 0),
            Weather::Cloudy => (1, 128),
            Weather::Mist => (2, 180),
            Weather::Rain(a) => (3, (a.clamp(0.0, 1.0) * 20.0).round() as u8),
            Weather::Snow(a) => (4, (a.clamp(0.0, 1.0) * 20.0).round() as u8),
        };
        // Fine bucket when time_scale > 1x for smooth 60+ FPS GPU Sky-View LUT updates
        let bucket_s = if time_scale_env() > 1.0 { 0.25 } else { 5.0 };
        let time_bucket = ((jd_utc - 2_451_545.0) * (86400.0 / bucket_s)).round() as i64;
        Self {
            stage,
            time_of_day,
            weather_kind,
            weather_level,
            clouds_enabled,
            volumetric_enabled,
            time_bucket,
        }
    }
}

#[derive(Clone, Debug)]
pub(super) struct ComputedAtmosphere {
    #[cfg(test)]
    pub sky_lut_rgba16f: Vec<u8>,
    pub sky_lut_uniforms: SkyLutUniforms,
    pub medium_luts: Arc<MediumLuts>,
    /// Active directional light direction for scene shading & CSM shadows (Sun by day, Moon at night).
    pub sun_dir: Vec3,
    pub sun_color: Vec3,
    pub sun_intensity: f32,
    pub sun_disc_radiance: Vec3,
    pub sun_vis: f32,
    pub shadow_strength_scale: f32,
    pub sky_ambient: Vec3,
    pub ground_ambient: Vec3,
    pub sky_zenith: Vec3,
    pub sky_horizon: Vec3,
    pub clear_color: Color,
    pub overcast: f32,
    pub aerial_rayleigh: Vec3,
    pub aerial_mie: f32,
    pub aerosol_falloff: f32,
    pub mie_g: f32,
    pub mie_sun_boost: f32,
    pub cloud_coverage: f32,
    pub volumetric_strength: f32,
    pub aerial_mie_high: f32,
    pub aerosol_falloff_high: f32,
    pub celestial: CelestialState,
    pub milky_way_clarity: f32,
    pub extinction_zenith_k: f32,
    pub moon_radiance: Vec3,
    pub moon_earthshine: f32,
    pub star_radiance_scale: f32,
}

impl ComputedAtmosphere {
    pub fn build_celestial_uniforms(
        &self,
        live_celestial: &CelestialState,
        twinkle_time: f32,
        phys_w: f32,
        phys_h: f32,
    ) -> SkyCelestialUniforms {
        let j = live_celestial.j2000_to_world;
        let g = live_celestial.world_to_galactic;
        let j_row0 = [j.x_axis.x, j.y_axis.x, j.z_axis.x, 0.0];
        let j_row1 = [j.x_axis.y, j.y_axis.y, j.z_axis.y, 0.0];
        let j_row2 = [j.x_axis.z, j.y_axis.z, j.z_axis.z, 0.0];
        let g_row0 = [g.x_axis.x, g.y_axis.x, g.z_axis.x, 0.0];
        let g_row1 = [g.x_axis.y, g.y_axis.y, g.z_axis.y, 0.0];
        let g_row2 = [g.x_axis.z, g.y_axis.z, g.z_axis.z, 0.0];

        SkyCelestialUniforms {
            sun_dir_sin_rad: [
                live_celestial.sun_dir.x,
                live_celestial.sun_dir.y,
                live_celestial.sun_dir.z,
                live_celestial.sun_angular_radius_rad.sin(),
            ],
            moon_dir_sin_rad: [
                live_celestial.moon_dir.x,
                live_celestial.moon_dir.y,
                live_celestial.moon_dir.z,
                live_celestial.moon_angular_radius_rad.sin(),
            ],
            moon_right: [
                live_celestial.moon_right.x,
                live_celestial.moon_right.y,
                live_celestial.moon_right.z,
                live_celestial.moon_illumination_factor,
            ],
            moon_up: [
                live_celestial.moon_up.x,
                live_celestial.moon_up.y,
                live_celestial.moon_up.z,
                live_celestial.moon_phase_fraction,
            ],
            moon_radiance: [
                self.moon_radiance.x,
                self.moon_radiance.y,
                self.moon_radiance.z,
                self.moon_earthshine,
            ],
            celestial_params: [
                self.milky_way_clarity,
                self.extinction_zenith_k,
                self.star_radiance_scale,
                twinkle_time,
            ],
            j2000_row0: j_row0,
            j2000_row1: j_row1,
            j2000_row2: j_row2,
            gal_row0: g_row0,
            gal_row1: g_row1,
            gal_row2: g_row2,
            viewport_and_flags: [phys_w.max(1.0), phys_h.max(1.0), 0.0, 0.0],
        }
    }
}

pub(super) fn resolve_stage_datetime(
    stage: Option<Stage>,
    time_of_day: TimeOfDay,
    elapsed_s: f64,
    override_datetime: Option<CivilDateTime>,
    horizon: Option<&HorizonProfile>,
) -> (RallyAtmosphereProfile, CivilDateTime) {
    let profile = RallyAtmosphereProfile::for_stage(stage);
    let base_dt = if let Some(dt) = override_datetime {
        dt
    } else if let Some(env_dt) = datetime_override_env(profile.start_datetime.utc_offset_min) {
        env_dt
    } else {
        resolve_preset_datetime(profile.start_datetime, profile.location, time_of_day, horizon)
    };
    let dt = if elapsed_s.abs() > 1e-4 {
        base_dt.add_seconds(elapsed_s)
    } else {
        base_dt
    };
    (profile, dt)
}

fn smoothstep(edge0: f32, edge1: f32, x: f32) -> f32 {
    let t = ((x - edge0) / (edge1 - edge0).max(1e-6)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

pub fn f32_to_f16(value: f32) -> u16 {
    if !value.is_finite() || value <= 0.0 {
        return 0;
    }
    let clamped = value.min(65504.0);
    let bits = clamped.to_bits();
    let exp = ((bits >> 23) & 0xff) as i32 - 127 + 15;
    let mant = bits & 0x007f_ffff;
    if exp <= 0 {
        if exp < -10 {
            return 0;
        }
        let m = (mant | 0x0080_0000) >> (14 - exp);
        return m as u16;
    }
    if exp >= 31 {
        return 0x7bff;
    }
    ((exp as u16) << 10) | ((mant >> 13) as u16)
}

#[cfg(test)]
fn f16_to_f32(bits: u16) -> f32 {
    let sign = u32::from((bits >> 15) & 1) << 31;
    let exp = u32::from((bits >> 10) & 0x1f);
    let mant = u32::from(bits & 0x03ff);
    if exp == 0 {
        if mant == 0 {
            return f32::from_bits(sign);
        }
        return (mant as f32) * 2.0_f32.powi(-24);
    }
    if exp == 31 {
        return f32::from_bits(sign | 0x7f80_0000 | (mant << 13));
    }
    f32::from_bits(sign | ((exp + 112) << 23) | (mant << 13))
}

fn ray_sphere_exit(r: f32, mu: f32, sphere_r: f32) -> f32 {
    let disc = (r * r * (mu * mu - 1.0) + sphere_r * sphere_r).max(0.0);
    (-r * mu + disc.sqrt()).max(0.0)
}

fn ray_hits_ground(r: f32, mu: f32) -> Option<f32> {
    if mu >= 0.0 {
        return None;
    }
    let disc = r * r * (mu * mu - 1.0) + R_EARTH * R_EARTH;
    if disc < 0.0 {
        return None;
    }
    let d = -r * mu - disc.sqrt();
    (d >= 0.0).then_some(d)
}

fn rayleigh_phase(cos_theta: f32) -> f32 {
    (3.0 / (16.0 * PI)) * (1.0 + cos_theta * cos_theta)
}

fn mie_phase_hg(cos_theta: f32, g: f32) -> f32 {
    let g2 = g * g;
    let denom = (1.0 + g2 - 2.0 * g * cos_theta).max(1e-4);
    (1.0 - g2) / (4.0 * PI * denom * denom.sqrt())
}

#[derive(Clone, Copy)]
struct Medium {
    rayleigh_s: Vec3,
    mie_s: Vec3,
    mie_e: Vec3,
    ozone_a: Vec3,
}

impl Medium {
    fn at(&self, alt_km: f32) -> (Vec3, Vec3, Vec3) {
        let h = alt_km.max(0.0);
        let rho_r = (-h / H_RAYLEIGH_KM).exp();
        let rho_m = (-h / H_MIE_KM).exp();
        let rho_o = (1.0 - (h - 25.0).abs() / 15.0).max(0.0);
        let sigma_r = self.rayleigh_s * rho_r;
        let sigma_m = self.mie_s * rho_m;
        let sigma_t = sigma_r + self.mie_e * rho_m + self.ozone_a * rho_o;
        (sigma_r, sigma_m, sigma_t)
    }
}

#[derive(Debug)]
struct TransmittanceLut {
    data: Vec<Vec3>,
}

impl TransmittanceLut {
    fn build(medium: &Medium) -> Self {
        let h_horizon = (R_ATMO * R_ATMO - R_EARTH * R_EARTH).sqrt();
        let mut data = Vec::with_capacity(TRANS_W * TRANS_H);
        for iy in 0..TRANS_H {
            let x_r = (iy as f32 + 0.5) / (TRANS_H as f32);
            let rho = h_horizon * x_r;
            let r = (rho * rho + R_EARTH * R_EARTH).sqrt();
            let d_min = R_ATMO - r;
            let d_max = rho + h_horizon;
            for ix in 0..TRANS_W {
                let x_mu = (ix as f32 + 0.5) / (TRANS_W as f32);
                let d = d_min + x_mu * (d_max - d_min);
                let mu = if d <= 1e-5 {
                    1.0
                } else {
                    ((h_horizon * h_horizon - rho * rho - d * d) / (2.0 * r * d)).clamp(-1.0, 1.0)
                };
                let steps = 32;
                let ds = d / (steps as f32);
                let mut optical_depth = Vec3::ZERO;
                for s in 0..steps {
                    let t = (s as f32 + 0.5) * ds;
                    let r_s = (r * r + t * t + 2.0 * r * mu * t).max(R_EARTH * R_EARTH).sqrt();
                    let (_, _, sigma_t) = medium.at(r_s - R_EARTH);
                    optical_depth += sigma_t * ds;
                }
                data.push(vec3(
                    (-optical_depth.x).exp(),
                    (-optical_depth.y).exp(),
                    (-optical_depth.z).exp(),
                ));
            }
        }
        Self { data }
    }

    fn sample(&self, r: f32, mu: f32) -> Vec3 {
        let r = r.clamp(R_EARTH, R_ATMO);
        let mu = mu.clamp(-1.0, 1.0);
        let h_horizon = (R_ATMO * R_ATMO - R_EARTH * R_EARTH).sqrt();
        let rho = (r * r - R_EARTH * R_EARTH).max(0.0).sqrt();
        let d = ray_sphere_exit(r, mu, R_ATMO);
        let d_min = R_ATMO - r;
        let d_max = rho + h_horizon;
        let u = ((d - d_min) / (d_max - d_min).max(1e-5)).clamp(0.0, 1.0);
        let v = (rho / h_horizon).clamp(0.0, 1.0);
        bilerp_vec3(&self.data, TRANS_W, TRANS_H, u, v)
    }
}

#[derive(Debug)]
struct MultiScatterLut {
    data: Vec<Vec3>,
}

impl MultiScatterLut {
    fn build(medium: &Medium, trans: &TransmittanceLut, ground_albedo: Vec3) -> Self {
        const N_DIRS: usize = 16;
        const N_STEPS: usize = 16;
        let golden_angle = PI * (3.0 - 5.0_f32.sqrt());
        let mut dirs = Vec::with_capacity(N_DIRS);
        for i in 0..N_DIRS {
            let y = 1.0 - (2.0 * (i as f32 + 0.5)) / (N_DIRS as f32);
            let rad = (1.0 - y * y).max(0.0).sqrt();
            let theta = golden_angle * (i as f32);
            dirs.push(vec3(theta.cos() * rad, y, theta.sin() * rad));
        }

        let mut data = Vec::with_capacity(MS_SIZE * MS_SIZE);
        for iy in 0..MS_SIZE {
            let v = (iy as f32 + 0.5) / (MS_SIZE as f32);
            let alt_km = v * v * (R_ATMO - R_EARTH);
            let r = R_EARTH + alt_km;
            for ix in 0..MS_SIZE {
                let u = (ix as f32 + 0.5) / (MS_SIZE as f32);
                // Covers sun down to -20° (astronomical twilight)
                let sun_mu = -0.35 + 1.35 * u;
                let sun_sin = (1.0 - sun_mu * sun_mu).max(0.0).sqrt();
                let sun_dir = vec3(0.0, sun_mu, sun_sin);

                let mut l_2nd = Vec3::ZERO;
                let mut f_ms = Vec3::ZERO;
                let inv_dirs = 1.0 / (N_DIRS as f32);

                for &dir in &dirs {
                    let mu = dir.y;
                    let ground_hit = ray_hits_ground(r, mu);
                    let t_max = ground_hit.unwrap_or_else(|| ray_sphere_exit(r, mu, R_ATMO));
                    let ds = t_max / (N_STEPS as f32);
                    let mut throughput = Vec3::ONE;
                    let mut l_ray = Vec3::ZERO;
                    let mut f_ray = Vec3::ZERO;

                    for s in 0..N_STEPS {
                        let t = (s as f32 + 0.5) * ds;
                        let pos = vec3(0.0, r, 0.0) + dir * t;
                        let r_s = pos.length().max(R_EARTH);
                        let (sigma_r, sigma_m, sigma_t) = medium.at(r_s - R_EARTH);
                        let sigma_s = sigma_r + sigma_m;

                        let up = pos / r_s;
                        let mu_sun = up.dot(sun_dir);
                        let sun_shadow = if ray_hits_ground(r_s, mu_sun).is_some() {
                            0.0
                        } else {
                            1.0
                        };
                        let t_sun = trans.sample(r_s, mu_sun) * sun_shadow;

                        let step_t = vec3(
                            (-sigma_t.x * ds).exp(),
                            (-sigma_t.y * ds).exp(),
                            (-sigma_t.z * ds).exp(),
                        );
                        let inv_t = vec3(
                            1.0 / sigma_t.x.max(1e-6),
                            1.0 / sigma_t.y.max(1e-6),
                            1.0 / sigma_t.z.max(1e-6),
                        );
                        let sint = (Vec3::ONE - step_t) * inv_t;

                        l_ray += throughput * sigma_s * t_sun * sint;
                        f_ray += throughput * sigma_s * sint;
                        throughput *= step_t;
                    }

                    if ground_hit.is_some() {
                        let pos_g = vec3(0.0, r, 0.0) + dir * t_max;
                        let up_g = pos_g.normalize_or_zero();
                        let mu_sun_g = up_g.dot(sun_dir);
                        if mu_sun_g > 0.0 {
                            let t_sun_g = trans.sample(R_EARTH, mu_sun_g);
                            l_ray += throughput * t_sun_g * (ground_albedo / PI) * mu_sun_g;
                        }
                    }

                    l_2nd += l_ray * inv_dirs;
                    f_ms += f_ray * inv_dirs;
                }

                let psi = vec3(
                    l_2nd.x / (1.0 - f_ms.x.min(0.92)),
                    l_2nd.y / (1.0 - f_ms.y.min(0.92)),
                    l_2nd.z / (1.0 - f_ms.z.min(0.92)),
                );
                data.push(psi.max(Vec3::ZERO));
            }
        }
        Self { data }
    }

    fn sample(&self, r: f32, sun_mu: f32) -> Vec3 {
        let alt_km = (r - R_EARTH).clamp(0.0, R_ATMO - R_EARTH);
        let u = ((sun_mu + 0.35) / 1.35).clamp(0.0, 1.0);
        let v = (alt_km / (R_ATMO - R_EARTH)).sqrt().clamp(0.0, 1.0);
        bilerp_vec3(&self.data, MS_SIZE, MS_SIZE, u, v)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct MediumLutKey {
    rayleigh_bits: [u32; 3],
    mie_s_bits: [u32; 3],
    mie_e_bits: [u32; 3],
    ozone_bits: [u32; 3],
    ground_albedo_srgb: [u8; 3],
}

impl MediumLutKey {
    fn from(medium: &Medium, ground_albedo_srgb: [u8; 3]) -> Self {
        Self {
            rayleigh_bits: [
                medium.rayleigh_s.x.to_bits(),
                medium.rayleigh_s.y.to_bits(),
                medium.rayleigh_s.z.to_bits(),
            ],
            mie_s_bits: [
                medium.mie_s.x.to_bits(),
                medium.mie_s.y.to_bits(),
                medium.mie_s.z.to_bits(),
            ],
            mie_e_bits: [
                medium.mie_e.x.to_bits(),
                medium.mie_e.y.to_bits(),
                medium.mie_e.z.to_bits(),
            ],
            ozone_bits: [
                medium.ozone_a.x.to_bits(),
                medium.ozone_a.y.to_bits(),
                medium.ozone_a.z.to_bits(),
            ],
            ground_albedo_srgb,
        }
    }
}

#[derive(Debug)]
pub(super) struct MediumLuts {
    pub key: MediumLutKey,
    trans: TransmittanceLut,
    ms: MultiScatterLut,
    pub trans_rgba16f: Vec<u8>,
    pub ms_rgba16f: Vec<u8>,
}

fn encode_vec3_lut_rgba16f(data: &[Vec3]) -> Vec<u8> {
    let mut out = Vec::with_capacity(data.len() * 8);
    let one_f16 = f32_to_f16(1.0).to_le_bytes();
    for c in data {
        out.extend_from_slice(&f32_to_f16(c.x).to_le_bytes());
        out.extend_from_slice(&f32_to_f16(c.y).to_le_bytes());
        out.extend_from_slice(&f32_to_f16(c.z).to_le_bytes());
        out.extend_from_slice(&one_f16);
    }
    out
}

fn get_or_build_medium_luts(medium: &Medium, ground_albedo_srgb: [u8; 3]) -> Arc<MediumLuts> {
    static CACHE: OnceLock<Mutex<Option<Arc<MediumLuts>>>> = OnceLock::new();
    let key = MediumLutKey::from(medium, ground_albedo_srgb);
    let cache = CACHE.get_or_init(|| Mutex::new(None));
    if let Ok(guard) = cache.lock()
        && let Some(existing) = guard.as_ref()
        && existing.key == key
    {
        return Arc::clone(existing);
    }
    let ground_albedo = srgb_u8_to_linear(ground_albedo_srgb);
    let trans = TransmittanceLut::build(medium);
    let ms = MultiScatterLut::build(medium, &trans, ground_albedo);
    let trans_rgba16f = encode_vec3_lut_rgba16f(&trans.data);
    let ms_rgba16f = encode_vec3_lut_rgba16f(&ms.data);
    let built = Arc::new(MediumLuts {
        key,
        trans,
        ms,
        trans_rgba16f,
        ms_rgba16f,
    });
    if let Ok(mut guard) = cache.lock() {
        *guard = Some(Arc::clone(&built));
    }
    built
}

fn bilerp_vec3(data: &[Vec3], w: usize, h: usize, u: f32, v: f32) -> Vec3 {
    let fx = (u * (w as f32) - 0.5).clamp(0.0, (w - 1) as f32);
    let fy = (v * (h as f32) - 0.5).clamp(0.0, (h - 1) as f32);
    let x0 = fx.floor() as usize;
    let y0 = fy.floor() as usize;
    let x1 = (x0 + 1).min(w - 1);
    let y1 = (y0 + 1).min(h - 1);
    let tx = fx - (x0 as f32);
    let ty = fy - (y0 as f32);
    let c00 = data[y0 * w + x0];
    let c10 = data[y0 * w + x1];
    let c01 = data[y1 * w + x0];
    let c11 = data[y1 * w + x1];
    c00.lerp(c10, tx).lerp(c01.lerp(c11, tx), ty)
}

#[allow(clippy::too_many_arguments)]
fn integrate_scattering_for_body(
    r_cam: f32,
    eval_dir: Vec3,
    body_dir: Vec3,
    mie_g: f32,
    medium: &Medium,
    trans_lut: &TransmittanceLut,
    ms_lut: &MultiScatterLut,
) -> Vec3 {
    let t_max = ray_sphere_exit(r_cam, eval_dir.y, R_ATMO).min(180.0);
    const STEPS: usize = 20;
    let mut throughput = Vec3::ONE;
    let mut lum = Vec3::ZERO;
    let cos_theta = eval_dir.dot(body_dir).clamp(-1.0, 1.0);
    let ph_r = rayleigh_phase(cos_theta);
    let ph_m = mie_phase_hg(cos_theta, mie_g);

    let mut prev_t = 0.0_f32;
    for s in 1..=STEPS {
        let frac = (s as f32) / (STEPS as f32);
        let cur_t = t_max * frac * frac;
        let ds = cur_t - prev_t;
        let mid_t = 0.5 * (prev_t + cur_t);
        prev_t = cur_t;

        let pos = vec3(0.0, r_cam, 0.0) + eval_dir * mid_t;
        let r_s = pos.length().max(R_EARTH);
        let (sigma_r, sigma_m, sigma_t) = medium.at(r_s - R_EARTH);
        let up = pos / r_s;
        let mu_body = up.dot(body_dir);
        let body_shadow = if ray_hits_ground(r_s, mu_body).is_some() {
            0.0
        } else {
            1.0
        };
        let t_body = trans_lut.sample(r_s, mu_body) * body_shadow;
        let psi_ms = ms_lut.sample(r_s, mu_body);

        let scatter = (sigma_r * ph_r + sigma_m * ph_m) * t_body + (sigma_r + sigma_m) * psi_ms;
        let step_t = vec3(
            (-sigma_t.x * ds).exp(),
            (-sigma_t.y * ds).exp(),
            (-sigma_t.z * ds).exp(),
        );
        let inv_t = vec3(
            1.0 / sigma_t.x.max(1e-6),
            1.0 / sigma_t.y.max(1e-6),
            1.0 / sigma_t.z.max(1e-6),
        );
        let sint = (Vec3::ONE - step_t) * inv_t;
        lum += throughput * scatter * sint;
        throughput *= step_t;
    }
    lum.max(Vec3::ZERO)
}

#[allow(clippy::too_many_arguments)]
pub(super) fn compute_atmosphere(
    stage: Option<Stage>,
    time_of_day: TimeOfDay,
    weather: Weather,
    clouds_enabled: bool,
    volumetric_enabled: bool,
    elapsed_s: f64,
    override_datetime: Option<CivilDateTime>,
    horizon: Option<&HorizonProfile>,
) -> ComputedAtmosphere {
    compute_atmosphere_impl(
        stage,
        time_of_day,
        weather,
        clouds_enabled,
        volumetric_enabled,
        elapsed_s,
        override_datetime,
        horizon,
        cfg!(test),
    )
}

#[allow(clippy::too_many_arguments)]
fn compute_atmosphere_impl(
    stage: Option<Stage>,
    time_of_day: TimeOfDay,
    weather: Weather,
    clouds_enabled: bool,
    volumetric_enabled: bool,
    elapsed_s: f64,
    override_datetime: Option<CivilDateTime>,
    horizon: Option<&HorizonProfile>,
    render_cpu_lut: bool,
) -> ComputedAtmosphere {
    let (profile, dt) =
        resolve_stage_datetime(stage, time_of_day, elapsed_s, override_datetime, horizon);
    let celestial = compute_celestial_state(dt, profile.location);

    let sun_dir_true = celestial.sun_dir;
    let moon_dir_true = celestial.moon_dir;
    let sun_elev = sun_dir_true.y;
    let moon_elev = moon_dir_true.y;
    let sun_az = sun_dir_true.x.atan2(sun_dir_true.z);
    let ridge_deg = horizon
        .map_or(0.0, |h| h.elevation_deg_at(sun_az))
        .max(0.0);
    let sun_elev_deg = sun_elev.clamp(-1.0, 1.0).asin().to_degrees();
    let ridge_vis = if ridge_deg > 0.25 {
        smoothstep(ridge_deg - 1.2, ridge_deg + 0.6, sun_elev_deg)
    } else {
        1.0
    };

    // Weather modulation
    let (
        overcast,
        turb_mult,
        aerial_mie_mult,
        mie_g_delta,
        cloud_cov_override,
        sun_vis_weather,
        storm_darken,
        snow_bright,
        weather_humidity_boost,
    ) = match weather {
        Weather::Clear => (0.0_f32, 1.0_f32, 1.0_f32, 0.0_f32, None, 1.0_f32, 0.0_f32, 0.0_f32, 0.0_f32),
        Weather::Cloudy => (0.62, 1.55, 1.85, -0.06, Some(0.76), 0.25, 0.14, 0.0, 0.28),
        Weather::Mist => (0.72, 2.40, 4.80, -0.10, Some(0.84), 0.14, 0.12, 0.0, 0.55),
        Weather::Rain(a) => {
            let t = a.clamp(0.0, 1.0);
            (
                0.76 + 0.22 * t,
                2.0 + 1.8 * t,
                3.2 + 5.8 * t,
                -0.12 - 0.08 * t,
                Some(0.88 + 0.10 * t),
                (0.10 * (1.0 - t)).max(0.0),
                0.22 + 0.36 * t,
                0.0,
                0.65 + 0.25 * t,
            )
        }
        Weather::Snow(a) => {
            let t = a.clamp(0.0, 1.0);
            (
                0.74 + 0.24 * t,
                1.9 + 2.0 * t,
                3.5 + 6.5 * t,
                -0.14 - 0.08 * t,
                Some(0.88 + 0.10 * t),
                (0.12 * (1.0 - t)).max(0.0),
                0.04 + 0.08 * t,
                0.22 + 0.28 * t,
                0.55 + 0.25 * t,
            )
        }
    };

    let turbidity = (profile.turbidity * turb_mult).clamp(0.5, 6.0);
    let humidity = (profile.humidity + weather_humidity_boost).clamp(0.0, 1.0);
    let mie_g = (profile.mie_g + mie_g_delta).clamp(0.52, 0.86);
    let mie_scatter = MIE_SCATTER_BASE_KM * turbidity * profile.mie_tint;
    let medium = Medium {
        rayleigh_s: RAYLEIGH_SCATTER_KM,
        mie_s: mie_scatter,
        mie_e: mie_scatter * MIE_EXT_RATIO,
        ozone_a: OZONE_ABS_KM,
    };

    let ground_albedo = srgb_u8_to_linear(profile.backdrop_albedo_srgb);
    let medium_luts = get_or_build_medium_luts(&medium, profile.backdrop_albedo_srgb);
    let trans_lut = &medium_luts.trans;
    let ms_lut = &medium_luts.ms;

    let r_cam = R_EARTH + CAM_ALT_KM + (profile.location.altitude_m as f32) * 1e-3;
    let sun_trans = trans_lut.sample(r_cam, sun_elev.max(0.005));

    // Smooth day / twilight / night factors
    let sun_active = sun_elev > -0.34;
    let day_factor = smoothstep(-0.08, 0.06, sun_elev);
    let twilight_factor = smoothstep(-0.31, -0.02, sun_elev) * (1.0 - day_factor);
    let moon_up_factor = smoothstep(-0.05, 0.10, moon_elev);
    let moon_lum = celestial.moon_illumination_factor;
    let moon_active = moon_elev > -0.10 && moon_lum > 0.002;

    // Gentle auto-exposure lift for low-sun (Dawn/GoldenHour) tapering off smoothly into twilight
    let low_sun_lift = 1.0
        + 0.65
            * (1.0 - (sun_elev.max(0.0) / 0.45).clamp(0.0, 1.0)).powf(1.5)
            * smoothstep(-0.18, 0.02, sun_elev);
    let solar_scale = 2.55 * low_sun_lift;
    // Lunar atmospheric scatter scale (Purkinje silvery-blue night adaptation)
    let lunar_tint = vec3(0.76, 0.87, 1.06);
    let lunar_scale = 2.55 * 0.022 * moon_lum;

    // Night airglow & background starlight glow (keeps moonless clear nights dark & natural)
    let airglow_zenith = vec3(0.0009, 0.0013, 0.0024);
    let airglow_horizon = vec3(0.0018, 0.0025, 0.0042);

    // Overcast sky targets modulated across full 24h cycle
    let overcast_day_luma = (0.36 - storm_darken * 0.38 + snow_bright * 0.42).clamp(0.10, 0.68);
    let overcast_light_scale = (day_factor
        + 0.14 * twilight_factor
        + 0.055 * moon_up_factor * moon_lum * (1.0 - day_factor)
        + 0.015)
        .clamp(0.015, 1.0);
    let overcast_base_luma = overcast_day_luma * overcast_light_scale;
    let low_sun_warmth = (1.0 - (sun_elev.max(0.0) / 0.35).clamp(0.0, 1.0))
        * (1.0 - storm_darken)
        * smoothstep(-0.16, 0.0, sun_elev);
    let night_cool = (1.0 - day_factor) * (1.0 - twilight_factor);
    let overcast_horizon = vec3(
        overcast_base_luma * (0.97 + 0.10 * low_sun_warmth - 0.14 * night_cool),
        overcast_base_luma * (0.99 + 0.02 * low_sun_warmth - 0.06 * night_cool),
        overcast_base_luma * (1.03 - 0.06 * low_sun_warmth + 0.14 * night_cool),
    );
    let overcast_zenith = vec3(
        overcast_base_luma * (0.68 - 0.12 * night_cool),
        overcast_base_luma * (0.72 - 0.05 * night_cool),
        overcast_base_luma * (0.80 + 0.12 * night_cool),
    );

    // Evaluate sky_zenith, sky_horizon, hemi_avg (and full 192x96 CPU LUT only when requested in tests)
    let w = if render_cpu_lut {
        SKY_LUT_WIDTH as usize
    } else {
        16
    };
    let h = if render_cpu_lut {
        SKY_LUT_HEIGHT as usize
    } else {
        12
    };
    let mut sky_f32 = if render_cpu_lut {
        vec![Vec3::ZERO; w * h]
    } else {
        Vec::new()
    };

    let mut hemi_sum = Vec3::ZERO;
    let mut hemi_weight = 0.0_f32;
    let mut zenith_sum = Vec3::ZERO;
    let mut horizon_sum = Vec3::ZERO;

    let y_limit = if render_cpu_lut { h } else { h / 2 };
    for iy in 0..y_limit {
        let v = (iy as f32 + 0.5) / (h as f32);
        let d = 0.5 - v;
        let elev = d.signum() * (2.0 * d).powi(2) * FRAC_PI_2;
        let sin_e = elev.sin();
        let cos_e = elev.cos();

        for ix in 0..w {
            let u = (ix as f32 + 0.5) / (w as f32);
            let az = u * TAU;

            let eval_elev = sin_e.max(0.002);
            let eval_cos = (1.0 - eval_elev * eval_elev).max(0.0).sqrt();
            // Matches shader atan2(dir.x, dir.z) == az
            let eval_dir = vec3(eval_cos * az.sin(), eval_elev, eval_cos * az.cos());

            let mut clear_sky = airglow_horizon.lerp(airglow_zenith, eval_elev.powf(0.55));
            if sun_active {
                let sun_lum = integrate_scattering_for_body(
                    r_cam,
                    eval_dir,
                    sun_dir_true,
                    mie_g,
                    &medium,
                    trans_lut,
                    ms_lut,
                );
                clear_sky += sun_lum * solar_scale;
            }
            if moon_active {
                let moon_scat = integrate_scattering_for_body(
                    r_cam,
                    eval_dir,
                    moon_dir_true,
                    mie_g,
                    &medium,
                    trans_lut,
                    ms_lut,
                );
                clear_sky += moon_scat * lunar_tint * lunar_scale;
            }
            clear_sky = clear_sky.max(Vec3::ZERO);

            let cos_sun = eval_dir.dot(sun_dir_true).clamp(-1.0, 1.0);
            let ov_grad = overcast_horizon.lerp(overcast_zenith, eval_elev.powf(0.55));
            let ov_sun_hint = (1.0 - overcast) * 0.25 * cos_sun.max(0.0).powf(3.0) * day_factor;
            let ov_sky = ov_grad * (1.0 + ov_sun_hint);
            let sky_upper = clear_sky.lerp(ov_sky, overcast);

            if render_cpu_lut {
                sky_f32[iy * w + ix] = sky_upper;
            }

            if elev >= 0.0 {
                let delev_dv = 4.0 * d.abs().max(0.02) * FRAC_PI_2;
                let wt = cos_e * delev_dv;
                hemi_sum += sky_upper * wt;
                hemi_weight += wt;
            }
            if iy == usize::from(render_cpu_lut) {
                zenith_sum += sky_upper;
            }
            if iy == h / 2 - 1 {
                horizon_sum += sky_upper;
            }
        }
    }

    let sky_zenith = zenith_sum / (w as f32);
    let sky_horizon = horizon_sum / (w as f32);
    let hemi_avg = if hemi_weight > 1e-5 {
        hemi_sum / hemi_weight
    } else {
        sky_horizon
    };

    // Derive physically coupled sun color & intensity from Transmittance LUT
    let sun_max_ch = sun_trans.x.max(sun_trans.y).max(sun_trans.z).max(1e-4);
    let sun_tint_phys = sun_trans / sun_max_ch;
    let sun_color_day = sun_tint_phys.lerp(vec3(0.92, 0.94, 0.97), overcast * 0.75);

    let elev_factor = (sun_elev.max(0.0) / 0.22).clamp(0.45, 1.0);
    let sun_horizon_fade = smoothstep(-0.04, 0.04, sun_elev);
    let sun_intensity_day =
        0.88 * elev_factor * sun_horizon_fade * ridge_vis * (1.0 - overcast * 0.78);
    let sun_vis = sun_vis_weather * smoothstep(-0.015, 0.025, sun_elev) * ridge_vis;

    // Moonlight direct contribution when Sun is down and Moon is up
    let moon_horizon_fade = smoothstep(0.02, 0.16, moon_elev);
    let moon_night_weight = (1.0 - sun_horizon_fade) * moon_horizon_fade * moon_lum;
    let moon_intensity_night = 0.24 * moon_night_weight * (1.0 - overcast * 0.78);
    let moon_color_night = vec3(0.74, 0.84, 1.02);

    // Active directional light handoff (Sun by day/golden hour -> Moon at night)
    let (active_light_dir, active_light_color, active_light_intensity, shadow_strength_scale) =
        if sun_intensity_day >= moon_intensity_night && sun_intensity_day > 0.005 {
            (
                sun_dir_true,
                sun_color_day,
                sun_intensity_day,
                (1.0 - overcast * 0.72) * sun_horizon_fade * ridge_vis,
            )
        } else if moon_intensity_night > 0.005 {
            (
                moon_dir_true,
                moon_color_night,
                moon_intensity_night,
                0.55 * moon_horizon_fade * (1.0 - overcast * 0.80),
            )
        } else {
            (sun_dir_true, vec3(0.75, 0.82, 0.95), 0.0, 0.0)
        };

    // Sky & ground ambient smoothly transitioning from daytime readability floor to moonlit/moonless night
    let raw_sky_ambient = hemi_avg * 0.72;
    let raw_luma = raw_sky_ambient.dot(vec3(0.2126, 0.7152, 0.0722)).max(1e-5);
    let neutral_sky = Vec3::splat(raw_luma);
    // Keep night ambient cooler/bluer than daytime forest-adapted neutral
    let desat = 0.26 + 0.30 * day_factor;
    let adapted_sky = raw_sky_ambient.lerp(neutral_sky, desat);

    let night_min_luma = 0.009 + 0.040 * moon_up_factor * moon_lum * (1.0 - overcast * 0.45);
    let night_max_luma = 0.018 + 0.068 * moon_up_factor * moon_lum;
    let day_min_luma = 0.28 + 0.12 * overcast;
    let day_max_luma = 0.50;
    let ambient_blend = smoothstep(-0.14, 0.06, sun_elev);
    let min_ambient_luma = night_min_luma + (day_min_luma - night_min_luma) * ambient_blend;
    let max_ambient_luma = night_max_luma + (day_max_luma - night_max_luma) * ambient_blend;
    let valley_shadow = if sun_elev_deg > -2.0 {
        0.52 + 0.48 * ridge_vis
    } else {
        1.0
    };
    let target_luma = raw_luma.clamp(min_ambient_luma, max_ambient_luma) * valley_shadow;
    let sky_ambient = adapted_sky * (target_luma / raw_luma);

    let ground_lit = ground_albedo
        * (sky_ambient + active_light_color * (active_light_intensity * active_light_dir.y.max(0.08)));
    let min_ground_floor = 0.005 + (0.14 - 0.005) * ambient_blend;
    let ground_ambient = ground_lit
        .lerp(Vec3::splat(target_luma * 0.62), 0.52)
        .max(vec3(min_ground_floor, min_ground_floor, min_ground_floor * 0.96));

    // Fill lower hemisphere of Sky-View LUT (elev < 0) smoothly from horizon -> ground_ambient * 0.85
    let ground_nadir = ground_ambient * 0.85;
    #[cfg(test)]
    let sky_lut_rgba16f = if render_cpu_lut {
        for iy in 0..h {
            let v = (iy as f32 + 0.5) / (h as f32);
            let d = 0.5 - v;
            let elev = d.signum() * (2.0 * d).powi(2) * FRAC_PI_2;
            if elev < 0.0 {
                let t = ((-elev) / 0.35).clamp(0.0, 1.0);
                for ix in 0..w {
                    let horiz = sky_f32[(h / 2 - 1) * w + ix];
                    sky_f32[iy * w + ix] = horiz.lerp(ground_nadir, t);
                }
            }
        }
        encode_vec3_lut_rgba16f(&sky_f32)
    } else {
        Vec::new()
    };
    let _ = &sky_f32;

    let sky_lut_uniforms = SkyLutUniforms {
        sun_dir_scale: [
            sun_dir_true.x,
            sun_dir_true.y,
            sun_dir_true.z,
            if sun_active { solar_scale } else { 0.0 },
        ],
        moon_dir_scale: [
            moon_dir_true.x,
            moon_dir_true.y,
            moon_dir_true.z,
            if moon_active { lunar_scale } else { 0.0 },
        ],
        rayleigh_r_cam: [medium.rayleigh_s.x, medium.rayleigh_s.y, medium.rayleigh_s.z, r_cam],
        mie_s_g: [medium.mie_s.x, medium.mie_s.y, medium.mie_s.z, mie_g],
        mie_e_overcast: [medium.mie_e.x, medium.mie_e.y, medium.mie_e.z, overcast],
        ozone_day_factor: [medium.ozone_a.x, medium.ozone_a.y, medium.ozone_a.z, day_factor],
        airglow_horizon: [airglow_horizon.x, airglow_horizon.y, airglow_horizon.z, 0.0],
        airglow_zenith: [airglow_zenith.x, airglow_zenith.y, airglow_zenith.z, 0.0],
        overcast_horizon: [overcast_horizon.x, overcast_horizon.y, overcast_horizon.z, 0.0],
        overcast_zenith: [overcast_zenith.x, overcast_zenith.y, overcast_zenith.z, 0.0],
        ground_nadir: [ground_nadir.x, ground_nadir.y, ground_nadir.z, 0.0],
        lunar_tint: [lunar_tint.x, lunar_tint.y, lunar_tint.z, 0.0],
    };

    // HDR analytic sun disc radiance
    let sun_disc_radiance = sun_tint_phys * (16.0 * (0.55 + 0.45 * elev_factor) * sun_vis);

    // Moon sunlit surface radiance (visible BOTH day and night!) & earthshine on dark limb
    // At night, Full Moon shines brightly (~1.1..1.4 HDR); in daytime, sunlit limb (~0.45..0.60)
    // adds subtly over blue Rayleigh sky while unlit limb blends seamlessly into daytime sky.
    let moon_night_boost = 0.52 + 0.72 * (1.0 - day_factor);
    let moon_radiance = vec3(1.04, 1.00, 0.94)
        * (moon_night_boost * (0.55 + 0.45 * moon_lum) * (1.0 - overcast * 0.92));
    // Earthshine is strongest on thin crescents (full Earth from the Moon) and zero at Full Moon
    let moon_earthshine = 0.022
        * (1.0 - celestial.moon_phase_fraction).powf(1.35)
        * (1.0 - day_factor)
        * (1.0 - overcast * 0.95);

    // Atmospheric clarity for Milky Way & stars:
    // Physically always present, modulated by turbidity, humidity, altitude, and overcast.
    let alt_clarity = 1.0 + ((profile.location.altitude_m as f32) / 4000.0).clamp(0.0, 0.35);
    let milky_way_clarity = ((-0.65 * (turbidity - 0.65).max(0.0)).exp()
        * (1.0 - humidity * 0.72).clamp(0.04, 1.0)
        * (1.0 - overcast * 0.96)
        * alt_clarity)
        .clamp(0.0, 1.25);
    let extinction_zenith_k = ((0.12 + 0.14 * turbidity + 0.22 * humidity)
        * (-(profile.location.altitude_m as f32) / 8000.0).exp())
        .clamp(0.08, 1.8);
    let star_radiance_scale = (1.0 - overcast * 0.94).max(0.0);

    // Aerial perspective extinction parameters (in m^-1)
    let low_sun_mist_boost = 1.0 + 0.55 * (1.0 - (sun_elev.max(0.0) / 0.32).clamp(0.0, 1.0));
    let aerial_rayleigh =
        (RAYLEIGH_SCATTER_KM * 1e-3) * profile.aerial_rayleigh_scale * (1.0 - overcast * 0.45);
    let valley_mie_scale = if aerial_mie_mult > 1.05 {
        0.38 + 0.42 * ((aerial_mie_mult - 1.0) / 3.0).clamp(0.0, 1.0)
    } else {
        0.38
    };
    let aerial_mie =
        profile.aerial_mie_base * valley_mie_scale * aerial_mie_mult * low_sun_mist_boost;
    let aerosol_falloff = 1.0 / profile.aerosol_scale_height_m.max(25.0);
    let regional_mie_mult = 1.0 + 0.45 * (aerial_mie_mult - 1.0).clamp(0.0, 5.0);
    let low_sun_regional = 1.0 + 0.20 * (1.0 - (sun_elev.max(0.0) / 0.32).clamp(0.0, 1.0));
    let aerial_mie_high = (0.000105
        + 0.000044 * profile.turbidity
        + 0.000042 * profile.humidity)
        * regional_mie_mult
        * low_sun_regional;
    let aerosol_falloff_high = 1.0 / TROPO_AEROSOL_SCALE_HEIGHT_M;
    let mie_sun_boost = (0.34 + 0.32 * (1.0 - (sun_elev.max(0.0) / 0.40).clamp(0.0, 1.0)))
        * (1.0 - overcast * 0.85)
        * (day_factor + 0.35 * moon_night_weight);

    let volumetric_strength = if volumetric_enabled {
        let low_angle = (1.0 - (sun_elev.max(0.0) / 0.52).clamp(0.0, 1.0)).powf(1.2);
        (0.08 + 0.34 * low_angle) * sun_vis * (1.0 - overcast * 0.85) * day_factor
    } else {
        0.0
    };

    let cloud_coverage = if clouds_enabled {
        cloud_cov_override.unwrap_or(profile.base_cloud_coverage)
    } else {
        0.0
    };

    ComputedAtmosphere {
        #[cfg(test)]
        sky_lut_rgba16f,
        sky_lut_uniforms,
        medium_luts,
        sun_dir: active_light_dir,
        sun_color: active_light_color,
        sun_intensity: active_light_intensity,
        sun_disc_radiance,
        sun_vis,
        shadow_strength_scale,
        sky_ambient,
        ground_ambient,
        sky_zenith,
        sky_horizon,
        clear_color: linear_to_srgb_color(sky_horizon),
        overcast,
        aerial_rayleigh,
        aerial_mie,
        aerosol_falloff,
        mie_g,
        mie_sun_boost,
        cloud_coverage,
        volumetric_strength,
        aerial_mie_high,
        aerosol_falloff_high,
        celestial,
        milky_way_clarity,
        extinction_zenith_k,
        moon_radiance,
        moon_earthshine,
        star_radiance_scale,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn f32_to_f16_roundtrip_and_sanitization() {
        for &val in &[0.0_f32, 0.25, 0.5, 1.0, 2.75, 12.5, 120.0] {
            let h = f32_to_f16(val);
            let back = f16_to_f32(h);
            assert!(
                (back - val).abs() <= val.abs() * 0.005 + 1e-4,
                "f16 roundtrip mismatch for {val}: got {back}"
            );
        }
        assert_eq!(f32_to_f16(f32::NAN), 0);
        assert_eq!(f32_to_f16(-5.0), 0);
        assert_eq!(f32_to_f16(f32::INFINITY), 0);
        assert_eq!(f32_to_f16(100_000.0), 0x7bff);
    }

    #[test]
    fn midday_sky_is_blue_and_golden_hour_sun_is_warmer() {
        let midday = compute_atmosphere(
            Some(Stage::France),
            TimeOfDay::Midday,
            Weather::Clear,
            true,
            true,
            0.0,
            None,
            None,
        );
        let golden = compute_atmosphere(
            Some(Stage::France),
            TimeOfDay::GoldenHour,
            Weather::Clear,
            true,
            true,
            0.0,
            None,
            None,
        );
        assert!(
            midday.sky_zenith.z > midday.sky_zenith.x * 1.8,
            "midday zenith should be strongly blue: {:?}",
            midday.sky_zenith
        );
        let midday_warmth = midday.sun_color.x / midday.sun_color.z.max(1e-4);
        let golden_warmth = golden.sun_color.x / golden.sun_color.z.max(1e-4);
        assert!(
            golden_warmth > midday_warmth * 1.15,
            "golden hour sun ({golden_warmth:.2}) should be warmer than midday ({midday_warmth:.2})"
        );
        assert!(golden.sun_dir.y < midday.sun_dir.y);
    }

    #[test]
    fn night_is_dark_and_humid_uk_attenuates_milky_way_clarity() {
        let kenya_night = compute_atmosphere(
            Some(Stage::Kenya),
            TimeOfDay::Night,
            Weather::Clear,
            true,
            true,
            0.0,
            None,
            None,
        );
        let uk_mist_night = compute_atmosphere(
            Some(Stage::Uk),
            TimeOfDay::Night,
            Weather::Mist,
            true,
            true,
            0.0,
            None,
            None,
        );
        assert!(kenya_night.sky_zenith.y < 0.04, "night zenith should be dark: {:?}", kenya_night.sky_zenith);
        assert!(kenya_night.sky_ambient.y < 0.12, "night ambient should be dim: {:?}", kenya_night.sky_ambient);
        assert!(
            kenya_night.milky_way_clarity > uk_mist_night.milky_way_clarity * 4.0,
            "dry clear Kenya night clarity ({:.3}) must strongly exceed misty UK ({:.3})",
            kenya_night.milky_way_clarity,
            uk_mist_night.milky_way_clarity
        );
    }

    #[test]
    fn all_stages_times_and_weathers_produce_finite_luts() {
        let mut cases = Vec::new();
        for stage in [
            None,
            Some(Stage::Finland),
            Some(Stage::Greece),
            Some(Stage::France),
            Some(Stage::Sweden),
            Some(Stage::Australia),
            Some(Stage::Kenya),
            Some(Stage::Italy),
            Some(Stage::Uk),
        ] {
            cases.push((stage, TimeOfDay::Auto, Weather::Clear));
        }
        for time in TimeOfDay::ALL {
            cases.push((Some(Stage::Finland), time, Weather::Clear));
        }
        for weather in [
            Weather::Cloudy,
            Weather::Mist,
            Weather::Rain(0.64),
            Weather::Rain(1.0),
            Weather::Snow(0.72),
            Weather::Snow(1.0),
        ] {
            cases.push((Some(Stage::Finland), TimeOfDay::Midday, weather));
        }
        for (stage, time, weather) in cases {
            let atmo = compute_atmosphere(stage, time, weather, true, true, 0.0, None, None);
            assert_eq!(
                atmo.sky_lut_rgba16f.len(),
                (SKY_LUT_WIDTH * SKY_LUT_HEIGHT * 8) as usize
            );
            assert!(atmo.sun_dir.is_finite());
            assert!(atmo.sun_color.is_finite());
            assert!(atmo.sky_ambient.is_finite());
            assert!(atmo.ground_ambient.is_finite());
            assert!(atmo.sky_ambient.x > 0.005 && atmo.sky_ambient.z > 0.005);
            for chunk in atmo.sky_lut_rgba16f.chunks_exact(2) {
                let bits = u16::from_le_bytes([chunk[0], chunk[1]]);
                let v = f16_to_f32(bits);
                assert!(v.is_finite() && v >= 0.0, "non-finite f16 in LUT: {v}");
            }
        }
    }

    #[test]
    fn overcast_attenuates_direct_sun_and_keeps_ambient_readable() {
        let clear = compute_atmosphere(
            Some(Stage::Uk),
            TimeOfDay::Midday,
            Weather::Clear,
            true,
            true,
            0.0,
            None,
            None,
        );
        let storm = compute_atmosphere(
            Some(Stage::Uk),
            TimeOfDay::Midday,
            Weather::Rain(1.0),
            true,
            true,
            0.0,
            None,
            None,
        );
        assert!(storm.sun_intensity < clear.sun_intensity * 0.4);
        assert!(storm.sun_vis < 0.05);
        assert!(storm.sky_ambient.y > 0.18);
        assert!(storm.aerial_mie > clear.aerial_mie * 4.0);
    }

    #[test]
    fn mountain_horizon_lifts_golden_hour_and_shadows_occluded_sun() {
        let ridge = HorizonProfile::from_bins([9.0_f32; super::super::astronomy::HORIZON_BINS]);
        let golden = compute_atmosphere(
            Some(Stage::Finland),
            TimeOfDay::GoldenHour,
            Weather::Clear,
            true,
            true,
            0.0,
            None,
            Some(&ridge),
        );
        let golden_elev_deg = golden.sun_dir.y.asin().to_degrees();
        assert!(
            golden_elev_deg > 11.5,
            "GoldenHour over a 9° mountain ridge should lift sun above ridge, got {golden_elev_deg:.2}°"
        );
        assert!(
            golden.sun_intensity > 0.35,
            "Visible GoldenHour sun above ridge must cast direct light: {}",
            golden.sun_intensity
        );

        // When a manual datetime places the sun at ~5° (below the 9° mountain ridge),
        // direct sunlight must be occluded and the valley drops into pénombre.
        let flat_golden_dt = resolve_stage_datetime(
            Some(Stage::Finland),
            TimeOfDay::GoldenHour,
            0.0,
            None,
            None,
        )
        .1;
        let occluded = compute_atmosphere(
            Some(Stage::Finland),
            TimeOfDay::Auto,
            Weather::Clear,
            true,
            true,
            0.0,
            Some(flat_golden_dt),
            Some(&ridge),
        );
        assert!(
            occluded.sun_intensity < 0.05,
            "Sun hidden behind 9° mountain ridge must not illuminate stage directly: {}",
            occluded.sun_intensity
        );
        assert!(
            occluded.sky_ambient.y < golden.sky_ambient.y * 0.85,
            "Mountain-occluded sun should drop ambient into pénombre: occluded={:.3} vs visible={:.3}",
            occluded.sky_ambient.y,
            golden.sky_ambient.y
        );
    }

    #[test]
    fn two_layer_aerial_perspective_progresses_monotonically_to_far_horizon() {
        fn height_fog_path(dist: f32, y0: f32, dy: f32, falloff: f32) -> f32 {
            let x = falloff * dy;
            let factor = if x.abs() < 1e-3 {
                1.0 - 0.5 * x + (x * x) * (1.0 / 6.0)
            } else {
                (1.0 - (-x).exp()) / x
            };
            dist * (-(falloff * y0).clamp(0.0, 12.0)).exp() * factor.max(0.0)
        }

        for (stage, elev_deg) in [(Stage::Australia, 2.8_f32), (Stage::Greece, 7.0_f32)] {
            let atmo = compute_atmosphere(
                Some(stage),
                TimeOfDay::Midday,
                Weather::Clear,
                true,
                true,
                0.0,
                None,
                None,
            );
            assert!(atmo.aerial_mie_high > 0.0);
            assert!(
                atmo.aerosol_falloff_high < atmo.aerosol_falloff * 0.2,
                "{stage:?}: tropospheric layer must have much larger scale height than valley layer"
            );

            let slope = elev_deg.to_radians().tan();
            let y0 = 20.0_f32;
            let eval_t = |d: f32| -> Vec3 {
                let dy = d * slope;
                let hp_low = height_fog_path(d, y0, dy, atmo.aerosol_falloff);
                let hp_high = height_fog_path(d, y0, dy, atmo.aerosol_falloff_high);
                let tau_m = atmo.aerial_mie * hp_low + atmo.aerial_mie_high * hp_high;
                let tau = atmo.aerial_rayleigh * d + Vec3::splat(tau_m);
                vec3((-tau.x).exp(), (-tau.y).exp(), (-tau.z).exp())
            };

            let mut prev_avg = f32::INFINITY;
            for d in [1500.0_f32, 4000.0, 8000.0, 14_000.0] {
                let t = eval_t(d);
                let avg = (t.x + t.y + t.z) / 3.0;
                assert!(
                    avg < prev_avg,
                    "{stage:?}: transmittance must decrease strictly with distance at {d}m: {avg} >= {prev_avg}"
                );
                prev_avg = avg;
            }
            let t_mid = eval_t(3500.0);
            assert!(
                t_mid.z > 0.25,
                "{stage:?}: blue channel must not saturate at 3.5 km (got {:.3})",
                t_mid.z
            );
            let t_far = eval_t(14_000.0);
            let far_avg = (t_far.x + t_far.y + t_far.z) / 3.0;
            assert!(
                far_avg < 0.16,
                "{stage:?}: far horizon at 14 km must fade strongly into sky (got avg T={far_avg:.3})"
            );
        }
    }

    #[test]
    fn medium_luts_cache_reuses_across_times_and_rebuilds_on_weather_or_stage_change() {
        let m_fin_clear = Medium {
            rayleigh_s: RAYLEIGH_SCATTER_KM,
            mie_s: MIE_SCATTER_BASE_KM * 1.2 * Vec3::ONE,
            mie_e: MIE_SCATTER_BASE_KM * 1.2 * Vec3::ONE * MIE_EXT_RATIO,
            ozone_a: OZONE_ABS_KM,
        };
        let a = get_or_build_medium_luts(&m_fin_clear, [72, 86, 62]);
        let b = get_or_build_medium_luts(&m_fin_clear, [72, 86, 62]);
        assert!(Arc::ptr_eq(&a, &b), "same medium + albedo must reuse cached LUTs");

        let m_fin_mist = Medium {
            mie_s: MIE_SCATTER_BASE_KM * 2.8 * Vec3::ONE,
            mie_e: MIE_SCATTER_BASE_KM * 2.8 * Vec3::ONE * MIE_EXT_RATIO,
            ..m_fin_clear
        };
        let c = get_or_build_medium_luts(&m_fin_mist, [72, 86, 62]);
        assert!(!Arc::ptr_eq(&a, &c), "weather change must rebuild LUTs");
    }
}
