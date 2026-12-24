use glam::Vec3;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum LensCameraProfile {
    /// Standard exterior driving camera (ChaseFar, ChaseNear, Hood, Bumper): full optical lens.
    Exterior,
    /// Cockpit camera (driver eyes behind windshield): bloom, veiling glare, subtle starburst,
    /// windshield dust/wiper streaks, very soft vignette — no telephoto lens ghosts.
    Cockpit,
    /// Replay TV / trackside camera: full broadcast telephoto lens.
    ReplayTv,
    /// Showroom / Service / Studio: clean subtle bloom + subtle vignette + dithering, no solar flare.
    #[default]
    Studio,
}

impl LensCameraProfile {
    pub fn short_label(self) -> &'static str {
        match self {
            Self::Exterior => "Ext",
            Self::Cockpit => "Cockpit",
            Self::ReplayTv => "Replay",
            Self::Studio => "Studio",
        }
    }
}

fn default_true() -> bool {
    true
}

#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct LensProfileTuning {
    // Part 1 — Optical HDR foundation
    pub bloom: f32,
    pub bloom_threshold: f32,
    pub bloom_knee: f32,
    pub veiling_glare: f32,
    pub starburst: f32,
    pub ghosts: f32,
    pub lens_dirt: f32,
    pub vignette: f32,
    #[serde(default = "default_true")]
    pub dithering: bool,
    // Part 2 — Dynamic, weather & cinema effects
    pub auto_exposure: f32,
    pub auto_exposure_ev_range: f32,
    pub god_rays: f32,
    pub droplets: f32,
    pub dof_strength: f32,
    pub dof_aperture: f32,
    pub motion_blur: f32,
    pub heat_haze: f32,
}

impl Default for LensProfileTuning {
    fn default() -> Self {
        Self::default_for(LensCameraProfile::Exterior)
    }
}

impl LensProfileTuning {
    pub fn default_for(profile: LensCameraProfile) -> Self {
        match profile {
            LensCameraProfile::Exterior => Self {
                bloom: 0.055,
                bloom_threshold: 1.15,
                bloom_knee: 0.45,
                veiling_glare: 0.55,
                starburst: 0.45,
                ghosts: 0.55,
                lens_dirt: 0.35,
                vignette: 0.24,
                dithering: true,
                auto_exposure: 0.55,
                auto_exposure_ev_range: 0.45,
                god_rays: 0.45,
                droplets: 0.65,
                dof_strength: 0.0,
                dof_aperture: 1.0,
                motion_blur: 0.0,
                heat_haze: 0.55,
            },
            LensCameraProfile::Cockpit => Self {
                bloom: 0.050,
                bloom_threshold: 1.15,
                bloom_knee: 0.45,
                veiling_glare: 0.50,
                starburst: 0.24,
                ghosts: 0.0,
                lens_dirt: 0.40,
                vignette: 0.14,
                dithering: true,
                auto_exposure: 0.50,
                auto_exposure_ev_range: 0.45,
                god_rays: 0.35,
                droplets: 0.0,
                dof_strength: 0.0,
                dof_aperture: 1.0,
                motion_blur: 0.0,
                heat_haze: 0.0,
            },
            LensCameraProfile::ReplayTv => Self {
                bloom: 0.060,
                bloom_threshold: 1.15,
                bloom_knee: 0.45,
                veiling_glare: 0.62,
                starburst: 0.55,
                ghosts: 0.78,
                lens_dirt: 0.38,
                vignette: 0.28,
                dithering: true,
                auto_exposure: 0.60,
                auto_exposure_ev_range: 0.48,
                god_rays: 0.58,
                droplets: 0.80,
                dof_strength: 0.70,
                dof_aperture: 1.25,
                motion_blur: 0.35,
                heat_haze: 0.75,
            },
            LensCameraProfile::Studio => Self {
                bloom: 0.040,
                bloom_threshold: 1.15,
                bloom_knee: 0.45,
                veiling_glare: 0.0,
                starburst: 0.0,
                ghosts: 0.0,
                lens_dirt: 0.0,
                vignette: 0.16,
                dithering: true,
                auto_exposure: 0.0,
                auto_exposure_ev_range: 0.35,
                god_rays: 0.0,
                droplets: 0.0,
                dof_strength: 0.35,
                dof_aperture: 1.0,
                motion_blur: 0.0,
                heat_haze: 0.0,
            },
        }
    }
}

#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct LensTuningConfig {
    #[serde(default = "default_true")]
    pub enabled: bool,
    pub exterior: LensProfileTuning,
    pub cockpit: LensProfileTuning,
    pub replay_tv: LensProfileTuning,
    pub studio: LensProfileTuning,
}

impl Default for LensTuningConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            exterior: LensProfileTuning::default_for(LensCameraProfile::Exterior),
            cockpit: LensProfileTuning::default_for(LensCameraProfile::Cockpit),
            replay_tv: LensProfileTuning::default_for(LensCameraProfile::ReplayTv),
            studio: LensProfileTuning::default_for(LensCameraProfile::Studio),
        }
    }
}

impl LensTuningConfig {
    pub const DEFAULT_PATH: &'static str = "target/lens-tuning.json";

    pub fn profile(&self, p: LensCameraProfile) -> &LensProfileTuning {
        match p {
            LensCameraProfile::Exterior => &self.exterior,
            LensCameraProfile::Cockpit => &self.cockpit,
            LensCameraProfile::ReplayTv => &self.replay_tv,
            LensCameraProfile::Studio => &self.studio,
        }
    }

    pub fn profile_mut(&mut self, p: LensCameraProfile) -> &mut LensProfileTuning {
        match p {
            LensCameraProfile::Exterior => &mut self.exterior,
            LensCameraProfile::Cockpit => &mut self.cockpit,
            LensCameraProfile::ReplayTv => &mut self.replay_tv,
            LensCameraProfile::Studio => &mut self.studio,
        }
    }

    pub fn default_path() -> std::path::PathBuf {
        crate::storage::lens_tuning_path()
    }

    pub fn load_default() -> Option<Self> {
        let raw = std::fs::read_to_string(Self::default_path()).ok().or_else(|| {
            #[cfg(not(feature = "demo"))]
            if std::env::var_os("CMR2_USER_DATA_DIR").is_none() {
                let legacy =
                    std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(Self::DEFAULT_PATH);
                return std::fs::read_to_string(legacy).ok();
            }
            None
        })?;
        serde_json::from_str::<Self>(&raw).ok()
    }

    pub fn save_default(&self) -> std::io::Result<()> {
        let path = Self::default_path();
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent)?;
        }
        let json = serde_json::to_string_pretty(self)
            .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))?;
        std::fs::write(path, json)
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct LensTelemetry {
    pub active_profile: LensCameraProfile,
    pub focus_distance_m: f32,
    pub rain_intensity: f32,
    pub sun_visibility: f32,
    pub post_process_ms: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct LensFrameParams {
    pub profile: LensCameraProfile,
    /// True unit sun direction (world space, never flipped to Moon at night).
    pub sun_dir: Vec3,
    /// Linear HDR radiance of the solar disc (Vec3::ZERO when disabled/night).
    pub sun_radiance: Vec3,
    /// 0..1 visibility of the sun (already attenuated by overcast/horizon/night).
    pub sun_visibility: f32,
    /// Cloud coverage 0..1 (further softens/attenuates solar glare & ghosts).
    pub cloud_coverage: f32,
    /// Wetness/dustiness hint 0..1 (gently modulates lens dirt visibility in glare).
    pub dirt_intensity: f32,
    /// Sun angular radius in radians (typically ~0.00465 rad).
    pub sun_angular_radius: f32,
    /// Rain / puddle splash intensity 0..1 for procedural lens water droplets.
    pub rain_intensity: f32,
    /// Focus distance in meters (typically camera eye to car center) for DoF bokeh.
    pub focus_distance_m: f32,
    /// World-space exhaust tailpipe exit position for localized heat haze.
    pub exhaust_world_pos: Option<Vec3>,
    /// Exhaust thermal shimmer intensity 0..1 (high at idle/revving, swept away at high speed).
    pub exhaust_heat: f32,
    /// Frame delta time in seconds for temporal eye adaptation and droplet animation.
    pub dt_sec: f32,
    /// Set true on camera switches / resets to prevent motion blur smearing across cuts.
    pub camera_cut: bool,
}

impl Default for LensFrameParams {
    fn default() -> Self {
        Self {
            profile: LensCameraProfile::Studio,
            sun_dir: Vec3::Y,
            sun_radiance: Vec3::ZERO,
            sun_visibility: 0.0,
            cloud_coverage: 0.0,
            dirt_intensity: 0.0,
            sun_angular_radius: 0.00465,
            rain_intensity: 0.0,
            focus_distance_m: 6.0,
            exhaust_world_pos: None,
            exhaust_heat: 0.0,
            dt_sec: 1.0 / 60.0,
            camera_cut: false,
        }
    }
}

#[cfg(test)]
mod lens_tuning_tests {
    use super::*;

    #[test]
    fn lens_tuning_round_trips_and_defaults_partial_json() {
        let mut cfg = LensTuningConfig::default();
        cfg.exterior.bloom = 0.085;
        cfg.cockpit.god_rays = 0.42;
        cfg.replay_tv.dof_strength = 0.85;
        let json = serde_json::to_string_pretty(&cfg).unwrap();
        let parsed: LensTuningConfig = serde_json::from_str(&json).unwrap();
        assert!((parsed.exterior.bloom - 0.085).abs() < 1e-6);
        assert!((parsed.cockpit.god_rays - 0.42).abs() < 1e-6);
        assert!((parsed.replay_tv.dof_strength - 0.85).abs() < 1e-6);

        let partial: LensTuningConfig = serde_json::from_str(r#"{"exterior":{"bloom":0.11}}"#).unwrap();
        assert!(partial.enabled);
        assert!((partial.exterior.bloom - 0.11).abs() < 1e-6);
        assert!(partial.exterior.dithering);
        assert_eq!(partial.cockpit.ghosts, 0.0);
        assert!(partial.replay_tv.dof_strength > 0.5);
    }
}
