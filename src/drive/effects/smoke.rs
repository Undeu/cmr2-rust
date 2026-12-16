#[allow(unused_imports)]
use super::*;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(in crate::drive) enum SmokeKind {
    GravelDust,
    SnowPlume,
    MudMist,
    WaterMist,
    TireSmoke,
    RadiatorSteam,
    TurboOilSmoke,
    ElectricalSmoke,
    ExhaustSmoke,
    ImpactDust,
}

#[derive(Clone, Copy)]
pub(super) struct SmokeProfile {
    /// Target vertical drift velocity (negative = settling, positive = thermal rise).
    pub(super) terminal_vy: f32,
    /// If true, vertical buoyancy decays over lifetime (hot steam/smoke cools down).
    pub(super) thermal_decay: bool,
    /// Horizontal aerodynamic drag coefficient (1/s).
    pub(super) drag: f32,
    /// Vertical damping toward terminal_vy (1/s).
    pub(super) v_drag: f32,
    /// Normalized age where smooth fade-in completes.
    pub(super) fade_in_end: f32,
    /// Normalized age where S-curve fade-out begins.
    pub(super) fade_out_start: f32,
    /// Non-linear radius expansion exponent (>1 expands faster early, tapers later).
    pub(super) growth_exp: f32,
    /// Volume dilution exponent applied to (r0 / radius)^dilution_exp.
    pub(super) dilution_exp: f32,
    /// Aerodynamic coupling strength to car rear wake & twin vortices.
    pub(super) wake_coupling: f32,
    /// Henyey-Greenstein forward-scattering anisotropy g.
    pub(super) scatter_g: f32,
    /// Lateral spread strength when descending puffs contact terrain.
    pub(super) ground_rollout: f32,
}

impl SmokeKind {
    pub(super) fn profile(self) -> SmokeProfile {
        match self {
            Self::GravelDust => SmokeProfile {
                terminal_vy: -0.32,
                thermal_decay: false,
                drag: 1.75,
                v_drag: 1.85,
                fade_in_end: 0.07,
                fade_out_start: 0.16,
                growth_exp: 2.4,
                dilution_exp: 0.20,
                wake_coupling: 1.10,
                scatter_g: 0.42,
                ground_rollout: 0.85,
            },
            Self::SnowPlume => SmokeProfile {
                terminal_vy: -0.78,
                thermal_decay: false,
                drag: 2.00,
                v_drag: 2.00,
                fade_in_end: 0.06,
                fade_out_start: 0.18,
                growth_exp: 2.3,
                dilution_exp: 0.18,
                wake_coupling: 1.20,
                scatter_g: 0.60,
                ground_rollout: 0.72,
            },
            Self::MudMist => SmokeProfile {
                terminal_vy: -1.55,
                thermal_decay: false,
                drag: 2.15,
                v_drag: 2.40,
                fade_in_end: 0.05,
                fade_out_start: 0.15,
                growth_exp: 2.0,
                dilution_exp: 0.20,
                wake_coupling: 0.60,
                scatter_g: 0.28,
                ground_rollout: 0.45,
            },
            Self::WaterMist => SmokeProfile {
                terminal_vy: -0.45,
                thermal_decay: false,
                drag: 2.35,
                v_drag: 2.00,
                fade_in_end: 0.06,
                fade_out_start: 0.12,
                growth_exp: 2.2,
                dilution_exp: 0.22,
                wake_coupling: 1.15,
                scatter_g: 0.62,
                ground_rollout: 0.55,
            },
            Self::TireSmoke => SmokeProfile {
                terminal_vy: 0.22,
                thermal_decay: true,
                drag: 1.80,
                v_drag: 1.65,
                fade_in_end: 0.08,
                fade_out_start: 0.20,
                growth_exp: 2.2,
                dilution_exp: 0.20,
                wake_coupling: 0.90,
                scatter_g: 0.50,
                ground_rollout: 0.60,
            },
            Self::RadiatorSteam => SmokeProfile {
                terminal_vy: 1.85,
                thermal_decay: true,
                drag: 2.40,
                v_drag: 2.10,
                fade_in_end: 0.08,
                fade_out_start: 0.18,
                growth_exp: 2.0,
                dilution_exp: 0.22,
                wake_coupling: 0.30,
                scatter_g: 0.60,
                ground_rollout: 0.15,
            },
            Self::TurboOilSmoke => SmokeProfile {
                terminal_vy: -0.18,
                thermal_decay: false,
                drag: 1.50,
                v_drag: 1.45,
                fade_in_end: 0.10,
                fade_out_start: 0.28,
                growth_exp: 2.1,
                dilution_exp: 0.16,
                wake_coupling: 1.10,
                scatter_g: 0.32,
                ground_rollout: 0.70,
            },
            Self::ElectricalSmoke => SmokeProfile {
                terminal_vy: 0.95,
                thermal_decay: true,
                drag: 2.20,
                v_drag: 1.90,
                fade_in_end: 0.06,
                fade_out_start: 0.22,
                growth_exp: 1.9,
                dilution_exp: 0.20,
                wake_coupling: 0.40,
                scatter_g: 0.18,
                ground_rollout: 0.20,
            },
            Self::ExhaustSmoke => SmokeProfile {
                terminal_vy: 0.18,
                thermal_decay: true,
                drag: 2.10,
                v_drag: 1.80,
                fade_in_end: 0.08,
                fade_out_start: 0.15,
                growth_exp: 2.1,
                dilution_exp: 0.24,
                wake_coupling: 0.95,
                scatter_g: 0.40,
                ground_rollout: 0.35,
            },
            Self::ImpactDust => SmokeProfile {
                terminal_vy: -0.50,
                thermal_decay: false,
                drag: 1.85,
                v_drag: 1.75,
                fade_in_end: 0.05,
                fade_out_start: 0.20,
                growth_exp: 2.3,
                dilution_exp: 0.20,
                wake_coupling: 0.50,
                scatter_g: 0.38,
                ground_rollout: 0.65,
            },
        }
    }
}

pub(super) struct SmokePuff {
    pub(super) position: Vec3,
    pub(super) previous: Vec3,
    pub(super) velocity: Vec3,
    pub(super) r0: f32,
    pub(super) r_max: f32,
    pub(super) life: f32,
    pub(super) age: f32,
    pub(super) tile: usize,
    pub(super) color: Color,
    pub(super) kind: SmokeKind,
    pub(super) angle: f32,
    pub(super) spin: f32,
    pub(super) turbulence: f32,
    pub(super) seed: f32,
    pub(super) ground_y: f32,
}

impl SmokePuff {
    #[inline]
    pub(super) fn normalized_age(&self) -> f32 {
        (self.age / self.life).clamp(0.0, 1.0)
    }

    #[inline]
    pub(super) fn radius(&self) -> f32 {
        let t = self.normalized_age();
        let profile = self.kind.profile();
        let u = 1.0 - (1.0 - t).powf(profile.growth_exp);
        self.r0 + (self.r_max - self.r0) * u
    }

    #[inline]
    pub(super) fn opacity(&self) -> f32 {
        let t = self.normalized_age();
        let profile = self.kind.profile();
        let fade_in = smootherstep(0.0, profile.fade_in_end, t);
        let fade_out = 1.0 - smootherstep(profile.fade_out_start, 1.0, t);
        let rad = self.radius().max(self.r0);
        let dilution = (self.r0 / rad).powf(profile.dilution_exp);
        (self.color.a * fade_in * fade_out * dilution).clamp(0.0, 0.96)
    }

    #[inline]
    pub(super) fn dissolve(&self) -> f32 {
        smootherstep(0.16, 1.0, self.normalized_age())
    }
}
