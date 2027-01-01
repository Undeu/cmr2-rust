use super::physics::STEP;
use serde::Deserialize;

pub(super) const IDLE_RPM: f32 = 1_100.0;
pub(super) const REDLINE_RPM: f32 = 7_650.0;
pub(super) const INVERSE_INERTIA: f32 = 1.0 / 0.24; // Crank, flywheel and clutch cover
pub(super) const RPM_PER_RADIAN: f32 = 60.0 / std::f32::consts::TAU;
const LIMITER_HOLD_S: f32 = 0.09;
const DEFAULT_TURBO_SPOOL_S: f32 = 0.18;
const DEFAULT_TURBO_DECAY_S: f32 = 0.25;

// Estimated full-load 206 WRC turbo curve, anchored to roughly 300 bhp.
// The second column is the net torque after engine friction.
const TORQUE_CURVE: [[f32; 2]; 10] = [
    [0.0, 0.0],
    [1_100.0, 145.0],
    [1_800.0, 260.0],
    [2_600.0, 390.0],
    [3_500.0, 505.0],
    [4_000.0, 500.0],
    [4_500.0, 463.0],
    [5_250.0, 407.0],
    [6_200.0, 344.0],
    [7_650.0, 260.0],
];

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum AntiLagMode {
    Off,
    SparkCut,
    RecircBypass,
    #[default]
    ThrottleKick,
    FreshAir,
}

impl AntiLagMode {
    pub(super) const ALL: [Self; 5] = [
        Self::Off,
        Self::SparkCut,
        Self::RecircBypass,
        Self::ThrottleKick,
        Self::FreshAir,
    ];

    pub(super) fn label(self) -> &'static str {
        match self {
            Self::Off => "OFF",
            Self::SparkCut => "SPARK",
            Self::RecircBypass => "BYPASS",
            Self::ThrottleKick => "THROTTLE",
            Self::FreshAir => "FRESH AIR",
        }
    }

    pub(super) fn badge(self) -> &'static str {
        match self {
            Self::Off => "TURBO",
            Self::SparkCut => "ALS SPARK",
            Self::RecircBypass => "ALS Gr.B",
            Self::ThrottleKick => "ALS WRC",
            Self::FreshAir => "ALS AIR",
        }
    }

    pub(super) fn defaults(self) -> ResolvedAntiLag {
        match self {
            Self::Off => ResolvedAntiLag {
                mode: Self::Off,
                enabled: false,
                trigger_rpm: 5_800.0,
                cutoff_rpm: 3_500.0,
                impulse_gain: 0.0,
                max_boost: 0.0,
                energy_tau_s: 0.075,
                engine_brake_reduction: 0.0,
                decay_scale: 1.0,
                shift_pop_gain: 0.0,
            },
            Self::SparkCut => ResolvedAntiLag {
                mode: Self::SparkCut,
                enabled: true,
                trigger_rpm: 4_500.0,
                cutoff_rpm: 3_100.0,
                impulse_gain: 0.42,
                max_boost: 0.56,
                energy_tau_s: 0.070,
                engine_brake_reduction: 0.06,
                decay_scale: 1.05,
                shift_pop_gain: 0.40,
            },
            Self::RecircBypass => ResolvedAntiLag {
                mode: Self::RecircBypass,
                enabled: true,
                trigger_rpm: 4_600.0,
                cutoff_rpm: 3_000.0,
                impulse_gain: 0.48,
                max_boost: 0.68,
                energy_tau_s: 0.085,
                engine_brake_reduction: 0.12,
                decay_scale: 1.65,
                shift_pop_gain: 0.48,
            },
            Self::ThrottleKick => ResolvedAntiLag {
                mode: Self::ThrottleKick,
                enabled: true,
                trigger_rpm: 4_100.0,
                cutoff_rpm: 2_700.0,
                impulse_gain: 0.65,
                max_boost: 0.78,
                energy_tau_s: 0.075,
                engine_brake_reduction: 0.30,
                decay_scale: 1.08,
                shift_pop_gain: 0.55,
            },
            Self::FreshAir => ResolvedAntiLag {
                mode: Self::FreshAir,
                enabled: true,
                trigger_rpm: 3_800.0,
                cutoff_rpm: 2_400.0,
                impulse_gain: 0.78,
                max_boost: 0.86,
                energy_tau_s: 0.080,
                engine_brake_reduction: 0.08,
                decay_scale: 1.20,
                shift_pop_gain: 0.65,
            },
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct ResolvedAntiLag {
    pub mode: AntiLagMode,
    pub enabled: bool,
    pub trigger_rpm: f32,
    pub cutoff_rpm: f32,
    pub impulse_gain: f32,
    pub max_boost: f32,
    pub energy_tau_s: f32,
    pub engine_brake_reduction: f32,
    pub decay_scale: f32,
    pub shift_pop_gain: f32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize, serde::Serialize)]
#[serde(default, deny_unknown_fields)]
pub(super) struct AntiLagSpec {
    pub mode: AntiLagMode,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub trigger_rpm: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cutoff_rpm: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub impulse_gain: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_boost: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub energy_tau_s: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub engine_brake_reduction: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub decay_scale: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub shift_pop_gain: Option<f32>,
}

#[derive(Clone, Copy, Deserialize, serde::Serialize)]
#[serde(deny_unknown_fields)]
pub(super) struct EngineSpec {
    pub idle_rpm: f32,
    pub redline_rpm: f32,
    pub inertia_kg_m2: f32,
    pub turbo: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub turbo_spool_s: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub turbo_decay_s: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub anti_lag: Option<AntiLagSpec>,
    pub torque_nm: [[f32; 2]; 10],
}

impl Default for EngineSpec {
    fn default() -> Self {
        Self {
            idle_rpm: IDLE_RPM,
            redline_rpm: REDLINE_RPM,
            inertia_kg_m2: 1.0 / INVERSE_INERTIA,
            turbo: true,
            turbo_spool_s: None,
            turbo_decay_s: None,
            anti_lag: None,
            torque_nm: TORQUE_CURVE,
        }
    }
}

impl EngineSpec {
    pub fn resolved_anti_lag(&self) -> ResolvedAntiLag {
        if !self.turbo {
            return AntiLagMode::Off.defaults();
        }
        let spec = self.anti_lag.unwrap_or_default();
        let d = spec.mode.defaults();
        let raw_cutoff = spec.cutoff_rpm.unwrap_or(d.cutoff_rpm);
        let raw_trigger = spec.trigger_rpm.unwrap_or(d.trigger_rpm);
        let cutoff_rpm = raw_cutoff.clamp(self.idle_rpm + 300.0, (self.redline_rpm - 600.0).max(self.idle_rpm + 300.0));
        let trigger_rpm = raw_trigger.clamp(cutoff_rpm + 300.0, (self.redline_rpm - 200.0).max(cutoff_rpm + 300.0));
        ResolvedAntiLag {
            mode: spec.mode,
            enabled: d.enabled,
            trigger_rpm,
            cutoff_rpm,
            impulse_gain: spec.impulse_gain.unwrap_or(d.impulse_gain).clamp(0.0, 3.0),
            max_boost: spec.max_boost.unwrap_or(d.max_boost).clamp(0.0, 1.0),
            energy_tau_s: spec.energy_tau_s.unwrap_or(d.energy_tau_s).clamp(0.005, 0.5),
            engine_brake_reduction: spec
                .engine_brake_reduction
                .unwrap_or(d.engine_brake_reduction)
                .clamp(0.0, 0.75),
            decay_scale: spec.decay_scale.unwrap_or(d.decay_scale).clamp(0.25, 4.0),
            shift_pop_gain: spec.shift_pop_gain.unwrap_or(d.shift_pop_gain).clamp(0.0, 2.0),
        }
    }

    pub fn validate(&self) -> Result<(), String> {
        let positive = |v: f32| v.is_finite() && v > 0.0;
        let nonnegative = |v: f32| v.is_finite() && v >= 0.0;
        let in_range = |v: f32, lo: f32, hi: f32| v.is_finite() && v >= lo && v <= hi;
        if ![self.idle_rpm, self.redline_rpm, self.inertia_kg_m2]
            .into_iter()
            .all(positive)
            || self.redline_rpm <= self.idle_rpm + 400.0
            || !self.torque_nm.into_iter().flatten().all(nonnegative)
            || !self.torque_nm.windows(2).all(|pair| pair[0][0] < pair[1][0])
            || self.turbo_spool_s.is_some_and(|t| !positive(t))
            || self.turbo_decay_s.is_some_and(|t| !positive(t))
        {
            return Err("Régimes, inertie, temps turbo ou courbe moteur invalides".into());
        }
        if let Some(als) = self.anti_lag {
            let d = als.mode.defaults();
            let trigger = als.trigger_rpm.unwrap_or(d.trigger_rpm);
            let cutoff = als.cutoff_rpm.unwrap_or(d.cutoff_rpm);
            if als.trigger_rpm.is_some_and(|v| !positive(v))
                || als.cutoff_rpm.is_some_and(|v| !positive(v))
                || (als.mode != AntiLagMode::Off && cutoff >= trigger)
                || als.impulse_gain.is_some_and(|v| !in_range(v, 0.0, 3.0))
                || als.max_boost.is_some_and(|v| !in_range(v, 0.0, 1.0))
                || als
                    .energy_tau_s
                    .is_some_and(|v| !(v.is_finite() && v > 0.0 && v <= 0.5))
                || als
                    .engine_brake_reduction
                    .is_some_and(|v| !in_range(v, 0.0, 0.75))
                || als.decay_scale.is_some_and(|v| !in_range(v, 0.25, 4.0))
                || als.shift_pop_gain.is_some_and(|v| !in_range(v, 0.0, 2.0))
            {
                return Err("Paramètres anti-lag (ALS) invalides".into());
            }
        }
        Ok(())
    }
}

#[derive(Clone, Copy)]
pub(super) struct Engine {
    pub spin: f32,
    pub boost: f32,
    pub torque: f32,
    pub combustion: f32,
    pub limiter_cut: bool,
    pub limiter_cuts: u32,
    limiter_hold: f32,
    als_energy: f32,
    als_heat: f32,
    als_activity: f32,
    pub spec: EngineSpec,
}

impl Default for Engine {
    fn default() -> Self {
        Self::new(EngineSpec::default())
    }
}

impl Engine {
    pub fn new(spec: EngineSpec) -> Self {
        Self {
            spin: spec.idle_rpm / RPM_PER_RADIAN,
            boost: 0.0,
            torque: 0.0,
            combustion: 0.0,
            limiter_cut: false,
            limiter_cuts: 0,
            limiter_hold: 0.0,
            als_energy: 0.0,
            als_heat: 0.0,
            als_activity: 0.0,
            spec,
        }
    }

    pub fn rpm(self) -> f32 {
        self.spin * RPM_PER_RADIAN
    }

    pub fn inject_als_impulse(&mut self, impulse: f32) {
        if !self.spec.turbo || !impulse.is_finite() || impulse <= 0.0 {
            return;
        }
        let als = self.spec.resolved_anti_lag();
        if !als.enabled || als.impulse_gain <= 0.0 {
            return;
        }
        self.als_energy = (self.als_energy + impulse * als.impulse_gain).clamp(0.0, 1.4);
    }

    pub fn reset_als(&mut self) {
        self.als_energy = 0.0;
        self.als_heat = 0.0;
        self.als_activity = 0.0;
    }

    pub fn als_activity(&self) -> f32 {
        self.als_activity
    }

    pub fn als_heat(&self) -> f32 {
        self.als_heat
    }

    pub fn step(&mut self, throttle: f32, cut: bool, launch_rpm: Option<f32>) {
        let rpm = self.rpm();
        let limit = self.spec.redline_rpm;
        let als = self.spec.resolved_anti_lag();
        if cut || throttle <= 0.05 || launch_rpm.is_some() {
            self.limiter_cut = false;
        } else if self.limiter_cut {
            self.limiter_hold -= STEP;
            self.limiter_cut = self.limiter_hold > 0.0 || rpm > limit - 110.0;
        } else if rpm >= limit {
            self.limiter_cut = true;
            self.limiter_hold = LIMITER_HOLD_S;
            self.limiter_cuts = self.limiter_cuts.wrapping_add(1);
        }
        let airflow = throttle * (1.35 - 0.35 * throttle);
        self.combustion = if cut || self.limiter_cut {
            0.0
        } else {
            airflow
        };
        let boost_target = if self.spec.turbo {
            throttle.sqrt() * ((rpm - 1_000.0) / 2_350.0).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let time_constant = if boost_target > self.boost {
            self.spec.turbo_spool_s.unwrap_or(DEFAULT_TURBO_SPOOL_S)
        } else {
            let base_decay = self.spec.turbo_decay_s.unwrap_or(DEFAULT_TURBO_DECAY_S);
            if self.spec.turbo
                && als.enabled
                && rpm >= als.cutoff_rpm
                && (self.als_energy > 0.005 || als.decay_scale > 1.01)
            {
                base_decay * als.decay_scale
            } else {
                base_decay
            }
        };
        self.boost += (boost_target - self.boost) * (1.0 - (-STEP / time_constant).exp());

        if self.spec.turbo && als.enabled {
            let tau = als.energy_tau_s.max(STEP);
            let drain = self.als_energy * (1.0 - (-STEP / tau).exp());
            self.als_energy = (self.als_energy - drain).max(0.0);

            let raw_activity = (self.als_energy / 0.25).clamp(0.0, 1.0);
            self.als_activity += (raw_activity - self.als_activity) * (1.0 - (-STEP / 0.045).exp());

            let load_heat = 0.12 * self.combustion * ((rpm - 2_000.0) / 5_000.0).clamp(0.0, 1.0);
            let als_bang_heat = 0.38 * self.als_activity;
            self.als_heat =
                (self.als_heat + STEP * (load_heat + als_bang_heat - self.als_heat / 9.0))
                    .clamp(0.0, 1.0);

            let rpm_factor = ((rpm - 1_400.0) / 3_400.0).clamp(0.0, 1.0).powf(0.75);
            let als_ceiling = als.max_boost * rpm_factor;
            let thermal_eff = 0.82 + 0.18 * self.als_heat;
            let thermal_guard = 1.0 - 0.35 * ((self.als_heat - 0.92) / 0.08).clamp(0.0, 1.0);
            if drain > 0.0 && self.boost < als_ceiling {
                let gain_eff = (0.45 + 0.55 * rpm_factor) * thermal_eff * thermal_guard;
                self.boost = (self.boost + drain * gain_eff).min(als_ceiling);
            }
        } else if !self.spec.turbo {
            self.reset_als();
        } else {
            let decay = 1.0 - (-STEP / 0.06).exp();
            self.als_energy *= 1.0 - decay;
            self.als_activity *= 1.0 - decay;
            self.als_heat = (self.als_heat - STEP * (self.als_heat / 9.0)).clamp(0.0, 1.0);
        }

        let friction =
            (12.0 + 0.003 * rpm + 0.000_000_35 * rpm * rpm) * (self.spin / 15.0).clamp(-1.0, 1.0);
        let als_pumping_scale = if self.spec.turbo && als.enabled {
            1.0 - als.engine_brake_reduction * self.als_activity
        } else {
            1.0
        };
        let pumping =
            (12.0 + 0.0015 * rpm.max(0.0)) * (self.spin / 15.0).clamp(-1.0, 1.0) * als_pumping_scale;
        // The idle governor supplies torque. It cannot impose a crank speed.
        let idle = ((self.spec.idle_rpm - rpm) * 0.34 + 29.4).clamp(0.0, 85.0);
        let full_load = torque_at(&self.spec.torque_nm, rpm.max(0.0)) + friction;
        let boost_factor = if self.spec.turbo {
            0.72 + 0.28 * self.boost
        } else {
            1.0
        };
        if let Some(target) = launch_rpm {
            // Use just enough combustion torque to reach or sustain the target.
            let target_torque = (target - rpm) / RPM_PER_RADIAN * self.spec.inertia_kg_m2 / STEP;
            let required =
                (target_torque + pumping + friction - idle) / (full_load * boost_factor + pumping);
            self.combustion = self.combustion.min(required.max(0.0));
        }
        self.torque = self.combustion * full_load * boost_factor + idle
            - pumping * (1.0 - self.combustion)
            - friction;
        self.spin += STEP * self.inertia_inverse() * self.torque;
    }

    pub fn inertia_inverse(&self) -> f32 {
        1.0 / self.spec.inertia_kg_m2
    }

    pub fn audio_load(&self) -> f32 {
        if self.limiter_cut {
            1.0
        } else {
            // Invert airflow curve: combustion = throttle * (1.35 - 0.35 * throttle).
            let c = self.combustion.clamp(0.0, 1.0);
            ((1.35 - (1.8225 - 1.40 * c).max(0.0).sqrt()) / 0.70).clamp(0.0, 1.0)
        }
    }
}

pub(super) fn torque_at(curve: &[[f32; 2]], rpm: f32) -> f32 {
    for pair in curve.windows(2) {
        let [[start, low], [end, high]] = [pair[0], pair[1]];
        if rpm < end {
            return low + (high - low) * (rpm - start) / (end - start);
        }
    }
    curve[curve.len() - 1][1]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn limiter_repeatedly_cuts_and_restores_combustion_at_full_throttle() {
        let mut engine = Engine::default();
        engine.spin = (REDLINE_RPM - 90.0) / RPM_PER_RADIAN;
        let mut cut_starts = Vec::new();
        for tick in 0..240 {
            let was_cut = engine.limiter_cut;
            engine.step(1.0, false, None);
            if engine.limiter_cut {
                assert_eq!(engine.combustion, 0.0);
                assert!(engine.torque < 0.0);
                if !was_cut {
                    cut_starts.push(tick);
                }
            } else {
                assert_eq!(engine.combustion, 1.0);
            }
            assert!((REDLINE_RPM - 400.0..=REDLINE_RPM + 120.0).contains(&engine.rpm()));
        }
        assert!((10..=18).contains(&cut_starts.len()));
        assert!(cut_starts.windows(2).all(|pair| pair[1] - pair[0] >= 12));
        let cuts = engine.limiter_cuts;
        engine.step(1.0, true, None);
        assert!(!engine.limiter_cut);
        assert_eq!(engine.limiter_cuts, cuts);
    }

    #[test]
    fn engine_spec_validation_checks_torque_monotonicity_and_turbo_times() {
        assert!(EngineSpec::default().validate().is_ok());

        let mut non_monotonic = EngineSpec::default();
        non_monotonic.torque_nm[4][0] = non_monotonic.torque_nm[3][0];
        assert!(non_monotonic.validate().is_err());

        let mut reversed = EngineSpec::default();
        reversed.torque_nm[5][0] = reversed.torque_nm[4][0] - 100.0;
        assert!(reversed.validate().is_err());

        let mut negative_torque = EngineSpec::default();
        negative_torque.torque_nm[2][1] = -5.0;
        assert!(negative_torque.validate().is_err());

        let mut bad_redline = EngineSpec::default();
        bad_redline.redline_rpm = bad_redline.idle_rpm + 300.0;
        assert!(bad_redline.validate().is_err());

        let mut bad_spool = EngineSpec::default();
        bad_spool.turbo_spool_s = Some(0.0);
        assert!(bad_spool.validate().is_err());

        let mut bad_decay = EngineSpec::default();
        bad_decay.turbo_decay_s = Some(-0.1);
        assert!(bad_decay.validate().is_err());

        let mut fast_turbo = EngineSpec::default();
        fast_turbo.turbo_spool_s = Some(0.05);
        fast_turbo.turbo_decay_s = Some(0.40);
        assert!(fast_turbo.validate().is_ok());

        let mut slow_engine = Engine::default();
        let mut fast_engine = Engine::new(fast_turbo);
        slow_engine.spin = 4_000.0 / RPM_PER_RADIAN;
        fast_engine.spin = 4_000.0 / RPM_PER_RADIAN;
        for _ in 0..10 {
            slow_engine.step(1.0, false, None);
            fast_engine.step(1.0, false, None);
        }
        assert!(fast_engine.boost > slow_engine.boost);
    }

    #[test]
    fn anti_lag_spec_validation_and_defaults_cover_all_modes() {
        for mode in AntiLagMode::ALL {
            let spec = EngineSpec {
                anti_lag: Some(AntiLagSpec {
                    mode,
                    ..AntiLagSpec::default()
                }),
                ..EngineSpec::default()
            };
            assert!(spec.validate().is_ok(), "mode {mode:?} should validate");
            let json = serde_json::to_string(&spec).unwrap();
            let roundtrip: EngineSpec = serde_json::from_str(&json).unwrap();
            assert_eq!(roundtrip.anti_lag.unwrap().mode, mode);
        }

        // Existing car.json without anti_lag defaults to ThrottleKick for turbo and Off for NA.
        let turbo_default = EngineSpec::default().resolved_anti_lag();
        assert_eq!(turbo_default.mode, AntiLagMode::ThrottleKick);
        assert!(turbo_default.enabled);
        let na_spec = EngineSpec {
            turbo: false,
            ..EngineSpec::default()
        };
        assert!(!na_spec.resolved_anti_lag().enabled);
        assert_eq!(na_spec.resolved_anti_lag().mode, AntiLagMode::Off);

        // Invalid AntiLagSpec values are rejected.
        let mut bad = EngineSpec::default();
        bad.anti_lag = Some(AntiLagSpec {
            mode: AntiLagMode::ThrottleKick,
            trigger_rpm: Some(2_500.0),
            cutoff_rpm: Some(3_000.0),
            ..AntiLagSpec::default()
        });
        assert!(bad.validate().is_err());

        bad.anti_lag = Some(AntiLagSpec {
            max_boost: Some(1.2),
            ..AntiLagSpec::default()
        });
        assert!(bad.validate().is_err());

        bad.anti_lag = Some(AntiLagSpec {
            energy_tau_s: Some(0.0),
            ..AntiLagSpec::default()
        });
        assert!(bad.validate().is_err());

        bad.anti_lag = Some(AntiLagSpec {
            engine_brake_reduction: Some(0.9),
            ..AntiLagSpec::default()
        });
        assert!(bad.validate().is_err());
    }

    #[test]
    fn als_impulses_maintain_boost_modulate_by_rpm_and_ignore_na() {
        let mut no_als = Engine::new(EngineSpec {
            anti_lag: Some(AntiLagSpec {
                mode: AntiLagMode::Off,
                ..AntiLagSpec::default()
            }),
            ..EngineSpec::default()
        });
        let mut als = Engine::default();
        no_als.spin = 5_500.0 / RPM_PER_RADIAN;
        als.spin = 5_500.0 / RPM_PER_RADIAN;
        no_als.boost = 0.90;
        als.boost = 0.90;

        let mut als_boosts = Vec::new();
        for tick in 0..180 {
            if tick % 18 == 0 {
                als.inject_als_impulse(0.60);
                no_als.inject_als_impulse(0.60);
            }
            als.step(0.0, false, None);
            no_als.step(0.0, false, None);
            if tick >= 48 {
                als_boosts.push(als.boost);
            }
        }
        let avg_als = als_boosts.iter().sum::<f32>() / als_boosts.len() as f32;
        assert!(avg_als > 0.35, "expected ALS avg boost > 0.35, got {avg_als:.3}");
        assert!(als.boost > 0.30, "expected ALS end boost > 0.30, got {:.3}", als.boost);
        assert!(no_als.boost < 0.02, "expected Off mode boost < 0.02, got {:.3}", no_als.boost);

        // Low-RPM ceiling prevents small bangs from saturating boost.
        let mut low_rpm = Engine::default();
        let mut high_rpm = Engine::default();
        low_rpm.spin = 2_400.0 / RPM_PER_RADIAN;
        high_rpm.spin = 5_500.0 / RPM_PER_RADIAN;
        for _ in 0..40 {
            low_rpm.inject_als_impulse(1.0);
            high_rpm.inject_als_impulse(1.0);
            low_rpm.step(0.0, false, None);
            high_rpm.step(0.0, false, None);
        }
        assert!(low_rpm.boost < 0.45, "low RPM boost should stay bounded, got {:.3}", low_rpm.boost);
        assert!(high_rpm.boost > low_rpm.boost + 0.25);

        // Naturally aspirated engine ignores ALS completely.
        let mut na = Engine::new(EngineSpec {
            turbo: false,
            anti_lag: Some(AntiLagSpec {
                mode: AntiLagMode::FreshAir,
                ..AntiLagSpec::default()
            }),
            ..EngineSpec::default()
        });
        let mut na_ref = Engine::new(EngineSpec {
            turbo: false,
            ..EngineSpec::default()
        });
        na.spin = 5_000.0 / RPM_PER_RADIAN;
        na_ref.spin = 5_000.0 / RPM_PER_RADIAN;
        for _ in 0..30 {
            na.inject_als_impulse(1.0);
            na.step(0.0, false, None);
            na_ref.step(0.0, false, None);
        }
        assert_eq!(na.boost, 0.0);
        assert_eq!(na.als_activity(), 0.0);
        assert_eq!(na.torque, na_ref.torque);
    }

    #[test]
    fn als_architectures_differentiate_engine_braking_and_recirc_decay() {
        let make = |mode| {
            let mut e = Engine::new(EngineSpec {
                anti_lag: Some(AntiLagSpec {
                    mode,
                    ..AntiLagSpec::default()
                }),
                ..EngineSpec::default()
            });
            e.spin = 5_200.0 / RPM_PER_RADIAN;
            e.boost = 0.85;
            e
        };
        let mut off = make(AntiLagMode::Off);
        let mut recirc = make(AntiLagMode::RecircBypass);

        // Pure decay check (no bang injection): RecircBypass holds boost longer than Off.
        for _ in 0..30 {
            off.step(0.0, false, None);
            recirc.step(0.0, false, None);
        }
        assert!(
            recirc.boost > off.boost + 0.10,
            "RecircBypass ({:.3}) should decay slower than Off ({:.3})",
            recirc.boost,
            off.boost
        );

        // Active banging at the same RPM: ThrottleKick reduces off-throttle negative torque more than FreshAir & Off.
        let mut off_brake = make(AntiLagMode::Off);
        let mut fresh_air = make(AntiLagMode::FreshAir);
        let mut throttle_kick = make(AntiLagMode::ThrottleKick);
        for _ in 0..20 {
            off_brake.inject_als_impulse(0.8);
            fresh_air.inject_als_impulse(0.8);
            throttle_kick.inject_als_impulse(0.8);
            off_brake.step(0.0, false, None);
            fresh_air.step(0.0, false, None);
            throttle_kick.step(0.0, false, None);
        }
        assert!(
            throttle_kick.torque > fresh_air.torque && fresh_air.torque > off_brake.torque,
            "expected torque order throttle_kick ({:.2}) > fresh_air ({:.2}) > off ({:.2})",
            throttle_kick.torque,
            fresh_air.torque,
            off_brake.torque
        );
    }
}
