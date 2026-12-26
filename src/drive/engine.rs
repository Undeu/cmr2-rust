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
            torque_nm: TORQUE_CURVE,
        }
    }
}

impl EngineSpec {
    pub fn validate(&self) -> Result<(), String> {
        let positive = |v: f32| v.is_finite() && v > 0.0;
        let nonnegative = |v: f32| v.is_finite() && v >= 0.0;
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
            spec,
        }
    }

    pub fn rpm(self) -> f32 {
        self.spin * RPM_PER_RADIAN
    }

    pub fn step(&mut self, throttle: f32, cut: bool, launch_rpm: Option<f32>) {
        let rpm = self.rpm();
        let limit = self.spec.redline_rpm;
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
            self.spec.turbo_decay_s.unwrap_or(DEFAULT_TURBO_DECAY_S)
        };
        self.boost += (boost_target - self.boost) * (1.0 - (-STEP / time_constant).exp());

        let friction =
            (12.0 + 0.003 * rpm + 0.000_000_35 * rpm * rpm) * (self.spin / 15.0).clamp(-1.0, 1.0);
        let pumping = (12.0 + 0.0015 * rpm.max(0.0)) * (self.spin / 15.0).clamp(-1.0, 1.0);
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
}
