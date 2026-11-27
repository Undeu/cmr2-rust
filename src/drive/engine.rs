use super::physics::STEP;
use serde::Deserialize;

pub(super) const IDLE_RPM: f32 = 1_100.0;
pub(super) const REDLINE_RPM: f32 = 7_650.0;
pub(super) const INVERSE_INERTIA: f32 = 1.0 / 0.24; // Crank, flywheel and clutch cover
pub(super) const RPM_PER_RADIAN: f32 = 60.0 / std::f32::consts::TAU;
const LIMITER_HOLD_S: f32 = 0.09;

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

#[derive(Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct EngineSpec {
    pub idle_rpm: f32,
    pub redline_rpm: f32,
    pub inertia_kg_m2: f32,
    pub turbo: bool,
    pub torque_nm: [[f32; 2]; 10],
}

impl Default for EngineSpec {
    fn default() -> Self {
        Self {
            idle_rpm: IDLE_RPM,
            redline_rpm: REDLINE_RPM,
            inertia_kg_m2: 1.0 / INVERSE_INERTIA,
            turbo: true,
            torque_nm: TORQUE_CURVE,
        }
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
            0.18
        } else {
            0.25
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
}

fn torque_at(curve: &[[f32; 2]], rpm: f32) -> f32 {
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
}
