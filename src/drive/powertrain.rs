use super::{
    CarSetup,
    damage::DamageEffects,
    engine::{Engine, EngineSpec, RPM_PER_RADIAN},
    physics::{Controls, STEP},
    tarmac_hard,
    tire::WheelRotation,
};

// FIA A-5604 03/02 VO, p. 2, first dog gearset. Reverse has an idler.
const GEARS: [f32; 6] = [
    36.0 / 12.0,
    30.0 / 14.0,
    29.0 / 18.0,
    25.0 / 19.0,
    19.0 / 17.0,
    24.0 / 25.0,
];
const REVERSE: f32 = -34.0 / 12.0;
// 03/02 VO p. 1 optional primary pair, 02/01 WR pp. 15, 20 bevel and final drives.
const PRIMARY: f32 = (21.0 / 24.0) * (18.0 / 19.0);
const FINAL_DRIVE: f32 = (46.0 / 14.0) * (26.0 / 16.0);

// Estimated gravel calibration. The four differential outputs are expressed
// at wheel speed and include the reflected inertia of the final drives/shafts.
const INPUT_INERTIA: f32 = 0.032;
const OUTPUT_INERTIA: [f32; 4] = [0.32, 0.32, 0.37, 0.37];
const SHAFT_RATE: f32 = 8_000.0; // N·m/rad
const SHAFT_DAMPING: f32 = 38.0; // N·m·s/rad
const CLUTCH_CAPACITY: f32 = 690.0;
const CLUTCH_AMBIENT: f32 = 26.0;
const CLUTCH_HEAT_CAPACITY: f32 = 1_800.0; // J/K, lumped plates and adjacent mass
const MANUAL_SHIFT_BUFFER_S: f32 = 0.14;
const LAUNCH_RPM: f32 = 4_200.0;
const LAUNCH_RELEASE_TICKS: u8 = 30;
const LAUNCH_IDLE_CLUTCH: f32 = 0.07;
// Pedal travel, upshift fraction of redline_rpm in the current gear,
// downshift fraction of redline_rpm in the lower gear.
const AUTO_SHIFT_POINTS: [(f32, f32, f32); 4] = [
    (
        0.0,
        3_000.0 / super::engine::REDLINE_RPM,
        2_300.0 / super::engine::REDLINE_RPM,
    ),
    (
        0.2,
        3_500.0 / super::engine::REDLINE_RPM,
        2_900.0 / super::engine::REDLINE_RPM,
    ),
    (
        0.5,
        5_000.0 / super::engine::REDLINE_RPM,
        3_800.0 / super::engine::REDLINE_RPM,
    ),
    (
        1.0,
        7_100.0 / super::engine::REDLINE_RPM,
        4_700.0 / super::engine::REDLINE_RPM,
    ),
];
const SERVICE_BRAKE_GAIN: f32 = 6.58; // Equivalent wheel torque per kg and meter of radius.
const HANDBRAKE_TORQUE: f32 = 1_380.0;

const AWD: [f32; 4] = [0.25; 4];
const FWD: [f32; 4] = [0.5, 0.5, 0.0, 0.0];
const RWD: [f32; 4] = [0.0, 0.0, 0.5, 0.5];
const CENTRE: [f32; 4] = [0.5, 0.5, -0.5, -0.5];
const FRONT: [f32; 4] = [1.0, -1.0, 0.0, 0.0];
const REAR: [f32; 4] = [0.0, 0.0, 1.0, -1.0];

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Deserialize, serde::Serialize)]
#[serde(rename_all = "lowercase")]
pub(super) enum DriveLayout {
    Awd,
    Rwd,
    Fwd,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Deserialize, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum GearboxType {
    HPatternSync,
    HPatternDog,
    #[default]
    SequentialDog,
    PaddleSemiAuto,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct GearboxPreset {
    pub shift_time_s: f32,
    pub reengage_time_s: f32,
    pub cross_gate_penalty_s: f32,
    pub timing_jitter: f32,
    pub flat_shift_cut: bool,
    pub clutch_engage_rate: f32,
    pub blip_imperfection: f32,
    pub blip_strength: f32,
}

impl GearboxType {
    pub const ALL: [Self; 4] = [
        Self::HPatternSync,
        Self::HPatternDog,
        Self::SequentialDog,
        Self::PaddleSemiAuto,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::HPatternSync => "Boîte H Synchro",
            Self::HPatternDog => "Boîte H Crabots",
            Self::SequentialDog => "Séquentielle",
            Self::PaddleSemiAuto => "Palettes WRC",
        }
    }

    pub fn defaults(self) -> GearboxPreset {
        match self {
            Self::HPatternSync => GearboxPreset {
                shift_time_s: 0.240,
                reengage_time_s: 0.095,
                cross_gate_penalty_s: 0.065,
                timing_jitter: 0.15,
                flat_shift_cut: false,
                clutch_engage_rate: 10.0,
                blip_imperfection: 0.12,
                blip_strength: 0.65,
            },
            Self::HPatternDog => GearboxPreset {
                shift_time_s: 0.155,
                reengage_time_s: 0.055,
                cross_gate_penalty_s: 0.055,
                timing_jitter: 0.14,
                flat_shift_cut: false,
                clutch_engage_rate: 17.5,
                blip_imperfection: 0.08,
                blip_strength: 0.85,
            },
            Self::SequentialDog => GearboxPreset {
                shift_time_s: 0.095,
                reengage_time_s: 0.032,
                cross_gate_penalty_s: 0.0,
                timing_jitter: 0.05,
                flat_shift_cut: true,
                clutch_engage_rate: 28.0,
                blip_imperfection: 0.035,
                blip_strength: 0.95,
            },
            Self::PaddleSemiAuto => GearboxPreset {
                shift_time_s: 0.062,
                reengage_time_s: 0.022,
                cross_gate_penalty_s: 0.0,
                timing_jitter: 0.015,
                flat_shift_cut: true,
                clutch_engage_rate: 42.0,
                blip_imperfection: 0.01,
                blip_strength: 1.0,
            },
        }
    }
}

#[derive(Clone, Copy, Default, serde::Deserialize, serde::Serialize)]
#[serde(default, deny_unknown_fields)]
pub(super) struct ShiftProfile {
    pub gearbox_type: GearboxType,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shift_time_s: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reengage_time_s: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub auto_shift_points: Option<[(f32, f32, f32); 4]>,
}

impl ShiftProfile {
    pub(super) fn resolved_shift_time_s(&self) -> f32 {
        self.shift_time_s
            .unwrap_or_else(|| self.gearbox_type.defaults().shift_time_s)
    }

    pub(super) fn resolved_reengage_time_s(&self) -> f32 {
        self.reengage_time_s
            .unwrap_or_else(|| self.gearbox_type.defaults().reengage_time_s)
    }
}

#[derive(Clone, Copy, serde::Deserialize, serde::Serialize)]
#[serde(default, deny_unknown_fields)]
pub(super) struct CentreDifferentialSpec {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub front_torque_share: Option<f32>,
    pub max_lock_nm: f32,
    pub base_pressure: f32,
    pub throttle_gain: f32,
    pub brake_release: f32,
    pub handbrake_disconnect: bool,
}

impl Default for CentreDifferentialSpec {
    fn default() -> Self {
        Self {
            front_torque_share: None,
            max_lock_nm: 165.0,
            base_pressure: 0.08,
            throttle_gain: 0.68,
            brake_release: 0.82,
            handbrake_disconnect: true,
        }
    }
}

#[derive(Clone, Copy, serde::Deserialize, serde::Serialize)]
#[serde(deny_unknown_fields)]
pub(super) struct TransmissionSpec {
    pub layout: DriveLayout,
    pub gears: [f32; 6],
    pub gear_count: i8,
    pub reverse_ratio: f32,
    pub primary_ratio: f32,
    pub final_drive: f32,
    pub clutch_capacity_nm: f32,
    // Differential preload, power ramp and coast ramp, for each axle.
    pub differential: [[f32; 3]; 2],
    #[serde(
        default,
        skip_serializing_if = "Option::is_none",
        alias = "shaft_rate_nm_per_rad"
    )]
    pub shaft_rate: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shift_profile: Option<ShiftProfile>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub centre_differential: Option<CentreDifferentialSpec>,
}

impl Default for TransmissionSpec {
    fn default() -> Self {
        Self {
            layout: DriveLayout::Awd,
            gears: GEARS,
            gear_count: 6,
            reverse_ratio: REVERSE,
            primary_ratio: PRIMARY,
            final_drive: FINAL_DRIVE,
            clutch_capacity_nm: CLUTCH_CAPACITY,
            // Gravel power ramps calibrated from the 206's split-load exits.
            differential: [[24.0, 0.22, 0.035], [41.0, 0.28, 0.06]],
            shaft_rate: None,
            shift_profile: None,
            centre_differential: None,
        }
    }
}

impl TransmissionSpec {
    pub fn validate(&self) -> Result<(), String> {
        let positive = |v: f32| v.is_finite() && v > 0.0;
        let nonnegative = |v: f32| v.is_finite() && v >= 0.0;
        if !(1..=6).contains(&self.gear_count)
            || !self.gears[..self.gear_count as usize]
                .iter()
                .copied()
                .all(positive)
            || ![
                self.primary_ratio,
                self.final_drive,
                self.clutch_capacity_nm,
                -self.reverse_ratio,
            ]
            .into_iter()
            .all(positive)
            || !self.differential.into_iter().flatten().all(nonnegative)
            || self.shaft_rate.is_some_and(|r| !positive(r))
        {
            return Err("Rapports, embrayage, arbres ou différentiels invalides".into());
        }
        if let Some(shift) = self.shift_profile {
            let shift_time = shift.resolved_shift_time_s();
            let reengage_time = shift.resolved_reengage_time_s();
            if !positive(shift_time)
                || !nonnegative(reengage_time)
                || reengage_time > shift_time
            {
                return Err("Temps de passage de boîte invalides".into());
            }
            if let Some(points) = shift.auto_shift_points {
                let pedals_ok = points[0].0 == 0.0
                    && points[3].0 == 1.0
                    && points.windows(2).all(|p| p[0].0 < p[1].0);
                let fractions_ok = points.iter().all(|&(pedal, up, down)| {
                    pedal.is_finite()
                        && up.is_finite()
                        && down.is_finite()
                        && down > 0.0
                        && down < up
                        && up <= 1.0
                });
                if !pedals_ok || !fractions_ok {
                    return Err("Points de passage automatique invalides".into());
                }
            }
        }
        if let Some(centre) = self.centre_differential
            && (centre
                .front_torque_share
                .is_some_and(|share| !share.is_finite() || !(0.05..=0.95).contains(&share))
                || !nonnegative(centre.max_lock_nm)
                || !nonnegative(centre.base_pressure)
                || !nonnegative(centre.throttle_gain)
                || !(0.0..=1.0).contains(&centre.brake_release))
        {
            return Err("Paramètres de différentiel central invalides".into());
        }
        Ok(())
    }

    fn reduction(self, gear: i8) -> f32 {
        let ratio = match gear {
            -1 => self.reverse_ratio,
            0 => 0.0,
            _ => self.gears[gear as usize - 1],
        };
        ratio * self.primary_ratio * self.final_drive
    }
}

#[derive(Clone, Copy)]
pub(super) struct Powertrain {
    pub engine: Engine,
    pub input_spin: f32,
    pub output_spin: [f32; 4],
    pub shaft_twist: [f32; 4],
    pub shaft_torque: [f32; 4],
    pub diff_torque: [f32; 3],
    pub clutch: f32,
    pub clutch_torque: f32,
    pub clutch_temperature: f32,
    pub centre_pressure: f32,
    pub rear_connected: bool,
    pub selected_gear: i8,
    spec: TransmissionSpec,
    service_brake_torque_nm: f32,
    handbrake_torque_nm: f32,
    wheel_inertia: [f32; 2],
    final_drive_scale: f32,
    front_power_share: f32,
    brake_shares: [f32; 4],
    brake_scale: f32,
    shift_remaining: f32,
    shift_duration: f32,
    reconnect_remaining: f32,
    neutral_until: f32,
    blip: bool,
    shift_blip_error: f32,
    shift_counter: u32,
    auto_shift_cooldown: f32,
    auto_last_upshift: bool,
    pending_manual_shift: Option<(i8, f32)>,
    launch_release_ticks: u8,
    gear_lash_angle: f32,
    service_brake_pedal: f32,
}

#[cfg(test)]
impl Default for Powertrain {
    fn default() -> Self {
        Self::new(CarSetup::default())
    }
}

impl Powertrain {
    #[cfg(test)]
    pub fn new(setup: CarSetup) -> Self {
        let default_setup = CarSetup::default();
        let mut spec = TransmissionSpec::default();
        spec.final_drive *= default_setup.final_drive_percent() / 100.0;
        Self::with_specs(
            setup,
            EngineSpec::default(),
            spec,
            Self::reference_brake_torque() * default_setup.brake_power_percent() as f32 / 100.0,
            default_setup.front_brake_percent() as f32 / 100.0,
            None,
            tarmac_hard::INERTIA,
        )
    }

    pub(super) fn reference_brake_torque() -> f32 {
        SERVICE_BRAKE_GAIN * super::suspension::MASS * tarmac_hard::RADIUS
    }

    pub fn with_specs(
        setup: CarSetup,
        engine: EngineSpec,
        spec: TransmissionSpec,
        service_brake_torque_nm: f32,
        front_brake_share: f32,
        handbrake_torque_nm: Option<f32>,
        wheel_inertia: [f32; 2],
    ) -> Self {
        let share = setup.brake_share(front_brake_share);
        let (front_brake, rear_brake) = (share * 0.5, (1.0 - share) * 0.5);
        Self {
            engine: Engine::new(engine),
            input_spin: 0.0,
            output_spin: [0.0; 4],
            shaft_twist: [0.0; 4],
            shaft_torque: [0.0; 4],
            diff_torque: [0.0; 3],
            clutch: 0.0,
            clutch_torque: 0.0,
            clutch_temperature: CLUTCH_AMBIENT,
            centre_pressure: 0.0,
            rear_connected: true,
            selected_gear: 1,
            spec,
            service_brake_torque_nm,
            handbrake_torque_nm: handbrake_torque_nm.unwrap_or(HANDBRAKE_TORQUE),
            wheel_inertia,
            final_drive_scale: setup.final_drive_scale(),
            front_power_share: {
                let base_front = spec
                    .centre_differential
                    .and_then(|c| c.front_torque_share)
                    .unwrap_or(0.50);
                setup.power_share(base_front)
            },
            brake_shares: [front_brake, front_brake, rear_brake, rear_brake],
            brake_scale: setup.brake_scale(),
            shift_remaining: 0.0,
            shift_duration: 0.0,
            reconnect_remaining: 0.0,
            neutral_until: 0.0,
            blip: false,
            shift_blip_error: 1.0,
            shift_counter: 0,
            auto_shift_cooldown: 0.0,
            auto_last_upshift: false,
            pending_manual_shift: None,
            launch_release_ticks: 0,
            gear_lash_angle: 0.0,
            service_brake_pedal: 0.0,
        }
    }
    fn reduction(&self, gear: i8) -> f32 {
        self.spec.reduction(gear) * self.final_drive_scale
    }

    #[cfg(test)]
    pub(super) fn spec(&self) -> TransmissionSpec {
        self.spec
    }

    pub(super) fn live_spec(&self) -> TransmissionSpec {
        let mut s = self.spec;
        s.final_drive *= self.final_drive_scale;
        s
    }

    pub(super) fn live_front_power_share(&self) -> f32 {
        self.front_power_share
    }

    pub(super) fn live_service_brake_torque_nm(&self) -> f32 {
        self.service_brake_torque_nm * self.brake_scale
    }

    pub(super) fn live_front_brake_share(&self) -> f32 {
        (self.brake_shares[0] * 2.0).clamp(0.0, 1.0)
    }

    pub(super) fn live_handbrake_torque_nm(&self) -> f32 {
        self.handbrake_torque_nm
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn apply_live_tuning(
        &mut self,
        engine_spec: EngineSpec,
        transmission_spec: TransmissionSpec,
        front_power_share: f32,
        service_brake_torque_nm: f32,
        front_brake_share: f32,
        handbrake_torque_nm: f32,
    ) {
        let prev_layout = self.spec.layout;
        self.engine.spec = engine_spec;
        if !engine_spec.turbo {
            self.engine.boost = 0.0;
            self.engine.reset_als();
        } else if !engine_spec.resolved_anti_lag().enabled {
            self.engine.reset_als();
        }
        let max_spin = (engine_spec.redline_rpm + 400.0) / RPM_PER_RADIAN;
        if self.engine.spin > max_spin {
            self.engine.spin = max_spin;
        }
        self.spec = transmission_spec;
        self.final_drive_scale = 1.0;
        self.front_power_share = front_power_share.clamp(0.05, 0.95);
        self.service_brake_torque_nm = service_brake_torque_nm.max(100.0);
        self.brake_scale = 1.0;
        let share = front_brake_share.clamp(0.05, 0.95);
        self.brake_shares = [share * 0.5, share * 0.5, (1.0 - share) * 0.5, (1.0 - share) * 0.5];
        self.handbrake_torque_nm = handbrake_torque_nm.max(0.0);
        if self.selected_gear > self.spec.gear_count {
            self.selected_gear = self.spec.gear_count;
        }
        if prev_layout != self.spec.layout {
            self.rear_connected = true;
            self.reconnect_remaining = 0.0;
            for i in 0..4 {
                if !self.driven(i) {
                    self.shaft_twist[i] = 0.0;
                    self.shaft_torque[i] = 0.0;
                }
            }
        }
    }

    pub fn front_setup_shares(&self) -> [f32; 2] {
        [self.carrier_weights()[0] * 2.0, self.brake_shares[0] * 2.0]
    }

    fn carrier_weights(&self) -> [f32; 4] {
        match self.spec.layout {
            DriveLayout::Rwd => return RWD,
            DriveLayout::Fwd => return FWD,
            DriveLayout::Awd => {}
        }
        if self.rear_connected {
            let front = self.front_power_share * 0.5;
            let rear = (1.0 - self.front_power_share) * 0.5;
            [front, front, rear, rear]
        } else {
            FWD
        }
    }

    pub fn gear(self) -> i8 {
        if self.shift_remaining > self.neutral_until {
            0
        } else {
            self.selected_gear
        }
    }

    pub fn is_shifting(self) -> bool {
        self.shift_remaining > 0.0
    }

    /// Actual service braking command (0..=1), independent from the raw brake trigger
    /// when auto-reverse repurposes that trigger as reverse throttle.
    pub fn service_brake_pedal(&self) -> f32 {
        self.service_brake_pedal
    }

    pub fn set_service_brake_pedal(&mut self, value: f32) {
        self.service_brake_pedal = value.clamp(0.0, 1.0);
    }

    fn launch_rpm(&self) -> f32 {
        LAUNCH_RPM * self.engine.spec.redline_rpm / super::engine::REDLINE_RPM
    }

    pub fn stage_start(&mut self, throttle: f32) {
        self.engine.step(throttle, false, Some(self.launch_rpm()));
    }

    pub fn holding_launch_rpm(&self, throttle: f32) -> bool {
        throttle > 0.0
            && (self.engine.rpm() - self.launch_rpm()).abs() <= 1.0
            && self.engine.torque >= -0.01
    }

    pub fn release_start(&mut self) {
        self.launch_release_ticks = LAUNCH_RELEASE_TICKS;
    }

    #[cfg(test)]
    pub fn set_rolling(&mut self, wheel_spin: [f32; 4]) {
        self.output_spin = wheel_spin;
        let spin = dot(self.carrier_weights(), wheel_spin);
        let upshift_limit = self
            .spec
            .shift_profile
            .and_then(|p| p.auto_shift_points)
            .unwrap_or(AUTO_SHIFT_POINTS)[3]
            .1
            * self.engine.spec.redline_rpm;
        let gear = (1..=self.spec.gear_count)
            .find(|&gear| spin * self.reduction(gear) * RPM_PER_RADIAN < upshift_limit)
            .unwrap_or(self.spec.gear_count);
        self.selected_gear = gear;
        self.input_spin = spin * self.reduction(gear);
        self.engine.spin = self
            .input_spin
            .max(self.engine.spec.idle_rpm / RPM_PER_RADIAN);
        self.clutch = engage_while_rolling(self.input_spin * RPM_PER_RADIAN);
    }

    pub fn step(
        &mut self,
        controls: Controls,
        forward_speed: f32,
        vehicle_speed: f32,
        wheel_spin: [f32; 4],
        damage: &DamageEffects,
        mut wheel_response: impl FnMut(usize, &WheelRotation) -> f32,
    ) -> [WheelRotation; 4] {
        self.shift_remaining = (self.shift_remaining - STEP).max(0.0);
        self.auto_shift_cooldown = (self.auto_shift_cooldown - STEP).max(0.0);
        let awd = self.spec.layout == DriveLayout::Awd;
        let centre_diff = self.spec.centre_differential.unwrap_or_default();
        if awd && centre_diff.handbrake_disconnect && controls.handbrake {
            self.rear_connected = false;
            self.reconnect_remaining = 0.18;
        } else if !self.rear_connected {
            self.reconnect_remaining = (self.reconnect_remaining - STEP).max(0.0);
            let axle_slip = dot(CENTRE, self.output_spin).abs();
            // Let the unloaded hydraulic rear connection synchronize before
            // restoring four-wheel drive. A timeout still permits an exit
            // under power when the two axles are on very different surfaces.
            self.rear_connected = axle_slip < 5.0 || self.reconnect_remaining == 0.0;
            if self.rear_connected && axle_slip >= 5.0 {
                self.clutch = self.clutch.min(0.25);
            }
        }
        // The carrier speed and the torque distribution use the same weights.
        let carrier = self.carrier_weights();
        let carrier_spin = dot(carrier, self.output_spin);
        let slow = forward_speed.abs() <= 0.30
            && vehicle_speed < 0.8
            && dot(AWD, wheel_spin.map(f32::abs)) < 8.0;
        let wants_reverse = !controls.brake_only
            && controls.brake > 0.0
            && controls.accelerate <= 0.0
            && !controls.handbrake;
        let wants_forward = controls.accelerate > 0.0;
        if slow && wants_reverse && self.selected_gear > 0 {
            self.shift_to(-1, false, 8.0 * STEP, 4.0 * STEP);
        } else if slow && wants_forward && self.selected_gear < 0 {
            self.shift_to(1, false, 8.0 * STEP, 4.0 * STEP);
        } else if self.selected_gear > 0 {
            self.select_forward_gear(controls, carrier_spin, forward_speed);
        }

        let reverse = self.selected_gear < 0;
        let throttle = if reverse {
            if wants_reverse && forward_speed < 0.30 {
                controls.brake
            } else {
                0.0
            }
        } else {
            controls.accelerate
        };
        let pedal = if reverse {
            if wants_reverse && forward_speed < 0.30 && self.gear() != 0 {
                0.0
            } else {
                controls.brake.max(controls.accelerate)
            }
        } else {
            controls.brake
        };
        self.service_brake_pedal = pedal.clamp(0.0, 1.0);
        // Give the first part of the pedal enough travel for braking in a bend.
        let brake_demand = pedal * (0.45 + 0.55 * pedal);
        let brakes = self.brake_shares.map(|share| {
            share * brake_demand * self.service_brake_torque_nm * self.brake_scale * damage.brake_scale
        });
        let brakes: [f32; 4] = std::array::from_fn(|i| {
            let side = if i % 2 == 0 {
                1.0 + damage.brake_yaw_imbalance
            } else {
                1.0 - damage.brake_yaw_imbalance
            };
            let bearing_drag =
                damage.wheel_bearing_friction_nm[i] * (1.0 + 0.015 * wheel_spin[i].abs());
            (brakes[i] * side.max(0.2))
                + bearing_drag
                + if i >= 2 && controls.handbrake {
                    self.handbrake_torque_nm
                } else {
                    0.0
                }
        });

        let ratio = self.reduction(self.gear());
        let coupled_rpm = carrier_spin * ratio * RPM_PER_RADIAN;
        let slip_rpm = 1_450.0 + 1_650.0 * throttle;
        let takeoff = throttle * ((self.engine.rpm() - slip_rpm + 630.0) / 950.0).clamp(0.0, 1.0);
        let releasing_launch = self.launch_release_ticks > 0 && self.gear() == 1;
        // At green, let the clutch bite even if the engine has fallen back to idle.
        let launch_bite = if releasing_launch && pedal == 0.0 && !controls.handbrake {
            LAUNCH_IDLE_CLUTCH
        } else {
            0.0
        };
        let desired_clutch =
            if ratio == 0.0 || (self.spec.layout == DriveLayout::Rwd && controls.handbrake) {
                0.0
            } else {
                engage_while_rolling(coupled_rpm)
                    .max(takeoff)
                    .max(launch_bite)
            };
        let shift_preset = self
            .spec
            .shift_profile
            .unwrap_or_default()
            .gearbox_type
            .defaults();
        let clutch_rate = if desired_clutch < self.clutch {
            36.0
        } else if releasing_launch {
            4.0
        } else if self.is_shifting() && self.gear() != 0 {
            shift_preset.clutch_engage_rate
        } else {
            15.0
        };
        self.clutch +=
            (desired_clutch - self.clutch).clamp(-clutch_rate * STEP, clutch_rate * STEP);
        self.launch_release_ticks = self.launch_release_ticks.saturating_sub(1);
        let fade = 1.0 - 0.45 * ((self.clutch_temperature - 320.0) / 260.0).clamp(0.0, 1.0);
        let clutch_limit = if ratio == 0.0 {
            0.0
        } else {
            self.clutch * self.spec.clutch_capacity_nm * fade * STEP
        };
        let cut = self.is_shifting();
        let in_neutral = cut && self.gear() == 0;
        let damaged_throttle = (throttle * damage.power_scale).clamp(0.0, 1.0);
        let shift_throttle = if self.blip {
            if in_neutral {
                let neutral_dur = (self.shift_duration - self.neutral_until).max(STEP);
                let u = ((self.shift_duration - self.shift_remaining) / neutral_dur).clamp(0.0, 1.0);
                let base = if shift_preset.flat_shift_cut {
                    0.55
                } else {
                    0.35
                };
                let envelope = (base + (1.0 - base) * (std::f32::consts::PI * u).sin())
                    * shift_preset.blip_strength;
                let target = carrier_spin
                    * self.reduction(self.selected_gear)
                    * RPM_PER_RADIAN
                    * self.shift_blip_error;
                (((target - self.engine.rpm()) / 500.0).clamp(0.0, 1.0) * envelope).clamp(0.0, 1.0)
            } else {
                damaged_throttle
            }
        } else if in_neutral {
            0.0
        } else if cut && !shift_preset.flat_shift_cut {
            let reengage_dur = self.neutral_until.max(STEP);
            let progress = ((reengage_dur - self.shift_remaining) / reengage_dur).clamp(0.0, 1.0);
            damaged_throttle * progress
        } else {
            damaged_throttle
        };
        let cut_ignition = (in_neutral && !self.blip && shift_preset.flat_shift_cut)
            || (throttle > 0.05 && (damage.ignition_cut || damage.power_scale <= 0.0));
        self.engine.step(
            if cut { shift_throttle } else { damaged_throttle },
            cut_ignition,
            None,
        );

        // An estimated hydraulic schedule. Brake/handbrake release lock pressure
        // and the handbrake also opens the centre unit's rear drive connection.
        let pressure = if awd && self.rear_connected {
            (centre_diff.base_pressure
                + centre_diff.throttle_gain * throttle
                + (0.006 * dot(CENTRE, self.output_spin).abs()).min(0.16))
                * (1.0 - centre_diff.brake_release * pedal)
                * damage.diff_lock_scale
        } else {
            0.0
        };
        self.centre_pressure += (pressure - self.centre_pressure) * (1.0 - (-STEP / 0.055).exp());

        let lock_wheels = controls.lock_wheels;
        let mut wheels = if lock_wheels { [0.0; 4] } else { wheel_spin };
        let mut sampled_impulse = [0.0; 4];
        let mut sampled_spin = wheel_spin;
        let wheel_inertia = self.wheel_inertia;
        let wheel_inverse = |i: usize| 1.0 / wheel_inertia[i / 2];
        let mut wheel_response_slope = if lock_wheels {
            [0.0; 4]
        } else {
            std::array::from_fn(wheel_inverse)
        };
        self.input_spin *= 1.0 / (1.0 + 0.010 * STEP / INPUT_INERTIA);
        for (spin, inertia) in self.output_spin.iter_mut().zip(OUTPUT_INERTIA) {
            *spin *= 1.0 / (1.0 + 0.07 * STEP / inertia);
        }
        let mut clutch_impulse = 0.0;
        let mut gear_impulse = 0.0;
        let mut centre_impulse = 0.0;
        let mut axle_impulse = [0.0; 2];
        let mut shaft_impulse = [0.0; 4];
        let shaft_rate = self.spec.shaft_rate.unwrap_or(SHAFT_RATE);
        let shaft_damping = SHAFT_DAMPING + STEP * shaft_rate;
        let shaft_softness = 1.0 / (STEP * shaft_damping);

        let engine_inverse = self.engine.inertia_inverse();
        for sweep in 0..32 {
            let slip = self.engine.spin - self.input_spin;
            let change = limit_impulse(
                &mut clutch_impulse,
                slip / (engine_inverse + 1.0 / INPUT_INERTIA),
                clutch_limit,
            );
            self.engine.spin -= change * engine_inverse;
            self.input_spin += change / INPUT_INERTIA;

            if ratio != 0.0 {
                let slip = self.input_spin - ratio * dot(carrier, self.output_spin);
                let gear_lash = damage.drivetrain_gear_backlash_rad;
                let in_gear_lash = gear_lash > 0.0
                    && (self.gear_lash_angle + slip * STEP).abs() < gear_lash;
                let gear_gain = if in_gear_lash { 0.05 } else { 1.0 };
                let change =
                    (slip * gear_gain) / (1.0 / INPUT_INERTIA + ratio * ratio * inverse_mass(carrier));
                gear_impulse += change;
                self.input_spin -= change / INPUT_INERTIA;
                apply_impulse(&mut self.output_spin, carrier, change * ratio);
            }

            if awd && self.rear_connected {
                self.limit_differential(
                    CENTRE,
                    centre_diff.max_lock_nm * self.centre_pressure,
                    &mut centre_impulse,
                );
            }
            let carrier_torque = gear_impulse * ratio / STEP;
            let front_torque = 2.0 * carrier[0] * carrier_torque + centre_impulse / STEP;
            let rear_torque = carrier_torque - front_torque;
            for (axle, (weights, torque)) in [(FRONT, front_torque), (REAR, rear_torque)]
                .into_iter()
                .enumerate()
            {
                if self.driven(2 * axle) {
                    let [preload, power, coast] = self.spec.differential[axle];
                    let limit = plate_capacity(
                        torque * f32::from(self.selected_gear.signum()),
                        preload,
                        power,
                        coast,
                    ) * damage.diff_lock_scale;
                    self.limit_differential(weights, limit, &mut axle_impulse[axle]);
                }
            }

            for (i, wheel) in wheels.iter_mut().enumerate() {
                if !self.driven(i) || damage.wheel_halfshaft_snapped[i] {
                    if damage.wheel_halfshaft_snapped[i] {
                        self.shaft_twist[i] = 0.0;
                    }
                    continue;
                }
                let inverse_output = 1.0 / OUTPUT_INERTIA[i];
                let total_lash = damage.wheel_halfshaft_backlash_rad[i]
                    + 0.5 * damage.drivetrain_diff_backlash_rad;
                let (spring_bias, eff_softness) = if total_lash > 0.0 {
                    let abs_t = self.shaft_twist[i].abs();
                    if abs_t < total_lash {
                        let lash_damping = SHAFT_DAMPING * 0.05;
                        (0.0, 1.0 / (STEP * lash_damping))
                    } else {
                        let eff_twist = (abs_t - total_lash) * self.shaft_twist[i].signum();
                        (shaft_rate * eff_twist / shaft_damping, shaft_softness)
                    }
                } else {
                    (shaft_rate * self.shaft_twist[i] / shaft_damping, shaft_softness)
                };
                let slip = self.output_spin[i] - *wheel;
                let change = (slip + spring_bias - eff_softness * shaft_impulse[i])
                    / (inverse_output + wheel_response_slope[i] + eff_softness);
                shaft_impulse[i] += change;
                self.output_spin[i] -= change * inverse_output;

                // Resample the current tyre/brake solution inside the mechanical
                // solve. Between samples use its local speed/impulse slope.
                if !lock_wheels
                    && sweep % 4 == 0
                    && (sweep == 0 || (shaft_impulse[i] - sampled_impulse[i]).abs() > 0.001)
                {
                    let rotation = WheelRotation::with_inertia(
                        wheel_spin[i],
                        wheel_inertia[i / 2],
                        shaft_impulse[i] / STEP,
                        brakes[i],
                    );
                    *wheel = wheel_response(i, &rotation);
                    let impulse_change = shaft_impulse[i] - sampled_impulse[i];
                    if sweep > 0 && impulse_change.abs() > 0.02 {
                        let slope = (*wheel - sampled_spin[i]) / impulse_change;
                        wheel_response_slope[i] = slope.clamp(0.0, 2.0 * wheel_inverse(i));
                    }
                    sampled_impulse[i] = shaft_impulse[i];
                    sampled_spin[i] = *wheel;
                } else {
                    *wheel += change * wheel_response_slope[i];
                }
            }
        }

        self.shaft_torque = shaft_impulse.map(|impulse| impulse / STEP);
        self.diff_torque =
            [centre_impulse, axle_impulse[0], axle_impulse[1]].map(|impulse| impulse / STEP);
        self.clutch_torque = clutch_impulse / STEP;
        let slip_power = (self.clutch_torque * (self.engine.spin - self.input_spin)).abs();
        self.clutch_temperature += STEP
            * (slip_power / CLUTCH_HEAT_CAPACITY
                - (self.clutch_temperature - CLUTCH_AMBIENT) / 45.0);
        if lock_wheels {
            return std::array::from_fn(|_| WheelRotation::locked());
        }
        std::array::from_fn(|i| {
            WheelRotation::with_inertia(
                wheel_spin[i],
                wheel_inertia[i / 2],
                self.shaft_torque[i],
                brakes[i],
            )
        })
    }

    pub fn finish(&mut self, wheel_spin: [f32; 4], damage: &DamageEffects) {
        let ratio = self.reduction(self.gear());
        let gear_lash = damage.drivetrain_gear_backlash_rad;
        if gear_lash > 0.0 && ratio != 0.0 {
            let carrier = self.carrier_weights();
            let carrier_spin = dot(carrier, self.output_spin);
            self.gear_lash_angle = (self.gear_lash_angle
                + STEP * (self.input_spin - ratio * carrier_spin))
                .clamp(-gear_lash, gear_lash);
        } else {
            self.gear_lash_angle = 0.0;
        }
        for (i, spin) in wheel_spin.into_iter().enumerate() {
            if self.driven(i) {
                self.shaft_twist[i] += STEP * (self.output_spin[i] - spin);
            } else {
                self.output_spin[i] = spin;
            }
        }
    }

    fn driven(&self, wheel: usize) -> bool {
        match self.spec.layout {
            DriveLayout::Awd => true,
            DriveLayout::Rwd => wheel >= 2,
            DriveLayout::Fwd => wheel < 2,
        }
    }

    fn limit_differential(&mut self, weights: [f32; 4], capacity: f32, impulse: &mut f32) {
        // A friction pack acts on differential speed, with equal/opposite
        // reaction torques. At zero slip it holds only up to its capacity.
        let slip = dot(weights, self.output_spin);
        let change = limit_impulse(impulse, -slip / inverse_mass(weights), capacity * STEP);
        apply_impulse(&mut self.output_spin, weights, change);
    }

    fn select_forward_gear(&mut self, controls: Controls, carrier_spin: f32, forward_speed: f32) {
        if let Some((_, ttl)) = &mut self.pending_manual_shift {
            *ttl -= STEP;
            if *ttl <= 0.0 {
                self.pending_manual_shift = None;
            }
        }
        let gear = self.selected_gear;
        let manual_req = match controls.shift {
            Some(direction) => {
                if direction != 0 {
                    self.pending_manual_shift =
                        Some((direction.signum() as i8, MANUAL_SHIFT_BUFFER_S));
                }
                self.pending_manual_shift.map(|(dir, _)| dir)
            }
            None => {
                self.pending_manual_shift = None;
                None
            }
        };
        if self.is_shifting() {
            return;
        }
        let (target, from_auto) = match controls.shift {
            Some(_) => match manual_req {
                Some(dir) => (
                    (i32::from(gear) + i32::from(dir)).clamp(1, i32::from(self.spec.gear_count))
                        as i8,
                    false,
                ),
                None => (gear, false),
            },
            None if controls.handbrake => (gear, false),
            None => (
                self.automatic_gear(controls.accelerate, controls.brake, carrier_spin, forward_speed),
                true,
            ),
        };
        if target != gear
            && carrier_spin * self.reduction(target) * RPM_PER_RADIAN
                < self.engine.spec.redline_rpm + 100.0
        {
            if !from_auto {
                self.pending_manual_shift = None;
            }
            let shift = self.spec.shift_profile.unwrap_or_default();
            let preset = shift.gearbox_type.defaults();
            let (duration, reengage, blip_error) = self.organic_shift_timing(
                gear,
                target,
                controls.accelerate,
                controls.brake,
                &shift,
                &preset,
            );
            self.shift_blip_error = blip_error;
            if from_auto {
                self.auto_last_upshift = target > gear;
                self.auto_shift_cooldown = if target > gear {
                    0.45
                } else if controls.brake > 0.12 {
                    0.14
                } else {
                    0.30
                };
            }
            self.shift_to(target, target < gear, duration, reengage);
        } else if !from_auto && target == gear {
            self.pending_manual_shift = None;
        }
    }

    fn organic_shift_timing(
        &mut self,
        from: i8,
        to: i8,
        throttle: f32,
        brake: f32,
        shift: &ShiftProfile,
        preset: &GearboxPreset,
    ) -> (f32, f32, f32) {
        self.shift_counter = self.shift_counter.wrapping_add(1);
        let j_time = shift_jitter(self.shift_counter, from, to);
        let j_blip = shift_jitter(self.shift_counter.wrapping_add(0x9e37), from, to);
        let gate_penalty = if is_cross_gate(from, to) {
            preset.cross_gate_penalty_s
        } else {
            0.0
        };
        let urgency = if preset.flat_shift_cut {
            1.0
        } else if throttle > 0.7 || brake > 0.5 {
            0.92
        } else if throttle < 0.3 && brake < 0.1 {
            1.10
        } else {
            1.0
        };
        let base = shift.resolved_shift_time_s() + gate_penalty;
        let duration = (base * urgency * (1.0 + j_time * preset.timing_jitter)).max(2.0 * STEP);
        let reengage = (shift.resolved_reengage_time_s()
            * (1.0 + 0.5 * j_time * preset.timing_jitter))
            .clamp(STEP, duration - STEP);
        let blip_error = 1.0 + j_blip * preset.blip_imperfection;
        (duration, reengage, blip_error)
    }

    fn automatic_gear(
        &self,
        throttle: f32,
        brake: f32,
        carrier_spin: f32,
        forward_speed: f32,
    ) -> i8 {
        let gear = self.selected_gear;
        let redline = self.engine.spec.redline_rpm;
        if let Some(points) = self.spec.shift_profile.and_then(|p| p.auto_shift_points) {
            let (upshift_rpm, downshift_rpm) = automatic_shift_rpm(&points, throttle, redline);
            return if gear < self.spec.gear_count
                && throttle > 0.0
                && self.engine.rpm() >= upshift_rpm
                && self.input_spin * RPM_PER_RADIAN >= upshift_rpm - 300.0
            {
                gear + 1
            } else if gear > 1
                && carrier_spin * self.reduction(gear - 1) * RPM_PER_RADIAN < downshift_rpm
            {
                gear - 1
            } else {
                gear
            };
        }

        let throttle = throttle.clamp(0.0, 1.0);
        let brake = brake.clamp(0.0, 1.0);
        let lower_rpm = if gear > 1 {
            carrier_spin * self.reduction(gear - 1) * RPM_PER_RADIAN
        } else {
            f32::INFINITY
        };

        // Proactive braking downshift (keeps engine in the power band for corner exit).
        if brake > 0.12 && gear > 1 && (carrier_spin > 1.5 || forward_speed < 3.0) {
            let brake_down_rpm = redline * (0.72 + 0.11 * brake);
            if lower_rpm < brake_down_rpm
                && (self.auto_shift_cooldown <= 0.0 || !self.auto_last_upshift || brake > 0.35)
            {
                return gear - 1;
            }
        }

        // Recovery / kickdown / coast downshift.
        if gear > 1 {
            let down_frac = if throttle < 0.05 {
                0.48
            } else if throttle < 0.75 {
                let t = (throttle - 0.05) / 0.70;
                0.55 + t * (0.73 - 0.55)
            } else {
                let t = (throttle - 0.75) / 0.25;
                0.73 + t * (0.80 - 0.73)
            };
            if lower_rpm < redline * down_frac
                && (self.auto_shift_cooldown <= 0.0 || lower_rpm < redline * 0.45)
            {
                return gear - 1;
            }
        }

        // Rally upshift: hold gears high even at partial throttle.
        if gear < self.spec.gear_count && throttle > 0.10 && brake < 0.15 {
            let up_frac = if throttle < 0.40 {
                let t = (throttle - 0.10) / 0.30;
                0.78 + t * (0.86 - 0.78)
            } else {
                let t = (throttle - 0.40) / 0.60;
                0.86 + t * (0.945 - 0.86)
            };
            let upshift_rpm = redline * up_frac;
            if self.engine.rpm() >= upshift_rpm
                && self.input_spin * RPM_PER_RADIAN >= upshift_rpm - 250.0
                && (self.auto_shift_cooldown <= 0.0 || self.engine.rpm() >= redline * 0.96)
            {
                return gear + 1;
            }
        }

        gear
    }

    fn shift_to(&mut self, target: i8, blip: bool, duration: f32, reengage: f32) {
        self.selected_gear = target;
        self.shift_remaining = duration;
        self.shift_duration = duration;
        self.neutral_until = reengage;
        self.blip = blip;
        self.clutch = 0.0;
    }
}

fn is_cross_gate(from: i8, to: i8) -> bool {
    matches!((from, to), (2, 3) | (3, 2) | (4, 5) | (5, 4)) || (from - to).abs() > 1
}

fn shift_jitter(counter: u32, from: i8, to: i8) -> f32 {
    let mut x = counter
        .wrapping_mul(0x9e37_79b9)
        .wrapping_add(((from as u32) & 0xff) << 8)
        .wrapping_add((to as u32) & 0xff);
    x ^= x >> 16;
    x = x.wrapping_mul(0x7feb_352d);
    x ^= x >> 15;
    x = x.wrapping_mul(0x846c_a68b);
    x ^= x >> 16;
    (x as f32 / u32::MAX as f32) * 2.0 - 1.0
}

fn automatic_shift_rpm(
    points: &[(f32, f32, f32); 4],
    throttle: f32,
    redline_rpm: f32,
) -> (f32, f32) {
    let throttle = throttle.clamp(0.0, 1.0);
    let upper = points[1..].partition_point(|&(pedal, _, _)| pedal < throttle) + 1;
    let (low_pedal, low_upshift, low_downshift) = points[upper - 1];
    let (high_pedal, high_upshift, high_downshift) = points[upper];
    let fraction = (throttle - low_pedal) / (high_pedal - low_pedal);
    (
        (low_upshift + fraction * (high_upshift - low_upshift)) * redline_rpm,
        (low_downshift + fraction * (high_downshift - low_downshift)) * redline_rpm,
    )
}

#[cfg(test)]
fn reduction(gear: i8) -> f32 {
    TransmissionSpec::default().reduction(gear)
}

fn engage_while_rolling(rpm: f32) -> f32 {
    ((rpm - 1_200.0) / 1_050.0).clamp(0.0, 1.0)
}

fn plate_capacity(torque: f32, preload: f32, power: f32, coast: f32) -> f32 {
    preload + power * torque.max(0.0) + coast * (-torque).max(0.0)
}

fn limit_impulse(accumulated: &mut f32, change: f32, limit: f32) -> f32 {
    let next = (*accumulated + change).clamp(-limit, limit);
    let applied = next - *accumulated;
    *accumulated = next;
    applied
}

fn dot(weights: [f32; 4], spins: [f32; 4]) -> f32 {
    weights[0] * spins[0] + weights[1] * spins[1] + weights[2] * spins[2] + weights[3] * spins[3]
}

fn inverse_mass(weights: [f32; 4]) -> f32 {
    dot(
        weights,
        std::array::from_fn(|i| weights[i] / OUTPUT_INERTIA[i]),
    )
}

fn apply_impulse(spins: &mut [f32; 4], weights: [f32; 4], impulse: f32) {
    for (i, spin) in spins.iter_mut().enumerate() {
        *spin += weights[i] * impulse / OUTPUT_INERTIA[i];
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::Adjustment;

    const MANUAL_THROTTLE: Controls = Controls {
        accelerate: 1.0,
        brake: 0.0,
        brake_only: false,
        lock_wheels: false,
        handbrake: false,
        steer: 0.0,
        steering_assist: false,
        shift: Some(0),
    };

    // Independent drums hold each hub at a commanded speed while the
    // transmission reacts to the load. This isolates the rotating assembly.
    fn drums(drive: &mut Powertrain, controls: Controls, wheel_spin: [f32; 4]) {
        let speed = dot(AWD, wheel_spin) * tarmac_hard::RADIUS;
        drive.step(
            controls,
            speed,
            speed.abs(),
            wheel_spin,
            &DamageEffects::NONE,
            |i, _| wheel_spin[i],
        );
        drive.finish(wheel_spin, &DamageEffects::NONE);
    }

    #[test]
    fn automatic_shift_window_follows_the_throttle_without_hunting() {
        let mut drive = Powertrain::new(CarSetup::default());
        drive.spec.shift_profile = Some(ShiftProfile {
            auto_shift_points: Some(AUTO_SHIFT_POINTS),
            ..ShiftProfile::default()
        });
        for (throttle, upshift, downshift) in [
            (0.1, 3_250.0, 2_600.0),
            (0.2, 3_500.0, 2_900.0),
            (0.35, 4_250.0, 3_350.0),
            (0.5, 5_000.0, 3_800.0),
            (1.0, 7_100.0, 4_700.0),
        ] {
            for gear in 1..6 {
                let carrier_at = |rpm| rpm / (drive.reduction(gear) * RPM_PER_RADIAN);
                let before_upshift = carrier_at(upshift - 20.0);
                let after_upshift = carrier_at(upshift + 20.0);
                let before_downshift = carrier_at(downshift + 20.0);
                let after_downshift = carrier_at(downshift - 20.0);

                drive.selected_gear = gear;
                drive.engine.spin = (upshift - 20.0) / RPM_PER_RADIAN;
                drive.input_spin = drive.engine.spin;
                assert_eq!(drive.automatic_gear(throttle, 0.0, before_upshift, 10.0), gear);
                drive.engine.spin = (upshift + 20.0) / RPM_PER_RADIAN;
                drive.input_spin = drive.engine.spin;
                assert_eq!(
                    drive.automatic_gear(throttle, 0.0, after_upshift, 10.0),
                    gear + 1
                );

                drive.selected_gear = gear + 1;
                drive.engine.spin = after_upshift * drive.reduction(gear + 1);
                drive.input_spin = drive.engine.spin;
                assert_eq!(
                    drive.automatic_gear(throttle, 0.0, after_upshift, 10.0),
                    gear + 1
                );
                assert_eq!(
                    drive.automatic_gear(throttle, 0.0, before_downshift, 10.0),
                    gear + 1
                );
                assert_eq!(
                    drive.automatic_gear(throttle, 0.0, after_downshift, 10.0),
                    gear
                );
            }
        }
    }

    #[test]
    fn automatic_coasting_and_kickdown_respect_manual_and_handbrake_inputs() {
        let mut drive = Powertrain::new(CarSetup::default());
        let coast_at = 4_200.0 / (drive.reduction(2) * RPM_PER_RADIAN);
        drive.selected_gear = 3;
        drive.input_spin = coast_at * drive.reduction(3);
        drive.engine.spin = drive.input_spin;
        let throttle = Controls {
            shift: None,
            ..MANUAL_THROTTLE
        };
        let coast = Controls {
            accelerate: 0.0,
            ..throttle
        };
        drive.select_forward_gear(coast, coast_at, 12.0);
        assert_eq!(drive.selected_gear, 3);
        drive.select_forward_gear(
            Controls {
                handbrake: true,
                ..throttle
            },
            coast_at,
            12.0,
        );
        assert_eq!(drive.selected_gear, 3);
        drive.select_forward_gear(MANUAL_THROTTLE, coast_at, 12.0);
        assert_eq!(drive.selected_gear, 3);
        drive.select_forward_gear(throttle, coast_at, 12.0);
        assert_eq!(drive.selected_gear, 2);
        assert!(drive.is_shifting());

        drive.shift_remaining = 0.0;
        drive.auto_shift_cooldown = 0.0;
        drive.engine.spin = 4_500.0 / RPM_PER_RADIAN;
        drive.input_spin = drive.engine.spin;
        let fast_coast = drive.input_spin / drive.reduction(2);
        drive.select_forward_gear(coast, fast_coast, 12.0);
        assert_eq!(drive.selected_gear, 2);
    }

    #[test]
    fn automatic_downshifts_proactively_under_braking_for_corner_exit() {
        let mut drive = Powertrain::new(CarSetup::default());
        drive.selected_gear = 5;
        let brake_controls = Controls {
            accelerate: 0.0,
            brake: 0.8,
            shift: None,
            ..MANUAL_THROTTLE
        };
        let mut speed_rpm_2 = 3_600.0;
        for _ in 0..3 {
            let gear = drive.selected_gear;
            let carrier_spin = (speed_rpm_2 / (drive.reduction(2) * RPM_PER_RADIAN)).max(5.0);
            drive.engine.spin = carrier_spin * drive.reduction(gear);
            drive.input_spin = drive.engine.spin;
            drive.shift_remaining = 0.0;
            drive.auto_shift_cooldown = 0.0;
            drive.select_forward_gear(brake_controls, carrier_spin, carrier_spin * 0.315);
            assert!(
                drive.selected_gear < gear,
                "expected braking downshift from {gear}, got {}",
                drive.selected_gear
            );
            speed_rpm_2 += 400.0;
        }
        assert_eq!(drive.selected_gear, 2);
    }

    #[test]
    fn automatic_kickdown_gives_strong_reprise_without_hunting() {
        let mut drive = Powertrain::new(CarSetup::default());
        let redline = drive.engine.spec.redline_rpm;
        drive.selected_gear = 4;
        let target_lower_rpm = redline * 0.72;
        let carrier_spin = target_lower_rpm / (drive.reduction(3) * RPM_PER_RADIAN);
        drive.engine.spin = carrier_spin * drive.reduction(4);
        drive.input_spin = drive.engine.spin;

        let kickdown = Controls {
            accelerate: 1.0,
            shift: None,
            ..MANUAL_THROTTLE
        };
        drive.select_forward_gear(kickdown, carrier_spin, 20.0);
        assert_eq!(drive.selected_gear, 3);

        // Immediately after engaging 3rd, it must not bounce right back to 4th.
        drive.shift_remaining = 0.0;
        drive.engine.spin = carrier_spin * drive.reduction(3);
        drive.input_spin = drive.engine.spin;
        drive.select_forward_gear(kickdown, carrier_spin, 20.0);
        assert_eq!(drive.selected_gear, 3);
    }

    #[test]
    fn automatic_does_not_upshift_prematurely_at_partial_throttle() {
        let mut drive = Powertrain::new(CarSetup::default());
        drive.selected_gear = 2;
        let carrier_spin = 4_500.0 / (drive.reduction(2) * RPM_PER_RADIAN);
        drive.engine.spin = 4_500.0 / RPM_PER_RADIAN;
        drive.input_spin = drive.engine.spin;

        let partial = Controls {
            accelerate: 0.30,
            shift: None,
            ..MANUAL_THROTTLE
        };
        drive.select_forward_gear(partial, carrier_spin, 14.0);
        assert_eq!(drive.selected_gear, 2);
    }

    #[test]
    fn gearbox_presets_differ_in_cross_gate_timing_and_ignition_cut() {
        let make = |gb: GearboxType| {
            let mut spec = TransmissionSpec::default();
            spec.shift_profile = Some(ShiftProfile {
                gearbox_type: gb,
                ..ShiftProfile::default()
            });
            Powertrain::with_specs(
                CarSetup::default(),
                EngineSpec::default(),
                spec,
                Powertrain::reference_brake_torque(),
                0.64,
                None,
                tarmac_hard::INERTIA,
            )
        };

        let mut h_dog = make(GearboxType::HPatternDog);
        let mut seq = make(GearboxType::SequentialDog);
        let mut paddle = make(GearboxType::PaddleSemiAuto);

        let carrier_spin = 50.0;
        // Cross-gate (2 -> 3) is slower than in-gate (1 -> 2) on H-pattern dog box.
        h_dog.selected_gear = 1;
        h_dog.select_forward_gear(
            Controls {
                shift: Some(1),
                ..MANUAL_THROTTLE
            },
            carrier_spin,
            15.0,
        );
        let in_gate_dur = h_dog.shift_duration;
        h_dog.shift_remaining = 0.0;
        h_dog.selected_gear = 2;
        h_dog.select_forward_gear(
            Controls {
                shift: Some(1),
                ..MANUAL_THROTTLE
            },
            carrier_spin,
            15.0,
        );
        let cross_gate_dur = h_dog.shift_duration;
        assert!(
            cross_gate_dur > in_gate_dur,
            "cross_gate {cross_gate_dur:.3}s should exceed in_gate {in_gate_dur:.3}s"
        );

        // H-pattern lifts throttle without electronic flat-shift ignition cut.
        let mut h_cut = make(GearboxType::HPatternDog);
        h_cut.set_rolling([40.0; 4]);
        drums(
            &mut h_cut,
            Controls {
                shift: Some(1),
                ..MANUAL_THROTTLE
            },
            [40.0; 4],
        );
        assert_eq!(h_cut.gear(), 0);
        assert!(h_cut.engine.combustion == 0.0);

        // Sequential & paddle are progressively faster and have no cross-gate penalty.
        seq.selected_gear = 2;
        seq.select_forward_gear(
            Controls {
                shift: Some(1),
                ..MANUAL_THROTTLE
            },
            carrier_spin,
            15.0,
        );
        paddle.selected_gear = 2;
        paddle.select_forward_gear(
            Controls {
                shift: Some(1),
                ..MANUAL_THROTTLE
            },
            carrier_spin,
            15.0,
        );
        assert!(paddle.shift_duration < seq.shift_duration);
        assert!(seq.shift_duration < cross_gate_dur);
    }

    #[test]
    fn manual_shift_buffer_executes_queued_shift_when_window_opens() {
        let mut drive = Powertrain::new(CarSetup::default());
        drive.selected_gear = 3;
        // Start an upshift/downshift so gearbox is busy.
        drive.shift_to(3, false, 0.05, 0.02);
        let carrier_spin = 30.0;
        // Press downshift while still shifting: must be buffered.
        drive.select_forward_gear(
            Controls {
                shift: Some(-1),
                ..MANUAL_THROTTLE
            },
            carrier_spin,
            9.0,
        );
        assert_eq!(drive.selected_gear, 3);
        assert!(drive.pending_manual_shift.is_some());

        // Once the shift completes, releasing button still executes the buffered downshift.
        drive.shift_remaining = 0.0;
        drive.select_forward_gear(MANUAL_THROTTLE, carrier_spin, 9.0);
        assert_eq!(drive.selected_gear, 2);
        assert!(drive.pending_manual_shift.is_none());
    }

    #[test]
    fn setup_changes_gear_reduction_axle_torque_and_pedal_brakes() {
        let configured = |item, steps| {
            let mut setup = CarSetup::default();
            setup.adjust(item, steps);
            Powertrain::new(setup)
        };
        let wheel_spin = [34.0; 4];
        let mut short = configured(Adjustment::Gearing, -6);
        let mut long = configured(Adjustment::Gearing, 6);
        assert!((short.reduction(1) / reduction(1) - 1.525).abs() < 1e-6);
        assert!((long.reduction(1) / reduction(1) - 1.225).abs() < 1e-6);
        for drive in [&mut short, &mut long] {
            drive.set_rolling(wheel_spin);
            drums(drive, MANUAL_THROTTLE, wheel_spin);
            assert_eq!(drive.gear(), 1);
        }
        assert!((short.input_spin / long.input_spin - 1.525 / 1.225).abs() < 0.01);

        let axle_torque = |mut drive: Powertrain| {
            drive.set_rolling(wheel_spin);
            for _ in 0..100 {
                drums(&mut drive, MANUAL_THROTTLE, wheel_spin);
            }
            let [fl, fr, rl, rr] = drive.shaft_torque;
            (fl + fr) - (rl + rr)
        };
        let front = axle_torque(configured(Adjustment::PowerSplit, 5));
        let rear = axle_torque(configured(Adjustment::PowerSplit, -5));
        assert!(front > rear + 50.0, "front {front:.1}, rear {rear:.1} N·m");

        let free_braking_spin = |mut drive: Powertrain| {
            drive.set_rolling(wheel_spin);
            let brake = Controls {
                brake: 0.5,
                ..Controls::default()
            };
            drive
                .step(
                    brake,
                    12.8,
                    12.8,
                    wheel_spin,
                    &DamageEffects::NONE,
                    |i, _| wheel_spin[i],
                )
                .map(|wheel| wheel.spin_rate(0.0, 0.0))
        };
        let base = free_braking_spin(Powertrain::default());
        let rear = free_braking_spin(configured(Adjustment::BrakeBias, -5));
        assert!(rear[0] > base[0] && rear[2] < base[2]);
        let strong = free_braking_spin(configured(Adjustment::BrakePower, 5));
        assert!(strong.iter().zip(base).all(|(tuned, base)| *tuned < base));
    }

    #[test]
    fn launch_slips_and_heats_then_engine_tracks_the_engaged_ratio() {
        let mut drive = Powertrain::default();
        for _ in 0..120 {
            drums(&mut drive, MANUAL_THROTTLE, [0.0; 4]);
        }
        assert!(drive.engine.rpm() > 2_000.0);
        assert!(drive.input_spin.abs() < 20.0);
        assert!(drive.clutch_torque > 100.0 && drive.clutch_temperature > CLUTCH_AMBIENT + 10.0);
        assert!(drive.shaft_torque.iter().all(|&torque| torque > 250.0));

        let wheel_spin = [40.0; 4];
        for _ in 0..120 {
            drums(&mut drive, MANUAL_THROTTLE, wheel_spin);
        }
        assert_eq!(drive.gear(), 1);
        assert!(
            (drive.engine.spin - drive.input_spin).abs() < 0.1,
            "crank {:.3}, input {:.3}, clutch {:.3}, torque {:.1} N·m",
            drive.engine.spin,
            drive.input_spin,
            drive.clutch,
            drive.clutch_torque
        );
        let first = drive.engine.rpm();
        let first_reduction = drive.shaft_torque.iter().sum::<f32>() / drive.clutch_torque;
        assert!((first_reduction / drive.reduction(1) - 1.0).abs() < 0.035);
        drums(
            &mut drive,
            Controls {
                shift: Some(1),
                ..MANUAL_THROTTLE
            },
            wheel_spin,
        );
        assert_eq!(drive.gear(), 0);
        assert_eq!(drive.clutch_torque, 0.0);
        assert_eq!(drive.engine.combustion, 0.0);
        for _ in 0..120 {
            drums(&mut drive, MANUAL_THROTTLE, wheel_spin);
        }
        assert_eq!(drive.gear(), 2);
        assert!((drive.engine.spin - drive.input_spin).abs() < 0.1);
        assert!((drive.engine.rpm() / first - GEARS[1] / GEARS[0]).abs() < 0.008);
        let second_reduction = drive.shaft_torque.iter().sum::<f32>() / drive.clutch_torque;
        assert!((second_reduction / drive.reduction(2) - 1.0).abs() < 0.035);
        assert!(second_reduction < first_reduction);
        for _ in 0..40 {
            drums(
                &mut drive,
                Controls {
                    accelerate: 0.0,
                    ..MANUAL_THROTTLE
                },
                wheel_spin,
            );
        }
        assert!(drive.clutch_torque < -15.0);
        assert!(drive.shaft_torque.iter().all(|&torque| torque < 0.0));

        let rpm_before_downshift = drive.engine.rpm();
        drums(
            &mut drive,
            Controls {
                accelerate: 0.0,
                shift: Some(-1),
                ..MANUAL_THROTTLE
            },
            wheel_spin,
        );
        assert_eq!(drive.gear(), 0);
        assert_eq!(drive.clutch_torque, 0.0);
        assert!(drive.engine.rpm() > rpm_before_downshift);
        assert!(drive.engine.combustion > 0.0);
    }

    #[test]
    fn staged_engine_holds_launch_rpm_without_firing_the_rev_limiter() {
        let mut drive = Powertrain::default();
        for tick in 0..360 {
            drive.stage_start(1.0);
            assert!(!drive.engine.limiter_cut);
            if tick >= 60 {
                assert!((drive.engine.rpm() - LAUNCH_RPM).abs() < 1.0);
                assert!(drive.holding_launch_rpm(1.0));
            }
        }
        assert_eq!(drive.engine.limiter_cuts, 0);
        assert_eq!(drive.clutch, 0.0);

        assert!(!drive.holding_launch_rpm(0.0));
        for _ in 0..120 {
            drive.stage_start(0.0);
        }
        assert!(drive.engine.rpm() < LAUNCH_RPM - 1_000.0);
        assert!(!drive.holding_launch_rpm(1.0));

        drive.release_start();
        drums(&mut drive, MANUAL_THROTTLE, [0.0; 4]);
        assert_eq!(drive.engine.combustion, 1.0);
    }

    #[test]
    fn both_pedals_at_a_stop_do_not_rearm_the_launch() {
        let mut drive = Powertrain::default();
        let held = Controls {
            brake: 1.0,
            ..MANUAL_THROTTLE
        };
        for _ in 0..120 {
            drums(&mut drive, held, [0.0; 4]);
        }
        assert_eq!(drive.launch_release_ticks, 0);
        assert!(drive.clutch_torque > 100.0);
        assert!(drive.engine.rpm() < LAUNCH_RPM - 500.0);
    }

    #[test]
    fn left_foot_braking_keeps_combustion_and_brake_torque_while_rolling() {
        let mut drive = Powertrain::default();
        let spins = [34.0; 4];
        drive.set_rolling(spins);
        let mut under_power = drive;
        let mut braking = drive;
        let step = |drive: &mut Powertrain, controls: Controls| {
            drive
                .step(controls, 10.0, 10.0, spins, &DamageEffects::NONE, |i, _| {
                    spins[i]
                })
                .map(|wheel| wheel.spin_rate(0.0, 0.0))
        };
        let both = step(
            &mut drive,
            Controls {
                brake: 0.5,
                ..MANUAL_THROTTLE
            },
        );
        let only_power = step(&mut under_power, MANUAL_THROTTLE);
        let only_brake = step(
            &mut braking,
            Controls {
                brake: 0.5,
                ..Controls::default()
            },
        );
        assert_eq!(drive.engine.combustion, under_power.engine.combustion);
        assert!(drive.engine.combustion > 0.0);
        assert!(
            both.iter()
                .zip(only_power)
                .zip(only_brake)
                .all(|((&both, power), brake)| brake < both && both < power)
        );
    }

    #[test]
    fn differential_packs_bias_torque_to_slower_outputs() {
        let mut drive = Powertrain::default();
        let wheel_spin = [47.0, 39.0, 34.0, 29.0];
        drive.set_rolling(wheel_spin);
        for _ in 0..120 {
            drums(&mut drive, MANUAL_THROTTLE, wheel_spin);
        }
        let [fl, fr, rl, rr] = drive.shaft_torque;
        assert!(drive.diff_torque.iter().all(|&torque| torque < 0.0));
        assert!(fr > fl + 60.0 && rr > rl + 60.0);
        assert!(rl + rr > fl + fr + 50.0);
        for (weights, lock) in [CENTRE, FRONT, REAR].into_iter().zip(drive.diff_torque) {
            // All packs remove power while slipping.
            assert!(dot(weights, drive.output_spin) * lock < 0.0);
        }
    }

    #[test]
    fn asphalt_handbrake_locks_loaded_rear_tires_on_the_drum() {
        use crate::drive::{
            Tires,
            suspension::Wheel,
            terrain::ASPHALT,
            tire::{Patch, Surface},
        };
        use glam::*;

        let speed = 22.0;
        let radius = tarmac_hard::RADIUS;
        let patch = |load| Patch {
            surface: Surface::from_id(ASPHALT, Tires::DryTarmac),
            speed: vec2(speed, 0.0),
            chassis_response: Vec2::ZERO,
            load,
            reference_load: tarmac_hard::REFERENCE_LOAD,
            free_radius: radius,
            loaded_radius: radius - 0.01,
            camber: 0.0,
            tread_width_m: crate::drive::tire::REFERENCE_TIRE_WIDTH,
        };
        let run = |load| {
            let patch = patch(load);
            let mut drive = Powertrain::default();
            let initial_spin = speed / radius;
            drive.set_rolling([initial_spin; 4]);
            let mut wheels = [Wheel {
                spin_rate: initial_spin,
                ..Wheel::default()
            }; 4];
            for _ in 0..60 {
                let rotations = drive.step(
                    Controls {
                        handbrake: true,
                        ..Controls::default()
                    },
                    speed,
                    speed,
                    wheels.map(|wheel| wheel.spin_rate),
                    &DamageEffects::NONE,
                    |i, rotation| {
                        let mut wheel = wheels[i];
                        patch.solve(&mut wheel, rotation);
                        wheel.spin_rate
                    },
                );
                for (wheel, rotation) in wheels.iter_mut().zip(rotations) {
                    patch.solve(wheel, &rotation);
                }
                drive.finish(wheels.map(|wheel| wheel.spin_rate), &DamageEffects::NONE);
            }
            wheels.map(|wheel| wheel.spin_rate)
        };
        let asphalt = run(2_750.0);
        assert!(asphalt[..2].iter().all(|spin| *spin > 50.0), "{asphalt:?}");
        assert_eq!(asphalt[2..], [0.0; 2]);

        let heavy = run(3_550.0);
        assert!(heavy[2..].iter().all(|spin| *spin > 1.0), "{heavy:?}");
    }

    #[test]
    fn handbrake_disconnects_rear_drive_and_reconnects_on_release() {
        let mut drive = Powertrain::default();
        drive.set_rolling([35.0; 4]);
        let rear_locked = [35.0, 35.0, 0.0, 0.0];
        for _ in 0..90 {
            drums(
                &mut drive,
                Controls {
                    handbrake: true,
                    ..MANUAL_THROTTLE
                },
                rear_locked,
            );
        }
        let [fl, fr, rl, rr] = drive.shaft_torque;
        assert!(!drive.rear_connected);
        assert_eq!(drive.diff_torque[0], 0.0);
        assert!(fl > 500.0 && fr > 500.0 && rl.abs() < 1.0 && rr.abs() < 1.0);

        for step in 0..60 {
            let rear = (step as f32 * 3.0).min(35.0);
            drums(&mut drive, MANUAL_THROTTLE, [35.0, 35.0, rear, rear]);
        }
        assert!(drive.rear_connected);
        assert!(drive.shaft_torque[2] > 300.0 && drive.shaft_torque[3] > 300.0);
    }

    #[test]
    fn auto_shift_points_scale_with_engine_redline_and_custom_profiles() {
        let (up_7650, down_7650) = automatic_shift_rpm(&AUTO_SHIFT_POINTS, 1.0, 7_650.0);
        assert!((up_7650 - 7_100.0).abs() < 0.05);
        assert!((down_7650 - 4_700.0).abs() < 0.05);

        let (up_9000, down_9000) = automatic_shift_rpm(&AUTO_SHIFT_POINTS, 1.0, 9_000.0);
        assert!((up_9000 / up_7650 - 9_000.0 / 7_650.0).abs() < 1e-4);
        assert!((down_9000 / down_7650 - 9_000.0 / 7_650.0).abs() < 1e-4);
    }

    #[test]
    fn custom_handbrake_shaft_rate_shift_and_centre_diff_profiles_apply() {
        let mut spec = TransmissionSpec::default();
        spec.shaft_rate = Some(12_000.0);
        spec.shift_profile = Some(ShiftProfile {
            shift_time_s: Some(0.05),
            reengage_time_s: Some(0.02),
            auto_shift_points: None,
            ..ShiftProfile::default()
        });
        spec.centre_differential = Some(CentreDifferentialSpec {
            handbrake_disconnect: false,
            ..CentreDifferentialSpec::default()
        });
        assert!(spec.validate().is_ok());

        let mut drive = Powertrain::with_specs(
            CarSetup::default(),
            EngineSpec::default(),
            spec,
            Powertrain::reference_brake_torque(),
            0.64,
            Some(2_200.0),
            tarmac_hard::INERTIA,
        );
        drive.set_rolling([35.0; 4]);
        let controls = Controls {
            handbrake: true,
            ..MANUAL_THROTTLE
        };
        let _rotations = drive.step(
            controls,
            10.0,
            10.0,
            [35.0; 4],
            &DamageEffects::NONE,
            |_, _| 35.0,
        );
        assert!(drive.rear_connected);
        assert_eq!(drive.handbrake_torque_nm, 2_200.0);
    }

    #[test]
    fn transmission_spec_validation_rejects_invalid_optional_profiles() {
        assert!(TransmissionSpec::default().validate().is_ok());

        let mut bad_shaft = TransmissionSpec::default();
        bad_shaft.shaft_rate = Some(0.0);
        assert!(bad_shaft.validate().is_err());

        let mut bad_shift = TransmissionSpec::default();
        bad_shift.shift_profile = Some(ShiftProfile {
            shift_time_s: Some(0.05),
            reengage_time_s: Some(0.08),
            auto_shift_points: None,
            ..ShiftProfile::default()
        });
        assert!(bad_shift.validate().is_err());

        let mut bad_points = TransmissionSpec::default();
        bad_points.shift_profile = Some(ShiftProfile {
            auto_shift_points: Some([
                (0.0, 0.4, 0.5),
                (0.2, 0.5, 0.4),
                (0.5, 0.7, 0.5),
                (1.0, 0.9, 0.6),
            ]),
            ..ShiftProfile::default()
        });
        assert!(bad_points.validate().is_err());

        let mut bad_centre = TransmissionSpec::default();
        bad_centre.centre_differential = Some(CentreDifferentialSpec {
            brake_release: 1.5,
            ..CentreDifferentialSpec::default()
        });
        assert!(bad_centre.validate().is_err());
    }

    #[test]
    fn service_brake_pedal_follows_function_not_raw_trigger_in_reverse() {
        let mut drive = Powertrain::default();
        let brake_trigger = Controls {
            brake: 1.0,
            ..Controls::default()
        };
        // Forward gear: pressing brake lights the brake lamps.
        drive.step(
            brake_trigger,
            10.0,
            10.0,
            [30.0; 4],
            &DamageEffects::NONE,
            |_, r| r.spin_rate(0.0, 0.0),
        );
        assert_eq!(drive.service_brake_pedal(), 1.0);

        // Engage reverse and hold brake trigger while reversing: brake trigger acts as reverse
        // throttle, so service braking is 0.0 (brake lamps must be OFF).
        drive.selected_gear = -1;
        drive.shift_remaining = 0.0;
        drive.step(
            brake_trigger,
            -2.0,
            2.0,
            [-6.0; 4],
            &DamageEffects::NONE,
            |_, r| r.spin_rate(0.0, 0.0),
        );
        assert_eq!(drive.service_brake_pedal(), 0.0);

        // In reverse, pressing throttle brakes the car: service braking is > 0.0 (lamps ON).
        let throttle_brake = Controls {
            accelerate: 0.8,
            ..Controls::default()
        };
        drive.step(
            throttle_brake,
            -2.0,
            2.0,
            [-6.0; 4],
            &DamageEffects::NONE,
            |_, r| r.spin_rate(0.0, 0.0),
        );
        assert_eq!(drive.service_brake_pedal(), 0.8);
    }
}
