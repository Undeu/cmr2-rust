mod ui;
mod visuals;

use std::{
    fs,
    path::PathBuf,
};

use glam::*;
use serde::{Deserialize, Serialize};

use super::{
    Tires,
    engine::{AntiLagMode, AntiLagSpec, EngineSpec, RPM_PER_RADIAN, torque_at},
    footprint::Profile as FootprintProfile,
    physics::Car,
    powertrain::{
        CentreDifferentialSpec, DriveLayout, GearboxType, ShiftProfile, TransmissionSpec,
    },
    suspension::{Axles, DamperSetup, SprungCenterHeight},
    terrain::Terrain,
};

pub(super) const TORQUE_CURVE_POINTS: usize = 10;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) enum TuningTab {
    #[default]
    Suspensions,
    GeometryTires,
    TransmissionDiffs,
    EngineTurbo,
    BrakesSteering,
    ChassisAero,
}

impl TuningTab {
    pub(super) const ALL: [Self; 6] = [
        Self::Suspensions,
        Self::GeometryTires,
        Self::TransmissionDiffs,
        Self::EngineTurbo,
        Self::BrakesSteering,
        Self::ChassisAero,
    ];

    pub(super) fn index(self) -> usize {
        match self {
            Self::Suspensions => 0,
            Self::GeometryTires => 1,
            Self::TransmissionDiffs => 2,
            Self::EngineTurbo => 3,
            Self::BrakesSteering => 4,
            Self::ChassisAero => 5,
        }
    }

    pub(super) fn from_index(i: usize) -> Self {
        Self::ALL[i.min(Self::ALL.len() - 1)]
    }

    pub(super) fn short_label(self) -> &'static str {
        match self {
            Self::Suspensions => "Susp.",
            Self::GeometryTires => "Géo/Pneus",
            Self::TransmissionDiffs => "Transm.",
            Self::EngineTurbo => "Moteur",
            Self::BrakesSteering => "Freins/Dir",
            Self::ChassisAero => "Châssis",
        }
    }

    pub(super) fn full_label(self) -> &'static str {
        match self {
            Self::Suspensions => "Suspensions",
            Self::GeometryTires => "Géométrie & Pneus",
            Self::TransmissionDiffs => "Transmission & Diffs",
            Self::EngineTurbo => "Moteur & Turbo",
            Self::BrakesSteering => "Freins & Direction",
            Self::ChassisAero => "Châssis & Aéro",
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) enum DockMode {
    #[default]
    Left,
    Right,
    Compact,
}

impl DockMode {
    pub(super) fn next(self) -> Self {
        match self {
            Self::Left => Self::Right,
            Self::Right => Self::Compact,
            Self::Compact => Self::Left,
        }
    }

    pub(super) fn label(self) -> &'static str {
        match self {
            Self::Left => "Ancr:G",
            Self::Right => "Ancr:D",
            Self::Compact => "Compact",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub(super) struct AxleSuspensionLive {
    pub spring_n_per_mm: f32,
    pub bump_mm: f32,
    pub droop_mm: f32,
    pub compression_n_s_per_m: f32,
    pub rebound_n_s_per_m: f32,
    pub compression_knee_mps: f32,
    pub rebound_knee_mps: f32,
    pub hydraulic_window_mm: f32,
    pub hydraulic_n_s_per_m: f32,
    pub hydraulic_knee_mps: f32,
    pub bump_rubber_window_mm: f32,
    pub bump_rubber_n_per_mm2: f32,
    pub top_out_window_mm: f32,
    pub top_out_n_per_mm2: f32,
    pub arb_nm_per_deg: f32,
    /// Negative = top of tire tilted inward (standard motorsport convention).
    pub camber_deg: f32,
    /// Positive = toe-in, negative = toe-out.
    pub toe_in_deg: f32,
}

impl Default for AxleSuspensionLive {
    fn default() -> Self {
        Self {
            spring_n_per_mm: 35.0,
            bump_mm: 120.0,
            droop_mm: 100.0,
            compression_n_s_per_m: 3200.0,
            rebound_n_s_per_m: 5800.0,
            compression_knee_mps: 0.35,
            rebound_knee_mps: 0.30,
            hydraulic_window_mm: 32.0,
            hydraulic_n_s_per_m: 24000.0,
            hydraulic_knee_mps: 0.50,
            bump_rubber_window_mm: 18.0,
            bump_rubber_n_per_mm2: 6.0,
            top_out_window_mm: 16.0,
            top_out_n_per_mm2: 4.0,
            arb_nm_per_deg: 25.0,
            camber_deg: -1.65,
            toe_in_deg: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub(super) struct LiveTuningSnapshot {
    pub version: u32,

    // 1. Suspensions
    pub ride_height_mm: f32,
    pub axles: [AxleSuspensionLive; 2],

    // 2. Geometry & Tires (camber/toe live in axles[0..2])
    pub tires: Tires,
    pub tread_width_mm: f32,
    pub crown_drop_mm: f32,
    pub rubber_fraction_pct: f32,
    pub tire_reference_load_n: f32,

    // 3. Transmission & Diffs
    pub drive_layout: DriveLayout,
    pub final_drive: f32,
    pub primary_ratio: f32,
    pub gear_count: i8,
    pub gears: [f32; 6],
    pub reverse_ratio: f32,
    pub front_power_share_pct: f32,
    /// [preload_nm, power_ramp, coast_ramp] for [front, rear]
    pub axle_diff: [[f32; 3]; 2],
    pub centre_max_lock_nm: f32,
    pub centre_base_pressure: f32,
    pub centre_throttle_gain: f32,
    pub centre_brake_release: f32,
    pub centre_handbrake_disconnect: bool,
    pub clutch_capacity_nm: f32,
    #[serde(default)]
    pub gearbox_type: GearboxType,
    pub shift_time_s: f32,
    pub reengage_time_s: f32,
    pub shaft_rate_nm_per_rad: Option<f32>,
    pub auto_shift_points: Option<[(f32, f32, f32); 4]>,

    // 4. Engine & Turbo
    pub torque_multiplier_pct: f32,
    /// Base 10-point torque curve [rpm, torque_nm] BEFORE torque_multiplier_pct.
    pub base_torque_nm: [[f32; 2]; TORQUE_CURVE_POINTS],
    pub idle_rpm: f32,
    pub redline_rpm: f32,
    pub flywheel_inertia_kg_m2: f32,
    pub turbo: bool,
    pub turbo_spool_s: f32,
    pub turbo_decay_s: f32,
    pub als_mode: AntiLagMode,
    pub als_trigger_rpm: f32,
    pub als_cutoff_rpm: f32,
    pub als_impulse_gain: f32,
    pub als_max_boost_pct: f32,
    pub als_energy_tau_s: f32,
    pub als_engine_brake_reduction_pct: f32,
    pub als_decay_scale: f32,
    pub als_shift_pop_gain: f32,

    // 5. Brakes & Steering
    pub brake_torque_nm: f32,
    pub front_brake_share_pct: f32,
    pub handbrake_torque_nm: f32,
    pub steering_response_s: f32,
    pub steering_compliance_scale: f32,

    // 6. Chassis & Aero
    pub mass_kg: f32,
    pub front_weight_share_pct: f32,
    pub cg_height_m: [f32; 2],
    pub unsprung_kg: [f32; 2],
    pub inertia_kg_m2: [f32; 3],
    pub aero_n_at_150_kmh: [f32; 2],
    pub drag_area_m2: f32,
}

impl Default for LiveTuningSnapshot {
    fn default() -> Self {
        let eng = EngineSpec::default();
        let tx = TransmissionSpec::default();
        let cd = CentreDifferentialSpec::default();
        let sp = ShiftProfile::default();
        Self {
            version: 1,
            ride_height_mm: 0.0,
            axles: [AxleSuspensionLive::default(); 2],
            tires: Tires::DryGravel,
            tread_width_mm: 170.0,
            crown_drop_mm: 6.0,
            rubber_fraction_pct: 68.0,
            tire_reference_load_n: 3000.0,
            drive_layout: tx.layout,
            final_drive: tx.final_drive,
            primary_ratio: tx.primary_ratio,
            gear_count: tx.gear_count,
            gears: tx.gears,
            reverse_ratio: tx.reverse_ratio,
            front_power_share_pct: 50.0,
            axle_diff: tx.differential,
            centre_max_lock_nm: cd.max_lock_nm,
            centre_base_pressure: cd.base_pressure,
            centre_throttle_gain: cd.throttle_gain,
            centre_brake_release: cd.brake_release,
            centre_handbrake_disconnect: cd.handbrake_disconnect,
            clutch_capacity_nm: tx.clutch_capacity_nm,
            gearbox_type: sp.gearbox_type,
            shift_time_s: sp.resolved_shift_time_s(),
            reengage_time_s: sp.resolved_reengage_time_s(),
            shaft_rate_nm_per_rad: tx.shaft_rate,
            auto_shift_points: sp.auto_shift_points,
            torque_multiplier_pct: 100.0,
            base_torque_nm: eng.torque_nm,
            idle_rpm: eng.idle_rpm,
            redline_rpm: eng.redline_rpm,
            flywheel_inertia_kg_m2: eng.inertia_kg_m2,
            turbo: eng.turbo,
            turbo_spool_s: eng.turbo_spool_s.unwrap_or(0.18),
            turbo_decay_s: eng.turbo_decay_s.unwrap_or(0.25),
            als_mode: AntiLagMode::ThrottleKick,
            als_trigger_rpm: AntiLagMode::ThrottleKick.defaults().trigger_rpm,
            als_cutoff_rpm: AntiLagMode::ThrottleKick.defaults().cutoff_rpm,
            als_impulse_gain: AntiLagMode::ThrottleKick.defaults().impulse_gain,
            als_max_boost_pct: AntiLagMode::ThrottleKick.defaults().max_boost * 100.0,
            als_energy_tau_s: AntiLagMode::ThrottleKick.defaults().energy_tau_s,
            als_engine_brake_reduction_pct: AntiLagMode::ThrottleKick.defaults().engine_brake_reduction * 100.0,
            als_decay_scale: AntiLagMode::ThrottleKick.defaults().decay_scale,
            als_shift_pop_gain: AntiLagMode::ThrottleKick.defaults().shift_pop_gain,
            brake_torque_nm: 2650.0,
            front_brake_share_pct: 64.0,
            handbrake_torque_nm: 1380.0,
            steering_response_s: 0.060,
            steering_compliance_scale: 1.0,
            mass_kg: 1230.0,
            front_weight_share_pct: 56.5,
            cg_height_m: [0.53, 0.53],
            unsprung_kg: [43.0, 39.0],
            inertia_kg_m2: [1450.0, 1820.0, 530.0],
            aero_n_at_150_kmh: [180.0, 340.0],
            drag_area_m2: 0.82,
        }
    }
}

impl LiveTuningSnapshot {
    pub(super) fn capture(car: &Car, axles: &Axles) -> Self {
        let mut axle_live = [AxleSuspensionLive::default(); 2];
        for axle in 0..2 {
            let s = axles.wheels[axle * 2];
            let d = s.setup.damper;
            axle_live[axle] = AxleSuspensionLive {
                spring_n_per_mm: s.setup.spring * 0.001,
                bump_mm: s.setup.bump * 1000.0,
                droop_mm: s.setup.droop * 1000.0,
                compression_n_s_per_m: s.setup.bump_damping,
                rebound_n_s_per_m: s.setup.rebound_damping,
                compression_knee_mps: d.compression_knee,
                rebound_knee_mps: d.rebound_knee,
                hydraulic_window_mm: d.hydraulic_window * 1000.0,
                hydraulic_n_s_per_m: d.hydraulic_rate,
                hydraulic_knee_mps: d.hydraulic_knee,
                bump_rubber_window_mm: d.rubber_window * 1000.0,
                bump_rubber_n_per_mm2: d.rubber_rate * 1e-6,
                top_out_window_mm: d.top_out_window * 1000.0,
                top_out_n_per_mm2: d.top_out_rate * 1e-6,
                arb_nm_per_deg: axles.bar_stiffness[axle] * (std::f32::consts::PI / 180.0),
                camber_deg: -s.setup.camber.to_degrees(),
                toe_in_deg: s.toe_in.to_degrees(),
            };
        }
        let tx = car.powertrain.live_spec();
        let cd = tx.centre_differential.unwrap_or_default();
        let sp = tx.shift_profile.unwrap_or_default();
        let eng = car.powertrain.engine.spec;
        let ch = axles.chassis;
        let avg_width_m = axles.wheel_widths.iter().sum::<f32>() * 0.25;
        let als = if eng.turbo {
            eng.resolved_anti_lag()
        } else {
            AntiLagMode::ThrottleKick.defaults()
        };
        let als_mode = eng.anti_lag.map_or(
            if eng.turbo {
                AntiLagMode::ThrottleKick
            } else {
                AntiLagMode::Off
            },
            |a| a.mode,
        );

        Self {
            version: 1,
            ride_height_mm: axles.ride_height_offset * 1000.0,
            axles: axle_live,
            tires: car.tires,
            tread_width_mm: (avg_width_m * 1000.0).clamp(100.0, 450.0),
            crown_drop_mm: (car.footprint_profile.crown_drop_m * 1000.0).clamp(2.0, 20.0),
            rubber_fraction_pct: (car.footprint_profile.rubber_fraction * 100.0).clamp(20.0, 100.0),
            tire_reference_load_n: ch.tire_reference_load(),
            drive_layout: tx.layout,
            final_drive: tx.final_drive,
            primary_ratio: tx.primary_ratio,
            gear_count: tx.gear_count,
            gears: tx.gears,
            reverse_ratio: tx.reverse_ratio,
            front_power_share_pct: car.powertrain.live_front_power_share() * 100.0,
            axle_diff: tx.differential,
            centre_max_lock_nm: cd.max_lock_nm,
            centre_base_pressure: cd.base_pressure,
            centre_throttle_gain: cd.throttle_gain,
            centre_brake_release: cd.brake_release,
            centre_handbrake_disconnect: cd.handbrake_disconnect,
            clutch_capacity_nm: tx.clutch_capacity_nm,
            gearbox_type: sp.gearbox_type,
            shift_time_s: sp.resolved_shift_time_s(),
            reengage_time_s: sp.resolved_reengage_time_s(),
            shaft_rate_nm_per_rad: tx.shaft_rate,
            auto_shift_points: sp.auto_shift_points,
            torque_multiplier_pct: 100.0,
            base_torque_nm: eng.torque_nm,
            idle_rpm: eng.idle_rpm,
            redline_rpm: eng.redline_rpm,
            flywheel_inertia_kg_m2: eng.inertia_kg_m2,
            turbo: eng.turbo,
            turbo_spool_s: eng.turbo_spool_s.unwrap_or(0.18),
            turbo_decay_s: eng.turbo_decay_s.unwrap_or(0.25),
            als_mode,
            als_trigger_rpm: als.trigger_rpm,
            als_cutoff_rpm: als.cutoff_rpm,
            als_impulse_gain: als.impulse_gain,
            als_max_boost_pct: als.max_boost * 100.0,
            als_energy_tau_s: als.energy_tau_s,
            als_engine_brake_reduction_pct: als.engine_brake_reduction * 100.0,
            als_decay_scale: als.decay_scale,
            als_shift_pop_gain: als.shift_pop_gain,
            brake_torque_nm: car.powertrain.live_service_brake_torque_nm(),
            front_brake_share_pct: car.powertrain.live_front_brake_share() * 100.0,
            handbrake_torque_nm: car.powertrain.live_handbrake_torque_nm(),
            steering_response_s: car.steering_response_s,
            steering_compliance_scale: ch.steering_compliance_scale.unwrap_or(1.0),
            mass_kg: ch.mass_kg,
            front_weight_share_pct: ch.front_weight_share * 100.0,
            cg_height_m: ch.center_height_m.axle_heights_m(),
            unsprung_kg: ch.unsprung_kg,
            inertia_kg_m2: ch.inertia_kg_m2,
            aero_n_at_150_kmh: ch.aero_n_at_150_kmh,
            drag_area_m2: ch.drag_area_m2(),
        }
    }

    /// Enforces all physical invariants so hot-applying can never produce NaN,
    /// negative sprung mass, inverted bump/droop windows, or singular curves.
    pub(super) fn sanitize(&mut self) {
        self.ride_height_mm = self.ride_height_mm.clamp(-55.0, 55.0);
        for a in &mut self.axles {
            a.spring_n_per_mm = a.spring_n_per_mm.clamp(8.0, 180.0);
            a.bump_mm = a.bump_mm.clamp(35.0, 220.0);
            a.droop_mm = a.droop_mm.clamp(35.0, 220.0);
            a.compression_n_s_per_m = a.compression_n_s_per_m.clamp(300.0, 18000.0);
            a.rebound_n_s_per_m = a.rebound_n_s_per_m.clamp(400.0, 24000.0);
            a.compression_knee_mps = a.compression_knee_mps.clamp(0.05, 2.5);
            a.rebound_knee_mps = a.rebound_knee_mps.clamp(0.05, 2.5);
            a.hydraulic_window_mm = a.hydraulic_window_mm.clamp(2.0, (a.bump_mm - 5.0).max(2.0));
            a.hydraulic_n_s_per_m = a.hydraulic_n_s_per_m.clamp(500.0, 120000.0);
            a.hydraulic_knee_mps = a.hydraulic_knee_mps.clamp(0.05, 3.0);
            a.bump_rubber_window_mm = a
                .bump_rubber_window_mm
                .clamp(2.0, (a.bump_mm - 5.0).max(2.0));
            a.bump_rubber_n_per_mm2 = a.bump_rubber_n_per_mm2.clamp(0.2, 60.0);
            a.top_out_window_mm = a
                .top_out_window_mm
                .clamp(2.0, (a.droop_mm - 5.0).max(2.0));
            a.top_out_n_per_mm2 = a.top_out_n_per_mm2.clamp(0.2, 60.0);
            a.arb_nm_per_deg = a.arb_nm_per_deg.clamp(0.0, 180.0);
            a.camber_deg = a.camber_deg.clamp(-7.5, 3.0);
            a.toe_in_deg = a.toe_in_deg.clamp(-3.0, 3.0);
        }

        self.tread_width_mm = self.tread_width_mm.clamp(100.0, 450.0);
        self.crown_drop_mm = self.crown_drop_mm.clamp(2.0, 20.0);
        self.rubber_fraction_pct = self.rubber_fraction_pct.clamp(20.0, 100.0);
        self.tire_reference_load_n = self.tire_reference_load_n.clamp(1000.0, 8000.0);

        self.final_drive = self.final_drive.clamp(1.8, 9.5);
        self.primary_ratio = self.primary_ratio.clamp(0.4, 2.5);
        self.gear_count = self.gear_count.clamp(1, 6);
        for g in &mut self.gears {
            *g = g.clamp(0.45, 5.5);
        }
        self.front_power_share_pct = self.front_power_share_pct.clamp(10.0, 90.0);
        for diff in &mut self.axle_diff {
            diff[0] = diff[0].clamp(0.0, 250.0);
            diff[1] = diff[1].clamp(0.0, 1.0);
            diff[2] = diff[2].clamp(0.0, 1.0);
        }
        self.centre_max_lock_nm = self.centre_max_lock_nm.clamp(0.0, 600.0);
        self.centre_base_pressure = self.centre_base_pressure.clamp(0.0, 1.0);
        self.centre_throttle_gain = self.centre_throttle_gain.clamp(0.0, 1.5);
        self.centre_brake_release = self.centre_brake_release.clamp(0.0, 1.0);
        self.clutch_capacity_nm = self.clutch_capacity_nm.clamp(150.0, 2200.0);
        self.shift_time_s = self.shift_time_s.clamp(0.025, 0.45);
        self.reengage_time_s = self
            .reengage_time_s
            .clamp(0.008, self.shift_time_s.max(0.01));

        self.torque_multiplier_pct = self.torque_multiplier_pct.clamp(40.0, 220.0);
        self.idle_rpm = self.idle_rpm.clamp(600.0, 2800.0);
        self.redline_rpm = self.redline_rpm.clamp(self.idle_rpm + 600.0, 11500.0);
        self.flywheel_inertia_kg_m2 = self.flywheel_inertia_kg_m2.clamp(0.06, 0.90);
        self.turbo_spool_s = self.turbo_spool_s.clamp(0.02, 1.20);
        self.turbo_decay_s = self.turbo_decay_s.clamp(0.04, 1.50);
        self.als_trigger_rpm = self.als_trigger_rpm.clamp(2200.0, (self.redline_rpm - 200.0).max(2200.0));
        self.als_cutoff_rpm = self
            .als_cutoff_rpm
            .clamp(self.idle_rpm + 300.0, (self.als_trigger_rpm - 300.0).max(self.idle_rpm + 300.0));
        self.als_impulse_gain = self.als_impulse_gain.clamp(0.0, 2.5);
        self.als_max_boost_pct = self.als_max_boost_pct.clamp(0.0, 95.0);
        self.als_energy_tau_s = self.als_energy_tau_s.clamp(0.015, 0.30);
        self.als_engine_brake_reduction_pct = self.als_engine_brake_reduction_pct.clamp(0.0, 65.0);
        self.als_decay_scale = self.als_decay_scale.clamp(0.50, 3.0);
        self.als_shift_pop_gain = self.als_shift_pop_gain.clamp(0.0, 1.5);
        self.base_torque_nm[0][0] = 0.0;
        self.base_torque_nm[0][1] = self.base_torque_nm[0][1].clamp(0.0, 300.0);
        for i in 1..TORQUE_CURVE_POINTS {
            let prev_rpm = self.base_torque_nm[i - 1][0];
            if self.base_torque_nm[i][0] <= prev_rpm + 50.0 {
                self.base_torque_nm[i][0] = prev_rpm + 250.0;
            }
            self.base_torque_nm[i][1] = self.base_torque_nm[i][1].clamp(0.0, 1400.0);
        }

        self.brake_torque_nm = self.brake_torque_nm.clamp(400.0, 7500.0);
        self.front_brake_share_pct = self.front_brake_share_pct.clamp(30.0, 90.0);
        self.handbrake_torque_nm = self.handbrake_torque_nm.clamp(0.0, 4000.0);
        self.steering_response_s = self.steering_response_s.clamp(0.008, 0.220);
        self.steering_compliance_scale = self.steering_compliance_scale.clamp(0.15, 2.50);

        self.unsprung_kg[0] = self.unsprung_kg[0].clamp(14.0, 95.0);
        self.unsprung_kg[1] = self.unsprung_kg[1].clamp(14.0, 95.0);
        let min_mass = 2.0 * (self.unsprung_kg[0] + self.unsprung_kg[1]) + 220.0;
        self.mass_kg = self.mass_kg.clamp(min_mass.max(550.0), 2500.0);
        let min_front_share = ((2.0 * self.unsprung_kg[0] + 60.0) / self.mass_kg).clamp(0.20, 0.50);
        let max_front_share =
            (1.0 - (2.0 * self.unsprung_kg[1] + 60.0) / self.mass_kg).clamp(0.50, 0.80);
        self.front_weight_share_pct = (self.front_weight_share_pct * 0.01)
            .clamp(min_front_share, max_front_share)
            * 100.0;
        self.cg_height_m[0] = self.cg_height_m[0].clamp(0.24, 0.98);
        self.cg_height_m[1] = self.cg_height_m[1].clamp(0.24, 0.98);
        self.inertia_kg_m2[0] = self.inertia_kg_m2[0].clamp(300.0, 4500.0);
        self.inertia_kg_m2[1] = self.inertia_kg_m2[1].clamp(350.0, 5000.0);
        self.inertia_kg_m2[2] = self.inertia_kg_m2[2].clamp(150.0, 2200.0);
        self.aero_n_at_150_kmh[0] = self.aero_n_at_150_kmh[0].clamp(0.0, 1800.0);
        self.aero_n_at_150_kmh[1] = self.aero_n_at_150_kmh[1].clamp(0.0, 2400.0);
        self.drag_area_m2 = self.drag_area_m2.clamp(0.20, 2.00);
    }

    pub(super) fn effective_torque_curve(&self) -> [[f32; 2]; TORQUE_CURVE_POINTS] {
        let scale = self.torque_multiplier_pct * 0.01;
        std::array::from_fn(|i| [self.base_torque_nm[i][0], self.base_torque_nm[i][1] * scale])
    }

    pub(super) fn apply_gearbox_type_preset(&mut self, gearbox_type: GearboxType) {
        let d = gearbox_type.defaults();
        self.gearbox_type = gearbox_type;
        self.shift_time_s = d.shift_time_s;
        self.reengage_time_s = d.reengage_time_s;
    }

    pub(super) fn apply_als_mode_preset(&mut self, mode: AntiLagMode) {
        let d = mode.defaults();
        self.als_mode = mode;
        if mode != AntiLagMode::Off {
            self.als_trigger_rpm = d.trigger_rpm;
            self.als_cutoff_rpm = d.cutoff_rpm;
            self.als_impulse_gain = d.impulse_gain;
            self.als_max_boost_pct = d.max_boost * 100.0;
            self.als_energy_tau_s = d.energy_tau_s;
            self.als_engine_brake_reduction_pct = d.engine_brake_reduction * 100.0;
            self.als_decay_scale = d.decay_scale;
            self.als_shift_pop_gain = d.shift_pop_gain;
        }
    }

    pub(super) fn engine_spec(&self) -> EngineSpec {
        let anti_lag = self.turbo.then_some(AntiLagSpec {
            mode: self.als_mode,
            trigger_rpm: Some(self.als_trigger_rpm),
            cutoff_rpm: Some(self.als_cutoff_rpm),
            impulse_gain: Some(self.als_impulse_gain),
            max_boost: Some(self.als_max_boost_pct * 0.01),
            energy_tau_s: Some(self.als_energy_tau_s),
            engine_brake_reduction: Some(self.als_engine_brake_reduction_pct * 0.01),
            decay_scale: Some(self.als_decay_scale),
            shift_pop_gain: Some(self.als_shift_pop_gain),
        });
        EngineSpec {
            idle_rpm: self.idle_rpm,
            redline_rpm: self.redline_rpm,
            inertia_kg_m2: self.flywheel_inertia_kg_m2,
            turbo: self.turbo,
            turbo_spool_s: Some(self.turbo_spool_s),
            turbo_decay_s: Some(self.turbo_decay_s),
            anti_lag,
            torque_nm: self.effective_torque_curve(),
        }
    }

    pub(super) fn transmission_spec(&self) -> TransmissionSpec {
        TransmissionSpec {
            layout: self.drive_layout,
            gears: self.gears,
            gear_count: self.gear_count,
            reverse_ratio: self.reverse_ratio,
            primary_ratio: self.primary_ratio,
            final_drive: self.final_drive,
            clutch_capacity_nm: self.clutch_capacity_nm,
            differential: self.axle_diff,
            shaft_rate: self.shaft_rate_nm_per_rad,
            shift_profile: Some(ShiftProfile {
                gearbox_type: self.gearbox_type,
                shift_time_s: Some(self.shift_time_s),
                reengage_time_s: Some(self.reengage_time_s),
                auto_shift_points: self.auto_shift_points,
            }),
            centre_differential: Some(CentreDifferentialSpec {
                front_torque_share: Some(self.front_power_share_pct * 0.01),
                max_lock_nm: self.centre_max_lock_nm,
                base_pressure: self.centre_base_pressure,
                throttle_gain: self.centre_throttle_gain,
                brake_release: self.centre_brake_release,
                handbrake_disconnect: self.centre_handbrake_disconnect,
            }),
        }
    }

    pub(super) fn footprint_profile(&self) -> FootprintProfile {
        let mut p = FootprintProfile::for_tires(self.tires);
        p.tread_width_m = self.tread_width_mm * 0.001;
        p.crown_drop_m = self.crown_drop_mm * 0.001;
        p.rubber_fraction = self.rubber_fraction_pct * 0.01;
        p
    }

    /// Returns `(peak_hp_ch, peak_hp_rpm, peak_torque_nm, peak_torque_rpm)`.
    pub(super) fn peak_power_and_torque(&self) -> (f32, f32, f32, f32) {
        let curve = self.effective_torque_curve();
        let mut max_hp = 0.0_f32;
        let mut max_hp_rpm = self.idle_rpm;
        let mut max_tq = 0.0_f32;
        let mut max_tq_rpm = self.idle_rpm;
        let steps = 160;
        let start = self.idle_rpm.max(500.0);
        let end = self.redline_rpm.max(start + 100.0);
        for i in 0..=steps {
            let rpm = start + (end - start) * (i as f32 / steps as f32);
            let tq = torque_at(&curve, rpm).max(0.0);
            // Metric horsepower (ch): P_W = T * omega, 1 ch = 735.49875 W
            // omega = rpm * 2*pi/60 => ch = T * rpm / 7023.504
            let hp = tq * rpm / 7023.504;
            if tq > max_tq {
                max_tq = tq;
                max_tq_rpm = rpm;
            }
            if hp > max_hp {
                max_hp = hp;
                max_hp_rpm = rpm;
            }
        }
        (max_hp, max_hp_rpm, max_tq, max_tq_rpm)
    }

    pub(super) fn power_to_weight_kg_per_hp(&self) -> f32 {
        let (hp, _, _, _) = self.peak_power_and_torque();
        if hp > 1.0 {
            self.mass_kg / hp
        } else {
            99.9
        }
    }

    pub(super) fn driven_wheel_radius_m(&self, axles: &Axles) -> f32 {
        match self.drive_layout {
            DriveLayout::Fwd => axles.chassis.wheel_radius_m[0],
            DriveLayout::Rwd => axles.chassis.wheel_radius_m[1],
            DriveLayout::Awd => {
                0.5 * (axles.chassis.wheel_radius_m[0] + axles.chassis.wheel_radius_m[1])
            }
        }
    }

    pub(super) fn gear_speed_kmh(&self, gear_1_based: usize, rpm: f32, axles: &Axles) -> f32 {
        let idx = gear_1_based.saturating_sub(1).min(5);
        let reduction = (self.gears[idx] * self.primary_ratio * self.final_drive).max(0.05);
        let wheel_rad_s = (rpm / RPM_PER_RADIAN) / reduction;
        let radius = self.driven_wheel_radius_m(axles);
        wheel_rad_s * radius * 3.6
    }

    pub(super) fn theoretical_vmax_kmh(&self, axles: &Axles) -> f32 {
        let top = (self.gear_count as usize).clamp(1, 6);
        self.gear_speed_kmh(top, self.redline_rpm, axles)
    }

    /// Damper shaft force in Newtons at `speed_mps` (>0 compression, <0 rebound).
    pub(super) fn damper_force_at(&self, axle: usize, speed_mps: f32) -> f32 {
        let a = self.axles[axle.min(1)];
        let (damping, knee) = if speed_mps >= 0.0 {
            (a.compression_n_s_per_m, a.compression_knee_mps.max(0.01))
        } else {
            (a.rebound_n_s_per_m, a.rebound_knee_mps.max(0.01))
        };
        damping * speed_mps / (1.0 + speed_mps.abs() / knee)
    }

    /// Applies the sanitized snapshot directly to `axles` and `car` at 120 Hz,
    /// with gentle equilibrium re-stabilization when mass or ride height changes.
    pub(super) fn apply_to(
        &self,
        car: &mut Car,
        previous_car: &mut Car,
        axles: &mut Axles,
        terrain: Option<&Terrain>,
        is_paused: bool,
    ) {
        let mut clean = *self;
        clean.sanitize();

        let prev_static_rh = axles.static_ride_height_for(car.tires);
        let prev_mass = axles.chassis.mass_kg;
        let prev_rh_off = axles.ride_height_offset;

        // 1. Chassis & Aero
        axles.chassis.mass_kg = clean.mass_kg;
        axles.chassis.front_weight_share = clean.front_weight_share_pct * 0.01;
        axles.chassis.center_height_m = SprungCenterHeight::PerAxle(clean.cg_height_m);
        axles.chassis.unsprung_kg = clean.unsprung_kg;
        axles.chassis.inertia_kg_m2 = clean.inertia_kg_m2;
        axles.chassis.aero_n_at_150_kmh = clean.aero_n_at_150_kmh;
        axles.chassis.drag_area_m2 = Some(clean.drag_area_m2);
        axles.chassis.steering_compliance_scale = Some(clean.steering_compliance_scale);
        axles.chassis.tire_reference_load_n = Some(clean.tire_reference_load_n);

        // 2. Suspensions & Geometry
        axles.ride_height_offset = clean.ride_height_mm * 0.001;
        for axle in 0..2 {
            let a = clean.axles[axle];
            if axles.has_anti_roll(axle) {
                axles.bar_stiffness[axle] = a.arb_nm_per_deg * (180.0 / std::f32::consts::PI);
            } else {
                axles.bar_stiffness[axle] = 0.0;
            }
            for side in 0..2 {
                let i = axle * 2 + side;
                let strut = &mut axles.wheels[i];
                strut.setup.spring = a.spring_n_per_mm * 1000.0;
                strut.setup.bump = a.bump_mm * 0.001;
                strut.setup.droop = a.droop_mm * 0.001;
                strut.setup.bump_damping = a.compression_n_s_per_m;
                strut.setup.rebound_damping = a.rebound_n_s_per_m;
                strut.setup.damper = DamperSetup {
                    compression_knee: a.compression_knee_mps,
                    rebound_knee: a.rebound_knee_mps,
                    hydraulic_window: a.hydraulic_window_mm * 0.001,
                    hydraulic_rate: a.hydraulic_n_s_per_m,
                    hydraulic_knee: a.hydraulic_knee_mps,
                    rubber_window: a.bump_rubber_window_mm * 0.001,
                    rubber_rate: a.bump_rubber_n_per_mm2 * 1e6,
                    top_out_window: a.top_out_window_mm * 0.001,
                    top_out_rate: a.top_out_n_per_mm2 * 1e6,
                };
                strut.setup.camber = -a.camber_deg.to_radians();
                strut.toe_in = a.toe_in_deg.to_radians();
            }
        }
        axles.wheel_widths = [clean.tread_width_mm * 0.001; 4];

        // Recompute CG, static loads, preloads, and static travels cleanly.
        axles.recompute_mass_and_equilibrium();

        // 3. Tires & Footprint
        car.tires = clean.tires;
        car.footprint_profile = clean.footprint_profile();

        // 4. Steering & Powertrain / Engine / Brakes
        car.steering_response_s = clean.steering_response_s;
        car.powertrain.apply_live_tuning(
            clean.engine_spec(),
            clean.transmission_spec(),
            clean.front_power_share_pct * 0.01,
            clean.brake_torque_nm,
            clean.front_brake_share_pct * 0.01,
            clean.handbrake_torque_nm,
        );

        // 5. Gentle physical re-stabilization when ride height or mass changes.
        let new_static_rh = axles.static_ride_height_for(car.tires);
        let rh_delta = new_static_rh - prev_static_rh;
        let mass_delta = (clean.mass_kg - prev_mass).abs();
        let rh_off_delta = (axles.ride_height_offset - prev_rh_off).abs();

        for (wheel, strut) in car.wheels.iter_mut().zip(axles.wheels) {
            wheel.travel = wheel.travel.clamp(-strut.setup.droop, strut.setup.bump);
        }
        if rh_delta.abs() > 1e-5 {
            car.position.y += rh_delta.clamp(-0.08, 0.08);
            if let Some(t) = terrain
                && let Some(ground) = t.ground(car.position.xz(), car.position.y)
            {
                car.position.y = car.position.y.max(ground.height + 0.18);
            }
            let slow_or_paused = is_paused || car.horizontal_speed() < 0.6;
            for (wheel, strut) in car.wheels.iter_mut().zip(axles.wheels) {
                if slow_or_paused {
                    wheel.travel = strut.static_travel;
                }
                wheel.speed *= 0.5;
            }
            car.velocity.y *= 0.5;
        } else if mass_delta > 2.0 || rh_off_delta > 1e-4 {
            car.velocity.y *= 0.7;
            for wheel in &mut car.wheels {
                wheel.speed *= 0.7;
            }
        }

        car.update_wheel_poses(*axles);
        if is_paused {
            *previous_car = *car;
        }
    }

    pub(super) fn apply_to_spawn(&self, spawn: &mut Car, axles: &Axles) {
        let mut prev_dummy = *spawn;
        let mut axles_copy = *axles;
        self.apply_to(spawn, &mut prev_dummy, &mut axles_copy, None, true);
        for (wheel, strut) in spawn.wheels.iter_mut().zip(axles.wheels) {
            wheel.travel = strut.static_travel;
            wheel.speed = 0.0;
        }
        spawn.update_wheel_poses(*axles);
    }

    pub(super) fn tab_modified(&self, stock: &Self, tab: TuningTab) -> bool {
        let neq = |a: f32, b: f32, eps: f32| (a - b).abs() > eps;
        match tab {
            TuningTab::Suspensions => {
                neq(self.ride_height_mm, stock.ride_height_mm, 0.05)
                    || (0..2).any(|i| {
                        let (a, b) = (self.axles[i], stock.axles[i]);
                        neq(a.spring_n_per_mm, b.spring_n_per_mm, 0.05)
                            || neq(a.bump_mm, b.bump_mm, 0.2)
                            || neq(a.droop_mm, b.droop_mm, 0.2)
                            || neq(a.compression_n_s_per_m, b.compression_n_s_per_m, 5.0)
                            || neq(a.rebound_n_s_per_m, b.rebound_n_s_per_m, 5.0)
                            || neq(a.compression_knee_mps, b.compression_knee_mps, 0.005)
                            || neq(a.rebound_knee_mps, b.rebound_knee_mps, 0.005)
                            || neq(a.hydraulic_window_mm, b.hydraulic_window_mm, 0.1)
                            || neq(a.hydraulic_n_s_per_m, b.hydraulic_n_s_per_m, 20.0)
                            || neq(a.hydraulic_knee_mps, b.hydraulic_knee_mps, 0.005)
                            || neq(a.bump_rubber_window_mm, b.bump_rubber_window_mm, 0.1)
                            || neq(a.bump_rubber_n_per_mm2, b.bump_rubber_n_per_mm2, 0.05)
                            || neq(a.top_out_window_mm, b.top_out_window_mm, 0.1)
                            || neq(a.top_out_n_per_mm2, b.top_out_n_per_mm2, 0.05)
                            || neq(a.arb_nm_per_deg, b.arb_nm_per_deg, 0.05)
                    })
            }
            TuningTab::GeometryTires => {
                self.tires != stock.tires
                    || neq(self.tread_width_mm, stock.tread_width_mm, 0.2)
                    || neq(self.crown_drop_mm, stock.crown_drop_mm, 0.05)
                    || neq(self.rubber_fraction_pct, stock.rubber_fraction_pct, 0.2)
                    || neq(self.tire_reference_load_n, stock.tire_reference_load_n, 5.0)
                    || (0..2).any(|i| {
                        neq(self.axles[i].camber_deg, stock.axles[i].camber_deg, 0.02)
                            || neq(self.axles[i].toe_in_deg, stock.axles[i].toe_in_deg, 0.01)
                    })
            }
            TuningTab::TransmissionDiffs => {
                self.drive_layout != stock.drive_layout
                    || neq(self.final_drive, stock.final_drive, 0.005)
                    || neq(self.primary_ratio, stock.primary_ratio, 0.005)
                    || neq(self.front_power_share_pct, stock.front_power_share_pct, 0.2)
                    || neq(self.centre_max_lock_nm, stock.centre_max_lock_nm, 0.5)
                    || neq(self.centre_base_pressure, stock.centre_base_pressure, 0.005)
                    || neq(self.centre_throttle_gain, stock.centre_throttle_gain, 0.005)
                    || neq(self.centre_brake_release, stock.centre_brake_release, 0.005)
                    || self.centre_handbrake_disconnect != stock.centre_handbrake_disconnect
                    || neq(self.clutch_capacity_nm, stock.clutch_capacity_nm, 2.0)
                    || self.gearbox_type != stock.gearbox_type
                    || neq(self.shift_time_s, stock.shift_time_s, 0.002)
                    || neq(self.reengage_time_s, stock.reengage_time_s, 0.002)
                    || (0..6).any(|i| neq(self.gears[i], stock.gears[i], 0.005))
                    || (0..2).any(|a| {
                        neq(self.axle_diff[a][0], stock.axle_diff[a][0], 0.2)
                            || neq(self.axle_diff[a][1], stock.axle_diff[a][1], 0.005)
                            || neq(self.axle_diff[a][2], stock.axle_diff[a][2], 0.005)
                    })
            }
            TuningTab::EngineTurbo => {
                neq(self.torque_multiplier_pct, stock.torque_multiplier_pct, 0.2)
                    || neq(self.idle_rpm, stock.idle_rpm, 5.0)
                    || neq(self.redline_rpm, stock.redline_rpm, 10.0)
                    || neq(self.flywheel_inertia_kg_m2, stock.flywheel_inertia_kg_m2, 0.003)
                    || self.turbo != stock.turbo
                    || neq(self.turbo_spool_s, stock.turbo_spool_s, 0.003)
                    || neq(self.turbo_decay_s, stock.turbo_decay_s, 0.003)
                    || self.als_mode != stock.als_mode
                    || neq(self.als_trigger_rpm, stock.als_trigger_rpm, 10.0)
                    || neq(self.als_cutoff_rpm, stock.als_cutoff_rpm, 10.0)
                    || neq(self.als_impulse_gain, stock.als_impulse_gain, 0.01)
                    || neq(self.als_max_boost_pct, stock.als_max_boost_pct, 0.5)
                    || neq(self.als_energy_tau_s, stock.als_energy_tau_s, 0.002)
                    || neq(
                        self.als_engine_brake_reduction_pct,
                        stock.als_engine_brake_reduction_pct,
                        0.5,
                    )
                    || neq(self.als_decay_scale, stock.als_decay_scale, 0.01)
                    || neq(self.als_shift_pop_gain, stock.als_shift_pop_gain, 0.01)
                    || (1..TORQUE_CURVE_POINTS).any(|i| {
                        neq(self.base_torque_nm[i][1], stock.base_torque_nm[i][1], 0.5)
                    })
            }
            TuningTab::BrakesSteering => {
                neq(self.brake_torque_nm, stock.brake_torque_nm, 5.0)
                    || neq(self.front_brake_share_pct, stock.front_brake_share_pct, 0.2)
                    || neq(self.handbrake_torque_nm, stock.handbrake_torque_nm, 5.0)
                    || neq(self.steering_response_s, stock.steering_response_s, 0.001)
                    || neq(
                        self.steering_compliance_scale,
                        stock.steering_compliance_scale,
                        0.005,
                    )
            }
            TuningTab::ChassisAero => {
                neq(self.mass_kg, stock.mass_kg, 0.5)
                    || neq(
                        self.front_weight_share_pct,
                        stock.front_weight_share_pct,
                        0.1,
                    )
                    || neq(self.cg_height_m[0], stock.cg_height_m[0], 0.002)
                    || neq(self.cg_height_m[1], stock.cg_height_m[1], 0.002)
                    || neq(self.unsprung_kg[0], stock.unsprung_kg[0], 0.1)
                    || neq(self.unsprung_kg[1], stock.unsprung_kg[1], 0.1)
                    || neq(self.inertia_kg_m2[0], stock.inertia_kg_m2[0], 2.0)
                    || neq(self.inertia_kg_m2[1], stock.inertia_kg_m2[1], 2.0)
                    || neq(self.inertia_kg_m2[2], stock.inertia_kg_m2[2], 2.0)
                    || neq(self.aero_n_at_150_kmh[0], stock.aero_n_at_150_kmh[0], 1.0)
                    || neq(self.aero_n_at_150_kmh[1], stock.aero_n_at_150_kmh[1], 1.0)
                    || neq(self.drag_area_m2, stock.drag_area_m2, 0.003)
            }
        }
    }

    pub(super) fn any_modified(&self, stock: &Self) -> bool {
        TuningTab::ALL.iter().any(|&t| self.tab_modified(stock, t))
    }

    pub(super) fn approx_eq(&self, other: &Self) -> bool {
        !self.any_modified(other)
    }
}

#[derive(Default)]
pub(super) struct PitwallUiState {
    pub(super) scroll_y: [f32; 6],
    pub(super) dragging_slider: Option<&'static str>,
    pub(super) dragging_dyno_node: Option<usize>,
    pub(super) last_click_id: Option<&'static str>,
    pub(super) last_click_time: f64,
    pub(super) editing_id: Option<&'static str>,
    pub(super) editing_buf: String,
    pub(super) hovered_tooltip: Option<&'static str>,
    pub(super) preset_drawer_open: bool,
    pub(super) editing_preset_name: bool,
    pub(super) preset_name_buf: String,
    pub(super) toast: Option<(String, f64, bool)>,
    pub(super) panel_rect: [f32; 4],
}

pub(super) struct LiveTuningState {
    pub(super) open: bool,
    pub(super) car_id: String,
    pub(super) car_name: String,
    pub(super) stock: LiveTuningSnapshot,
    pub(super) working: LiveTuningSnapshot,
    pub(super) applied: LiveTuningSnapshot,
    pub(super) live_mode: bool,
    pub(super) comparing_stock: bool,
    pub(super) expert_mode: bool,
    pub(super) keep_on_restart: bool,
    pub(super) paused_by_workshop: bool,
    pub(super) dock: DockMode,
    pub(super) tab: TuningTab,
    pub(super) has_anti_roll: [bool; 2],
    pub(super) presets: Vec<String>,
    pub(super) active_preset: Option<String>,
    pub(super) ui: PitwallUiState,
    #[cfg(not(feature = "demo"))]
    pub(super) review_override: Option<ReviewSetupConfig>,
}

#[cfg(not(feature = "demo"))]
#[derive(Clone, Copy, Debug)]
pub(super) struct ReviewSetupConfig {
    pub(super) tab: TuningTab,
    pub(super) expert_mode: bool,
    pub(super) dock: DockMode,
    pub(super) comparing_stock: bool,
    pub(super) staged_pending: bool,
    pub(super) preset_drawer_open: bool,
}

impl LiveTuningState {
    pub(super) fn new(car_id: &str, car_name: &str, car: &Car, axles: &Axles) -> Self {
        let stock = LiveTuningSnapshot::capture(car, axles);
        let mut state = Self {
            open: false,
            car_id: car_id.to_owned(),
            car_name: car_name.to_owned(),
            stock,
            working: stock,
            applied: stock,
            live_mode: true,
            comparing_stock: false,
            expert_mode: false,
            keep_on_restart: true,
            paused_by_workshop: false,
            dock: DockMode::Left,
            tab: TuningTab::Suspensions,
            has_anti_roll: [axles.has_anti_roll(0), axles.has_anti_roll(1)],
            presets: Vec::new(),
            active_preset: None,
            ui: PitwallUiState {
                preset_name_buf: "mon-setup".to_owned(),
                ..PitwallUiState::default()
            },
            #[cfg(not(feature = "demo"))]
            review_override: None,
        };
        state.refresh_presets();
        state
    }

    pub(super) fn is_open(&self) -> bool {
        #[cfg(not(feature = "demo"))]
        if self.review_override.is_some() {
            return true;
        }
        self.open
    }

    pub(super) fn is_capturing_text(&self) -> bool {
        self.is_open() && (self.ui.editing_id.is_some() || self.ui.editing_preset_name)
    }

    pub(super) fn toggle_open(&mut self) {
        self.open = !self.open;
        if !self.open {
            self.paused_by_workshop = false;
            self.ui.dragging_slider = None;
            self.ui.dragging_dyno_node = None;
            self.ui.editing_id = None;
            self.ui.editing_preset_name = false;
            self.ui.preset_drawer_open = false;
        } else {
            self.refresh_presets();
        }
    }

    pub(super) fn open_from_pause(&mut self) {
        self.open = true;
        self.paused_by_workshop = true;
        self.refresh_presets();
    }

    pub(super) fn has_staged_changes(&self) -> bool {
        !self.live_mode && !self.working.approx_eq(&self.applied)
    }

    pub(super) fn active_physics_snapshot(&self) -> LiveTuningSnapshot {
        if self.comparing_stock {
            self.stock
        } else {
            self.applied
        }
    }

    pub(super) fn push_toast(&mut self, msg: impl Into<String>, now: f64, ok: bool) {
        self.ui.toast = Some((msg.into(), now + 3.2, ok));
    }

    /// Re-captures `stock` cleanly if the user reloads `car.json` / `suspension.json` via F10.
    pub(super) fn recapture_stock(&mut self, car: &Car, axles: &Axles) {
        let fresh = LiveTuningSnapshot::capture(car, axles);
        self.stock = fresh;
        self.working = fresh;
        self.applied = fresh;
        self.comparing_stock = false;
        self.has_anti_roll = [axles.has_anti_roll(0), axles.has_anti_roll(1)];
    }

    /// Called on stage restart: if `keep_on_restart` is false, restores Stock cleanly.
    pub(super) fn on_stage_reset(
        &mut self,
        spawn: &mut Car,
        car: &mut Car,
        previous_car: &mut Car,
        axles: &mut Axles,
    ) {
        if !self.keep_on_restart {
            self.working = self.stock;
            self.applied = self.stock;
            self.comparing_stock = false;
            self.stock.apply_to_spawn(spawn, axles);
            self.stock.apply_to(car, previous_car, axles, None, true);
        } else {
            let active = self.active_physics_snapshot();
            active.apply_to_spawn(spawn, axles);
            active.apply_to(car, previous_car, axles, None, true);
        }
    }

    pub(super) fn apply_active_to_sim(
        &mut self,
        spawn: &mut Car,
        car: &mut Car,
        previous_car: &mut Car,
        axles: &mut Axles,
        terrain: &Terrain,
        is_paused: bool,
    ) {
        self.working.sanitize();
        if self.live_mode {
            self.applied = self.working;
        }
        let active = self.active_physics_snapshot();
        active.apply_to(car, previous_car, axles, Some(terrain), is_paused);
        if self.keep_on_restart {
            active.apply_to_spawn(spawn, axles);
        }
    }

    pub(super) fn commit_staged(
        &mut self,
        spawn: &mut Car,
        car: &mut Car,
        previous_car: &mut Car,
        axles: &mut Axles,
        terrain: &Terrain,
        is_paused: bool,
    ) {
        self.working.sanitize();
        self.applied = self.working;
        self.comparing_stock = false;
        let active = self.applied;
        active.apply_to(car, previous_car, axles, Some(terrain), is_paused);
        if self.keep_on_restart {
            active.apply_to_spawn(spawn, axles);
        }
    }

    fn presets_dir(&self) -> PathBuf {
        crate::storage::live_setups_dir(&self.car_id)
    }

    pub(super) fn refresh_presets(&mut self) {
        let dir = self.presets_dir();
        let mut names = Vec::new();
        if let Ok(entries) = fs::read_dir(&dir) {
            for entry in entries.flatten() {
                let path = entry.path();
                if path.is_file()
                    && path
                        .extension()
                        .and_then(|e| e.to_str())
                        .is_some_and(|e| e.eq_ignore_ascii_case("json"))
                    && let Some(stem) = path.file_stem().and_then(|s| s.to_str())
                {
                    names.push(stem.to_owned());
                }
            }
        }
        names.sort_by(|a, b| a.to_lowercase().cmp(&b.to_lowercase()));
        self.presets = names;
    }

    pub(super) fn save_preset(&mut self, raw_name: &str) -> Result<PathBuf, String> {
        let clean_name = crate::storage::sanitize_component(raw_name.trim());
        let dir = self.presets_dir();
        fs::create_dir_all(&dir).map_err(|e| format!("Création dossier impossible : {e}"))?;
        let path = dir.join(format!("{clean_name}.json"));
        let mut snap = self.working;
        snap.sanitize();
        let json = serde_json::to_string_pretty(&snap)
            .map_err(|e| format!("Sérialisation JSON impossible : {e}"))?;
        fs::write(&path, format!("{json}\n"))
            .map_err(|e| format!("Écriture preset impossible : {e}"))?;
        self.active_preset = Some(clean_name);
        self.refresh_presets();
        Ok(path)
    }

    pub(super) fn load_preset(&mut self, name: &str) -> Result<(), String> {
        let path = self
            .presets_dir()
            .join(format!("{}.json", crate::storage::sanitize_component(name)));
        let data = fs::read_to_string(&path).map_err(|e| format!("Lecture impossible : {e}"))?;
        let mut snap: LiveTuningSnapshot =
            serde_json::from_str(&data).map_err(|e| format!("JSON invalide : {e}"))?;
        snap.sanitize();
        self.working = snap;
        self.comparing_stock = false;
        self.active_preset = Some(name.to_owned());
        Ok(())
    }

    pub(super) fn delete_preset(&mut self, name: &str) -> Result<(), String> {
        let path = self
            .presets_dir()
            .join(format!("{}.json", crate::storage::sanitize_component(name)));
        fs::remove_file(&path).map_err(|e| format!("Suppression impossible : {e}"))?;
        if self.active_preset.as_deref() == Some(name) {
            self.active_preset = None;
        }
        self.refresh_presets();
        Ok(())
    }

    /// Exports an SDK-ready snapshot into `Config/live-setups/<car_id>/sdk-export/`
    /// without ever touching repository files.
    pub(super) fn export_sdk_snapshot(&self, raw_name: &str) -> Result<PathBuf, String> {
        let tag = crate::storage::sanitize_component(raw_name.trim());
        let dir = self.presets_dir().join("sdk-export").join(&tag);
        fs::create_dir_all(&dir).map_err(|e| format!("Création dossier export impossible : {e}"))?;
        let mut s = self.working;
        s.sanitize();
        let sdk_car = serde_json::json!({
            "car_id": self.car_id,
            "car_name": self.car_name,
            "tires": s.tires,
            "chassis": {
                "mass_kg": s.mass_kg,
                "front_weight_share": s.front_weight_share_pct * 0.01,
                "unsprung_kg": s.unsprung_kg,
                "center_height_m": s.cg_height_m,
                "inertia_kg_m2": s.inertia_kg_m2,
                "aero_n_at_150_kmh": s.aero_n_at_150_kmh,
                "drag_area_m2": s.drag_area_m2,
                "steering_compliance_scale": s.steering_compliance_scale,
                "tire_reference_load_n": s.tire_reference_load_n,
            },
            "engine": s.engine_spec(),
            "transmission": s.transmission_spec(),
            "brake_torque_nm": s.brake_torque_nm,
            "front_brake_share": s.front_brake_share_pct * 0.01,
            "handbrake_torque_nm": s.handbrake_torque_nm,
            "steering_response_s": s.steering_response_s,
            "tire_footprint": {
                "tread_width_m": s.tread_width_mm * 0.001,
                "crown_drop_m": s.crown_drop_mm * 0.001,
                "rubber_fraction": s.rubber_fraction_pct * 0.01,
            },
        });
        let sdk_susp = serde_json::json!({
            "ride_height_mm": s.ride_height_mm,
            "front": s.axles[0],
            "rear": s.axles[1],
        });
        fs::write(
            dir.join("car_sdk_patch.json"),
            serde_json::to_string_pretty(&sdk_car).map_err(|e| e.to_string())? + "\n",
        )
        .map_err(|e| format!("Écriture car_sdk_patch.json : {e}"))?;
        fs::write(
            dir.join("suspension_sdk_patch.json"),
            serde_json::to_string_pretty(&sdk_susp).map_err(|e| e.to_string())? + "\n",
        )
        .map_err(|e| format!("Écriture suspension_sdk_patch.json : {e}"))?;
        Ok(dir)
    }

    /// Updates interactions and renders the Pitwall WRC workshop overlay.
    /// Returns `true` if the panel is open and captures pointer/keyboard focus.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn tick_and_draw(
        &mut self,
        spawn: &mut Car,
        car: &mut Car,
        previous_car: &mut Car,
        axles: &mut Axles,
        terrain: &Terrain,
        is_paused: bool,
    ) -> bool {
        ui::tick_and_draw(self, spawn, car, previous_car, axles, terrain, is_paused)
    }

    #[cfg(not(feature = "demo"))]
    pub(super) fn set_review_override(&mut self, cfg: Option<ReviewSetupConfig>) {
        self.review_override = cfg;
        if let Some(c) = cfg {
            self.tab = c.tab;
            self.expert_mode = c.expert_mode;
            self.dock = c.dock;
            self.comparing_stock = c.comparing_stock;
            self.live_mode = !c.staged_pending;
            self.ui.preset_drawer_open = c.preset_drawer_open;
            self.ui.scroll_y = [0.0; 6];
        }
    }

    /// Applies curated showcase modifications for `CMR2_SETUP_REVIEW` so deltas,
    /// modified dots, stock ghost curves, and live telemetry look realistic.
    #[cfg(not(feature = "demo"))]
    pub(super) fn apply_review_showcase(&mut self) {
        let mut w = self.stock;
        w.ride_height_mm = (self.stock.ride_height_mm - 12.0).clamp(-35.0, 35.0);
        w.axles[0].spring_n_per_mm = (self.stock.axles[0].spring_n_per_mm * 1.15).round();
        w.axles[1].spring_n_per_mm = (self.stock.axles[1].spring_n_per_mm * 1.08).round();
        w.axles[0].compression_n_s_per_m = (self.stock.axles[0].compression_n_s_per_m * 1.12).round();
        w.axles[0].camber_deg = -2.45;
        w.axles[1].camber_deg = -1.85;
        w.axles[0].toe_in_deg = -0.25;
        w.axles[1].toe_in_deg = 0.20;
        w.final_drive = (self.stock.final_drive * 1.06 * 100.0).round() * 0.01;
        w.front_power_share_pct = 44.0;
        w.centre_max_lock_nm = (self.stock.centre_max_lock_nm + 45.0).min(500.0);
        w.torque_multiplier_pct = 112.0;
        w.redline_rpm = (self.stock.redline_rpm + 350.0).min(9500.0);
        w.front_brake_share_pct = 62.0;
        w.brake_torque_nm = (self.stock.brake_torque_nm * 1.10).round();
        w.steering_response_s = 0.042;
        w.mass_kg = (self.stock.mass_kg - 45.0).max(900.0);
        w.front_weight_share_pct = 54.0;
        w.aero_n_at_150_kmh = [240.0, 440.0];
        w.sanitize();
        self.working = w;
        self.applied = w;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::{
        CarSetup,
        powertrain::Powertrain,
        suspension::Axles,
        terrain::Ground,
    };

    fn sample_car_and_axles() -> (Car, Axles) {
        let axles = Axles::new(
            [
                vec3(0.76, 0.0, 1.16),
                vec3(-0.76, 0.0, 1.16),
                vec3(0.76, 0.0, -1.29),
                vec3(-0.76, 0.0, -1.29),
            ],
            [0.327; 4],
        );
        let ground = Ground {
            height: 0.0,
            normal: Vec3::Y,
            surface: 0,
        };
        let car = Car::at_start_with_setup(
            Vec3::ZERO,
            0.0,
            ground,
            axles,
            CarSetup::default(),
            Powertrain::default(),
        );
        (car, axles)
    }

    #[test]
    fn capture_sanitize_and_apply_roundtrip_is_finite_and_accurate() {
        let (mut car, mut axles) = sample_car_and_axles();
        let mut prev = car;
        let stock = LiveTuningSnapshot::capture(&car, &axles);
        assert!(!stock.any_modified(&stock));

        let mut tuned = stock;
        tuned.ride_height_mm = -15.0;
        tuned.axles[0].spring_n_per_mm = 62.0;
        tuned.axles[0].camber_deg = -2.8;
        tuned.axles[0].toe_in_deg = -0.35;
        tuned.tires = Tires::DryTarmac;
        tuned.tread_width_mm = 215.0;
        tuned.drive_layout = DriveLayout::Rwd;
        tuned.torque_multiplier_pct = 115.0;
        tuned.mass_kg = 1180.0;
        tuned.aero_n_at_150_kmh = [260.0, 480.0];
        tuned.apply_to(&mut car, &mut prev, &mut axles, None, true);

        assert!(tuned.tab_modified(&stock, TuningTab::Suspensions));
        assert!(tuned.tab_modified(&stock, TuningTab::GeometryTires));
        assert!(tuned.tab_modified(&stock, TuningTab::TransmissionDiffs));
        assert!(tuned.tab_modified(&stock, TuningTab::EngineTurbo));
        assert!(tuned.tab_modified(&stock, TuningTab::ChassisAero));
        assert!(!tuned.tab_modified(&stock, TuningTab::BrakesSteering));

        assert_eq!(car.tires, Tires::DryTarmac);
        assert!((axles.wheel_widths[0] - 0.215).abs() < 1e-4);
        assert!((axles.chassis.mass_kg - 1180.0).abs() < 1e-3);
        assert_eq!(car.powertrain.live_spec().layout, DriveLayout::Rwd);
        assert!(car.position.is_finite());
        assert!(axles.center_of_mass.is_finite());

        let (hp, _, tq, _) = tuned.peak_power_and_torque();
        let (stock_hp, _, stock_tq, _) = stock.peak_power_and_torque();
        assert!(hp > stock_hp * 1.12);
        assert!(tq > stock_tq * 1.12);
        assert!(tuned.theoretical_vmax_kmh(&axles) > 120.0);
    }

    #[test]
    fn sanitize_clamps_extreme_values_safely() {
        let mut s = LiveTuningSnapshot::default();
        s.mass_kg = 10.0;
        s.front_weight_share_pct = 99.0;
        s.axles[0].bump_mm = 40.0;
        s.axles[0].hydraulic_window_mm = 200.0;
        s.idle_rpm = 5000.0;
        s.redline_rpm = 1000.0;
        s.shift_time_s = 0.05;
        s.reengage_time_s = 0.50;
        s.sanitize();

        assert!(s.mass_kg >= 2.0 * (s.unsprung_kg[0] + s.unsprung_kg[1]) + 200.0);
        assert!(s.axles[0].hydraulic_window_mm < s.axles[0].bump_mm);
        assert!(s.redline_rpm >= s.idle_rpm + 600.0);
        assert!(s.reengage_time_s <= s.shift_time_s);
    }

    #[test]
    fn json_roundtrip_preserves_all_live_tuning_fields() {
        let mut s = LiveTuningSnapshot::default();
        s.drive_layout = DriveLayout::Fwd;
        s.tires = Tires::Snow;
        s.torque_multiplier_pct = 123.5;
        s.axles[1].camber_deg = -2.15;
        let json = serde_json::to_string_pretty(&s).unwrap();
        let back: LiveTuningSnapshot = serde_json::from_str(&json).unwrap();
        assert!(s.approx_eq(&back));
    }
}
