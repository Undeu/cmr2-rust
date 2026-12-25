use glam::*;
use serde::{Deserialize, Serialize};
use super::{
    DamageSpec, Difficulty, ImpactDeformation, PART_COUNT, PartId, REF_MASS_KG,
    VehicleArchitecture,
    virtual_modules::{build_virtual_modules, evaluate_modules},
};

#[derive(Clone, Copy, Debug)]
pub(crate) struct DamageEffects {
    pub tire_grip_scale: f32,
    pub brake_scale: f32,
    pub brake_yaw_imbalance: f32,
    pub power_scale: f32,
    #[allow(dead_code)]
    pub shift_time_extra_s: f32,
    pub diff_lock_scale: f32,
    pub damper_scale: f32,
    pub steer_pull_rad: f32,
    pub steering_rack_play_rad: f32,
    pub aero_drag_extra: f32,
    pub aero_front_scale: f32,
    pub aero_rear_scale: f32,
    pub hood_smoke_intensity: f32,
    pub radiator_steam_intensity: f32,
    pub exhaust_smoke_intensity: f32,
    pub electrical_smoke_intensity: f32,
    pub electrical_damage: f32,
    pub exhaust_damage: f32,
    pub ignition_cut: bool,
    pub wheel_toe_bend_rad: [f32; 4],
    pub wheel_camber_bend_rad: [f32; 4],
    pub wheel_hub_bend_m: [Vec3; 4],
    pub wheel_tie_rod_play_rad: [f32; 4],
    /// Halved bent-rim periodic wobble ("voilage", periodic with wheel spin).
    pub wheel_rim_wobble_rad: [f32; 4],
    pub wheel_rim_runout_m: [f32; 4],
    /// True force-driven 3D wheel bearing play (camber/toe + 3D hub clearance).
    pub wheel_bearing_play_rad: [f32; 4],
    pub wheel_bearing_hub_play_m: [f32; 4],
    pub wheel_bearing_friction_nm: [f32; 4],
    /// Suspension kinematic play: wishbone bushings/ball-joints, damper mounts, ARB links.
    pub wheel_wishbone_play_m: [f32; 4],
    pub wheel_wishbone_angle_play_rad: [f32; 4],
    pub wheel_damper_mount_play_m: [f32; 4],
    pub arb_link_play_rad: [f32; 2],
    /// Drivetrain torsional backlash: gearbox/propshaft, differentials, CV joints/halfshafts.
    pub drivetrain_gear_backlash_rad: f32,
    pub drivetrain_diff_backlash_rad: f32,
    pub wheel_halfshaft_backlash_rad: [f32; 4],
    /// Snapped halfshafts (zero drive torque transmitted to that wheel until Axles is repaired).
    pub wheel_halfshaft_snapped: [bool; 4],
}

impl DamageEffects {
    pub const NONE: Self = Self {
        tire_grip_scale: 1.0,
        brake_scale: 1.0,
        brake_yaw_imbalance: 0.0,
        power_scale: 1.0,
        shift_time_extra_s: 0.0,
        diff_lock_scale: 1.0,
        damper_scale: 1.0,
        steer_pull_rad: 0.0,
        steering_rack_play_rad: 0.0,
        aero_drag_extra: 0.0,
        aero_front_scale: 1.0,
        aero_rear_scale: 1.0,
        hood_smoke_intensity: 0.0,
        radiator_steam_intensity: 0.0,
        exhaust_smoke_intensity: 0.0,
        electrical_smoke_intensity: 0.0,
        electrical_damage: 0.0,
        exhaust_damage: 0.0,
        ignition_cut: false,
        wheel_toe_bend_rad: [0.0; 4],
        wheel_camber_bend_rad: [0.0; 4],
        wheel_hub_bend_m: [Vec3::ZERO; 4],
        wheel_tie_rod_play_rad: [0.0; 4],
        wheel_rim_wobble_rad: [0.0; 4],
        wheel_rim_runout_m: [0.0; 4],
        wheel_bearing_play_rad: [0.0; 4],
        wheel_bearing_hub_play_m: [0.0; 4],
        wheel_bearing_friction_nm: [0.0; 4],
        wheel_wishbone_play_m: [0.0; 4],
        wheel_wishbone_angle_play_rad: [0.0; 4],
        wheel_damper_mount_play_m: [0.0; 4],
        arb_link_play_rad: [0.0; 2],
        drivetrain_gear_backlash_rad: 0.0,
        drivetrain_diff_backlash_rad: 0.0,
        wheel_halfshaft_backlash_rad: [0.0; 4],
        wheel_halfshaft_snapped: [false; 4],
    };
}

impl Default for DamageEffects {
    fn default() -> Self {
        Self::NONE
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(crate) struct DamageState {
    pub levels: [f32; PART_COUNT],
    pub wheel_pull: f32,
    pub brake_pull: f32,
    pub difficulty: Difficulty,
    #[serde(default)]
    pub tie_rod_damage: [f32; 4],
    #[serde(default)]
    pub tie_rod_bend_rad: [f32; 4],
    #[serde(default)]
    pub bearing_damage: [f32; 4],
    #[serde(default)]
    pub rim_bend_damage: [f32; 4],
    #[serde(default)]
    pub wishbone_damage: [f32; 4],
    #[serde(default)]
    pub wishbone_camber_bend_rad: [f32; 4],
    #[serde(default)]
    pub damper_mount_damage: [f32; 4],
    #[serde(default)]
    pub halfshaft_damage: [f32; 4],
    #[serde(default)]
    pub radiator_damage: f32,
    #[serde(skip)]
    electrical_clock: f32,
    #[serde(skip)]
    mechanical_energy_scale: f32,
}

impl Default for DamageState {
    fn default() -> Self {
        Self::new(Difficulty::Intermediate)
    }
}

impl DamageState {
    pub fn new(difficulty: Difficulty) -> Self {
        Self {
            levels: [0.0; PART_COUNT],
            wheel_pull: 0.0,
            brake_pull: 0.0,
            difficulty,
            tie_rod_damage: [0.0; 4],
            tie_rod_bend_rad: [0.0; 4],
            bearing_damage: [0.0; 4],
            rim_bend_damage: [0.0; 4],
            wishbone_damage: [0.0; 4],
            wishbone_camber_bend_rad: [0.0; 4],
            damper_mount_damage: [0.0; 4],
            halfshaft_damage: [0.0; 4],
            radiator_damage: 0.0,
            electrical_clock: 0.0,
            mechanical_energy_scale: 1.0,
        }
    }

    pub fn set_damage_spec(&mut self, spec: Option<&DamageSpec>) {
        self.mechanical_energy_scale = spec
            .and_then(|s| s.thresholds.as_ref())
            .and_then(|t| t.mechanical_energy_scale)
            .unwrap_or(1.0);
    }

    pub fn level(&self, part: PartId) -> f32 {
        self.levels[part.index()]
    }

    pub fn percent(&self, part: PartId) -> u32 {
        (self.level(part) * 100.0).round().clamp(0.0, 100.0) as u32
    }

    pub fn repair_minutes(&self, part: PartId) -> u32 {
        let level = self.level(part);
        if level < 0.01 {
            return 0;
        }
        (level * part.max_repair_minutes() as f32).ceil().max(1.0) as u32
    }

    pub fn repair(&mut self, part: PartId) {
        self.levels[part.index()] = 0.0;
        match part {
            PartId::Steer => {
                self.wheel_pull = 0.0;
                self.tie_rod_damage = [0.0; 4];
                self.tie_rod_bend_rad = [0.0; 4];
            }
            PartId::Brakes => {
                self.brake_pull = 0.0;
            }
            PartId::Axles => {
                self.levels[PartId::Tyres.index()] = 0.0;
                self.bearing_damage = [0.0; 4];
                self.halfshaft_damage = [0.0; 4];
                self.rim_bend_damage = [0.0; 4];
            }
            PartId::Tyres => {
                self.rim_bend_damage = [0.0; 4];
            }
            PartId::Turbo | PartId::Body => {
                self.radiator_damage = 0.0;
            }
            PartId::Susp => {
                self.wishbone_damage = [0.0; 4];
                self.wishbone_camber_bend_rad = [0.0; 4];
                self.damper_mount_damage = [0.0; 4];
            }
            _ => {}
        }
    }

    fn sync_tyres_level(&mut self) {
        self.levels[PartId::Tyres.index()] = self.rim_bend_damage.into_iter().fold(0.0_f32, f32::max);
    }

    fn add(&mut self, part: PartId, delta: f32) {
        if delta > 0.0 {
            let slot = &mut self.levels[part.index()];
            *slot = (*slot + delta).clamp(0.0, 1.0);
        }
    }

    /// Translates absorbed structural kinetic energy (`energy_j`, in Joules) +
    /// per-vertex anatomical shell deformation weights into mechanical component damage
    /// scaled by `self.difficulty`. `Body` always reflects the pure geometric shell displacement ratio.
    pub fn apply_impact(
        &mut self,
        local_point: Vec3,
        shell_center: Vec3,
        shell_half: Vec3,
        energy_j: f32,
        chassis_mass_kg: f32,
        is_ground: bool,
        is_scrape: bool,
        deformation: &ImpactDeformation,
        shell_body_ratio: f32,
    ) {
        self.levels[PartId::Body.index()] = shell_body_ratio.clamp(0.0, 1.0);
        let mass_ratio = (chassis_mass_kg / REF_MASS_KG).clamp(0.45, 2.0);
        // ~9.2 km/h rigid barrier threshold (4.0 kJ at 1230 kg): cosmetic bumper hits
        // and light road signs leave mechanical internals intact.
        let mech_threshold_j = 4_000.0 * mass_ratio;
        if energy_j <= mech_threshold_j {
            return;
        }
        // Reference catastrophic frontal crash energy (~77 km/h rigid barrier = 280 kJ at 1230 kg).
        let severe_energy_j = 280_000.0 * mass_ratio;
        let scrape_factor = if is_scrape { 0.15 } else { 1.0 };
        let energy_scale = if self.mechanical_energy_scale > 0.0 {
            self.mechanical_energy_scale
        } else {
            1.0
        };
        let diff = self.difficulty.damage_scale() * energy_scale;
        let base_energy = ((energy_j - mech_threshold_j) / severe_energy_j) * scrape_factor * diff;
        if base_energy <= 0.0 {
            return;
        }

        // Per-part vulnerability multiplier applied to the normalized per-vertex share.
        // Sum of shares across all 11 mechanical parts is 1.0 for every deformed node.
        const PART_VULNERABILITY: [f32; PART_COUNT] = [
            2.40, // Tyres
            2.10, // Gear
            2.80, // Turbo
            2.50, // Susp
            2.30, // Differ
            2.00, // Brakes
            0.00, // Body (geometric ratio only)
            2.50, // Steer
            2.45, // Elec
            2.75, // Exhaust
            2.20, // Drive
            2.40, // Axles
        ];

        let share_sum: f32 = deformation.part_shares.iter().sum();
        let (part_shares, corner_shares, coupling, side_bias) = if share_sum > 1e-4 {
            (
                deformation.part_shares,
                deformation.corner_shares,
                deformation.mech_coupling.clamp(0.22, 1.0),
                deformation.side_bias,
            )
        } else {
            // Fallback when impact transferred energy without moving exterior vertices.
            let min = shell_center - shell_half;
            let max = shell_center + shell_half;
            let fallback_modules = build_virtual_modules(
                min,
                max,
                shell_center,
                [Vec3::ZERO; 4],
                [0.0; 4],
                VehicleArchitecture::FrontEngineAwd,
            );
            let (pw, cw, mc) = evaluate_modules(&fallback_modules, local_point);
            let sb = if local_point.x >= 0.0 { 1.0 } else { -1.0 };
            (pw, cw, mc, sb)
        };

        let mech_energy = base_energy * coupling;
        for part in PartId::ALL {
            if part == PartId::Body || part == PartId::Tyres {
                continue;
            }
            let idx = part.index();
            self.add(part, mech_energy * part_shares[idx] * PART_VULNERABILITY[idx]);
        }
        // Frontal impacts directly stress the front radiator / cooling pack.
        let front_hit = deformation.front > 0.005
            || local_point.z > shell_center.z + shell_half.z * 0.45;
        if front_hit {
            let rad_delta = mech_energy * (0.45 + 1.8 * part_shares[PartId::Turbo.index()]);
            self.radiator_damage = (self.radiator_damage + rad_delta).clamp(0.0, 1.0);
        }

        if is_ground {
            let g = base_energy * 0.65;
            self.add(PartId::Susp, g * 0.45);
            self.add(PartId::Axles, g * 0.38);
            self.add(PartId::Drive, g * 0.32);
            self.add(PartId::Gear, g * 0.24);
            self.add(PartId::Exhaust, g * 0.35);
            self.add(PartId::Differ, g * 0.28);
        }

        // Pull and per-corner mechanical linkage wear driven directly by deformed corner weights.
        let side_sign = if side_bias.abs() > 0.05 {
            side_bias.signum()
        } else if local_point.x >= 0.0 {
            1.0
        } else {
            -1.0
        };
        let corner_total: f32 = corner_shares.iter().sum();
        if corner_total > 0.05 {
            let pull_scale = base_energy * corner_total.min(1.2);
            self.wheel_pull = (self.wheel_pull + side_sign * pull_scale * 0.95).clamp(-1.0, 1.0);
            self.brake_pull = (self.brake_pull + side_sign * pull_scale * 0.85).clamp(-1.0, 1.0);
        }
        for c in 0..4 {
            let cw = corner_shares[c];
            if cw <= 0.04 {
                continue;
            }
            let ce = base_energy * cw;
            let c_side = if c % 2 == 0 { 1.0 } else { -1.0 };
            let front_tie_gain = if c < 2 { 1.0 } else { 0.55 };
            self.tie_rod_damage[c] =
                (self.tie_rod_damage[c] + ce * 2.10 * front_tie_gain).clamp(0.0, 1.0);
            self.tie_rod_bend_rad[c] = (self.tie_rod_bend_rad[c]
                + c_side * ce * 0.52 * front_tie_gain)
                .clamp(-0.42, 0.42);
            self.wishbone_camber_bend_rad[c] = (self.wishbone_camber_bend_rad[c]
                + c_side * ce * 0.55)
                .clamp(-0.45, 0.45);
            self.bearing_damage[c] = (self.bearing_damage[c] + ce * 1.95).clamp(0.0, 1.0);
            self.rim_bend_damage[c] = (self.rim_bend_damage[c] + ce * 1.80).clamp(0.0, 1.0);
            self.wishbone_damage[c] = (self.wishbone_damage[c] + ce * 2.05).clamp(0.0, 1.0);
            self.damper_mount_damage[c] = (self.damper_mount_damage[c] + ce * 1.75).clamp(0.0, 1.0);
            self.halfshaft_damage[c] = (self.halfshaft_damage[c] + ce * 1.55).clamp(0.0, 1.0);
        }
        self.sync_tyres_level();
    }

    pub fn step_mechanical_wear(&mut self, hard_limit_forces: [f32; 4], dt: f32) {
        self.electrical_clock += dt;
        let energy_scale = if self.mechanical_energy_scale > 0.0 {
            self.mechanical_energy_scale
        } else {
            1.0
        };
        let diff = self.difficulty.damage_scale() * energy_scale;
        for (i, &force) in hard_limit_forces.iter().enumerate() {
            if force > 15_000.0 {
                let excess = ((force - 15_000.0) / 30_000.0).min(1.0) * dt * 0.35 * diff;
                self.add(PartId::Susp, excess);
                self.add(PartId::Axles, excess);
                let side = if i % 2 == 0 { 1.0 } else { -1.0 };
                self.wheel_pull = (self.wheel_pull + side * excess * 0.3).clamp(-1.0, 1.0);
                self.tie_rod_damage[i] = (self.tie_rod_damage[i] + excess * 0.5).clamp(0.0, 1.0);
                self.bearing_damage[i] = (self.bearing_damage[i] + excess * 0.65).clamp(0.0, 1.0);
                self.rim_bend_damage[i] = (self.rim_bend_damage[i] + excess * 0.45).clamp(0.0, 1.0);
                self.wishbone_damage[i] = (self.wishbone_damage[i] + excess * 0.60).clamp(0.0, 1.0);
                self.wishbone_camber_bend_rad[i] =
                    (self.wishbone_camber_bend_rad[i] + side * excess * 0.14).clamp(-0.45, 0.45);
                self.damper_mount_damage[i] =
                    (self.damper_mount_damage[i] + excess * 0.85).clamp(0.0, 1.0);
                self.halfshaft_damage[i] =
                    (self.halfshaft_damage[i] + excess * 0.50).clamp(0.0, 1.0);
            }
        }
        self.sync_tyres_level();
    }

    pub fn effects(&self) -> DamageEffects {
        let gear = self.level(PartId::Gear);
        let turbo = self.level(PartId::Turbo);
        let susp = self.level(PartId::Susp);
        let differ = self.level(PartId::Differ);
        let brakes = self.level(PartId::Brakes);
        let body = self.level(PartId::Body);
        let steer = self.level(PartId::Steer);
        let elec = self.level(PartId::Elec);
        let exhaust = self.level(PartId::Exhaust);
        let drive = self.level(PartId::Drive);
        let axles = self.level(PartId::Axles);

        let mut power_scale =
            (1.0 - 0.38 * turbo) * (1.0 - 0.12 * exhaust) * (1.0 - 0.16 * drive - 0.16 * axles);
        let mut ignition_cut = false;
        if elec > 0.35 {
            // Organic, irregular multi-cylinder ignition misfire (non-periodic bursts
            // with partial 1-2 cylinder power drops + audible ignition cutouts).
            let severity = ((elec - 0.35) / 0.65).clamp(0.0, 1.0);
            let slot_s = 0.045_f32;
            let t = self.electrical_clock;
            let slot = (t / slot_s).floor() as u32;
            let frac = (t / slot_s) - (slot as f32);
            // Smooth attack/release over the first and last 20% of each 45 ms combustion window.
            let window_env = (frac / 0.20).min((1.0 - frac) / 0.20).clamp(0.0, 1.0);
            let hash = |n: u32| -> f32 {
                let mut x = n.wrapping_mul(0x9e37_79b9);
                x ^= x >> 16;
                x = x.wrapping_mul(0x85eb_ca6b);
                x ^= x >> 13;
                (x & 0xFFFF) as f32 / 65535.0
            };
            let cluster = 0.55
                + 0.25 * (t * 2.17).sin()
                + 0.20 * (t * 5.73 + 1.3).cos();
            let roll = hash(slot);
            let misfire_prob = (0.10 + 0.52 * severity * severity) * cluster.clamp(0.2, 1.15);
            if roll < misfire_prob {
                let depth_roll = hash(slot.wrapping_add(10_007));
                if elec > 0.42 && depth_roll < 0.45 * severity {
                    // Audible brief combustion cutout (triggers engine_audio / exhaust misfire).
                    ignition_cut = true;
                    power_scale *= 1.0 - 0.92 * window_env;
                } else if depth_roll < 0.65 {
                    // 2 cylinders misfiring.
                    power_scale *= 1.0 - 0.58 * window_env;
                } else {
                    // Single cylinder hiccup.
                    power_scale *= 1.0 - 0.28 * window_env;
                }
            }
        }

        let front_arb_wear = susp.max(0.5 * (self.wishbone_damage[0] + self.wishbone_damage[1]));
        let rear_arb_wear = susp.max(0.5 * (self.wishbone_damage[2] + self.wishbone_damage[3]));

        let radiator_steam_intensity = ((self.radiator_damage - 0.30) / 0.70).clamp(0.0, 1.0);
        let exhaust_smoke_intensity = ((turbo - 0.25) / 0.75).clamp(0.0, 1.0);
        let electrical_smoke_intensity = ((elec - 0.38) / 0.62).clamp(0.0, 1.0);
        let wheel_halfshaft_snapped = self.halfshaft_damage.map(|h| h >= 0.78);

        DamageEffects {
            tire_grip_scale: 1.0,
            brake_scale: (1.0 - 0.45 * brakes).max(0.45),
            brake_yaw_imbalance: 0.18 * brakes * self.brake_pull,
            power_scale: power_scale.clamp(0.0, 1.0),
            shift_time_extra_s: 0.25 * gear,
            diff_lock_scale: (1.0 - 0.55 * differ).max(0.35),
            damper_scale: (1.0 - 0.55 * susp).max(0.40),
            steer_pull_rad: 0.22 * steer * self.wheel_pull,
            steering_rack_play_rad: 0.26 * steer,
            aero_drag_extra: 0.45 * body,
            aero_front_scale: 1.0,
            aero_rear_scale: 1.0,
            hood_smoke_intensity: radiator_steam_intensity.max(electrical_smoke_intensity),
            radiator_steam_intensity,
            exhaust_smoke_intensity,
            electrical_smoke_intensity,
            electrical_damage: elec,
            exhaust_damage: exhaust,
            ignition_cut,
            wheel_toe_bend_rad: self.tie_rod_bend_rad,
            wheel_camber_bend_rad: self.wishbone_camber_bend_rad,
            wheel_hub_bend_m: std::array::from_fn(|i| {
                let c_side = if i % 2 == 0 { 1.0 } else { -1.0 };
                let bend = self.wishbone_camber_bend_rad[i].abs();
                vec3(-c_side * bend * 0.14, bend * 0.08, 0.0)
            }),
            wheel_tie_rod_play_rad: self.tie_rod_damage.map(|d| 0.40 * d),
            wheel_rim_wobble_rad: self.rim_bend_damage.map(|r| 0.18 * r),
            wheel_rim_runout_m: self.rim_bend_damage.map(|r| 0.028 * r),
            wheel_bearing_play_rad: self.bearing_damage.map(|b| 0.28 * b),
            wheel_bearing_hub_play_m: self.bearing_damage.map(|b| 0.050 * b),
            wheel_bearing_friction_nm: self.bearing_damage.map(|b| 900.0 * b * b),
            wheel_wishbone_play_m: self.wishbone_damage.map(|w| 0.060 * w),
            wheel_wishbone_angle_play_rad: self.wishbone_damage.map(|w| 0.26 * w),
            wheel_damper_mount_play_m: self.damper_mount_damage.map(|m| 0.028 * m),
            arb_link_play_rad: [0.10 * front_arb_wear, 0.10 * rear_arb_wear],
            drivetrain_gear_backlash_rad: 0.18 * gear + 0.14 * drive,
            drivetrain_diff_backlash_rad: 0.16 * differ,
            wheel_halfshaft_backlash_rad: self
                .halfshaft_damage
                .map(|h| 0.22 * (0.55 * h + 0.45 * axles)),
            wheel_halfshaft_snapped,
        }
    }
}
