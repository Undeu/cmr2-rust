mod chassis;
mod scenery_response;
mod steering;
#[cfg(test)]
mod tests;

use glam::*;

use super::{
    Tires,
    body_contact::BodyContact,
    damage::DamageEffects,
    footprint::{Footprint, Profile},
    powertrain::Powertrain,
    suspension::{Alignment, MASS, Wheel, WheelPose},
    terrain::Ground,
    tire::TireForces,
};

pub(super) const STEP: f32 = 1.0 / 120.0;
pub(super) const CHASSIS_INERTIA: Vec3 = vec3(1450.0, MASS * 1.48, 530.0); // kg·m², estimated

#[derive(Clone, Copy, Debug)]
pub(super) struct StagingAnchor {
    pub position_xz: Vec2,
    pub heading: f32,
}

#[derive(Clone, Copy, Default)]
pub(super) struct Controls {
    pub accelerate: f32,
    pub brake: f32,
    // Use the brake pedal exclusively for braking, including at a stop.
    pub brake_only: bool,
    pub lock_wheels: bool,
    pub handbrake: bool,
    pub steer: f32,
    pub steering_assist: bool,
    // None selects automatic shifts; Some(0) holds a manually selected gear.
    pub shift: Option<i32>,
}

impl Controls {
    pub(super) fn finish_wheel_lock() -> Self {
        Self {
            brake: 1.0,
            brake_only: true,
            lock_wheels: true,
            shift: Some(0),
            ..Self::default()
        }
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct TireContact {
    pub slip_speed: f32,
    pub rolling_speed: f32,
    pub surface: u16,
}

#[derive(Clone, Copy, Default)]
pub(super) struct Impact {
    pub strength: f32,
    pub energy_j: f32,
    pub pan: f32,
    pub position: Vec3,
    pub normal: Vec3,
}

#[derive(Clone, Copy, Default)]
pub(super) struct Impacts {
    pub scenery: Impact,
    pub scrape: Impact,
    pub ground: Impact,
    pub sign: Impact,
    pub soft: Impact,
}

impl Impact {
    pub fn record(&mut self, strength: f32, local_x: f32, position: Vec3) {
        self.record_normal(strength, local_x, position, Vec3::ZERO);
    }

    pub fn record_normal(&mut self, strength: f32, local_x: f32, position: Vec3, normal: Vec3) {
        let energy_j = 0.5 * super::damage::REF_MASS_KG * strength * strength;
        self.record_with_energy(strength, energy_j, local_x, position, normal);
    }

    pub fn record_with_energy(
        &mut self,
        strength: f32,
        energy_j: f32,
        local_x: f32,
        position: Vec3,
        normal: Vec3,
    ) {
        if energy_j > self.energy_j || (energy_j == self.energy_j && strength > self.strength) {
            self.strength = strength;
            self.energy_j = energy_j;
            // In car coordinates positive X points left.
            self.pan = (-local_x / 0.85).clamp(-1.0, 1.0);
            self.position = position;
            self.normal = normal;
        }
    }

    /// Equivalent rigid-barrier speed (m/s) for a reference 1230 kg rally car.
    pub fn equivalent_speed_mps(self) -> f32 {
        (2.0 * self.energy_j.max(0.0) / super::damage::REF_MASS_KG).sqrt()
    }
}

impl Impacts {
    pub fn accumulate(&mut self, next: Self) {
        for (loudest, hit) in [
            (&mut self.scenery, next.scenery),
            (&mut self.scrape, next.scrape),
            (&mut self.ground, next.ground),
            (&mut self.sign, next.sign),
            (&mut self.soft, next.soft),
        ] {
            let max_strength = loudest.strength.max(hit.strength);
            if hit.energy_j > loudest.energy_j
                || (hit.energy_j == loudest.energy_j && hit.strength > loudest.strength)
            {
                *loudest = hit;
            }
            loudest.strength = max_strength;
        }
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct SuspensionContact {
    pub ground: Option<Ground>,
    pub patch_position: Vec3,
    pub patch_velocity: Vec3,
    pub patch_forward: Vec3,
    pub tire_load: f32,
    pub tire_compression: f32,
    pub tire_normal_speed: f32,
    pub spring_force: f32,
    pub damper_force: f32,
    pub anti_roll_force: f32,
    pub anti_roll_link_force: f32,
    pub alignment: Alignment,
    pub damper_compression: f32,
    pub damper_speed: f32,
    pub damper_shaft_force: f32,
    pub bump_stop_force: f32,
    pub top_out_force: f32,
    pub hard_limit_force: f32,
    pub stop_force: f32,
    pub tire: TireForces,
    pub footprint: Footprint,
    pub surface_detail: super::surface_detail::SurfaceDetail,
}

#[derive(Clone, Copy, Default)]
pub(super) struct CockpitInputs {
    pub throttle: f32,
    pub brake: f32,
    pub clutch: f32,
    pub handbrake: f32,
    pub shifter: f32,
}

#[derive(Clone, Copy)]
pub(super) struct Car {
    pub position: Vec3,
    pub heading: f32,
    pub velocity: Vec3,
    pub pitch: f32,
    pub roll: f32,
    pub angular_speed: Vec3,
    pub steering: f32,
    pub steering_command: f32,
    pub(super) steering_response_s: f32,
    pub wheels: [Wheel; 4],
    pub powertrain: Powertrain,
    pub(super) tires: Tires,
    pub footprint_profile: Profile,
    pub steering_bias: f32,
    pub steering_road_torque: f32,
    pub(super) wheel_poses: [WheelPose; 4],
    pub suspension_contacts: [SuspensionContact; 4],
    pub aero_loads: [f32; 2],
    pub rack_mm: f32,
    pub roll_center_mm: [Option<f32>; 2],
    pub ackermann_percent: Option<f32>,
    pub bar_twist: [f32; 2],
    pub bar_torque: [f32; 2],
    pub underbody_loads: [f32; 3],
    pub body_contact: BodyContact,
    pub scenery_hits: u8,
    pub scenery_blocked_pose: bool,
    pub surface: u16,
    pub surface_wetness: f32,
    pub tire_contacts: [TireContact; 4],
    pub impacts: Impacts,
    pub damage: DamageEffects,
    pub tie_rod_slop: [f32; 4],
    pub steering_rack_slop: f32,
    pub bearing_angle_slop: [Vec2; 4],
    pub bearing_offset_slop: [Vec3; 4],
    pub wishbone_offset_slop: [Vec3; 4],
    pub wishbone_angle_slop: [Vec2; 4],
    pub damper_mount_slop: [f32; 4],
    pub(super) last_tire_forces: [Vec3; 4],
    pub(super) last_aligning_moment: [f32; 4],
    pub(super) last_steering_road_torque: f32,
    pub(super) last_ground_normal: [Vec3; 4],
    pub(super) last_tangential_q: [f32; 4],
    pub cockpit: CockpitInputs,
}
