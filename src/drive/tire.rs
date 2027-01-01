use glam::*;

use serde::Deserialize;

use super::{
    Tires,
    footprint::{Footprint, MAX_SURFACES, contact_length},
    physics::STEP,
    suspension::Wheel,
    tarmac_hard::{self, Contact},
    terrain::SurfaceKind,
};

const SOIL_PLOWING: f32 = 0.95;
const GRASS_PLOWING: f32 = 1.25 * 0.5;
const LOOSE_GROUND_YIELD_RATIO: f32 = 1.55;
const SOIL_YIELD: f32 = 0.46;
const GRASS_YIELD: f32 = 0.52;
const SNOW_BASE_TREAD_GRIP: f32 = 0.95;
const DRY_ASPHALT_LATERAL_ROLLING_REDUCTION: f32 = 0.45;
const TREAD_RELAXATION_LENGTH: f32 = 0.20 * tarmac_hard::RELAXATION_LENGTH;
const TREAD_LATERAL_STIFFNESS_SCALE: f32 = 1.25;
// Visual tire width of the reference 206 WRC mesh (m). Width scaling is 1.0 at this width.
pub(super) const REFERENCE_TIRE_WIDTH: f32 = 0.2417;
const LATERAL_SHEAR_RATE_N_PER_M: f32 = 450_000.0;
const LATERAL_SHEAR_TRAVEL_M: f32 = 0.030;
const STUD_RISE_SPEED_MPS: f32 = 1.75;
const STUD_DECAY_ONSET_MPS: f32 = 5.0;
const STUD_DECAY_SPAN_MPS: f32 = 12.0;
const STUD_HIGH_SLIP_FLOOR: f32 = 0.86;
const STUD_LATERAL_RATIO: f32 = 0.72;
const STUD_LOAD_EXPONENT: f32 = 0.85;
const STUD_STATIC_SHARE: f32 = 0.55;
const STUD_ALIGNING_TRAIL_SHARE: f32 = 0.04;

fn stud_bite(slip_speed: f32) -> f32 {
    if slip_speed <= 0.0 {
        return 0.0;
    }
    let rise = slip_speed / slip_speed.hypot(STUD_RISE_SPEED_MPS);
    let excess = (slip_speed - STUD_DECAY_ONSET_MPS).max(0.0) / STUD_DECAY_SPAN_MPS;
    let decay = STUD_HIGH_SLIP_FLOOR + (1.0 - STUD_HIGH_SLIP_FLOOR) / (1.0 + excess * excess);
    rise * decay
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
enum TreadGroup {
    Neutral,
    Asphalt,
    Gravel,
    Soil,
    SoilGrassEdge,
    Grass,
    Mud,
    Water,
    Winter,
}

fn default_rolling_resistance_scale() -> f32 {
    1.0
}

#[derive(Clone, Copy, Debug, Deserialize)]
pub(super) struct SurfaceProperties {
    pub base_grip: f32,
    tread_group: TreadGroup,
    pub plowing: f32,
    pub soil_yield: f32,
    pub is_grass: bool,
    pub is_winter_snow: bool,
    pub dry_asphalt_eligible: bool,
    pub stud_peak: f32,
    #[serde(default)]
    pub linear_drag: f32,
    #[serde(default)]
    pub quad_drag: f32,
    #[serde(default = "default_rolling_resistance_scale")]
    pub rolling_resistance_scale: f32,
}

/// Maps legacy Finland 1 / PC HPC numeric surface IDs to semantic `SurfaceKind`s.
pub(super) fn surface_kind_from_id(id: u16) -> SurfaceKind {
    SurfaceKind::from_id(id)
}

/// Data-driven surface property table decoupled from raw HPC / Finland 1 surface IDs.
pub(super) const fn surface_properties(kind: SurfaceKind) -> SurfaceProperties {
    match kind {
        SurfaceKind::Asphalt => SurfaceProperties {
            base_grip: 1.0,
            tread_group: TreadGroup::Asphalt,
            plowing: 0.0,
            soil_yield: 0.0,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: true,
            stud_peak: 0.0,
            linear_drag: 0.0,
            quad_drag: 0.0,
            rolling_resistance_scale: 1.0,
        },
        SurfaceKind::Road => SurfaceProperties {
            base_grip: 1.0,
            tread_group: TreadGroup::Asphalt,
            plowing: 0.0,
            soil_yield: 0.0,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.0,
            linear_drag: 0.0,
            quad_drag: 0.0,
            rolling_resistance_scale: 1.0,
        },
        SurfaceKind::Mud => SurfaceProperties {
            base_grip: 0.42,
            tread_group: TreadGroup::Mud,
            plowing: 1.10,
            soil_yield: 0.54,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.0,
            linear_drag: 3.5,
            quad_drag: 0.12,
            rolling_resistance_scale: 2.8,
        },
        SurfaceKind::ShallowWater => SurfaceProperties {
            base_grip: 0.52,
            tread_group: TreadGroup::Water,
            plowing: 0.18,
            soil_yield: 0.25,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.0,
            linear_drag: 6.0,
            quad_drag: 1.6,
            rolling_resistance_scale: 1.5,
        },
        SurfaceKind::DeepWater => SurfaceProperties {
            base_grip: 0.36,
            tread_group: TreadGroup::Water,
            plowing: 0.42,
            soil_yield: 0.40,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.0,
            linear_drag: 18.0,
            quad_drag: 5.5,
            rolling_resistance_scale: 2.0,
        },
        SurfaceKind::Gravel => SurfaceProperties {
            base_grip: 0.68,
            tread_group: TreadGroup::Gravel,
            plowing: 0.68,
            soil_yield: 0.38,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.0,
            linear_drag: 0.0,
            quad_drag: 0.0,
            rolling_resistance_scale: 2.4,
        },
        SurfaceKind::Soil => SurfaceProperties {
            base_grip: 0.56,
            tread_group: TreadGroup::Soil,
            plowing: SOIL_PLOWING,
            soil_yield: SOIL_YIELD,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.0,
            linear_drag: 0.0,
            quad_drag: 0.0,
            rolling_resistance_scale: 3.4,
        },
        SurfaceKind::SoilGrassEdge => SurfaceProperties {
            base_grip: 0.56,
            tread_group: TreadGroup::SoilGrassEdge,
            plowing: (SOIL_PLOWING + GRASS_PLOWING) * 0.5,
            soil_yield: (SOIL_YIELD + GRASS_YIELD) * 0.5,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.0,
            linear_drag: 0.0,
            quad_drag: 0.0,
            rolling_resistance_scale: 3.8,
        },
        SurfaceKind::Grass => SurfaceProperties {
            base_grip: 0.60,
            tread_group: TreadGroup::Grass,
            plowing: GRASS_PLOWING,
            soil_yield: GRASS_YIELD,
            is_grass: true,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.0,
            linear_drag: 0.0,
            quad_drag: 0.0,
            rolling_resistance_scale: 4.2,
        },
        SurfaceKind::Rock => SurfaceProperties {
            base_grip: 0.65,
            tread_group: TreadGroup::Neutral,
            plowing: 0.0,
            soil_yield: 0.0,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.0,
            linear_drag: 0.0,
            quad_drag: 0.0,
            rolling_resistance_scale: 1.2,
        },
        SurfaceKind::PackedSnow => SurfaceProperties {
            base_grip: 0.35,
            tread_group: TreadGroup::Winter,
            plowing: 0.16,
            soil_yield: 0.32,
            is_grass: false,
            is_winter_snow: true,
            dry_asphalt_eligible: false,
            stud_peak: 0.38,
            linear_drag: 0.0,
            quad_drag: 0.0,
            rolling_resistance_scale: 2.2,
        },
        SurfaceKind::GrainySnow => SurfaceProperties {
            base_grip: 0.30,
            tread_group: TreadGroup::Winter,
            plowing: 0.36,
            soil_yield: 0.39,
            is_grass: false,
            is_winter_snow: true,
            dry_asphalt_eligible: false,
            stud_peak: 0.24,
            linear_drag: 0.0,
            quad_drag: 0.0,
            rolling_resistance_scale: 3.4,
        },
        SurfaceKind::Ice => SurfaceProperties {
            base_grip: 0.22,
            tread_group: TreadGroup::Winter,
            plowing: 0.0,
            soil_yield: 0.0,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.46,
            linear_drag: 0.0,
            quad_drag: 0.0,
            rolling_resistance_scale: 0.9,
        },
        SurfaceKind::SnowBank => SurfaceProperties {
            base_grip: 0.25,
            tread_group: TreadGroup::Winter,
            plowing: 0.62,
            soil_yield: 0.52,
            is_grass: false,
            is_winter_snow: true,
            dry_asphalt_eligible: false,
            stud_peak: 0.08,
            linear_drag: 0.0,
            quad_drag: 0.0,
            rolling_resistance_scale: 6.5,
        },
        SurfaceKind::SnowField => SurfaceProperties {
            base_grip: 0.32,
            tread_group: TreadGroup::Winter,
            plowing: 0.48,
            soil_yield: 0.44,
            is_grass: false,
            is_winter_snow: true,
            dry_asphalt_eligible: false,
            stud_peak: 0.10,
            linear_drag: 0.0,
            quad_drag: 0.0,
            rolling_resistance_scale: 4.6,
        },
        SurfaceKind::SnowScrub => SurfaceProperties {
            base_grip: 0.32,
            tread_group: TreadGroup::Winter,
            plowing: 0.54,
            soil_yield: 0.47,
            is_grass: false,
            is_winter_snow: true,
            dry_asphalt_eligible: false,
            stud_peak: 0.10,
            linear_drag: 0.0,
            quad_drag: 0.0,
            rolling_resistance_scale: 5.2,
        },
        SurfaceKind::Default => SurfaceProperties {
            base_grip: 0.60,
            tread_group: TreadGroup::Neutral,
            plowing: 0.0,
            soil_yield: 0.0,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.0,
            linear_drag: 0.0,
            quad_drag: 0.0,
            rolling_resistance_scale: 1.2,
        },
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct SurfaceModulation {
    pub grip_scale: f32,
    pub rolling_resistance_scale: f32,
    pub plowing_scale: f32,
    pub stud_scale: f32,
}

impl SurfaceModulation {
    pub const NEUTRAL: Self = Self {
        grip_scale: 1.0,
        rolling_resistance_scale: 1.0,
        plowing_scale: 1.0,
        stud_scale: 1.0,
    };
}

impl Default for SurfaceModulation {
    fn default() -> Self {
        Self::NEUTRAL
    }
}

#[derive(Clone, Copy)]
pub(super) struct Surface {
    grip: f32,
    modulation: SurfaceModulation,
    plowing: f32,
    tread_shear: f32,
    grass: bool,
    soil_yield: f32,
    stud_peak: f32,
    dry_asphalt_curve: bool,
    linear_drag: f32,
    quad_drag: f32,
    rolling_resistance_scale: f32,
}

impl Surface {
    pub fn from_id(id: u16, tires: Tires) -> Self {
        Self::from_id_wet(id, tires, 0.0)
    }

    pub fn from_id_wet(id: u16, tires: Tires, wetness: f32) -> Self {
        Self::from_kind_wet(surface_kind_from_id(id), tires, wetness)
    }

    pub fn from_kind(kind: SurfaceKind, tires: Tires) -> Self {
        Self::from_kind_wet(kind, tires, 0.0)
    }

    pub fn from_kind_wet(kind: SurfaceKind, tires: Tires, wetness: f32) -> Self {
        let props = surface_properties(kind);
        let w = wetness.clamp(0.0, 1.0);
        // Relative tread grip on dry Finland 1, calibrated against the existing
        // gravel baseline. The contact still uses the same carcass and brush.
        let [gravel, soil, grass] = match tires {
            Tires::DryTarmac => [0.80, 0.73, 0.68],
            Tires::WetTarmac => [0.86, 0.79, 0.76],
            Tires::DryGravel => [1.00, 1.00, 1.00],
            Tires::WetGravel => [0.95, 1.04, 1.00],
            Tires::DryMud => [0.88, 1.10, 1.07],
            Tires::WetMud => [0.83, 1.05, 1.10],
            Tires::Snow => [0.68, 0.74, 0.83],
        };
        let asphalt_tread = match tires {
            Tires::DryTarmac => 1.00,
            Tires::WetTarmac => 0.94,
            Tires::DryGravel => 0.82,
            Tires::WetGravel => 0.79,
            Tires::DryMud => 0.74,
            Tires::WetMud => 0.71,
            Tires::Snow => 0.60,
        };
        let mud_tread = match tires {
            Tires::DryTarmac => 0.58,
            Tires::WetTarmac => 0.66,
            Tires::DryGravel => 0.85,
            Tires::WetGravel => 0.94,
            Tires::DryMud => 1.08,
            Tires::WetMud => 1.15,
            Tires::Snow => 0.72,
        };
        let water_tread = match tires {
            Tires::DryTarmac => 0.60,
            Tires::WetTarmac => 0.92,
            Tires::DryGravel => 0.86,
            Tires::WetGravel => 0.95,
            Tires::DryMud => 0.88,
            Tires::WetMud => 0.96,
            Tires::Snow => 0.76,
        };
        let winter_grip = match tires {
            Tires::Snow => SNOW_BASE_TREAD_GRIP,
            Tires::DryTarmac | Tires::WetTarmac => 0.48,
            _ => 0.64,
        };
        let tread = match props.tread_group {
            TreadGroup::Neutral => 1.0,
            TreadGroup::Asphalt => asphalt_tread,
            TreadGroup::Gravel => gravel,
            TreadGroup::Soil => soil,
            TreadGroup::SoilGrassEdge => (soil + grass) * 0.5,
            TreadGroup::Grass => grass * 0.5,
            TreadGroup::Mud => mud_tread,
            TreadGroup::Water => water_tread,
            TreadGroup::Winter => winter_grip,
        };
        let wet_drop = match props.tread_group {
            TreadGroup::Asphalt | TreadGroup::Neutral => match tires {
                Tires::DryTarmac => 0.42,
                Tires::WetTarmac => 0.14,
                Tires::WetGravel | Tires::WetMud => 0.18,
                Tires::DryGravel | Tires::DryMud => 0.24,
                Tires::Snow => 0.28,
            },
            TreadGroup::Gravel => match tires {
                Tires::DryTarmac => 0.22,
                Tires::WetTarmac => 0.14,
                Tires::DryGravel => 0.12,
                Tires::WetGravel | Tires::WetMud => 0.05,
                Tires::DryMud => 0.10,
                Tires::Snow => 0.12,
            },
            TreadGroup::Soil | TreadGroup::SoilGrassEdge | TreadGroup::Grass => match tires {
                Tires::DryTarmac => 0.28,
                Tires::WetTarmac => 0.20,
                Tires::DryGravel => 0.16,
                Tires::WetGravel => 0.10,
                Tires::DryMud => 0.12,
                Tires::WetMud => 0.06,
                Tires::Snow => 0.16,
            },
            TreadGroup::Mud => 0.05,
            TreadGroup::Water => 0.0,
            TreadGroup::Winter => 0.08,
        };
        let wet_scale = 1.0 - w * wet_drop;
        let tread_shear = if props.plowing > 0.0 {
            if props.is_winter_snow {
                0.32 * tread * (props.plowing / 0.68).min(1.0)
            } else {
                0.32 * tread
            }
        } else {
            0.0
        };
        Self {
            grip: props.base_grip * tread * wet_scale,
            modulation: SurfaceModulation::NEUTRAL,
            dry_asphalt_curve: props.dry_asphalt_eligible && tires == Tires::DryTarmac && w < 0.05,
            plowing: props.plowing,
            tread_shear,
            grass: props.is_grass,
            soil_yield: 1.65 * props.soil_yield,
            stud_peak: if tires == Tires::Snow {
                props.stud_peak
            } else {
                0.0
            },
            linear_drag: props.linear_drag,
            quad_drag: props.quad_drag,
            rolling_resistance_scale: props.rolling_resistance_scale,
        }
    }

    pub fn scaled_grip(mut self, scale: f32) -> Self {
        self.grip *= scale;
        self.stud_peak *= scale;
        self.modulation.grip_scale *= scale;
        self
    }

    pub fn with_modulation(mut self, m: SurfaceModulation) -> Self {
        self.grip *= m.grip_scale;
        self.stud_peak *= m.grip_scale * m.stud_scale;
        self.plowing *= m.plowing_scale;
        self.tread_shear *= m.plowing_scale;
        self.rolling_resistance_scale *= m.rolling_resistance_scale;
        self.modulation.grip_scale *= m.grip_scale;
        self.modulation.rolling_resistance_scale *= m.rolling_resistance_scale;
        self.modulation.plowing_scale *= m.plowing_scale;
        self.modulation.stud_scale *= m.stud_scale;
        self
    }

    fn fluid_drag_force(
        self,
        velocity: Vec2,
        speed: f32,
        load: f32,
        reference_load: f32,
        width_ratio: f32,
    ) -> Vec2 {
        if (self.linear_drag == 0.0 && self.quad_drag == 0.0) || speed <= 1e-4 || load <= 0.0 {
            return Vec2::ZERO;
        }
        let contact_scale = (load / reference_load).clamp(0.0, 2.0).sqrt() * width_ratio;
        let drag_mag = ((self.linear_drag * speed + self.quad_drag * speed * speed) * contact_scale)
            .min(speed * 1200.0);
        -(velocity / speed) * drag_mag
    }

    fn load_efficiency(self, load: f32, reference_load: f32) -> f32 {
        // Extra normal load above the yield threshold progressively moves the
        // loose material instead of contributing proportionally to grip. The
        // curve joins the original response with a continuous slope.
        let yield_load = LOOSE_GROUND_YIELD_RATIO * reference_load;
        let overload = (load / yield_load - 1.0).max(0.0);
        (1.0 + self.soil_yield * overload * (overload / (1.0 + overload))).recip()
    }

    fn loose_ground_force(
        self,
        velocity: Vec2,
        speed: f32,
        effective_load: f32,
        tread_speed: f32,
    ) -> f32 {
        if self.plowing == 0.0 {
            return 0.0;
        }
        // Tread blocks shear loose material at moderate slip angles. At wider
        // angles the tire pushes soil sideways across its full width.
        let transverse = velocity.y.abs() / speed.max(1.0);
        let shear = ((transverse - 0.10) / 0.36).clamp(0.0, 1.0);
        let shear = shear * shear * (3.0 - 2.0 * shear);
        let plowing = ((transverse - 0.38) / 0.62).clamp(0.0, 1.0);
        let plowing = plowing * plowing * (3.0 - 2.0 * plowing);
        let sidewall = if self.grass {
            // The sidewall digs into grass only in the last eight degrees of a slide.
            let angle = velocity.y.abs().atan2(velocity.x.abs());
            let bite = ((angle - 82.0_f32.to_radians()) / 8.0_f32.to_radians()).clamp(0.0, 1.0);
            2.0 * bite * bite * (3.0 - 2.0 * bite)
        } else {
            0.0
        };
        // A spinning tread sheds the loose material that it would otherwise
        // push across the ground. Compare speed magnitudes so a locked wheel
        // retains its lateral resistance in either direction of travel.
        let soil = self.tread_shear * shear * (1.0 - plowing) + self.plowing * plowing;
        let lateral_reduction = if self.grass {
            0.0
        } else {
            let spin_excess = (tread_speed.abs() - velocity.x.abs()).max(0.0);
            let reference_speed = (0.28 * velocity.x).hypot(0.08 * velocity.y).max(0.6);
            let lateral_share = reference_speed / reference_speed.hypot(2.5 * spin_excess);
            // Reserve this unloading of the soil for a wide slide. In a
            // normal drift the driver still needs the lower-angle build-up.
            let onset = 48.0_f32.to_radians().sin();
            let full = 68.0_f32.to_radians().sin();
            let broadside = ((transverse - onset) / (full - onset)).clamp(0.0, 1.0);
            broadside * broadside * (3.0 - 2.0 * broadside) * (1.0 - lateral_share)
        };
        let coefficient = soil * (1.0 - lateral_reduction) + sidewall;
        let speed_gain = ((speed - 1.0) / 3.0).clamp(0.0, 1.0);
        -velocity.y.signum() * effective_load * coefficient * speed_gain
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct TireForces {
    pub force: Vec2,
    pub aligning_moment: f32,
    pub rolling_torque: f32,
    pub slip_ratio: f32,
    pub slip_angle: f32,
    pub slip_speed: f32,
    pub tread_speed: f32,
    pub normalized_slip: f32,
}

pub(super) struct WheelRotation {
    free_spin: f32,
    brake_step: f32,
    step_over_inertia: f32,
}

impl WheelRotation {
    pub fn locked() -> Self {
        // A fixed wheel has zero angular speed and zero response to torque.
        Self {
            free_spin: 0.0,
            brake_step: 0.0,
            step_over_inertia: 0.0,
        }
    }

    #[cfg(test)]
    pub fn new(spin: f32, front: bool, drive_torque: f32, brake_torque: f32) -> Self {
        Self::with_inertia(
            spin,
            tarmac_hard::INERTIA[usize::from(!front)],
            drive_torque,
            brake_torque,
        )
    }

    pub fn with_inertia(spin: f32, inertia: f32, drive_torque: f32, brake_torque: f32) -> Self {
        let step_over_inertia = STEP / inertia;
        Self {
            free_spin: spin + drive_torque * step_over_inertia,
            brake_step: brake_torque * step_over_inertia,
            step_over_inertia,
        }
    }

    pub fn spin_rate(&self, reaction_torque: f32, rolling_torque: f32) -> f32 {
        let spin = self.free_spin - reaction_torque * self.step_over_inertia;
        let resistance = self.brake_step + rolling_torque * self.step_over_inertia;
        spin.signum() * (spin.abs() - resistance).max(0.0)
    }

    pub fn caliper_reaction_torque(&self, reaction_torque: f32, rolling_torque: f32) -> Option<f32> {
        if self.step_over_inertia <= 0.0 {
            return None;
        }
        if self.brake_step <= 0.0 {
            return Some(0.0);
        }
        let spin = self.free_spin - reaction_torque * self.step_over_inertia;
        let rolling_step = rolling_torque * self.step_over_inertia;
        let total_res = self.brake_step + rolling_step;
        let applied_res = spin.abs().min(total_res);
        let applied_brake_step = applied_res * (self.brake_step / total_res);
        Some(spin.signum() * applied_brake_step / self.step_over_inertia)
    }
}

#[derive(Clone, Copy)]
pub(super) struct Patch {
    pub surface: Surface,
    pub speed: Vec2,
    pub chassis_response: Vec2,
    pub load: f32,
    pub reference_load: f32,
    pub free_radius: f32,
    pub loaded_radius: f32,
    pub camber: f32,
    pub tread_width_m: f32,
}

#[derive(Clone, Copy)]
struct MaterialContact {
    contact: Contact,
    surface: Surface,
    share: f32,
    capacity: Vec2,
    stud_capacity: Vec2,
    load_efficiency: f32,
}

impl Patch {
    pub fn solve(self, wheel: &mut Wheel, rotation: &WheelRotation) -> TireForces {
        self.solve_surfaces(wheel, rotation, &[(self.surface, 1.0)])
    }

    #[cfg(test)]
    pub fn solve_footprint(
        self,
        wheel: &mut Wheel,
        rotation: &WheelRotation,
        footprint: &Footprint,
        tires: Tires,
    ) -> TireForces {
        self.solve_footprint_wet(wheel, rotation, footprint, tires, 0.0)
    }

    pub fn solve_footprint_wet(
        mut self,
        wheel: &mut Wheel,
        rotation: &WheelRotation,
        footprint: &Footprint,
        tires: Tires,
        wetness: f32,
    ) -> TireForces {
        if footprint.length_m == 0.0 {
            return self.solve(wheel, rotation);
        }
        let modulation = self.surface.modulation;
        let shares = footprint.surfaces.as_slice();
        if let [(id, _)] = shares {
            self.surface = Surface::from_id_wet(*id, tires, wetness).with_modulation(modulation);
        }
        if shares.len() <= 1 {
            return self.solve(wheel, rotation);
        }
        let mut surfaces = [(self.surface, 0.0); MAX_SURFACES];
        for (surface, &(id, weight)) in surfaces.iter_mut().zip(shares) {
            *surface = (
                Surface::from_id_wet(id, tires, wetness).with_modulation(modulation),
                weight,
            );
        }
        self.solve_surfaces(wheel, rotation, &surfaces[..shares.len()])
    }

    fn solve_surfaces(
        self,
        wheel: &mut Wheel,
        rotation: &WheelRotation,
        surfaces: &[(Surface, f32)],
    ) -> TireForces {
        let speed = self.speed.length();
        let direction = if self.speed.x == 0.0 {
            rotation.free_spin.signum()
        } else {
            self.speed.x.signum()
        };
        let pressure = tarmac_hard::IDEAL_PRESSURE;
        let patch_length = contact_length(self.free_radius, self.loaded_radius);
        let width_ratio = (if self.tread_width_m > 0.0 {
            self.tread_width_m
        } else {
            REFERENCE_TIRE_WIDTH
        } / REFERENCE_TIRE_WIDTH)
            .clamp(0.65, 1.65);
        let width_grip = width_ratio.powf(0.22);
        let width_stiffness = width_ratio.powf(0.45);
        let reference_load = if self.reference_load > 0.0 {
            self.reference_load
        } else {
            tarmac_hard::REFERENCE_LOAD
        };
        let base_contact = Contact {
            load: self.load,
            reference_load,
            speed,
            camber: self.camber,
            friction: 0.0,
            pressure_ratio: pressure / tarmac_hard::IDEAL_PRESSURE - 1.0,
            patch_length,
            lateral_stiffness_scale: TREAD_LATERAL_STIFFNESS_SCALE * width_stiffness,
        };
        let mut components = [MaterialContact {
            contact: base_contact,
            surface: self.surface,
            share: 0.0,
            capacity: Vec2::ZERO,
            stud_capacity: Vec2::ZERO,
            load_efficiency: 0.0,
        }; MAX_SURFACES];
        for (component, &(surface, share)) in components.iter_mut().zip(surfaces) {
            let load_efficiency = surface.load_efficiency(self.load, reference_load);
            // The brush already models load sensitivity. Loose ground applies
            // the full additional reduction to its soil reaction.
            let friction = surface.grip * load_efficiency.sqrt() * width_grip;
            let stud_capacity = if surface.stud_peak > 0.0 && self.load > 0.0 {
                let stud_load = reference_load
                    * (self.load / reference_load).powf(STUD_LOAD_EXPONENT)
                    * load_efficiency.sqrt();
                let longitudinal = stud_load * surface.stud_peak;
                vec2(longitudinal, longitudinal * STUD_LATERAL_RATIO)
            } else {
                Vec2::ZERO
            };
            *component = MaterialContact {
                contact: Contact {
                    friction,
                    ..base_contact
                },
                surface,
                share,
                capacity: tarmac_hard::load_grip_for(
                    self.load,
                    reference_load,
                    surface.dry_asphalt_curve,
                ) * friction,
                stud_capacity,
                load_efficiency,
            };
        }
        let components = &components[..surfaces.len()];

        let relaxed = wheel.relaxed_slip;
        // V10 blends the relaxation length with load and the previous step's
        // normalized slip.
        let length_at_limit = 2.0 * (0.7 + 0.3 * self.load / reference_load);
        let blend = wheel.normalized_slip.clamp(0.0, 1.0);
        let length = TREAD_RELAXATION_LENGTH * (length_at_limit + blend * (1.0 - length_at_limit));
        let response = (speed * STEP / length).min(1.0);
        let rolling = tarmac_hard::ROLLING_RESISTANCE;
        let rr_pressure = 1.0;
        let dry_asphalt_share: f32 = components
            .iter()
            .filter(|part| part.surface.dry_asphalt_curve)
            .map(|part| part.share)
            .sum();
        let rolling_slip_scale = if dry_asphalt_share > 0.0 {
            // Reduce the extra rolling loss generated by sideways scrub.
            // Pure longitudinal slip retains the original rolling loss.
            let (across, forward) = relaxed.y.sin_cos();
            let across_squared = across.powi(2);
            let sliding_squared = across_squared + (relaxed.x * forward).powi(2);
            let lateral_share = across_squared / sliding_squared.max(f32::EPSILON);
            1.0 - DRY_ASPHALT_LATERAL_ROLLING_REDUCTION * dry_asphalt_share * lateral_share
        } else {
            1.0
        };
        let total_share: f32 = components.iter().map(|part| part.share).sum();
        let rolling_resistance_scale = if total_share > 0.0 {
            components
                .iter()
                .map(|part| part.share * part.surface.rolling_resistance_scale)
                .sum::<f32>()
                / total_share
        } else {
            self.surface.rolling_resistance_scale
        };
        let rolling_torque = |spin: f32, normalized_slip: f32| {
            let spin = spin.abs();
            let tread = spin * self.free_radius;
            if spin <= 1.0 {
                return 0.0;
            }
            let slip = if spin > 20.0 {
                normalized_slip.clamp(0.0, 1.0)
            } else {
                0.0
            };
            let speed_term = rolling.y * tread.powi(2);
            let base = rolling.x * rolling_resistance_scale + speed_term;
            let slip_loss = (rolling.x + speed_term)
                * (0.001 * rolling.z * rr_pressure * slip * rolling_slip_scale);
            0.001 * self.load * self.free_radius * rr_pressure * (base + slip_loss)
        };

        // Blend the elastic contact into the rolling brush over walking speeds.
        // The two regimes share the same material capacities and small-slip stiffness.
        let transition = ((speed - 0.5) / 1.5).clamp(0.0, 1.0);
        let rolling_share = transition * transition * (3.0 - 2.0 * transition);
        let mut elastic_capacity = Vec2::ZERO;
        let mut stiffness = Vec2::ZERO;
        let elastic_length = TREAD_RELAXATION_LENGTH * length_at_limit;
        if rolling_share < 1.0 {
            for part in components {
                elastic_capacity +=
                    part.share * (part.capacity + part.stud_capacity * STUD_STATIC_SHARE);
                stiffness += part.share
                    * part
                        .contact
                        .brush_stiffness(part.capacity, part.surface.dry_asphalt_curve)
                    / elastic_length;
            }
        }
        let old_rr = rolling_torque(wheel.spin_rate, wheel.normalized_slip);
        let prior_shear = wheel.lateral_shear_m;
        let shear_at = |lateral_force: f32| {
            (lateral_force / LATERAL_SHEAR_RATE_N_PER_M)
                .clamp(-LATERAL_SHEAR_TRAVEL_M, LATERAL_SHEAR_TRAVEL_M)
        };
        let slips_at = |force: Vec2| {
            let spin = rotation.spin_rate(force.x * self.loaded_radius, old_rr);
            let patch_speed = self.speed + force * self.chassis_response;
            // Moving tread changes the velocity seen by the road. Solve the
            // spring displacement and contact reaction at the same step.
            let shear_speed = (shear_at(force.y) - prior_shear) / STEP;
            let slip_velocity = vec2(
                spin * self.free_radius - patch_speed.x,
                -patch_speed.y - shear_speed,
            );
            let longitudinal_speed = patch_speed.x.abs();
            let ratio = if longitudinal_speed > f32::EPSILON {
                slip_velocity.x / longitudinal_speed
            } else {
                0.0
            };
            let raw_slip = vec2(ratio, slip_velocity.y.atan2(longitudinal_speed));
            let slip = relaxed + response * (raw_slip - relaxed);
            (slip, slip_velocity)
        };
        let elastic_at = |slip_velocity: Vec2| {
            // Rolling brings fresh tread into contact. At rest, the stored
            // deformation can sustain a load with zero slip velocity.
            let displaced = (wheel.contact_deflection + slip_velocity * STEP)
                / (1.0 + self.speed.x.abs() * STEP / elastic_length);
            let trial = stiffness * displaced;
            let demand = (trial / elastic_capacity.max(Vec2::splat(f32::MIN_POSITIVE))).length();
            (trial / demand.max(1.0), demand.min(1.0))
        };
        let at = |x, y| {
            let (slip, slip_velocity) = slips_at(vec2(x, y));
            let drive_slip = slip.x * direction;
            let mut combined = tarmac_hard::Forces::default();
            // Evaluate the slip law at the whole wheel load for each material.
            // Splitting the load before SCTM would spuriously raise capacity.
            for &MaterialContact {
                contact,
                surface,
                share,
                stud_capacity,
                ..
            } in components
            {
                let mut output = tarmac_hard::Forces::default();
                if rolling_share > 0.0 {
                    output = contact.solve(drive_slip, slip.y, surface.dry_asphalt_curve);
                }
                output.force.x *= direction;
                if rolling_share > 0.0 && stud_capacity.x > 0.0 {
                    let stud_speed = slip_velocity.length();
                    if stud_speed > f32::EPSILON {
                        let bite = stud_bite(stud_speed);
                        let dir = slip_velocity / stud_speed;
                        let stud_force = stud_capacity * dir * bite;
                        output.force += stud_force;
                        output.aligning_moment += -stud_force.y
                            * (patch_length * STUD_ALIGNING_TRAIL_SHARE * speed.clamp(0.0, 1.0));
                    }
                }
                combined.force += share * output.force;
                combined.aligning_moment += share * output.aligning_moment;
                combined.normalized_slip += share * output.normalized_slip;
            }
            if rolling_share < 1.0 {
                let (force, normalized_slip) = elastic_at(slip_velocity);
                combined.force = force.lerp(combined.force, rolling_share);
                combined.normalized_slip =
                    normalized_slip + rolling_share * (combined.normalized_slip - normalized_slip);
                combined.aligning_moment *= rolling_share;
            }
            combined
        };

        let max_x_force = components
            .iter()
            .map(|part| {
                (part.capacity.x * tarmac_hard::BRAKING_GAIN + part.stud_capacity.x) * part.share
            })
            .sum::<f32>();
        let hint = wheel.last_tire_force;
        let solve_x = |y| {
            let initial = at(0.0, y).force.x;
            if initial == 0.0 {
                return 0.0;
            }
            if hint.x * initial > 0.0 {
                let margin = (hint.x.abs() * 0.15).max(50.0);
                let sign = initial.signum();
                let mut near = (hint.x.abs() - margin).max(0.0) * sign;
                let mut far = (hint.x.abs() + margin) * sign;
                if (at(near, y).force.x - near) * initial > 0.0
                    && (at(far, y).force.x - far) * initial <= 0.0
                {
                    for _ in 0..11 {
                        let x = (near + far) * 0.5;
                        if (at(x, y).force.x - x) * initial > 0.0 {
                            near = x;
                        } else {
                            far = x;
                        }
                    }
                    return (near + far) * 0.5;
                }
            }
            let mut far = max_x_force.max(initial.abs()) * initial.signum();
            for _ in 0..24 {
                if !(far.is_finite()
                    && far.abs() > 0.0
                    && (at(far, y).force.x - far) * initial > 0.0)
                {
                    break;
                }
                far *= 2.0;
            }
            let mut near = 0.0;
            for _ in 0..14 {
                let x = (near + far) * 0.5;
                if (at(x, y).force.x - x) * initial > 0.0 {
                    near = x;
                } else {
                    far = x;
                }
            }
            (near + far) * 0.5
        };
        let mut x = solve_x(0.0);
        let mut y = at(x, 0.0).force.y;
        if y != 0.0 {
            let mut solved_warm = false;
            if hint.y * y > 0.0 {
                let margin = (hint.y.abs() * 0.15).max(50.0);
                let sign = y.signum();
                let mut near = (hint.y.abs() - margin).max(0.0) * sign;
                let mut far = (hint.y.abs() + margin) * sign;
                if (at(x, near).force.y - near) * y > 0.0
                    && (at(x, far).force.y - far) * y <= 0.0
                {
                    for _ in 0..11 {
                        let trial = (near + far) * 0.5;
                        if (at(x, trial).force.y - trial) * y > 0.0 {
                            near = trial;
                        } else {
                            far = trial;
                        }
                    }
                    y = (near + far) * 0.5;
                    solved_warm = true;
                }
            }
            if !solved_warm {
                let mut near = 0.0;
                let mut far = y;
                // On the falling side of the slip curve, reducing slip can
                // increase the contact force past the zero-reaction estimate.
                for _ in 0..24 {
                    if !(far.is_finite()
                        && far.abs() > 0.0
                        && (at(x, far).force.y - far) * y > 0.0)
                    {
                        break;
                    }
                    far *= 2.0;
                }
                for _ in 0..14 {
                    let trial = (near + far) * 0.5;
                    if (at(x, trial).force.y - trial) * y > 0.0 {
                        near = trial;
                    } else {
                        far = trial;
                    }
                }
                y = (near + far) * 0.5;
            }
            x = solve_x(y);
        }
        wheel.last_tire_force = vec2(x, y);
        let output = at(x, y);
        let (relaxed_slip, slip_velocity) = slips_at(vec2(x, y));
        wheel.lateral_shear_m = shear_at(y);
        wheel.relaxed_slip = if rolling_share == 0.0 {
            Vec2::ZERO
        } else {
            relaxed_slip
        };
        wheel.contact_deflection = if rolling_share < 1.0 {
            // Keep only the elastic part when the contact reaches its friction limit.
            elastic_at(slip_velocity).0 / stiffness.max(Vec2::splat(f32::MIN_POSITIVE))
        } else {
            Vec2::ZERO
        };
        wheel.normalized_slip = output.normalized_slip;
        wheel.spin_rate = rotation.spin_rate(x * self.loaded_radius, old_rr);
        let tread_speed = wheel.spin_rate * self.free_radius;
        let longitudinal_slip_speed = tread_speed - self.speed.x;
        let ground_force = components
            .iter()
            .map(|part| {
                part.share
                    * part.surface.loose_ground_force(
                        self.speed,
                        speed,
                        self.load * part.load_efficiency,
                        tread_speed,
                    )
            })
            .sum::<f32>();
        let fluid_drag = components
            .iter()
            .map(|part| {
                part.share * part.surface.fluid_drag_force(
                    self.speed,
                    speed,
                    self.load,
                    reference_load,
                    width_ratio,
                )
            })
            .sum::<Vec2>();
        let slip_reference = if rolling_share < 1.0 {
            // Report a bounded slip ratio near standstill, including wheelspin.
            let rolling_speed = self.speed.x.abs();
            tread_speed.abs().max(rolling_speed) * (1.0 - rolling_share)
                + rolling_speed * rolling_share
        } else {
            self.speed.x.abs()
        };
        let slip_ratio = longitudinal_slip_speed / slip_reference.max(f32::EPSILON);
        let lateral_force = y + ground_force;
        TireForces {
            force: vec2(x, lateral_force) + fluid_drag,
            aligning_moment: output.aligning_moment,
            rolling_torque: old_rr,
            slip_ratio,
            slip_angle: -self.speed.y.atan2(self.speed.x.abs()),
            slip_speed: longitudinal_slip_speed.hypot(slip_velocity.y),
            tread_speed,
            normalized_slip: output.normalized_slip,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::terrain::{
        GRAINY_SNOW, GRASS_VERGE_A, GRAVEL_ROAD_A, GRAVEL_ROAD_B, ICE, PACKED_SNOW, ROCK,
        SNOW_BANK, SNOW_FIELD, SNOW_SCRUB, SOIL_GRASS_EDGE_A, SOIL_SHOULDER_A,
    };
    use crate::drive::terrain::ASPHALT;

    #[test]
    fn lateral_shear_builds_and_returns_within_physical_travel() {
        let speed = 25.0;
        let rotation = WheelRotation::new(speed / tarmac_hard::RADIUS, true, 0.0, 0.0);
        let step = |wheel: &mut Wheel, lateral_speed, load, surface| {
            Patch {
                surface,
                load,
                ..patch(vec2(speed, lateral_speed))
            }
            .solve(wheel, &rotation)
        };
        let nominal_load = tarmac_hard::REFERENCE_LOAD;
        let dry = Surface::from_id(ASPHALT, Tires::DryTarmac);
        let ice = Surface::from_id(ICE, Tires::Snow);
        let mut ordinary = Wheel::default();
        step(&mut ordinary, 2.8, 2.0 * nominal_load, dry);
        let first = ordinary.lateral_shear_m;
        for _ in 0..24 {
            step(&mut ordinary, 2.8, 2.0 * nominal_load, dry);
        }
        assert!(ordinary.lateral_shear_m < first && first < 0.0);
        let ordinary_travel = -ordinary.lateral_shear_m / LATERAL_SHEAR_TRAVEL_M;
        assert!((0.4..0.7).contains(&ordinary_travel), "{ordinary_travel}");

        for (surface, expected_limit) in [(dry, true), (ice, false)] {
            let mut wheel = Wheel::default();
            for _ in 0..24 {
                step(&mut wheel, 2.8, 5.0 * nominal_load, surface);
            }
            assert_eq!(wheel.lateral_shear_m == -LATERAL_SHEAR_TRAVEL_M, expected_limit);
            let released = step(&mut wheel, 0.0, 2.0 * nominal_load, surface);
            assert!(released.force.y < 0.0);
            for _ in 0..60 {
                step(&mut wheel, 0.0, 2.0 * nominal_load, surface);
            }
            assert!(wheel.lateral_shear_m.abs() < 0.00001);
        }
    }

    #[test]
    fn stationary_tread_keeps_elastic_force_and_limits_combined_sliding() {
        let surface = Surface::from_id(ASPHALT, Tires::DryTarmac);
        let mut wheel = Wheel::default();
        let locked = WheelRotation::new(0.0, true, 0.0, 5000.0);
        let solve = |speed, wheel: &mut Wheel| {
            Patch {
                surface,
                ..patch(speed)
            }
            .solve(wheel, &locked)
        };

        let drag = solve(vec2(0.02, -0.015), &mut wheel).force;
        assert!(drag.x < -10.0 && drag.y > 10.0, "{drag}");
        let held = solve(Vec2::ZERO, &mut wheel).force;
        assert!(held.abs_diff_eq(drag, 1.0), "{held}, {drag}");
        let reversed = solve(vec2(-0.08, 0.06), &mut wheel).force;
        assert!(reversed.x > 0.0 && reversed.y < 0.0, "{reversed}");

        for _ in 0..60 {
            solve(vec2(0.25, 0.25), &mut wheel);
        }
        let saturated = solve(Vec2::ZERO, &mut wheel).force;
        assert!(saturated.cmplt(Vec2::ZERO).all(), "{saturated}");
        assert!(
            saturated.length()
                <= 1.001 * tarmac_hard::load_grip(patch(Vec2::ZERO).load, false).max_element()
        );
    }

    #[test]
    fn tread_force_is_continuous_through_walking_speeds() {
        let locked = WheelRotation::new(0.0, true, 0.0, 5000.0);
        let force = |speed| {
            patch(vec2(speed, 0.04))
                .solve(&mut Wheel::default(), &locked)
                .force
        };
        for speed in [0.5_f32, 1.0, 2.0] {
            let below = force(speed - 0.001);
            let above = force(speed + 0.001);
            assert!(below.distance(above) < 20.0, "{speed}: {below}, {above}");
        }
    }

    #[test]
    fn asphalt_rolling_loss_reduces_only_the_lateral_scrub_increment() {
        let dry = Surface::from_id(ASPHALT, Tires::DryTarmac);
        let reference = Surface {
            dry_asphalt_curve: false,
            ..dry
        };
        let rolling_loss = |surface, slip, normalized_slip| {
            let patch = Patch {
                surface,
                ..patch(vec2(20.0, 0.0))
            };
            let mut wheel = Wheel {
                spin_rate: 60.0,
                relaxed_slip: slip,
                normalized_slip,
                ..Wheel::default()
            };
            patch
                .solve(&mut wheel, &WheelRotation::new(60.0, true, 0.0, 0.0))
                .rolling_torque
        };
        let base = rolling_loss(reference, Vec2::ZERO, 0.0);
        assert_eq!(base, rolling_loss(dry, Vec2::ZERO, 0.0));
        let straight = vec2(-0.3, 0.0);
        assert_eq!(
            rolling_loss(reference, straight, 1.0),
            rolling_loss(dry, straight, 1.0)
        );
        let lateral = vec2(0.0, 0.35);
        assert!(
            (rolling_loss(dry, lateral, 1.0)
                - base
                - 0.55 * (rolling_loss(reference, lateral, 1.0) - base))
                .abs()
                < 1e-4
        );
    }

    #[test]
    fn blended_footprint_preserves_full_load_capacity_and_transitions_to_grass() {
        let tires = Tires::DryTarmac;
        let patch = Patch {
            surface: Surface::from_id(ASPHALT, tires),
            ..patch(vec2(20.0, 3.0))
        };
        let run = |grass| {
            let mut footprint = Footprint {
                length_m: 0.15,
                ..Footprint::default()
            };
            if grass < 1.0 {
                footprint.surfaces.add(ASPHALT, 1.0 - grass);
            }
            if grass > 0.0 {
                footprint.surfaces.add(21, grass);
            }
            let rotation = WheelRotation::new(55.0, true, 0.0, 500.0);
            let initial = Wheel {
                spin_rate: 55.0,
                relaxed_slip: vec2(-0.10, -0.14),
                ..Wheel::default()
            };
            let mut reference_wheel = initial;
            let mut blended_wheel = initial;
            let reference = patch.solve(&mut reference_wheel, &rotation);
            let result = patch.solve_footprint(&mut blended_wheel, &rotation, &footprint, tires);
            (result.force, reference.force)
        };
        let (asphalt, reference) = run(0.0);
        assert_eq!(asphalt, reference);
        let mut previous = asphalt;
        for i in 1..=100 {
            let force = run(i as f32 / 100.0).0;
            assert!(
                force.x > previous.x && force.y > previous.y,
                "{force:?} {previous:?}"
            );
            assert!(force.distance(previous) < 60.0, "{force:?} {previous:?}");
            previous = force;
        }
    }

    fn patch(speed: Vec2) -> Patch {
        Patch {
            speed,
            surface: Surface::from_id(13, Tires::DryGravel),
            chassis_response: Vec2::ZERO,
            load: tarmac_hard::REFERENCE_LOAD,
            reference_load: tarmac_hard::REFERENCE_LOAD,
            free_radius: tarmac_hard::RADIUS,
            loaded_radius: 0.310,
            camber: 0.0,
    tread_width_m: REFERENCE_TIRE_WIDTH,
        }
    }

    #[test]
    fn winter_studs_bite_in_braking_accel_and_cornering_within_bounds() {
        let solve = |surface, speed: Vec2, ratio: f32, direction: f32| {
            let spin = speed.x * (1.0 + ratio) / tarmac_hard::RADIUS;
            let angle = -speed.y.atan2(speed.x.abs());
            let mut wheel = Wheel {
                spin_rate: spin,
                relaxed_slip: vec2(ratio * direction, angle),
                normalized_slip: 1.0,
                ..Wheel::default()
            };
            Patch {
                surface,
                ..patch(speed)
            }
            .solve(&mut wheel, &WheelRotation::with_inertia(spin, f32::INFINITY, 0.0, 0.0))
        };
        let force = |surface, ratio: f32, angle: f32, direction: f32| {
            let speed = vec2(20.0 * direction, 20.0 * angle.tan());
            solve(surface, speed, ratio, direction).force
        };
        let ice = Surface::from_id(ICE, Tires::Snow);
        let packed = Surface::from_id(PACKED_SNOW, Tires::Snow);
        let grainy = Surface::from_id(GRAINY_SNOW, Tires::Snow);
        let deep = Surface::from_id(SNOW_BANK, Tires::Snow);
        let baseline = |surface| Surface {
            stud_peak: 0.0,
            ..surface
        };
        let load = tarmac_hard::REFERENCE_LOAD;
        for (id, surface) in [
            (ICE, ice),
            (PACKED_SNOW, packed),
            (GRAINY_SNOW, grainy),
            (SNOW_BANK, deep),
        ] {
            // Studs add real grip in acceleration, braking, AND pure lateral cornering.
            let accel = force(surface, 0.25, 0.0, 1.0).x;
            let accel_base = force(baseline(surface), 0.25, 0.0, 1.0).x;
            assert!(accel > accel_base, "{id}: accel {accel} <= {accel_base}");

            let brake = force(surface, -0.25, 0.0, 1.0).x;
            let brake_base = force(baseline(surface), -0.25, 0.0, 1.0).x;
            assert!(brake < brake_base, "{id}: brake {brake} >= {brake_base}");

            // Threshold braking outperforms full lock while locked studs still bite.
            let locked = force(surface, -1.0, 0.0, 1.0).x;
            let locked_base = force(baseline(surface), -1.0, 0.0, 1.0).x;
            assert!(brake.abs() > locked.abs(), "{id}: {brake} vs {locked}");
            assert!(locked.abs() > locked_base.abs(), "{id}: {locked} vs {locked_base}");

            let lat = force(surface, 0.0, 10.0_f32.to_radians(), 1.0).y.abs();
            let lat_base = force(baseline(surface), 0.0, 10.0_f32.to_radians(), 1.0).y.abs();
            assert!(lat > lat_base, "{id}: lat {lat} <= {lat_base}");

            // Forward / reverse symmetry.
            assert!(
                (force(surface, 0.25, 0.0, -1.0).x + accel).abs() < 0.05,
                "{id}: reverse symmetry"
            );

            // Bounded traction even at extreme wheelspin (no mu=4.8 explosions).
            let high_spin = force(surface, 2.0, 0.0, 1.0).x;
            assert!(high_spin / load < 1.0, "{id}: high_spin mu={}", high_spin / load);
        }

        // Former Sweden exploits: 80 deg drift spin and low-speed launch stay bounded.
        let drift_80 = solve(
            packed,
            Vec2::from_angle(80.0_f32.to_radians()) * 15.0,
            6.0,
            1.0,
        )
        .force;
        assert!(drift_80.x / load < 1.05, "80 deg drift mu_x={}", drift_80.x / load);
        let launch_6 = solve(packed, vec2(1.7, 0.0), 3.5, 1.0).force;
        assert!(launch_6.x / load < 1.05, "launch mu_x={}", launch_6.x / load);

        // Relative stud gain hierarchy: ICE > PACKED_SNOW > GRAINY_SNOW > SNOW_BANK.
        let rel_gain = |surface| {
            let f = force(surface, 0.25, 0.0, 1.0).x;
            let b = force(baseline(surface), 0.25, 0.0, 1.0).x;
            (f - b) / b
        };
        assert!(rel_gain(ice) > rel_gain(packed));
        assert!(rel_gain(packed) > rel_gain(grainy));
        assert!(rel_gain(grainy) > rel_gain(deep));

        // Trophée Andros drift at 25 deg: throttle trades lateral hold for forward pull cleanly.
        let drift_angle = 25.0_f32.to_radians();
        let coast = force(packed, 0.0, drift_angle, 1.0);
        let mid_gas = force(packed, 0.40, drift_angle, 1.0);
        let full_gas = force(packed, 1.00, drift_angle, 1.0);
        assert!(mid_gas.x > coast.x && full_gas.x > mid_gas.x);
        assert!(coast.y.abs() > mid_gas.y.abs() && mid_gas.y.abs() > full_gas.y.abs());

        for tires in Tires::ALL.into_iter().filter(|tires| *tires != Tires::Snow) {
            assert_eq!(Surface::from_id(ICE, tires).stud_peak, 0.0);
        }
        assert_eq!(Surface::from_id(13, Tires::Snow).stud_peak, 0.0);
    }

    #[test]
    fn winter_studs_are_continuous_through_walking_speeds() {
        let packed = Surface::from_id(PACKED_SNOW, Tires::Snow);
        let locked = WheelRotation::new(0.0, true, 0.0, 5000.0);
        let force = |speed| {
            Patch {
                surface: packed,
                ..patch(vec2(speed, 0.04))
            }
            .solve(&mut Wheel::default(), &locked)
            .force
        };
        for speed in [0.5_f32, 1.0, 2.0] {
            let below = force(speed - 0.001);
            let above = force(speed + 0.001);
            assert!(below.distance(above) < 25.0, "{speed}: {below}, {above}");
        }
    }

    #[test]
    fn winter_studs_settle_to_the_same_slip_under_constant_drive_torque() {
        let patch = Patch {
            surface: Surface::from_id(PACKED_SNOW, Tires::Snow),
            ..patch(vec2(15.0, 0.0))
        };
        let drive_torque = 550.0;
        let settled = |initial_slip| {
            let mut wheel = Wheel {
                spin_rate: patch.speed.x * (1.0 + initial_slip) / patch.free_radius,
                relaxed_slip: vec2(initial_slip, 0.0),
                ..Wheel::default()
            };
            let mut result = TireForces::default();
            for _ in 0..360 {
                let rotation = WheelRotation::new(wheel.spin_rate, true, drive_torque, 0.0);
                result = patch.solve(&mut wheel, &rotation);
            }
            let reaction = result.force.x * patch.loaded_radius + result.rolling_torque;
            assert!((reaction - drive_torque).abs() < 1.0, "{reaction} N·m");
            result.slip_ratio
        };
        let from_below = settled(0.0);
        let from_above = settled(2.0);
        println!("Equilibrium slip: {from_below:.3} / {from_above:.3}");
        assert!(from_below > 0.01 && from_above < 0.5);
        assert!((from_below - from_above).abs() < 0.002);

        // Excessive torque spins the wheel without letting longitudinal force explode.
        let mut wheel = Wheel {
            spin_rate: patch.speed.x / patch.free_radius,
            ..Wheel::default()
        };
        let mut result = TireForces::default();
        for _ in 0..120 {
            let rotation = WheelRotation::new(wheel.spin_rate, true, 950.0, 0.0);
            result = patch.solve(&mut wheel, &rotation);
        }
        assert!(result.slip_ratio > 0.5 && result.force.x < patch.load);
    }

    #[test]
    fn winter_surfaces_distinguish_studs_ice_and_snow_resistance() {
        let on = |id| Surface::from_id(id, Tires::Snow);
        let ice = on(ICE);
        let packed = on(PACKED_SNOW);
        assert!(packed.grip > ice.grip);
        for id in [
            ICE,
            PACKED_SNOW,
            GRAINY_SNOW,
            SNOW_BANK,
            SNOW_FIELD,
            SNOW_SCRUB,
        ] {
            assert!(on(id).grip > Surface::from_id(id, Tires::DryGravel).grip);
            assert!(on(id).grip > Surface::from_id(id, Tires::DryTarmac).grip);
        }
        let across = |surface: Surface| {
            surface.loose_ground_force(Vec2::Y * 12.0, 12.0, tarmac_hard::REFERENCE_LOAD, 0.0)
        };
        assert_eq!(across(ice), 0.0);
        assert!(across(packed) < 0.0);
        assert!(across(on(SNOW_BANK)) < across(on(SNOW_FIELD)));
        assert!(across(on(SNOW_FIELD)) < across(on(GRAINY_SNOW)));
        assert!(across(on(GRAINY_SNOW)) < across(packed));

        // Loaded, moderate slides at the angles observed in the Sweden run.
        for degrees in [20.0_f32, 27.0, 34.0] {
            let angle = degrees.to_radians();
            let speed = Vec2::from_angle(angle) * 18.0;
            let force = |surface| {
                let spin = speed.x / tarmac_hard::RADIUS;
                let mut wheel = Wheel {
                    relaxed_slip: vec2(0.0, -angle),
                    spin_rate: spin,
                    ..Wheel::default()
                };
                Patch {
                    surface,
                    ..patch(speed)
                }
                .solve(&mut wheel, &WheelRotation::new(spin, true, 0.0, 0.0))
                .force
                .y
                .abs()
            };
            let packed_force = force(packed);
            let verge = force(on(SNOW_BANK));
            let grainy = force(on(GRAINY_SNOW));
            let ice_force = force(ice);
            let bare_ice = force(Surface::from_id(ICE, Tires::DryGravel));
            println!(
                "{degrees:.0}° : tassée {packed_force:.0} N, granuleuse {grainy:.0} N, bordure {verge:.0} N, glace cloutée {ice_force:.0} N, glace sans clous {bare_ice:.0} N"
            );
            assert!(
                ((0.80 * verge)..=(1.25 * verge)).contains(&grainy),
                "À {degrees}°, neige granuleuse {grainy:.0} N, bordure {verge:.0} N"
            );
            assert!(packed_force > grainy && grainy > ice_force);
            assert!(bare_ice < 0.45 * ice_force);
        }
    }

    #[test]
    fn braking_torque_locks_either_direction_and_release_spins_the_wheel_back_up() {
        for speed in [15.0, -15.0] {
            let mut wheel = Wheel {
                spin_rate: speed / tarmac_hard::RADIUS,
                ..Wheel::default()
            };
            let mut step = |brake| {
                let rotation = WheelRotation::new(wheel.spin_rate, true, 0.0, brake);
                patch(vec2(speed, 0.0)).solve(&mut wheel, &rotation)
            };
            for _ in 0..24 {
                step(1700.0);
            }
            let locked = step(1700.0);
            assert_eq!(locked.slip_ratio, -speed.signum());
            assert!(locked.force.x * speed < 0.0);
            for _ in 0..36 {
                step(0.0);
            }
            assert!(step(0.0).slip_ratio.abs() < 0.003);
        }
    }

    #[test]
    fn short_relaxation_uses_the_moving_tread_velocity_in_one_step() {
        for speed in [5.0, 25.0] {
            for surface in [
                Surface::from_id(ASPHALT, Tires::DryTarmac),
                Surface::from_id(13, Tires::DryGravel),
                Surface::from_id(PACKED_SNOW, Tires::Snow),
            ] {
                let spin = speed / tarmac_hard::RADIUS;
                let mut wheel = Wheel {
                    spin_rate: spin,
                    ..Wheel::default()
                };
                for lateral_speed in [speed * 0.04, 0.0] {
                    let prior_shear = wheel.lateral_shear_m;
                    Patch {
                        surface,
                        ..patch(vec2(speed, lateral_speed))
                    }
                    .solve(&mut wheel, &WheelRotation::new(spin, true, 0.0, 0.0));
                    let relative_speed = -lateral_speed - (wheel.lateral_shear_m - prior_shear) / STEP;
                    assert!((wheel.relaxed_slip.y - relative_speed.atan2(speed)).abs() < 1e-6);
                }
            }
        }
    }

    #[test]
    fn loose_ground_resists_a_wide_slide_even_with_locked_wheels() {
        let mut previous = [0.0; 3];
        for degrees in [25.0_f32, 40.0, 55.0, 75.0, 90.0] {
            let angle = degrees.to_radians();
            let speed = vec2(angle.cos().max(0.0), angle.sin()) * 20.0;
            let mut resistance = [0.0; 3];
            for (i, id) in [13, 46, 21].into_iter().enumerate() {
                let surface = Surface::from_id(id, Tires::DryGravel);
                let solve = |speed: Vec2, surface| {
                    let mut wheel = Wheel {
                        relaxed_slip: vec2(-speed.x.signum(), -speed.y.signum() * angle),
                        ..Wheel::default()
                    };
                    let rotation = WheelRotation::new(0.0, true, 0.0, 5000.0);
                    Patch {
                        surface,
                        ..patch(speed)
                    }
                    .solve(&mut wheel, &rotation)
                    .force
                };
                let base = solve(
                    speed,
                    Surface {
                        plowing: 0.0,
                        tread_shear: 0.0,
                        grass: false,
                        ..surface
                    },
                );
                let force = solve(speed, surface);
                assert_eq!(force.x, base.x);
                assert!(
                    force.y < 0.0 && -force.y > previous[i],
                    "{id} at {degrees}°: {force}"
                );
                assert!(solve(-speed, surface).abs_diff_eq(-force, 0.01));
                previous[i] = -force.y;
                // Compare the ground profiles independently of their tire grip gains.
                resistance[i] = base.y - force.y;
            }
            assert!(resistance[1] > resistance[0]);
            if degrees < 82.0 {
                assert!(resistance[2] < resistance[0]);
            } else {
                assert!(resistance[2] > 2.0 * resistance[1]);
            }
        }

        let grass = Surface::from_id(21, Tires::DryGravel);
        assert_eq!(grass.grip, 0.30);
        assert_eq!(
            grass.loose_ground_force(vec2(0.0, 0.4), 0.4, 3000.0, 0.0),
            0.0
        );
        assert_eq!(
            grass.loose_ground_force(vec2(20.0, 0.0), 20.0, 3000.0, 0.0),
            0.0
        );
        assert_eq!(
            grass.loose_ground_force(vec2(0.0, 20.0), 20.0, 0.0, 0.0),
            0.0
        );
    }

    #[test]
    fn mixed_ground_interpolates_ordinary_plowing() {
        let speed = vec2(0.0, 20.0);
        let resistance = |id| {
            // Compare the underlying plowing without the separate grass sidewall effect.
            let surface = Surface {
                grass: false,
                ..Surface::from_id(id, Tires::DryGravel)
            };
            -surface.loose_ground_force(speed, 20.0, 5000.0, 0.0)
        };
        let expected = (resistance(46) + resistance(21)) * 0.5;
        for id in [38, 48] {
            assert!((resistance(id) - expected).abs() < 0.01);
        }
    }

    #[test]
    fn spinning_tread_reduces_broadside_resistance_on_gravel_and_dirt() {
        for id in [13, 19, 26, 46, 47, 48, 50] {
            let surface = Surface::from_id(id, Tires::DryGravel);
            for direction in [-1.0, 1.0] {
                let speed = vec2(0.0, direction * 12.0);
                let solve = |spin, torque, brake| {
                    let mut wheel = Wheel {
                        spin_rate: spin,
                        ..Wheel::default()
                    };
                    let rotation = WheelRotation::new(spin, true, torque, brake);
                    Patch {
                        surface,
                        load: 6000.0,
                        ..patch(speed)
                    }
                    .solve(&mut wheel, &rotation)
                    .force
                    .y
                };
                let locked = solve(0.0, 0.0, 5000.0);
                assert_eq!(solve(0.0, 700.0, 5000.0), locked);
                for spin in [-40.0, 40.0] {
                    let spinning = solve(spin, 0.0, 0.0);
                    assert!(
                        spinning * direction < 0.0 && spinning.abs() < 0.68 * locked.abs(),
                        "{id}: {locked} / {spinning}"
                    );
                }
            }
            let speed = vec2(4.0, 12.0);
            let ground_force = |tread_speed| {
                surface.loose_ground_force(speed, speed.length(), 6000.0, tread_speed)
            };
            assert_eq!(ground_force(0.0), ground_force(speed.x));
        }
    }

    #[test]
    fn overloaded_loose_surfaces_gain_less_grip_than_the_original_contact() {
        let nominal = tarmac_hard::REFERENCE_LOAD;
        let speed = vec2(9.0, 18.0);
        let force = |surface, load| {
            let mut wheel = Wheel::default();
            let rotation = WheelRotation::new(0.0, true, 0.0, 5000.0);
            Patch {
                surface,
                load,
                ..patch(speed)
            }
            .solve(&mut wheel, &rotation)
            .force
            .abs()
        };
        for id in [13, 19, 21, 22, 26, 32, 38, 46, 47, 48, 50] {
            let surface = Surface::from_id(id, Tires::DryGravel);
            let reference = Surface {
                soil_yield: 0.0,
                ..surface
            };
            assert_eq!(force(surface, nominal), force(reference, nominal));
            let loaded = force(surface, 3.0 * nominal);
            let original = force(reference, 3.0 * nominal);
            assert!(
                loaded.cmpgt(force(surface, nominal)).all(),
                "{id}: {loaded}"
            );
            assert!(
                loaded.cmplt(0.9 * original).all(),
                "{id}: {loaded} / {original}"
            );
        }
        let hard_ground = Surface::from_id(0, Tires::DryTarmac);
        assert_eq!(hard_ground.load_efficiency(3.0 * nominal, nominal), 1.0);
    }

    #[test]
    fn wider_tread_increases_lateral_grip_and_stiffness() {
        let eval = |width: f32, lateral_speed: f32| {
            let mut wheel = Wheel {
                spin_rate: 20.0 / tarmac_hard::RADIUS,
                ..Wheel::default()
            };
            let rotation = WheelRotation::new(wheel.spin_rate, false, 0.0, 0.0);
            let patch = Patch {
                surface: Surface::from_id(ASPHALT, Tires::DryTarmac),
                speed: vec2(20.0, lateral_speed),
                chassis_response: Vec2::ZERO,
                load: tarmac_hard::REFERENCE_LOAD,
                reference_load: tarmac_hard::REFERENCE_LOAD,
                free_radius: tarmac_hard::RADIUS,
                loaded_radius: tarmac_hard::RADIUS - 0.01,
                camber: 0.0,
                tread_width_m: width,
            };
            let mut out = TireForces::default();
            for _ in 0..30 {
                out = patch.solve(&mut wheel, &rotation);
            }
            out.force.y.abs()
        };
        let ref_low = eval(REFERENCE_TIRE_WIDTH, 0.5);
        let wide_low = eval(0.325, 0.5);
        let ref_peak = eval(REFERENCE_TIRE_WIDTH, 4.0);
        let wide_peak = eval(0.325, 4.0);
        assert!(wide_low > ref_low * 1.05, "stiffness: {ref_low} -> {wide_low}");
        assert!(wide_peak > ref_peak * 1.04, "peak: {ref_peak} -> {wide_peak}");
    }

    #[test]
    fn soil_and_shoulder_surfaces_stay_below_gravel_and_asphalt_grip() {
        let asphalt_dry_tarmac = Surface::from_id(ASPHALT, Tires::DryTarmac).grip;
        let asphalt = Surface::from_id(ASPHALT, Tires::DryGravel).grip;
        let gravel = Surface::from_id(13, Tires::DryGravel).grip;
        assert_eq!(asphalt_dry_tarmac, 1.0);
        assert!(asphalt < 1.0 && asphalt > gravel);
        assert_eq!(gravel, 0.68);
        assert_eq!(Surface::from_id(19, Tires::DryGravel).grip, gravel);
        for id in [26, 46, 47, 50] {
            let soil = Surface::from_id(id, Tires::DryGravel).grip;
            assert!((soil - 0.56).abs() < 1e-6, "surface {id}: {soil}");
            assert!(soil < gravel && gravel < asphalt);
        }
        assert_eq!(
            Surface::from_id(38, Tires::DryGravel).grip,
            Surface::from_id(48, Tires::DryGravel).grip
        );
        for id in [21, 22, 32] {
            let grass = Surface::from_id(id, Tires::DryGravel).grip;
            assert!((grass - 0.30).abs() < 1e-6, "grass {id}: {grass}");
        }
    }

    #[test]
    fn wetness_reduces_grip_more_on_asphalt_and_favors_wet_tires() {
        let dry_slick = Surface::from_id_wet(ASPHALT, Tires::DryTarmac, 0.0);
        let wet_slick_mid = Surface::from_id_wet(ASPHALT, Tires::DryTarmac, 0.64);
        let wet_slick_full = Surface::from_id_wet(ASPHALT, Tires::DryTarmac, 1.0);
        assert!(dry_slick.grip > wet_slick_mid.grip && wet_slick_mid.grip > wet_slick_full.grip);
        assert!(dry_slick.dry_asphalt_curve);
        assert!(!wet_slick_mid.dry_asphalt_curve);
        assert!(!wet_slick_full.dry_asphalt_curve);

        let dry_rain = Surface::from_id_wet(ASPHALT, Tires::WetTarmac, 0.0);
        let wet_rain_full = Surface::from_id_wet(ASPHALT, Tires::WetTarmac, 1.0);
        assert!(dry_slick.grip > dry_rain.grip, "dry tarmac should beat wet tarmac when dry");
        assert!(
            wet_rain_full.grip > wet_slick_full.grip,
            "wet tarmac ({}) should beat dry tarmac ({}) in full rain",
            wet_rain_full.grip,
            wet_slick_full.grip
        );

        let slick_drop = 1.0 - wet_slick_full.grip / dry_slick.grip;
        let rain_drop = 1.0 - wet_rain_full.grip / dry_rain.grip;
        assert!(slick_drop > rain_drop * 2.5, "slick_drop={slick_drop}, rain_drop={rain_drop}");

        // Wet gravel drops much less than wet asphalt for its nominal tire.
        let gravel_dry = Surface::from_id_wet(GRAVEL_ROAD_A, Tires::DryGravel, 0.0).grip;
        let gravel_wet = Surface::from_id_wet(GRAVEL_ROAD_A, Tires::DryGravel, 1.0).grip;
        let gravel_drop = 1.0 - gravel_wet / gravel_dry;
        assert!(gravel_drop > 0.0 && gravel_drop < slick_drop * 0.5);
    }

    #[test]
    fn mud_and_water_surfaces_have_reduced_grip_and_speed_dependent_drag() {
        use crate::drive::terrain::{DEEP_WATER, MUD, SHALLOW_WATER};

        for kind in [SurfaceKind::Mud, SurfaceKind::ShallowWater, SurfaceKind::DeepWater] {
            let props = surface_properties(kind);
            assert!(props.base_grip < 0.6, "{kind:?}: base_grip={}", props.base_grip);
            assert!(props.linear_drag > 0.0 || props.quad_drag > 0.0, "{kind:?} should have drag");
        }

        let mud_dry = Surface::from_id(MUD, Tires::DryMud);
        let mud_wet = Surface::from_id(MUD, Tires::WetMud);
        let mud_slick = Surface::from_id(MUD, Tires::DryTarmac);
        assert!(mud_wet.grip > mud_dry.grip && mud_dry.grip > mud_slick.grip);

        let shallow_slick = Surface::from_id(SHALLOW_WATER, Tires::DryTarmac);
        let shallow_wet = Surface::from_id(SHALLOW_WATER, Tires::WetTarmac);
        assert!(shallow_wet.grip > shallow_slick.grip);

        let deep_wet = Surface::from_id(DEEP_WATER, Tires::WetTarmac);
        assert!(deep_wet.grip < shallow_wet.grip);

        // Speed-dependent hydrodynamic/viscous drag hierarchy.
        let load = tarmac_hard::REFERENCE_LOAD;
        let drag_at = |surface: Surface, speed: f32, normal_load: f32| {
            -surface
                .fluid_drag_force(
                    vec2(speed, 0.0),
                    speed,
                    normal_load,
                    tarmac_hard::REFERENCE_LOAD,
                    1.0,
                )
                .x
        };
        let deep_slow = drag_at(deep_wet, 8.0, load);
        let deep_fast = drag_at(deep_wet, 20.0, load);
        let shallow_fast = drag_at(shallow_wet, 20.0, load);
        let mud_fast = drag_at(mud_wet, 20.0, load);
        assert!(deep_slow > 0.0 && deep_fast > deep_slow * 2.0);
        assert!(deep_fast > shallow_fast && shallow_fast > mud_fast && mud_fast > 0.0);
        assert!(mud_fast < 250.0, "mud drag at 20 m/s should stay drivable, got {mud_fast}");
        assert_eq!(drag_at(deep_wet, 20.0, 0.0), 0.0);
        assert_eq!(drag_at(Surface::from_id(ASPHALT, Tires::DryTarmac), 20.0, load), 0.0);

        // Drag is actually applied in Patch::solve.
        let speed = vec2(18.0, 0.0);
        let spin = speed.x / tarmac_hard::RADIUS;
        let no_drag_surface = Surface {
            linear_drag: 0.0,
            quad_drag: 0.0,
            ..deep_wet
        };
        let solve = |surface| {
            let mut wheel = Wheel {
                spin_rate: spin,
                ..Wheel::default()
            };
            Patch {
                surface,
                ..patch(speed)
            }
            .solve(&mut wheel, &WheelRotation::with_inertia(spin, f32::INFINITY, 0.0, 0.0))
            .force
            .x
        };
        let fx_with_drag = solve(deep_wet);
        let fx_without_drag = solve(no_drag_surface);
        assert!(fx_with_drag < fx_without_drag - 100.0, "{fx_with_drag} vs {fx_without_drag}");
    }

    #[test]
    fn off_road_and_snow_tires_are_penalized_on_dry_asphalt() {
        let dry_tarmac = Surface::from_id(ASPHALT, Tires::DryTarmac).grip;
        let wet_tarmac = Surface::from_id(ASPHALT, Tires::WetTarmac).grip;
        let dry_gravel = Surface::from_id(ASPHALT, Tires::DryGravel).grip;
        let dry_mud = Surface::from_id(ASPHALT, Tires::DryMud).grip;
        let snow = Surface::from_id(ASPHALT, Tires::Snow).grip;
        assert!(dry_tarmac > wet_tarmac);
        assert!(wet_tarmac > dry_gravel);
        assert!(dry_gravel > dry_mud);
        assert!(dry_mud > snow);
        assert!(snow <= 0.65 * dry_tarmac);

        // Verify actual peak lateral force reflects the penalty on dry asphalt.
        let lateral_force = |tires| {
            let speed = vec2(20.0, 4.0);
            let spin = speed.x / tarmac_hard::RADIUS;
            let mut wheel = Wheel {
                spin_rate: spin,
                ..Wheel::default()
            };
            let p = Patch {
                surface: Surface::from_id(ASPHALT, tires),
                ..patch(speed)
            };
            let rot = WheelRotation::new(spin, true, 0.0, 0.0);
            let mut out = TireForces::default();
            for _ in 0..30 {
                out = p.solve(&mut wheel, &rot);
            }
            out.force.y.abs()
        };
        let lat_tarmac = lateral_force(Tires::DryTarmac);
        let lat_gravel = lateral_force(Tires::DryGravel);
        let lat_mud = lateral_force(Tires::DryMud);
        let lat_snow = lateral_force(Tires::Snow);
        assert!(
            lat_tarmac > lat_gravel && lat_gravel > lat_mud && lat_mud > lat_snow,
            "tarmac={lat_tarmac:.0} gravel={lat_gravel:.0} mud={lat_mud:.0} snow={lat_snow:.0}"
        );

        // Nominal surfaces keep their respective best tires.
        assert!(
            Surface::from_id(GRAVEL_ROAD_A, Tires::DryGravel).grip
                > Surface::from_id(GRAVEL_ROAD_A, Tires::DryTarmac).grip
        );
        assert!(
            Surface::from_id(PACKED_SNOW, Tires::Snow).grip
                > Surface::from_id(PACKED_SNOW, Tires::DryTarmac).grip
        );
    }

    #[test]
    fn surface_table_decouples_surface_kinds_from_finland_ids() {
        for (id, expected_kind) in [
            (ASPHALT, SurfaceKind::Asphalt),
            (GRAVEL_ROAD_A, SurfaceKind::Gravel),
            (GRAVEL_ROAD_B, SurfaceKind::Gravel),
            (SOIL_SHOULDER_A, SurfaceKind::Soil),
            (SOIL_GRASS_EDGE_A, SurfaceKind::SoilGrassEdge),
            (GRASS_VERGE_A, SurfaceKind::Grass),
            (PACKED_SNOW, SurfaceKind::PackedSnow),
            (GRAINY_SNOW, SurfaceKind::GrainySnow),
            (ICE, SurfaceKind::Ice),
            (SNOW_BANK, SurfaceKind::SnowBank),
            (SNOW_FIELD, SurfaceKind::SnowField),
            (SNOW_SCRUB, SurfaceKind::SnowScrub),
            (ROCK, SurfaceKind::Rock),
        ] {
            assert_eq!(surface_kind_from_id(id), expected_kind);
            let from_id = Surface::from_id(id, Tires::Snow);
            let from_kind = Surface::from_kind(expected_kind, Tires::Snow);
            assert!((from_id.grip - from_kind.grip).abs() < 1e-6);
            assert!((from_id.plowing - from_kind.plowing).abs() < 1e-6);
            assert!((from_id.stud_peak - from_kind.stud_peak).abs() < 1e-6);
        }
    }

    #[test]
    fn warm_start_bisection_matches_cold_start_within_half_newton() {
        let mut p = patch(vec2(18.0, 3.5));
        p.surface = Surface::from_id(ASPHALT, Tires::DryTarmac);
        p.load = 3800.0;
        let rotation = WheelRotation::new(18.0 / 0.31, true, 420.0, 0.0);
        let footprint = Footprint::default();

        // Warm up a wheel over 5 consecutive steps so `last_tire_force` is populated.
        let mut warm_wheel = Wheel {
            spin_rate: 18.0 / 0.31,
            ..Wheel::default()
        };
        let mut warm_forces = TireForces::default();
        for _ in 0..5 {
            warm_forces = p.solve_footprint(&mut warm_wheel, &rotation, &footprint, Tires::DryTarmac);
        }
        assert!(warm_wheel.last_tire_force.length() > 100.0);

        // Compare one more warm-started step against an identical cold-started step.
        let mut cold_wheel = warm_wheel;
        cold_wheel.last_tire_force = Vec2::ZERO;
        let warm_next = p.solve_footprint(&mut warm_wheel, &rotation, &footprint, Tires::DryTarmac);
        let cold_next = p.solve_footprint(&mut cold_wheel, &rotation, &footprint, Tires::DryTarmac);
        let diff = (warm_next.force - cold_next.force).length();
        assert!(
            diff < 0.5,
            "warm-start diverged from cold-start by {diff:.4} N (warm={}, cold={})",
            warm_next.force,
            cold_next.force
        );
        assert!(warm_forces.force.length() > 100.0);
    }

    #[test]
    fn surface_rolling_torque_follows_rally_surface_hierarchy() {
        use crate::drive::terrain::{DEEP_WATER, MUD, SHALLOW_WATER};

        let speed = 20.0;
        let spin = speed / tarmac_hard::RADIUS;
        let rr = |kind: SurfaceKind, tires: Tires| {
            let mut wheel = Wheel {
                spin_rate: spin,
                ..Wheel::default()
            };
            Patch {
                surface: Surface::from_kind(kind, tires),
                ..patch(vec2(speed, 0.0))
            }
            .solve(&mut wheel, &WheelRotation::new(spin, true, 0.0, 0.0))
            .rolling_torque
        };

        let ice = rr(SurfaceKind::Ice, Tires::Snow);
        let asphalt = rr(SurfaceKind::Asphalt, Tires::DryTarmac);
        let road = rr(SurfaceKind::Road, Tires::DryTarmac);
        let rock = rr(SurfaceKind::Rock, Tires::DryGravel);
        let gravel = rr(SurfaceKind::Gravel, Tires::DryGravel);
        let soil = rr(SurfaceKind::Soil, Tires::DryGravel);
        let soil_grass = rr(SurfaceKind::SoilGrassEdge, Tires::DryGravel);
        let grass = rr(SurfaceKind::Grass, Tires::DryGravel);

        assert!(ice < asphalt, "ice={ice:.3} asphalt={asphalt:.3}");
        assert!((asphalt - road).abs() < 1e-4, "asphalt={asphalt:.3} road={road:.3}");
        assert!(road < rock, "road={road:.3} rock={rock:.3}");
        assert!(rock < gravel, "rock={rock:.3} gravel={gravel:.3}");
        assert!(gravel < soil, "gravel={gravel:.3} soil={soil:.3}");
        assert!(soil < soil_grass, "soil={soil:.3} soil_grass={soil_grass:.3}");
        assert!(soil_grass < grass, "soil_grass={soil_grass:.3} grass={grass:.3}");

        let packed = rr(SurfaceKind::PackedSnow, Tires::Snow);
        let grainy = rr(SurfaceKind::GrainySnow, Tires::Snow);
        let field = rr(SurfaceKind::SnowField, Tires::Snow);
        let scrub = rr(SurfaceKind::SnowScrub, Tires::Snow);
        let bank = rr(SurfaceKind::SnowBank, Tires::Snow);

        assert!(asphalt < packed, "asphalt={asphalt:.3} packed={packed:.3}");
        assert!(packed < grainy, "packed={packed:.3} grainy={grainy:.3}");
        assert!(grainy < field, "grainy={grainy:.3} field={field:.3}");
        assert!(field < scrub, "field={field:.3} scrub={scrub:.3}");
        assert!(scrub < bank, "scrub={scrub:.3} bank={bank:.3}");

        let mud = rr(SurfaceKind::Mud, Tires::DryMud);
        let shallow = rr(SurfaceKind::ShallowWater, Tires::WetTarmac);
        let deep = rr(SurfaceKind::DeepWater, Tires::WetTarmac);
        assert!(mud > asphalt, "mud={mud:.3} asphalt={asphalt:.3}");
        assert!(deep > shallow && shallow > asphalt, "deep={deep:.3} shallow={shallow:.3} asphalt={asphalt:.3}");

        let gravel_ratio = gravel / asphalt;
        let bank_ratio = bank / asphalt;
        assert!(
            (2.2..=2.8).contains(&gravel_ratio),
            "gravel/asphalt ratio={gravel_ratio:.3}"
        );
        assert!(
            (5.0..=8.0).contains(&bank_ratio),
            "snowbank/asphalt ratio={bank_ratio:.3}"
        );

        // Sanity check IDs match SurfaceKind lookup for mud/water.
        assert!((rr(surface_kind_from_id(MUD), Tires::DryMud) - mud).abs() < 1e-4);
        assert!((rr(surface_kind_from_id(SHALLOW_WATER), Tires::WetTarmac) - shallow).abs() < 1e-4);
        assert!((rr(surface_kind_from_id(DEEP_WATER), Tires::WetTarmac) - deep).abs() < 1e-4);
    }

    #[test]
    fn blended_footprint_weights_rolling_torque_proportionally() {
        let speed = 20.0;
        let spin = speed / tarmac_hard::RADIUS;
        let rotation = WheelRotation::new(spin, true, 0.0, 0.0);
        let solve_mix = |a: u16, wa: f32, b: u16, wb: f32, tires: Tires| {
            let mut footprint = Footprint {
                length_m: 0.15,
                ..Footprint::default()
            };
            footprint.surfaces.add(a, wa);
            if wb > 0.0 {
                footprint.surfaces.add(b, wb);
            }
            let mut wheel = Wheel {
                spin_rate: spin,
                ..Wheel::default()
            };
            Patch {
                surface: Surface::from_id(a, tires),
                ..patch(vec2(speed, 0.0))
            }
            .solve_footprint_wet(&mut wheel, &rotation, &footprint, tires, 0.0)
            .rolling_torque
        };

        let asphalt = solve_mix(ASPHALT, 1.0, GRAVEL_ROAD_A, 0.0, Tires::DryGravel);
        let gravel = solve_mix(GRAVEL_ROAD_A, 1.0, ASPHALT, 0.0, Tires::DryGravel);
        let half_mix = solve_mix(ASPHALT, 0.5, GRAVEL_ROAD_A, 0.5, Tires::DryGravel);
        assert!(
            (half_mix - (0.5 * asphalt + 0.5 * gravel)).abs() < 1e-3,
            "half_mix={half_mix:.4}, expected={:.4}",
            0.5 * asphalt + 0.5 * gravel
        );

        let packed = solve_mix(PACKED_SNOW, 1.0, SNOW_BANK, 0.0, Tires::Snow);
        let bank = solve_mix(SNOW_BANK, 1.0, PACKED_SNOW, 0.0, Tires::Snow);
        let snow_mix = solve_mix(PACKED_SNOW, 0.25, SNOW_BANK, 0.75, Tires::Snow);
        assert!(
            (snow_mix - (0.25 * packed + 0.75 * bank)).abs() < 1e-3,
            "snow_mix={snow_mix:.4}, expected={:.4}",
            0.25 * packed + 0.75 * bank
        );
    }

    #[test]
    fn solve_footprint_wet_preserves_scaled_grip_single_and_multi_surface() {
        let speed = 20.0;
        let spin = speed / tarmac_hard::RADIUS;
        let rotation = WheelRotation::new(spin, true, 0.0, 0.0);
        let damage_scale = 0.5;

        // Single-surface footprint (length_m > 0.0)
        let mut single_fp = Footprint {
            length_m: 0.15,
            ..Footprint::default()
        };
        single_fp.surfaces.add(ASPHALT, 1.0);

        let intact_single = Patch {
            surface: Surface::from_id_wet(ASPHALT, Tires::DryTarmac, 0.0),
            ..patch(vec2(speed, 2.0))
        }
        .solve_footprint_wet(&mut Wheel::default(), &rotation, &single_fp, Tires::DryTarmac, 0.0);

        let damaged_surface = Surface::from_id_wet(ASPHALT, Tires::DryTarmac, 0.0)
            .scaled_grip(damage_scale);
        let damaged_direct = Patch {
            surface: damaged_surface,
            ..patch(vec2(speed, 2.0))
        }
        .solve(&mut Wheel::default(), &rotation);

        let damaged_single_fp = Patch {
            surface: damaged_surface,
            ..patch(vec2(speed, 2.0))
        }
        .solve_footprint_wet(&mut Wheel::default(), &rotation, &single_fp, Tires::DryTarmac, 0.0);

        assert!(
            (damaged_single_fp.force - damaged_direct.force).length() < 1e-3,
            "single fp={:?} vs direct={:?}",
            damaged_single_fp.force,
            damaged_direct.force
        );
        assert!(
            damaged_single_fp.force.y.abs() < intact_single.force.y.abs() * 0.75,
            "damaged single fp should lose grip: damaged={:?}, intact={:?}",
            damaged_single_fp.force,
            intact_single.force
        );

        // Multi-surface footprint (ice + packed snow with studs)
        let mut multi_fp = Footprint {
            length_m: 0.15,
            ..Footprint::default()
        };
        multi_fp.surfaces.add(ICE, 0.5);
        multi_fp.surfaces.add(PACKED_SNOW, 0.5);

        let intact_multi = Patch {
            surface: Surface::from_id_wet(ICE, Tires::Snow, 0.0),
            ..patch(vec2(speed, 2.5))
        }
        .solve_footprint_wet(&mut Wheel::default(), &rotation, &multi_fp, Tires::Snow, 0.0);

        let damaged_multi = Patch {
            surface: Surface::from_id_wet(ICE, Tires::Snow, 0.0).scaled_grip(damage_scale),
            ..patch(vec2(speed, 2.5))
        }
        .solve_footprint_wet(&mut Wheel::default(), &rotation, &multi_fp, Tires::Snow, 0.0);

        assert!(
            damaged_multi.force.y.abs() < intact_multi.force.y.abs() * 0.65,
            "damaged multi fp should lose grip (including studs): damaged={:?}, intact={:?}",
            damaged_multi.force,
            intact_multi.force
        );
    }

    #[test]
    fn reference_load_scales_fluid_drag_and_load_efficiency() {
        let wrc_ref = tarmac_hard::REFERENCE_LOAD;
        let mini_ref = wrc_ref * (690.0 / 1230.0);

        // At proportional loads (same load / reference_load ratio), load_efficiency matches.
        let mud = Surface::from_kind(SurfaceKind::Mud, Tires::DryMud);
        let eff_wrc = mud.load_efficiency(2.0 * wrc_ref, wrc_ref);
        let eff_mini = mud.load_efficiency(2.0 * mini_ref, mini_ref);
        assert!((eff_wrc - eff_mini).abs() < 1e-6);

        // Fluid drag scales with sqrt(load / reference_load), so equal relative load yields equal drag.
        let vel = vec2(15.0, 0.0);
        let drag_wrc = mud.fluid_drag_force(vel, 15.0, wrc_ref, wrc_ref, 1.0);
        let drag_mini = mud.fluid_drag_force(vel, 15.0, mini_ref, mini_ref, 1.0);
        assert!((drag_wrc - drag_mini).length() < 1e-4);

        // Same absolute load on a lighter car's reference_load yields more mud drag (up to clamp).
        let drag_heavy_on_mini = mud.fluid_drag_force(vel, 15.0, wrc_ref, mini_ref, 1.0);
        assert!(drag_heavy_on_mini.length() > drag_wrc.length());
    }
}
