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
const LOOSE_GROUND_YIELD_LOAD: f32 = 1.55 * tarmac_hard::REFERENCE_LOAD;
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
    Gravel,
    Soil,
    SoilGrassEdge,
    Grass,
    Winter,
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
            tread_group: TreadGroup::Neutral,
            plowing: 0.0,
            soil_yield: 0.0,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: true,
            stud_peak: 0.0,
        },
        SurfaceKind::Road
        | SurfaceKind::Mud
        | SurfaceKind::ShallowWater
        | SurfaceKind::DeepWater => SurfaceProperties {
            base_grip: 1.0,
            tread_group: TreadGroup::Neutral,
            plowing: 0.0,
            soil_yield: 0.0,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.0,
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
        },
    }
}

#[derive(Clone, Copy)]
pub(super) struct Surface {
    grip: f32,
    plowing: f32,
    tread_shear: f32,
    grass: bool,
    soil_yield: f32,
    stud_peak: f32,
    dry_asphalt_curve: bool,
}

impl Surface {
    pub fn from_id(id: u16, tires: Tires) -> Self {
        Self::from_kind(surface_kind_from_id(id), tires)
    }

    pub fn from_kind(kind: SurfaceKind, tires: Tires) -> Self {
        let props = surface_properties(kind);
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
        let winter_grip = match tires {
            Tires::Snow => SNOW_BASE_TREAD_GRIP,
            Tires::DryTarmac | Tires::WetTarmac => 0.48,
            _ => 0.64,
        };
        let tread = match props.tread_group {
            TreadGroup::Neutral => 1.0,
            TreadGroup::Gravel => gravel,
            TreadGroup::Soil => soil,
            TreadGroup::SoilGrassEdge => (soil + grass) * 0.5,
            TreadGroup::Grass => grass * 0.5,
            TreadGroup::Winter => winter_grip,
        };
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
            grip: props.base_grip * tread,
            dry_asphalt_curve: props.dry_asphalt_eligible && tires == Tires::DryTarmac,
            plowing: props.plowing,
            tread_shear,
            grass: props.is_grass,
            soil_yield: 1.65 * props.soil_yield,
            stud_peak: if tires == Tires::Snow {
                props.stud_peak
            } else {
                0.0
            },
        }
    }

    pub fn scaled_grip(mut self, scale: f32) -> Self {
        self.grip *= scale;
        self.stud_peak *= scale;
        self
    }

    fn load_efficiency(self, load: f32) -> f32 {
        // Extra normal load above the yield threshold progressively moves the
        // loose material instead of contributing proportionally to grip. The
        // curve joins the original response with a continuous slope.
        let overload = (load / LOOSE_GROUND_YIELD_LOAD - 1.0).max(0.0);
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
}

#[derive(Clone, Copy)]
pub(super) struct Patch {
    pub surface: Surface,
    pub speed: Vec2,
    pub chassis_response: Vec2,
    pub load: f32,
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

    pub fn solve_footprint(
        mut self,
        wheel: &mut Wheel,
        rotation: &WheelRotation,
        footprint: &Footprint,
        tires: Tires,
    ) -> TireForces {
        if footprint.length_m == 0.0 {
            return self.solve(wheel, rotation);
        }
        let shares = footprint.surfaces.as_slice();
        if let [(id, _)] = shares {
            self.surface = Surface::from_id(*id, tires);
        }
        if shares.len() <= 1 {
            return self.solve(wheel, rotation);
        }
        let mut surfaces = [(self.surface, 0.0); MAX_SURFACES];
        for (surface, &(id, weight)) in surfaces.iter_mut().zip(shares) {
            *surface = (Surface::from_id(id, tires), weight);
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
        let base_contact = Contact {
            load: self.load,
            speed,
            camber: self.camber,
            friction: 0.0,
            pressure_ratio: pressure / tarmac_hard::IDEAL_PRESSURE - 1.0,
            patch_length,
            lateral_stiffness_scale: TREAD_LATERAL_STIFFNESS_SCALE * width_stiffness,
            // At the fixed optimal temperature neither thermal defect develops.
            grain: 0.0,
            blister: 0.0,
        };
        let mut components = [MaterialContact {
            contact: base_contact,
            surface: self.surface,
            share: 0.0,
            capacity: Vec2::ZERO,
            stud_capacity: Vec2::ZERO,
            load_efficiency: 0.0,
        }; MAX_SURFACES];
        let grip_multiplier =
            tarmac_hard::grip_multiplier(pressure, tarmac_hard::IDEAL_TEMPERATURE);
        for (component, &(surface, share)) in components.iter_mut().zip(surfaces) {
            let load_efficiency = surface.load_efficiency(self.load);
            // The brush already models load sensitivity. Loose ground applies
            // the full additional reduction to its soil reaction.
            let friction = surface.grip * load_efficiency.sqrt() * grip_multiplier * width_grip;
            let stud_capacity = if surface.stud_peak > 0.0 && self.load > 0.0 {
                let stud_load = tarmac_hard::REFERENCE_LOAD
                    * (self.load / tarmac_hard::REFERENCE_LOAD).powf(STUD_LOAD_EXPONENT)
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
                capacity: tarmac_hard::load_grip(self.load, surface.dry_asphalt_curve) * friction,
                stud_capacity,
                load_efficiency,
            };
        }
        let components = &components[..surfaces.len()];

        let relaxed = wheel.relaxed_slip;
        // V10 blends the relaxation length with load and the previous step's
        // normalized slip.
        let length_at_limit = 2.0 * (0.7 + 0.3 * self.load / tarmac_hard::REFERENCE_LOAD);
        let blend = wheel.normalized_slip.clamp(0.0, 1.0);
        let length = TREAD_RELAXATION_LENGTH * (length_at_limit + blend * (1.0 - length_at_limit));
        let response = (speed * STEP / length).min(1.0);
        let rolling = tarmac_hard::ROLLING_RESISTANCE;
        let rr_pressure = tarmac_hard::rolling_pressure_gain(pressure);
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
            0.001
                * self.load
                * self.free_radius
                * (rolling.x + rolling.y * tread.powi(2))
                * rr_pressure
                * (1.0 + 0.001 * rolling.z * rr_pressure * slip * rolling_slip_scale)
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
            while (at(far, y).force.x - far) * initial > 0.0 {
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
                while (at(x, far).force.y - far) * y > 0.0 {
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
            force: vec2(x, lateral_force),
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
        assert_eq!(hard_ground.load_efficiency(3.0 * nominal), 1.0);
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
        let asphalt = Surface::from_id(ASPHALT, Tires::DryGravel).grip;
        let gravel = Surface::from_id(13, Tires::DryGravel).grip;
        assert_eq!(asphalt, 1.0);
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
}
