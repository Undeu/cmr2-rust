use super::{Tires, tarmac_hard::CompoundParams, terrain::SurfaceKind};

pub(super) const BASE_LATERAL_STIFFNESS_SCALE: f32 = 1.25;
pub(super) const BASE_LATERAL_SHEAR_RATE: f32 = 450_000.0;
const SOIL_PLOWING: f32 = 0.80;
const GRASS_PLOWING: f32 = 0.52;
const SOIL_YIELD: f32 = 0.46;
const GRASS_YIELD: f32 = 0.52;
const SNOW_BASE_TREAD_GRIP: f32 = 0.95;

/// Semantic domain describing how rubber, tread blocks, water, and studs interact
/// with a terrain surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum SurfaceDomain {
    Hard,
    Gravel,
    Soil,
    SoilGrassEdge,
    Grass,
    Mud,
    Water,
    Winter,
}

/// Intrinsic physical specification of each selectable tire compound/tread.
///
/// This is the single source of truth shared by the vertical carcass (`tarmac_hard::Carcass`),
/// distributed contact patch (`footprint::Profile`), SCTM/plowing/hydroplaning solver
/// (`tire::Surface`), and texture macro/micro detail coupling (`surface_detail`).
#[derive(Clone, Copy, Debug)]
pub(super) struct TireSpec {
    pub label: &'static str,
    // Geometry & vertical carcass
    pub tread_width_m: f32,
    pub crown_drop_m: f32,
    pub rubber_fraction: f32,
    pub vertical_rate_scale: f32,
    pub vertical_damping_scale: f32,
    // Chemical / domain affinities (relative to validated rally anchors)
    pub hard_dry_grip: f32,
    pub gravel_affinity: f32,
    pub soil_affinity: f32,
    pub grass_affinity: f32,
    pub mud_affinity: f32,
    pub cold_rubber_factor: f32,
    // Wet / drainage / mechanical tread properties
    pub wet_adhesion: f32,
    pub water_evacuation: f32,
    pub knob_bite: f32,
    pub plowing_scale: f32,
    pub knob_squirm: f32,
    pub tread_stiffness_scale: f32,
    pub lateral_shear_rate: f32,
    pub camber_efficiency: f32,
    pub hard_rolling_drag: f32,
    pub stud_effectiveness: f32,
}

/// Intrinsic physical specification of each semantic terrain surface.
#[derive(Clone, Copy, Debug)]
pub(super) struct SurfaceSpec {
    pub label: &'static str,
    pub base_grip: f32,
    pub domain: SurfaceDomain,
    pub hardness: f32,
    pub wet_film: f32,
    pub hydroplane_film: f32,
    pub standing_water: f32,
    pub plowing: f32,
    pub soil_yield: f32,
    pub is_grass: bool,
    pub is_winter_snow: bool,
    pub dry_asphalt_eligible: bool,
    pub stud_peak: f32,
    pub linear_drag: f32,
    pub quad_drag: f32,
    pub rolling_resistance_scale: f32,
}

/// Resolved physical interaction for a `(SurfaceKind, Tires, wetness)` tuple,
/// before dynamic speed-dependent hydroplaning and texture modulation.
#[derive(Clone, Copy, Debug)]
pub(super) struct TireSurfaceInteraction {
    pub grip: f32,
    pub compound: CompoundParams,
    pub lateral_stiffness_scale: f32,
    pub relaxation_scale: f32,
    pub lateral_shear_rate: f32,
    pub plowing: f32,
    pub tread_shear: f32,
    pub soil_yield: f32,
    pub stud_peak: f32,
    pub water_depth: f32,
    pub water_evacuation: f32,
    pub dry_asphalt_curve: bool,
    pub grass: bool,
    pub linear_drag: f32,
    pub quad_drag: f32,
    pub rolling_resistance_scale: f32,
}

/// One row × column evaluation in the generated 2D reference matrix.
#[allow(dead_code)]
#[derive(Clone, Copy, Debug)]
pub(super) struct MatrixCell {
    pub tires: Tires,
    pub kind: SurfaceKind,
    pub wetness: f32,
    pub speed_mps: f32,
    pub base_grip: f32,
    pub hydro_scale: f32,
    pub effective_grip: f32,
    pub stud_peak: f32,
    pub peak_combined_mu: f32,
    pub lateral_stiffness_scale: f32,
    pub relaxation_scale: f32,
    pub lateral_peak_scale: f32,
    pub lateral_falloff_level: f32,
    pub braking_gain_scale: f32,
    pub tread_shear: f32,
    pub plowing: f32,
    pub rolling_resistance_scale: f32,
}

/// Ordered list of the 15 real rally surfaces for matrix auditing and invariants.
pub(super) const AUDIT_SURFACES: [SurfaceKind; 15] = [
    SurfaceKind::Asphalt,
    SurfaceKind::Rock,
    SurfaceKind::Gravel,
    SurfaceKind::Soil,
    SurfaceKind::SoilGrassEdge,
    SurfaceKind::Grass,
    SurfaceKind::Mud,
    SurfaceKind::ShallowWater,
    SurfaceKind::DeepWater,
    SurfaceKind::PackedSnow,
    SurfaceKind::GrainySnow,
    SurfaceKind::Ice,
    SurfaceKind::SnowBank,
    SurfaceKind::SnowField,
    SurfaceKind::SnowScrub,
];

/// Intrinsic tire profiles calibrated around the 3 driver-validated anchors:
/// - France 1: `DryTarmac` on dry `Asphalt`
/// - Finland 1: `DryGravel` on dry `Gravel` / `Soil` / `Grass`
/// - Sweden 1: `Snow` on dry winter surfaces
pub(super) const fn tire_spec(tires: Tires) -> TireSpec {
    match tires {
        Tires::DryTarmac => TireSpec {
            label: "DryTarmac",
            tread_width_m: 0.20,
            crown_drop_m: 0.006,
            rubber_fraction: 0.90,
            vertical_rate_scale: 1.00,
            vertical_damping_scale: 1.00,
            hard_dry_grip: 1.00,
            gravel_affinity: 0.72,
            soil_affinity: 0.65,
            grass_affinity: 0.62,
            mud_affinity: 0.50,
            cold_rubber_factor: 0.40,
            wet_adhesion: 0.60,
            water_evacuation: 0.10,
            knob_bite: 0.38,
            plowing_scale: 0.70,
            knob_squirm: 0.00,
            tread_stiffness_scale: 1.00,
            lateral_shear_rate: 450_000.0,
            camber_efficiency: 1.00,
            hard_rolling_drag: 1.00,
            stud_effectiveness: 0.00,
        },
        Tires::WetTarmac => TireSpec {
            label: "WetTarmac",
            tread_width_m: 0.20,
            crown_drop_m: 0.006,
            rubber_fraction: 0.78,
            vertical_rate_scale: 0.94,
            vertical_damping_scale: 0.97,
            hard_dry_grip: 0.94,
            gravel_affinity: 0.80,
            soil_affinity: 0.74,
            grass_affinity: 0.72,
            mud_affinity: 0.62,
            cold_rubber_factor: 0.50,
            wet_adhesion: 0.90,
            water_evacuation: 0.88,
            knob_bite: 0.55,
            plowing_scale: 0.78,
            knob_squirm: 0.15,
            tread_stiffness_scale: 0.95,
            lateral_shear_rate: 420_000.0,
            camber_efficiency: 0.95,
            hard_rolling_drag: 1.04,
            stud_effectiveness: 0.00,
        },
        Tires::DryGravel => TireSpec {
            label: "DryGravel",
            tread_width_m: 0.17,
            crown_drop_m: 0.006,
            rubber_fraction: 0.68,
            vertical_rate_scale: 0.72,
            vertical_damping_scale: 0.85,
            hard_dry_grip: 0.81,
            gravel_affinity: 1.00,
            soil_affinity: 1.00,
            grass_affinity: 1.00,
            mud_affinity: 0.84,
            cold_rubber_factor: 0.60,
            wet_adhesion: 0.78,
            water_evacuation: 0.58,
            knob_bite: 1.00,
            plowing_scale: 1.00,
            knob_squirm: 0.45,
            tread_stiffness_scale: 1.00,
            lateral_shear_rate: 390_000.0,
            camber_efficiency: 0.92,
            hard_rolling_drag: 1.05,
            stud_effectiveness: 0.00,
        },
        Tires::WetGravel => TireSpec {
            label: "WetGravel",
            tread_width_m: 0.17,
            crown_drop_m: 0.006,
            rubber_fraction: 0.62,
            vertical_rate_scale: 0.70,
            vertical_damping_scale: 0.84,
            hard_dry_grip: 0.78,
            gravel_affinity: 0.94,
            soil_affinity: 1.03,
            grass_affinity: 1.02,
            mud_affinity: 0.95,
            cold_rubber_factor: 0.65,
            wet_adhesion: 0.96,
            water_evacuation: 0.82,
            knob_bite: 1.05,
            plowing_scale: 1.02,
            knob_squirm: 0.52,
            tread_stiffness_scale: 0.96,
            lateral_shear_rate: 375_000.0,
            camber_efficiency: 0.88,
            hard_rolling_drag: 1.07,
            stud_effectiveness: 0.00,
        },
        Tires::DryMud => TireSpec {
            label: "DryMud",
            tread_width_m: 0.17,
            crown_drop_m: 0.006,
            rubber_fraction: 0.56,
            vertical_rate_scale: 0.68,
            vertical_damping_scale: 0.82,
            hard_dry_grip: 0.72,
            gravel_affinity: 0.89,
            soil_affinity: 1.09,
            grass_affinity: 1.08,
            mud_affinity: 1.08,
            cold_rubber_factor: 0.64,
            wet_adhesion: 0.82,
            water_evacuation: 0.68,
            knob_bite: 1.15,
            plowing_scale: 1.08,
            knob_squirm: 0.68,
            tread_stiffness_scale: 0.92,
            lateral_shear_rate: 355_000.0,
            camber_efficiency: 0.82,
            hard_rolling_drag: 1.11,
            stud_effectiveness: 0.00,
        },
        Tires::WetMud => TireSpec {
            label: "WetMud",
            tread_width_m: 0.17,
            crown_drop_m: 0.006,
            rubber_fraction: 0.50,
            vertical_rate_scale: 0.66,
            vertical_damping_scale: 0.81,
            hard_dry_grip: 0.68,
            gravel_affinity: 0.84,
            soil_affinity: 1.06,
            grass_affinity: 1.12,
            mud_affinity: 1.18,
            cold_rubber_factor: 0.68,
            wet_adhesion: 0.96,
            water_evacuation: 0.92,
            knob_bite: 1.22,
            plowing_scale: 1.12,
            knob_squirm: 0.78,
            tread_stiffness_scale: 0.88,
            lateral_shear_rate: 340_000.0,
            camber_efficiency: 0.78,
            hard_rolling_drag: 1.15,
            stud_effectiveness: 0.00,
        },
        Tires::Snow => TireSpec {
            label: "Snow",
            tread_width_m: 0.15,
            crown_drop_m: 0.006,
            rubber_fraction: 0.65,
            vertical_rate_scale: 0.65,
            vertical_damping_scale: 0.80,
            hard_dry_grip: 0.56,
            gravel_affinity: 0.66,
            soil_affinity: 0.72,
            grass_affinity: 0.82,
            mud_affinity: 0.74,
            cold_rubber_factor: SNOW_BASE_TREAD_GRIP,
            wet_adhesion: 0.78,
            water_evacuation: 0.65,
            knob_bite: 0.95,
            plowing_scale: 1.00,
            knob_squirm: 0.85,
            tread_stiffness_scale: 1.00,
            lateral_shear_rate: 350_000.0,
            camber_efficiency: 0.72,
            hard_rolling_drag: 1.12,
            stud_effectiveness: 1.00,
        },
    }
}

/// Intrinsic surface definitions for all semantic terrain surfaces.
pub(super) const fn surface_spec(kind: SurfaceKind) -> SurfaceSpec {
    match kind {
        SurfaceKind::Asphalt => SurfaceSpec {
            label: "Asphalt",
            base_grip: 1.00,
            domain: SurfaceDomain::Hard,
            hardness: 1.00,
            wet_film: 1.00,
            hydroplane_film: 0.55,
            standing_water: 0.00,
            plowing: 0.00,
            soil_yield: 0.00,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: true,
            stud_peak: 0.00,
            linear_drag: 0.00,
            quad_drag: 0.00,
            rolling_resistance_scale: 1.00,
        },
        SurfaceKind::Road => SurfaceSpec {
            label: "Road",
            base_grip: 1.00,
            domain: SurfaceDomain::Hard,
            hardness: 1.00,
            wet_film: 1.00,
            hydroplane_film: 0.55,
            standing_water: 0.00,
            plowing: 0.00,
            soil_yield: 0.00,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.00,
            linear_drag: 0.00,
            quad_drag: 0.00,
            rolling_resistance_scale: 1.00,
        },
        SurfaceKind::Rock => SurfaceSpec {
            label: "Rock",
            base_grip: 0.78,
            domain: SurfaceDomain::Hard,
            hardness: 0.95,
            wet_film: 0.95,
            hydroplane_film: 0.40,
            standing_water: 0.00,
            plowing: 0.00,
            soil_yield: 0.00,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.00,
            linear_drag: 0.00,
            quad_drag: 0.00,
            rolling_resistance_scale: 1.20,
        },
        SurfaceKind::Gravel => SurfaceSpec {
            label: "Gravel",
            base_grip: 0.58,
            domain: SurfaceDomain::Gravel,
            hardness: 0.30,
            wet_film: 0.72,
            hydroplane_film: 0.15,
            standing_water: 0.00,
            plowing: 0.58,
            soil_yield: 0.38,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.00,
            linear_drag: 0.00,
            quad_drag: 0.00,
            rolling_resistance_scale: 2.40,
        },
        SurfaceKind::Soil => SurfaceSpec {
            label: "Soil",
            base_grip: 0.47,
            domain: SurfaceDomain::Soil,
            hardness: 0.15,
            wet_film: 0.65,
            hydroplane_film: 0.15,
            standing_water: 0.00,
            plowing: SOIL_PLOWING,
            soil_yield: SOIL_YIELD,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.00,
            linear_drag: 0.00,
            quad_drag: 0.00,
            rolling_resistance_scale: 3.40,
        },
        SurfaceKind::SoilGrassEdge => SurfaceSpec {
            label: "SoilGrassEdge",
            base_grip: 0.36,
            domain: SurfaceDomain::SoilGrassEdge,
            hardness: 0.12,
            wet_film: 0.68,
            hydroplane_film: 0.15,
            standing_water: 0.00,
            plowing: (SOIL_PLOWING + GRASS_PLOWING) * 0.5,
            soil_yield: (SOIL_YIELD + GRASS_YIELD) * 0.5,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.00,
            linear_drag: 0.00,
            quad_drag: 0.00,
            rolling_resistance_scale: 3.80,
        },
        SurfaceKind::Grass => SurfaceSpec {
            label: "Grass",
            base_grip: 0.25,
            domain: SurfaceDomain::Grass,
            hardness: 0.10,
            wet_film: 0.75,
            hydroplane_film: 0.15,
            standing_water: 0.00,
            plowing: GRASS_PLOWING,
            soil_yield: GRASS_YIELD,
            is_grass: true,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.00,
            linear_drag: 0.00,
            quad_drag: 0.00,
            rolling_resistance_scale: 4.20,
        },
        SurfaceKind::Mud => SurfaceSpec {
            label: "Mud",
            base_grip: 0.35,
            domain: SurfaceDomain::Mud,
            hardness: 0.04,
            wet_film: 0.30,
            hydroplane_film: 0.15,
            standing_water: 0.15,
            plowing: 0.90,
            soil_yield: 0.54,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.00,
            linear_drag: 3.50,
            quad_drag: 0.12,
            rolling_resistance_scale: 2.80,
        },
        SurfaceKind::ShallowWater => SurfaceSpec {
            label: "ShallowWater",
            base_grip: 0.46,
            domain: SurfaceDomain::Water,
            hardness: 0.45,
            wet_film: 0.00,
            hydroplane_film: 0.15,
            standing_water: 0.68,
            plowing: 0.18,
            soil_yield: 0.25,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.00,
            linear_drag: 6.00,
            quad_drag: 1.60,
            rolling_resistance_scale: 1.50,
        },
        SurfaceKind::DeepWater => SurfaceSpec {
            label: "DeepWater",
            base_grip: 0.33,
            domain: SurfaceDomain::Water,
            hardness: 0.15,
            wet_film: 0.00,
            hydroplane_film: 0.10,
            standing_water: 1.00,
            plowing: 0.42,
            soil_yield: 0.40,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.00,
            linear_drag: 18.00,
            quad_drag: 5.50,
            rolling_resistance_scale: 2.00,
        },
        SurfaceKind::PackedSnow => SurfaceSpec {
            label: "PackedSnow",
            base_grip: 0.35,
            domain: SurfaceDomain::Winter,
            hardness: 0.20,
            wet_film: 0.20,
            hydroplane_film: 0.05,
            standing_water: 0.00,
            plowing: 0.16,
            soil_yield: 0.32,
            is_grass: false,
            is_winter_snow: true,
            dry_asphalt_eligible: false,
            stud_peak: 0.38,
            linear_drag: 0.00,
            quad_drag: 0.00,
            rolling_resistance_scale: 2.20,
        },
        SurfaceKind::GrainySnow => SurfaceSpec {
            label: "GrainySnow",
            base_grip: 0.30,
            domain: SurfaceDomain::Winter,
            hardness: 0.10,
            wet_film: 0.20,
            hydroplane_film: 0.05,
            standing_water: 0.00,
            plowing: 0.36,
            soil_yield: 0.39,
            is_grass: false,
            is_winter_snow: true,
            dry_asphalt_eligible: false,
            stud_peak: 0.24,
            linear_drag: 0.00,
            quad_drag: 0.00,
            rolling_resistance_scale: 3.40,
        },
        SurfaceKind::Ice => SurfaceSpec {
            label: "Ice",
            base_grip: 0.22,
            domain: SurfaceDomain::Winter,
            hardness: 0.15,
            wet_film: 0.20,
            hydroplane_film: 0.05,
            standing_water: 0.00,
            plowing: 0.00,
            soil_yield: 0.00,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.46,
            linear_drag: 0.00,
            quad_drag: 0.00,
            rolling_resistance_scale: 0.90,
        },
        SurfaceKind::SnowBank => SurfaceSpec {
            label: "SnowBank",
            base_grip: 0.25,
            domain: SurfaceDomain::Winter,
            hardness: 0.05,
            wet_film: 0.20,
            hydroplane_film: 0.05,
            standing_water: 0.00,
            plowing: 0.62,
            soil_yield: 0.52,
            is_grass: false,
            is_winter_snow: true,
            dry_asphalt_eligible: false,
            stud_peak: 0.08,
            linear_drag: 0.00,
            quad_drag: 0.00,
            rolling_resistance_scale: 6.50,
        },
        SurfaceKind::SnowField => SurfaceSpec {
            label: "SnowField",
            base_grip: 0.32,
            domain: SurfaceDomain::Winter,
            hardness: 0.08,
            wet_film: 0.20,
            hydroplane_film: 0.05,
            standing_water: 0.00,
            plowing: 0.48,
            soil_yield: 0.44,
            is_grass: false,
            is_winter_snow: true,
            dry_asphalt_eligible: false,
            stud_peak: 0.10,
            linear_drag: 0.00,
            quad_drag: 0.00,
            rolling_resistance_scale: 4.60,
        },
        SurfaceKind::SnowScrub => SurfaceSpec {
            label: "SnowScrub",
            base_grip: 0.32,
            domain: SurfaceDomain::Winter,
            hardness: 0.06,
            wet_film: 0.20,
            hydroplane_film: 0.05,
            standing_water: 0.00,
            plowing: 0.54,
            soil_yield: 0.47,
            is_grass: false,
            is_winter_snow: true,
            dry_asphalt_eligible: false,
            stud_peak: 0.10,
            linear_drag: 0.00,
            quad_drag: 0.00,
            rolling_resistance_scale: 5.20,
        },
        SurfaceKind::Default => SurfaceSpec {
            label: "Default",
            base_grip: 0.62,
            domain: SurfaceDomain::Hard,
            hardness: 0.70,
            wet_film: 0.65,
            hydroplane_film: 0.25,
            standing_water: 0.00,
            plowing: 0.00,
            soil_yield: 0.00,
            is_grass: false,
            is_winter_snow: false,
            dry_asphalt_eligible: false,
            stud_peak: 0.00,
            linear_drag: 0.00,
            quad_drag: 0.00,
            rolling_resistance_scale: 1.20,
        },
    }
}

fn tread_affinity_for_domain(spec: &TireSpec, domain: SurfaceDomain) -> f32 {
    match domain {
        SurfaceDomain::Hard => spec.hard_dry_grip,
        SurfaceDomain::Gravel => spec.gravel_affinity,
        SurfaceDomain::Soil => spec.soil_affinity,
        SurfaceDomain::SoilGrassEdge => (spec.soil_affinity + spec.grass_affinity) * 0.5,
        SurfaceDomain::Grass => spec.grass_affinity,
        SurfaceDomain::Mud => spec.mud_affinity,
        SurfaceDomain::Water => {
            // Water crossings combine wet rubber adhesion and channel drainage capacity.
            (0.45 * spec.wet_adhesion + 0.55 * spec.water_evacuation) * 1.05
        }
        SurfaceDomain::Winter => spec.cold_rubber_factor,
    }
}

/// Smooth C¹ speed-dependent aquaplaning factor.
///
/// Returns `1.0` on dry surfaces or below onset speed; progressively reduces grip at high
/// speed depending on standing/rain water depth, tire drainage (`water_evacuation`), and
/// vertical load ratio (`load / reference_load`).
pub(super) fn hydroplane_grip_scale(
    water_depth: f32,
    water_evacuation: f32,
    speed: f32,
    load: f32,
    reference_load: f32,
) -> f32 {
    if water_depth <= 1e-4 || speed <= 1.0 {
        return 1.0;
    }
    let evac = water_evacuation.clamp(0.0, 1.0);
    let depth = water_depth.clamp(0.0, 1.2);
    let load_ratio = if reference_load > 0.0 && load > 0.0 {
        (load / reference_load).clamp(0.55, 1.85)
    } else {
        1.0
    };
    let load_factor = load_ratio.sqrt();
    // Onset speed rises strongly with drainage and load, drops with deeper water.
    let onset_speed = ((11.5 + 16.0 * evac) / (0.60 + 0.70 * depth)) * load_factor;
    if speed <= onset_speed {
        return 1.0;
    }
    let span = 18.0 + 18.0 * evac;
    let t = ((speed - onset_speed) / span).clamp(0.0, 1.0);
    let smooth = t * t * (3.0 - 2.0 * t);
    let max_drop = (depth * (0.58 - 0.44 * evac)).clamp(0.0, 0.56);
    (1.0 - max_drop * smooth).clamp(0.38, 1.0)
}

/// Resolves the full physical tire-surface interaction for `(kind, tires, wetness)`.
pub(super) fn resolve_interaction(
    kind: SurfaceKind,
    tires: Tires,
    wetness: f32,
) -> TireSurfaceInteraction {
    let surf = surface_spec(kind);
    let spec = tire_spec(tires);
    let w = wetness.clamp(0.0, 1.0);

    let affinity = tread_affinity_for_domain(&spec, surf.domain);
    // Wet drop derives directly from surface film thickness and tire wet adhesion.
    let wet_drop = surf.wet_film * (1.0 - spec.wet_adhesion);
    let wet_scale = (1.0 - w * wet_drop).clamp(0.40, 1.0);
    let grip = surf.base_grip * affinity * wet_scale;

    let dry_asphalt_curve = surf.dry_asphalt_eligible && tires == Tires::DryTarmac && w < 0.05;

    // Resolve SCTM compound curve, tread stiffness, relaxation, braking gain, and rolling drag.
    let compound;
    let mut lateral_stiffness_scale = BASE_LATERAL_STIFFNESS_SCALE * spec.tread_stiffness_scale;
    let mut relaxation_scale = 1.0_f32;
    let mut rolling_resistance_scale = surf.rolling_resistance_scale;

    match surf.domain {
        SurfaceDomain::Hard => {
            rolling_resistance_scale = surf.rolling_resistance_scale
                * (1.0 + (spec.hard_rolling_drag - 1.0) * surf.hardness);

            match tires {
                Tires::DryTarmac => {
                    let wet_slick = CompoundParams {
                        lateral_load_exponent: 0.84,
                        lateral_peak_scale: 0.83,
                        lateral_falloff_level: 0.83,
                        drive_falloff_level: 0.84,
                        brake_falloff_level: 0.84,
                        falloff_speed: 2.80,
                        braking_gain_scale: 0.94,
                        camber_gain_scale: spec.camber_efficiency,
                        excess_lateral_slide: 0.85,
                        adjust_lateral_scrub_speed: true,
                    };
                    // Blend smoothly from exact DRY_ASPHALT anchor at w = 0 to wet-slick response.
                    let blend = (w / 0.35).clamp(0.0, 1.0);
                    compound = CompoundParams::DRY_ASPHALT.lerp(wet_slick, blend);
                }
                Tires::WetTarmac => {
                    let rain_dry = CompoundParams {
                        lateral_load_exponent: 0.88,
                        lateral_peak_scale: 0.93,
                        lateral_falloff_level: 0.95,
                        drive_falloff_level: 0.92,
                        brake_falloff_level: 0.91,
                        falloff_speed: 1.85,
                        braking_gain_scale: 1.00,
                        camber_gain_scale: spec.camber_efficiency,
                        excess_lateral_slide: 0.45,
                        adjust_lateral_scrub_speed: true,
                    };
                    let rain_wet = CompoundParams {
                        lateral_falloff_level: 0.92,
                        drive_falloff_level: 0.90,
                        braking_gain_scale: 1.03,
                        excess_lateral_slide: 0.65,
                        ..rain_dry
                    };
                    compound = rain_dry.lerp(rain_wet, w);
                    let squirm = spec.knob_squirm * surf.hardness;
                    lateral_stiffness_scale *= 1.0 - 0.18 * squirm;
                    relaxation_scale = 1.0 + 0.25 * squirm;
                }
                Tires::DryGravel
                | Tires::WetGravel
                | Tires::DryMud
                | Tires::WetMud
                | Tires::Snow => {
                    // Knobby blocks squirm on rigid hard surfaces: softer initial bite,
                    // wider peak slip angle, slower relaxation, reduced braking stability.
                    let squirm = spec.knob_squirm * surf.hardness;
                    lateral_stiffness_scale *= 1.0 - 0.34 * squirm;
                    relaxation_scale = 1.0 + 0.40 * squirm;
                    compound = CompoundParams {
                        lateral_peak_scale: 1.0 + 0.32 * squirm,
                        lateral_falloff_level: 0.89 - 0.11 * squirm,
                        falloff_speed: 2.0 + 0.70 * squirm,
                        braking_gain_scale: 1.0
                            - 0.14 * squirm
                            - 0.08 * spec.stud_effectiveness * surf.hardness,
                        camber_gain_scale: spec.camber_efficiency,
                        ..CompoundParams::BASE
                    };
                }
            }
        }
        SurfaceDomain::Gravel
        | SurfaceDomain::Soil
        | SurfaceDomain::SoilGrassEdge
        | SurfaceDomain::Grass
        | SurfaceDomain::Mud => {
            compound = match tires {
                Tires::DryGravel => CompoundParams::BASE,
                Tires::DryTarmac => CompoundParams {
                    lateral_peak_scale: 0.92,
                    lateral_falloff_level: 0.84,
                    drive_falloff_level: 0.86,
                    brake_falloff_level: 0.85,
                    falloff_speed: 2.35,
                    camber_gain_scale: spec.camber_efficiency,
                    ..CompoundParams::BASE
                },
                Tires::WetTarmac => CompoundParams {
                    lateral_peak_scale: 0.96,
                    lateral_falloff_level: 0.86,
                    drive_falloff_level: 0.87,
                    brake_falloff_level: 0.86,
                    falloff_speed: 2.15,
                    camber_gain_scale: spec.camber_efficiency,
                    ..CompoundParams::BASE
                },
                Tires::WetGravel => CompoundParams {
                    lateral_peak_scale: 1.02,
                    lateral_falloff_level: 0.90,
                    drive_falloff_level: 0.90,
                    brake_falloff_level: 0.90,
                    falloff_speed: 1.85,
                    camber_gain_scale: spec.camber_efficiency,
                    ..CompoundParams::BASE
                },
                Tires::DryMud => CompoundParams {
                    lateral_peak_scale: 1.05,
                    lateral_falloff_level: 0.91,
                    drive_falloff_level: 0.91,
                    brake_falloff_level: 0.90,
                    falloff_speed: 1.80,
                    camber_gain_scale: spec.camber_efficiency,
                    ..CompoundParams::BASE
                },
                Tires::WetMud => CompoundParams {
                    lateral_peak_scale: 1.08,
                    lateral_falloff_level: 0.92,
                    drive_falloff_level: 0.92,
                    brake_falloff_level: 0.91,
                    falloff_speed: 1.75,
                    camber_gain_scale: spec.camber_efficiency,
                    ..CompoundParams::BASE
                },
                Tires::Snow => CompoundParams {
                    lateral_peak_scale: 1.04,
                    lateral_falloff_level: 0.87,
                    drive_falloff_level: 0.87,
                    brake_falloff_level: 0.87,
                    falloff_speed: 2.10,
                    camber_gain_scale: spec.camber_efficiency,
                    ..CompoundParams::BASE
                },
            };
        }
        SurfaceDomain::Water => {
            compound = match tires {
                Tires::DryTarmac => CompoundParams {
                    lateral_peak_scale: 0.88,
                    lateral_falloff_level: 0.80,
                    drive_falloff_level: 0.81,
                    brake_falloff_level: 0.80,
                    falloff_speed: 2.60,
                    braking_gain_scale: 0.90,
                    camber_gain_scale: spec.camber_efficiency,
                    ..CompoundParams::BASE
                },
                Tires::WetTarmac | Tires::WetMud | Tires::WetGravel => CompoundParams {
                    lateral_peak_scale: 0.98,
                    lateral_falloff_level: 0.91,
                    drive_falloff_level: 0.90,
                    brake_falloff_level: 0.91,
                    falloff_speed: 1.85,
                    braking_gain_scale: 1.02,
                    camber_gain_scale: spec.camber_efficiency,
                    ..CompoundParams::BASE
                },
                _ => CompoundParams {
                    lateral_peak_scale: 0.95,
                    lateral_falloff_level: 0.86,
                    drive_falloff_level: 0.86,
                    brake_falloff_level: 0.86,
                    falloff_speed: 2.15,
                    camber_gain_scale: spec.camber_efficiency,
                    ..CompoundParams::BASE
                },
            };
        }
        SurfaceDomain::Winter => {
            // Keep exact Anchor 3 relaxation and compound curve on studded Snow.
            relaxation_scale = 1.0;
            compound = match tires {
                Tires::Snow => CompoundParams::BASE,
                Tires::DryTarmac => CompoundParams {
                    lateral_falloff_level: 0.82,
                    drive_falloff_level: 0.82,
                    brake_falloff_level: 0.82,
                    falloff_speed: 2.40,
                    camber_gain_scale: spec.camber_efficiency,
                    ..CompoundParams::BASE
                },
                Tires::WetTarmac => CompoundParams {
                    lateral_falloff_level: 0.84,
                    drive_falloff_level: 0.84,
                    brake_falloff_level: 0.84,
                    falloff_speed: 2.30,
                    camber_gain_scale: spec.camber_efficiency,
                    ..CompoundParams::BASE
                },
                _ => CompoundParams {
                    lateral_falloff_level: 0.86,
                    drive_falloff_level: 0.86,
                    brake_falloff_level: 0.86,
                    falloff_speed: 2.10,
                    camber_gain_scale: spec.camber_efficiency,
                    ..CompoundParams::BASE
                },
            };
        }
    }

    // Mechanical plowing & tread-block shear.
    let plowing = surf.plowing * spec.plowing_scale;
    let tread_shear = if surf.plowing > 0.0 {
        if surf.is_winter_snow {
            0.32 * affinity * (surf.plowing / 0.68).min(1.0)
        } else {
            0.32 * spec.knob_bite * (0.55 + 0.45 * affinity)
        }
    } else {
        0.0
    };

    let water_depth = (surf.standing_water + w * surf.hydroplane_film).clamp(0.0, 1.2);
    let stud_peak = surf.stud_peak * spec.stud_effectiveness;

    TireSurfaceInteraction {
        grip,
        compound,
        lateral_stiffness_scale,
        relaxation_scale,
        lateral_shear_rate: spec.lateral_shear_rate,
        plowing,
        tread_shear,
        soil_yield: 1.65 * surf.soil_yield,
        stud_peak,
        water_depth,
        water_evacuation: spec.water_evacuation,
        dry_asphalt_curve,
        grass: surf.is_grass,
        linear_drag: surf.linear_drag,
        quad_drag: surf.quad_drag,
        rolling_resistance_scale,
    }
}

/// Evaluates a complete summary cell for the generated 2D reference matrix.
#[allow(dead_code)]
pub(super) fn evaluate_matrix_cell(
    tires: Tires,
    kind: SurfaceKind,
    wetness: f32,
    speed_mps: f32,
) -> MatrixCell {
    let r = resolve_interaction(kind, tires, wetness);
    let hydro = hydroplane_grip_scale(r.water_depth, r.water_evacuation, speed_mps, 1.0, 1.0);
    let effective_grip = r.grip * hydro;
    // Reference peak combined mu matches `load_grip_for` (1.44 at nominal load) plus studs.
    let peak_combined_mu = 1.44 * effective_grip + r.stud_peak;
    MatrixCell {
        tires,
        kind,
        wetness,
        speed_mps,
        base_grip: r.grip,
        hydro_scale: hydro,
        effective_grip,
        stud_peak: r.stud_peak,
        peak_combined_mu,
        lateral_stiffness_scale: r.lateral_stiffness_scale,
        relaxation_scale: r.relaxation_scale,
        lateral_peak_scale: r.compound.lateral_peak_scale,
        lateral_falloff_level: r.compound.lateral_falloff_level,
        braking_gain_scale: r.compound.braking_gain_scale,
        tread_shear: r.tread_shear,
        plowing: r.plowing,
        rolling_resistance_scale: r.rolling_resistance_scale,
    }
}

/// Generates auditable Markdown reference matrices for all 7 tires × 15 surfaces.
#[allow(dead_code)]
pub(super) fn format_markdown_matrix() -> String {
    let mut out = String::new();
    let ordered_tires = [
        Tires::DryTarmac,
        Tires::WetTarmac,
        Tires::DryGravel,
        Tires::WetGravel,
        Tires::DryMud,
        Tires::WetMud,
        Tires::Snow,
    ];

    let append_grip_table = |out: &mut String, title: &str, wetness: f32, speed_mps: f32| {
        out.push_str(&format!("### {title}\n\n"));
        out.push_str("| Gomme |");
        for &kind in &AUDIT_SURFACES {
            out.push_str(&format!(" {} |", surface_spec(kind).label));
        }
        out.push('\n');
        out.push_str("|---|");
        for _ in &AUDIT_SURFACES {
            out.push_str("---:|");
        }
        out.push('\n');
        for &tires in &ordered_tires {
            out.push_str(&format!("| **{}** |", tire_spec(tires).label));
            for &kind in &AUDIT_SURFACES {
                let c = evaluate_matrix_cell(tires, kind, wetness, speed_mps);
                if c.stud_peak > 0.0 {
                    out.push_str(&format!(
                        " {:.3} (+{:.2}c) |",
                        c.effective_grip, c.stud_peak
                    ));
                } else {
                    out.push_str(&format!(" {:.3} |", c.effective_grip));
                }
            }
            out.push('\n');
        }
        out.push('\n');
    };

    append_grip_table(
        &mut out,
        "Grip effectif — Sec (60 km/h, `wetness = 0.0`)",
        0.0,
        60.0 / 3.6,
    );
    append_grip_table(
        &mut out,
        "Grip effectif — Pluie forte (60 km/h, `wetness = 1.0`)",
        1.0,
        60.0 / 3.6,
    );
    append_grip_table(
        &mut out,
        "Grip effectif — Pluie forte / Aquaplaning (130 km/h, `wetness = 1.0`)",
        1.0,
        130.0 / 3.6,
    );

    out.push_str("### Caractère mécanique (Asphalte sec / Gravier sec / Boue)\n\n");
    out.push_str(
        "| Gomme | Raideur lat. (Asph) | Relax. (Asph) | Pic lat. (Asph) | Chute lat. (Asph) | Frein gain (Asph) | RR (Asph) | Cisaillement (Gravier) | Labourage (Boue) | Évac. eau | Carcasse (k/c) |\n",
    );
    out.push_str("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n");
    for &tires in &ordered_tires {
        let spec = tire_spec(tires);
        let asph = evaluate_matrix_cell(tires, SurfaceKind::Asphalt, 0.0, 20.0);
        let grav = evaluate_matrix_cell(tires, SurfaceKind::Gravel, 0.0, 20.0);
        let mud = evaluate_matrix_cell(tires, SurfaceKind::Mud, 0.0, 20.0);
        out.push_str(&format!(
            "| **{}** | {:.3} | {:.2}× | {:.2} | {:.3} | {:.2} | {:.2} | {:.3} | {:.2} | {:.2} | {:.2}/{:.2} |\n",
            spec.label,
            asph.lateral_stiffness_scale,
            asph.relaxation_scale,
            asph.lateral_peak_scale,
            asph.lateral_falloff_level,
            asph.braking_gain_scale,
            asph.rolling_resistance_scale,
            grav.tread_shear,
            mud.plowing,
            spec.water_evacuation,
            spec.vertical_rate_scale,
            spec.vertical_damping_scale,
        ));
    }
    out.push('\n');
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn anchors_match_validated_baselines() {
        // Anchor 1: DryTarmac on dry Asphalt (France 1)
        let a1 = resolve_interaction(SurfaceKind::Asphalt, Tires::DryTarmac, 0.0);
        assert!((a1.grip - 1.0).abs() < 1e-6);
        assert!(a1.dry_asphalt_curve);
        assert_eq!(a1.compound, CompoundParams::DRY_ASPHALT);
        assert!((a1.lateral_stiffness_scale - 1.25).abs() < 1e-6);
        assert!((a1.relaxation_scale - 1.0).abs() < 1e-6);
        assert!((a1.lateral_shear_rate - 450_000.0).abs() < 1e-3);
        assert!((a1.rolling_resistance_scale - 1.0).abs() < 1e-6);

        // Anchor 2: DryGravel on dry Gravel / Soil / Grass (Finland 1 — recalibrated 2027-01-01)
        let g = resolve_interaction(SurfaceKind::Gravel, Tires::DryGravel, 0.0);
        assert!((g.grip - 0.58).abs() < 1e-6);
        assert!((g.plowing - 0.58).abs() < 1e-6);
        assert!((g.tread_shear - 0.32).abs() < 1e-6);
        assert!((g.rolling_resistance_scale - 2.4).abs() < 1e-6);
        assert_eq!(g.compound, CompoundParams::BASE);
        assert!((g.lateral_stiffness_scale - 1.25).abs() < 1e-6);
        assert!((g.relaxation_scale - 1.0).abs() < 1e-6);

        let soil = resolve_interaction(SurfaceKind::Soil, Tires::DryGravel, 0.0);
        assert!((soil.grip - 0.47).abs() < 1e-6);
        assert!((soil.plowing - 0.80).abs() < 1e-6);

        let grass = resolve_interaction(SurfaceKind::Grass, Tires::DryGravel, 0.0);
        assert!((grass.grip - 0.25).abs() < 1e-6);
        assert!((grass.plowing - 0.52).abs() < 1e-6);

        // Anchor 3: Snow on dry winter surfaces (Sweden 1)
        for (kind, expected_grip, expected_stud, expected_plow, expected_rr) in [
            (SurfaceKind::PackedSnow, 0.35 * 0.95, 0.38, 0.16, 2.2),
            (SurfaceKind::GrainySnow, 0.30 * 0.95, 0.24, 0.36, 3.4),
            (SurfaceKind::Ice, 0.22 * 0.95, 0.46, 0.0, 0.9),
            (SurfaceKind::SnowBank, 0.25 * 0.95, 0.08, 0.62, 6.5),
            (SurfaceKind::SnowField, 0.32 * 0.95, 0.10, 0.48, 4.6),
            (SurfaceKind::SnowScrub, 0.32 * 0.95, 0.10, 0.54, 5.2),
        ] {
            let s = resolve_interaction(kind, Tires::Snow, 0.0);
            assert!((s.grip - expected_grip).abs() < 1e-6, "{kind:?}: {}", s.grip);
            assert!((s.stud_peak - expected_stud).abs() < 1e-6, "{kind:?}: {}", s.stud_peak);
            assert!((s.plowing - expected_plow).abs() < 1e-6, "{kind:?}: {}", s.plowing);
            assert!((s.rolling_resistance_scale - expected_rr).abs() < 1e-6, "{kind:?}: {}", s.rolling_resistance_scale);
            assert!((s.relaxation_scale - 1.0).abs() < 1e-6, "{kind:?}: {}", s.relaxation_scale);
            assert!((s.lateral_stiffness_scale - 1.25).abs() < 1e-6, "{kind:?}");
            assert_eq!(s.compound, CompoundParams::BASE, "{kind:?}");
        }
    }

    #[test]
    fn dominant_tire_hierarchy_across_all_surfaces_and_weather() {
        let g = |tires, kind, w, spd| evaluate_matrix_cell(tires, kind, w, spd).effective_grip;
        let v60 = 60.0 / 3.6;
        let v120 = 120.0 / 3.6;

        // Dry Asphalt: DryTarmac > WetTarmac > DryGravel > WetGravel > DryMud > WetMud > Snow
        let dry_asph = [
            Tires::DryTarmac,
            Tires::WetTarmac,
            Tires::DryGravel,
            Tires::WetGravel,
            Tires::DryMud,
            Tires::WetMud,
            Tires::Snow,
        ];
        for pair in dry_asph.windows(2) {
            assert!(
                g(pair[0], SurfaceKind::Asphalt, 0.0, v60)
                    > g(pair[1], SurfaceKind::Asphalt, 0.0, v60),
                "dry asphalt: {:?} <= {:?}",
                pair[0],
                pair[1]
            );
        }

        // Rock differentiates tires clearly on dry and wet
        assert!(
            g(Tires::DryTarmac, SurfaceKind::Rock, 0.0, v60)
                > g(Tires::DryGravel, SurfaceKind::Rock, 0.0, v60)
        );
        assert!(
            g(Tires::DryGravel, SurfaceKind::Rock, 0.0, v60)
                > g(Tires::Snow, SurfaceKind::Rock, 0.0, v60)
        );
        assert!(
            g(Tires::WetTarmac, SurfaceKind::Rock, 1.0, v60)
                > g(Tires::DryTarmac, SurfaceKind::Rock, 1.0, v60)
        );

        // Wet Asphalt (60 & 120 km/h): WetTarmac beats DryTarmac decisively
        assert!(
            g(Tires::WetTarmac, SurfaceKind::Asphalt, 1.0, v60)
                > g(Tires::DryTarmac, SurfaceKind::Asphalt, 1.0, v60) * 1.30
        );
        assert!(
            g(Tires::WetTarmac, SurfaceKind::Asphalt, 1.0, v120)
                > g(Tires::DryTarmac, SurfaceKind::Asphalt, 1.0, v120) * 1.65
        );

        // Dry Gravel: DryGravel beats WetGravel, DryMud, WetTarmac, DryTarmac, Snow
        assert!(
            g(Tires::DryGravel, SurfaceKind::Gravel, 0.0, v60)
                > g(Tires::WetGravel, SurfaceKind::Gravel, 0.0, v60)
        );
        assert!(
            g(Tires::DryGravel, SurfaceKind::Gravel, 0.0, v60)
                > g(Tires::DryMud, SurfaceKind::Gravel, 0.0, v60)
        );
        assert!(
            g(Tires::DryGravel, SurfaceKind::Gravel, 0.0, v60)
                > g(Tires::DryTarmac, SurfaceKind::Gravel, 0.0, v60)
        );

        // Wet Gravel (full rain): WetGravel beats DryGravel clearly (>= +8%)
        let wg_wet = g(Tires::WetGravel, SurfaceKind::Gravel, 1.0, v60);
        let dg_wet = g(Tires::DryGravel, SurfaceKind::Gravel, 1.0, v60);
        assert!(
            wg_wet >= dg_wet * 1.08,
            "wet gravel: WetGravel={wg_wet:.4}, DryGravel={dg_wet:.4}"
        );

        // Soil & Grass & SoilGrassEdge strictly between Soil and Grass
        for &tires in &Tires::ALL {
            let soil = g(tires, SurfaceKind::Soil, 0.0, v60);
            let edge = g(tires, SurfaceKind::SoilGrassEdge, 0.0, v60);
            let grass = g(tires, SurfaceKind::Grass, 0.0, v60);
            assert!(
                soil > edge && edge > grass,
                "{tires:?}: soil={soil:.3} edge={edge:.3} grass={grass:.3}"
            );
        }

        // Mud: WetMud > DryMud > WetGravel > DryGravel > DryTarmac
        for pair in [
            Tires::WetMud,
            Tires::DryMud,
            Tires::WetGravel,
            Tires::DryGravel,
            Tires::DryTarmac,
        ]
        .windows(2)
        {
            assert!(
                g(pair[0], SurfaceKind::Mud, 0.0, v60) > g(pair[1], SurfaceKind::Mud, 0.0, v60),
                "mud: {:?} <= {:?}",
                pair[0],
                pair[1]
            );
        }

        // Standing water: WetMud & WetTarmac crush DryTarmac at both 60 and 120 km/h
        for kind in [SurfaceKind::ShallowWater, SurfaceKind::DeepWater] {
            for spd in [v60, v120] {
                let slick = g(Tires::DryTarmac, kind, 0.0, spd);
                let wet_t = g(Tires::WetTarmac, kind, 0.0, spd);
                let wet_m = g(Tires::WetMud, kind, 0.0, spd);
                assert!(wet_t > slick * 1.45, "{kind:?}@{spd:.1}: {wet_t:.3} vs {slick:.3}");
                assert!(wet_m > slick * 1.50, "{kind:?}@{spd:.1}: {wet_m:.3} vs {slick:.3}");
            }
        }

        // Winter surfaces: Snow beats every unstudded tire in both base grip and combined mu
        for kind in [
            SurfaceKind::PackedSnow,
            SurfaceKind::GrainySnow,
            SurfaceKind::Ice,
            SurfaceKind::SnowBank,
            SurfaceKind::SnowField,
            SurfaceKind::SnowScrub,
        ] {
            let snow = evaluate_matrix_cell(Tires::Snow, kind, 0.0, v60);
            for other in Tires::ALL.into_iter().filter(|t| *t != Tires::Snow) {
                let o = evaluate_matrix_cell(other, kind, 0.0, v60);
                assert!(snow.effective_grip > o.effective_grip, "{kind:?}: Snow <= {other:?}");
                assert!(snow.peak_combined_mu > o.peak_combined_mu, "{kind:?}: Snow mu <= {other:?}");
                assert_eq!(o.stud_peak, 0.0);
            }
        }
    }

    #[test]
    fn hydroplaning_penalizes_slicks_progressively_with_speed() {
        let dry_asph = resolve_interaction(SurfaceKind::Asphalt, Tires::DryTarmac, 0.0);
        assert_eq!(dry_asph.water_depth, 0.0);
        for speed in [5.0, 20.0, 38.0, 55.0] {
            assert_eq!(
                hydroplane_grip_scale(
                    dry_asph.water_depth,
                    dry_asph.water_evacuation,
                    speed,
                    1.0,
                    1.0
                ),
                1.0
            );
        }

        let wet_slick = resolve_interaction(SurfaceKind::Asphalt, Tires::DryTarmac, 1.0);
        let wet_rain = resolve_interaction(SurfaceKind::Asphalt, Tires::WetTarmac, 1.0);
        let s50 = hydroplane_grip_scale(wet_slick.water_depth, wet_slick.water_evacuation, 50.0 / 3.6, 1.0, 1.0);
        let s140 = hydroplane_grip_scale(wet_slick.water_depth, wet_slick.water_evacuation, 140.0 / 3.6, 1.0, 1.0);
        let r140 = hydroplane_grip_scale(wet_rain.water_depth, wet_rain.water_evacuation, 140.0 / 3.6, 1.0, 1.0);
        assert!(s50 > s140 + 0.18, "slick hydro drop too weak: 50={s50:.3}, 140={s140:.3}");
        assert!(r140 > s140 + 0.20, "wet tire should resist hydroplaning: wet={r140:.3}, slick={s140:.3}");

        // Standing water produces even sharper hydroplaning on slicks than rain film.
        let deep_slick = resolve_interaction(SurfaceKind::DeepWater, Tires::DryTarmac, 0.0);
        let deep_mud = resolve_interaction(SurfaceKind::DeepWater, Tires::WetMud, 0.0);
        let d_slick_120 = hydroplane_grip_scale(deep_slick.water_depth, deep_slick.water_evacuation, 120.0 / 3.6, 1.0, 1.0);
        let d_mud_120 = hydroplane_grip_scale(deep_mud.water_depth, deep_mud.water_evacuation, 120.0 / 3.6, 1.0, 1.0);
        assert!(d_slick_120 < 0.55, "deep_slick_120={d_slick_120:.3}");
        assert!(d_mud_120 > 0.80, "deep_mud_120={d_mud_120:.3}");
    }

    #[test]
    fn mechanical_character_distinguishes_knobs_and_slicks() {
        let asph_slick = resolve_interaction(SurfaceKind::Asphalt, Tires::DryTarmac, 0.0);
        let asph_gravel = resolve_interaction(SurfaceKind::Asphalt, Tires::DryGravel, 0.0);
        let asph_mud = resolve_interaction(SurfaceKind::Asphalt, Tires::WetMud, 0.0);
        let asph_snow = resolve_interaction(SurfaceKind::Asphalt, Tires::Snow, 0.0);

        // Knobby tires get progressively softer, slower-relaxing, wider-peaking, higher RR on asphalt.
        assert!(asph_slick.lateral_stiffness_scale > asph_gravel.lateral_stiffness_scale);
        assert!(asph_gravel.lateral_stiffness_scale > asph_mud.lateral_stiffness_scale);
        assert!(asph_slick.relaxation_scale < asph_gravel.relaxation_scale);
        assert!(asph_gravel.relaxation_scale < asph_snow.relaxation_scale);
        assert!(asph_slick.compound.lateral_peak_scale < asph_gravel.compound.lateral_peak_scale);
        assert!(asph_gravel.compound.lateral_peak_scale < asph_snow.compound.lateral_peak_scale);
        assert!(asph_snow.compound.braking_gain_scale < asph_gravel.compound.braking_gain_scale);
        assert!(asph_gravel.compound.braking_gain_scale < asph_slick.compound.braking_gain_scale);
        assert!(asph_slick.rolling_resistance_scale < asph_gravel.rolling_resistance_scale);
        assert!(asph_gravel.rolling_resistance_scale < asph_mud.rolling_resistance_scale);

        // Loose-ground shear & plowing: WetMud > DryGravel > DryTarmac
        let grav_slick = resolve_interaction(SurfaceKind::Gravel, Tires::DryTarmac, 0.0);
        let grav_gravel = resolve_interaction(SurfaceKind::Gravel, Tires::DryGravel, 0.0);
        let grav_mud = resolve_interaction(SurfaceKind::Gravel, Tires::WetMud, 0.0);
        assert!(grav_mud.tread_shear > grav_gravel.tread_shear);
        assert!(grav_gravel.tread_shear > grav_slick.tread_shear * 2.0);
        assert!(grav_mud.plowing > grav_gravel.plowing);
        assert!(grav_gravel.plowing > grav_slick.plowing);
    }

    #[test]
    fn wetness_and_speed_transitions_are_continuous_and_finite() {
        let all_kinds = [
            SurfaceKind::Asphalt,
            SurfaceKind::Road,
            SurfaceKind::Rock,
            SurfaceKind::Gravel,
            SurfaceKind::Soil,
            SurfaceKind::SoilGrassEdge,
            SurfaceKind::Grass,
            SurfaceKind::Mud,
            SurfaceKind::ShallowWater,
            SurfaceKind::DeepWater,
            SurfaceKind::PackedSnow,
            SurfaceKind::GrainySnow,
            SurfaceKind::Ice,
            SurfaceKind::SnowBank,
            SurfaceKind::SnowField,
            SurfaceKind::SnowScrub,
            SurfaceKind::Default,
        ];
        for &tires in &Tires::ALL {
            for &kind in &all_kinds {
                let mut prev = resolve_interaction(kind, tires, 0.0);
                for step in 1..=20 {
                    let w = step as f32 / 20.0;
                    let cur = resolve_interaction(kind, tires, w);
                    assert!(cur.grip.is_finite() && cur.grip > 0.0);
                    assert!(cur.grip <= prev.grip + 1e-6, "{tires:?} {kind:?} w={w}: grip increased");
                    assert!(
                        (prev.grip - cur.grip) < 0.06,
                        "{tires:?} {kind:?} w={w}: step too steep ({} -> {})",
                        prev.grip,
                        cur.grip
                    );
                    assert!(
                        (cur.compound.lateral_falloff_level - prev.compound.lateral_falloff_level)
                            .abs()
                            < 0.04,
                        "{tires:?} {kind:?} w={w}: compound falloff jump"
                    );
                    prev = cur;
                }
                let wet = resolve_interaction(kind, tires, 1.0);
                let mut prev_h = 1.0_f32;
                for s in 0..=55 {
                    let h = hydroplane_grip_scale(
                        wet.water_depth,
                        wet.water_evacuation,
                        s as f32,
                        1.0,
                        1.0,
                    );
                    assert!(h.is_finite() && (0.38..=1.0).contains(&h));
                    assert!(h <= prev_h + 1e-6);
                    assert!(prev_h - h < 0.06, "{tires:?} {kind:?} v={s}: hydro jump {prev_h}->{h}");
                    prev_h = h;
                }
            }
        }
    }

    #[test]
    fn matrix_markdown_prints_complete_audit_table() {
        let md = format_markdown_matrix();
        for &tires in &Tires::ALL {
            assert!(md.contains(tire_spec(tires).label), "missing {:?}", tires);
        }
        for &kind in &AUDIT_SURFACES {
            assert!(md.contains(surface_spec(kind).label), "missing {:?}", kind);
        }
        println!("{md}");
    }
}
