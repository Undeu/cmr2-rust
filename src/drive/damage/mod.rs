mod mechanical_damage;
mod shell_deformation;
mod virtual_modules;

#[cfg(test)]
mod tests;

pub(crate) use mechanical_damage::{DamageEffects, DamageState};
pub(crate) use shell_deformation::ShellDeformation;
pub(crate) use virtual_modules::VirtualModule;

use glam::*;
use serde::{Deserialize, Serialize};

pub(crate) const PART_COUNT: usize = 12;

/// FIA homologated reference mass (Peugeot 206 WRC, kg).
pub(crate) const REF_MASS_KG: f32 = 1230.0;

/// The 12 original CMR2 repair categories, matching `frontend::menu::PARTS`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
#[repr(usize)]
pub(crate) enum PartId {
    Tyres = 0,
    Gear = 1,
    Turbo = 2,
    Susp = 3,
    Differ = 4,
    Brakes = 5,
    Body = 6,
    Steer = 7,
    Elec = 8,
    Exhaust = 9,
    Drive = 10,
    Axles = 11,
}

impl PartId {
    pub const ALL: [Self; PART_COUNT] = [
        Self::Tyres,
        Self::Gear,
        Self::Turbo,
        Self::Susp,
        Self::Differ,
        Self::Brakes,
        Self::Body,
        Self::Steer,
        Self::Elec,
        Self::Exhaust,
        Self::Drive,
        Self::Axles,
    ];

    pub fn index(self) -> usize {
        self as usize
    }

    /// Base repair duration in minutes for 100% damage on this component.
    pub fn max_repair_minutes(self) -> u32 {
        match self {
            Self::Tyres => 8,
            Self::Gear => 24,
            Self::Turbo => 20,
            Self::Susp => 18,
            Self::Differ => 20,
            Self::Brakes => 12,
            Self::Body => 16,
            Self::Steer => 14,
            Self::Elec => 14,
            Self::Exhaust => 10,
            Self::Drive => 22,
            Self::Axles => 18,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub(crate) enum Difficulty {
    Novice = 0,
    #[default]
    Intermediate = 1,
    Expert = 2,
}

impl Difficulty {
    /// Mechanical damage multiplier by difficulty level.
    pub fn damage_scale(self) -> f32 {
        match self {
            Self::Novice => 0.65,
            Self::Intermediate => 1.00,
            Self::Expert => 1.60,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct ImpactDeformation {
    pub total_displacement_m: f32,
    pub front: f32,
    pub rear: f32,
    pub left: f32,
    pub right: f32,
    pub top: f32,
    pub under: f32,
    pub part_shares: [f32; PART_COUNT],
    pub corner_shares: [f32; 4],
    pub mech_coupling: f32,
    pub side_bias: f32,
}

impl Default for ImpactDeformation {
    fn default() -> Self {
        Self {
            total_displacement_m: 0.0,
            front: 0.0,
            rear: 0.0,
            left: 0.0,
            right: 0.0,
            top: 0.0,
            under: 0.0,
            part_shares: [0.0; PART_COUNT],
            corner_shares: [0.0; 4],
            mech_coupling: 0.0,
            side_bias: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum ShellLayer {
    Exterior,
    Rollcage,
    Interior,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum VehicleArchitecture {
    #[default]
    FrontEngineAwd,
    MidRearAwd,
    MidRearRwd,
    FrontEngineRwd,
    FrontEngineFwd,
}

impl VehicleArchitecture {
    pub(in crate::drive) fn from_layout_and_cg(
        layout: super::powertrain::DriveLayout,
        cg_z: f32,
        mid_axle_z: f32,
    ) -> Self {
        match layout {
            super::powertrain::DriveLayout::Awd => {
                if cg_z <= mid_axle_z {
                    Self::MidRearAwd
                } else {
                    Self::FrontEngineAwd
                }
            }
            super::powertrain::DriveLayout::Fwd => Self::FrontEngineFwd,
            super::powertrain::DriveLayout::Rwd => {
                if cg_z <= mid_axle_z {
                    Self::MidRearRwd
                } else {
                    Self::FrontEngineRwd
                }
            }
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) enum VolumeShape {
    /// Axis-aligned box in car-local coordinates.
    Box { min: Vec3, max: Vec3 },
    /// Capsule (line segment `a..b` inflated by `radius`), ideal for shafts, pipes, struts, rack.
    Capsule { a: Vec3, b: Vec3, radius: f32 },
    /// Cylinder aligned along the local X axle, ideal for wheels/tyres and brake discs.
    CylinderX {
        center: Vec3,
        radius: f32,
        half_width: f32,
    },
}

impl VolumeShape {
    /// Exact Euclidean signed distance from `p` to the volume's surface in meters
    /// (`<= 0.0` inside the volume, `> 0.0` outside).
    pub fn signed_distance(self, p: Vec3) -> f32 {
        match self {
            Self::Box { min, max } => {
                let center = (min + max) * 0.5;
                let half = ((max - min) * 0.5).max(Vec3::splat(1e-4));
                let q = (p - center).abs() - half;
                q.max(Vec3::ZERO).length() + q.x.max(q.y).max(q.z).min(0.0)
            }
            Self::Capsule { a, b, radius } => {
                let ab = b - a;
                let len_sq = ab.length_squared();
                let t = if len_sq > 1e-8 {
                    ((p - a).dot(ab) / len_sq).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                (p - (a + ab * t)).length() - radius
            }
            Self::CylinderX {
                center,
                radius,
                half_width,
            } => {
                let rel = p - center;
                let dx = rel.x.abs() - half_width;
                let dr = vec2(rel.y, rel.z).length() - radius;
                vec2(dx.max(0.0), dr.max(0.0)).length() + dx.max(dr).min(0.0)
            }
        }
    }
}

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields)]
pub(crate) struct DamageThresholdsSpec {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub shell_yield_j: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mechanical_energy_scale: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub survival_cell_stiffness: Option<f32>,
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub(crate) enum VolumeShapeSpec {
    Box {
        min: [f32; 3],
        max: [f32; 3],
    },
    Capsule {
        a: [f32; 3],
        b: [f32; 3],
        radius: f32,
    },
    CylinderX {
        center: [f32; 3],
        radius: f32,
        half_width: f32,
    },
}

impl VolumeShapeSpec {
    pub(crate) fn to_volume_shape(self) -> VolumeShape {
        match self {
            Self::Box { min, max } => VolumeShape::Box {
                min: Vec3::from_array(min),
                max: Vec3::from_array(max),
            },
            Self::Capsule { a, b, radius } => VolumeShape::Capsule {
                a: Vec3::from_array(a),
                b: Vec3::from_array(b),
                radius,
            },
            Self::CylinderX {
                center,
                radius,
                half_width,
            } => VolumeShape::CylinderX {
                center: Vec3::from_array(center),
                radius,
                half_width,
            },
        }
    }
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct VirtualModuleSpec {
    pub name: String,
    pub part: PartId,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub corner: Option<usize>,
    pub shape: VolumeShapeSpec,
    pub falloff_m: f32,
    pub weight: f32,
}

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields)]
pub(crate) struct DamageSpec {
    pub replace_default_modules: bool,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub virtual_modules: Vec<VirtualModuleSpec>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub thresholds: Option<DamageThresholdsSpec>,
}

impl DamageSpec {
    pub(crate) fn validate(&self) -> crate::Result<()> {
        if let Some(t) = &self.thresholds {
            if let Some(v) = t.shell_yield_j
                && (!v.is_finite() || v <= 0.0)
            {
                return Err("damage.thresholds.shell_yield_j doit être > 0".into());
            }
            if let Some(v) = t.mechanical_energy_scale
                && (!v.is_finite() || v <= 0.0)
            {
                return Err("damage.thresholds.mechanical_energy_scale doit être > 0".into());
            }
            if let Some(v) = t.survival_cell_stiffness
                && (!v.is_finite() || v <= 0.0)
            {
                return Err("damage.thresholds.survival_cell_stiffness doit être > 0".into());
            }
        }
        for m in &self.virtual_modules {
            if m.name.trim().is_empty() {
                return Err("damage.virtual_modules[].name ne peut pas être vide".into());
            }
            if let Some(c) = m.corner
                && c >= 4
            {
                return Err(format!("damage.virtual_modules[{}].corner hors 0..=3", m.name).into());
            }
            if !m.falloff_m.is_finite() || m.falloff_m <= 0.0 {
                return Err(format!("damage.virtual_modules[{}].falloff_m doit être > 0", m.name).into());
            }
            if !m.weight.is_finite() || m.weight < 0.0 {
                return Err(format!("damage.virtual_modules[{}].weight doit être >= 0", m.name).into());
            }
            match m.shape {
                VolumeShapeSpec::Box { min, max } => {
                    if (0..3).any(|i| !min[i].is_finite() || !max[i].is_finite() || min[i] > max[i]) {
                        return Err(format!("damage.virtual_modules[{}].shape.box invalide", m.name).into());
                    }
                }
                VolumeShapeSpec::Capsule { a, b, radius } => {
                    if a.iter().chain(b.iter()).any(|v| !v.is_finite())
                        || !radius.is_finite()
                        || radius <= 0.0
                    {
                        return Err(format!("damage.virtual_modules[{}].shape.capsule invalide", m.name).into());
                    }
                }
                VolumeShapeSpec::CylinderX {
                    center,
                    radius,
                    half_width,
                } => {
                    if center.iter().any(|v| !v.is_finite())
                        || !radius.is_finite()
                        || radius <= 0.0
                        || !half_width.is_finite()
                        || half_width <= 0.0
                    {
                        return Err(format!("damage.virtual_modules[{}].shape.cylinder_x invalide", m.name).into());
                    }
                }
            }
        }
        Ok(())
    }
}
