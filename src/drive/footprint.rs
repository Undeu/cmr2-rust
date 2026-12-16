use glam::*;
use serde::{Deserialize, Serialize};

use super::Tires;

#[derive(Clone, Copy, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Profile {
    pub tread_width_m: f32,
    pub crown_drop_m: f32,
    pub rubber_fraction: f32,
    // Accept the retired field in existing development profiles.
    #[serde(default, skip_serializing, rename = "pressure_grip_exponent")]
    _legacy_pressure_grip_exponent: Option<f32>,
}

impl Profile {
    pub fn for_tires(tires: Tires) -> Self {
        // Provisional dimensions and land ratios until the actual tires are measured.
        let (tread_width_m, rubber_fraction) = match tires {
            Tires::DryTarmac => (0.20, 0.90),
            Tires::WetTarmac => (0.20, 0.78),
            Tires::DryGravel => (0.17, 0.68),
            Tires::WetGravel => (0.17, 0.62),
            Tires::DryMud => (0.17, 0.56),
            Tires::WetMud => (0.17, 0.50),
            Tires::Snow => (0.15, 0.65),
        };
        Self {
            tread_width_m,
            crown_drop_m: 0.006,
            rubber_fraction,
            _legacy_pressure_grip_exponent: None,
        }
    }

    pub fn validate(&self) -> Result<(), String> {
        if !(0.10..=0.45).contains(&self.tread_width_m)
            || !(0.002..=0.020).contains(&self.crown_drop_m)
            || !(0.20..=1.0).contains(&self.rubber_fraction)
        {
            return Err("paramètre d’empreinte hors plage".into());
        }
        Ok(())
    }

    pub fn read(path: &std::path::Path) -> Result<Self, String> {
        let json = std::fs::read_to_string(path).map_err(|error| error.to_string())?;
        let profile: Self = serde_json::from_str(&json).map_err(|error| error.to_string())?;
        profile.validate()?;
        Ok(profile)
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct Footprint {
    pub length_m: f32,
    pub width_m: f32,
    pub area_m2: f32,
    pub rubber_area_m2: f32,
    pub pressure_pa: f32,
    pub lateral_offset_m: f32,
    pub pressure_center_m: f32,
    pub pressure_center_long_m: f32,
    pub compression_m: f32,
    pub projected_load_share: f32,
    pub surfaces: SurfaceShares,
    pub projected: bool,
}

impl Footprint {
    pub fn distributed(
        profile: Profile,
        radius: f32,
        compression: f32,
        camber: f32,
        load: f32,
    ) -> Option<(Self, PressureShape)> {
        let half_tread = 0.5 * profile.tread_width_m;
        if compression <= 0.0 {
            return None;
        }
        let curvature = profile.crown_drop_m / half_tread.powi(2);
        let crown_top = camber.tan() / (2.0 * curvature);
        let reach = (crown_top.powi(2) + compression / curvature).sqrt();
        let low = (crown_top - reach).max(-half_tread);
        let high = (crown_top + reach).min(half_tread);
        let middle = 0.5 * (low + high);
        let half_width = 0.5 * (high - low);
        let depth = |y: f32| compression + camber.tan() * y - curvature * y * y;
        let peak = depth(crown_top.clamp(low, high));
        let half_length = (2.0 * radius * peak).sqrt();
        if half_width * half_length <= 1e-8 {
            return None;
        }
        // Approximate the local tire profile by two curvatures. The compliant
        // tread exerts pressure proportional to its positive local deflection.
        let lateral_coefficient = half_width * (camber.tan() - 2.0 * curvature * middle);
        let mut shape = PressureShape {
            edge: [Vec2::ZERO; OUTLINE_POINTS],
            constant: depth(middle) / peak,
            linear: lateral_coefficient / peak,
            quadratic: -curvature * half_width.powi(2) / peak,
            area: 0.0,
            weight: 0.0,
        };
        for i in 0..=OUTLINE_SEGMENTS {
            // Cluster points near the ends of the curved outline.
            let y = -(std::f32::consts::PI * i as f32 / OUTLINE_SEGMENTS as f32).cos();
            let x = shape.pressure(vec2(0.0, y)).max(0.0).sqrt();
            shape.edge[i] = vec2(x, y);
            shape.edge[OUTLINE_POINTS - 1 - i] = vec2(-x, y);
        }
        let patch = shape.integrate(&shape.edge);
        shape.area = patch.area;
        shape.weight = patch.weight;
        let area = patch.area * half_width * half_length;
        Some((
            Self {
                length_m: 2.0 * half_length,
                width_m: 2.0 * half_width,
                area_m2: area,
                rubber_area_m2: area * profile.rubber_fraction,
                pressure_pa: load / area,
                lateral_offset_m: middle,
                pressure_center_m: middle + half_width * patch.moment.y / patch.weight,
                compression_m: compression,
                ..Self::default()
            },
            shape,
        ))
    }
}

const OUTLINE_SEGMENTS: usize = 8;
pub(super) const OUTLINE_POINTS: usize = (OUTLINE_SEGMENTS + 1) * 2;

pub(super) struct PressureShape {
    pub edge: [Vec2; OUTLINE_POINTS],
    constant: f32,
    linear: f32,
    quadratic: f32,
    pub area: f32,
    pub weight: f32,
}

#[derive(Default)]
pub(super) struct PressureIntegral {
    pub area: f32,
    pub weight: f32,
    pub moment: Vec2,
}

impl PressureShape {
    fn pressure(&self, point: Vec2) -> f32 {
        self.constant + point.y * (self.linear + self.quadratic * point.y) - point.x * point.x
    }

    pub fn integrate(&self, polygon: &[Vec2]) -> PressureIntegral {
        let mut integral = PressureIntegral::default();
        for edge in polygon[1..].windows(2) {
            let [a, b, c] = [polygon[0], edge[0], edge[1]];
            let area = (b - a).perp_dot(c - a).abs() * 0.5;
            let center = (a + b + c) / 3.0;
            // Degree-three triangle quadrature for pressure and its first moment.
            for (point, weight) in [
                (center, -9.0 / 16.0),
                (0.6 * a + 0.2 * (b + c), 25.0 / 48.0),
                (0.6 * b + 0.2 * (a + c), 25.0 / 48.0),
                (0.6 * c + 0.2 * (a + b), 25.0 / 48.0),
            ] {
                let weighted_pressure = area * weight * self.pressure(point);
                integral.weight += weighted_pressure;
                integral.moment += weighted_pressure * point;
            }
            integral.area += area;
        }
        integral
    }

    pub fn integrate_height(&self, polygon: &[Vec3], height_scale: f32) -> PressureIntegral {
        let mut integral = PressureIntegral::default();
        // Three Gauss-Legendre points on [0, 1] integrate the pressure times
        // linear height weight and its moment, including the triangle Jacobian.
        let reach = 0.5 * (3.0_f32 / 5.0).sqrt();
        let nodes = [
            (0.5 - reach, 5.0 / 18.0),
            (0.5, 4.0 / 9.0),
            (0.5 + reach, 5.0 / 18.0),
        ];
        for edge in polygon[1..].windows(2) {
            let [a, b, c] = [polygon[0], edge[0], edge[1]];
            let double_area = (b - a).truncate().perp_dot((c - a).truncate()).abs();
            for (u, wu) in nodes {
                for (v, wv) in nodes {
                    let point = a + u * (b - a) + (1.0 - u) * v * (c - a);
                    let weight = double_area * wu * wv * (1.0 - u);
                    let pressure = self.pressure(point.truncate()) * (1.0 - height_scale * point.z);
                    integral.weight += weight * pressure;
                    integral.moment += weight * pressure * point.truncate();
                }
            }
            integral.area += 0.5 * double_area;
        }
        integral
    }
}

pub(super) fn contact_length(free_radius: f32, loaded_radius: f32) -> f32 {
    2.0 * (free_radius.powi(2) - loaded_radius.powi(2))
        .max(0.0)
        .sqrt()
}

pub(super) const MAX_SURFACES: usize = 8;

#[derive(Clone, Copy, Default)]
pub(super) struct SurfaceShares {
    count: usize,
    parts: [(u16, f32); MAX_SURFACES],
}

impl SurfaceShares {
    pub fn as_slice(&self) -> &[(u16, f32)] {
        &self.parts[..self.count]
    }

    pub fn add(&mut self, id: u16, weight: f32) -> bool {
        if let Some((_, total)) = self.parts[..self.count]
            .iter_mut()
            .find(|part| part.0 == id)
        {
            *total += weight;
        } else if let Some(part) = self.parts.get_mut(self.count) {
            *part = (id, weight);
            self.count += 1;
        } else {
            return false;
        }
        true
    }

    pub fn normalize(&mut self) {
        let total = self.as_slice().iter().map(|part| part.1).sum::<f32>();
        for part in &mut self.parts[..self.count] {
            part.1 /= total;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distributed_pressure_integrates_the_footprint_and_tracks_the_loaded_shoulder() {
        let profile = Profile::for_tires(Tires::DryTarmac);
        let radius = 0.33;
        let depression = 0.003;
        let (flat, _) = Footprint::distributed(profile, radius, depression, 0.0, 1500.0).unwrap();
        let ellipse_area = std::f32::consts::PI * flat.width_m * flat.length_m * 0.25;
        assert!((flat.area_m2 / ellipse_area - 1.0).abs() < 0.03);
        assert!(flat.pressure_center_m.abs() < 1e-6);
        assert!((flat.pressure_pa * flat.area_m2 - 1500.0).abs() < 1e-3);
        let build = |angle| {
            Footprint::distributed(profile, radius, 0.012, angle, 4000.0)
                .unwrap()
                .0
        };
        let tilted = build(0.08);
        let mirrored = build(-0.08);
        assert!(tilted.pressure_center_m > tilted.lateral_offset_m);
        assert!(tilted.pressure_center_m < 0.5 * profile.tread_width_m);
        assert!((tilted.pressure_center_m + mirrored.pressure_center_m).abs() < 1e-6);
        assert!((tilted.area_m2 - mirrored.area_m2).abs() < 1e-6);
    }

    #[test]
    fn footprint_profile_json_roundtrip_and_validation() {
        let valid: Profile = serde_json::from_str(
            r#"{"tread_width_m": 0.21, "crown_drop_m": 0.007, "rubber_fraction": 0.85}"#,
        )
        .unwrap();
        assert!(valid.validate().is_ok());
        let json = serde_json::to_string(&valid).unwrap();
        let reparsed: Profile = serde_json::from_str(&json).unwrap();
        assert!((reparsed.crown_drop_m - 0.007).abs() < 1e-6);

        let out_of_range: Profile = serde_json::from_str(
            r#"{"tread_width_m": 0.05, "crown_drop_m": 0.007, "rubber_fraction": 0.85}"#,
        )
        .unwrap();
        assert!(out_of_range.validate().is_err());
    }
}
