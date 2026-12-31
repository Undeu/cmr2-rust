use std::{collections::BTreeMap, ops::Range, sync::OnceLock};

use glam::*;

use super::StageVertex;
use crate::drive::{
    dynamic_body::{BodyShape, CompliantSpec},
    obstacles::Obstacles,
    poles::PoleProfile,
    texture_mask::TextureMask,
};

const FOREST_TRUNKS_JSON: &str = include_str!("../../../data/forest_trunks.json");

fn forest_trunk_metadata() -> &'static BTreeMap<String, Vec<[u32; 2]>> {
    static TABLE: OnceLock<BTreeMap<String, Vec<[u32; 2]>>> = OnceLock::new();
    TABLE.get_or_init(|| {
        serde_json::from_str(FOREST_TRUNKS_JSON).expect("data/forest_trunks.json valide")
    })
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(in crate::drive) enum PropMaterial {
    Plastic,
    SheetMetal,
    Wood,
    Concrete,
    Straw,
    Rubber,
    HollowMetal,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(in crate::drive) enum PropAnchorMode {
    Mobile,
    Breakaway {
        break_impulse: f32,
        break_energy_j: f32,
        flex_max_rad: f32,
    },
    AnchoredHeavy {
        uproot_impulse: f32,
        uproot_energy_j: f32,
    },
}

#[derive(Clone, Copy, Debug)]
pub(in crate::drive) struct DynamicPropSpec {
    pub origin: Vec3,
    pub rotation: Quat,
    pub shape: BodyShape,
    pub mass_kg: f32,
    pub friction: f32,
    pub restitution: f32,
    pub aero_area_cd: f32,
    pub compliant: Option<CompliantSpec>,
    pub material: PropMaterial,
    pub anchor: PropAnchorMode,
    pub color_srgb: Option<crate::gfx::Color>,
}

pub(super) fn is_shrub(name: &str) -> bool {
    name.starts_with("shr_") || name.starts_with("bsh_")
}

pub(super) fn is_folding_sign(name: &str) -> bool {
    name.starts_with("tsn_") || name.starts_with("sgn_chv") || name == "sgn_bs1a"
}

fn horizontal_obb(faces: &[(&String, [StageVertex; 3])], min: Vec3, max: Vec3) -> (Vec3, Quat, Vec3) {
    let mut best_len_sq = 0.0_f32;
    let mut best_dir = Vec3::Z;
    for (_, tri) in faces {
        for (a, b) in [(tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])] {
            if (a.position.y - b.position.y).abs() < 0.05 {
                let d = (b.position - a.position).with_y(0.0);
                let l2 = d.length_squared();
                if l2 > best_len_sq {
                    best_len_sq = l2;
                    best_dir = d;
                }
            }
        }
    }
    let forward = best_dir.try_normalize().unwrap_or(Vec3::Z);
    let right = Vec3::Y.cross(forward).normalize_or_zero();
    let mut p0_min = f32::INFINITY;
    let mut p0_max = f32::NEG_INFINITY;
    let mut p1_min = f32::INFINITY;
    let mut p1_max = f32::NEG_INFINITY;
    for (_, tri) in faces {
        for v in tri {
            let p0 = v.position.dot(right);
            let p1 = v.position.dot(forward);
            p0_min = p0_min.min(p0);
            p0_max = p0_max.max(p0);
            p1_min = p1_min.min(p1);
            p1_max = p1_max.max(p1);
        }
    }
    let mid_p0 = 0.5 * (p0_min + p0_max);
    let mid_p1 = 0.5 * (p1_min + p1_max);
    let mid_y = 0.5 * (min.y + max.y);
    let origin = right * mid_p0 + forward * mid_p1 + Vec3::Y * mid_y;
    let half = vec3(
        ((p0_max - p0_min) * 0.5).max(0.04),
        ((max.y - min.y) * 0.5).max(0.04),
        ((p1_max - p1_min) * 0.5).max(0.04),
    );
    let rot = Quat::from_mat3(&Mat3::from_cols(right, Vec3::Y, forward)).normalize();
    (origin, rot, half)
}

fn horizontal_cylinder_from_cap_texture(
    faces: &[(&String, [StageVertex; 3])],
    cap_texture: &str,
    min: Vec3,
    max: Vec3,
) -> (Vec3, Quat, f32, f32) {
    let origin = (min + max) * 0.5;
    let mut axis_sum = Vec3::ZERO;
    for (name, tri) in faces {
        if name.as_str() == cap_texture {
            let fn_ = (tri[1].position - tri[0].position)
                .cross(tri[2].position - tri[0].position)
                .with_y(0.0)
                .normalize_or_zero();
            if fn_.length_squared() > 0.25 {
                let aligned = if axis_sum.length_squared() > 0.01 && fn_.dot(axis_sum) < 0.0 {
                    -fn_
                } else {
                    fn_
                };
                axis_sum += aligned;
            }
        }
    }
    let axis = axis_sum.try_normalize().unwrap_or(Vec3::X);
    let mut along_min = f32::INFINITY;
    let mut along_max = f32::NEG_INFINITY;
    let mut max_r = 0.0_f32;
    for (_, tri) in faces {
        for v in tri {
            let rel = v.position - origin;
            let along = rel.dot(axis);
            along_min = along_min.min(along);
            along_max = along_max.max(along);
            let radial = (rel - axis * along).length();
            max_r = max_r.max(radial);
        }
    }
    let half_h = ((along_max - along_min) * 0.5).max(0.25);
    let radius = max_r.max(0.25);
    let rot = if axis.dot(Vec3::Y).abs() > 0.999 {
        Quat::IDENTITY
    } else {
        Quat::from_rotation_arc(Vec3::Y, axis).normalize()
    };
    (origin, rot, radius, half_h)
}

fn vertical_cylinder(min: Vec3, max: Vec3) -> (Vec3, Quat, f32, f32) {
    let size = max - min;
    let origin = (min + max) * 0.5;
    let radius = (size.x.max(size.z) * 0.5).max(0.06);
    let half_h = (size.y * 0.5).max(0.10);
    (origin, Quat::IDENTITY, radius, half_h)
}

/// Classifies a placed non-billboard object using its real texture names, UV ranges, and mesh geometry.
pub(super) fn classify_placed_prop(
    faces: &[(&String, [StageVertex; 3])],
) -> Option<DynamicPropSpec> {
    if faces.is_empty() {
        return None;
    }
    let mut min = Vec3::splat(f32::INFINITY);
    let mut max = Vec3::splat(f32::NEG_INFINITY);
    let mut sum_u = 0.0_f32;
    let mut count_v = 0u32;
    for (_, tri) in faces {
        for v in tri {
            min = min.min(v.position);
            max = max.max(v.position);
            sum_u += v.uv.x;
            count_v += 1;
        }
    }
    let size = max - min;
    let max_xz = size.x.max(size.z);
    let max_dim = max_xz.max(size.y);
    let mean_u = if count_v > 0 {
        sum_u / count_v as f32
    } else {
        0.5
    };
    let all_match = |pred: fn(&str) -> bool| faces.iter().all(|(n, _)| pred(n.as_str()));

    // 1. Lightweight plastic delineators & bollards (bol_bw1a, bol_bwa, bol_w1, con_rd1).
    // Guard excludes anomalous giant meshes (e.g. 24 m `bol_w1` in `cha05`).
    if all_match(|n| matches!(n, "bol_bw1a" | "bol_bwa" | "bol_w1" | "con_rd1")) {
        if !(0.2..=2.5).contains(&size.y) || max_xz > 0.60 {
            return None;
        }
        let (origin, rotation, half) = horizontal_obb(faces, min, max);
        let mass_kg = (size.y * 2.6 + 0.5).clamp(2.0, 5.0);
        return Some(DynamicPropSpec {
            origin,
            rotation,
            shape: BodyShape::Box {
                half_extents: vec3(half.x.max(0.06), half.y, half.z.max(0.06)),
            },
            mass_kg,
            friction: 0.48,
            restitution: 0.25,
            aero_area_cd: (size.y * max_xz * 1.1).clamp(0.18, 0.55),
            compliant: None,
            material: PropMaterial::Plastic,
            anchor: PropAnchorMode::Breakaway {
                break_impulse: 45.0,
                break_energy_j: 110.0,
                flex_max_rad: 0.22,
            },
            color_srgb: None,
        });
    }

    // 2. Dual-material atlas `pst_1a`:
    //    - u < 0.5 (e.g. uk02): dark timber post -> Wood breakaway
    //    - u >= 0.5 (e.g. uk03, uk02, cha08, ken11): grey concrete/stone bollard -> Concrete anchored heavy
    if all_match(|n| n == "pst_1a") {
        if !(0.2..=2.5).contains(&size.y) || max_xz > 0.80 {
            return None;
        }
        let (origin, rotation, half) = horizontal_obb(faces, min, max);
        let vol = (half.x * 2.0 * half.y * 2.0 * half.z * 2.0).max(0.008);
        if mean_u < 0.5 {
            let mass_kg = (vol * 580.0).clamp(16.0, 48.0);
            return Some(DynamicPropSpec {
                origin,
                rotation,
                shape: BodyShape::Box { half_extents: half },
                mass_kg,
                friction: 0.65,
                restitution: 0.14,
                aero_area_cd: 0.22,
                compliant: None,
                material: PropMaterial::Wood,
                anchor: PropAnchorMode::Breakaway {
                    break_impulse: 4_500.0,
                    break_energy_j: 2_800.0,
                    flex_max_rad: 0.08,
                },
                color_srgb: None,
            });
        } else {
            let mass_kg = (vol * 2_300.0).clamp(100.0, 420.0);
            let is_tall = size.y > 1.0;
            return Some(DynamicPropSpec {
                origin,
                rotation,
                shape: BodyShape::Box { half_extents: half },
                mass_kg,
                friction: 0.78,
                restitution: 0.10,
                aero_area_cd: 0.15,
                compliant: None,
                material: PropMaterial::Concrete,
                anchor: PropAnchorMode::AnchoredHeavy {
                    uproot_impulse: if is_tall { 28_000.0 } else { 19_000.0 },
                    uproot_energy_j: if is_tall { 35_000.0 } else { 22_000.0 },
                },
                color_srgb: None,
            });
        }
    }

    // 3. Heavy concrete bollard `bol_th1` (Sweden, Ø 0.52 x 1.22 m).
    if all_match(|n| n == "bol_th1") {
        if !(0.4..=2.5).contains(&size.y) || max_xz > 0.90 {
            return None;
        }
        let (origin, rotation, radius, half_h) = vertical_cylinder(min, max);
        let vol = std::f32::consts::PI * radius * radius * half_h * 2.0;
        let mass_kg = (vol * 2_300.0).clamp(320.0, 650.0);
        return Some(DynamicPropSpec {
            origin,
            rotation,
            shape: BodyShape::Cylinder {
                radius,
                half_height: half_h,
            },
            mass_kg,
            friction: 0.80,
            restitution: 0.08,
            aero_area_cd: 0.25,
            compliant: None,
            material: PropMaterial::Concrete,
            anchor: PropAnchorMode::AnchoredHeavy {
                uproot_impulse: 32_000.0,
                uproot_energy_j: 40_000.0,
            },
            color_srgb: None,
        });
    }

    // 4. Lightweight rally timing/sector boards `rsn_*` (excluding giant 6-9 m gantries `rsn_sd*`).
    if all_match(|n| n.starts_with("rsn_") && !n.starts_with("rsn_sd")) {
        if size.y > 2.5 || max_xz > 2.5 {
            return None;
        }
        let (origin, rotation, half) = horizontal_obb(faces, min, max);
        return Some(DynamicPropSpec {
            origin,
            rotation,
            shape: BodyShape::Box {
                half_extents: vec3(half.x.max(0.06), half.y.max(0.08), half.z.max(0.06)),
            },
            mass_kg: 3.5,
            friction: 0.52,
            restitution: 0.22,
            aero_area_cd: 0.85,
            compliant: None,
            material: PropMaterial::SheetMetal,
            anchor: PropAnchorMode::Breakaway {
                break_impulse: 55.0,
                break_energy_j: 120.0,
                flex_max_rad: 0.12,
            },
            color_srgb: None,
        });
    }

    // 5. Rectangular hay bales `hay_ba1a/b/c` (compliant straw, excludes giant hay stacks `hay_st1*`).
    if all_match(|n| n.starts_with("hay_ba")) {
        if max_dim > 3.5 || size.y < 0.25 {
            return None;
        }
        let (origin, rotation, half) = horizontal_obb(faces, min, max);
        let vol = (half.x * 2.0 * half.y * 2.0 * half.z * 2.0).max(0.3);
        let mass_kg = (vol * 130.0).clamp(90.0, 260.0);
        return Some(DynamicPropSpec {
            origin,
            rotation,
            shape: BodyShape::Box { half_extents: half },
            mass_kg,
            friction: 0.88,
            restitution: 0.05,
            aero_area_cd: (size.y * max_xz * 0.9).clamp(0.8, 2.2),
            compliant: Some(CompliantSpec::STRAW),
            material: PropMaterial::Straw,
            anchor: PropAnchorMode::Mobile,
            color_srgb: None,
        });
    }

    // 6. Round rolling hay bales `hay_ro1a/b` (horizontal cylinder with axis from `hay_ro1a` circular caps).
    if all_match(|n| n.starts_with("hay_ro")) {
        if max_dim > 3.5 || size.y < 0.6 {
            return None;
        }
        let (origin, rotation, radius, half_h) =
            horizontal_cylinder_from_cap_texture(faces, "hay_ro1a", min, max);
        let vol = std::f32::consts::PI * radius * radius * half_h * 2.0;
        let mass_kg = (vol * 135.0).clamp(380.0, 580.0);
        return Some(DynamicPropSpec {
            origin,
            rotation,
            shape: BodyShape::Cylinder {
                radius,
                half_height: half_h,
            },
            mass_kg,
            friction: 0.82,
            restitution: 0.05,
            aero_area_cd: (radius * 2.0 * half_h * 1.4).clamp(1.2, 2.8),
            compliant: Some(CompliantSpec::STRAW),
            material: PropMaterial::Straw,
            anchor: PropAnchorMode::Mobile,
            color_srgb: None,
        });
    }

    // 7. Tire stacks `tyr_st1a/b/c` (UK 11, compliant rubber).
    if all_match(|n| n.starts_with("tyr_st")) {
        if max_dim > 2.5 || size.y < 0.25 {
            return None;
        }
        let (origin, rotation, radius, half_h) = vertical_cylinder(min, max);
        let mass_kg = (size.y * 35.0).clamp(15.0, 48.0);
        return Some(DynamicPropSpec {
            origin,
            rotation,
            shape: BodyShape::Cylinder {
                radius,
                half_height: half_h,
            },
            mass_kg,
            friction: 0.85,
            restitution: 0.26,
            aero_area_cd: (size.y * radius * 1.6).clamp(0.3, 1.0),
            compliant: Some(CompliantSpec::RUBBER),
            material: PropMaterial::Rubber,
            anchor: PropAnchorMode::Mobile,
            color_srgb: None,
        });
    }

    // 8. Hollow metal drums `drm_rh1a`, `drm_sn1a` (Sweden) and blue barrels `bar_blua/b/c` (Kenya).
    if all_match(|n| matches!(n, "drm_rh1a" | "drm_sn1a")) {
        if max_dim > 1.8 || size.y < 0.4 {
            return None;
        }
        let (origin, rotation, radius, half_h) = vertical_cylinder(min, max);
        return Some(DynamicPropSpec {
            origin,
            rotation,
            shape: BodyShape::Cylinder {
                radius,
                half_height: half_h,
            },
            mass_kg: 22.0,
            friction: 0.50,
            restitution: 0.28,
            aero_area_cd: 0.52,
            compliant: None,
            material: PropMaterial::HollowMetal,
            anchor: PropAnchorMode::Mobile,
            color_srgb: None,
        });
    }
    if all_match(|n| matches!(n, "bar_blua" | "bar_blub" | "bar_bluc")) {
        if max_dim > 2.4 || size.y < 0.6 {
            return None;
        }
        let (origin, rotation, radius, half_h) = vertical_cylinder(min, max);
        return Some(DynamicPropSpec {
            origin,
            rotation,
            shape: BodyShape::Cylinder {
                radius,
                half_height: half_h,
            },
            mass_kg: 45.0,
            friction: 0.55,
            restitution: 0.24,
            aero_area_cd: 0.95,
            compliant: None,
            material: PropMaterial::HollowMetal,
            anchor: PropAnchorMode::Mobile,
            color_srgb: None,
        });
    }

    // 9. Wooden cable reels `bar_er1a/b` (Sweden, excludes giant 3 m reel in swe05).
    if all_match(|n| matches!(n, "bar_er1a" | "bar_er1b")) {
        if max_dim > 2.2 || size.y < 0.6 {
            return None;
        }
        let (origin, rotation, radius, half_h) =
            horizontal_cylinder_from_cap_texture(faces, "bar_er1a", min, max);
        let vol = std::f32::consts::PI * radius * radius * half_h * 2.0;
        let mass_kg = (vol * 580.0 * 0.14).clamp(120.0, 240.0);
        return Some(DynamicPropSpec {
            origin,
            rotation,
            shape: BodyShape::Cylinder {
                radius,
                half_height: half_h,
            },
            mass_kg,
            friction: 0.68,
            restitution: 0.12,
            aero_area_cd: 1.1,
            compliant: None,
            material: PropMaterial::Wood,
            anchor: PropAnchorMode::Mobile,
            color_srgb: None,
        });
    }

    // 10. Wooden slatted crates `wd_box1a/b` and picnic tables `tbl_wd1a`.
    if all_match(|n| matches!(n, "wd_box1a" | "wd_box1b")) {
        if max_dim > 3.0 {
            return None;
        }
        let (origin, rotation, half) = horizontal_obb(faces, min, max);
        let vol = (half.x * 2.0 * half.y * 2.0 * half.z * 2.0).max(0.5);
        let mass_kg = (vol * 550.0 * 0.07).clamp(55.0, 110.0);
        return Some(DynamicPropSpec {
            origin,
            rotation,
            shape: BodyShape::Box { half_extents: half },
            mass_kg,
            friction: 0.65,
            restitution: 0.14,
            aero_area_cd: 1.6,
            compliant: None,
            material: PropMaterial::Wood,
            anchor: PropAnchorMode::Mobile,
            color_srgb: None,
        });
    }
    if all_match(|n| n == "tbl_wd1a") {
        if max_dim > 3.8 || size.y > 1.8 {
            return None;
        }
        let (origin, rotation, half) = horizontal_obb(faces, min, max);
        let vol = (half.x * 2.0 * half.y * 2.0 * half.z * 2.0).max(1.0);
        let mass_kg = (vol * 550.0 * 0.04).clamp(60.0, 120.0);
        return Some(DynamicPropSpec {
            origin,
            rotation,
            shape: BodyShape::Box { half_extents: half },
            mass_kg,
            friction: 0.68,
            restitution: 0.12,
            aero_area_cd: 1.4,
            compliant: None,
            material: PropMaterial::Wood,
            anchor: PropAnchorMode::Mobile,
            color_srgb: None,
        });
    }

    None
}

pub(super) fn is_continuous_barrier(name: &str, backdrops: bool) -> bool {
    name.starts_with("fen_")
        || name.starts_with("arm_")
        || (backdrops && name.starts_with("ban_"))
}

pub(super) fn is_start_cable(name: &str) -> bool {
    name == "lgt_sm1b"
}

pub(super) fn pole_family(name: &str) -> Option<&'static str> {
    match name {
        "bld_p1a" | "bld_p1b" => Some("bld_p1"),
        "tel_pl1a" | "tel_pl1b" => Some("tel_pl1"),
        "ple_tl2a" | "ple_tl2b" | "ple_tl2c" | "ple_tl2d" => Some("ple_tl2"),
        "ple_lm1a" => Some("ple_lm1"),
        "tpl_f1a" => Some("tpl_f1"),
        _ => None,
    }
}

pub(super) fn pole_profile(family: &str) -> PoleProfile {
    match family {
        "ple_lm1" => PoleProfile::METAL_LAMP,
        "bld_p1" => PoleProfile::LIGHT_POST,
        _ => PoleProfile::TIMBER,
    }
}

pub(super) fn forest_trunk_columns(name: &str, mask: &TextureMask, u: Vec2) -> Vec<Range<u32>> {
    if let Some(columns) = forest_trunk_metadata().get(name) {
        return columns
            .iter()
            .map(|&[left, right]| left..right)
            .collect();
    }
    let alpha_runs = mask.trunk_runs(1.0, u);
    let span_cols = ((u.y - u.x).max(0.0) * mask.width() as f32).max(1.0);
    let opaque_wall = alpha_runs.len() == 1
        && (alpha_runs[0].end - alpha_runs[0].start) as f32 > span_cols * 0.85;
    if opaque_wall {
        let auto = mask.detect_opaque_trunk_columns(u);
        if !auto.is_empty() {
            return auto;
        }
    }
    alpha_runs
}

pub(super) fn forest_trunks(
    name: &str,
    mask: &TextureMask,
    triangle: [StageVertex; 3],
    obstacles: &mut Obstacles,
) {
    // One triangle of each forest panel contains the bottom edge (v = 1).
    let mut edge = triangle.iter().filter(|vertex| vertex.uv.y > 0.999);
    let (Some(&a), Some(&b)) = (edge.next(), edge.next()) else {
        return;
    };
    let (a, b) = if a.uv.x < b.uv.x { (a, b) } else { (b, a) };
    let width = b.uv.x - a.uv.x;
    if width <= 0.0 {
        return;
    }
    let ranges = forest_trunk_columns(name, mask, vec2(a.uv.x, b.uv.x));
    let point = |u: f32| {
        a.position
            .lerp(b.position, ((u - a.uv.x) / width).clamp(0.0, 1.0))
    };
    let height = triangle
        .iter()
        .map(|vertex| vertex.position.y)
        .fold(f32::NEG_INFINITY, f32::max)
        - a.position.y.max(b.position.y);
    for run in ranges {
        let left = point(mask.u(run.start));
        let right = point(mask.u(run.end));
        let radius = left.xz().distance(right.xz()) * 0.5;
        if radius > 0.0 && height > 0.0 {
            obstacles.insert_trunk((left + right) * 0.5, height, radius);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn box_faces<'a>(name: &'a String, min: Vec3, max: Vec3, u_range: (f32, f32)) -> Vec<(&'a String, [StageVertex; 3])> {
        let pts = [
            vec3(min.x, min.y, min.z),
            vec3(max.x, min.y, min.z),
            vec3(max.x, max.y, min.z),
            vec3(min.x, max.y, min.z),
            vec3(min.x, min.y, max.z),
            vec3(max.x, min.y, max.z),
            vec3(max.x, max.y, max.z),
            vec3(min.x, max.y, max.z),
        ];
        let v = |i: usize, u: f32| StageVertex {
            position: pts[i],
            normal: Vec3::Y,
            uv: vec2(u, 0.5),
        };
        let (u0, u1) = u_range;
        vec![
            (name, [v(0, u0), v(1, u1), v(2, u1)]),
            (name, [v(0, u0), v(2, u1), v(3, u0)]),
            (name, [v(4, u0), v(6, u1), v(5, u1)]),
            (name, [v(4, u0), v(7, u0), v(6, u1)]),
        ]
    }

    #[test]
    fn forest_trunk_metadata_loads_all_eight_finland_banks() {
        let meta = forest_trunk_metadata();
        assert_eq!(meta.len(), 8);
        assert_eq!(meta["tresh1ba"].len(), 9);
        assert_eq!(meta["tresh2bc"].len(), 6);
    }

    #[test]
    fn opaque_forest_backdrop_falls_back_to_automatic_column_detection() {
        // Synthetic 64x32 opaque backdrop with dark background and 2 bright vertical trunks.
        let (w, h) = (64u32, 32u32);
        let mut rgba = vec![0u8; (w * h * 4) as usize];
        for y in 0..h {
            for x in 0..w {
                let idx = ((y * w + x) * 4) as usize;
                let trunk = (12..16).contains(&x) || (44..48).contains(&x);
                let luma = if trunk { 180 } else { 30 };
                rgba[idx] = luma;
                rgba[idx + 1] = luma;
                rgba[idx + 2] = luma;
                rgba[idx + 3] = 255;
            }
        }
        let mask = TextureMask::from_rgba_for_test(w, h, &rgba);
        let cols = forest_trunk_columns("tresh_custom_unknown", &mask, vec2(0.0, 1.0));
        assert_eq!(cols.len(), 2, "expected 2 detected trunks, got {cols:?}");
        assert!(cols[0].start <= 12 && cols[0].end >= 16);
        assert!(cols[1].start <= 44 && cols[1].end >= 48);
    }

    #[test]
    fn pst_1a_atlas_splits_wood_and_concrete_by_uv_region() {
        let tex = "pst_1a".to_owned();
        let wood_faces = box_faces(&tex, vec3(-0.11, 0.0, -0.10), vec3(0.11, 1.01, 0.10), (0.0, 0.476));
        let wood = classify_placed_prop(&wood_faces).expect("uk02 wood post");
        assert_eq!(wood.material, PropMaterial::Wood);
        assert!(matches!(wood.anchor, PropAnchorMode::Breakaway { .. }));

        let concrete_faces = box_faces(&tex, vec3(-0.18, 0.0, -0.155), vec3(0.18, 0.53, 0.155), (0.524, 1.0));
        let concrete = classify_placed_prop(&concrete_faces).expect("uk03 concrete bollard");
        assert_eq!(concrete.material, PropMaterial::Concrete);
        assert!(concrete.mass_kg >= 100.0);
        assert!(matches!(concrete.anchor, PropAnchorMode::AnchoredHeavy { .. }));
    }

    #[test]
    fn dimension_guards_exclude_anomalous_giant_props_and_static_structures() {
        let bol_w1 = "bol_w1".to_owned();
        let giant_bollard = box_faces(&bol_w1, vec3(-0.12, 0.0, -0.12), vec3(0.12, 23.96, 0.12), (0.0, 1.0));
        assert!(classify_placed_prop(&giant_bollard).is_none());
        let small_bollard = box_faces(&bol_w1, vec3(-0.06, 0.0, -0.06), vec3(0.06, 0.44, 0.06), (0.0, 1.0));
        assert_eq!(classify_placed_prop(&small_bollard).unwrap().material, PropMaterial::Plastic);

        let hay_st = "hay_st1a".to_owned();
        let giant_stack = box_faces(&hay_st, vec3(-4.0, 0.0, -4.0), vec3(4.0, 5.0, 4.0), (0.0, 1.0));
        assert!(classify_placed_prop(&giant_stack).is_none());

        let rsn_sd = "rsn_sd1".to_owned();
        let gantry = box_faces(&rsn_sd, vec3(-1.5, 0.0, -1.5), vec3(1.5, 7.0, 1.5), (0.0, 1.0));
        assert!(classify_placed_prop(&gantry).is_none());

        let bar_er = "bar_er1a".to_owned();
        let giant_reel = box_faces(&bar_er, vec3(-1.5, 0.0, -1.5), vec3(1.5, 2.35, 1.5), (0.0, 1.0));
        assert!(classify_placed_prop(&giant_reel).is_none());

        let stn = "stn_bl1a".to_owned();
        let stone = box_faces(&stn, vec3(-0.32, 0.0, -0.32), vec3(0.32, 0.96, 0.32), (0.0, 1.0));
        assert!(classify_placed_prop(&stone).is_none());

        let bin = "bin_gna".to_owned();
        let dumpster = box_faces(&bin, vec3(-1.0, 0.0, -1.0), vec3(1.0, 2.0, 1.0), (0.0, 1.0));
        assert!(classify_placed_prop(&dumpster).is_none());
    }

    #[test]
    fn hay_bales_and_other_audited_materials_classify_accurately() {
        let hay_rect = "hay_ba1a".to_owned();
        let bale_faces = box_faces(&hay_rect, vec3(-0.9, 0.0, -0.7), vec3(0.9, 0.72, 0.7), (0.0, 1.0));
        let bale = classify_placed_prop(&bale_faces).unwrap();
        assert_eq!(bale.material, PropMaterial::Straw);
        assert_eq!(bale.anchor, PropAnchorMode::Mobile);
        assert!(bale.compliant.is_some());
        assert!((120.0..=260.0).contains(&bale.mass_kg));

        let tyr = "tyr_st1a".to_owned();
        let tyre_faces = box_faces(&tyr, vec3(-0.35, 0.0, -0.35), vec3(0.35, 1.2, 0.35), (0.0, 1.0));
        let tyre = classify_placed_prop(&tyre_faces).unwrap();
        assert_eq!(tyre.material, PropMaterial::Rubber);
        assert!(tyre.compliant.is_some());

        let drm = "drm_rh1a".to_owned();
        let drum = classify_placed_prop(&box_faces(&drm, vec3(-0.28, 0.0, -0.28), vec3(0.28, 0.85, 0.28), (0.0, 1.0))).unwrap();
        assert_eq!(drum.material, PropMaterial::HollowMetal);
        assert_eq!(drum.anchor, PropAnchorMode::Mobile);
        assert_eq!(drum.mass_kg, 22.0);
    }
}

