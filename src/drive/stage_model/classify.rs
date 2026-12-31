use std::{collections::BTreeMap, ops::Range, sync::OnceLock};

use glam::*;

use super::StageVertex;
use crate::drive::{obstacles::Obstacles, poles::PoleProfile, texture_mask::TextureMask};

const FOREST_TRUNKS_JSON: &str = include_str!("../../../data/forest_trunks.json");

fn forest_trunk_metadata() -> &'static BTreeMap<String, Vec<[u32; 2]>> {
    static TABLE: OnceLock<BTreeMap<String, Vec<[u32; 2]>>> = OnceLock::new();
    TABLE.get_or_init(|| {
        serde_json::from_str(FOREST_TRUNKS_JSON).expect("data/forest_trunks.json valide")
    })
}

pub(super) fn is_shrub(name: &str) -> bool {
    name.starts_with("shr_") || name.starts_with("bsh_")
}

pub(super) fn is_folding_bollard(name: &str) -> bool {
    matches!(name, "bol_bw1a" | "bol_bwa" | "bol_w1" | "pst_1a" | "con_rd1")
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
    fn folding_bollard_matches_only_light_roadside_delineators() {
        for name in ["bol_bw1a", "bol_bwa", "bol_w1", "pst_1a", "con_rd1"] {
            assert!(is_folding_bollard(name), "expected {name} to be a folding bollard");
        }
        for name in [
            "stn_bl1a",
            "bol_th1",
            "bld_p1a",
            "tsn_gw1a",
            "rsn_st1c",
            "tre_ok1a",
        ] {
            assert!(!is_folding_bollard(name), "did not expect {name} to be a folding bollard");
        }
    }
}
