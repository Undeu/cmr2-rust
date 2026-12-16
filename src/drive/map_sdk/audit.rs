use std::path::Path;

use crate::gfx::*;
use serde::Serialize;

use super::super::{BillboardBasis, terrain::is_road};
use super::loader::{Loaded, MapSpawn, load};
use crate::Result;

const AUDIT_STEP_M: f32 = 1.0;
const CROSS_STEP_M: f32 = 0.25;
const MAX_ROAD_HALF_WIDTH_M: f32 = 12.0;
const ROAD_STEP_LIMIT_M: f32 = 0.08;
const SHOULDER_DROP_WARN_M: f32 = 0.18;
const OVERLAP_WARN_MIN_M: f32 = 0.03;
const OVERLAP_ERR_MIN_M: f32 = 0.05;
const OVERPASS_CLEARANCE_M: f32 = 2.5;
const CLEARANCE_HALF_WIDTH_M: f32 = 1.05;
const CLEARANCE_MIN_Y_M: f32 = 0.28;
const CLEARANCE_MAX_Y_M: f32 = 1.85;
const FINDING_CLUSTER_M: f32 = 5.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum Severity {
    Error,
    Warning,
}

#[derive(Clone, Debug, Serialize)]
pub(crate) struct AuditFinding {
    pub severity: Severity,
    pub kind: &'static str,
    pub station_m: f32,
    pub lateral_offset_m: f32,
    pub position: [f32; 3],
    pub message: String,
}

#[derive(Clone, Debug, Serialize)]
pub(crate) struct AuditReport {
    pub id: String,
    pub name: String,
    pub length_m: f32,
    pub splits: usize,
    pub calls_count: usize,
    pub triangles_ground: usize,
    pub triangles_scenery: usize,
    pub triangles_collision: usize,
    pub utility_poles: usize,
    pub dominant_asphalt: bool,
    pub road_width_min_m: f32,
    pub road_width_mean_m: f32,
    pub road_width_max_m: f32,
    pub max_grade_pct: f32,
    pub max_camber_deg: f32,
    pub errors: usize,
    pub warnings: usize,
    pub findings: Vec<AuditFinding>,
}

fn push_clustered(findings: &mut Vec<AuditFinding>, candidate: AuditFinding) {
    if let Some(prev) = findings
        .iter()
        .rev()
        .take(8)
        .find(|f| f.kind == candidate.kind && (candidate.station_m - f.station_m).abs() < FINDING_CLUSTER_M)
    {
        if prev.severity == Severity::Error || candidate.severity == Severity::Warning {
            return;
        }
    }
    findings.push(candidate);
}

pub(super) fn audit_stage(loaded: &Loaded) -> AuditReport {
    let terrain = &loaded.data.terrain;
    let obstacles = loaded.data.obstacles.at(BillboardBasis::new(Vec3::Z));
    let track = &loaded.track;
    let total = track.length();
    let mut findings = Vec::new();

    let mut width_min = f32::INFINITY;
    let mut width_max = 0.0_f32;
    let mut width_sum = 0.0_f32;
    let mut width_samples = 0usize;
    let mut max_grade_pct = 0.0_f32;
    let mut max_camber_deg = 0.0_f32;

    // 1. Longitudinal fine-step check (every 0.25 m along centreline) to catch wheel-breaking steps.
    let fine_steps = (total / CROSS_STEP_M).ceil().max(1.0) as usize;
    let mut prev_h: Option<(f32, f32)> = None;
    for i in 0..=fine_steps {
        let s = (i as f32 * CROSS_STEP_M).min(total);
        let sample = track.sample(s);
        let ref_y = prev_h.map_or(sample.position.y, |(_, h)| h);
        if let Some(hit) = terrain.ground(sample.position.xz(), ref_y) {
            if let Some((ps, ph)) = prev_h {
                let ds = (s - ps).max(1e-4);
                let dh = (hit.height - ph).abs();
                if dh > ROAD_STEP_LIMIT_M && dh / ds > 0.32 {
                    push_clustered(
                        &mut findings,
                        AuditFinding {
                            severity: Severity::Error,
                            kind: "longitudinal_step",
                            station_m: s,
                            lateral_offset_m: 0.0,
                            position: [sample.position.x, hit.height, sample.position.z],
                            message: format!(
                                "Marche longitudinale de {:.2} m sur {:.2} m dans l’axe",
                                dh, ds
                            ),
                        },
                    );
                }
            }
            prev_h = Some((s, hit.height));
        }
    }

    // 2. Per-metre cross-section, overlap, grade/camber, and road clearance audit.
    let steps = (total / AUDIT_STEP_M).ceil().max(1.0) as usize;
    let mut prev_center: Option<(f32, Vec3)> = None;
    for i in 0..=steps {
        let s = (i as f32 * AUDIT_STEP_M).min(total);
        let sample = track.sample(s);
        let fwd = sample.forward;
        let left = vec2(fwd.y, -fwd.x);
        let ref_y = prev_center.map_or(sample.position.y, |(_, p)| p.y);
        let Some(center_hit) = terrain.ground(sample.position.xz(), ref_y) else {
            continue;
        };
        let center_pos = vec3(sample.position.x, center_hit.height, sample.position.z);

        // Longitudinal grade over ~1 m
        if let Some((ps, ppos)) = prev_center {
            let ds = (s - ps).max(1e-4);
            let grade_pct = ((center_pos.y - ppos.y).abs() / ds) * 100.0;
            if grade_pct > max_grade_pct {
                max_grade_pct = grade_pct;
            }
            if grade_pct > 24.0 {
                push_clustered(
                    &mut findings,
                    AuditFinding {
                        severity: Severity::Warning,
                        kind: "steep_grade",
                        station_m: s,
                        lateral_offset_m: 0.0,
                        position: [center_pos.x, center_pos.y, center_pos.z],
                        message: format!("Pente longitudinale forte ({:.1} %)", grade_pct),
                    },
                );
            }

            // Road clearance corridor sweep: oriented box (±1.05 m wide, 0.28..1.85 m high)
            // swept from previous station to current station.
            let sweep = center_pos - ppos;
            let fwd3 = vec3(fwd.x, 0.0, fwd.y);
            let left3 = vec3(left.x, 0.0, left.y);
            let half_l = 0.12;
            let base = ppos;
            let corners = [
                base - left3 * CLEARANCE_HALF_WIDTH_M - fwd3 * half_l + Vec3::Y * CLEARANCE_MIN_Y_M,
                base + left3 * CLEARANCE_HALF_WIDTH_M - fwd3 * half_l + Vec3::Y * CLEARANCE_MIN_Y_M,
                base + left3 * CLEARANCE_HALF_WIDTH_M - fwd3 * half_l + Vec3::Y * CLEARANCE_MAX_Y_M,
                base - left3 * CLEARANCE_HALF_WIDTH_M - fwd3 * half_l + Vec3::Y * CLEARANCE_MAX_Y_M,
                base - left3 * CLEARANCE_HALF_WIDTH_M + fwd3 * half_l + Vec3::Y * CLEARANCE_MIN_Y_M,
                base + left3 * CLEARANCE_HALF_WIDTH_M + fwd3 * half_l + Vec3::Y * CLEARANCE_MIN_Y_M,
                base + left3 * CLEARANCE_HALF_WIDTH_M + fwd3 * half_l + Vec3::Y * CLEARANCE_MAX_Y_M,
                base - left3 * CLEARANCE_HALF_WIDTH_M + fwd3 * half_l + Vec3::Y * CLEARANCE_MAX_Y_M,
            ];
            if let Some(hit) = obstacles.panel_box_hit(&corners, sweep) {
                let lat = (hit.point.xz() - center_pos.xz()).dot(left);
                push_clustered(
                    &mut findings,
                    AuditFinding {
                        severity: Severity::Error,
                        kind: "road_obstacle",
                        station_m: s,
                        lateral_offset_m: lat,
                        position: [hit.point.x, hit.point.y, hit.point.z],
                        message: format!(
                            "Obstacle solide dans le gabarit chaussée (déport {:+.2} m)",
                            lat
                        ),
                    },
                );
            }
        }
        prev_center = Some((s, center_pos));

        // Cross-section scan on left (+1) and right (-1)
        let mut side_edges = [0.0_f32; 2];
        let mut edge_heights = [center_hit.height; 2];
        for (side_idx, sign) in [1.0_f32, -1.0_f32].into_iter().enumerate() {
            let mut h_prev = center_hit.height;
            let mut road_edge = 0.0_f32;
            let cross_steps = (MAX_ROAD_HALF_WIDTH_M / CROSS_STEP_M) as usize;
            for step in 1..=cross_steps {
                let lat = sign * step as f32 * CROSS_STEP_M;
                let pt = sample.position.xz() + left * lat;
                let Some(hit) = terrain.ground(pt, h_prev) else {
                    break;
                };
                if is_road(hit.surface) {
                    let dh = (hit.height - h_prev).abs();
                    if dh > ROAD_STEP_LIMIT_M {
                        push_clustered(
                            &mut findings,
                            AuditFinding {
                                severity: Severity::Error,
                                kind: "cross_section_step",
                                station_m: s,
                                lateral_offset_m: lat,
                                position: [pt.x, hit.height, pt.y],
                                message: format!(
                                    "Marche transversale sur chaussée de {:.2} m à {:+.2} m de l’axe",
                                    dh, lat
                                ),
                            },
                        );
                    }
                    road_edge = lat.abs();
                    h_prev = hit.height;
                    edge_heights[side_idx] = hit.height;
                } else {
                    // One step past road edge: detect sharp tarmac lip / drop
                    let dh = (hit.height - h_prev).abs();
                    if dh > SHOULDER_DROP_WARN_M {
                        push_clustered(
                            &mut findings,
                            AuditFinding {
                                severity: Severity::Warning,
                                kind: "shoulder_drop",
                                station_m: s,
                                lateral_offset_m: lat,
                                position: [pt.x, hit.height, pt.y],
                                message: format!(
                                    "Ressaut brutal en bord de chaussée ({:.2} m à {:+.2} m)",
                                    dh, lat
                                ),
                            },
                        );
                    }
                    break;
                }
            }
            side_edges[side_idx] = road_edge;
        }
        let width = side_edges[0] + side_edges[1];
        if width > 0.0 {
            width_min = width_min.min(width);
            width_max = width_max.max(width);
            width_sum += width;
            width_samples += 1;
            let camber_deg = ((edge_heights[0] - edge_heights[1]).abs() / width)
                .atan()
                .to_degrees();
            if camber_deg > max_camber_deg {
                max_camber_deg = camber_deg;
            }
            if width < 3.2 {
                push_clustered(
                    &mut findings,
                    AuditFinding {
                        severity: Severity::Warning,
                        kind: "narrow_road",
                        station_m: s,
                        lateral_offset_m: 0.0,
                        position: [center_pos.x, center_pos.y, center_pos.z],
                        message: format!("Chaussée très étroite ({:.2} m)", width),
                    },
                );
            }
            if camber_deg > 14.0 {
                push_clustered(
                    &mut findings,
                    AuditFinding {
                        severity: Severity::Warning,
                        kind: "steep_camber",
                        station_m: s,
                        lateral_offset_m: 0.0,
                        position: [center_pos.x, center_pos.y, center_pos.z],
                        message: format!("Dévers transversal important ({:.1}°)", camber_deg),
                    },
                );
            }
        }

        // Overlapping terrain sheets across the full road cross-section (every 0.5 m)
        let left_max = side_edges[0].max(1.5);
        let right_max = side_edges[1].max(1.5);
        let overlap_steps_l = (left_max / 0.5).floor() as i32;
        let overlap_steps_r = (right_max / 0.5).floor() as i32;
        for k in -overlap_steps_r..=overlap_steps_l {
            let lat = k as f32 * 0.5;
            let pt = sample.position.xz() + left * lat;
            let hits = terrain.heights_at(pt);
            for pair in hits.windows(2) {
                let gap = (pair[1].0 - pair[0].0).abs();
                if gap > OVERLAP_WARN_MIN_M && gap < OVERPASS_CLEARANCE_M {
                    let severity = if gap > OVERLAP_ERR_MIN_M
                        && (is_road(pair[0].1) || is_road(pair[1].1))
                    {
                        Severity::Error
                    } else {
                        Severity::Warning
                    };
                    push_clustered(
                        &mut findings,
                        AuditFinding {
                            severity,
                            kind: "terrain_overlap",
                            station_m: s,
                            lateral_offset_m: lat,
                            position: [pt.x, pair[1].0, pt.y],
                            message: format!(
                                "Nappes de terrain superposées (écart {:.2} m à {:+.2} m de l’axe)",
                                gap, lat
                            ),
                        },
                    );
                    break;
                }
            }
        }
    }

    // 3. Stage-level sanity warnings
    if loaded.length > 300.0 && loaded.calls_count == 0 {
        findings.push(AuditFinding {
            severity: Severity::Warning,
            kind: "missing_calls",
            station_m: 0.0,
            lateral_offset_m: 0.0,
            position: [
                loaded.data.position.x,
                loaded.data.position.y,
                loaded.data.position.z,
            ],
            message: "Aucune annonce copilote sur une spéciale de plus de 300 m".to_owned(),
        });
    }
    if loaded.triangles[1] > 0 && loaded.triangles[2] == 0 && loaded.data.stage.props.is_empty() {
        findings.push(AuditFinding {
            severity: Severity::Warning,
            kind: "scenery_without_collision",
            station_m: 0.0,
            lateral_offset_m: 0.0,
            position: [
                loaded.data.position.x,
                loaded.data.position.y,
                loaded.data.position.z,
            ],
            message: "Couches de décor présentes sans aucun maillage de collision".to_owned(),
        });
    }

    let errors = findings
        .iter()
        .filter(|f| f.severity == Severity::Error)
        .count();
    let warnings = findings
        .iter()
        .filter(|f| f.severity == Severity::Warning)
        .count();

    AuditReport {
        id: loaded.id.clone(),
        name: loaded.name.clone(),
        length_m: loaded.length,
        splits: loaded.splits,
        calls_count: loaded.calls_count,
        triangles_ground: loaded.triangles[0],
        triangles_scenery: loaded.triangles[1],
        triangles_collision: loaded.triangles[2],
        utility_poles: loaded.data.stage.props.len(),
        dominant_asphalt: loaded.data.sdk_asphalt,
        road_width_min_m: if width_samples > 0 { width_min } else { 0.0 },
        road_width_mean_m: if width_samples > 0 {
            width_sum / width_samples as f32
        } else {
            0.0
        },
        road_width_max_m: width_max,
        max_grade_pct,
        max_camber_deg,
        errors,
        warnings,
        findings,
    }
}

pub(crate) fn check(folder: &Path) -> Result<()> {
    check_with_options(folder, false)
}

pub(crate) fn check_with_options(folder: &Path, json: bool) -> Result<()> {
    let loaded = load(folder, true, MapSpawn::Start)?;
    let report = audit_stage(&loaded);
    if json {
        println!("{}", serde_json::to_string_pretty(&report)?);
    } else {
        println!(
            "{} ({}) : {:.2} km, {} passage(s) intermédiaire(s) + arrivée, {} annonce(s), {} triangles au sol, {} de décor, {} de collision",
            report.name,
            report.id,
            report.length_m / 1000.0,
            report.splits - 1,
            report.calls_count,
            report.triangles_ground,
            report.triangles_scenery,
            report.triangles_collision,
        );
        println!(
            "Chaussée : largeur {:.2}–{:.2} m (moy. {:.2} m), pente max {:.1} %, dévers max {:.1}°",
            report.road_width_min_m,
            report.road_width_max_m,
            report.road_width_mean_m,
            report.max_grade_pct,
            report.max_camber_deg,
        );
        if report.utility_poles > 0 {
            println!("{} mât(s) électrique(s) interactif(s)", report.utility_poles);
        }
        for finding in &report.findings {
            let tag = match finding.severity {
                Severity::Error => "ERREUR",
                Severity::Warning => "AVERT.",
            };
            println!(
                "  [{tag}] km {:.3} ({:.1} m) [{}] : {}",
                finding.station_m / 1000.0,
                finding.station_m,
                finding.kind,
                finding.message
            );
        }
    }
    if report.errors > 0 {
        return Err(format!(
            "Audit SDK Map en échec : {} erreur(s), {} avertissement(s)",
            report.errors, report.warnings
        )
        .into());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::{
        fs::{self, File},
        io::BufWriter,
        time::{SystemTime, UNIX_EPOCH},
    };

    use super::*;
    use crate::drive::map_sdk::{
        loader::minimal_example,
        schema::{FILE, Kind, Layer, Manifest, Node},
    };
    use crate::drive::terrain::ASPHALT;

    const OFFROAD_SURFACE: u16 = 0;

    fn audit_manifest(
        tag: &str,
        manifest: &Manifest,
        textures: &[(&str, Vec<u8>)],
    ) -> Result<AuditReport> {
        let stamp = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos();
        let folder = std::env::temp_dir().join(format!(
            "cmr2-sdk-audit-{tag}-{}-{stamp}",
            std::process::id()
        ));
        let outcome = (|| -> Result<AuditReport> {
            fs::create_dir(&folder)?;
            for (name, bytes) in textures {
                fs::write(folder.join(name), bytes)?;
            }
            serde_json::to_writer(BufWriter::new(File::create(folder.join(FILE))?), manifest)?;
            let loaded = load(&folder, true, MapSpawn::Start)?;
            Ok(audit_stage(&loaded))
        })();
        let _ = fs::remove_dir_all(&folder);
        outcome
    }

    #[test]
    fn audit_clean_minimal_example_reports_zero_findings_and_metrics() -> Result<()> {
        let (manifest, textures) = minimal_example()?;
        let report = audit_manifest("clean", &manifest, &textures)?;
        assert_eq!(report.errors, 0);
        assert_eq!(report.warnings, 0);
        assert!(report.findings.is_empty());
        assert!(report.dominant_asphalt);
        assert_eq!(report.splits, 2);
        assert!((report.road_width_min_m - 10.0).abs() < 0.6);
        assert!((report.road_width_max_m - 10.0).abs() < 0.6);
        assert!(report.max_grade_pct < 0.1);
        assert!(report.max_camber_deg < 0.1);
        Ok(())
    }

    #[test]
    fn audit_catches_road_obstacle_and_cross_section_step() -> Result<()> {
        let (mut manifest, textures) = minimal_example()?;
        let a = [1.5, 0.25, 36.0, 0.0, 0.0];
        let b = [1.5, 0.25, 44.0, 0.0, 1.0];
        let c = [4.0, 0.25, 44.0, 1.0, 1.0];
        let d = [4.0, 0.25, 36.0, 1.0, 0.0];
        manifest.layers.push(Layer {
            name: "Marche".to_owned(),
            kind: Kind::Terrain,
            surface: Some(ASPHALT),
            image: Some("asphalte.dds".to_owned()),
            repeat: true,
            utility_pole: None,
            vertices: vec![a, b, c, a, c, d],
        });
        let w0 = [-2.0, 0.0, 80.0, 0.0, 0.0];
        let w1 = [2.0, 0.0, 80.0, 0.0, 0.0];
        let w2 = [2.0, 2.0, 80.0, 0.0, 0.0];
        let w3 = [-2.0, 2.0, 80.0, 0.0, 0.0];
        manifest.layers.push(Layer {
            name: "MurRoute".to_owned(),
            kind: Kind::Collision,
            surface: None,
            image: None,
            repeat: false,
            utility_pole: None,
            vertices: vec![w0, w1, w2, w0, w2, w3],
        });
        let report = audit_manifest("obstacle-step", &manifest, &textures)?;
        assert!(report.findings.iter().any(|f| f.kind == "road_obstacle"));
        assert!(
            report
                .findings
                .iter()
                .any(|f| f.kind == "cross_section_step" || f.kind == "terrain_overlap")
        );
        assert!(report.errors >= 2);
        Ok(())
    }

    #[test]
    fn audit_catches_longitudinal_step() -> Result<()> {
        let (mut manifest, textures) = minimal_example()?;
        // Raise all road tiles starting at z >= 44 by +0.25 m to create a vertical step at z = 44.
        for tri in manifest.layers[0].vertices.chunks_exact_mut(3) {
            if tri.iter().all(|v| v[2] >= 44.0) {
                for v in tri {
                    v[1] = 0.25;
                }
            }
        }
        for node in &mut manifest.route {
            if node.position[2] >= 44.0 {
                node.position[1] = 0.25;
            }
        }
        let report = audit_manifest("long-step", &manifest, &textures)?;
        assert!(
            report
                .findings
                .iter()
                .any(|f| f.kind == "longitudinal_step" && f.severity == Severity::Error),
            "expected longitudinal_step error, got {:?}",
            report.findings
        );
        Ok(())
    }

    #[test]
    fn audit_warns_on_steep_grade() -> Result<()> {
        let (mut manifest, textures) = minimal_example()?;
        // 30% uniform climb along +Z
        let slope = 0.30_f32;
        for v in &mut manifest.layers[0].vertices {
            v[1] = v[2] * slope;
        }
        for node in &mut manifest.route {
            node.position[1] = node.position[2] * slope;
        }
        let report = audit_manifest("steep-grade", &manifest, &textures)?;
        assert!(report.max_grade_pct > 29.0);
        assert!(
            report
                .findings
                .iter()
                .any(|f| f.kind == "steep_grade" && f.severity == Severity::Warning),
            "expected steep_grade warning, got {:?}",
            report.findings
        );
        Ok(())
    }

    #[test]
    fn audit_warns_on_narrow_road() -> Result<()> {
        let (mut manifest, textures) = minimal_example()?;
        // Narrow road to 2.4 m wide (±1.2 m)
        for v in &mut manifest.layers[0].vertices {
            v[0] = v[0].signum() * 1.2;
        }
        let report = audit_manifest("narrow-road", &manifest, &textures)?;
        assert!(report.road_width_min_m < 3.2);
        assert!(
            report
                .findings
                .iter()
                .any(|f| f.kind == "narrow_road" && f.severity == Severity::Warning),
            "expected narrow_road warning, got {:?}",
            report.findings
        );
        Ok(())
    }

    #[test]
    fn audit_warns_on_steep_camber() -> Result<()> {
        let (mut manifest, textures) = minimal_example()?;
        // 20-degree transverse camber: y = x * tan(20°)
        let slope_x = 20.0_f32.to_radians().tan();
        for v in &mut manifest.layers[0].vertices {
            v[1] = v[0] * slope_x;
        }
        let report = audit_manifest("steep-camber", &manifest, &textures)?;
        assert!(report.max_camber_deg > 18.0);
        assert!(
            report
                .findings
                .iter()
                .any(|f| f.kind == "steep_camber" && f.severity == Severity::Warning),
            "expected steep_camber warning, got {:?}",
            report.findings
        );
        Ok(())
    }

    #[test]
    fn audit_warns_on_shoulder_drop() -> Result<()> {
        let (mut manifest, textures) = minimal_example()?;
        // Add a non-road grass shoulder dropped by -0.40 m right next to x = +5.0
        let mut grass = Vec::new();
        for step in 0..18 {
            let z0 = -12.0 + step as f32 * 8.0;
            let z1 = z0 + 8.0;
            let a = [5.0, -0.40, z0, 0.0, 0.0];
            let b = [5.0, -0.40, z1, 0.0, 1.0];
            let c = [8.0, -0.40, z1, 1.0, 1.0];
            let d = [8.0, -0.40, z0, 1.0, 0.0];
            grass.extend([a, b, c, a, c, d]);
        }
        manifest.layers.push(Layer {
            name: "Talus".to_owned(),
            kind: Kind::Terrain,
            surface: Some(OFFROAD_SURFACE),
            image: Some("asphalte.dds".to_owned()),
            repeat: true,
            utility_pole: None,
            vertices: grass,
        });
        let report = audit_manifest("shoulder-drop", &manifest, &textures)?;
        assert!(
            report
                .findings
                .iter()
                .any(|f| f.kind == "shoulder_drop" && f.severity == Severity::Warning),
            "expected shoulder_drop warning, got {:?}",
            report.findings
        );
        Ok(())
    }

    #[test]
    fn audit_catches_terrain_overlap_on_road() -> Result<()> {
        let (mut manifest, textures) = minimal_example()?;
        // Add an overlapping road sheet 0.15 m below the main road at z = 20..36
        let a = [-3.0, -0.15, 20.0, 0.0, 0.0];
        let b = [-3.0, -0.15, 36.0, 0.0, 1.0];
        let c = [3.0, -0.15, 36.0, 1.0, 1.0];
        let d = [3.0, -0.15, 20.0, 1.0, 0.0];
        manifest.layers.push(Layer {
            name: "Doublon".to_owned(),
            kind: Kind::Terrain,
            surface: Some(ASPHALT),
            image: Some("asphalte.dds".to_owned()),
            repeat: true,
            utility_pole: None,
            vertices: vec![a, b, c, a, c, d],
        });
        let report = audit_manifest("overlap", &manifest, &textures)?;
        assert!(
            report
                .findings
                .iter()
                .any(|f| f.kind == "terrain_overlap" && f.severity == Severity::Error),
            "expected terrain_overlap error, got {:?}",
            report.findings
        );
        Ok(())
    }

    #[test]
    fn audit_warns_on_missing_calls_and_scenery_without_collision() -> Result<()> {
        let (mut manifest, textures) = minimal_example()?;
        // Extend road to 360 m with 0 calls, plus a scenery layer with no collision layer
        let mut vertices = Vec::new();
        for step in 0..48 {
            let z0 = -12.0 + step as f32 * 8.0;
            let z1 = z0 + 8.0;
            let a = [-5.0, 0.0, z0, -1.25, z0 * 0.25];
            let b = [-5.0, 0.0, z1, -1.25, z1 * 0.25];
            let c = [5.0, 0.0, z1, 1.25, z1 * 0.25];
            let d = [5.0, 0.0, z0, 1.25, z0 * 0.25];
            vertices.extend([a, b, c, a, c, d]);
        }
        manifest.layers[0].vertices = vertices;
        manifest.route = vec![
            Node { position: [0.0, 0.0, 0.0], split: false, call: None },
            Node { position: [0.0, 0.0, 120.0], split: true, call: None },
            Node { position: [0.0, 0.0, 240.0], split: false, call: None },
            Node { position: [0.0, 0.0, 340.0], split: true, call: None },
        ];
        manifest.layers.push(Layer {
            name: "DecorSeul".to_owned(),
            kind: Kind::Scenery,
            surface: None,
            image: Some("asphalte.dds".to_owned()),
            repeat: false,
            utility_pole: None,
            vertices: vec![
                [8.0, 0.0, 10.0, 0.0, 0.0],
                [8.0, 2.0, 10.0, 0.0, 1.0],
                [8.0, 2.0, 12.0, 1.0, 1.0],
            ],
        });
        let report = audit_manifest("sanity-warns", &manifest, &textures)?;
        assert!(report.findings.iter().any(|f| f.kind == "missing_calls"));
        assert!(
            report
                .findings
                .iter()
                .any(|f| f.kind == "scenery_without_collision")
        );
        assert_eq!(report.errors, 0);
        Ok(())
    }

    #[test]
    fn push_clustered_deduplicates_within_window_and_upgrades_warning_to_error() {
        let mut findings = Vec::new();
        let make = |severity, kind, station_m| AuditFinding {
            severity,
            kind,
            station_m,
            lateral_offset_m: 0.0,
            position: [0.0, 0.0, station_m],
            message: String::new(),
        };
        push_clustered(&mut findings, make(Severity::Warning, "terrain_overlap", 10.0));
        // Same kind within 5 m as warning -> suppressed
        push_clustered(&mut findings, make(Severity::Warning, "terrain_overlap", 12.0));
        assert_eq!(findings.len(), 1);
        // Same kind within 5 m upgraded to Error -> kept
        push_clustered(&mut findings, make(Severity::Error, "terrain_overlap", 13.0));
        assert_eq!(findings.len(), 2);
        // Beyond 5 m -> new cluster
        push_clustered(&mut findings, make(Severity::Warning, "terrain_overlap", 20.0));
        assert_eq!(findings.len(), 3);
    }
}
