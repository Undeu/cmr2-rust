mod audit;
mod loader;
mod route_track;
mod schema;

use std::{
    collections::{BTreeMap, BTreeSet},
    fs::{self, File},
    io::{self, BufReader, BufWriter, Write},
    path::Path,
};

use crate::gfx::*;
use serde::Serialize;

use super::terrain::Terrain;
use crate::{Result, archive, car::texture_names, collision_mesh, decode};

#[cfg(test)]
pub(crate) use audit::check;
pub(crate) use audit::check_with_options;
#[allow(unused_imports)]
pub(crate) use schema::MapSdkError;
pub(crate) use loader::{MapSpawn, export_example};
pub(in crate::drive) use loader::drive_data;
pub(in crate::drive) use route_track::RouteTrack;

pub(crate) fn inventory(game: &Path, country: &str, number: u8) -> Result<()> {
    let prefix = match country {
        "finland" => "fin",
        "france" => "fra",
        "greece" => "gre",
        "sweden" => "swe",
        "australia" => "aus",
        "kenya" => "ken",
        "italy" => "ita",
        "uk" => "uk",
        _ => return Err("Pays PC inconnu".into()),
    };
    if !(1..=10).contains(&number) {
        return Err("Numéro de spéciale PC hors limites (1 à 10)".into());
    }
    let directory = if country == "australia" {
        "Aus"
    } else {
        country
    };
    let root = game.join("Game/Tracks").join(directory);
    let mut out = BufWriter::new(io::stdout().lock());
    for lod in ["hi", "lo"] {
        let model_path = root.join(format!("{prefix}{number:02}{lod}.bfl"));
        let texture_path = root.join(format!("{prefix}{lod}t.bfl"));
        let model = decode(&model_path)?;
        let textures = decode(&texture_path)?;
        let model = inventory_archive(&model_path, &model, &mut out)?;
        let textures = inventory_archive(&texture_path, &textures, &mut out)?;
        let hpc_name = format!("{prefix}{number:02}.hpc");
        if let Some(bytes) = model.get(hpc_name.as_str()) {
            match collision_mesh(bytes) {
                Ok(mesh) => {
                    writeln!(out, "{hpc_name} : triangles par surface physique")?;
                    for (id, faces) in mesh.surfaces {
                        writeln!(out, "  {id:3} : {}", faces.len())?;
                    }
                }
                Err(error) => writeln!(out, "{hpc_name} : surfaces non lues ({error})")?,
            }
        }
        for name in ["temp.c3d", "temp.obj", "temp.sht"] {
            let Some(bytes) = model.get(name) else {
                writeln!(out, "{name} : entrée absente")?;
                continue;
            };
            match texture_names(bytes) {
                Ok(names) => {
                    let names: BTreeSet<_> = names.into_iter().collect();
                    let missing: Vec<_> = names
                        .iter()
                        .filter_map(|name| {
                            let filename = format!("{name}.dds");
                            (!textures.contains_key(filename.as_str())).then_some(filename)
                        })
                        .collect();
                    writeln!(
                        out,
                        "{name} : {} textures principales référencées, {} absentes de cette archive",
                        names.len(),
                        missing.len()
                    )?;
                    for name in missing {
                        writeln!(out, "  {name}")?;
                    }
                }
                Err(error) => writeln!(out, "{name} : références non lues ({error})")?,
            }
        }
    }
    out.flush()?;
    Ok(())
}

fn inventory_archive<'a>(
    path: &Path,
    data: &'a [u8],
    out: &mut impl Write,
) -> Result<BTreeMap<&'a str, &'a [u8]>> {
    let entries = archive(data)?;
    writeln!(out, "{} : {} entrées", path.display(), entries.len())?;
    for (name, bytes) in &entries {
        writeln!(out, "  {name}\t{} octets", bytes.len())?;
    }
    Ok(entries)
}

#[cfg(not(feature = "demo"))]
#[derive(Clone, Debug, Serialize)]
pub(in crate::drive) struct MapReviewShot {
    pub filename: String,
    pub group: String,
    pub label: String,
    pub station_m: f32,
    pub view: String,
    #[serde(skip)]
    pub eye: Vec3,
    #[serde(skip)]
    pub target: Vec3,
    #[serde(skip)]
    pub fovy: f32,
    #[serde(skip)]
    pub park_car: Option<(Vec3, f32)>,
}

#[cfg(not(feature = "demo"))]
#[derive(Serialize)]
struct MapReviewManifest {
    stage: String,
    step_m: f32,
    shots: Vec<MapReviewShot>,
    f9_copies: Vec<F9ReviewEntry>,
}

#[cfg(not(feature = "demo"))]
#[derive(Clone, Debug, Serialize)]
struct F9ReviewEntry {
    seq: u32,
    station_m: Option<f32>,
    lateral_offset_m: Option<f32>,
    side: Option<String>,
    speed_kmh: f32,
    surface: u16,
    now_png: Option<String>,
    minus1s_png: String,
    top_png: String,
}

#[cfg(not(feature = "demo"))]
pub(in crate::drive) struct MapReview {
    dir: std::path::PathBuf,
    stage: String,
    step_m: f32,
    shots: Vec<MapReviewShot>,
    f9_entries: Vec<F9ReviewEntry>,
    frame: usize,
}

#[cfg(not(feature = "demo"))]
impl MapReview {
    pub fn from_env(
        stage: &str,
        track: Option<&RouteTrack>,
        terrain: &Terrain,
        driving_fovy: f32,
    ) -> Option<Self> {
        let dir = std::path::PathBuf::from(std::env::var_os("CMR2_MAP_REVIEW")?);
        let _ = fs::create_dir_all(&dir);
        let step_m = std::env::var("CMR2_MAP_REVIEW_STEP_M")
            .ok()
            .and_then(|s| s.parse::<f32>().ok())
            .filter(|s| s.is_finite())
            .map_or(25.0, |s| s.clamp(5.0, 500.0));
        let only_f9 = std::env::var("CMR2_MAP_REVIEW_ONLY_F9").as_deref() == Ok("1");
        let top_fovy = 52.0_f32.to_radians();

        let mut shots = Vec::new();
        let mut f9_entries = Vec::new();

        if let Some(f9_dir) = std::env::var_os("CMR2_MAP_REVIEW_F9").map(std::path::PathBuf::from)
            && let Ok(entries) = fs::read_dir(&f9_dir)
        {
            let mut records: Vec<super::frame_log::F9SnapRecord> = entries
                .flatten()
                .map(|e| e.path())
                .filter(|p| p.extension().and_then(|e| e.to_str()) == Some("json"))
                .filter_map(|p| {
                    File::open(&p)
                        .ok()
                        .and_then(|f| serde_json::from_reader(BufReader::new(f)).ok())
                })
                .collect();
            records.sort_by_key(|r| r.seq);
            for rec in records {
                let now_src = f9_dir.join(&rec.now_png);
                let now_copied = if now_src.is_file() {
                    let dst = dir.join(&rec.now_png);
                    fs::copy(&now_src, &dst).ok().map(|_| rec.now_png.clone())
                } else {
                    None
                };
                let focus = rec.minus_1s.as_ref().unwrap_or(&rec.now);
                let station = focus.station_m.or(rec.now.station_m).unwrap_or(0.0);
                let minus1s_png = format!("f9-{:03}-minus1s.png", rec.seq);
                let top_png = format!("f9-{:03}-top.png", rec.seq);
                let fpos = Vec3::from(focus.position);
                let heading = focus.heading_rad;
                let fwd = vec3(heading.sin(), 0.0, heading.cos());
                shots.push(MapReviewShot {
                    filename: minus1s_png.clone(),
                    group: format!("F9 #{:03}", rec.seq),
                    label: format!("F9 #{} (−1 s, km {:.3})", rec.seq, station / 1000.0),
                    station_m: station,
                    view: "minus1s".to_owned(),
                    eye: Vec3::from(focus.camera_eye),
                    target: Vec3::from(focus.camera_target),
                    fovy: driving_fovy,
                    park_car: Some((fpos, heading)),
                });
                shots.push(MapReviewShot {
                    filename: top_png.clone(),
                    group: format!("F9 #{:03}", rec.seq),
                    label: format!("F9 #{} (dessus, km {:.3})", rec.seq, station / 1000.0),
                    station_m: station,
                    view: "top".to_owned(),
                    eye: fpos - fwd * 12.0 + Vec3::Y * 26.0,
                    target: fpos + fwd * 8.0,
                    fovy: top_fovy,
                    park_car: Some((fpos, heading)),
                });
                f9_entries.push(F9ReviewEntry {
                    seq: rec.seq,
                    station_m: rec.now.station_m,
                    lateral_offset_m: rec.now.lateral_offset_m,
                    side: rec.now.side.clone(),
                    speed_kmh: rec.now.speed_kmh,
                    surface: rec.now.surface,
                    now_png: now_copied,
                    minus1s_png,
                    top_png,
                });
            }
        }

        if !only_f9 && let Some(track) = track {
            let total = track.length();
            let mut stations = Vec::new();
            let mut s = 0.0_f32;
            while s < total - 1.0 {
                stations.push(s);
                s += step_m;
            }
            if total > 0.0 {
                stations.push(total);
            }
            for station in stations {
                let sample = track.sample(station);
                let ground_y = terrain
                    .ground(sample.position.xz(), sample.position.y)
                    .map_or(sample.position.y, |g| g.height);
                let center = vec3(sample.position.x, ground_y, sample.position.z);
                let fwd = vec3(sample.forward.x, 0.0, sample.forward.y);
                let heading = sample.forward.x.atan2(sample.forward.y);
                let tag = format!("s{:04}m", station.round() as i32);
                let group = format!("km {:.3} ({:.0} m)", station / 1000.0, station);
                let look_ahead = track.sample((station + 24.0).min(total));
                let look_y = terrain
                    .ground(look_ahead.position.xz(), look_ahead.position.y)
                    .map_or(look_ahead.position.y, |g| g.height);
                let look_target = if (station + 24.0) <= total {
                    vec3(look_ahead.position.x, look_y + 1.1, look_ahead.position.z)
                } else {
                    center + fwd * 24.0 + Vec3::Y * 1.1
                };
                shots.push(MapReviewShot {
                    filename: format!("{tag}-road.png"),
                    group: group.clone(),
                    label: format!("{group} — route"),
                    station_m: station,
                    view: "road".to_owned(),
                    eye: center + fwd * 2.5 + Vec3::Y * 1.45,
                    target: look_target,
                    fovy: driving_fovy,
                    park_car: Some((center - fwd * 4.0, heading)),
                });
                shots.push(MapReviewShot {
                    filename: format!("{tag}-top.png"),
                    group: group.clone(),
                    label: format!("{group} — dessus"),
                    station_m: station,
                    view: "top".to_owned(),
                    eye: center - fwd * 12.0 + Vec3::Y * 26.0,
                    target: center + fwd * 8.0,
                    fovy: top_fovy,
                    park_car: Some((center, heading)),
                });
            }
        }

        if shots.is_empty() {
            return None;
        }
        request_new_screen_size(1280.0, 720.0);
        Some(Self {
            dir,
            stage: stage.to_owned(),
            step_m,
            shots,
            f9_entries,
            frame: 0,
        })
    }

    pub fn current_shot(&self) -> Option<&MapReviewShot> {
        // Frames 0 and 1 let the 1280x720 resize settle before capturing.
        let index = self.frame.checked_sub(2)?;
        self.shots.get(index)
    }

    /// Captures the rendered frame and returns `true` when all review shots are complete.
    pub fn capture_and_advance(&mut self) -> bool {
        if let Some(shot) = self.current_shot() {
            let path = self.dir.join(&shot.filename);
            get_screen_data().export_png(&path.to_string_lossy());
        }
        self.frame += 1;
        if self.frame >= self.shots.len() + 2 {
            self.write_outputs();
            true
        } else {
            false
        }
    }

    fn write_outputs(&self) {
        let manifest = MapReviewManifest {
            stage: self.stage.clone(),
            step_m: self.step_m,
            shots: self.shots.clone(),
            f9_copies: self.f9_entries.clone(),
        };
        if let Ok(file) = File::create(self.dir.join("manifest.json")) {
            let _ = serde_json::to_writer_pretty(BufWriter::new(file), &manifest);
        }
        let html = self.render_html();
        let _ = fs::write(self.dir.join("index.html"), html);
        eprintln!(
            "Revue SDK Map terminée ({} captures, {} F9) : {}",
            self.shots.len(),
            self.f9_entries.len(),
            self.dir.join("index.html").display()
        );
    }

    fn render_html(&self) -> String {
        let mut out = String::new();
        out.push_str("<!DOCTYPE html><html lang=\"fr\"><head><meta charset=\"utf-8\">");
        out.push_str(&format!("<title>Revue SDK Map — {}</title>", self.stage));
        out.push_str("<style>body{background:#111318;color:#e7eaf0;font-family:system-ui,sans-serif;margin:24px;}h1,h2{margin:0 0 12px;}h2{margin-top:28px;border-bottom:1px solid #2b303c;padding-bottom:6px;}.row{display:grid;grid-template-columns:repeat(auto-fit,minmax(360px,1fr));gap:12px;margin-bottom:20px;}.card{background:#191d26;border:1px solid #2a3040;border-radius:8px;overflow:hidden;}.card img{width:100%;display:block;}.meta{padding:8px 12px;font-size:13px;color:#b8c0d0;}</style></head><body>");
        out.push_str(&format!(
            "<h1>Revue visuelle — {}</h1><p>{} captures (pas {:.0} m)</p>",
            self.stage,
            self.shots.len(),
            self.step_m
        ));
        if !self.f9_entries.is_empty() {
            out.push_str("<h2>Captures F9 (maintenant / −1 s / dessus)</h2>");
            for entry in &self.f9_entries {
                let st = entry.station_m.map_or_else(
                    || "?".to_owned(),
                    |s| format!("km {:.3} ({:.1} m)", s / 1000.0, s),
                );
                let lat = entry
                    .lateral_offset_m
                    .map_or_else(String::new, |l| format!(", déport {:+.2} m", l));
                out.push_str(&format!(
                    "<h3>F9 #{:03} — {}{} · {:.0} km/h · surf {}</h3><div class=\"row\">",
                    entry.seq, st, lat, entry.speed_kmh, entry.surface
                ));
                if let Some(now_png) = &entry.now_png {
                    out.push_str(&format!(
                        "<div class=\"card\"><img src=\"{now_png}\"><div class=\"meta\">Instant F9</div></div>"
                    ));
                }
                out.push_str(&format!(
                    "<div class=\"card\"><img src=\"{}\"><div class=\"meta\">Vue −1 s</div></div>",
                    entry.minus1s_png
                ));
                out.push_str(&format!(
                    "<div class=\"card\"><img src=\"{}\"><div class=\"meta\">Vue de dessus</div></div></div>",
                    entry.top_png
                ));
            }
        }
        out.push_str("<h2>Passe le long du tracé</h2>");
        let mut i = 0;
        while i < self.shots.len() {
            if self.shots[i].group.starts_with("F9 ") {
                i += 1;
                continue;
            }
            let group = &self.shots[i].group;
            out.push_str(&format!("<h3>{group}</h3><div class=\"row\">"));
            while i < self.shots.len() && &self.shots[i].group == group {
                let shot = &self.shots[i];
                out.push_str(&format!(
                    "<div class=\"card\"><img src=\"{}\" loading=\"lazy\"><div class=\"meta\">{}</div></div>",
                    shot.filename, shot.label
                ));
                i += 1;
            }
            out.push_str("</div>");
        }
        out.push_str("</body></html>");
        out
    }
}

#[cfg(test)]
mod tests {
    use std::time::{SystemTime, UNIX_EPOCH};

    use super::*;
    use crate::drive::physics::Controls;
    use crate::drive::{BillboardBasis, Car, CarSetup, STEP, Tires, car_geometry};

    #[test]
    fn exports_checks_and_loads_sdk_example() -> Result<()> {
        let stamp = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos();
        let folder =
            std::env::temp_dir().join(format!("cmr2-sdk-example-{}-{stamp}", std::process::id()));
        let outcome = (|| -> Result<()> {
            export_example(&folder)?;
            let timed = drive_data(&folder, true, MapSpawn::Start)?;
            assert!(timed.sdk_asphalt);
            assert!(timed.route.is_some());
            assert!(timed.route_track.is_some());
            let stock = timed.setup_stage(None).default_206_setup();
            assert!(stock.is_tarmac_suspension());
            assert_eq!(stock.tires, Tires::DryTarmac);
            let practice = drive_data(&folder, false, MapSpawn::Checkpoint(2))?;
            assert!(practice.route.is_none());
            assert!(practice.position.z > 100.0 && practice.position.z < 120.0);
            assert!(drive_data(&folder, false, MapSpawn::Checkpoint(3)).is_err());

            let at_station = drive_data(&folder, false, MapSpawn::StationMeters(65.0))?;
            assert!((at_station.position.z - 65.0).abs() < 0.05);
            assert!(drive_data(&folder, false, MapSpawn::StationMeters(150.0)).is_err());
            let proj = at_station
                .route_track
                .as_ref()
                .unwrap()
                .project(vec2(2.0, 65.0))
                .unwrap();
            assert!((proj.station_m - 65.0).abs() < 0.05);
            assert!((proj.lateral_offset_m - 2.0).abs() < 0.05);
            Ok(())
        })();
        let _ = fs::remove_dir_all(&folder);
        outcome
    }

    #[test]
    #[ignore = "requiert la 206 installée et le dossier réexporté par Blender dans CMR2_MAP_TEST"]
    fn drives_the_206_on_the_blender_sdk_round_trip() -> Result<()> {
        let folder =
            std::env::var_os("CMR2_MAP_TEST").ok_or("Indiquer le dossier dans CMR2_MAP_TEST")?;
        let folder = std::path::PathBuf::from(folder);
        check(&folder)?;
        let manifest = schema::read(&folder)?;
        let splits = manifest.route.iter().filter(|node| node.split).count();
        let practice = drive_data(&folder, false, MapSpawn::Checkpoint(splits))?;
        assert!(practice.route.is_none());
        assert!(drive_data(&folder, false, MapSpawn::Checkpoint(splits + 1)).is_err());

        let data = drive_data(&folder, true, MapSpawn::Start)?;
        let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
        let model = crate::decode(&game.join("Game/Cars/206a1N.c3d"))?;
        let textures = crate::decode(&game.join("Game/Cars/206a1.bfl"))?;
        let export = crate::car::export_206(&model, "peugeot-206.mtl")?;
        let materials = crate::car_materials(&export, &textures)?;
        let geometry = car_geometry(&export.obj, &materials)?;
        let mut route = data.route.expect("timed stage");
        let axles = geometry.axles;
        let mut car = Car::at_start(data.position, data.heading, data.ground, axles)
            .with_setup(CarSetup::with_tires(Tires::DryTarmac));
        let obstacles = data.obstacles.at(BillboardBasis::new(Vec3::Z));
        let waypoints: Vec<Vec2> = manifest
            .route
            .iter()
            .map(|n| vec2(n.position[0], n.position[2]))
            .collect();
        let mut target_idx = 1usize;
        for tick in 1..=40_000 {
            let before = car.position.xz();
            while target_idx + 1 < waypoints.len() && before.distance(waypoints[target_idx]) < 6.0 {
                target_idx += 1;
            }
            let aim = (waypoints[target_idx] - before).normalize_or_zero();
            let forward = car.forward();
            let heading_error = aim.dot(-forward.perp()).atan2(aim.dot(forward));
            let speed_error = 11.0 - car.velocity.length();
            let controls = Controls {
                accelerate: (0.24 + speed_error * 0.15).clamp(0.0, 0.75),
                brake: ((-speed_error - 1.0) * 0.08).clamp(0.0, 0.5),
                steer: (heading_error * 2.1).clamp(-1.0, 1.0),
                ..Default::default()
            };
            assert!(car.step(
                controls,
                &data.terrain,
                obstacles,
                &geometry.collider,
                axles
            ));
            if route.update(before, car.position.xz(), tick as f32 * STEP) {
                assert_eq!(route.split_times().len(), splits);
                return Ok(());
            }
        }
        Err("Arrivée SDK non franchie".into())
    }
}
