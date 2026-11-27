use std::{
    collections::{BTreeMap, BTreeSet, HashSet},
    fs::{self, File},
    io::{self, BufReader, BufWriter, Write},
    path::Path,
};

use macroquad::prelude::*;
use serde::{Deserialize, Serialize};

use super::{
    DriveData, france, graphics,
    obstacles::Obstacles,
    poles::split_pole,
    props::Prop,
    route::Route,
    stage_model::{
        GroundMaterial, SCENERY_CELL_SIZE, SceneryMaterial, SceneryVertex, StageModel, StageVertex,
    },
    terrain::{Terrain, is_road},
};
use crate::{Result, archive, car::texture_names, collision_mesh, decode};

const FILE: &str = "stage.json";
const VERSION: u32 = 1;
const MAX_EDGE: f32 = 128.0;

// World metres, Y up, +Z forward. UVs use the image's top-left origin.
pub(super) type Vertex = [f32; 5];

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Manifest {
    pub version: u32,
    pub id: String,
    pub name: String,
    pub start: [f32; 3],
    pub heading: f32,
    pub route: Vec<Node>,
    pub layers: Vec<Layer>,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Node {
    pub position: [f32; 3],
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub split: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub call: Option<u32>,
}

#[derive(Clone, Copy, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum Kind {
    Terrain,
    Scenery,
    Collision,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Layer {
    pub name: String,
    pub kind: Kind,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub surface: Option<u16>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub image: Option<String>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub repeat: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub utility_pole: Option<String>,
    pub vertices: Vec<Vertex>,
}

fn filename(value: &str) -> bool {
    !value.is_empty()
        && value
            .bytes()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, b'-' | b'_' | b'.'))
        && value.as_bytes()[0].is_ascii_alphanumeric()
}

fn read(folder: &Path) -> Result<Manifest> {
    let path = folder.join(FILE);
    let file = File::open(&path).map_err(|e| format!("{} : {e}", path.display()))?;
    let manifest = serde_json::from_reader(BufReader::new(file))
        .map_err(|e| format!("{} : {e}", path.display()))?;
    Ok(manifest)
}

pub(super) fn vertex(v: StageVertex) -> Vertex {
    [v.position.x, v.position.y, v.position.z, v.uv.x, v.uv.y]
}

fn position(v: Vertex) -> Vec3 {
    vec3(v[0], v[1], v[2])
}

fn valid_point(p: Vec3) -> bool {
    p.is_finite() && p.abs().max_element() < 100_000.0
}

struct Loaded {
    name: String,
    id: String,
    length: f32,
    splits: usize,
    triangles: [usize; 3],
    data: DriveData,
}

fn load(folder: &Path, timed: bool, checkpoint: usize) -> Result<Loaded> {
    let manifest = read(folder)?;
    if manifest.version != VERSION
        || manifest.id.is_empty()
        || !manifest.id.as_bytes()[0].is_ascii_alphanumeric()
        || !manifest
            .id
            .bytes()
            .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == b'-')
        || manifest.name.trim().is_empty()
        || !manifest.heading.is_finite()
        || !valid_point(manifest.start.into())
    {
        return Err("Version, identifiant, nom ou pose de départ invalide".into());
    }
    let mut ground = Vec::new();
    let mut scenery = Vec::new();
    let mut obstacles = Obstacles::default();
    let mut points = Vec::new();
    let mut surfaces = BTreeMap::<u16, Vec<[usize; 3]>>::new();
    let mut names = HashSet::new();
    let mut triangles = [0; 3];
    let mut pole_faces = BTreeMap::<String, Vec<_>>::new();
    for layer in manifest.layers {
        let check = || format!("Couche SDK « {} »", layer.name);
        if layer.name.trim().is_empty() || !names.insert(layer.name.clone()) {
            return Err(format!("{} : nom vide ou en double", check()).into());
        }
        if layer
            .utility_pole
            .as_ref()
            .is_some_and(|id| id.trim().is_empty() || !matches!(layer.kind, Kind::Scenery))
        {
            return Err(format!(
                "{} : utility_pole exige un identifiant et une couche de décor",
                check()
            )
            .into());
        }
        let texture = match (layer.kind, layer.image.as_deref(), layer.surface) {
            (Kind::Terrain, Some(image), Some(_)) | (Kind::Scenery, Some(image), None)
                if filename(image) =>
            {
                let bytes = fs::read(folder.join(image))
                    .map_err(|e| format!("{} : texture {image} : {e}", check()))?;
                graphics::validate_car_texture(&bytes)
                    .map_err(|e| format!("{} : texture {image} : {e}", check()))?;
                bytes
            }
            (Kind::Collision, None, None) => Vec::new(),
            _ => return Err(format!("{} : texture ou surface physique invalide", check()).into()),
        };
        if layer.vertices.is_empty() || !layer.vertices.len().is_multiple_of(3) {
            return Err(format!("{} : liste de triangles vide ou tronquée", check()).into());
        }
        let mut pole = layer
            .utility_pole
            .as_ref()
            .map(|id| pole_faces.entry(id.clone()).or_default());
        let mut ground_vertices = Vec::new();
        let mut cells: BTreeMap<_, Vec<_>> = BTreeMap::new();
        for (i, v) in layer.vertices.chunks_exact(3).enumerate() {
            let p = [position(v[0]), position(v[1]), position(v[2])];
            let normal = (p[1] - p[0]).cross(p[2] - p[0]);
            if !p.into_iter().all(valid_point)
                || !v.iter().flatten().all(|n| n.is_finite())
                || (p[0].max(p[1]).max(p[2]) - p[0].min(p[1]).min(p[2]))
                    .xz()
                    .max_element()
                    > MAX_EDGE
                || normal.length_squared() < 1e-12
                || matches!(layer.kind, Kind::Terrain) && normal.y < 0.001
            {
                return Err(format!("{} : triangle {} invalide", check(), i + 1).into());
            }
            let normal = normal.normalize();
            let vertices = std::array::from_fn::<_, 3, _>(|i| StageVertex {
                position: p[i],
                normal,
                uv: vec2(v[i][3], v[i][4]),
            });
            match layer.kind {
                Kind::Terrain => {
                    let index = points.len();
                    points.extend(p);
                    surfaces
                        .entry(layer.surface.expect("validated surface"))
                        .or_default()
                        .push([index, index + 1, index + 2]);
                    ground_vertices.extend(vertices);
                    triangles[0] += 1;
                }
                Kind::Scenery => {
                    triangles[1] += 1;
                    if let Some(faces) = pole.as_deref_mut() {
                        faces.push((scenery.len(), vertices));
                        continue;
                    }
                    let c = ((p[0] + p[1] + p[2]).xz() / (3.0 * SCENERY_CELL_SIZE))
                        .floor()
                        .as_ivec2();
                    cells
                        .entry((c.x, c.y, true))
                        .or_default()
                        .extend(vertices.map(|vertex| SceneryVertex {
                            vertex,
                            billboard_offset: None,
                            prop: None,
                            pole_stump: false,
                        }));
                }
                Kind::Collision => {
                    obstacles.insert(p, None);
                    triangles[2] += 1;
                }
            }
        }
        match layer.kind {
            Kind::Terrain => ground.push(GroundMaterial {
                repeat: layer.repeat,
                texture,
                vertices: ground_vertices,
            }),
            Kind::Scenery => {
                if layer.repeat {
                    return Err(format!("{} : répétition réservée au terrain", check()).into());
                }
                scenery.push(SceneryMaterial { texture, cells });
            }
            Kind::Collision => {}
        }
    }
    let mut props = Vec::new();
    for (name, triangles) in pole_faces {
        let (pole, faces) = split_pole(&triangles);
        if pole.height < 1.0 {
            return Err(format!("Mât SDK « {name} » : hauteur inférieure à un mètre").into());
        }
        let id = props.len();
        let c = (pole.foot.xz() / SCENERY_CELL_SIZE).floor().as_ivec2();
        for face in faces {
            if !face.cap {
                obstacles.insert_pole(id, face.triangle.map(|v| v.position), pole.foot, face.stump);
            }
            scenery[face.material]
                .cells
                .entry((c.x, c.y, true))
                .or_default()
                .extend(face.triangle.map(|vertex| SceneryVertex {
                    vertex,
                    billboard_offset: None,
                    prop: Some(id),
                    pole_stump: face.stump,
                }));
        }
        props.push(Prop::utility_pole(pole));
    }
    let terrain = Terrain::from_geometry(points, surfaces);
    let position = Vec3::from(manifest.start);
    let ground_hit = terrain
        .ground(position.xz(), position.y)
        .filter(|hit| is_road(hit.surface) && (hit.height - position.y).abs() <= 2.0)
        .ok_or("Départ hors chaussée ou à plus de 2 m du sol")?;
    let (route, length, splits) =
        validate_route(&manifest.route, &terrain, position, manifest.heading)?;
    let (position, heading, ground_hit) = if checkpoint == 0 {
        (position, manifest.heading, ground_hit)
    } else {
        let (index, target) = manifest
            .route
            .iter()
            .enumerate()
            .filter(|(_, node)| node.split)
            .nth(checkpoint - 1)
            .ok_or("Passage chronométré inconnu")?;
        let before = Vec3::from(manifest.route[index - 1].position);
        let target = Vec3::from(target.position);
        let delta = target - before;
        let mut spawn = target - delta * (7.0 / delta.xz().length()).min(0.8);
        let hit = terrain
            .ground(spawn.xz(), spawn.y)
            .ok_or("Sol absent avant le passage")?;
        spawn.y = hit.height;
        (spawn, delta.x.atan2(delta.z), hit)
    };
    Ok(Loaded {
        name: manifest.name,
        id: manifest.id,
        length,
        splits,
        triangles,
        data: DriveData {
            installed_stage: None,
            stage: StageModel {
                ground,
                scenery,
                props,
            },
            obstacles,
            terrain,
            position,
            heading,
            ground: ground_hit,
            route: timed.then_some(route),
        },
    })
}

fn validate_route(
    nodes: &[Node],
    terrain: &Terrain,
    start: Vec3,
    heading: f32,
) -> Result<(Route, f32, usize)> {
    if nodes.len() < 3
        || !nodes.last().is_some_and(|node| node.split)
        || Vec3::from(nodes[0].position).distance(start) > 2.0
        || nodes[0].split
        || nodes[0].call.is_some()
    {
        return Err("Tracé : départ, point intermédiaire ou arrivée invalide".into());
    }
    let mut length = 0.0;
    let mut points = Vec::with_capacity(nodes.len());
    for node in nodes {
        let p = Vec3::from(node.position);
        if !valid_point(p) || node.call == Some(0) {
            return Err("Tracé : position ou annonce invalide".into());
        }
        points.push((p.xz(), node.split, node.call));
    }
    let first = (points[1].0 - points[0].0).normalize_or_zero();
    if first.dot(vec2(heading.sin(), heading.cos())) < 0.5 {
        return Err("La grille de départ pointe hors du tracé".into());
    }
    let mut route = Route::authored(&points)?;
    let mut finished = false;
    for (i, pair) in nodes.windows(2).enumerate() {
        let [a, b] = [Vec3::from(pair[0].position), Vec3::from(pair[1].position)];
        let span = a.xz().distance(b.xz());
        if !(0.05..=MAX_EDGE).contains(&span) {
            return Err(format!("Tracé : intervalle invalide au point {}", i + 2).into());
        }
        let steps = span.ceil() as usize;
        let mut previous = a.xz();
        for step in 0..=steps {
            let p = a.lerp(b, step as f32 / steps as f32);
            if !terrain
                .ground(p.xz(), p.y)
                .is_some_and(|hit| is_road(hit.surface) && (p.y - hit.height).abs() <= 2.0)
            {
                return Err(format!(
                    "Tracé hors chaussée à {:.1} m près du point {}",
                    length + a.xz().distance(p.xz()),
                    i + 2
                )
                .into());
            }
            finished |= route.update(previous, p.xz(), length + a.xz().distance(p.xz()));
            previous = p.xz();
        }
        length += span;
    }
    let splits = nodes.iter().filter(|node| node.split).count();
    if !finished || route.split_times().len() != splits {
        return Err(
            "Les passages chronométrés ne sont pas tous franchissables dans l’ordre".into(),
        );
    }
    route.reset();
    Ok((route, length, splits))
}

pub(crate) fn check(folder: &Path) -> Result<()> {
    let loaded = load(folder, true, 0)?;
    let [ground, scenery, collision] = loaded.triangles;
    println!(
        "{} ({}) : {:.2} km, {} passage(s) intermédiaire(s) + arrivée, {ground} triangles au sol, {scenery} de décor, {collision} de collision",
        loaded.name,
        loaded.id,
        loaded.length / 1000.0,
        loaded.splits - 1,
    );
    if !loaded.data.stage.props.is_empty() {
        println!(
            "{} mât(s) électrique(s) interactif(s)",
            loaded.data.stage.props.len()
        );
    }
    Ok(())
}

pub(super) fn drive_data(folder: &Path, timed: bool, checkpoint: usize) -> Result<DriveData> {
    Ok(load(folder, timed, checkpoint)?.data)
}

pub(crate) fn export_example(folder: &Path) -> Result<()> {
    let (manifest, textures) = france::sdk_example()?;
    if let Some(parent) = folder.parent().filter(|path| !path.as_os_str().is_empty()) {
        fs::create_dir_all(parent)?;
    }
    fs::create_dir(folder)?;
    for (name, bytes) in textures {
        fs::write(folder.join(name), bytes)?;
    }
    let mut file = BufWriter::new(File::create(folder.join(FILE))?);
    serde_json::to_writer(&mut file, &manifest)?;
    file.flush()?;
    check(folder)
}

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
