use std::{
    collections::{BTreeMap, HashSet},
    fs::{self, File},
    io::{BufWriter, Write},
    path::Path,
};

use crate::gfx::*;

use super::super::{
    DriveData, scene,
    obstacles::Obstacles,
    poles::{PoleProfile, split_pole_with_profile},
    props::Prop,
    route::Route,
    stage_model::{
        GroundMaterial, SCENERY_CELL_SIZE, SceneryMaterial, SceneryVertex, StageModel, StageVertex,
    },
    terrain::{ASPHALT, Terrain, is_road},
};
use super::{
    audit::check,
    route_track::RouteTrack,
    schema::{FILE, Kind, Layer, MAX_EDGE, Manifest, Node, VERSION, filename, position, read, valid_point},
};
use crate::Result;

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum MapSpawn {
    Start,
    Checkpoint(usize),
    StationMeters(f32),
}

pub(super) struct Loaded {
    pub name: String,
    pub id: String,
    pub length: f32,
    pub splits: usize,
    pub calls_count: usize,
    pub triangles: [usize; 3],
    pub track: RouteTrack,
    pub data: DriveData,
}

pub(super) fn load(folder: &Path, timed: bool, spawn_target: MapSpawn) -> Result<Loaded> {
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
        let check_lbl = || format!("Couche SDK « {} »", layer.name);
        if layer.name.trim().is_empty() || !names.insert(layer.name.clone()) {
            return Err(format!("{} : nom vide ou en double", check_lbl()).into());
        }
        if layer
            .utility_pole
            .as_ref()
            .is_some_and(|id| id.trim().is_empty() || !matches!(layer.kind, Kind::Scenery))
        {
            return Err(format!(
                "{} : utility_pole exige un identifiant et une couche de décor",
                check_lbl()
            )
            .into());
        }
        let texture = match (layer.kind, layer.image.as_deref(), layer.surface) {
            (Kind::Terrain, Some(image), Some(_)) | (Kind::Scenery, Some(image), None)
                if filename(image) =>
            {
                let bytes = fs::read(folder.join(image))
                    .map_err(|e| format!("{} : texture {image} : {e}", check_lbl()))?;
                scene::validate_car_texture(&bytes)
                    .map_err(|e| format!("{} : texture {image} : {e}", check_lbl()))?;
                bytes
            }
            (Kind::Collision, None, None) => Vec::new(),
            _ => {
                return Err(format!("{} : texture ou surface physique invalide", check_lbl()).into());
            }
        };
        if layer.vertices.is_empty() || !layer.vertices.len().is_multiple_of(3) {
            return Err(format!("{} : liste de triangles vide ou tronquée", check_lbl()).into());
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
                return Err(format!("{} : triangle {} invalide", check_lbl(), i + 1).into());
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
                name: layer.image.clone().unwrap_or_else(|| layer.name.clone()),
                repeat: layer.repeat,
                texture,
                vertices: ground_vertices,
            }),
            Kind::Scenery => {
                if layer.repeat {
                    return Err(format!("{} : répétition réservée au terrain", check_lbl()).into());
                }
                scenery.push(SceneryMaterial {
                    name: layer.image.clone().unwrap_or_else(|| layer.name.clone()),
                    texture,
                    retroreflectivity: 0.0,
                    cells,
                });
            }
            Kind::Collision => {}
        }
    }
    let mut props = Vec::new();
    for (name, triangles) in pole_faces {
        let lower = name.to_ascii_lowercase();
        let profile = if lower.contains("lamp") || lower.contains("metal") || lower.contains("light")
        {
            PoleProfile::METAL_LAMP
        } else if lower.contains("post") || lower.contains("sign") {
            PoleProfile::LIGHT_POST
        } else {
            PoleProfile::TIMBER
        };
        let (pole, faces) = split_pole_with_profile(&triangles, profile);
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
    let (route, length, splits, asphalt) =
        validate_route(&manifest.route, &terrain, position, manifest.heading)?;
    let calls_count = manifest.route.iter().filter(|n| n.call.is_some()).count();
    let track = RouteTrack::from_nodes(&manifest.route);
    let (position, heading, ground_hit) = match spawn_target {
        MapSpawn::Start | MapSpawn::Checkpoint(0) => (position, manifest.heading, ground_hit),
        MapSpawn::Checkpoint(checkpoint) => {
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
        }
        MapSpawn::StationMeters(station_m) => {
            if !station_m.is_finite() || station_m < 0.0 || station_m > length {
                return Err(format!(
                    "Chaînage --at-m hors limites (0.0 à {:.1} m)",
                    length
                )
                .into());
            }
            let sample = track.sample(station_m);
            let hit = terrain
                .ground(sample.position.xz(), sample.position.y)
                .ok_or("Sol absent au chaînage demandé")?;
            let spawn = vec3(sample.position.x, hit.height, sample.position.z);
            (spawn, sample.forward.x.atan2(sample.forward.y), hit)
        }
    };
    let stage_id = manifest.id.clone();
    Ok(Loaded {
        name: manifest.name,
        id: manifest.id,
        length,
        splits,
        calls_count,
        triangles,
        track: track.clone(),
        data: DriveData {
            stage_label: stage_id,
            installed_stage: None,
            sdk_asphalt: asphalt,
            stage: StageModel {
                ground,
                scenery,
                cloth_banners: Vec::new(),
                props,
                road_cables: Vec::new(),
                sky: None,
            },
            obstacles,
            terrain,
            position,
            heading,
            ground: ground_hit,
            route: timed.then_some(route),
            route_track: Some(track),
        },
    })
}

fn validate_route(
    nodes: &[Node],
    terrain: &Terrain,
    start: Vec3,
    heading: f32,
) -> Result<(Route, f32, usize, bool)> {
    if nodes.len() < 3
        || !nodes.last().is_some_and(|node| node.split)
        || Vec3::from(nodes[0].position).distance(start) > 2.0
        || nodes[0].split
        || nodes[0].call.is_some()
    {
        return Err("Tracé : départ, point intermédiaire ou arrivée invalide".into());
    }
    let mut length = 0.0;
    let mut asphalt_length = 0.0;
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
    let mut route = Route::authored(&points, terrain)?;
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
            let Some(hit) = terrain
                .ground(p.xz(), p.y)
                .filter(|hit| is_road(hit.surface) && (p.y - hit.height).abs() <= 2.0)
            else {
                return Err(format!(
                    "Tracé hors chaussée à {:.1} m près du point {}",
                    length + a.xz().distance(p.xz()),
                    i + 2
                )
                .into());
            };
            if step > 0 && hit.surface == ASPHALT {
                asphalt_length += span / steps as f32;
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
    Ok((route, length, splits, asphalt_length > 0.5 * length))
}

pub(in crate::drive) fn drive_data(
    folder: &Path,
    timed: bool,
    spawn: MapSpawn,
) -> Result<DriveData> {
    Ok(load(folder, timed, spawn)?.data)
}

pub(super) fn example_asphalt_dds() -> Result<Vec<u8>> {
    use image_dds::ddsfile::{AlphaMode, D3D10ResourceDimension, Dds, DxgiFormat, NewDxgiParams};

    let mut dds = Dds::new_dxgi(NewDxgiParams {
        height: 16,
        width: 16,
        depth: None,
        format: DxgiFormat::R8G8B8A8_UNorm,
        mipmap_levels: Some(1),
        array_layers: None,
        caps2: None,
        is_cubemap: false,
        resource_dimension: D3D10ResourceDimension::Texture2D,
        alpha_mode: AlphaMode::Opaque,
    })?;
    let mut pixels = Vec::with_capacity(16 * 16 * 4);
    for y in 0..16u8 {
        for x in 0..16u8 {
            let shade = 70 + (x.wrapping_mul(7).wrapping_add(y.wrapping_mul(13)) % 33);
            pixels.extend_from_slice(&[shade, shade, shade, 255]);
        }
    }
    dds.data = pixels;
    let mut bytes = Vec::new();
    dds.write(&mut bytes)?;
    Ok(bytes)
}

pub(super) fn minimal_example() -> Result<(Manifest, Vec<(&'static str, Vec<u8>)>)> {
    let mut vertices = Vec::with_capacity(18 * 6);
    for step in 0..18 {
        let z0 = -12.0 + step as f32 * 8.0;
        let z1 = z0 + 8.0;
        let a = [-5.0, 0.0, z0, -1.25, z0 * 0.25];
        let b = [-5.0, 0.0, z1, -1.25, z1 * 0.25];
        let c = [5.0, 0.0, z1, 1.25, z1 * 0.25];
        let d = [5.0, 0.0, z0, 1.25, z0 * 0.25];
        vertices.extend([a, b, c, a, c, d]);
    }
    let manifest = Manifest {
        version: VERSION,
        id: "exemple-sdk".to_owned(),
        name: "Exemple SDK".to_owned(),
        start: [0.0, 0.0, 0.0],
        heading: 0.0,
        route: vec![
            Node {
                position: [0.0, 0.0, 0.0],
                split: false,
                call: None,
            },
            Node {
                position: [0.0, 0.0, 40.0],
                split: true,
                call: None,
            },
            Node {
                position: [0.0, 0.0, 80.0],
                split: false,
                call: None,
            },
            Node {
                position: [0.0, 0.0, 120.0],
                split: true,
                call: None,
            },
        ],
        layers: vec![Layer {
            name: "Asphalte".to_owned(),
            kind: Kind::Terrain,
            surface: Some(ASPHALT),
            image: Some("asphalte.dds".to_owned()),
            repeat: true,
            utility_pole: None,
            vertices,
        }],
    };
    Ok((manifest, vec![("asphalte.dds", example_asphalt_dds()?)]))
}

pub(crate) fn export_example(folder: &Path) -> Result<()> {
    let (manifest, textures) = minimal_example()?;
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
