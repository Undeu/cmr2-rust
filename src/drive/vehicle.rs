use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    io::Cursor,
    path::{Component, Path, PathBuf},
};

use glam::*;
use serde::{Deserialize, Serialize};

use crate::{CarMaterials, Result, car, decode};

use super::{
    CarSetup, DEFAULT_CAR, Tires,
    engine::EngineSpec,
    engine_audio::AudioSource,
    scene::{
        CarGeometry, alternate_wheels, car_geometry_for, validate_car_texture, wheel_variant,
    },
    powertrain::{Powertrain, TransmissionSpec},
    suspension::{ChassisSpec, UNDERBODY_CLEARANCE_206, UNDERBODY_POINTS_206},
    suspension_profile::{TarmacAxle, tarmac_206},
};

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct WheelVariants {
    texture_stem: String,
    nodes: [usize; 4],
    models: [String; 2],
}

#[derive(Deserialize, Serialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
enum Model {
    Obj,
    Installed {
        stem: String,
        wheels: [usize; 4],
        #[serde(default)]
        hidden_nodes: Vec<usize>,
    },
}

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields)]
pub(super) struct CockpitNodeClipRule {
    pub node: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_z: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub abs_x_and_max_y: Option<[f32; 2]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub min_y: Option<f32>,
}

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields)]
pub(super) struct CockpitMirrorRule {
    pub node: usize,
    pub texture: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub min_x: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_y_offset: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub min_y_offset: Option<f32>,
    #[serde(default)]
    pub any_positive_x: bool,
}

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields)]
pub(super) struct CockpitFilterSpec {
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub skip_nodes: Vec<usize>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub skip_textures: Vec<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub firewall_z_m: Option<f32>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub node_clip_rules: Vec<CockpitNodeClipRule>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub mirror_left_rules: Vec<CockpitMirrorRule>,
}

impl CockpitFilterSpec {
    pub(super) fn default_for_stem(stem: &str) -> Self {
        let mut skip_nodes = vec![5];
        let mut mirror_left_rules = Vec::new();
        if stem == "206a5" {
            skip_nodes.extend([2, 3]);
            mirror_left_rules.extend([
                CockpitMirrorRule {
                    node: 0,
                    texture: "ap2int01".to_string(),
                    min_x: Some(0.44),
                    max_y_offset: None,
                    min_y_offset: None,
                    any_positive_x: false,
                },
                CockpitMirrorRule {
                    node: 0,
                    texture: "ap2int02".to_string(),
                    min_x: Some(0.48),
                    max_y_offset: Some(0.14),
                    min_y_offset: None,
                    any_positive_x: false,
                },
                CockpitMirrorRule {
                    node: 1,
                    texture: "ap2int02".to_string(),
                    min_x: None,
                    max_y_offset: None,
                    min_y_offset: Some(0.45),
                    any_positive_x: true,
                },
            ]);
        }
        Self {
            skip_nodes,
            skip_textures: vec!["bltmir".to_string()],
            firewall_z_m: None,
            node_clip_rules: vec![
                CockpitNodeClipRule {
                    node: 1,
                    max_z: Some(1.05),
                    abs_x_and_max_y: None,
                    min_y: None,
                },
                CockpitNodeClipRule {
                    node: 4,
                    max_z: None,
                    abs_x_and_max_y: Some([0.58, 0.40]),
                    min_y: Some(0.45),
                },
            ],
            mirror_left_rules,
        }
    }
}

#[derive(Clone, Copy, Default, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields)]
struct TarmacTransmissionSpec {
    #[serde(skip_serializing_if = "Option::is_none")]
    gears: Option<[f32; 6]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    primary_ratio: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    final_drive: Option<f32>,
}

impl TarmacTransmissionSpec {
    fn apply(self, transmission: &mut TransmissionSpec) {
        if let Some(gears) = self.gears {
            transmission.gears = gears;
        }
        if let Some(primary_ratio) = self.primary_ratio {
            transmission.primary_ratio = primary_ratio;
        }
        if let Some(final_drive) = self.final_drive {
            transmission.final_drive = final_drive;
        }
    }
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Vehicle {
    version: u32,
    pub name: String,
    model: Model,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    wheel_variants: Option<WheelVariants>,
    installed_sound: Option<String>,
    pub wheel_centers_m: Option<[[f32; 3]; 4]>,
    #[serde(default)]
    pub body_offset_m: f32,
    #[serde(default)]
    pub body_visual_offset_m: f32,
    #[serde(default)]
    pub rear_fender_visual_lift_m: f32,
    #[serde(default)]
    pub tires: Tires,
    pub chassis: ChassisSpec,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tarmac_suspension: Option<[TarmacAxle; 2]>,
    engine: EngineSpec,
    transmission: TransmissionSpec,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    tarmac_transmission: Option<TarmacTransmissionSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    tarmac_front_differential: Option<[f32; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    tarmac_rear_differential: Option<[f32; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    tarmac_centre_differential: Option<super::powertrain::CentreDifferentialSpec>,
    brake_torque_nm: f32,
    front_brake_share: f32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    tarmac_front_brake_share: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    handbrake_torque_nm: Option<f32>,
    underbody_clearance_m: f32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    underbody_points_z_m: Option<[f32; 3]>,
    exhaust_m: Option<[f32; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub installed_exhaust: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cockpit_stem: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cockpit_filter: Option<CockpitFilterSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub steering_wheel_max_deg: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub center_mirror_offset_m: Option<[f32; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tire_footprint: Option<super::footprint::Profile>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub damage: Option<super::damage::DamageSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub panels: Option<super::panels::PanelsSpec>,
}

enum CarMeshSource {
    Obj { obj: Vec<u8>, mtl: Vec<u8> },
    C3d(car::ParsedCarModel),
}

pub(super) struct Package {
    pub vehicle: Vehicle,
    pub directory: PathBuf,
    pub suspension: String,
    sound_directory: PathBuf,
    mesh: CarMeshSource,
    alternate: Option<[CarMeshSource; 2]>,
    textures: BTreeMap<String, Vec<u8>>,
}

fn extract_c3d_textures(
    texture_names: &std::collections::BTreeSet<String>,
    texture_archive: &[u8],
) -> Result<BTreeMap<String, Vec<u8>>> {
    let archive = crate::archive(texture_archive)?;
    let mut textures = BTreeMap::new();
    for name in texture_names {
        let filename = format!("{name}.dds");
        let dds = archive
            .get(filename.as_str())
            .ok_or_else(|| format!("Texture absente : {filename}"))?;
        if !dds.starts_with(b"DDS ") {
            return Err(format!("Texture DDS invalide : {filename}").into());
        }
        textures.insert(filename, dds.to_vec());
    }
    Ok(textures)
}

pub(super) fn directory(game: &Path, id: &str) -> Result<PathBuf> {
    if !identifier(id) {
        return Err("Identifiant de voiture invalide (a-z, 0-9, tiret, soulignement)".into());
    }
    if cfg!(feature = "demo") {
        return Ok(game.join("SdkCars").join(id));
    }
    let path = root().join(id);
    if id == DEFAULT_CAR && !path.join("car.json").is_file() {
        return Ok(default_package());
    }
    Ok(path)
}

fn resolve_default_package(exe_dir: Option<&Path>, cwd: Option<&Path>) -> PathBuf {
    let rel = Path::new("target/exports/car-sdk").join(DEFAULT_CAR);
    if let Some(dir) = exe_dir {
        let candidate = dir.join(&rel);
        if candidate.join("car.json").is_file() {
            return candidate;
        }
    }
    if let Some(dir) = cwd {
        let candidate = dir.join(&rel);
        if candidate.join("car.json").is_file() {
            return candidate;
        }
    }
    Path::new(env!("CARGO_MANIFEST_DIR")).join(rel)
}

fn default_package() -> PathBuf {
    let exe_dir = crate::storage::exe_dir();
    let cwd = std::env::current_dir().ok();
    resolve_default_package(exe_dir.as_deref(), cwd.as_deref())
}

fn resolve_root(override_dir: Option<&Path>, exe_dir: Option<&Path>, cwd: Option<&Path>) -> PathBuf {
    if let Some(dir) = override_dir
        && !dir.as_os_str().is_empty()
    {
        return dir.to_path_buf();
    }
    if let Some(dir) = exe_dir {
        let candidate = dir.join("cars");
        if candidate.is_dir() {
            return candidate;
        }
    }
    if let Some(dir) = cwd {
        let candidate = dir.join("cars");
        if candidate.is_dir() {
            return candidate;
        }
    }
    Path::new(env!("CARGO_MANIFEST_DIR")).join("cars")
}

fn root() -> PathBuf {
    let override_dir = std::env::var_os("CMR2_CARS").map(PathBuf::from);
    let exe_dir = crate::storage::exe_dir();
    let cwd = std::env::current_dir().ok();
    resolve_root(override_dir.as_deref(), exe_dir.as_deref(), cwd.as_deref())
}

pub(super) fn catalog() -> Result<Vec<(String, String)>> {
    let mut cars = Vec::new();
    let root = root();
    let entries = match fs::read_dir(&root) {
        Ok(entries) => Some(entries),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => None,
        Err(error) => return Err(error.into()),
    };
    for entry in entries.into_iter().flatten() {
        let entry = entry?;
        let id = entry.file_name().to_string_lossy().into_owned();
        let folder = entry.path();
        if identifier(&id) && folder.join("car.json").is_file() {
            match read_manifest(&folder) {
                Ok(vehicle) => cars.push((id, vehicle.name)),
                Err(error) => eprintln!("{} : {error}", folder.display()),
            }
        }
    }
    let fallback = default_package();
    if !root.join(DEFAULT_CAR).join("car.json").is_file() && fallback.join("car.json").is_file() {
        cars.push((DEFAULT_CAR.to_owned(), read_manifest(&fallback)?.name));
    }
    cars.sort_by(|a, b| (a.0 != DEFAULT_CAR, &a.1, &a.0).cmp(&(b.0 != DEFAULT_CAR, &b.1, &b.0)));
    Ok(cars)
}

fn identifier(id: &str) -> bool {
    !id.is_empty()
        && id
            .bytes()
            .all(|byte| byte.is_ascii_lowercase() || byte.is_ascii_digit() || b"-_".contains(&byte))
}

pub(super) fn read_manifest(folder: &Path) -> Result<Vehicle> {
    let path = folder.join("car.json");
    let bytes = fs::read(&path).map_err(|error| format!("{} : {error}", path.display()))?;
    let vehicle: Vehicle =
        serde_json::from_slice(&bytes).map_err(|error| format!("{} : {error}", path.display()))?;
    vehicle.validate()?;
    Ok(vehicle)
}

pub(super) fn export_206_profile(folder: &Path) -> Result<()> {
    let setup = CarSetup::default();
    let mut transmission = TransmissionSpec::default();
    transmission.final_drive *= setup.final_drive_percent() / 100.0;
    let mut chassis = ChassisSpec::default();
    chassis.steering_compliance_scale = Some(0.80);
    let vehicle = Vehicle {
        version: 1,
        name: "Peugeot 206 WRC".to_owned(),
        model: Model::Obj,
        wheel_variants: Some(WheelVariants {
            texture_stem: "206a1".to_owned(),
            nodes: [1, 2, 3, 4],
            models: ["206a1L".to_owned(), "206a1S".to_owned()],
        }),
        installed_sound: Some("206".to_owned()),
        wheel_centers_m: None,
        body_offset_m: super::BODY_VERTICAL_OFFSET,
        body_visual_offset_m: 0.0,
        rear_fender_visual_lift_m: 0.0,
        tires: setup.tires,
        chassis,
        tarmac_suspension: Some(tarmac_206()),
        engine: EngineSpec::default(),
        transmission,
        tarmac_transmission: None,
        // Preload (Nm), power and coast coefficients of the front plate pack.
        tarmac_front_differential: Some([16.8, 0.27, 0.0245]),
        tarmac_rear_differential: Some([41.0, 0.31, 0.06]),
        tarmac_centre_differential: None,
        brake_torque_nm: Powertrain::reference_brake_torque()
            * setup.brake_power_percent() as f32
            / 100.0,
        front_brake_share: setup.front_brake_percent() as f32 / 100.0,
        tarmac_front_brake_share: None,
        handbrake_torque_nm: None,
        underbody_clearance_m: UNDERBODY_CLEARANCE_206,
        underbody_points_z_m: Some(UNDERBODY_POINTS_206),
        exhaust_m: None,
        installed_exhaust: Some("206".to_owned()),
        cockpit_stem: None,
        cockpit_filter: Some(CockpitFilterSpec::default_for_stem("206a5")),
        steering_wheel_max_deg: None,
        center_mirror_offset_m: None,
        tire_footprint: None,
        damage: None,
        panels: None,
    };
    vehicle.validate()?;

    let source = match fs::read_to_string(super::suspension_profile::PROFILE_PATH) {
        Ok(source) => source,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => {
            super::suspension_profile::DEFAULT_PROFILE.to_owned()
        }
        Err(error) => return Err(error.into()),
    };
    let profile: super::suspension_profile::Profile = serde_json::from_str(&source)?;
    profile.validate()?;
    let suspension: serde_json::Value = serde_json::from_str(&source)?;

    fs::create_dir(folder)?;
    fs::write(
        folder.join("car.json"),
        serde_json::to_string_pretty(&vehicle)? + "\n",
    )?;
    fs::write(
        folder.join("suspension.json"),
        serde_json::to_string_pretty(&suspension)? + "\n",
    )?;
    println!("Profil SDK terre de la 206 : {}", folder.display());
    Ok(())
}

impl Package {
    pub fn load(game: &Path, id: &str) -> Result<Self> {
        let directory = directory(game, id)?;
        let vehicle = read_manifest(&directory)?;
        let suspension = fs::read_to_string(directory.join("suspension.json"))?;
        let (mesh, mut textures): (CarMeshSource, BTreeMap<_, _>) = match &vehicle.model {
            Model::Obj => {
                let obj = fs::read(directory.join("model.obj"))?;
                let mtl = fs::read(directory.join("model.mtl"))?;
                let (materials, _) = tobj::load_mtl_buf(&mut Cursor::new(&mtl))?;
                let textures = materials
                    .into_iter()
                    .filter_map(|material| material.diffuse_texture)
                    .map(|name| {
                        let path = Path::new(&name);
                        if !path
                            .components()
                            .all(|part| matches!(part, Component::Normal(_)))
                        {
                            return Err(format!("Chemin de texture invalide : {name}").into());
                        }
                        let bytes = fs::read(directory.join(path))
                            .map_err(|error| format!("Texture {name} : {error}"))?;
                        Ok((name, bytes))
                    })
                    .collect::<Result<_>>()?;
                (CarMeshSource::Obj { obj, mtl }, textures)
            }
            Model::Installed {
                stem,
                wheels,
                hidden_nodes,
            } => {
                let folder = game.join("Game/Cars");
                let model = decode(&folder.join(format!("{stem}N.c3d")))?;
                let archive = decode(&folder.join(format!("{stem}.bfl")))?;
                let parsed = car::parse_car_model(
                    &model,
                    *wheels,
                    hidden_nodes,
                    false,
                    Some(stem),
                )?;
                let mut textures = extract_c3d_textures(&parsed.textures, &archive)?;
                if let Ok(entries) = std::fs::read_dir(&directory) {
                    for entry in entries.flatten() {
                        let path = entry.path();
                        if path.is_file()
                            && path
                                .extension()
                                .and_then(|e| e.to_str())
                                .is_some_and(|e| e.eq_ignore_ascii_case("png"))
                            && let Some(name) = path.file_name().and_then(|n| n.to_str())
                        {
                            textures.insert(name.to_ascii_lowercase(), std::fs::read(&path)?);
                        }
                    }
                }
                (CarMeshSource::C3d(parsed), textures)
            }
        };
        let alternate = if let Some(variants) = &vehicle.wheel_variants {
            let cars = game.join("Game/Cars");
            let archive = decode(&cars.join(format!("{}.bfl", variants.texture_stem)))?;
            let mut load = |stem: &str| -> Result<CarMeshSource> {
                let data = decode(&cars.join(format!("{stem}.c3d")))?;
                let parsed =
                    car::parse_car_model(&data, variants.nodes, &[], false, None)?;
                textures.extend(extract_c3d_textures(&parsed.textures, &archive)?);
                Ok(CarMeshSource::C3d(parsed))
            };
            Some([load(&variants.models[0])?, load(&variants.models[1])?])
        } else {
            None
        };
        let sound_directory = directory.join("sound");
        Ok(Self {
            vehicle,
            directory,
            suspension,
            sound_directory,
            mesh,
            alternate,
            textures,
        })
    }

    pub fn audio(&self) -> Option<AudioSource<'_>> {
        if self.sound_directory.is_dir() {
            Some(AudioSource::Folder(&self.sound_directory))
        } else {
            self.vehicle
                .installed_sound
                .as_deref()
                .map(AudioSource::Installed)
        }
    }

    pub fn validate_assets(&self, game: &Path) -> Result<()> {
        self.model()?;
        if self.alternate.is_some() {
            self.model_for_tires(Tires::DryTarmac)?;
            self.model_for_tires(Tires::Snow)?;
        }
        for (name, bytes) in &self.textures {
            validate_car_texture(bytes).map_err(|error| format!("Texture {name} : {error}"))?;
        }
        if let Some(audio) = self.audio() {
            audio.validate(game)?;
        }
        Ok(())
    }

    pub fn model(&self) -> Result<(CarGeometry, CarMaterials<'_>)> {
        self.model_for_tires(Tires::DryGravel)
    }

    pub fn has_alternate_wheels(&self) -> bool {
        self.alternate.is_some()
    }

    pub fn model_for_tires(&self, tires: Tires) -> Result<(CarGeometry, CarMaterials<'_>)> {
        let mtl = match &self.mesh {
            CarMeshSource::Obj { mtl, .. } => mtl.clone(),
            CarMeshSource::C3d(_) => Vec::new(),
        };
        let source = CarMaterials {
            mtl,
            textures: self
                .textures
                .iter()
                .map(|(name, bytes)| (name.clone(), bytes.as_slice()))
                .collect(),
        };
        let wheels = wheel_variant(tires)
            .checked_sub(1)
            .zip(self.alternate.as_ref())
            .map(|(index, variants)| match &variants[index] {
                CarMeshSource::Obj { obj, mtl } => alternate_wheels(obj, mtl),
                CarMeshSource::C3d(parsed) => {
                    super::scene::alternate_wheels_from_parsed(parsed)
                }
            })
            .transpose()?;
        let geometry = match &self.mesh {
            CarMeshSource::Obj { obj, .. } => {
                car_geometry_for(obj, &source, Some(self), wheels)?
            }
            CarMeshSource::C3d(parsed) => {
                super::scene::car_geometry_from_parsed(parsed, &source, Some(self), wheels)?
            }
        };
        Ok((geometry, source))
    }
}

impl Vehicle {
    pub fn legacy_axes(&self) -> bool {
        matches!(self.model, Model::Installed { .. })
    }

    pub fn underbody(&self, axles: &super::suspension::Axles) -> [Vec3; 3] {
        let [front, rear] = axles.axle_z;
        let height = self.underbody_clearance_m + self.body_offset_m - axles.ride_height;
        self.underbody_points_z_m
            .unwrap_or([rear, (front + rear) * 0.5, front])
            .map(|z| vec3(0.0, height, z))
    }

    pub fn exhaust(&self) -> Option<Vec3> {
        self.exhaust_m.map(|position| {
            Vec3::from_array(position) + Vec3::Y * (self.body_offset_m + self.body_visual_offset_m)
        })
    }

    pub fn cin_stem(&self) -> Option<String> {
        if let Some(stem) = &self.installed_exhaust {
            return Some(stem.clone());
        }
        match &self.model {
            Model::Installed { stem, .. } if stem.len() >= 3 => Some(stem[..3].to_string()),
            _ => None,
        }
    }

    pub fn cockpit_stem(&self) -> Option<String> {
        if let Some(stem) = &self.cockpit_stem {
            return Some(stem.clone());
        }
        let stem = match &self.model {
            Model::Installed { stem, .. } => Some(stem.as_str()),
            Model::Obj => self
                .wheel_variants
                .as_ref()
                .map(|variants| variants.texture_stem.as_str()),
        }?;
        if stem.len() >= 3 {
            let suffix = &stem[stem.len() - 2..];
            let bytes = suffix.as_bytes();
            if bytes[0].is_ascii_alphabetic() && bytes[1].is_ascii_digit() {
                return Some(format!("{}a5", &stem[..stem.len() - 2]));
            }
        }
        None
    }

    pub fn body_visual_y_offset(&self) -> f32 {
        self.body_offset_m + self.body_visual_offset_m
    }

    pub fn drive_layout(&self) -> super::powertrain::DriveLayout {
        self.transmission.layout
    }

    pub fn adjustable_power_split(&self) -> bool {
        self.transmission.layout == super::powertrain::DriveLayout::Awd
    }

    pub fn driven_axle_index(&self) -> usize {
        use super::powertrain::DriveLayout;
        match self.transmission.layout {
            DriveLayout::Fwd => 0,
            DriveLayout::Rwd => 1,
            DriveLayout::Awd => 2,
        }
    }

    pub fn powertrain(&self, setup: CarSetup) -> Powertrain {
        let mut transmission = self.transmission;
        let front_brake_share = if setup.is_tarmac_suspension() {
            if let Some(tarmac) = self.tarmac_transmission {
                tarmac.apply(&mut transmission);
            }
            for (settings, tarmac) in transmission
                .differential
                .iter_mut()
                .zip([self.tarmac_front_differential, self.tarmac_rear_differential])
            {
                if let Some(tarmac) = tarmac {
                    *settings = tarmac;
                }
            }
            if let Some(centre) = self.tarmac_centre_differential {
                transmission.centre_differential = Some(centre);
            }
            self.tarmac_front_brake_share
                .unwrap_or(self.front_brake_share)
        } else {
            self.front_brake_share
        };
        Powertrain::with_specs(
            setup,
            self.engine,
            transmission,
            self.brake_torque_nm,
            front_brake_share,
            self.handbrake_torque_nm,
            self.chassis.wheel_inertia_kg_m2,
        )
    }

    pub fn footprint_profile(&self, tires: Tires) -> super::footprint::Profile {
        self.tire_footprint
            .unwrap_or_else(|| super::footprint::Profile::for_tires(tires))
    }

    fn validate(&self) -> Result<()> {
        if let Some(profile) = &self.tire_footprint {
            profile.validate()?;
        }
        if let Some(damage) = &self.damage {
            damage.validate()?;
        }
        if let Some(panels) = &self.panels {
            panels.validate()?;
        }
        if self.version != 1 || self.name.trim().is_empty() {
            return Err("Dossier SDK sans nom ou version différente de 1".into());
        }
        if !self.body_offset_m.is_finite()
            || !positive(self.underbody_clearance_m + self.body_offset_m)
        {
            return Err("Décalage physique de carrosserie invalide".into());
        }
        if self
            .underbody_points_z_m
            .is_some_and(|[rear, middle, front]| {
                ![rear, middle, front].into_iter().all(f32::is_finite)
                    || rear >= middle
                    || middle >= front
            })
        {
            return Err(
                "Positions des appuis sous caisse invalides (arrière, milieu, avant)".into(),
            );
        }
        if !self.body_visual_offset_m.is_finite() {
            return Err("Décalage visuel de carrosserie invalide".into());
        }
        if !nonnegative(self.rear_fender_visual_lift_m) {
            return Err("Relèvement visuel des ailes arrière invalide".into());
        }
        if let Model::Installed {
            stem,
            wheels,
            hidden_nodes,
        } = &self.model
            && (!identifier(stem)
                || wheels.iter().collect::<BTreeSet<_>>().len() != 4
                || wheels.iter().any(|wheel| hidden_nodes.contains(wheel)))
        {
            return Err("Modèle installé ou indices de roues invalides".into());
        }
        if self
            .installed_sound
            .as_deref()
            .into_iter()
            .chain(self.installed_exhaust.as_deref())
            .any(|stem| !identifier(stem))
        {
            return Err("Identifiant de son ou d’échappement installé invalide".into());
        }
        if let Some(variants) = &self.wheel_variants
            && (!identifier(&variants.texture_stem)
                || !variants.models.iter().all(|stem| {
                    stem.bytes()
                        .all(|byte| byte.is_ascii_alphanumeric() || b"-_".contains(&byte))
                        && !stem.is_empty()
                })
                || variants.nodes.iter().collect::<BTreeSet<_>>().len() != 4)
        {
            return Err("Variantes de roues SDK invalides".into());
        }
        if self.tarmac_suspension.is_some_and(|axles| {
            axles.into_iter().any(|axle| {
                !axle.camber_offset_deg.is_finite() || !axle.toe_in_offset_deg.is_finite()
            })
        }) {
            return Err("Carrossage ou pincement asphalte invalide".into());
        }
        let c = self.chassis;
        if c.drag_area_m2.is_some_and(|area| !nonnegative(area)) {
            return Err("Surface de traînée aérodynamique invalide".into());
        }
        if c.steering_compliance_scale.is_some_and(|scale| !positive(scale)) {
            return Err("Souplesse de crémaillère invalide".into());
        }
        if !(0.0..1.0).contains(&c.front_weight_share)
            || c.mass_kg * c.front_weight_share <= 2.0 * c.unsprung_kg[0]
            || c.mass_kg * (1.0 - c.front_weight_share) <= 2.0 * c.unsprung_kg[1]
            || ![c.mass_kg, self.underbody_clearance_m, self.brake_torque_nm]
                .into_iter()
                .chain(c.center_height_m.axle_heights_m())
                .chain(c.unsprung_kg)
                .chain(c.wheel_radius_m)
                .chain(c.wheel_inertia_kg_m2)
                .chain(c.inertia_kg_m2)
                .all(positive)
            || !c.aero_n_at_150_kmh.into_iter().all(nonnegative)
            || !(0.0..=1.0).contains(&self.front_brake_share)
        {
            return Err("Masse, inerties, rayons, freins ou répartition invalides".into());
        }
        if self
            .tarmac_front_brake_share
            .is_some_and(|share| !share.is_finite() || !(0.0..=1.0).contains(&share))
        {
            return Err("Répartition de freinage asphalte invalide".into());
        }
        if self.handbrake_torque_nm.is_some_and(|torque| !nonnegative(torque)) {
            return Err("Couple de frein à main invalide".into());
        }
        self.engine.validate()?;
        self.transmission.validate()?;
        if self.tarmac_transmission.is_some() || self.tarmac_centre_differential.is_some() {
            let mut tarmac_tx = self.transmission;
            if let Some(tarmac) = self.tarmac_transmission {
                tarmac.apply(&mut tarmac_tx);
            }
            if let Some(centre) = self.tarmac_centre_differential {
                tarmac_tx.centre_differential = Some(centre);
            }
            tarmac_tx.validate()?;
        }
        if ![self.tarmac_front_differential, self.tarmac_rear_differential]
            .into_iter()
            .flatten()
            .flatten()
            .all(nonnegative)
        {
            return Err("Différentiels asphalte invalides".into());
        }
        Ok(())
    }
}

fn positive(value: f32) -> bool {
    value.is_finite() && value > 0.0
}

fn nonnegative(value: f32) -> bool {
    value.is_finite() && value >= 0.0
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base_vehicle() -> Vehicle {
        let json = include_str!("../../cars/mini/car.json");
        serde_json::from_str(json).expect("valid built-in mini car.json")
    }

    #[test]
    fn manifests_in_repo_and_206_export_validate() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR"));
        for dir in [
            root.join("cars/205"),
            root.join("cars/focus"),
            root.join("cars/focus99"),
            root.join("cars/lancer"),
            root.join("cars/mini"),
            root.join("cars/stratos"),
        ] {
            read_manifest(&dir).unwrap_or_else(|e| panic!("{}: {e}", dir.display()));
        }
        let export_206 = default_package();
        if export_206.join("car.json").is_file() {
            read_manifest(&export_206).unwrap_or_else(|e| panic!("{}: {e}", export_206.display()));
        }
    }

    #[test]
    fn identifier_accepts_only_lowercase_alnum_dash_underscore() {
        for valid in ["206", "mini", "stratos", "my_car-1"] {
            assert!(identifier(valid), "{valid} should be valid");
        }
        for invalid in ["", "Mini", "car 1", "../206", "a/b"] {
            assert!(!identifier(invalid), "{invalid} should be invalid");
        }
    }

    #[test]
    fn vehicle_validate_rejects_invalid_fields() {
        assert!(base_vehicle().validate().is_ok());

        let mut bad = base_vehicle();
        bad.version = 2;
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.name = "   ".into();
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.body_offset_m = f32::NAN;
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.body_offset_m = -bad.underbody_clearance_m;
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.underbody_points_z_m = Some([0.0, 0.0, 1.0]);
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.body_visual_offset_m = f32::INFINITY;
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.rear_fender_visual_lift_m = -0.01;
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.model = Model::Installed {
            stem: "BadStem".into(),
            wheels: [1, 2, 3, 4],
            hidden_nodes: vec![],
        };
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.model = Model::Installed {
            stem: "mina1".into(),
            wheels: [1, 1, 3, 4],
            hidden_nodes: vec![],
        };
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.model = Model::Installed {
            stem: "mina1".into(),
            wheels: [1, 2, 3, 4],
            hidden_nodes: vec![2],
        };
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.installed_sound = Some("../bad".into());
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.installed_exhaust = Some("BAD".into());
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.wheel_variants = Some(WheelVariants {
            texture_stem: "206a1".into(),
            nodes: [1, 1, 3, 4],
            models: ["206a1L".into(), "206a1S".into()],
        });
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        let mut tarmac = tarmac_206();
        tarmac[0].camber_offset_deg = f32::NAN;
        bad.tarmac_suspension = Some(tarmac);
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.chassis.steering_compliance_scale = Some(0.0);
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.chassis.front_weight_share = 1.0;
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.chassis.unsprung_kg[0] = bad.chassis.mass_kg;
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.chassis.aero_n_at_150_kmh[0] = -1.0;
        assert!(bad.validate().is_err());

        let mut ok = base_vehicle();
        ok.chassis.drag_area_m2 = Some(0.0);
        assert!(ok.validate().is_ok());
        ok.chassis.drag_area_m2 = Some(0.82);
        assert!(ok.validate().is_ok());

        for invalid in [-0.01, f32::NAN, f32::INFINITY] {
            let mut bad = base_vehicle();
            bad.chassis.drag_area_m2 = Some(invalid);
            assert!(bad.validate().is_err(), "drag_area_m2={invalid} should be rejected");
        }

        let mut bad = base_vehicle();
        bad.front_brake_share = 1.1;
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.handbrake_torque_nm = Some(-10.0);
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.tarmac_front_differential = Some([-1.0, 0.2, 0.05]);
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.tarmac_front_brake_share = Some(1.1);
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.tarmac_front_brake_share = Some(f32::NAN);
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.tarmac_centre_differential = Some(super::super::powertrain::CentreDifferentialSpec {
            front_torque_share: Some(0.99),
            ..Default::default()
        });
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.tarmac_centre_differential = Some(super::super::powertrain::CentreDifferentialSpec {
            max_lock_nm: -5.0,
            ..Default::default()
        });
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.tarmac_centre_differential = Some(super::super::powertrain::CentreDifferentialSpec {
            brake_release: 1.5,
            ..Default::default()
        });
        assert!(bad.validate().is_err());

        let mut bad = base_vehicle();
        bad.tire_footprint = Some(
            serde_json::from_str(
                r#"{"tread_width_m": 0.01, "crown_drop_m": 0.006, "rubber_fraction": 0.68}"#,
            )
            .unwrap(),
        );
        assert!(bad.validate().is_err());
    }

    fn validate_against_schema(
        root_schema: &serde_json::Value,
        schema: &serde_json::Value,
        value: &serde_json::Value,
        path: &str,
    ) -> std::result::Result<(), String> {
        use serde_json::Value;

        if let Some(reference) = schema.get("$ref").and_then(Value::as_str) {
            let name = reference
                .strip_prefix("#/$defs/")
                .ok_or_else(|| format!("{path}: unsupported $ref {reference}"))?;
            let target = root_schema
                .get("$defs")
                .and_then(|defs| defs.get(name))
                .ok_or_else(|| format!("{path}: missing $defs/{name}"))?;
            return validate_against_schema(root_schema, target, value, path);
        }

        if let Some(options) = schema.get("oneOf").and_then(Value::as_array) {
            let matches = options
                .iter()
                .filter(|opt| validate_against_schema(root_schema, opt, value, path).is_ok())
                .count();
            if matches != 1 {
                return Err(format!("{path}: expected 1 oneOf match, got {matches}"));
            }
        }

        if let Some(expected) = schema.get("const")
            && value != expected
        {
            return Err(format!("{path}: expected const {expected}, got {value}"));
        }

        if let Some(variants) = schema.get("enum").and_then(Value::as_array)
            && !variants.contains(value)
        {
            return Err(format!("{path}: value {value} not in enum"));
        }

        if let Some(type_spec) = schema.get("type") {
            let matches_type = |t: &str| match t {
                "null" => value.is_null(),
                "boolean" => value.is_boolean(),
                "integer" => {
                    value.is_i64()
                        || value.is_u64()
                        || value.as_f64().is_some_and(|n| n.fract() == 0.0)
                }
                "number" => value.is_number(),
                "string" => value.is_string(),
                "array" => value.is_array(),
                "object" => value.is_object(),
                _ => false,
            };
            let ok = match type_spec {
                Value::String(t) => matches_type(t),
                Value::Array(list) => list.iter().filter_map(Value::as_str).any(matches_type),
                _ => false,
            };
            if !ok {
                return Err(format!("{path}: type mismatch for {value} (expected {type_spec})"));
            }
        }

        if let Some(n) = value.as_f64() {
            if let Some(min) = schema.get("minimum").and_then(Value::as_f64)
                && n < min
            {
                return Err(format!("{path}: {n} < minimum {min}"));
            }
            if let Some(min) = schema.get("exclusiveMinimum").and_then(Value::as_f64)
                && n <= min
            {
                return Err(format!("{path}: {n} <= exclusiveMinimum {min}"));
            }
            if let Some(max) = schema.get("maximum").and_then(Value::as_f64)
                && n > max
            {
                return Err(format!("{path}: {n} > maximum {max}"));
            }
            if let Some(max) = schema.get("exclusiveMaximum").and_then(Value::as_f64)
                && n >= max
            {
                return Err(format!("{path}: {n} >= exclusiveMaximum {max}"));
            }
        }

        if let Some(s) = value.as_str()
            && let Some(min_len) = schema.get("minLength").and_then(Value::as_u64)
            && (s.chars().count() as u64) < min_len
        {
            return Err(format!("{path}: string shorter than minLength {min_len}"));
        }

        if let Some(arr) = value.as_array() {
            if let Some(min) = schema.get("minItems").and_then(Value::as_u64)
                && (arr.len() as u64) < min
            {
                return Err(format!("{path}: len {} < minItems {min}", arr.len()));
            }
            if let Some(max) = schema.get("maxItems").and_then(Value::as_u64)
                && (arr.len() as u64) > max
            {
                return Err(format!("{path}: len {} > maxItems {max}", arr.len()));
            }
            if let Some(item_schema) = schema.get("items") {
                for (i, item) in arr.iter().enumerate() {
                    validate_against_schema(root_schema, item_schema, item, &format!("{path}[{i}]"))?;
                }
            }
        }

        if let Some(obj) = value.as_object() {
            if let Some(required) = schema.get("required").and_then(Value::as_array) {
                for req in required.iter().filter_map(Value::as_str) {
                    if !obj.contains_key(req) {
                        return Err(format!("{path}: missing required field '{req}'"));
                    }
                }
            }
            let props = schema.get("properties").and_then(Value::as_object);
            let deny_unknown = schema.get("additionalProperties") == Some(&Value::Bool(false));
            for (k, v) in obj {
                if let Some(prop_schema) = props.and_then(|p| p.get(k)) {
                    validate_against_schema(root_schema, prop_schema, v, &format!("{path}.{k}"))?;
                } else if deny_unknown {
                    return Err(format!("{path}: unknown field '{k}'"));
                }
            }
        }

        Ok(())
    }

    #[test]
    fn json_schemas_validate_all_cars_and_reject_invalid_documents() {
        let car_schema: serde_json::Value =
            serde_json::from_str(include_str!("../../cars/schemas/car.schema.json")).unwrap();
        let suspension_schema: serde_json::Value =
            serde_json::from_str(include_str!("../../cars/schemas/suspension.schema.json"))
                .unwrap();

        let root = Path::new(env!("CARGO_MANIFEST_DIR"));
        for car_path in [
            root.join("cars/205/car.json"),
            root.join("cars/escort/car.json"),
            root.join("cars/focus/car.json"),
            root.join("cars/focus99/car.json"),
            root.join("cars/lancer/car.json"),
            root.join("cars/metro/car.json"),
            root.join("cars/mini/car.json"),
            root.join("cars/puma/car.json"),
            root.join("cars/sierra/car.json"),
            root.join("cars/stratos/car.json"),
            root.join("cars/impreza/car.json"),
            default_package().join("car.json"),
        ] {
            if car_path.is_file() {
                let doc: serde_json::Value =
                    serde_json::from_str(&fs::read_to_string(&car_path).unwrap()).unwrap();
                validate_against_schema(&car_schema, &car_schema, &doc, &car_path.display().to_string())
                    .unwrap();
            }
        }

        for susp_path in [
            root.join("cars/205/suspension.json"),
            root.join("cars/escort/suspension.json"),
            root.join("cars/focus/suspension.json"),
            root.join("cars/focus99/suspension.json"),
            root.join("cars/lancer/suspension.json"),
            root.join("cars/metro/suspension.json"),
            root.join("cars/mini/suspension.json"),
            root.join("cars/puma/suspension.json"),
            root.join("cars/sierra/suspension.json"),
            root.join("cars/stratos/suspension.json"),
            root.join("cars/impreza/suspension.json"),
            root.join("cars/206/suspension.json"),
            default_package().join("suspension.json"),
        ] {
            if susp_path.is_file() {
                let doc: serde_json::Value =
                    serde_json::from_str(&fs::read_to_string(&susp_path).unwrap()).unwrap();
                validate_against_schema(
                    &suspension_schema,
                    &suspension_schema,
                    &doc,
                    &susp_path.display().to_string(),
                )
                .unwrap();
            }
        }

        let tarmac_206_path = root.join("cars/206/tarmac_suspension.json");
        let tarmac_doc: serde_json::Value =
            serde_json::from_str(&fs::read_to_string(&tarmac_206_path).unwrap()).unwrap();
        validate_against_schema(
            &car_schema,
            &serde_json::json!({"$ref": "#/$defs/tarmac_suspension"}),
            &tarmac_doc,
            &tarmac_206_path.display().to_string(),
        )
        .unwrap();

        // Negative checks: unknown field, missing required field, wrong type.
        let mut bad_car: serde_json::Value =
            serde_json::from_str(include_str!("../../cars/mini/car.json")).unwrap();
        bad_car.as_object_mut().unwrap().insert("unknown_field".into(), serde_json::json!(true));
        assert!(validate_against_schema(&car_schema, &car_schema, &bad_car, "bad_car").is_err());

        let mut bad_drag: serde_json::Value =
            serde_json::from_str(include_str!("../../cars/mini/car.json")).unwrap();
        bad_drag["chassis"]["drag_area_m2"] = serde_json::json!(-0.1);
        assert!(validate_against_schema(&car_schema, &car_schema, &bad_drag, "bad_drag").is_err());

        let mut missing_req: serde_json::Value =
            serde_json::from_str(include_str!("../../cars/mini/suspension.json")).unwrap();
        missing_req.as_object_mut().unwrap().remove("steering");
        assert!(
            validate_against_schema(&suspension_schema, &suspension_schema, &missing_req, "bad_susp")
                .is_err()
        );
    }

    #[test]
    fn peugeot_205_selects_gravel_and_tarmac_transmissions_and_split() {
        let p205: Vehicle =
            serde_json::from_str(include_str!("../../cars/205/car.json")).unwrap();
        p205.validate().unwrap();

        let gravel_pt = p205.powertrain(CarSetup::default());
        assert!((gravel_pt.spec().final_drive - 5.10).abs() < 1e-6);
        assert!((gravel_pt.spec().gears[0] - 2.85).abs() < 1e-6);
        assert!((gravel_pt.front_setup_shares()[0] - 0.36).abs() < 1e-6);
        assert!((gravel_pt.spec().centre_differential.unwrap().max_lock_nm - 210.0).abs() < 1e-6);
        assert!((gravel_pt.front_setup_shares()[1] - 0.58).abs() < 1e-6);

        let tarmac_pt = p205.powertrain(CarSetup::france());
        assert!((tarmac_pt.spec().final_drive - 5.35).abs() < 1e-6);
        assert!((tarmac_pt.spec().gears[0] - 2.62).abs() < 1e-6);
        assert!((tarmac_pt.front_setup_shares()[0] - 0.40).abs() < 1e-6);
        assert!((tarmac_pt.spec().centre_differential.unwrap().max_lock_nm - 175.0).abs() < 1e-6);
        assert!((tarmac_pt.front_setup_shares()[1] - 0.64).abs() < 1e-6);
    }

    #[test]
    fn impreza_selects_gravel_and_tarmac_transmissions() {
        let impreza: Vehicle =
            serde_json::from_str(include_str!("../../cars/impreza/car.json")).unwrap();
        impreza.validate().unwrap();

        let gravel = impreza.powertrain(CarSetup::default()).spec();
        assert!((gravel.final_drive - 5.65).abs() < 1e-6);
        assert!((gravel.gears[0] - 3.077).abs() < 1e-6);

        let tarmac = impreza.powertrain(CarSetup::france()).spec();
        assert!((tarmac.final_drive - 6.55).abs() < 1e-6);
        assert!((tarmac.gears[0] - 2.923).abs() < 1e-6);
    }

    #[test]
    fn lancer_selects_gravel_and_tarmac_transmissions_and_diffs() {
        let lancer: Vehicle =
            serde_json::from_str(include_str!("../../cars/lancer/car.json")).unwrap();
        lancer.validate().unwrap();

        let gravel_pt = lancer.powertrain(CarSetup::default());
        assert!((gravel_pt.spec().final_drive - 5.50).abs() < 1e-6);
        assert!((gravel_pt.spec().gears[0] - 3.083).abs() < 1e-6);
        assert!((gravel_pt.spec().centre_differential.unwrap().max_lock_nm - 195.0).abs() < 1e-6);
        assert!((gravel_pt.front_setup_shares()[1] - 0.63).abs() < 1e-6);

        let tarmac_pt = lancer.powertrain(CarSetup::france());
        assert!((tarmac_pt.spec().final_drive - 6.20).abs() < 1e-6);
        assert!((tarmac_pt.spec().gears[0] - 2.917).abs() < 1e-6);
        assert!((tarmac_pt.spec().centre_differential.unwrap().max_lock_nm - 180.0).abs() < 1e-6);
        assert!((tarmac_pt.front_setup_shares()[1] - 0.67).abs() < 1e-6);
    }

    #[test]
    fn sierra_selects_gravel_and_tarmac_transmissions_and_diffs() {
        let sierra: Vehicle =
            serde_json::from_str(include_str!("../../cars/sierra/car.json")).unwrap();
        sierra.validate().unwrap();
        assert_eq!(
            sierra.drive_layout(),
            super::super::powertrain::DriveLayout::Rwd
        );

        let gravel_pt = sierra.powertrain(CarSetup::default());
        assert_eq!(gravel_pt.spec().gear_count, 5);
        assert!((gravel_pt.spec().final_drive - 4.44).abs() < 1e-6);
        assert!((gravel_pt.spec().gears[0] - 2.95).abs() < 1e-6);
        assert!(gravel_pt.spec().centre_differential.is_none());
        assert!((gravel_pt.front_setup_shares()[1] - 0.60).abs() < 1e-6);

        let tarmac_pt = sierra.powertrain(CarSetup::france());
        assert_eq!(tarmac_pt.spec().gear_count, 5);
        assert!((tarmac_pt.spec().final_drive - 4.63).abs() < 1e-6);
        assert!((tarmac_pt.spec().gears[0] - 2.72).abs() < 1e-6);
        assert!(tarmac_pt.spec().centre_differential.is_none());
        assert!((tarmac_pt.front_setup_shares()[1] - 0.65).abs() < 1e-6);
    }

    #[test]
    fn escort_selects_gravel_and_tarmac_transmissions_and_diffs() {
        let escort: Vehicle =
            serde_json::from_str(include_str!("../../cars/escort/car.json")).unwrap();
        escort.validate().unwrap();
        assert_eq!(
            escort.drive_layout(),
            super::super::powertrain::DriveLayout::Rwd
        );
        assert!(!escort.engine.turbo);

        let gravel_pt = escort.powertrain(CarSetup::default());
        assert_eq!(gravel_pt.spec().gear_count, 5);
        assert!((gravel_pt.spec().final_drive - 4.44).abs() < 1e-6);
        assert!((gravel_pt.spec().gears[0] - 2.75).abs() < 1e-6);
        assert!(gravel_pt.spec().centre_differential.is_none());
        assert!((gravel_pt.front_setup_shares()[1] - 0.64).abs() < 1e-6);

        let tarmac_pt = escort.powertrain(CarSetup::france());
        assert_eq!(tarmac_pt.spec().gear_count, 5);
        assert!((tarmac_pt.spec().final_drive - 4.44).abs() < 1e-6);
        assert!((tarmac_pt.spec().gears[0] - 2.68).abs() < 1e-6);
        assert!(tarmac_pt.spec().centre_differential.is_none());
        assert!((tarmac_pt.front_setup_shares()[1] - 0.76).abs() < 1e-6);
    }

    #[test]
    fn metro_selects_gravel_and_tarmac_transmissions_and_diffs() {
        let metro: Vehicle =
            serde_json::from_str(include_str!("../../cars/metro/car.json")).unwrap();
        metro.validate().unwrap();
        assert_eq!(
            metro.drive_layout(),
            super::super::powertrain::DriveLayout::Awd
        );
        assert!(!metro.engine.turbo);

        let gravel_pt = metro.powertrain(CarSetup::default());
        assert_eq!(gravel_pt.spec().gear_count, 5);
        assert!((gravel_pt.spec().final_drive - 5.30).abs() < 1e-6);
        assert!((gravel_pt.spec().gears[0] - 2.88).abs() < 1e-6);
        let gravel_cd = gravel_pt.spec().centre_differential.unwrap();
        assert!((gravel_cd.front_torque_share.unwrap() - 0.35).abs() < 1e-6);
        assert!((gravel_pt.front_setup_shares()[1] - 0.58).abs() < 1e-6);

        let tarmac_pt = metro.powertrain(CarSetup::france());
        assert_eq!(tarmac_pt.spec().gear_count, 5);
        assert!((tarmac_pt.spec().final_drive - 5.50).abs() < 1e-6);
        assert!((tarmac_pt.spec().gears[0] - 2.65).abs() < 1e-6);
        let tarmac_cd = tarmac_pt.spec().centre_differential.unwrap();
        assert!((tarmac_cd.front_torque_share.unwrap() - 0.40).abs() < 1e-6);
        assert!((tarmac_pt.front_setup_shares()[1] - 0.69).abs() < 1e-6);
    }

    #[test]
    fn puma_selects_gravel_and_tarmac_transmissions_and_diffs() {
        let puma: Vehicle =
            serde_json::from_str(include_str!("../../cars/puma/car.json")).unwrap();
        puma.validate().unwrap();
        assert_eq!(
            puma.drive_layout(),
            super::super::powertrain::DriveLayout::Fwd
        );
        assert!(!puma.engine.turbo);

        let gravel_pt = puma.powertrain(CarSetup::default());
        assert_eq!(gravel_pt.spec().gear_count, 6);
        assert!((gravel_pt.spec().final_drive - 5.75).abs() < 1e-6);
        assert!((gravel_pt.spec().gears[0] - 2.92).abs() < 1e-6);
        assert!(gravel_pt.spec().centre_differential.is_none());
        assert!((gravel_pt.front_setup_shares()[0] - 1.0).abs() < 1e-6);
        assert!((gravel_pt.front_setup_shares()[1] - 0.70).abs() < 1e-6);

        let tarmac_pt = puma.powertrain(CarSetup::france());
        assert_eq!(tarmac_pt.spec().gear_count, 6);
        assert!((tarmac_pt.spec().final_drive - 5.55).abs() < 1e-6);
        assert!((tarmac_pt.spec().gears[0] - 2.75).abs() < 1e-6);
        assert!(tarmac_pt.spec().centre_differential.is_none());
        assert!((tarmac_pt.front_setup_shares()[0] - 1.0).abs() < 1e-6);
        assert!((tarmac_pt.front_setup_shares()[1] - 0.76).abs() < 1e-6);
    }

    #[test]
    fn focus_selects_gravel_and_tarmac_transmissions_and_diffs() {
        let focus: Vehicle =
            serde_json::from_str(include_str!("../../cars/focus/car.json")).unwrap();
        focus.validate().unwrap();
        assert_eq!(
            focus.drive_layout(),
            super::super::powertrain::DriveLayout::Awd
        );
        assert!(focus.engine.turbo);

        let gravel_pt = focus.powertrain(CarSetup::default());
        assert_eq!(gravel_pt.spec().gear_count, 6);
        assert!((gravel_pt.spec().final_drive - 5.55).abs() < 1e-6);
        assert!((gravel_pt.spec().gears[0] - 3.077).abs() < 1e-6);
        assert!(gravel_pt.spec().centre_differential.is_some());
        assert!((gravel_pt.front_setup_shares()[0] - 0.50).abs() < 1e-6);
        assert!((gravel_pt.front_setup_shares()[1] - 0.61).abs() < 1e-6);

        let tarmac_pt = focus.powertrain(CarSetup::france());
        assert_eq!(tarmac_pt.spec().gear_count, 6);
        assert!((tarmac_pt.spec().final_drive - 6.25).abs() < 1e-6);
        assert!((tarmac_pt.spec().gears[0] - 2.923).abs() < 1e-6);
        assert!(tarmac_pt.spec().centre_differential.is_some());
        assert!((tarmac_pt.front_setup_shares()[0] - 0.50).abs() < 1e-6);
        assert!((tarmac_pt.front_setup_shares()[1] - 0.65).abs() < 1e-6);
    }

    #[test]
    fn focus99_selects_gravel_and_tarmac_transmissions_and_diffs() {
        let focus99: Vehicle =
            serde_json::from_str(include_str!("../../cars/focus99/car.json")).unwrap();
        focus99.validate().unwrap();
        assert_eq!(
            focus99.drive_layout(),
            super::super::powertrain::DriveLayout::Awd
        );
        assert!(focus99.engine.turbo);
        assert_eq!(focus99.chassis.aero_n_at_150_kmh, [215.0, 330.0]);
        assert!((focus99.chassis.drag_area_m2.unwrap() - 0.76).abs() < 1e-6);
        let peak_nm = focus99
            .engine
            .torque_nm
            .iter()
            .map(|&[_, nm]| nm)
            .fold(0.0_f32, f32::max);
        assert!((peak_nm - 530.0).abs() < 1e-6);

        let gravel_pt = focus99.powertrain(CarSetup::default());
        assert_eq!(gravel_pt.spec().gear_count, 6);
        assert!((gravel_pt.spec().final_drive - 5.55).abs() < 1e-6);
        assert!((gravel_pt.spec().gears[0] - 3.077).abs() < 1e-6);
        assert!(gravel_pt.spec().centre_differential.is_some());
        assert!((gravel_pt.front_setup_shares()[0] - 0.50).abs() < 1e-6);
        assert!((gravel_pt.front_setup_shares()[1] - 0.61).abs() < 1e-6);

        let tarmac_pt = focus99.powertrain(CarSetup::france());
        assert_eq!(tarmac_pt.spec().gear_count, 6);
        assert!((tarmac_pt.spec().final_drive - 6.25).abs() < 1e-6);
        assert!((tarmac_pt.spec().gears[0] - 2.923).abs() < 1e-6);
        assert!(tarmac_pt.spec().centre_differential.is_some());
        assert!((tarmac_pt.front_setup_shares()[0] - 0.50).abs() < 1e-6);
        assert!((tarmac_pt.front_setup_shares()[1] - 0.65).abs() < 1e-6);
    }

    #[test]
    fn resolve_root_follows_portable_priority_order() {
        let base = std::env::temp_dir().join(format!("cmr2-vehicle-root-test-{}", std::process::id()));
        let exe_dir = base.join("exe");
        let cwd_dir = base.join("cwd");
        let override_dir = base.join("override");
        let _ = fs::remove_dir_all(&base);
        fs::create_dir_all(exe_dir.join("cars")).unwrap();
        fs::create_dir_all(cwd_dir.join("cars")).unwrap();

        assert_eq!(
            resolve_root(Some(&override_dir), Some(&exe_dir), Some(&cwd_dir)),
            override_dir
        );
        assert_eq!(
            resolve_root(None, Some(&exe_dir), Some(&cwd_dir)),
            exe_dir.join("cars")
        );
        assert_eq!(
            resolve_root(None, Some(&base.join("empty-exe")), Some(&cwd_dir)),
            cwd_dir.join("cars")
        );
        assert_eq!(
            resolve_root(None, Some(&base.join("empty-exe")), Some(&base.join("empty-cwd"))),
            Path::new(env!("CARGO_MANIFEST_DIR")).join("cars")
        );

        let _ = fs::remove_dir_all(&base);
    }
}
