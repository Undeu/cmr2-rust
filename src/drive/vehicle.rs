use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    io::Cursor,
    path::{Component, Path, PathBuf},
};

use macroquad::prelude::*;
use serde::Deserialize;

use crate::{CarMaterials, Result, car, car_materials, decode};

use super::{
    CarSetup, Tires,
    engine::EngineSpec,
    engine_audio::AudioSource,
    graphics::{CarGeometry, car_geometry_for, validate_car_texture},
    powertrain::{Powertrain, TransmissionSpec},
    suspension::ChassisSpec,
};

#[derive(Deserialize)]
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

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Vehicle {
    version: u32,
    pub name: String,
    model: Model,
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
    engine: EngineSpec,
    transmission: TransmissionSpec,
    brake_torque_nm: f32,
    front_brake_share: f32,
    underbody_clearance_m: f32,
    exhaust_m: Option<[f32; 3]>,
}

pub(super) struct Package {
    pub vehicle: Vehicle,
    pub directory: PathBuf,
    pub suspension: String,
    sound_directory: PathBuf,
    obj: Vec<u8>,
    mtl: Vec<u8>,
    textures: BTreeMap<String, Vec<u8>>,
}

pub(super) fn directory(id: &str) -> Result<PathBuf> {
    if !identifier(id) {
        return Err("Identifiant de voiture invalide (a-z, 0-9, tiret, soulignement)".into());
    }
    Ok(root().join(id))
}

fn root() -> PathBuf {
    std::env::var_os("CMR2_CARS").map_or_else(
        || Path::new(env!("CARGO_MANIFEST_DIR")).join("cars"),
        PathBuf::from,
    )
}

pub(super) fn catalog() -> Result<Vec<(String, String)>> {
    let mut cars = Vec::new();
    let entries = match fs::read_dir(root()) {
        Ok(entries) => entries,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(cars),
        Err(error) => return Err(error.into()),
    };
    for entry in entries {
        let entry = entry?;
        let id = entry.file_name().to_string_lossy().into_owned();
        let folder = entry.path();
        if id != "206" && identifier(&id) && folder.join("car.json").is_file() {
            match read_manifest(&folder) {
                Ok(vehicle) => cars.push((id, vehicle.name)),
                Err(error) => eprintln!("{} : {error}", folder.display()),
            }
        }
    }
    cars.sort_by(|a, b| a.1.cmp(&b.1).then(a.0.cmp(&b.0)));
    Ok(cars)
}

fn identifier(id: &str) -> bool {
    !id.is_empty()
        && id
            .bytes()
            .all(|byte| byte.is_ascii_lowercase() || byte.is_ascii_digit() || b"-_".contains(&byte))
}

fn read_manifest(folder: &Path) -> Result<Vehicle> {
    let path = folder.join("car.json");
    let vehicle: Vehicle = serde_json::from_slice(&fs::read(&path)?)
        .map_err(|error| format!("{} : {error}", path.display()))?;
    vehicle.validate()?;
    Ok(vehicle)
}

impl Package {
    pub fn load(game: &Path, id: &str) -> Result<Self> {
        let directory = directory(id)?;
        let vehicle = read_manifest(&directory)?;
        let suspension = fs::read_to_string(directory.join("suspension.json"))?;
        let (obj, mtl, textures) = match &vehicle.model {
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
                (obj, mtl, textures)
            }
            Model::Installed {
                stem,
                wheels,
                hidden_nodes,
            } => {
                let folder = game.join("Game/Cars");
                let model = decode(&folder.join(format!("{stem}N.c3d")))?;
                let archive = decode(&folder.join(format!("{stem}.bfl")))?;
                let export = car::export_model(
                    &model,
                    "model.mtl",
                    *wheels,
                    hidden_nodes,
                    false,
                    Some(stem),
                )?;
                let materials = car_materials(&export, &archive)?;
                let textures = materials
                    .textures
                    .into_iter()
                    .map(|(name, bytes)| (name, bytes.to_vec()))
                    .collect();
                (export.obj, materials.mtl, textures)
            }
        };
        let sound_directory = directory.join("sound");
        Ok(Self {
            vehicle,
            directory,
            suspension,
            sound_directory,
            obj,
            mtl,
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
        for (name, bytes) in &self.textures {
            validate_car_texture(bytes).map_err(|error| format!("Texture {name} : {error}"))?;
        }
        if let Some(audio) = self.audio() {
            audio.validate(game)?;
        }
        Ok(())
    }

    pub fn model(&self) -> Result<(CarGeometry, CarMaterials<'_>)> {
        let source = CarMaterials {
            mtl: self.mtl.clone(),
            textures: self
                .textures
                .iter()
                .map(|(name, bytes)| (name.clone(), bytes.as_slice()))
                .collect(),
        };
        let geometry = car_geometry_for(&self.obj, &source, Some(self))?;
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
        [rear, (front + rear) * 0.5, front].map(|z| vec3(0.0, height, z))
    }

    pub fn exhaust(&self) -> Option<Vec3> {
        self.exhaust_m.map(|position| {
            Vec3::from_array(position) + Vec3::Y * (self.body_offset_m + self.body_visual_offset_m)
        })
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
        Powertrain::with_specs(
            setup,
            self.engine,
            self.transmission,
            self.brake_torque_nm,
            Some(self.front_brake_share),
            self.chassis.wheel_inertia_kg_m2,
        )
    }

    fn validate(&self) -> Result<()> {
        if self.version != 1 || self.name.trim().is_empty() {
            return Err("Dossier SDK sans nom ou version différente de 1".into());
        }
        if !self.body_offset_m.is_finite()
            || !positive(self.underbody_clearance_m + self.body_offset_m)
        {
            return Err("Décalage physique de carrosserie invalide".into());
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
            .is_some_and(|sound| !identifier(sound))
        {
            return Err("Identifiant de son installé invalide".into());
        }
        let c = self.chassis;
        if !(0.0..1.0).contains(&c.front_weight_share)
            || c.mass_kg * c.front_weight_share <= 2.0 * c.unsprung_kg[0]
            || c.mass_kg * (1.0 - c.front_weight_share) <= 2.0 * c.unsprung_kg[1]
            || ![c.mass_kg, self.underbody_clearance_m, self.brake_torque_nm]
                .into_iter()
                .chain(c.center_height_m.axle_heights_m())
                .chain(c.unsprung_kg)
                .chain(c.wheel_radius_m)
                .chain(c.wheel_inertia_kg_m2)
                .chain(c.tire_grip_scale)
                .chain(c.inertia_kg_m2)
                .all(positive)
            || !c.aero_n_at_150_kmh.into_iter().all(nonnegative)
            || !(0.0..=1.0).contains(&self.front_brake_share)
        {
            return Err("Masse, inerties, rayons, freins ou répartition invalides".into());
        }
        let e = self.engine;
        if ![e.idle_rpm, e.redline_rpm, e.inertia_kg_m2]
            .into_iter()
            .all(positive)
            || e.redline_rpm <= e.idle_rpm + 400.0
            || !e.torque_nm.into_iter().flatten().all(nonnegative)
            || !e.torque_nm.windows(2).all(|pair| pair[0][0] < pair[1][0])
        {
            return Err("Régimes, inertie ou courbe moteur invalides".into());
        }
        let t = self.transmission;
        if !(1..=6).contains(&t.gear_count)
            || !t.gears[..t.gear_count as usize]
                .iter()
                .copied()
                .all(positive)
            || ![
                t.primary_ratio,
                t.final_drive,
                t.clutch_capacity_nm,
                -t.reverse_ratio,
            ]
            .into_iter()
            .all(positive)
            || !t.differential.into_iter().flatten().all(nonnegative)
        {
            return Err("Rapports, embrayage ou différentiels invalides".into());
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
