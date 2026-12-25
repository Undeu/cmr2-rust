use std::path::Path;

use crate::gfx::*;

use crate::frontend::{RaceOverlay, RaceResult};
use crate::gamepad::Gamepads;
use crate::{Result, archive, collision_mesh, decode};
use super::{
    DEFAULT_CAR, championship_calendar, damage, drive, frame_log, ground_color, map_sdk,
    obstacles, panels, physics, route, scene, setup, stage_model, terrain, vehicle,
};
use obstacles::Obstacles;
use physics::Car;
use route::Route;
use scene::Scene;
use setup::{CarSetup, Tires};
use stage_model::StageModel;
use terrain::{Terrain, start_pose};

mod serde_vec3_list {
    use glam::Vec3;
    use serde::{Deserialize, Deserializer, Serialize, Serializer};

    pub fn serialize<S: Serializer>(values: &[Vec3], serializer: S) -> Result<S::Ok, S::Error> {
        let arrays: Vec<[f32; 3]> = values.iter().map(|v| v.to_array()).collect();
        arrays.serialize(serializer)
    }

    pub fn deserialize<'de, D: Deserializer<'de>>(deserializer: D) -> Result<Vec<Vec3>, D::Error> {
        let arrays = Vec::<[f32; 3]>::deserialize(deserializer)?;
        Ok(arrays.into_iter().map(Vec3::from_array).collect())
    }
}

#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(crate) struct PersistentCarState {
    #[serde(default)]
    pub damage: damage::DamageState,
    #[serde(default, with = "serde_vec3_list")]
    pub shell_offsets: Vec<Vec3>,
    #[serde(default)]
    pub broken_windows: [bool; 4],
    #[serde(default)]
    pub detached_panels: [bool; panels::PANEL_COUNT],
}

impl PersistentCarState {
    pub fn repair_part(&mut self, part: damage::PartId) {
        self.damage.repair(part);
        if part == damage::PartId::Body {
            self.shell_offsets.clear();
            self.broken_windows = [false; 4];
            self.detached_panels = [false; panels::PANEL_COUNT];
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum Stage {
    #[default]
    Finland,
    Finland2,
    Finland3,
    Finland4,
    Finland5,
    Finland6,
    Finland7,
    Finland8,
    Finland9,
    Finland10,
    Greece,
    Greece2,
    Greece3,
    Greece4,
    Greece5,
    Greece6,
    Greece7,
    Greece8,
    Greece9,
    Greece10,
    Greece11,
    France,
    Sweden,
    Australia,
    Kenya,
    Italy,
    Uk,
}

impl Stage {
    pub(crate) const CLI_STAGE_LIST: &'static str = "finland-1..finland-10, greece-1..greece-11, france-1, sweden-1, australia-1, kenya-1, italy-1, uk-1";

    pub(crate) fn from_cli_id(id: &str) -> Option<Self> {
        match id {
            "finland-1" => Some(Self::Finland),
            "finland-2" => Some(Self::Finland2),
            "finland-3" => Some(Self::Finland3),
            "finland-4" => Some(Self::Finland4),
            "finland-5" => Some(Self::Finland5),
            "finland-6" => Some(Self::Finland6),
            "finland-7" => Some(Self::Finland7),
            "finland-8" => Some(Self::Finland8),
            "finland-9" => Some(Self::Finland9),
            "finland-10" => Some(Self::Finland10),
            "greece-1" => Some(Self::Greece),
            "greece-2" => Some(Self::Greece2),
            "greece-3" => Some(Self::Greece3),
            "greece-4" => Some(Self::Greece4),
            "greece-5" => Some(Self::Greece5),
            "greece-6" => Some(Self::Greece6),
            "greece-7" => Some(Self::Greece7),
            "greece-8" => Some(Self::Greece8),
            "greece-9" => Some(Self::Greece9),
            "greece-10" => Some(Self::Greece10),
            "greece-11" => Some(Self::Greece11),
            "france-1" => Some(Self::France),
            "sweden-1" => Some(Self::Sweden),
            "australia-1" => Some(Self::Australia),
            "kenya-1" => Some(Self::Kenya),
            "italy-1" => Some(Self::Italy),
            "uk-1" => Some(Self::Uk),
            _ => None,
        }
    }

    pub(crate) fn calendar_id(self) -> (&'static str, u8) {
        match self {
            Self::Finland => ("fin", 1),
            Self::Finland2 => ("fin", 2),
            Self::Finland3 => ("fin", 3),
            Self::Finland4 => ("fin", 4),
            Self::Finland5 => ("fin", 5),
            Self::Finland6 => ("fin", 6),
            Self::Finland7 => ("fin", 7),
            Self::Finland8 => ("fin", 8),
            Self::Finland9 => ("fin", 9),
            Self::Finland10 => ("fin", 10),
            Self::Greece => ("gre", 1),
            Self::Greece2 => ("gre", 2),
            Self::Greece3 => ("gre", 3),
            Self::Greece4 => ("gre", 4),
            Self::Greece5 => ("gre", 5),
            Self::Greece6 => ("gre", 6),
            Self::Greece7 => ("gre", 7),
            Self::Greece8 => ("gre", 8),
            Self::Greece9 => ("gre", 9),
            Self::Greece10 => ("gre", 10),
            Self::Greece11 => ("gre", 11),
            Self::France => ("fra", 1),
            Self::Sweden => ("swe", 1),
            Self::Australia => ("aus", 1),
            Self::Kenya => ("ken", 1),
            Self::Italy => ("ita", 1),
            Self::Uk => ("uk", 1),
        }
    }

    pub fn is_finland(&self) -> bool {
        *self == Self::Finland
    }

    pub fn is_finland_stage(self) -> bool {
        matches!(
            self,
            Self::Finland
                | Self::Finland2
                | Self::Finland3
                | Self::Finland4
                | Self::Finland5
                | Self::Finland6
                | Self::Finland7
                | Self::Finland8
                | Self::Finland9
                | Self::Finland10
        )
    }

    pub fn is_greece_stage(self) -> bool {
        matches!(
            self,
            Self::Greece
                | Self::Greece2
                | Self::Greece3
                | Self::Greece4
                | Self::Greece5
                | Self::Greece6
                | Self::Greece7
                | Self::Greece8
                | Self::Greece9
                | Self::Greece10
                | Self::Greece11
        )
    }

    pub fn is_tarmac_stage(self) -> bool {
        matches!(self, Self::France | Self::Italy)
    }

    pub fn uses_gravel_dust_wake(self) -> bool {
        self.is_finland_stage()
            || self.is_greece_stage()
            || matches!(self, Self::Australia | Self::Kenya | Self::Uk)
    }

    pub(crate) fn default_206_setup(self) -> CarSetup {
        match self {
            Self::Finland
            | Self::Finland2
            | Self::Finland3
            | Self::Finland4
            | Self::Finland5
            | Self::Finland6
            | Self::Finland7
            | Self::Finland8
            | Self::Finland9
            | Self::Finland10 => CarSetup::stock(Tires::DryGravel, -20, 5, 15, -1, false),
            Self::Greece
            | Self::Greece2
            | Self::Greece3
            | Self::Greece4
            | Self::Greece5
            | Self::Greece6
            | Self::Greece7
            | Self::Greece8
            | Self::Greece9
            | Self::Greece10
            | Self::Greece11 => CarSetup::stock(Tires::DryGravel, -25, 5, 15, -1, false),
            Self::France => CarSetup::stock(Tires::DryTarmac, -35, 15, 15, -1, true),
            Self::Sweden => CarSetup::stock(Tires::Snow, -25, 0, 10, -1, false),
            Self::Australia => CarSetup::stock(Tires::DryGravel, -25, 0, 15, -1, false),
            Self::Kenya => CarSetup::stock(Tires::DryGravel, -15, 5, 15, -1, false),
            Self::Italy => CarSetup::stock(Tires::DryTarmac, -40, 15, 20, -1, true),
            Self::Uk => CarSetup::stock(Tires::DryMud, -25, 5, 15, -1, false),
        }
    }

    pub(crate) fn default_car_setup(self, id: Option<&str>, tires: Tires) -> CarSetup {
        match id {
            None | Some(DEFAULT_CAR) => self.default_206_setup(),
            Some("stratos") => match self {
                Self::France | Self::Italy => CarSetup::stock(Tires::DryTarmac, -25, 10, 20, -1, true),
                Self::Sweden => CarSetup::stock(Tires::Snow, -15, 5, 15, -1, false),
                Self::Uk => CarSetup::stock(Tires::DryMud, -25, 5, 20, -1, false),
                Self::Finland
                | Self::Finland2
                | Self::Finland3
                | Self::Finland4
                | Self::Finland5
                | Self::Finland6
                | Self::Finland7
                | Self::Finland8
                | Self::Finland9
                | Self::Finland10
                | Self::Greece
                | Self::Greece2
                | Self::Greece3
                | Self::Greece4
                | Self::Greece5
                | Self::Greece6
                | Self::Greece7
                | Self::Greece8
                | Self::Greece9
                | Self::Greece10
                | Self::Greece11
                | Self::Australia
                | Self::Kenya => CarSetup::stock(Tires::DryGravel, -25, 5, 20, -1, false),
            },
            Some("impreza") => match self {
                Self::France | Self::Italy => CarSetup::stock(Tires::DryTarmac, -15, 10, 20, -1, true),
                Self::Sweden => CarSetup::stock(Tires::Snow, -15, 5, 15, -1, false),
                Self::Uk => CarSetup::stock(Tires::DryMud, -15, 5, 15, -1, false),
                Self::Finland
                | Self::Finland2
                | Self::Finland3
                | Self::Finland4
                | Self::Finland5
                | Self::Finland6
                | Self::Finland7
                | Self::Finland8
                | Self::Finland9
                | Self::Finland10
                | Self::Greece
                | Self::Greece2
                | Self::Greece3
                | Self::Greece4
                | Self::Greece5
                | Self::Greece6
                | Self::Greece7
                | Self::Greece8
                | Self::Greece9
                | Self::Greece10
                | Self::Greece11
                | Self::Australia
                | Self::Kenya => CarSetup::stock(Tires::DryGravel, -15, 5, 15, -1, false),
            },
            Some("mini") => match self {
                Self::France | Self::Italy => CarSetup::stock(Tires::DryTarmac, -25, 5, 15, -1, false),
                Self::Sweden => CarSetup::stock(Tires::Snow, -20, 10, 15, -1, false),
                Self::Uk => CarSetup::stock(Tires::DryMud, -20, 10, 15, -1, false),
                Self::Finland
                | Self::Finland2
                | Self::Finland3
                | Self::Finland4
                | Self::Finland5
                | Self::Finland6
                | Self::Finland7
                | Self::Finland8
                | Self::Finland9
                | Self::Finland10
                | Self::Greece
                | Self::Greece2
                | Self::Greece3
                | Self::Greece4
                | Self::Greece5
                | Self::Greece6
                | Self::Greece7
                | Self::Greece8
                | Self::Greece9
                | Self::Greece10
                | Self::Greece11
                | Self::Australia
                | Self::Kenya => CarSetup::stock(Tires::DryGravel, -20, 10, 15, -1, false),
            },
            Some(_) => CarSetup::with_tires(tires),
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Finland => "Finlande 1",
            Self::Finland2 => "Finlande 2",
            Self::Finland3 => "Finlande 3",
            Self::Finland4 => "Finlande 4",
            Self::Finland5 => "Finlande 5",
            Self::Finland6 => "Finlande 6",
            Self::Finland7 => "Finlande 7",
            Self::Finland8 => "Finlande 8",
            Self::Finland9 => "Finlande 9",
            Self::Finland10 => "Finlande 10",
            Self::Greece => "Grèce 1",
            Self::Greece2 => "Grèce 2",
            Self::Greece3 => "Grèce 3",
            Self::Greece4 => "Grèce 4",
            Self::Greece5 => "Grèce 5",
            Self::Greece6 => "Grèce 6",
            Self::Greece7 => "Grèce 7",
            Self::Greece8 => "Grèce 8",
            Self::Greece9 => "Grèce 9",
            Self::Greece10 => "Grèce 10",
            Self::Greece11 => "Grèce 11",
            Self::France => "France 1",
            Self::Sweden => "Suède 1",
            Self::Australia => "Australie 1",
            Self::Kenya => "Kenya 1",
            Self::Italy => "Italie 1",
            Self::Uk => "Royaume-Uni 1",
        }
    }
}

// The PC track uses +X as screen right when looking along +Z.
pub(crate) fn track_to_world(point: Vec3) -> Vec3 {
    point.with_x(-point.x)
}

pub(super) struct DriveData {
    pub(super) stage_label: String,
    pub(super) stage: StageModel,
    pub(super) installed_stage: Option<Stage>,
    pub(super) sdk_asphalt: bool,
    pub(super) obstacles: Obstacles,
    pub(super) terrain: Terrain,
    pub(super) position: Vec3,
    pub(super) heading: f32,
    pub(super) ground: terrain::Ground,
    pub(super) route: Option<Route>,
    pub(super) route_track: Option<map_sdk::RouteTrack>,}

impl DriveData {
    #[cfg(test)]
    pub(crate) fn load(game: &Path, timed: bool) -> Result<Self> {
        Self::load_installed(game, timed, Stage::Finland)
    }

    pub(crate) fn load_installed(game: &Path, timed: bool, selected: Stage) -> Result<Self> {
        let (country, prefix, number) = match selected {
            Stage::Finland => ("Finland", "fin", 1),
            Stage::Finland2 => ("Finland", "fin", 2),
            Stage::Finland3 => ("Finland", "fin", 3),
            Stage::Finland4 => ("Finland", "fin", 4),
            Stage::Finland5 => ("Finland", "fin", 5),
            Stage::Finland6 => ("Finland", "fin", 6),
            Stage::Finland7 => ("Finland", "fin", 7),
            Stage::Finland8 => ("Finland", "fin", 8),
            Stage::Finland9 => ("Finland", "fin", 9),
            Stage::Finland10 => ("Finland", "fin", 10),
            Stage::Greece => ("Greece", "gre", 1),
            Stage::Greece2 => ("Greece", "gre", 2),
            Stage::Greece3 => ("Greece", "gre", 3),
            Stage::Greece4 => ("Greece", "gre", 4),
            Stage::Greece5 => ("Greece", "gre", 5),
            Stage::Greece6 => ("Greece", "gre", 6),
            Stage::Greece7 => ("Greece", "gre", 7),
            Stage::Greece8 => ("Greece", "gre", 8),
            Stage::Greece9 => ("Greece", "gre", 9),
            Stage::Greece10 => ("Greece", "gre", 10),
            Stage::Greece11 => ("Greece", "gre", 11),
            Stage::France => ("France", "fra", 1),
            Stage::Sweden => ("Sweden", "swe", 1),
            Stage::Australia => ("Aus", "aus", 1),
            Stage::Kenya => ("Kenya", "ken", 1),
            Stage::Italy => ("Italy", "ita", 1),
            Stage::Uk => ("Uk", "uk", 1),
        };
        let root = game.join("Game/Tracks").join(country);
        let archive_name = format!("{prefix}{number:02}hi.bfl");
        let bytes = decode(&root.join(&archive_name))?;
        let entries = archive(&bytes)?;
        let entry = |extension: &str| -> Result<&[u8]> {
            let name = format!("{prefix}{number:02}.{extension}");
            entries
                .get(name.as_str())
                .copied()
                .ok_or_else(|| format!("{name} absent de {archive_name}").into())
        };
        let textures = decode(&root.join(format!("{prefix}hit.bfl")))?;
        let (mut stage, mut obstacles) = StageModel::load(&entries, &archive(&textures)?)?;
        let mut collision = collision_mesh(entry("hpc")?)?;
        // Keep PC identifiers scoped to the stage that supplied them.
        let surfaces: &[(u16, u16)] = match selected {
            Stage::Finland | Stage::Finland4 => &[],
            Stage::Finland2 => &[
                (23, 22),
                (37, 38),
                (45, terrain::ROCK),
                (49, 47),
                (59, terrain::DEEP_WATER),
                (79, 21),
            ],
            Stage::Finland3 => &[(36, 22), (76, 26)],
            Stage::Finland5 => &[
                (36, 22),
                (37, 38),
                (45, terrain::ROCK),
                (49, 47),
                (59, terrain::DEEP_WATER),
                (79, 21),
            ],
            Stage::Finland6 => &[(45, terrain::ROCK), (81, 48)],
            Stage::Finland7 => &[
                (45, terrain::ROCK),
                (59, terrain::DEEP_WATER),
                (79, 21),
                (90, 47),
            ],
            Stage::Finland8 => &[
                (36, 22),
                (37, 38),
                (45, terrain::ROCK),
                (49, 47),
                (59, terrain::DEEP_WATER),
            ],
            Stage::Finland9 => &[
                (45, terrain::ROCK),
                (79, 21),
                (81, 48),
                (89, terrain::DEEP_WATER),
                (90, 47),
            ],
            Stage::Finland10 => &[(31, 26), (45, terrain::ROCK)],
            Stage::Greece
            | Stage::Greece2
            | Stage::Greece3
            | Stage::Greece4
            | Stage::Greece5
            | Stage::Greece6
            | Stage::Greece7
            | Stage::Greece8
            | Stage::Greece9
            | Stage::Greece10
            | Stage::Greece11 => &[
                (3, 13),
                (4, 13),
                (5, 13),
                (6, 19),
                (7, 19),
                (8, 13),
                (9, 13),
                (10, 19),
                (11, 26),
                (12, 19),
                (25, 48),
                (27, 48),
                (30, 48),
                (31, 38),
                (35, 48),
                (36, 22),
                (39, terrain::SOIL_GRASS_EDGE_A),
                (40, terrain::SOIL_GRASS_EDGE_A),
                (44, terrain::SOIL_GRASS_EDGE_A),
                (45, terrain::ROCK),
                (72, terrain::SOIL_GRASS_EDGE_A),
                (77, terrain::SOIL_GRASS_EDGE_A),
                (81, terrain::SOIL_GRASS_EDGE_B),
            ],
            Stage::France => &[(0, terrain::ASPHALT)],
            Stage::Sweden => &[
                (45, terrain::ROCK),
                (62, terrain::GRAINY_SNOW),
                (63, terrain::PACKED_SNOW),
                (66, terrain::SNOW_BANK),
                (68, terrain::SNOW_FIELD),
                (82, terrain::SNOW_SCRUB),
            ],
            Stage::Australia => &[
                (2, terrain::GRAVEL_ROAD_A),
                (25, terrain::SOIL_GRASS_EDGE_B),
                (33, terrain::SOIL_GRASS_EDGE_B),
                (42, terrain::SOIL_SHOULDER_A),
                (83, terrain::SOIL_SHOULDER_A),
            ],
            Stage::Kenya => &[
                (0, terrain::ASPHALT),
                (3, terrain::GRAVEL_ROAD_A),
                (16, terrain::SOIL_SHOULDER_B),
                (17, terrain::SOIL_SHOULDER_A),
                (24, terrain::SOIL_GRASS_EDGE_A),
                (51, terrain::SOIL_GRASS_EDGE_B),
                (52, terrain::SOIL_SHOULDER_B),
                (93, terrain::GRAVEL_ROAD_A),
            ],
            Stage::Italy => &[
                (0, terrain::ASPHALT),
                (11, terrain::SOIL_GRASS_EDGE_A),
                (45, terrain::ROCK),
            ],
            Stage::Uk => &[
                (0, terrain::ASPHALT),
                (24, terrain::GRASS_VERGE_A),
                (80, terrain::SOIL_SHOULDER_C),
                (89, terrain::DEEP_WATER),
                (90, terrain::SOIL_SHOULDER_C),
            ],
        };
        for &(original, surface) in surfaces {
            if let Some(faces) = collision.surfaces.remove(&original) {
                collision.surfaces.entry(surface).or_default().extend(faces);
            }
        }
        let mut terrain = Terrain::new(collision);
        terrain.set_road_cables(std::mem::take(&mut stage.road_cables));
        let uncovered = stage.add_uncovered_terrain_slopes(&terrain, &mut obstacles)?;
        if std::env::var_os("CMR2_VERBOSE").is_some() {
            eprintln!("Spéciale PC : {uncovered} faces de talus hors HPC ajoutées aux obstacles");
        }
        let (mut position, mut heading) = start_pose(entry("bsp")?)?;
        let mut ground = terrain
            .ground(position.xz(), position.y)
            .ok_or_else(|| format!("Sol absent au départ de {}", selected.name()))?;
        let cat_bytes = entry("cat")?;
        if championship_calendar::ChampionshipCalendar::wrc_2000()
            .stage_for(Some(selected))
            .stage
            .is_super_special
        {
            let (lane_xz, lane_heading) = route::first_lane_pose(cat_bytes)?;
            let forward = vec2(heading.sin(), heading.cos());
            let lateral = (lane_xz - position.xz()).perp_dot(forward).abs();
            if !terrain::is_road(ground.surface) || lateral > 3.0 {
                let lane_ground = terrain
                    .ground(lane_xz, position.y + 2.0)
                    .or_else(|| terrain.ground(lane_xz, position.y))
                    .ok_or_else(|| {
                        format!("Sol absent sur la voie de départ de {}", selected.name())
                    })?;
                position = vec3(lane_xz.x, lane_ground.height, lane_xz.y);
                ground = lane_ground;
                let angle_diff = (lane_heading - heading + std::f32::consts::PI)
                    .rem_euclid(std::f32::consts::TAU)
                    - std::f32::consts::PI;
                if angle_diff.abs() > 0.25 {
                    heading = lane_heading;
                }
            }
        }
        let mut parsed_route = Route::read(cat_bytes, position.xz(), &terrain)?;
        let mut track_points = vec![position.xz()];
        track_points.extend(parsed_route.polyline_xz());
        let route_track = map_sdk::RouteTrack::from_xz_points(&track_points, &terrain, position.y);
        let route = if timed {
            parsed_route.load_calls(entry("cod")?)?;
            Some(parsed_route)
        } else {
            None
        };
        Ok(Self {
            stage_label: selected.name().to_owned(),
            stage,
            installed_stage: Some(selected),
            sdk_asphalt: false,
            obstacles,
            terrain,
            position,
            heading,
            ground,
            route,
            route_track,
        })
    }

    pub(crate) fn setup_stage(&self, id: Option<&str>) -> Stage {
        self.installed_stage.unwrap_or_else(|| {
            if self.sdk_asphalt && matches!(id, None | Some(DEFAULT_CAR) | Some("stratos")) {
                Stage::France
            } else {
                Stage::Finland
            }
        })
    }

    async fn play(
        self,
        game: &Path,
        overlay: &mut RaceOverlay<'_>,
        saved_setup: Option<CarSetup>,
        pads: &mut Gamepads,
        id: Option<&str>,
        initial_car: Option<PersistentCarState>,
    ) -> Result<Option<RaceResult>> {
        let package = vehicle::Package::load(game, id.unwrap_or(DEFAULT_CAR))?;
        let stock = self
            .setup_stage(id)
            .default_car_setup(id, package.vehicle.tires);
        let setup = saved_setup.unwrap_or(stock).fit_range(stock);
        let id = id.unwrap_or(DEFAULT_CAR);
        let (mut geometry, materials) = package.model_for_tires(setup.tires)?;
        let profile_path = package.directory.join("suspension.json");
        geometry.axles.apply_suspension_setup(setup);
        let mid_axle_z = 0.5 * (geometry.axles.axle_z[0] + geometry.axles.axle_z[1]);
        geometry.architecture = damage::VehicleArchitecture::from_layout_and_cg(
            package.vehicle.drive_layout(),
            geometry.axles.center_of_mass.z,
            mid_axle_z,
        );
        let mut spawn = Car::at_start_with_setup(
            self.position,
            self.heading,
            self.ground,
            geometry.axles,
            setup,
            package.vehicle.powertrain(setup),
        );
        spawn.footprint_profile = package.vehicle.footprint_profile(setup.tires);
        let sound = package.audio();
        let mut stage = self.stage;
        let mut terrain = self.terrain;
        terrain.ground_colors = ground_color::GroundColors::new(&stage.ground)?;
        let props = std::mem::take(&mut stage.props);
        let cockpit_stem = package.vehicle.cockpit_stem();
        let body_y_offset = package.vehicle.body_visual_y_offset();
        let scene = Scene::new(
            stage,
            self.installed_stage,
            geometry,
            materials,
            game,
            cockpit_stem.as_deref(),
            package.vehicle.cockpit_filter.as_ref(),
            package.vehicle.center_mirror_offset_m.map(Vec3::from_array),
            body_y_offset,
            Some(&terrain),
        )?;
        Ok(drive(
            terrain,
            self.obstacles,
            props,
            scene,
            spawn,
            game,
            self.route,
            self.route_track,
            self.stage_label,
            overlay,
            setup,
            pads,
            Some(&profile_path),
            id,
            sound,
            self.installed_stage,
            initial_car,
        )
        .await)
    }
}

pub(crate) async fn run_frontend(
    game: &Path,
    overlay: &mut RaceOverlay<'_>,
    setup: Option<CarSetup>,
    pads: &mut Gamepads,
    timed: bool,
    id: Option<&str>,
    stage: Stage,
    initial_car: Option<PersistentCarState>,
) -> Result<Option<RaceResult>> {
    if overlay.stage_label.is_empty() {
        overlay.stage_label = stage.name().to_owned();
    }
    if let Some(id) = id {
        overlay.vehicle_label = id.to_owned();
    }
    let data = DriveData::load_installed(game, timed, stage);
    let result = match data {
        Ok(data) => data.play(game, overlay, setup, pads, id, initial_car).await,
        Err(error) => Err(error),
    };
    if let Err(error) = &result {
        frame_log::launch_failure(id, stage.name(), timed, error.as_ref());
    }
    result
}

pub(crate) async fn run_map(
    game: &Path,
    overlay: &mut RaceOverlay<'_>,
    saved_setup: impl FnOnce(Stage) -> Option<CarSetup>,
    pads: &mut Gamepads,
    id: Option<&str>,
    folder: &Path,
    timed: bool,
    spawn: map_sdk::MapSpawn,
) -> Result<Option<RaceResult>> {
    let data = map_sdk::drive_data(folder, timed, spawn)?;
    let setup = saved_setup(data.setup_stage(id)).or_else(|| {
        if id.is_some() {
            return None;
        }
        match data.ground.surface {
            terrain::PACKED_SNOW | terrain::GRAINY_SNOW | terrain::ICE => {
                Some(CarSetup::with_tires(Tires::Snow))
            }
            _ => None,
        }
    });
    data.play(game, overlay, setup, pads, id, None).await
}

pub(crate) fn catalog() -> Result<Vec<(String, String)>> {
    vehicle::catalog()
}

pub(crate) fn export_206_profile(folder: &Path) -> Result<()> {
    vehicle::export_206_profile(folder)
}

pub(crate) fn stock_setup(game: &Path, id: Option<&str>, stage: Stage) -> Result<CarSetup> {
    match id {
        None | Some(DEFAULT_CAR) => Ok(stage.default_206_setup()),
        Some(car) => Ok(stage.default_car_setup(id, vehicle::Package::load(game, car)?.vehicle.tires)),
    }
}

pub(crate) fn check_car(game: &Path, id: &str) -> Result<()> {
    let package = vehicle::Package::load(game, id)?;
    package.validate_assets(game)?;
    println!("{} ({id}) : dossier SDK valide", package.vehicle.name);
    Ok(())
}

