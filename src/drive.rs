pub(crate) mod astronomy;
pub(crate) mod atmosphere;
mod body_contact;
mod camera;
pub(crate) mod championship_calendar;
pub(crate) mod damage;
mod development;
mod effects;
mod engine;
mod engine_audio;
mod exhaust;
mod footprint;
mod frame_log;
mod scene;
mod ground_color;
pub(crate) mod map_sdk;
mod mirrors;
mod obstacles;
mod panels;
mod physics;
mod poles;
mod powertrain;
mod props;
mod replay;
mod review;
mod route;
mod setup;
mod smoke_atlas;
mod stage_model;
mod suspension;
mod suspension_profile;
mod tarmac_hard;
mod terrain;
mod texture_mask;
mod tire;
mod vehicle;

const BODY_VERTICAL_OFFSET: f32 = 0.12;

use std::{collections::BTreeMap, path::Path, time::Instant};

use crate::gfx::*;

use crate::frontend::{RaceInput, RaceOverlay, RaceResult, Telemetry};
use crate::gamepad::{Button, Gamepads};
use crate::{Result, archive, collision_mesh, decode};
#[cfg(test)]
use crate::{car, car_materials};
use engine_audio::{AudioSource, CarAudio, EngineAudio};
use exhaust::{EXHAUST_TICK, Exhaust};
use frame_log::{FrameLog, FrameTiming, SuspensionLog};
use scene::Scene;
pub(crate) use scene::SetupCar;
#[cfg(test)]
use scene::car_geometry;
#[cfg(test)]
use scene::load_race_206;
use obstacles::{BillboardBasis, Obstacles};
use physics::{Car, Controls, STEP};
use props::{Prop, replay_props, step_props};
use replay::{Replay, ReplayCamera, SavedReplay, ghost_replay_path};
use route::Route;
pub(crate) use setup::{Adjustment, CarSetup, Tires};
use stage_model::StageModel;
use terrain::{Terrain, start_pose};
pub(crate) const DEFAULT_CAR: &str = "206";

#[derive(Clone, Debug, Default)]
pub(crate) struct PersistentCarState {
    pub damage: damage::DamageState,
    pub shell_offsets: Vec<Vec3>,
    pub broken_windows: [bool; 4],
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
            | Self::Kenya
            | Self::Uk => CarSetup::default(),
            Self::France | Self::Italy => CarSetup::france(),
            Self::Sweden => CarSetup::sweden(),
        }
    }

    pub(crate) fn default_car_setup(self, id: Option<&str>, tires: Tires) -> CarSetup {
        match id {
            None | Some(DEFAULT_CAR) => self.default_206_setup(),
            Some("stratos") if self.is_tarmac_stage() => CarSetup::stratos_france(),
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
fn track_to_world(point: Vec3) -> Vec3 {
    point.with_x(-point.x)
}

struct DriveData {
    stage_label: String,
    stage: StageModel,
    installed_stage: Option<Stage>,
    sdk_asphalt: bool,
    obstacles: Obstacles,
    terrain: Terrain,
    position: Vec3,
    heading: f32,
    ground: terrain::Ground,
    route: Option<Route>,
    route_track: Option<map_sdk::RouteTrack>,
}

impl DriveData {
    #[cfg(test)]
    fn load(game: &Path, timed: bool) -> Result<Self> {
        Self::load_installed(game, timed, Stage::Finland)
    }

    fn load_installed(game: &Path, timed: bool, selected: Stage) -> Result<Self> {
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
        let (mut stage, obstacles) = StageModel::load(&entries, &archive(&textures)?)?;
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

    fn setup_stage(&self, id: Option<&str>) -> Stage {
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

pub(super) async fn run_frontend(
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

pub(super) async fn run_map(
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

pub(super) fn catalog() -> Result<Vec<(String, String)>> {
    vehicle::catalog()
}

pub(super) fn export_206_profile(folder: &Path) -> Result<()> {
    vehicle::export_206_profile(folder)
}

pub(super) fn stock_setup(game: &Path, id: Option<&str>, stage: Stage) -> Result<CarSetup> {
    match id {
        None | Some(DEFAULT_CAR) => Ok(stage.default_206_setup()),
        Some(car) => Ok(stage.default_car_setup(id, vehicle::Package::load(game, car)?.vehicle.tires)),
    }
}

pub(super) fn check_car(game: &Path, id: &str) -> Result<()> {
    let package = vehicle::Package::load(game, id)?;
    package.validate_assets(game)?;
    println!("{} ({id}) : dossier SDK valide", package.vehicle.name);
    Ok(())
}

#[test]
#[ignore = "requiert les données de l’installation PC"]
fn drives_installed_sdk_cars_on_finland() -> Result<()> {
    use powertrain::DriveLayout;

    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let data = DriveData::load(&game, true)?;
    let nearby = data.obstacles.at(BillboardBasis::new(Vec3::Z));
    for (id, layout) in [("stratos", DriveLayout::Rwd), ("mini", DriveLayout::Fwd)] {
        let package = vehicle::Package::load(&game, id)?;
        let (geometry, _) = package.model()?;
        let axles = geometry.axles;
        println!("{id}: visual wheel widths (m) = {:?}", axles.wheel_widths);
        let [front_track, rear_track, wheelbase] = if id == "stratos" {
            [1.430, 1.460, 2.180]
        } else {
            [1.242, 1.203, 2.035]
        };
        let [fl, fr, rl, rr] = axles.wheels.map(|wheel| wheel.hub);
        assert!((fl.x - fr.x - front_track).abs() < 1e-6, "{id}");
        assert!((rl.x - rr.x - rear_track).abs() < 1e-6, "{id}");
        assert!((fl.z - rl.z - wheelbase).abs() < 1e-6, "{id}");
        let stock = CarSetup::with_tires(package.vehicle.tires);
        let mut neutral = axles;
        neutral.apply_suspension_setup(stock);
        assert_eq!(neutral.static_ride_height(), axles.static_ride_height());
        assert_eq!(stock.final_drive_scale(), 1.0);
        assert_eq!(stock.brake_scale(), 1.0);
        assert_eq!(stock.steering_scale(), 1.0);
        let mut setup = stock;
        for item in [
            Adjustment::Gearing,
            Adjustment::Suspension,
            Adjustment::BrakeBias,
        ] {
            setup.adjust(item, 1);
        }
        let mut axles = axles;
        axles.apply_suspension_setup(setup);
        assert!((neutral.static_ride_height() - axles.static_ride_height() - 0.005).abs() < 1e-6);
        let powertrain = package.vehicle.powertrain(setup);
        let [power, brake] = powertrain.front_setup_shares();
        assert_eq!(power, if layout == DriveLayout::Rwd { 0.0 } else { 1.0 });
        assert!(
            (brake - package.vehicle.powertrain(stock).front_setup_shares()[1] - 0.03).abs() < 1e-6
        );
        let mut car = Car::at_start(data.position, data.heading, data.ground, axles)
            .with_sdk_setup(setup, powertrain);
        let [driven, free] = if layout == DriveLayout::Rwd {
            [2, 0]
        } else {
            [0, 2]
        };
        let mut peak_torque = 0.0_f32;
        for tick in 0..360 {
            let controls = Controls {
                accelerate: if tick < 120 { 0.0 } else { 0.75 },
                handbrake: tick < 120,
                ..Default::default()
            };
            assert!(
                car.step(controls, &data.terrain, nearby, &geometry.collider, axles),
                "{id}, pas {tick}"
            );
            let torques = car.powertrain.shaft_torque;
            assert_eq!(&torques[free..free + 2], &[0.0; 2], "{id}");
            assert_eq!(car.powertrain.diff_torque[0], 0.0, "{id}");
            peak_torque = peak_torque.max(torques[driven].abs());
            if tick == 119 {
                assert!(
                    car.suspension_contacts
                        .iter()
                        .all(|contact| contact.tire_load > 100.0),
                    "{id}"
                );
                assert!(car.velocity.length() < 0.8, "{id}");
            }
        }
        assert!(peak_torque > 80.0, "{id} : {peak_torque} N·m");
        assert!(
            car.velocity.length() > 4.0,
            "{id} : {} m/s",
            car.velocity.length()
        );
    }
    Ok(())
}

#[test]
#[ignore = "requiert France 1 et la Peugeot 206 SDK"]
fn steering_assist_stays_stable_on_the_france_start() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = vehicle::Package::load(&game, DEFAULT_CAR)?;
    let data = DriveData::load_installed(&game, true, Stage::France)?;
    let nearby = data.obstacles.at(BillboardBasis::new(Vec3::Z));
    let setup = Stage::France.default_206_setup();
    let (geometry, _) = package.model_for_tires(setup.tires)?;
    let mut axles = geometry.axles;
    axles.apply_suspension_setup(setup);
    let mut car = Car::at_start_with_setup(
        data.position,
        data.heading,
        data.ground,
        axles,
        setup,
        package.vehicle.powertrain(setup),
    );
    let mut peak_jump = 0.0_f32;
    let mut peak_bias = 0.0_f32;
    let mut rolling_steps = 0;
    for tick in 0..720 {
        let previous_bias = car.steering_bias;
        let controls = Controls {
            accelerate: if tick < 120 { 0.0 } else { 0.7 },
            steering_assist: true,
            ..Controls::default()
        };
        assert!(car.step(controls, &data.terrain, nearby, &geometry.collider, axles));
        if car.velocity.length() * 3.6 > 15.0 {
            rolling_steps += 1;
            peak_bias = peak_bias.max(car.steering_bias.abs());
            peak_jump = peak_jump.max((car.steering_bias - previous_bias).abs());
        }
    }
    assert!(rolling_steps > 200);
    assert!(peak_bias.to_degrees() > 0.2, "assistance inactive");
    eprintln!(
        "France 1 : variation par pas {:.2}°, correction maximale {:.2}°",
        peak_jump.to_degrees(),
        peak_bias.to_degrees()
    );
    assert!(
        peak_jump.to_degrees() < 2.0,
        "variation sur un pas : {:.2}°, correction maximale : {:.2}°",
        peak_jump.to_degrees(),
        peak_bias.to_degrees()
    );
    Ok(())
}

#[test]
#[ignore = "requiert les données PC et la Peugeot 206 SDK"]
fn drives_with_distributed_footprint_on_installed_stages() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = vehicle::Package::load(&game, DEFAULT_CAR)?;
    for stage in [
        Stage::France,
        Stage::Finland,
        Stage::Finland2,
        Stage::Finland3,
        Stage::Finland4,
        Stage::Finland5,
        Stage::Finland6,
        Stage::Finland7,
        Stage::Finland8,
        Stage::Finland9,
        Stage::Finland10,
        Stage::Greece,
        Stage::Sweden,
        Stage::Australia,
        Stage::Kenya,
        Stage::Italy,
        Stage::Uk,
    ] {
        let data = DriveData::load_installed(&game, true, stage)?;
        let nearby = data.obstacles.at(BillboardBasis::new(Vec3::Z));
        let setup = stage.default_206_setup();
        let (geometry, _) = package.model_for_tires(setup.tires)?;
        let mut axles = geometry.axles;
        axles.apply_suspension_setup(setup);
        let spawn = Car::at_start_with_setup(
            data.position,
            data.heading,
            data.ground,
            axles,
            setup,
            package.vehicle.powertrain(setup),
        );
        let controls: Vec<_> = (0..600)
            .map(|tick| Controls {
                accelerate: if tick < 370 { 0.7 } else { 0.0 },
                brake: if tick >= 370 {
                    (0.7 - (tick - 370) as f32 / 120.0).max(0.0)
                } else {
                    0.0
                },
                steer: if (240..430).contains(&tick) {
                    0.16
                } else {
                    0.0
                },
                brake_only: true,
                ..Controls::default()
            })
            .collect();
        let mut car = spawn;
        let mut projected = 0;
        let mut loaded = 0;
        let mut mixed = 0;
        let start = Instant::now();
        for (tick, &input) in controls.iter().enumerate() {
            assert!(
                car.step(input, &data.terrain, nearby, &geometry.collider, axles),
                "{} pas {tick}",
                stage.name()
            );
            assert!(car.position.is_finite() && car.velocity.is_finite());
            for contact in car.suspension_contacts {
                let patch = contact.footprint;
                if contact.tire_load > 0.0 {
                    loaded += 1;
                    projected += usize::from(patch.projected);
                    mixed += usize::from(patch.surfaces.as_slice().len() > 1);
                    assert!(patch.pressure_pa.is_finite() && patch.pressure_pa > 0.0);
                } else if contact.tire_load == 0.0 {
                    assert_eq!(patch.length_m, 0.0);
                    assert_eq!(contact.tire.force, Vec2::ZERO);
                }
            }
        }
        assert!(
            projected > loaded / 2,
            "{} : {projected}/{loaded}",
            stage.name()
        );
        eprintln!(
            "{} : {:.1} µs/pas, {projected}/{loaded} empreintes projetées, {mixed} mixtes",
            stage.name(),
            start.elapsed().as_secs_f64() * 1e6 / controls.len() as f64,
        );
    }
    Ok(())
}

#[test]
#[ignore = "requiert les données PC et la Peugeot 206 SDK"]
fn greece_1_bush_passage_stays_fast_and_soft() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = vehicle::Package::load(&game, DEFAULT_CAR)?;
    let data = DriveData::load_installed(&game, true, Stage::Greece)?;
    let nearby = data.obstacles.at(BillboardBasis::new(Vec3::Z));
    let setup = Stage::Greece.default_206_setup();
    let (geometry, _) = package.model_for_tires(setup.tires)?;
    let mut axles = geometry.axles;
    axles.apply_suspension_setup(setup);
    let pos = vec2(-1184.5, 221.3);
    let ground = data
        .terrain
        .ground(pos, 45.0)
        .ok_or("Sol absent près du buisson Grèce 1")?;
    let heading = std::f32::consts::FRAC_PI_2; // +X toward (-1182.0, 221.45)
    let mut car = Car::at_start_with_setup(
        vec3(pos.x, ground.height, pos.y),
        heading,
        ground,
        axles,
        setup,
        package.vehicle.powertrain(setup),
    );
    car.velocity = vec3(12.0, 0.0, 0.0);
    let mut props = data.stage.props;
    let mut brush_hits = 0usize;
    let mut rigid_hits = 0usize;
    let start = Instant::now();
    for _ in 0..120 {
        let previous = car;
        let input = Controls {
            accelerate: 0.5,
            ..Controls::default()
        };
        assert!(car.step(input, &data.terrain, nearby, &geometry.collider, axles));
        if car.scenery_hits > 0 {
            rigid_hits += 1;
        }
        if data
            .obstacles
            .brush_contact(&geometry.collider, previous.pose(), car.pose())
            .is_some()
        {
            brush_hits += 1;
        }
        props::step_props(
            &mut props,
            &data.obstacles,
            &geometry.collider,
            &data.terrain,
            BillboardBasis::new(Vec3::Z),
            previous,
            &mut car,
            axles,
            None,
        );
    }
    let avg_ms = start.elapsed().as_secs_f64() * 1000.0 / 120.0;
    eprintln!(
        "Grèce 1 buisson : {avg_ms:.3} ms/pas, brush_hits={brush_hits}, rigid_hits={rigid_hits}"
    );
    assert!(avg_ms < 0.5, "pas physique trop lent sur le buisson Grèce : {avg_ms:.3} ms/pas");
    assert!(brush_hits > 0, "le buisson Grèce 1 doit déclencher brush_contact");
    assert_eq!(rigid_hits, 0, "le buisson Grèce 1 ne doit plus bloquer comme un mur rigide");
    Ok(())
}

#[test]
#[ignore = "requiert l’installation PC et l’export Blender SDK 206 sous CMR2_CARS ou dans les exports locaux"]
fn drives_exported_206_sdk_on_finland() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = vehicle::Package::load(&game, DEFAULT_CAR)?;
    package.validate_assets(&game)?;
    assert!(package.vehicle.adjustable_power_split());
    let (exported, _) = package.model()?;
    assert_eq!(
        exported.panel_triangle_count(panels::PanelId::MirrorL),
        14,
        "base 206 should auto-extract left mirror"
    );
    assert_eq!(
        exported.panel_triangle_count(panels::PanelId::MirrorR),
        14,
        "base 206 should auto-extract right mirror"
    );
    let archive = decode(&game.join("Game/Cars/206a1.bfl"))?;
    let setup = CarSetup::default();
    let (installed, _) = load_race_206(&game, &archive, setup.tires)?;
    let profile = std::fs::read_to_string(suspension_profile::PROFILE_PATH)?;
    let mut installed_axles = installed.axles.with_profile(&profile)?;
    let mut exported_axles = exported.axles;
    installed_axles.apply_suspension_setup(setup);
    exported_axles.apply_suspension_setup(setup);
    for (original, sdk) in installed_axles.wheels.iter().zip(exported_axles.wheels) {
        assert!(original.hub.distance(sdk.hub) < 0.00005);
    }
    for (original, sdk) in installed_axles
        .underbody
        .iter()
        .zip(exported_axles.underbody)
    {
        assert!(original.distance(sdk) < 0.00005);
    }
    let data = DriveData::load(&game, false)?;
    let nearby = data.obstacles.at(BillboardBasis::new(Vec3::Z));
    let spawn = |axles| Car::at_start(data.position, data.heading, data.ground, axles);
    let mut original = spawn(installed_axles).with_setup(setup);
    let mut sdk = spawn(exported_axles).with_sdk_setup(setup, package.vehicle.powertrain(setup));
    let mut axle_torque = [0.0_f32; 2];
    let mut peak_speed = 0.0_f32;
    for tick in 0..480 {
        let controls = Controls {
            accelerate: if (120..400).contains(&tick) {
                0.75
            } else {
                0.0
            },
            handbrake: tick < 120,
            steer: if (220..320).contains(&tick) {
                0.10
            } else {
                0.0
            },
            brake: if tick >= 400 { 0.5 } else { 0.0 },
            ..Default::default()
        };
        for (car, geometry, axles) in [
            (&mut original, &installed, installed_axles),
            (&mut sdk, &exported, exported_axles),
        ] {
            assert!(car.step(controls, &data.terrain, nearby, &geometry.collider, axles));
        }
        let distance = original.position.distance(sdk.position);
        assert!(distance < 0.08, "écart {distance:.3} m au pas {tick}");
        peak_speed = peak_speed.max(sdk.velocity.length());
        for (peak, wheels) in axle_torque
            .iter_mut()
            .zip(sdk.powertrain.shaft_torque.chunks_exact(2))
        {
            *peak = peak.max((wheels[0] + wheels[1]).abs());
        }
    }
    assert!(axle_torque.into_iter().all(|torque| torque > 100.0));
    assert!(peak_speed > 8.0 && sdk.velocity.length() < peak_speed);
    println!(
        "206 SDK : {:.1} km/h, couples AV/AR {axle_torque:?} N·m",
        peak_speed * 3.6
    );
    Ok(())
}

fn bound_controls(keys: [KeyCode; 10]) -> Controls {
    let active = |key| is_key_down(key) || is_key_pressed(key);
    Controls {
        accelerate: f32::from(active(keys[2])),
        brake: f32::from(active(keys[3])),
        handbrake: active(keys[4]),
        steer: f32::from(active(keys[0])) - f32::from(active(keys[1])),
        ..Controls::default()
    }
}

fn apply_step_impacts(
    car: &Car,
    chassis_mass_kg: f32,
    scene: &mut Scene,
    mut damage: Option<&mut damage::DamageState>,
    particles: &mut effects::Effects,
) {
    let pose = car.pose();
    let inv_rot = pose.rotation.inverse();
    for (hit, is_ground, is_scrape) in [
        (car.impacts.scenery, false, false),
        (car.impacts.ground, true, false),
        (car.impacts.scrape, false, true),
        (car.impacts.sign, false, false),
    ] {
        if hit.energy_j <= 0.0 {
            continue;
        }
        let local_point = inv_rot * (hit.position - pose.position);
        let local_normal = inv_rot * hit.normal;
        let mut def = scene.shell_mut().apply_impact(
            local_point,
            local_normal,
            hit.energy_j,
            chassis_mass_kg,
        );
        if def.total_displacement_m <= 1e-6 {
            def = scene.shell().sample_distribution(local_point, 0.55);
        }
        scene.check_panel_latch_deformation();
        if !is_ground {
            let car_vel = car.velocity;
            scene.panels_mut().apply_impact_ex(
                local_point,
                hit.energy_j,
                pose,
                car_vel,
                chassis_mass_kg,
                is_scrape,
            );
        }
        let body_ratio = scene.shell().body_damage_ratio();
        let center = scene.shell().center();
        let half = scene.shell().half_extents();
        if let Some(dmg) = damage.as_deref_mut() {
            dmg.apply_impact(
                local_point,
                center,
                half,
                hit.energy_j,
                chassis_mass_kg,
                is_ground,
                is_scrape,
                &def,
                body_ratio,
            );
        }
        for zone in 0..4 {
            if scene.shell().window_zone_max_dent(zone) > 0.026 {
                particles.break_window(zone, car);
            }
        }
    }
}

fn chase_camera(car: &Car, terrain: &Terrain) -> Vec3 {
    let forward = car.forward();
    let offset = vec3(-forward.x * 6.9, 2.85, -forward.y * 6.9);
    let mut eye = car.position + offset;
    if let Some(ground) = terrain.ground(eye.xz(), car.position.y) {
        eye.y = eye.y.max(ground.height + 1.1);
    }
    eye
}

fn camera_target(car: &Car) -> Vec3 {
    let forward = car.forward();
    car.position + vec3(forward.x * 4.1, 0.95, forward.y * 4.1)
}

struct DriveSession {
    terrain: Terrain,
    obstacles: Obstacles,
    props: Vec<Prop>,
    scene: Scene,
    spawn: Car,
    car: Car,
    previous_car: Car,
    damage: damage::DamageState,
    initial_shell_offsets: Vec<Vec3>,
    particles: effects::Effects,
    exhaust: Exhaust,
    exhaust_elapsed: f32,
    audio: Option<EngineAudio>,
    firework_sinks: Vec<rodio::Sink>,
    frame_log: Option<FrameLog>,
    suspension_log: Option<SuspensionLog>,
    f9_snaps: Option<frame_log::F9SnapRecorder>,
    sim_clock_s: f32,
    eye: Vec3,
    weather_eye: Vec3,
    billboard: BillboardBasis,
    elapsed: f32,
    development_mode: bool,
    frametime_history: development::FrametimeHistory,
    damage_overlay: bool,
    orbit: camera::Orbit,
    head_motion: camera::CockpitHeadMotion,
    free_camera: camera::FreeCamera,
    last_camera_mode: camera::CameraMode,
    route: Option<Route>,
    route_track: Option<map_sdk::RouteTrack>,
    replay: Option<Replay>,
    ghost: Option<SavedReplay>,
    ghost_path: Option<std::path::PathBuf>,
    stage_id: String,
    car_id: String,
    finish: Option<RaceResult>,
    arrival_eye: Vec3,
    arrival_cut: bool,
    replay_started: bool,
    finish_impacts: physics::Impacts,
    review_loops: u32,
    harnesses: review::ReviewHarnesses,
    #[cfg(not(feature = "demo"))]
    map_review: Option<map_sdk::MapReview>,
    #[cfg(feature = "acoustics")]
    acoustic_enabled: bool,
    #[cfg(feature = "acoustics")]
    trackside: bool,
    #[cfg(feature = "acoustics")]
    audio_cut: u32,
    #[cfg(feature = "acoustics")]
    previous_view: Option<(usize, bool, bool, bool, bool)>,
    #[cfg(feature = "acoustics")]
    trackside_eye: Vec3,
    initial_car: Option<PersistentCarState>,
    stage_label: String,
    setup: CarSetup,
    installed_stage: Option<Stage>,
    env_mirrors_enabled: bool,
    automated_review: bool,
}

impl DriveSession {
    fn reset_stage(&mut self, race: &mut RaceOverlay<'_>) {
        if let Some(log) = &mut self.suspension_log {
            log.reset();
        }
        if let Some(snaps) = &mut self.f9_snaps {
            snaps.reset();
        }
        self.sim_clock_s = 0.0;
        self.car = self.spawn;
        self.previous_car = self.spawn;
        self.props.iter_mut().for_each(Prop::reset);
        self.eye = chase_camera(&self.car, &self.terrain);
        self.elapsed = 0.0;
        self.exhaust_elapsed = 0.0;
        self.exhaust.reset();
        if let Some(audio) = &self.audio {
            audio.reset_transients();
        }
        self.scene.reset_exhaust();
        if let Some(state) = &self.initial_car {
            if state.shell_offsets.len() == self.initial_shell_offsets.len() {
                self.scene.shell_mut().restore_offsets(&state.shell_offsets);
            } else {
                self.scene
                    .shell_mut()
                    .restore_offsets(&self.initial_shell_offsets);
            }
            self.scene
                .panels_mut()
                .apply_detached_flags(state.detached_panels);
            self.damage = state.damage.clone();
            self.particles.reset();
            self.particles.set_broken_windows(state.broken_windows);
        } else {
            self.scene
                .shell_mut()
                .restore_offsets(&self.initial_shell_offsets);
            self.scene.panels_mut().reset();
            self.damage = damage::DamageState::new(self.damage.difficulty);
            self.particles.reset();
        }
        self.scene.sync_panel_collider();
        self.scene.reset_mirrors();
        self.head_motion.reset();
        self.firework_sinks.clear();
        self.orbit = camera::Orbit::default();
        self.free_camera.exit();
        if let Some(route) = &mut self.route {
            route.reset();
            self.replay = Some(Replay::new(self.spawn));
        }
        race.reset();
    }

    fn update_audio(
        &self,
        paused: bool,
        reset: bool,
        impacts: physics::Impacts,
        accelerate: f32,
        race: &RaceOverlay<'_>,
    ) {
        if let Some(audio) = &self.audio {
            if !reset {
                audio.impacts(impacts);
            }
            audio.volume(if paused { 0.0 } else { race.effects() });
            audio.update(
                CarAudio::from(&self.car),
                self.exhaust.sound(),
                paused,
                !reset
                    && race.countdown() != Some(0.0)
                    && self.car.powertrain.holding_launch_rpm(accelerate),
            );
        }
    }
}

async fn drive(
    terrain: Terrain,
    obstacles: Obstacles,
    props: Vec<Prop>,
    mut scene: Scene,
    mut spawn: Car,
    game: &Path,
    mut route: Option<Route>,
    route_track: Option<map_sdk::RouteTrack>,
    stage_label: String,
    race: &mut RaceOverlay<'_>,
    setup: CarSetup,
    pads: &mut Gamepads,
    profile_path: Option<&Path>,
    vehicle_id: &str,
    sound: Option<AudioSource<'_>>,
    installed_stage: Option<Stage>,
    initial_car: Option<PersistentCarState>,
) -> Option<RaceResult> {
    prevent_quit();
    obstacles.prepare_particle_casts();
    let tire_profile_path = (!cfg!(feature = "demo"))
        .then(|| std::env::var_os("CMR2_TIRE_PROFILE").map(std::path::PathBuf::from))
        .flatten();
    if let Some(path) = &tire_profile_path {
        match footprint::Profile::read(path) {
            Ok(profile) => spawn.footprint_profile = profile,
            Err(error) => eprintln!("Profil de pneu refusé : {error}"),
        }
    }
    let mut car = spawn;
    let previous_car = spawn;
    let damage = initial_car
        .as_ref()
        .map(|s| s.damage.clone())
        .unwrap_or_else(|| damage::DamageState::new(damage::Difficulty::Intermediate));
    let initial_shell_offsets = scene.shell().offsets();
    if let Some(state) = &initial_car {
        if state.shell_offsets.len() == initial_shell_offsets.len() {
            scene.shell_mut().restore_offsets(&state.shell_offsets);
        }
        scene.panels_mut().apply_detached_flags(state.detached_panels);
        scene.sync_panel_collider();
    }
    let weather = {
        #[cfg(not(feature = "demo"))]
        let env_weather = effects::Weather::from_env();
        #[cfg(feature = "demo")]
        let env_weather: Option<effects::Weather> = None;
        env_weather.unwrap_or_else(|| {
            race.weather_choice
                .map_or(effects::Weather::Clear, |choice| {
                    effects::Weather::from_menu(
                        choice,
                        matches!(
                            spawn.surface,
                            terrain::PACKED_SNOW | terrain::GRAINY_SNOW | terrain::ICE
                        ),
                    )
                })
        })
    };
    let mut particles = effects::Effects::new(
        weather,
        effects::Preview::from_env(),
        race.championship_finale,
        installed_stage,
    );
    if let Some(exhaust_pos) = scene.exhaust_position {
        particles.set_exhaust_pose(exhaust_pos, scene.exhaust_direction);
    }
    particles.set_rain_surfaces(std::mem::take(&mut scene.rain_surfaces));
    if let Some(state) = &initial_car {
        particles.set_broken_windows(state.broken_windows);
    }
    let fireworks_audio = particles
        .fires_rockets()
        .then(|| {
            decode(&game.join("Game/Bigfiles/FireWork.bfl"))
                .inspect_err(|error| eprintln!("Sons des feux d’artifice indisponibles : {error}"))
                .ok()
        })
        .flatten();
    let firework_samples = fireworks_audio.as_deref().and_then(|data| {
        archive(data)
            .inspect_err(|error| eprintln!("Sons des feux d’artifice indisponibles : {error}"))
            .ok()
    });
    let firework_sinks = Vec::new();
    let volume = race.effects();
    let mut exhaust = Exhaust::new([0.0; 5]);
    let exhaust_elapsed = 0.0;
    let audio = EngineAudio::start_with_volume(
        game,
        sound,
        scene.exhaust_pan,
        volume,
        spawn.powertrain.engine.spec.idle_rpm,
        spawn.powertrain.engine.spec.redline_rpm,
        &mut exhaust,
        #[cfg(feature = "acoustics")]
        engine_audio::acoustics::Geometry::new(&terrain, &obstacles),
        #[cfg(feature = "acoustics")]
        race.binaural(),
    )
    .inspect_err(|error| eprintln!("Sortie audio indisponible : {error}"))
    .ok();
    let env_mirrors_enabled = if cfg!(feature = "demo") {
        true
    } else {
        std::env::var("CMR2_MIRRORS").as_deref() != Ok("0")
    };
    let harnesses = review::ReviewHarnesses::from_env(&mut race.camera);
    #[cfg(not(feature = "demo"))]
    let map_review = map_sdk::MapReview::from_env(
        &stage_label,
        route_track.as_ref(),
        &terrain,
        camera::DRIVING_FOVY,
    );
    #[cfg(not(feature = "demo"))]
    let automated_review = harnesses.is_active() || map_review.is_some();
    #[cfg(feature = "demo")]
    let automated_review = harnesses.is_active();
    let (frame_log, suspension_log, f9_snaps) = if automated_review
        || (cfg!(feature = "demo") && std::env::var("CMR2_DEMO_LOGS").as_deref() != Ok("1"))
    {
        (None, None, None)
    } else {
        (
            FrameLog::start()
                .inspect_err(|error| eprintln!("Journal de roulage indisponible : {error}"))
                .ok(),
            SuspensionLog::start(setup, vehicle_id, &spawn.powertrain)
                .inspect_err(|error| eprintln!("Journal des suspensions indisponible : {error}"))
                .ok(),
            Some(frame_log::F9SnapRecorder::new(&stage_label)),
        )
    };
    let sim_clock_s = 0.0_f32;
    let eye = chase_camera(&car, &terrain);
    let weather_eye = eye;
    let billboard = billboard_basis(camera_target(&car), eye);
    let elapsed = 0.0;
    let development_mode = false;
    let damage_overlay = true;
    let orbit = camera::Orbit::default();
    let head_motion = camera::CockpitHeadMotion::default();
    let free_camera = camera::FreeCamera::default();
    let last_camera_mode = camera::CameraMode::from_index(race.camera);
    #[cfg(feature = "acoustics")]
    let (acoustic_enabled, trackside, audio_cut, previous_view) = (true, false, 0_u32, None);
    #[cfg(feature = "acoustics")]
    let trackside_eye = {
        let direction = spawn.forward();
        let ahead = vec3(direction.x, 0.0, direction.y);
        let position = spawn.position + ahead * 12.0 + ahead.cross(Vec3::Y) * 8.0;
        let height = terrain
            .ground(position.xz(), spawn.position.y)
            .map_or(spawn.position.y, |ground| ground.height);
        vec3(position.x, height + 1.7, position.z)
    };
    race.reset();
    let mut replay = route.as_ref().map(|_| Replay::new(spawn));
    let stage_id = race.stage_label.clone();
    let car_id = race.vehicle_label.clone();
    let ghost_path = (!automated_review && route.is_some())
        .then(|| ghost_replay_path(&stage_id, &car_id));
    let ghost = ghost_path
        .as_ref()
        .and_then(|path| SavedReplay::load(path).ok());
    let mut finish: Option<RaceResult> = None;
    let mut arrival_eye = eye;
    let arrival_cut = true;
    let replay_started = false;
    let finish_impacts = physics::Impacts::default();
    let review_loops = 0;
    #[cfg(not(feature = "demo"))]
    if race.review.is_some() {
        // Explicit rendering fixture: traverse the installed timing gates,
        // without claiming this is a physical or manually driven stage.
        let Some(route) = route.as_mut() else {
            eprintln!("Review fixture ignorée : spéciale non chronométrée");
            return None;
        };
        let points = route.review_points();
        let mut previous = spawn.position.xz();
        for (index, point) in points.iter().enumerate() {
            let direction = (*point - previous).normalize_or_zero();
            let Some(ground) = terrain.ground(*point, car.position.y) else {
                eprintln!("Review fixture interrompue : sol introuvable au point {index}");
                return None;
            };
            car = Car::at_start_with_setup(
                vec3(point.x, ground.height, point.y),
                direction.x.atan2(direction.y),
                ground,
                scene.axles,
                setup,
                spawn.powertrain,
            );
            let time = (index + 1) as f32 * STEP;
            let done = route.update(previous, *point, time);
            if let Some(replay) = replay.as_mut() {
                replay.record(car, Default::default(), 0, done);
            }
            previous = *point;
            if done {
                race.review_clock(time);
                finish = Some(RaceResult {
                    time,
                    splits: route.split_times().to_vec(),
                    exit: crate::frontend::FinishExit::Service,
                    car_state: PersistentCarState {
                        damage: damage.clone(),
                        shell_offsets: scene.shell().offsets(),
                        broken_windows: particles.broken_windows(),
                        detached_panels: scene.panels().detached_flags(),
                    },
                });
                break;
            }
        }
        let Some(result) = finish.as_ref() else {
            eprintln!("Review fixture interrompue : ligne d'arrivée non franchie");
            return None;
        };
        assert_eq!(result.splits.len(), 8);
        race.begin_replay(result);
        arrival_eye = chase_camera(&car, &terrain);
        eprintln!(
            "Review fixture: {} cumulative gates, total {:.3}s; not a driven stage",
            result.splits.len(),
            result.time
        );
    }
    pads.set_wheel_config(race.wheel_config());
    let mut session = Box::new(DriveSession {
        terrain,
        obstacles,
        props,
        scene,
        spawn,
        car,
        previous_car,
        damage,
        initial_shell_offsets,
        particles,
        exhaust,
        exhaust_elapsed,
        audio,
        firework_sinks,
        frame_log,
        suspension_log,
        f9_snaps,
        sim_clock_s,
        eye,
        weather_eye,
        billboard,
        elapsed,
        development_mode,
        frametime_history: development::FrametimeHistory::default(),
        damage_overlay,
        orbit,
        head_motion,
        free_camera,
        last_camera_mode,
        route,
        route_track,
        replay,
        ghost,
        ghost_path,
        stage_id,
        car_id,
        finish,
        arrival_eye,
        arrival_cut,
        replay_started,
        finish_impacts,
        review_loops,
        harnesses,
        #[cfg(not(feature = "demo"))]
        map_review,
        #[cfg(feature = "acoustics")]
        acoustic_enabled,
        #[cfg(feature = "acoustics")]
        trackside,
        #[cfg(feature = "acoustics")]
        audio_cut,
        #[cfg(feature = "acoustics")]
        previous_view,
        #[cfg(feature = "acoustics")]
        trackside_eye,
        initial_car,
        stage_label,
        setup,
        installed_stage,
        env_mirrors_enabled,
        automated_review,
    });
    loop {
        let pad = pads.poll();
        if session.finish.is_some() {
            let early_exit: Option<Option<RaceResult>> = {
                let DriveSession {
                    terrain,
                    obstacles,
                    props,
                    scene,
                    car,
                    initial_shell_offsets,
                    particles,
                    exhaust,
                    exhaust_elapsed,
                    audio,
                    firework_sinks,
                    billboard,
                    weather_eye,
                    elapsed,
                    replay,
                    finish,
                    arrival_eye,
                    arrival_cut,
                    replay_started,
                    finish_impacts,
                    review_loops,
                    #[cfg(feature = "acoustics")]
                    acoustic_enabled,
                    #[cfg(feature = "acoustics")]
                    audio_cut,
                    ..
                } = &mut *session;
                if let Some(result) = finish.as_mut() {
                    let Some(replay) = replay.as_mut() else {
                        return finish.take();
                    };
            let rewound = match race.finish_input(&pad) {
                crate::frontend::FinishInput::Exit(exit) => {
                    #[cfg(not(feature = "demo"))]
                    if race.review.is_some() {
                        assert!(
                            *review_loops > 0,
                            "review must loop the replay before exiting"
                        );
                        eprintln!("Review replay wrapped {} times before {exit:?}", *review_loops);
                    }
                    result.exit = exit;
                    return finish.take();
                }
                crate::frontend::FinishInput::Rewind => true,
                crate::frontend::FinishInput::None => false,
            };
            let holding = race.holding_arrival();
            #[cfg(not(feature = "demo"))]
            let replay_review = race.review.is_some();
            #[cfg(feature = "demo")]
            let replay_review = false;
            if !holding && !replay_review {
                if is_key_pressed(race.keys()[5]) || pad.pressed(Button::Back) {
                    replay.cycle_camera();
                }
                if is_key_pressed(KeyCode::Space)
                    || is_key_pressed(KeyCode::P)
                    || pad.pressed(Button::West)
                {
                    replay.toggle_pause();
                }
                if is_key_pressed(KeyCode::LeftBracket)
                    || is_key_pressed(KeyCode::Minus)
                    || pad.pressed(Button::LeftShoulder)
                {
                    replay.slower();
                }
                if is_key_pressed(KeyCode::RightBracket)
                    || is_key_pressed(KeyCode::Equal)
                    || pad.pressed(Button::RightShoulder)
                {
                    replay.faster();
                }
            }
            if rewound || (!holding && !*replay_started) {
                *replay_started = true;
                replay.rewind();
                *elapsed = 0.0;
                *finish_impacts = physics::Impacts::default();
                reset_replay_effects(
                    props,
                    particles,
                    scene,
                    firework_sinks,
                    exhaust_elapsed,
                    audio.as_ref(),
                );
                scene.shell_mut().restore_offsets(initial_shell_offsets);
            } else if (!holding && !replay.is_paused()) || (holding && !*arrival_cut) {
                let speed = if holding { 1.0 } else { replay.speed() };
                *elapsed = (*elapsed + get_frame_time().min(0.1) * speed).min(0.25);
            }
            while *elapsed >= STEP {
                *elapsed -= STEP;
                let (recorded, previous_pose, flashes) = if holding {
                    // The timing gate stops the clock and recording. The scene
                    // keeps running with locked wheels in the arrival shot.
                    let previous = *car;
                    if !car.step(
                        Controls::finish_wheel_lock(),
                        terrain,
                        obstacles.at(*billboard),
                        &scene.collider,
                        scene.axles,
                    ) {
                        *car = previous;
                        break;
                    }
                    step_props(
                        props,
                        obstacles,
                        &scene.collider,
                        terrain,
                        *billboard,
                        previous,
                        car,
                        scene.axles,
                        None,
                    );
                    (*car, previous.pose(), exhaust.update(&car.powertrain))
                } else {
                    let tick = replay.advance();
                    if tick.looped {
                        *review_loops += 1;
                        *finish_impacts = physics::Impacts::default();
                        reset_replay_effects(
                            props,
                            particles,
                            scene,
                            firework_sinks,
                            exhaust_elapsed,
                            audio.as_ref(),
                        );
                        scene.shell_mut().restore_offsets(initial_shell_offsets);
                    }
                    replay_props(props, tick.strikes, terrain);
                    (tick.car, tick.previous_car, tick.flashes)
                };
                if !holding {
                    apply_step_impacts(
                        &recorded,
                        scene.axles.chassis.mass_kg,
                        scene,
                        None,
                        particles,
                    );
                }
                scene
                    .panels_mut()
                    .step(&recorded, terrain, Some(obstacles.at(*billboard)), STEP);
                scene.sync_panel_collider();
                finish_impacts.accumulate(recorded.impacts);
                scene.trigger_exhaust(flashes);
                scene.advance_exhaust(&recorded, exhaust_elapsed);
                particles.tick(
                    &recorded,
                    terrain,
                    if holding { *arrival_eye } else { *weather_eye },
                    true,
                    Some(effects::ParticleScene {
                        previous_car: previous_pose,
                        collider: &scene.collider,
                        scenery: obstacles.at(*billboard),
                        props,
                    }),
                );
                if !holding && replay.at_end() {
                    // Publish the final step before clearing sound and effects on the loop.
                    break;
                }
            }
            play_fireworks(
                particles,
                &firework_samples,
                &race,
                firework_sinks,
                false,
            );
            let (recorded, eye, target, up, fovy, z_near, cockpit_view, _cut) = if holding {
                (
                    *car,
                    *arrival_eye,
                    car.position + Vec3::Y * 0.65,
                    Vec3::Y,
                    50.0_f32.to_radians(),
                    0.12_f32,
                    false,
                    std::mem::take(arrival_cut),
                )
            } else {
                let (recorded, tv_eye, tv_target, tv_fovy, cut) = replay.frame(terrain, obstacles);
                match replay.camera() {
                    ReplayCamera::Tv => (recorded, tv_eye, tv_target, Vec3::Y, tv_fovy, 0.12, false, cut),
                    ReplayCamera::ChaseFar | ReplayCamera::ChaseNear => {
                        let base_eye = chase_camera(&recorded, terrain);
                        let tgt = camera_target(&recorded);
                        let center = recorded.position + Vec3::Y * 0.3;
                        let mut cam_eye = if replay.camera() == ReplayCamera::ChaseNear {
                            camera::near_chase_eye(base_eye, tgt, center)
                        } else {
                            camera::closer_chase_eye(base_eye, tgt, center)
                        };
                        if let Some(ground) = terrain.ground(cam_eye.xz(), recorded.position.y) {
                            cam_eye.y = cam_eye.y.max(ground.height + 1.1);
                        }
                        (recorded, cam_eye, tgt, Vec3::Y, camera::CHASE_FOVY, 0.12, false, false)
                    }
                    ReplayCamera::Cockpit => {
                        let pose = recorded.pose();
                        let eye_w = pose.position + pose.rotation * scene.cockpit_eye();
                        let look = pose.rotation * (Vec3::Z * 10.0 - Vec3::Y * 0.45).normalize();
                        let up_w = (pose.rotation * Vec3::Y).normalize();
                        (recorded, eye_w, eye_w + look * 10.0, up_w, race.cockpit_fov_rad(), 0.05, true, false)
                    }
                    ReplayCamera::Hood => {
                        let pose = recorded.pose();
                        let eye_w = pose.position + pose.rotation * scene.hood_eye();
                        let tgt = eye_w + pose.rotation * (Vec3::Z * 10.0 - Vec3::Y * 0.65);
                        (recorded, eye_w, tgt, pose.rotation * Vec3::Y, camera::DRIVING_FOVY, 0.05, false, false)
                    }
                    ReplayCamera::Bumper => {
                        let pose = recorded.pose();
                        let eye_w = pose.position + pose.rotation * scene.bumper_eye();
                        let tgt = eye_w + pose.rotation * (Vec3::Z * 10.0 - Vec3::Y * 0.25);
                        (recorded, eye_w, tgt, pose.rotation * Vec3::Y, camera::DRIVING_FOVY, 0.05, false, false)
                    }
                }
            };
            if let Some(audio) = &audio {
                #[cfg(feature = "acoustics")]
                {
                    if _cut {
                        *audio_cut = audio_cut.wrapping_add(1);
                    }
                    audio.acoustic_pose(acoustic_camera(
                        &recorded,
                        scene,
                        eye,
                        target,
                        *audio_cut,
                        *acoustic_enabled,
                    ));
                }
                let (car_audio, exhaust_sound) = if holding {
                    (CarAudio::from(&*car), exhaust.sound())
                } else {
                    replay.audio()
                };
                audio.update(car_audio, exhaust_sound, !holding && replay.is_paused(), false);
                audio.impacts(std::mem::take(finish_impacts));
            }
            *billboard = billboard_basis(target, eye);
            *weather_eye = eye;
            let view_distance = race.view_distance();
            let view_forward = (target - eye).normalize_or_zero();
            scene.set_time_of_day(race.time_of_day());
            scene.advance_atmosphere_clock(get_frame_time());
            scene.prepare_frame(particles);
            scene.render_shadows(&recorded, target, view_forward, props, 1.0, particles);
            clear_background(scene.horizon_clear_color(particles));
            let replay_cam = Camera3D {
                position: eye,
                target,
                up,
                fovy,
                z_near,
                z_far: view_distance.camera_z_far(),
                ..Default::default()
            };
            let replay_vp = replay_cam.matrix();
            let replay_pose = recorded.pose();
            let replay_focus = eye.distance(recorded.position + Vec3::Y * 0.55);
            let replay_exhaust = scene
                .exhaust_position
                .map(|local| replay_pose.position + replay_pose.rotation * local);
            let replay_speed_kmh = recorded.velocity.length() * 3.6;
            let replay_heat = (1.0 - (replay_speed_kmh / 95.0).clamp(0.0, 1.0)) * 0.85;
            set_lens_params(scene.lens_frame_params(
                LensCameraProfile::ReplayTv,
                particles,
                replay_focus,
                replay_exhaust,
                replay_heat,
                get_frame_time().min(0.1),
                false,
            ));
            set_camera(&replay_cam);
            scene.draw(
                &recorded,
                terrain,
                eye,
                replay_vp,
                *billboard,
                props,
                1.0,
                ((*exhaust_elapsed + *elapsed) / EXHAUST_TICK).min(1.0),
                particles,
                (target - eye).normalize_or_zero(),
                cockpit_view,
                view_distance,
            );
            set_default_camera();
            if !holding
                && !replay_review
                && (replay.is_paused()
                    || replay.camera() != ReplayCamera::Tv
                    || (replay.speed() - 1.0).abs() > 0.01)
            {
                let status = if replay.is_paused() {
                    format!("REPLAY [PAUSE] | Cam: {} | {:.2}x", replay.camera().label(), replay.speed())
                } else {
                    format!("REPLAY | Cam: {} | {:.2}x", replay.camera().label(), replay.speed())
                };
                draw_rectangle(10.0, screen_height() - 32.0, 340.0, 24.0, Color::new(0.0, 0.0, 0.0, 0.55));
                draw_text(&status, 18.0, screen_height() - 14.0, 15.0, WHITE);
            }
            race.draw_finish(
                result,
                Telemetry {
                    speed: car.velocity.length() * 3.6,
                    rpm: car.powertrain.engine.rpm(),
                    gear: car.powertrain.gear(),
                    progress: 1.0,
                    splits: result.splits.len(),
                    last_split: None,
                    last_split_index: None,
                },
            );
            #[cfg(not(feature = "demo"))]
            race.capture_review();
            let _ = crate::gfx::lens_ui::tick_and_draw();
                }
                None
            };
            if let Some(result) = early_exit {
                return result;
            }
            next_frame().await;
            continue;
        }
        let signal = race.input(&pad);
        if matches!(signal, RaceInput::Return) {
            pads.stop_rumble();
            pads.stop_ffb();
            return None;
        }
        let frame_start = Instant::now();
        let real_frame_time = get_frame_time();
        let frame_time = real_frame_time.min(0.1);
        let mut reset = matches!(signal, RaceInput::Restart);
        let paused = matches!(signal, RaceInput::Pause) || session.free_camera.is_active();
        let (input, particle_time, physics_steps, impacts, f9_pressed, driving, map_review_active) = {
            let DriveSession {
                terrain,
                obstacles,
                props,
                scene,
                car,
                previous_car,
                damage,
                particles,
                exhaust,
                exhaust_elapsed,
                suspension_log,
                sim_clock_s,
                billboard,
                weather_eye,
                elapsed,
                development_mode,
                frametime_history,
                damage_overlay,
                route,
                replay,
                ghost,
                ghost_path,
                stage_id,
                car_id,
                finish,
                arrival_eye,
                finish_impacts,
                #[cfg(not(feature = "demo"))]
                map_review,
                ..
            } = &mut *session;
        if is_key_pressed(KeyCode::F5) {
            *damage_overlay = !*damage_overlay;
        }
        if is_key_pressed(KeyCode::F8) {
            *development_mode = !*development_mode;
            set_gpu_timestamp_readback(*development_mode);
        }
        if !paused && is_key_pressed(KeyCode::O) {
            scene.panels_mut().toggle_openings();
        }
        if paused
            && is_key_pressed(KeyCode::F10)
            && let Some(path) = &tire_profile_path
        {
            match footprint::Profile::read(path) {
                Ok(profile) => {
                    spawn.footprint_profile = profile;
                    reset = true;
                    eprintln!("Profil de pneu rechargé.");
                }
                Err(error) => eprintln!("Profil de pneu refusé : {error}"),
            }
        }
        if paused
            && is_key_pressed(KeyCode::F10)
            && let Some(path) = profile_path
        {
            let car_dir = path
                .parent()
                .filter(|dir| dir.join("car.json").is_file());
            if let Some(dir) = car_dir {
                let result = vehicle::read_manifest(dir)
                    .map_err(|error| error.to_string())
                    .and_then(|vehicle| {
                        let json = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
                        let mut axles = scene.axles.with_vehicle_and_profile(
                            vehicle.chassis,
                            vehicle.tarmac_suspension,
                            &json,
                        )?;
                        axles.underbody = vehicle.underbody(&axles);
                        Ok((vehicle, axles))
                    });
                match result {
                    Ok((vehicle, mut axles)) => {
                        axles.apply_suspension_setup(setup);
                        spawn.update_spawn_suspension(scene.axles, axles);
                        spawn.powertrain = vehicle.powertrain(setup);
                        spawn.footprint_profile = vehicle.footprint_profile(setup.tires);
                        if let Some(tire_path) = &tire_profile_path
                            && let Ok(profile) = footprint::Profile::read(tire_path)
                        {
                            spawn.footprint_profile = profile;
                        }
                        scene.axles = axles;
                        reset = true;
                        eprintln!("Configuration véhicule rechargée (car.json + suspension.json).");
                    }
                    Err(error) => eprintln!("Configuration véhicule refusée : {error}"),
                }
            } else {
                let result = std::fs::read_to_string(path)
                    .map_err(|error| error.to_string())
                    .and_then(|json| scene.axles.with_profile(&json));
                match result {
                    Ok(mut axles) => {
                        axles.apply_suspension_setup(setup);
                        spawn.update_spawn_suspension(scene.axles, axles);
                        scene.axles = axles;
                        reset = true;
                        eprintln!("Profil de suspension rechargé.");
                    }
                    Err(error) => eprintln!("Profil de suspension refusé : {error}"),
                }
            }
        }
        let f9_pressed = is_key_pressed(KeyCode::F9);
        if f9_pressed && let Some(log) = suspension_log {
            log.mark();
        }
        let mut input = bound_controls(race.keys());
        input.accelerate = input.accelerate.max(pad.throttle);
        input.brake = input.brake.max(pad.brake);
        input.handbrake |= pad.held(race.pad_buttons()[0]);
        if input.steer == 0.0 {
            input.steer = pad.steer;
            input.steering_assist = pad.steering_assist;
        }
        let mut particle_time = std::time::Duration::ZERO;
        let mut staging_time = 0.0;
        if !paused && !reset {
            let countdown = race.countdown();
            if countdown != Some(0.0) {
                staging_time = frame_time.min(countdown.unwrap_or(frame_time));
                *elapsed += staging_time;
                while *elapsed >= STEP {
                    *elapsed -= STEP;
                    let already_at_launch_rpm = car.powertrain.holding_launch_rpm(input.accelerate);
                    car.powertrain.stage_start(input.accelerate);
                    scene.advance_exhaust(car, exhaust_elapsed);
                    let particle_start = Instant::now();
                    particles.tick(car, terrain, *weather_eye, false, None);
                    particle_time += particle_start.elapsed();
                    if countdown.is_none() {
                        race.stage_start(
                            already_at_launch_rpm
                                && car.powertrain.holding_launch_rpm(input.accelerate),
                            STEP,
                        );
                    }
                }
            }
            if let Some(remaining) = countdown {
                race.tick(real_frame_time);
                if remaining > 0.0 && race.countdown() == Some(0.0) {
                    *elapsed = 0.0;
                    car.powertrain.release_start();
                }
            }
        }
        #[cfg(not(feature = "demo"))]
        let map_review_active = map_review.is_some();
        #[cfg(feature = "demo")]
        let map_review_active = false;
        let driving = !paused && !reset && !map_review_active && race.countdown() == Some(0.0);
        let mut physics_steps = 0;
        let mut impacts = physics::Impacts::default();
        if driving {
            let dt = frame_time - staging_time;
            *elapsed += dt;
            *sim_clock_s += dt;
        }
        while *elapsed >= STEP && driving && !reset {
            *elapsed -= STEP;
            physics_steps += 1;
            *previous_car = *car;
            input.shift = race.manual.then(|| race.take_shift());
            if !car.step(
                input,
                terrain,
                obstacles.at(*billboard),
                &scene.collider,
                scene.axles,
            ) {
                reset = true;
            } else {
                let flashes = exhaust.update(&car.powertrain);
                scene.trigger_exhaust(flashes);
                scene.advance_exhaust(car, exhaust_elapsed);
                step_props(
                    props,
                    obstacles,
                    &scene.collider,
                    terrain,
                    *billboard,
                    *previous_car,
                    car,
                    scene.axles,
                    replay.as_mut().map(Replay::prop_strikes),
                );
                impacts.accumulate(car.impacts);
                apply_step_impacts(
                    car,
                    scene.axles.chassis.mass_kg,
                    scene,
                    Some(damage),
                    particles,
                );
                let panel_hits = scene
                    .panels_mut()
                    .step(car, terrain, Some(obstacles.at(*billboard)), STEP);
                scene.sync_panel_collider();
                for ev in panel_hits {
                    let car_vel = car.velocity;
                    let mut p_imp = physics::Impacts::default();
                    if ev.is_scrape {
                        particles.emit_panel_sparks(
                            ev.world_point,
                            ev.world_normal,
                            car_vel,
                            ev.audio_strength,
                        );
                        if ev.audio_strength >= 2.2 {
                            // Genuine hard obstacle snag above threshold -> collision sound.
                            p_imp.scrape.record_with_energy(
                                ev.audio_strength,
                                ev.energy_j,
                                ev.local_point.x,
                                ev.world_point,
                                ev.world_normal,
                            );
                        } else {
                            // Normal ground/surface dragging -> smooth tire-scrub friction audio
                            // instead of repetitive collision thuds.
                            let corner = usize::from(ev.local_point.z < 0.0) * 2
                                + usize::from(ev.local_point.x < 0.0);
                            let scrub = (car_vel.length() * 0.45).clamp(1.8, 7.5);
                            car.tire_contacts[corner].slip_speed =
                                car.tire_contacts[corner].slip_speed.max(scrub);
                            if car.tire_contacts[corner].surface == 0 {
                                car.tire_contacts[corner].surface = car.surface;
                            }
                        }
                    } else {
                        if ev.audio_strength >= 0.8 {
                            particles.emit_panel_sparks(
                                ev.world_point,
                                ev.world_normal,
                                car_vel,
                                ev.audio_strength,
                            );
                        }
                        p_imp.scenery.record_with_energy(
                            ev.audio_strength,
                            ev.energy_j,
                            ev.local_point.x,
                            ev.local_point,
                            ev.local_normal,
                        );
                    }
                    impacts.accumulate(p_imp);
                    if ev.energy_j > 0.0 {
                        let chassis_mass = scene.axles.chassis.mass_kg;
                        scene.shell_mut().apply_impact(
                            ev.local_point,
                            ev.local_normal,
                            ev.energy_j,
                            chassis_mass,
                        );
                    }
                    car.velocity.x += ev.car_dv_xz.x;
                    car.velocity.z += ev.car_dv_xz.y;
                    car.angular_speed.y += ev.car_dyaw;
                }
                let hard_limits = car.suspension_contacts.map(|c| c.hard_limit_force);
                damage.step_mechanical_wear(hard_limits, STEP);
                let mut fx = damage.effects();
                fx.aero_front_scale *= scene.shell().front_aero_scale();
                fx.aero_rear_scale *= scene.panels().rear_aero_scale();
                car.damage = fx;
                let particle_start = Instant::now();
                particles.tick(
                    car,
                    terrain,
                    *weather_eye,
                    true,
                    Some(effects::ParticleScene {
                        previous_car: previous_car.pose(),
                        collider: &scene.collider,
                        scenery: obstacles.at(*billboard),
                        props,
                    }),
                );
                particle_time += particle_start.elapsed();
                if let Some(log) = suspension_log {
                    log.record(input, *billboard, *previous_car, *car);
                }
                if let Some(route) = route {
                    let crossed_finish = route.update(
                        previous_car.position.xz(),
                        car.position.xz(),
                        race.elapsed(),
                    );
                    if let Some(replay) = replay.as_mut() {
                        replay.record(*car, exhaust.sound(), flashes, crossed_finish);
                    }
                    if crossed_finish {
                        let result = RaceResult {
                            time: race.elapsed(),
                            splits: route.split_times().to_vec(),
                            exit: crate::frontend::FinishExit::Service,
                            car_state: PersistentCarState {
                                damage: damage.clone(),
                                shell_offsets: scene.shell().offsets(),
                                broken_windows: particles.broken_windows(),
                                detached_panels: scene.panels().detached_flags(),
                            },
                        };
                        let forward = car.forward();
                        *arrival_eye = car.position
                            + vec3(forward.y, 0.0, -forward.x) * 9.0
                            + vec3(forward.x, 0.0, forward.y) * 6.0
                            + Vec3::Y * 2.5;
                        if let Some(ground) = terrain.ground(arrival_eye.xz(), car.position.y) {
                            arrival_eye.y = arrival_eye.y.max(ground.height + 1.7);
                        }
                        if let (Some(replay), Some(path)) = (replay.as_ref(), ghost_path.as_ref()) {
                            let is_better = ghost
                                .as_ref()
                                .is_none_or(|existing| result.time < existing.total_time_s);
                            if is_better {
                                let saved = replay.to_saved_replay(stage_id, car_id, result.time);
                                if let Err(error) = saved.save(path) {
                                    eprintln!("Sauvegarde replay fantôme impossible : {error}");
                                } else {
                                    *ghost = Some(saved);
                                }
                            }
                        }
                        race.begin_replay(&result);
                        *finish = Some(result);
                        *finish_impacts = impacts;
                        *elapsed = 0.0;
                        break;
                    }
                    if let Some(word) = route.next_call(car.position.xz(), car.velocity.length()) {
                        race.call(word);
                    }
                }
            }
        }
            (input, particle_time, physics_steps, impacts, f9_pressed, driving, map_review_active)
        };
        if session.finish.is_some() {
            continue;
        }
        if reset {
            session.reset_stage(race);
        }
        play_fireworks(
            &mut session.particles,
            &firework_samples,
            &race,
            &mut session.firework_sinks,
            paused,
        );
        let simulation_end = Instant::now();
        let speed_kmh = session.car.velocity.length() * 3.6;
        session.update_audio(paused, reset, impacts, input.accelerate, &race);
        let audio_parameters_end = Instant::now();
        let (
            cockpit_view,
            camera_end,
            audio_end,
            render_end,
            size,
            submitted_particles,
            exit_review,
        ) = {
            let DriveSession {
                terrain,
                obstacles,
                props,
                scene,
                spawn,
                car,
                previous_car,
                damage,
                particles,
                exhaust_elapsed,
                audio,
                f9_snaps,
                sim_clock_s,
                eye,
                weather_eye,
                billboard,
                elapsed,
                development_mode,
                frametime_history,
                damage_overlay,
                orbit,
                head_motion,
                free_camera,
                last_camera_mode,
                route,
                route_track,
                ghost,
                finish,
                harnesses,
                #[cfg(not(feature = "demo"))]
                map_review,
                #[cfg(feature = "acoustics")]
                acoustic_enabled,
                #[cfg(feature = "acoustics")]
                trackside,
                #[cfg(feature = "acoustics")]
                audio_cut,
                #[cfg(feature = "acoustics")]
                previous_view,
                #[cfg(feature = "acoustics")]
                trackside_eye,
                setup,
                installed_stage,
                env_mirrors_enabled,
                automated_review,
                ..
            } = &mut *session;
        // Advance the drawing pose between physics ticks, even on frames without a tick.
        let fraction = *elapsed / STEP;
        let mut render_car = previous_car.interpolate_for_render(*car, fraction);
        harnesses.apply_cockpit_pose(&mut race.camera, &mut render_car);
        let target_eye = chase_camera(&render_car, terrain);
        *eye = eye.lerp(target_eye, 1.0 - (-14.0 * frame_time).exp());
        let mut camera_eye = *eye;
        let mut target = camera_target(&render_car);
        let camera_mode = camera::CameraMode::from_index(race.camera);
        if camera_mode != *last_camera_mode {
            if camera_mode == camera::CameraMode::Cockpit {
                head_motion.reset();
            }
            *last_camera_mode = camera_mode;
        }
        let rear_view = race.rear_view() || pad.held(race.pad_buttons()[2]);
        let impact_energy = impacts.scenery.energy_j
            + impacts.scrape.energy_j
            + impacts.ground.energy_j
            + impacts.sign.energy_j;
        if driving && !paused && finish.is_none() {
            let roughness = match render_car.surface {
                terrain::ASPHALT => 0.08,
                _ => 0.68,
            };
            let avg_slip = render_car
                .tire_contacts
                .iter()
                .map(|c| (c.slip_speed.abs() / c.rolling_speed.abs().max(2.0)).clamp(0.0, 1.0))
                .sum::<f32>()
                * 0.25;
            let (low, high) = crate::gamepad::compute_rumble(
                render_car.velocity.length(),
                roughness,
                avg_slip,
                impact_energy,
                race.rumble_scale(),
            );
            pads.set_rumble(low, high, 80);
            let aligning = render_car.last_aligning_moment.iter().sum::<f32>() * 0.5;
            let ffb = crate::gamepad::compute_ffb_torque(
                render_car.steering_road_torque,
                aligning,
                impact_energy,
                render_car.velocity.length(),
                race.wheel_config().ffb_gain,
            );
            pads.set_ffb(ffb);
        } else {
            pads.stop_rumble();
            pads.stop_ffb();
        }
        if camera_mode == camera::CameraMode::Cockpit && !rear_view && !paused {
            let world_vel = render_car.velocity;
            head_motion.step(frame_time, render_car.pose(), world_vel, impact_energy);
        }
        let forward = render_car.forward();
        let forward = vec3(forward.x, 0.0, forward.y);
        let mut up = Vec3::Y;
        let mut fovy = camera::DRIVING_FOVY;
        let mut z_near = 0.12;
        if rear_view {
            camera_eye = render_car.position + forward * 1.3 + Vec3::Y * 1.45;
            target = camera_eye - forward * 5.0;
        } else {
            match camera_mode {
                camera::CameraMode::ChaseFar | camera::CameraMode::ChaseNear => {}
                camera::CameraMode::Cockpit => {
                    let pose = render_car.pose();
                    let (eye_w, target_w, up_w) = head_motion.apply_to_camera(
                        pose,
                        scene.cockpit_eye(),
                        race.cockpit_head_motion_scale(),
                    );
                    camera_eye = eye_w;
                    target = target_w;
                    up = up_w;
                    fovy = race.cockpit_fov_rad();
                    z_near = 0.05;
                }
                camera::CameraMode::Hood => {
                    let pose = render_car.pose();
                    camera_eye = pose.position + pose.rotation * scene.hood_eye();
                    target = camera_eye + pose.rotation * (Vec3::Z * 10.0 - Vec3::Y * 0.65);
                    up = pose.rotation * Vec3::Y;
                    z_near = 0.05;
                }
                camera::CameraMode::Bumper => {
                    let pose = render_car.pose();
                    camera_eye = pose.position + pose.rotation * scene.bumper_eye();
                    target = camera_eye + pose.rotation * (Vec3::Z * 10.0 - Vec3::Y * 0.25);
                    up = pose.rotation * Vec3::Y;
                    z_near = 0.05;
                }
            }
        }
        let orbit_view = camera_mode.is_chase() && !rear_view;
        if driving {
            let look = if orbit_view { pad.look } else { Vec2::ZERO };
            orbit.update(look, !*development_mode && speed_kmh > 3.0, frame_time);
        }
        if orbit_view {
            let car_center = render_car.position + Vec3::Y * 0.3;
            let orbiting = orbit.apply(car_center, &mut camera_eye, &mut target, |xz| {
                terrain
                    .ground(xz, render_car.position.y)
                    .map(|ground| ground.height)
            });
            if orbiting && let Some(ground) = terrain.ground(camera_eye.xz(), render_car.position.y)
            {
                camera_eye.y = camera_eye.y.max(ground.height + 1.1);
            }
            camera_eye = if camera_mode == camera::CameraMode::ChaseNear {
                camera::near_chase_eye(camera_eye, target, car_center)
            } else {
                camera::closer_chase_eye(camera_eye, target, car_center)
            };
            if let Some(ground) = terrain.ground(camera_eye.xz(), render_car.position.y) {
                camera_eye.y = camera_eye.y.max(ground.height + 1.1);
            }
            fovy = camera::CHASE_FOVY;
        }
        if !*automated_review && !map_review_active && is_key_pressed(KeyCode::F4) {
            if free_camera.is_active() {
                free_camera.exit();
            } else {
                free_camera.enter(camera_eye, target, fovy);
            }
        }
        if free_camera.is_active() {
            let move_local = vec3(
                f32::from(is_key_down(KeyCode::D) || is_key_down(KeyCode::Right))
                    - f32::from(is_key_down(KeyCode::A) || is_key_down(KeyCode::Left)),
                f32::from(is_key_down(KeyCode::E)) - f32::from(is_key_down(KeyCode::Q)),
                f32::from(is_key_down(KeyCode::W) || is_key_down(KeyCode::Up))
                    - f32::from(is_key_down(KeyCode::S) || is_key_down(KeyCode::Down)),
            );
            let look_delta = vec2(
                pad.look.x
                    + (f32::from(is_key_down(KeyCode::L)) - f32::from(is_key_down(KeyCode::J))),
                pad.look.y
                    + (f32::from(is_key_down(KeyCode::K)) - f32::from(is_key_down(KeyCode::I))),
            );
            let (_, wheel_y) = crate::gfx::mouse_wheel();
            let zoom_delta = wheel_y
                + (f32::from(is_key_down(KeyCode::Equal) || is_key_down(KeyCode::KpAdd))
                    - f32::from(is_key_down(KeyCode::Minus) || is_key_down(KeyCode::KpSubtract)))
                    * frame_time
                    * 6.0;
            let roll_delta = f32::from(is_key_down(KeyCode::RightBracket))
                - f32::from(is_key_down(KeyCode::LeftBracket));
            let speed_mult = if is_key_down(KeyCode::LeftShift) || is_key_down(KeyCode::RightShift)
            {
                3.0
            } else if is_key_down(KeyCode::LeftControl) || is_key_down(KeyCode::RightControl) {
                0.25
            } else {
                1.0
            };
            free_camera.update(
                frame_time,
                move_local,
                look_delta,
                zoom_delta,
                roll_delta,
                speed_mult,
                |xz| terrain.ground(xz, render_car.position.y).map(|g| g.height),
            );
            let (free_eye, free_target, free_up, free_fovy) = free_camera.camera();
            camera_eye = free_eye;
            target = free_target;
            up = free_up;
            fovy = free_fovy;
            z_near = 0.08;
        }
        let camera_end = Instant::now();
        #[cfg(feature = "acoustics")]
        {
            if !paused && is_key_pressed(KeyCode::F6) {
                *acoustic_enabled = !*acoustic_enabled;
                eprintln!(
                    "Mixage de course : {}",
                    if *acoustic_enabled {
                        "Steam Audio"
                    } else {
                        "historique"
                    }
                );
            }
            if !paused && is_key_pressed(KeyCode::F7) {
                *trackside = !*trackside;
            }
            if *trackside {
                camera_eye = *trackside_eye;
                target = camera_target(&render_car);
                up = Vec3::Y;
                fovy = camera::DRIVING_FOVY;
                z_near = 0.12;
            }
            let view = (race.camera, rear_view, *trackside, paused, *acoustic_enabled);
            if reset || *previous_view != Some(view) {
                *audio_cut = audio_cut.wrapping_add(1);
                *previous_view = Some(view);
            }
            if let Some(audio) = &audio {
                audio.acoustic_pose(acoustic_camera(
                    &render_car,
                    scene,
                    camera_eye,
                    target,
                    *audio_cut,
                    *acoustic_enabled && !paused,
                ));
            }
        }
        let audio_end = Instant::now();
        #[cfg(not(feature = "demo"))]
        if let Some(review) = &map_review
            && let Some(shot) = review.current_shot()
        {
            camera_eye = shot.eye;
            target = shot.target;
            up = Vec3::Y;
            fovy = shot.fovy;
            z_near = 0.12;
            if let Some((park_pos, park_heading)) = shot.park_car
                && let Some(ground) = terrain.ground(park_pos.xz(), park_pos.y)
            {
                render_car = Car::at_start_with_setup(
                    vec3(park_pos.x, ground.height, park_pos.z),
                    park_heading,
                    ground,
                    scene.axles,
                    *setup,
                    spawn.powertrain,
                );
            }
        }
        let mut cockpit_view = !map_review_active
            && !free_camera.is_active()
            && camera_mode == camera::CameraMode::Cockpit
            && !rear_view
            && !*trackside;
        let mut mirrors_enabled = *env_mirrors_enabled
            && !map_review_active
            && !free_camera.is_active()
            && !matches!(
                camera_mode,
                camera::CameraMode::Hood | camera::CameraMode::Bumper
            )
            && !rear_view
            && !*trackside;
        let view_distance = if harnesses.perf_bench_active() {
            crate::frontend::ViewDistance::Infinite
        } else {
            race.view_distance()
        };
        let mut view_forward = (target - camera_eye).normalize_or_zero();
        scene.set_time_of_day(race.time_of_day());
        let review_overrides = harnesses.apply_scene_and_camera(
            *installed_stage,
            terrain,
            obstacles,
            props,
            scene,
            particles,
            car,
            previous_car,
            &mut render_car,
            &mut review::ReviewFrameCamera {
                camera_eye: &mut camera_eye,
                target: &mut target,
                up: &mut up,
                fovy: &mut fovy,
                z_near: &mut z_near,
                view_forward: &mut view_forward,
                cockpit_view: &mut cockpit_view,
                mirrors_enabled: &mut mirrors_enabled,
            },
        );
        if !paused && !*automated_review {
            scene.advance_atmosphere_clock(frame_time);
        }
        scene.prepare_frame(&particles);
        scene.render_shadows(&render_car, target, view_forward, &props, fraction, &particles);
        if mirrors_enabled {
            if !paused {
                scene.update_mirrors(frame_time, &render_car, impact_energy);
            }
            scene.render_mirrors(
                &render_car,
                camera_eye,
                &props,
                fraction,
                &particles,
                view_distance,
                cockpit_view,
            );
        }
        *billboard = billboard_basis(target, camera_eye);
        clear_background(scene.horizon_clear_color(particles));
        let camera = Camera3D {
            position: camera_eye,
            target,
            up,
            fovy,
            z_near,
            z_far: view_distance.camera_z_far(),
            ..Default::default()
        };
        let camera_vp = camera.matrix();
        let mut lens_profile = if *trackside {
            LensCameraProfile::ReplayTv
        } else if cockpit_view {
            LensCameraProfile::Cockpit
        } else {
            LensCameraProfile::Exterior
        };
        #[cfg(not(feature = "demo"))]
        if let Some(ov) = review_overrides.lens_profile {
            lens_profile = ov;
        }
        let car_pose = render_car.pose();
        let focus_distance_m = camera_eye.distance(render_car.position + Vec3::Y * 0.55);
        let exhaust_world_pos = scene
            .exhaust_position
            .map(|local| car_pose.position + car_pose.rotation * local);
        let rpm_norm = (car.powertrain.engine.rpm() / 7500.0).clamp(0.0, 1.0);
        let mut exhaust_heat =
            (1.0 - (speed_kmh / 95.0).clamp(0.0, 1.0)) * (0.45 + 0.55 * rpm_norm);
        #[cfg(not(feature = "demo"))]
        if let Some(h) = review_overrides.lens_heat {
            exhaust_heat = h;
        }
        let camera_cut = reset || camera_mode != *last_camera_mode;
        set_lens_params(scene.lens_frame_params(
            lens_profile,
            particles,
            focus_distance_m,
            exhaust_world_pos,
            exhaust_heat,
            frame_time,
            camera_cut,
        ));
        set_camera(&camera);
        *weather_eye = camera_eye;
        let submitted_particles = scene.draw(
            &render_car,
            terrain,
            camera_eye,
            camera_vp,
            *billboard,
            props,
            fraction,
            ((*exhaust_elapsed + *elapsed) / EXHAUST_TICK).min(1.0),
            particles,
            (camera.target - camera.position).normalize_or_zero(),
            cockpit_view,
            view_distance,
        );
        if !map_review_active
            && race.elapsed() > 0.0
            && let Some(sample) = ghost.as_ref().and_then(|g| g.sample_at(race.elapsed()))
        {
            scene.draw_ghost(sample.pose());
        }
        set_default_camera();
        if !map_review_active {
            if !paused
                && finish.is_none()
                && camera_mode.is_chase()
                && !crate::gfx::lens_ui::is_open()
            {
                scene
                    .panels_mut()
                    .interact_and_draw_latches(&camera, render_car.pose());
            }
            if *development_mode {
                let mut linkage_car = render_car;
                for (i, wheel) in linkage_car.wheels.iter_mut().enumerate() {
                    wheel.travel = previous_car.wheels[i].travel.lerp(wheel.travel, fraction);
                }
                development::draw_geometry(&camera, &linkage_car, scene.axles);
                if matches!(signal, RaceInput::Run) {
                    development::draw_panel(car, scene.axles);
                    development::draw_frametime_graph(frametime_history);
                }
            }
            if *damage_overlay && matches!(signal, RaceInput::Run) && finish.is_none() {
                development::draw_damage_overlay(&damage);
            }
            if free_camera.is_active() {
                draw_rectangle(0.0, screen_height() - 28.0, screen_width(), 28.0, Color::new(0.0, 0.0, 0.0, 0.55));
                draw_text(
                    &format!(
                        "PHOTO MODE (F4: quitter) | WASD/Flèches: déplacer | Q/E: haut/bas | IJKL/Stick D: orienter | Molette/+-: FOV {:.0}° | [/]: roulis {:.0}° | Shift/Ctrl: vitesse",
                        free_camera.fovy_deg, free_camera.roll_deg
                    ),
                    12.0,
                    screen_height() - 9.0,
                    14.0,
                    WHITE,
                );
            } else {
                race.draw(Telemetry {
                    speed: speed_kmh,
                    rpm: car.powertrain.engine.rpm(),
                    gear: car.powertrain.gear(),
                    progress: route.as_ref().map_or(0.0, Route::progress),
                    splits: route.as_ref().map_or(0, Route::splits),
                    last_split: route
                        .as_ref()
                        .and_then(|route| route.split_times().last().copied()),
                    last_split_index: route
                        .as_ref()
                        .and_then(|route| route.split_times().len().checked_sub(1)),
                });
            }
            let _ = crate::gfx::lens_ui::tick_and_draw();
            if let Some(snaps) = f9_snaps {
                let proj = route_track
                    .as_ref()
                    .and_then(|track| track.project(render_car.position.xz()));
                let sample = frame_log::F9PoseSample {
                    sim_s: *sim_clock_s,
                    position: render_car.position.to_array(),
                    heading_rad: render_car.heading,
                    speed_kmh,
                    surface: render_car.surface,
                    station_m: proj.map(|p| p.station_m),
                    lateral_offset_m: proj.map(|p| p.lateral_offset_m),
                    side: proj.map(|p| {
                        if p.lateral_offset_m > 0.05 {
                            "left".to_owned()
                        } else if p.lateral_offset_m < -0.05 {
                            "right".to_owned()
                        } else {
                            "center".to_owned()
                        }
                    }),
                    camera_eye: camera_eye.to_array(),
                    camera_target: target.to_array(),
                };
                if f9_pressed {
                    snaps.capture(sample.clone(), get_screen_data());
                }
                if !paused && finish.is_none() {
                    snaps.push_pose(sample);
                }
            }
        }
        let size = (screen_width() as u32, screen_height() as u32);
        let render_end = Instant::now();
        let exit_review = {
            #[cfg(not(feature = "demo"))]
            let map_done = map_review
                .as_mut()
                .is_some_and(map_sdk::MapReview::capture_and_advance);
            #[cfg(feature = "demo")]
            let map_done = false;
            map_done || harnesses.capture_before_present(*installed_stage)
        };
        (
            cockpit_view,
            camera_end,
            audio_end,
            render_end,
            size,
            submitted_particles,
            exit_review,
        )
        };
        if exit_review {
            return None;
        }
        next_frame().await;
        if session.development_mode {
            let cpu_ms = (Instant::now() - frame_start).as_secs_f32() * 1000.0;
            let gpu_ms = last_gpu_profile_stats().and_then(|st| {
                st.has_gpu_timestamps.then_some(
                    (st.shadow_c0_ms
                        + st.shadow_c1_ms
                        + st.mirrors_ms
                        + st.main_3d_ms
                        + st.post_process_ms
                        + st.tonemap_ms
                        + st.ui2d_ms
                        + st.blit_ms) as f32,
                )
            });
            session.frametime_history.push(cpu_ms, gpu_ms);
        }
        if session.harnesses.record_perf_after_present(
            &session.stage_label,
            cockpit_view,
            frame_start,
            simulation_end,
            audio_parameters_end,
            camera_end,
            audio_end,
            render_end,
        ) {
            return None;
        }
        if let Some(log) = &mut session.frame_log {
            let now = Instant::now();
            log.record(
                now,
                FrameTiming {
                    simulation: simulation_end - frame_start,
                    particles: particle_time,
                    audio: (audio_parameters_end - simulation_end) + (audio_end - camera_end),
                    render: (camera_end - audio_parameters_end) + (render_end - audio_end),
                    // Includes Macroquad's final draw calls, swap and OS scheduling.
                    between_frames: now - render_end,
                    physics_steps,
                    position: session.car.position,
                    speed_kmh,
                    size,
                    submitted_particles,
                },
                || session.particles.particle_counts(),
            );
        }
    }
}

fn reset_replay_effects(
    props: &mut [Prop],
    particles: &mut effects::Effects,
    scene: &mut Scene,
    firework_sinks: &mut Vec<rodio::Sink>,
    exhaust_elapsed: &mut f32,
    audio: Option<&EngineAudio>,
) {
    props.iter_mut().for_each(Prop::reset);
    particles.reset();
    scene.reset_exhaust();
    scene.panels_mut().reset();
    scene.sync_panel_collider();
    firework_sinks.clear();
    *exhaust_elapsed = 0.0;
    if let Some(audio) = audio {
        audio.reset_transients();
    }
}

fn play_fireworks(
    particles: &mut effects::Effects,
    samples: &Option<BTreeMap<&str, &[u8]>>,
    race: &RaceOverlay<'_>,
    sinks: &mut Vec<rodio::Sink>,
    paused: bool,
) {
    sinks.retain(|sink| !sink.empty());
    for sink in sinks.iter() {
        if paused {
            sink.pause();
        } else {
            sink.set_volume(race.effects());
            sink.play();
        }
    }
    for sound in particles.sounds() {
        use effects::FireworkSound::{Burst, Falling, Launch};
        let (names, count) = match sound {
            Launch => ("launch", 3),
            Burst if rand::gen_range(0, 3) == 0 => ("loud_bang", 3),
            Burst => ("bang", 3),
            Falling => ("falling", 2),
        };
        let name = format!("{names}_{}.wav", rand::gen_range(1, count + 1));
        if let Some(sample) = samples
            .as_ref()
            .and_then(|entries| entries.get(name.as_str()))
            && let Some(sink) = race.play_effect(sample)
        {
            sinks.push(sink);
        }
    }
}

#[cfg(feature = "acoustics")]
fn acoustic_camera(
    car: &Car,
    scene: &Scene,
    eye: Vec3,
    target: Vec3,
    cut: u32,
    enabled: bool,
) -> engine_audio::acoustics::Pose {
    let pose = car.pose();
    let world = |local| pose.position + pose.rotation * local;
    let hubs = scene.axles.wheels.each_ref().map(|wheel| wheel.hub);
    let front_z = (hubs[0].z + hubs[1].z) * 0.5;
    let rear_z = (hubs[2].z + hubs[3].z) * 0.5;
    let engine = world(vec3(0.0, 0.45, front_z * 0.85));
    let exhaust_local = scene
        .exhaust_position
        .unwrap_or(vec3(0.0, 0.1, rear_z - 0.65));
    let exhaust = world(exhaust_local);
    let listener_local = pose.rotation.inverse() * (eye - pose.position);
    let exhaust_occlusion = scene
        .panels()
        .exhaust_occlusion(exhaust_local, listener_local, pose);
    let [fl, fr, rl, rr] = std::array::from_fn(|i| {
        world(hubs[i] + pose.wheels[i].offset - Vec3::Y * scene.axles.wheels[i].free_radius * 0.65)
    });
    engine_audio::acoustics::Pose {
        listener: eye,
        ahead: target - eye,
        up: Vec3::Y,
        sources: [engine, exhaust, fl, fr, rl, rr],
        exhaust_occlusion,
        cut,
        enabled,
    }
}

fn billboard_basis(target: Vec3, eye: Vec3) -> BillboardBasis {
    BillboardBasis::new((target - eye).with_y(0.0).normalize_or_zero())
}

#[cfg(all(test, windows))]
fn assert_installed_sign_folds(
    props: &mut [Prop],
    obstacles: &Obstacles,
    terrain: &Terrain,
    collider: &obstacles::CarCollider,
    axles: suspension::Axles,
    sign: Vec3,
    direction: Vec2,
) {
    let approach = sign.xz() - direction * 3.5;
    let ground = terrain.ground(approach, sign.y).unwrap();
    let billboard = BillboardBasis::new(vec3(direction.x, 0.0, direction.y));
    let heading = direction.x.atan2(direction.y);
    let mut car = Car::at_start(
        vec3(approach.x, ground.height, approach.y),
        heading,
        ground,
        axles,
    );
    car.set_rolling_velocity(direction * 9.0, axles);
    for _ in 0..80 {
        let before = car;
        let travel = vec3(car.velocity.x, 0.0, car.velocity.y) * STEP;
        car.position += travel;
        step_props(
            props, obstacles, collider, terrain, billboard, before, &mut car, axles, None,
        );
    }
    let folded = props
        .iter()
        .filter_map(|prop| prop.transform(billboard, 1.0))
        .find(|pose| pose.origin.xz().distance(sign.xz()) < 0.35)
        .unwrap_or_else(|| panic!("Sign at {sign} did not fold"));
    assert_eq!(folded.position, folded.origin);
    assert!(folded.axes.y_axis.xz().dot(direction) > 0.85);
    props.iter_mut().for_each(Prop::reset);
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn sliding_along_finland_wooden_fence_does_not_snag() -> Result<()> {
    let game = std::path::PathBuf::from(std::env::var_os("ProgramFiles(x86)").unwrap())
        .join("Codemasters/Colin McRae Rally 2");
    let stage = decode(&game.join("Game/Tracks/Finland/fin01hi.bfl"))?;
    let entries = archive(&stage)?;
    let stage_textures = decode(&game.join("Game/Tracks/Finland/finhit.bfl"))?;
    let (_stage, obstacles) = StageModel::load(&entries, &archive(&stage_textures)?)?;
    let terrain = Terrain::new(collision_mesh(entries["fin01.hpc"])?);
    let car_model = car::export_206(
        &decode(&game.join("Game/Cars/206a1N.c3d"))?,
        "peugeot-206.mtl",
    )?;
    let textures = decode(&game.join("Game/Cars/206a1.bfl"))?;
    let materials = car_materials(&car_model, &textures)?;
    let geometry = car_geometry(&car_model.obj, &materials)?;
    let axles = geometry
        .axles
        .with_profile(suspension_profile::DEFAULT_PROFILE)?;
    let collider = &geometry.collider;

    // Approach along fen_wd3b (obj#289 -> obj#287 seam at (-800.219, 372.273)) at ~95 km/h.
    let start_pos = vec3(-804.028, 1.724, 370.20);
    let ground = terrain.ground(start_pos.xz(), start_pos.y).unwrap();
    let heading = 77.89_f32.to_radians();
    let mut car = Car::at_start(start_pos, heading, ground, axles);
    let initial_nearby = obstacles.at(billboard_basis(
        camera_target(&car),
        chase_camera(&car, &terrain),
    ));
    assert!(!initial_nearby.overlaps(collider, car.pose()));
    let forward = car.forward();
    car.set_rolling_velocity(forward * (95.0 / 3.6), axles);

    let controls = Controls {
        accelerate: 1.0,
        steer: -0.15, // lean gently left into the wooden fence
        ..Controls::default()
    };
    let mut max_drop_kmh = 0.0_f32;
    let mut min_speed_kmh = f32::INFINITY;
    let mut max_vertical_mps = 0.0_f32;
    let mut total_hits = 0_u32;
    let mut stall_ticks = 0_u32;
    let mut blocked_ticks = 0_u32;
    let mut total_scrape_energy_j = 0.0_f32;
    for _ in 0..240 {
        let prev_pos = car.position.xz();
        let prev_speed = car.velocity.length() * 3.6;
        let expected_step = (prev_speed / 3.6) / 120.0;
        let nearby = obstacles.at(billboard_basis(
            camera_target(&car),
            chase_camera(&car, &terrain),
        ));
        assert!(car.step(controls, &terrain, nearby, collider, axles));
        let speed = car.velocity.length() * 3.6;
        let step_dist = car.position.xz().distance(prev_pos);
        if prev_speed > 20.0 && step_dist < expected_step * 0.5 {
            stall_ticks += 1;
        }
        if car.scenery_blocked_pose {
            blocked_ticks += 1;
        }
        max_drop_kmh = max_drop_kmh.max(prev_speed - speed);
        min_speed_kmh = min_speed_kmh.min(speed);
        max_vertical_mps = max_vertical_mps.max(car.velocity.y);
        total_hits += u32::from(car.scenery_hits);
        total_scrape_energy_j += car.impacts.scrape.energy_j + car.impacts.scenery.energy_j;
    }
    let end_speed_kmh = car.velocity.length() * 3.6;
    println!(
        "Glisse clôture Finlande 1 : x={:.2}, hits={total_hits}, stalls={stall_ticks}, blocked={blocked_ticks}, end={end_speed_kmh:.1} km/h, min={min_speed_kmh:.1} km/h, max_drop={max_drop_kmh:.2} km/h, max_vy={max_vertical_mps:.2} m/s, scrape={total_scrape_energy_j:.0} J",
        car.position.x
    );
    assert!(
        car.position.x > -765.0,
        "la 206 doit franchir toute la courbe de clôture sans rester bloquée : x={:.2}",
        car.position.x
    );
    assert_eq!(
        stall_ticks, 0,
        "des gels/rollbacks de position ont été détectés pendant la glisse ({stall_ticks} ticks)"
    );
    assert!(
        max_drop_kmh < 5.0,
        "accrochage détecté sur la clôture : chute max {max_drop_kmh:.2} km/h en un pas"
    );
    assert!(
        end_speed_kmh < 90.0 && min_speed_kmh > 40.0,
        "la friction doit ralentir nettement la glisse sans provoquer d'arrêt brutal : end={end_speed_kmh:.1} km/h, min={min_speed_kmh:.1} km/h"
    );
    assert!(
        total_scrape_energy_j > 5_000.0,
        "le frottement prolongé doit transmettre de l'énergie de dégâts : {total_scrape_energy_j:.0} J"
    );
    assert!(
        max_vertical_mps < 1.0,
        "impulsion verticale anormale sur la clôture : {max_vertical_mps:.2} m/s"
    );
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn collisions_on_installed_finland() -> Result<()> {
    let game = std::path::PathBuf::from(std::env::var_os("ProgramFiles(x86)").unwrap())
        .join("Codemasters/Colin McRae Rally 2");
    let stage = decode(&game.join("Game/Tracks/Finland/fin01hi.bfl"))?;
    let entries = archive(&stage)?;
    let stage_textures = decode(&game.join("Game/Tracks/Finland/finhit.bfl"))?;
    let (stage, obstacles) = StageModel::load(&entries, &archive(&stage_textures)?)?;
    let mut props = stage.props;
    let terrain = Terrain::new(collision_mesh(entries["fin01.hpc"])?);
    let (position, heading) = start_pose(entries["fin01.bsp"])?;
    let ground = terrain.ground(position.xz(), position.y).unwrap();
    let car = car::export_206(
        &decode(&game.join("Game/Cars/206a1N.c3d"))?,
        "peugeot-206.mtl",
    )?;
    let textures = decode(&game.join("Game/Cars/206a1.bfl"))?;
    let materials = car_materials(&car, &textures)?;
    let geometry = car_geometry(&car.obj, &materials)?;
    let axles = geometry
        .axles
        .with_profile(suspension_profile::DEFAULT_PROFILE)?;
    let sprung_cg_height = axles.center_of_mass.y + axles.static_ride_height();
    assert!(
        (0.51..=0.55).contains(&sprung_cg_height),
        "206 : centre de gravité suspendu à {sprung_cg_height:.3} m"
    );
    println!("206 : centre de gravité suspendu à {sprung_cg_height:.3} m");
    let collider = &geometry.collider;
    assert_installed_sign_folds(
        &mut props,
        &obstacles,
        &terrain,
        collider,
        axles,
        vec3(-842.17, 2.5, 357.57),
        vec2(0.259, 0.966),
    );

    let spawn = Car::at_start(position, heading, ground, axles);
    let nearby = obstacles.at(billboard_basis(
        camera_target(&spawn),
        chase_camera(&spawn, &terrain),
    ));
    assert!(!nearby.overlaps(collider, spawn.pose()));
    let mut parked = spawn;
    let parking = Controls {
        handbrake: true,
        ..Controls::default()
    };
    for _ in 0..240 {
        assert!(parked.step(parking, &terrain, nearby, collider, axles));
    }
    assert!(
        parked.position.xz().distance(spawn.position.xz()) < 0.08,
        "Repos au départ : {} / {} ({} m/s)",
        spawn.position,
        parked.position,
        parked.velocity.length()
    );
    let started = std::time::Instant::now();
    let mut straight = spawn;
    let throttle = Controls {
        accelerate: 1.0,
        ..Default::default()
    };
    for _ in 0..300 {
        assert!(straight.step(throttle, &terrain, nearby, collider, axles));
        assert!(!nearby.overlaps(collider, straight.pose()));
    }
    let distance = (straight.position.xz() - spawn.position.xz()).dot(spawn.forward());
    assert!(
        distance > 20.0,
        "Parcours {distance:.2} m, départ {}, fin {}, vitesse {}",
        spawn.position,
        straight.position,
        straight.velocity
    );
    println!("300 pas depuis le portique : {:?}", started.elapsed());

    let forward = spawn.forward();
    let left = -forward.perp();
    for direction in [left, -left] {
        let mut hit = spawn;
        hit.set_rolling_velocity(direction * 42.0, axles);
        for _ in 0..45 {
            assert!(hit.step(Controls::default(), &terrain, nearby, collider, axles));
            assert!(!nearby.overlaps(collider, hit.pose()));
            if hit.horizontal_velocity().dot(direction) < 30.0 {
                break;
            }
        }
        assert!(hit.horizontal_velocity().dot(direction) < 30.0);
    }

    // An imported tree on the slope near the start. The same pass with a
    // small sideways offset gives the fender clearance around the trunk.
    let trunk = track_to_world(vec3(989.4848, 7.24004, 212.78557));
    let heading = -7.0 * std::f32::consts::FRAC_PI_4;
    let (sin, cos) = heading.sin_cos();
    let direction = vec3(sin, 0.0, cos);
    let side = Vec3::Y.cross(direction);
    let tree_pose = obstacles::CarPose {
        position: trunk - 4.0 * direction + Vec3::Y * axles.ride_height,
        rotation: Quat::from_rotation_y(heading),
        ..spawn.pose()
    };
    assert!(!nearby.overlaps(collider, tree_pose));
    let hit = nearby.cast(collider, tree_pose, direction * 4.0).unwrap();
    assert!((0.4..0.52).contains(&hit.time));
    assert!(
        [-1.15, 1.15, -1.45, 1.45, -1.75, 1.75]
            .into_iter()
            .any(|offset| {
                let around_tree = obstacles::CarPose {
                    position: tree_pose.position + side * offset,
                    ..tree_pose
                };
                !nearby.overlaps(collider, around_tree)
                    && nearby
                        .cast(collider, around_tree, direction * 5.0)
                        .is_none()
            })
    );

    let mut grove = Obstacles::default();
    // Two alternating trunks with a 2 m opening for the 206's 1.97 m widest points.
    for (x, z) in [(-1.13, 4.0), (1.13, 5.0), (-1.13, 12.0), (1.13, 13.0)] {
        grove.insert_trunk(vec3(x, 0.0, z), 10.0, 0.13);
    }
    let nearby = grove.at(BillboardBasis::new(Vec3::Z));
    let pose = obstacles::CarPose {
        position: Vec3::Y * axles.ride_height,
        rotation: Quat::IDENTITY,
        ..spawn.pose()
    };
    assert!(nearby.cast(collider, pose, Vec3::Z * 20.0).is_none());
    let nose_into_trunk = obstacles::CarPose {
        position: pose.position + Vec3::X * 0.2,
        ..pose
    };
    assert!(
        nearby
            .cast(collider, nose_into_trunk, Vec3::Z * 20.0)
            .is_some()
    );
    println!("Passage vérifié avec 1,6 cm de jeu de chaque côté. Décalage de 20 cm : impact.");

    // The foliage at this position used to stop the car before it reached the stem.
    let approach = track_to_world(vec3(807.06, 15.42, 646.0));
    let ground = terrain
        .ground(approach.xz(), approach.y - axles.ride_height)
        .unwrap();
    let mut collision = Car::at_start(approach, 0.0, ground, axles);
    collision.set_rolling_velocity(collision.forward() * 21.0, axles);
    for _ in 0..140 {
        let eye = chase_camera(&collision, &terrain);
        let nearby = obstacles.at(billboard_basis(camera_target(&collision), eye));
        assert!(collision.step(throttle, &terrain, nearby, collider, axles));
    }
    assert!(collision.position.z > 651.0);

    // Start at the F9 marker, with shr_01 just ahead of the bumper.
    let marked = track_to_world(vec3(609.63745, 10.41479, 840.8418));
    let ground = terrain.ground(marked.xz(), marked.y).unwrap();
    let mut through_shrub = Car::at_start(marked, -1.643378, ground, axles);
    let mut speed_lost = 0.0;
    // Allow the clutch launch transient before checking passage past the shrub.
    for _ in 0..180 {
        let before = through_shrub;
        assert!(through_shrub.step(throttle, &terrain, nearby, collider, axles));
        let unhindered_speed = through_shrub.velocity.length();
        step_props(
            &mut props,
            &obstacles,
            collider,
            &terrain,
            BillboardBasis::new(-Vec3::X),
            before,
            &mut through_shrub,
            axles,
            None,
        );
        speed_lost += unhindered_speed - through_shrub.velocity.length();
    }
    let shrub = props
        .iter()
        .filter_map(|prop| prop.transform(BillboardBasis::new(-Vec3::X), 1.0))
        .find(|pose| {
            pose.origin
                .xz()
                .distance(track_to_world(vec3(612.139, 0.0, 840.760)).xz())
                < 0.03
        })
        .expect("Le buisson marqué doit se coucher");
    assert_eq!(shrub.position, shrub.origin);
    assert!(shrub.axes.y_axis.x < -0.8 && shrub.axes.y_axis.y.abs() < 0.45);
    assert!(
        speed_lost > 0.15,
        "Perte de vitesse au contact : {speed_lost} m/s"
    );
    assert!(
        through_shrub.position.x < -613.5 && through_shrub.velocity.x < -2.0,
        "Passage du buisson : {} / {}, perte de {speed_lost:.2} m/s",
        through_shrub.position,
        through_shrub.velocity
    );

    // Strike a timing board along an unobstructed approach.
    let board = track_to_world(vec3(804.173, 14.893, 640.773));
    let approach = board - Vec3::Z * 4.0;
    let ground = terrain.ground(approach.xz(), approach.y).unwrap();
    let mut through_sign = Car::at_start(approach, 0.0, ground, axles);
    through_sign.set_rolling_velocity(Vec2::Y * 8.0, axles);
    let basis = BillboardBasis::new(Vec3::Z);
    let mut flight = None;
    let mut sign_impact = 0.0_f32;
    for _ in 0..120 {
        let before = through_sign;
        assert!(through_sign.step(throttle, &terrain, obstacles.at(basis), collider, axles));
        step_props(
            &mut props,
            &obstacles,
            collider,
            &terrain,
            basis,
            before,
            &mut through_sign,
            axles,
            None,
        );
        sign_impact = sign_impact.max(through_sign.impacts.sign.strength);
        flight = props
            .iter()
            .filter_map(|prop| prop.transform(basis, 1.0))
            .find(|pose| pose.origin.xz().distance(board.xz()) < 0.05);
        if flight.is_some_and(|pose| pose.position.y > pose.origin.y + 0.15) {
            break;
        }
    }
    let sign = flight.unwrap_or_else(|| {
        panic!(
            "Le panneau doit être éjecté : voiture à {}, vitesse {}, chocs {}",
            through_sign.position, through_sign.velocity, through_sign.scenery_hits
        )
    });
    assert!(sign.position.z > sign.origin.z && sign.position.y > sign.origin.y + 0.15);
    assert!(sign_impact > 5.0);
    assert_ne!(sign.axes, Mat3::IDENTITY);
    assert!(through_sign.velocity.y > 5.0);
    for _ in 0..720 {
        let before = through_sign;
        step_props(
            &mut props,
            &obstacles,
            collider,
            &terrain,
            basis,
            before,
            &mut through_sign,
            axles,
            None,
        );
    }
    let landed = props
        .iter()
        .filter_map(|prop| prop.transform(basis, 1.0))
        .find(|pose| pose.origin == sign.origin)
        .unwrap();
    let ground = terrain
        .ground(landed.position.xz(), landed.position.y)
        .unwrap();
    assert!(
        (landed.position.y - ground.height).abs() < 0.65,
        "Panneau à {}, terrain à {}, pose après l'envol {}",
        landed.position,
        ground.height,
        sign.position
    );
    assert!(landed.position.z > sign.position.z + 1.0);
    props.iter_mut().for_each(Prop::reset);
    assert!(
        props
            .iter()
            .all(|prop| prop.transform(basis, 1.0).is_none())
    );

    // A pose that was locked at the position sampled in the user's session.
    let stuck = track_to_world(vec3(629.66, 11.66, 833.60));
    let ground = terrain
        .ground(stuck.xz(), stuck.y - axles.ride_height)
        .unwrap();
    let mut collision = Car::at_start(stuck, -35.0_f32.to_radians(), ground, axles);
    collision.position = stuck;
    let eye = chase_camera(&collision, &terrain);
    let nearby = obstacles.at(billboard_basis(camera_target(&collision), eye));
    assert!(!nearby.overlaps(collider, collision.pose()));
    let reverse = Controls {
        brake: 1.0,
        ..Default::default()
    };
    for _ in 0..120 {
        let eye = chase_camera(&collision, &terrain);
        let nearby = obstacles.at(billboard_basis(camera_target(&collision), eye));
        assert!(collision.step(reverse, &terrain, nearby, collider, axles));
    }
    assert!((collision.position.xz() - stuck.xz()).dot(collision.forward()) < -0.8);
    assert!(collision.horizontal_velocity().dot(collision.forward()) < -0.5);
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn installed_ground_textures_supply_particle_colors() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    for stage in [
        Stage::Finland,
        Stage::Finland2,
        Stage::Finland3,
        Stage::Finland4,
        Stage::Finland5,
        Stage::Finland6,
        Stage::Finland7,
        Stage::Finland8,
        Stage::Finland9,
        Stage::Finland10,
        Stage::Greece,
        Stage::Greece2,
        Stage::Greece3,
        Stage::Greece4,
        Stage::Greece5,
        Stage::Greece6,
        Stage::Greece7,
        Stage::Greece8,
        Stage::Greece9,
        Stage::Greece10,
        Stage::Greece11,
        Stage::France,
        Stage::Sweden,
        Stage::Australia,
        Stage::Kenya,
        Stage::Italy,
        Stage::Uk,
    ] {
        let data = DriveData::load_installed(&game, false, stage)?;
        let colors = ground_color::GroundColors::new(&data.stage.ground)?;
        assert!(
            colors
                .at(data.position.with_y(data.ground.height))
                .is_some(),
            "{} start",
            stage.name()
        );
        // Check across each installed map, using HPC contacts rather than visual centroids.
        let mut checked = 0;
        let mut matched = 0;
        for material in &data.stage.ground {
            for face in material.vertices.chunks_exact(3).step_by(20) {
                let center = face.iter().map(|v| v.position).sum::<Vec3>() / 3.0;
                if let Some(ground) = data.terrain.ground(center.xz(), center.y) {
                    checked += 1;
                    matched += usize::from(colors.at(center.with_y(ground.height)).is_some());
                }
            }
        }
        println!(
            "{}: {matched}/{checked} ground contacts with texture colour",
            stage.name()
        );
        assert!(checked > 100 && matched * 100 / checked >= 95);
    }
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn loads_installed_finland_3_and_4_and_follows_route_to_finish() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let finhit = decode(&game.join("Game/Tracks/Finland/finhit.bfl"))?;
    let finhit_entries = archive(&finhit)?;
    let invis_dds = finhit_entries["invis.dds"];
    for stage in [Stage::Finland3, Stage::Finland4] {
        let data = DriveData::load_installed(&game, true, stage)?;
        assert!(data.stage.ground.iter().any(|m| !m.vertices.is_empty()));
        assert!(!data.stage.scenery.is_empty());
        if stage == Stage::Finland3 {
            assert!(
                data.stage
                    .ground
                    .iter()
                    .all(|m| m.vertices.is_empty() || m.texture.as_slice() != invis_dds),
                "Finlande 3 ne doit pas conserver de faces de sol invisibles"
            );
        }
        let mut route = data.route.ok_or("Tracé chronométré absent")?;
        let points = route.polyline_xz();
        assert!(points.len() > 20, "{} : tracé trop court", stage.name());
        let mut previous = data.position.xz();
        let mut elapsed = 0.0;
        let mut calls = 0;
        let mut finished = false;
        'walk: for &next in &points {
            let from = previous;
            for step in 1..=10 {
                let current = from.lerp(next, step as f32 / 10.0);
                elapsed += 0.05;
                calls += usize::from(route.next_call(previous, 22.0).is_some());
                if route.update(previous, current, elapsed) {
                    finished = true;
                    break 'walk;
                }
                previous = current;
            }
        }
        assert!(finished, "{} : arrivée non atteinte", stage.name());
        assert_eq!(route.progress(), 1.0);
        assert!(calls > 5, "{} : trop peu d’annonces copilote ({calls})", stage.name());
        println!(
            "{} : tracé validé ({} points, {} partiels, {calls} annonces copilote)",
            stage.name(),
            points.len(),
            route.split_times().len(),
        );
    }
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn loads_installed_finland_5_to_10_and_follows_route_to_finish() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    for stage in [
        Stage::Finland5,
        Stage::Finland6,
        Stage::Finland7,
        Stage::Finland8,
        Stage::Finland9,
        Stage::Finland10,
    ] {
        let data = DriveData::load_installed(&game, true, stage)?;
        assert!(data.stage.ground.iter().any(|m| !m.vertices.is_empty()));
        assert!(!data.stage.scenery.is_empty());
        #[cfg(feature = "acoustics")]
        for (_, surface) in data.terrain.acoustic_mesh().1 {
            assert!(
                matches!(
                    surface,
                    13 | 19
                        | 21
                        | 22
                        | 26
                        | 32
                        | 38
                        | 46
                        | 47
                        | 48
                        | 50
                        | terrain::ROCK
                        | terrain::DEEP_WATER
                ),
                "{} : surface HPC non mappée ({surface})",
                stage.name()
            );
        }
        let mut route = data.route.ok_or("Tracé chronométré absent")?;
        let points = route.polyline_xz();
        assert!(points.len() > 20, "{} : tracé trop court", stage.name());
        let mut previous = data.position.xz();
        let mut elapsed = 0.0;
        let mut calls = 0;
        let mut finished = false;
        'walk: for &next in &points {
            let from = previous;
            for step in 1..=10 {
                let current = from.lerp(next, step as f32 / 10.0);
                elapsed += 0.05;
                calls += usize::from(route.next_call(previous, 22.0).is_some());
                if route.update(previous, current, elapsed) {
                    finished = true;
                    break 'walk;
                }
                previous = current;
            }
        }
        assert!(finished, "{} : arrivée non atteinte", stage.name());
        assert_eq!(route.progress(), 1.0);
        assert!(
            !route.split_times().is_empty(),
            "{} : aucun temps partiel",
            stage.name()
        );
        assert!(
            calls > 5,
            "{} : trop peu d’annonces copilote ({calls})",
            stage.name()
        );
        println!(
            "{} : tracé validé ({} points, {} partiels, {calls} annonces copilote)",
            stage.name(),
            points.len(),
            route.split_times().len(),
        );
    }
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn loads_installed_greece_2_to_11_and_follows_route_to_finish() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = vehicle::Package::load(&game, DEFAULT_CAR)?;
    let (car_model, _) = package.model()?;
    let grehit = decode(&game.join("Game/Tracks/Greece/grehit.bfl"))?;
    let grehit_entries = archive(&grehit)?;
    let gre_invis_dds = grehit_entries["invis.dds"];
    for stage in [
        Stage::Greece2,
        Stage::Greece3,
        Stage::Greece4,
        Stage::Greece5,
        Stage::Greece6,
        Stage::Greece7,
        Stage::Greece8,
        Stage::Greece9,
        Stage::Greece10,
        Stage::Greece11,
    ] {
        let data = DriveData::load_installed(&game, true, stage)?;
        assert!(data.stage.ground.iter().any(|m| !m.vertices.is_empty()));
        assert!(!data.stage.scenery.is_empty());
        assert!(
            terrain::is_road(data.ground.surface),
            "{} : le départ doit être sur la route (surface={})",
            stage.name(),
            data.ground.surface
        );
        let start_car = Car::at_start(data.position, data.heading, data.ground, car_model.axles);
        assert!(
            !data
                .obstacles
                .at(BillboardBasis::new(Vec3::Z))
                .overlaps(&car_model.collider, start_car.pose()),
            "{} : la voiture spawne dans un obstacle",
            stage.name()
        );
        if stage == Stage::Greece11 {
            // Regression check for the overhead Michelin arch (`bar_gy1b` in temp.c3d):
            // the archway under the banner must remain freely drivable.
            let forward = vec3(0.487, 0.0, -0.873).normalize();
            let heading = forward.x.atan2(forward.z);
            let arch_mid = vec3(-172.575, 3.9, 111.065);
            let approach = arch_mid - forward * 3.0;
            let approach_ground = data
                .terrain
                .ground(approach.xz(), approach.y + 2.0)
                .expect("sol présent devant l'arche de Grèce 11");
            let approach_car = Car::at_start(
                vec3(approach.x, approach_ground.height, approach.z),
                heading,
                approach_ground,
                car_model.axles,
            );
            assert!(
                data.obstacles
                    .at(BillboardBasis::new(Vec3::Z))
                    .cast(&car_model.collider, approach_car.pose(), forward * 6.0)
                    .is_none(),
                "Grèce 11 : mur invisible sous l'arche Michelin"
            );
        }
        assert!(
            data.stage
                .ground
                .iter()
                .all(|m| m.vertices.is_empty() || m.texture.as_slice() != gre_invis_dds),
            "{} ne doit pas conserver de faces de sol invisibles",
            stage.name()
        );
        assert!(
            data.stage
                .scenery
                .iter()
                .all(|m| m.texture.as_slice() != gre_invis_dds),
            "{} ne doit pas conserver de faces de décor invisibles",
            stage.name()
        );
        #[cfg(feature = "acoustics")]
        for (_, surface) in data.terrain.acoustic_mesh().1 {
            assert!(
                matches!(
                    surface,
                    13 | 19
                        | 21
                        | 22
                        | 26
                        | 32
                        | 38
                        | 46
                        | 47
                        | 48
                        | 50
                        | terrain::ROCK
                        | terrain::DEEP_WATER
                ),
                "{} : surface HPC non mappée ({surface})",
                stage.name()
            );
        }
        let mut route = data.route.ok_or("Tracé chronométré absent")?;
        let points = route.polyline_xz();
        assert!(points.len() > 20, "{} : tracé trop court", stage.name());
        let mut previous = data.position.xz();
        let mut elapsed = 0.0;
        let mut calls = 0;
        let mut finished = false;
        'walk: for &next in &points {
            let from = previous;
            for step in 1..=10 {
                let current = from.lerp(next, step as f32 / 10.0);
                elapsed += 0.05;
                calls += usize::from(route.next_call(previous, 22.0).is_some());
                if route.update(previous, current, elapsed) {
                    finished = true;
                    break 'walk;
                }
                previous = current;
            }
        }
        assert!(finished, "{} : arrivée non atteinte", stage.name());
        assert_eq!(route.progress(), 1.0);
        assert!(
            !route.split_times().is_empty(),
            "{} : aucun temps partiel",
            stage.name()
        );
        assert!(
            calls > 5,
            "{} : trop peu d’annonces copilote ({calls})",
            stage.name()
        );
        println!(
            "{} : tracé validé ({} points, {} partiels, {calls} annonces copilote)",
            stage.name(),
            points.len(),
            route.split_times().len(),
        );
    }
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn loads_installed_first_stages_of_other_rallies_and_follows_route_to_finish() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = vehicle::Package::load(&game, DEFAULT_CAR)?;
    let grehit = decode(&game.join("Game/Tracks/Greece/grehit.bfl"))?;
    let grehit_entries = archive(&grehit)?;
    let gre_invis_dds = grehit_entries["invis.dds"];
    for stage in [
        Stage::Greece,
        Stage::Australia,
        Stage::Kenya,
        Stage::Italy,
        Stage::Uk,
    ] {
        let data = DriveData::load_installed(&game, true, stage)?;
        assert!(data.stage.ground.iter().any(|m| !m.vertices.is_empty()));
        assert!(!data.stage.scenery.is_empty());
        if stage == Stage::Greece {
            assert!(
                data.stage
                    .ground
                    .iter()
                    .all(|m| m.vertices.is_empty() || m.texture.as_slice() != gre_invis_dds),
                "Grèce 1 ne doit pas conserver de faces de sol invisibles"
            );
            assert!(
                data.stage
                    .scenery
                    .iter()
                    .all(|m| m.texture.as_slice() != gre_invis_dds),
                "Grèce 1 ne doit pas conserver de faces de décor invisibles"
            );
        }
        #[cfg(feature = "acoustics")]
        for (_, surface) in data.terrain.acoustic_mesh().1 {
            assert!(
                matches!(
                    surface,
                    13 | 19
                        | 21
                        | 22
                        | 26
                        | 32
                        | 38
                        | 46
                        | 47
                        | 48
                        | 50
                        | terrain::ASPHALT
                        | terrain::ROCK
                        | terrain::DEEP_WATER
                ),
                "{} : surface HPC non mappée ({surface})",
                stage.name()
            );
        }
        let setup = stage.default_206_setup();
        let (geometry, _) = package.model_for_tires(setup.tires)?;
        let mut axles = geometry.axles;
        axles.apply_suspension_setup(setup);
        let spawn = Car::at_start_with_setup(
            data.position,
            data.heading,
            data.ground,
            axles,
            setup,
            package.vehicle.powertrain(setup),
        );
        let nearby = data.obstacles.at(billboard_basis(
            camera_target(&spawn),
            chase_camera(&spawn, &data.terrain),
        ));
        assert!(
            !nearby.overlaps(&geometry.collider, spawn.pose()),
            "{} : grille de départ occupée par un obstacle rigide",
            stage.name()
        );
        let mut route = data.route.ok_or("Tracé chronométré absent")?;
        let points = route.polyline_xz();
        assert!(points.len() > 20, "{} : tracé trop court", stage.name());
        let mut previous = data.position.xz();
        let mut elapsed = 0.0;
        let mut calls = 0;
        let mut finished = false;
        'walk: for &next in &points {
            let from = previous;
            for step in 1..=10 {
                let current = from.lerp(next, step as f32 / 10.0);
                elapsed += 0.05;
                calls += usize::from(route.next_call(previous, 22.0).is_some());
                if route.update(previous, current, elapsed) {
                    finished = true;
                    break 'walk;
                }
                previous = current;
            }
        }
        assert!(finished, "{} : arrivée non atteinte", stage.name());
        assert_eq!(route.progress(), 1.0);
        assert_eq!(
            route.split_times().len(),
            8,
            "{} : 8 temps partiels attendus",
            stage.name()
        );
        assert!(
            calls > 5,
            "{} : trop peu d’annonces copilote ({calls})",
            stage.name()
        );
        println!(
            "{} : tracé validé ({} points, {} partiels, {calls} annonces copilote, départ surface {})",
            stage.name(),
            points.len(),
            route.split_times().len(),
            data.ground.surface,
        );
    }
    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn greece_start_cables_italy_cliff_wall_and_uk_sharp_corners_regressions() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let package = vehicle::Package::load(&game, DEFAULT_CAR)?;

    // 1. Grèce 1 & Italie 1 : franchissement fluide des câbles de départ sans blocage ni choc rigide.
    for stage in [Stage::Greece, Stage::Italy] {
        let data = DriveData::load_installed(&game, true, stage)?;
        assert!(
            !data.terrain.road_cables().is_empty(),
            "{} : câbles de départ attendus sur le terrain",
            stage.name()
        );
        let setup = stage.default_206_setup();
        let (geometry, _) = package.model_for_tires(setup.tires)?;
        let mut axles = geometry.axles;
        axles.apply_suspension_setup(setup);
        let mut car = Car::at_start_with_setup(
            data.position,
            data.heading,
            data.ground,
            axles,
            setup,
            package.vehicle.powertrain(setup),
        );
        let forward = car.forward();
        let nearby = data
            .obstacles
            .at(BillboardBasis::new(vec3(forward.x, 0.0, forward.y)));
        let initial = car.position;
        for tick in 0..240 {
            assert!(
                car.step(
                    Controls {
                        accelerate: 1.0,
                        ..Controls::default()
                    },
                    &data.terrain,
                    nearby,
                    &geometry.collider,
                    axles,
                ),
                "{} : sortie de terrain au tick {tick}",
                stage.name()
            );
            assert_eq!(
                car.scenery_hits, 0,
                "{} : choc rigide sur les câbles de départ au tick {tick}",
                stage.name()
            );
            assert!(
                !car.scenery_blocked_pose,
                "{} : voiture bloquée sur les câbles de départ au tick {tick}",
                stage.name()
            );
        }
        let progress = (car.position - initial).xz().dot(forward);
        assert!(
            progress > 8.0,
            "{} : progression insuffisante au départ ({progress:.2} m)",
            stage.name()
        );
    }

    // 2. Italie 1 : mur de soutènement en pierre (bnk2_a) présent dans les obstacles et aucune téléportation falaise.
    {
        let data = DriveData::load_installed(&game, true, Stage::Italy)?;
        let setup = Stage::Italy.default_206_setup();
        let (geometry, _) = package.model_for_tires(setup.tires)?;
        let mut axles = geometry.axles;
        axles.apply_suspension_setup(setup);
        let start = vec3(-261.0, 26.0, 887.2);
        let ground = data
            .terrain
            .ground(start.xz(), start.y)
            .ok_or("Sol absent près du mur de soutènement d’Italie 1")?;
        // Angle toward the stone retaining wall on the left edge of the road (~z=885.3).
        let heading = (vec2(1.0, -0.7)).x.atan2(-0.7);
        let mut car = Car::at_start_with_setup(
            start,
            heading,
            ground,
            axles,
            setup,
            package.vehicle.powertrain(setup),
        );
        car.set_rolling_velocity(vec2(12.0, -8.5), axles);
        let nearby = data.obstacles.at(BillboardBasis::new(Vec3::Z));
        let mut hit_wall = false;
        for _ in 0..90 {
            car.step(Controls::default(), &data.terrain, nearby, &geometry.collider, axles);
            if car.scenery_hits > 0 {
                hit_wall = true;
            }
            assert!(
                car.position.y < 28.0,
                "Italie 1 : téléportation verticale sur la falaise (y={:.2})",
                car.position.y
            );
        }
        assert!(
            hit_wall,
            "Italie 1 : le mur de soutènement bnk2_a doit bloquer la voiture"
        );
    }

    // 3. Royaume-Uni 1 : coupe à la corde dans les virages serrés (53->54, 155->156, 418->419) jusqu’à l’arrivée.
    {
        let data = DriveData::load_installed(&game, true, Stage::Uk)?;
        let mut route = data.route.ok_or("Tracé chronométré UK 1 absent")?;
        let mut points = route.polyline_xz();
        // Smoothly cut inside sharp corner vertices (matching real driving lines).
        let cut_indices: Vec<usize> = (1..points.len() - 1)
            .filter(|&i| {
                let d0 = (points[i] - points[i - 1]).normalize_or_zero();
                let d1 = (points[i + 1] - points[i]).normalize_or_zero();
                d0.dot(d1) < 0.75
            })
            .collect();
        for i in cut_indices {
            points[i] = points[i].lerp(0.5 * (points[i - 1] + points[i + 1]), 0.45);
        }
        let mut previous = data.position.xz();
        let mut elapsed = 0.0;
        let mut finished = false;
        'walk: for &next in &points {
            let from = previous;
            for step in 1..=10 {
                let current = from.lerp(next, step as f32 / 10.0);
                elapsed += 0.05;
                if route.update(previous, current, elapsed) {
                    finished = true;
                    break 'walk;
                }
                previous = current;
            }
        }
        assert!(
            finished,
            "Royaume-Uni 1 : arrivée non déclenchée en coupant les virages serrés (progression {:.1}%)",
            route.progress() * 100.0
        );
        assert_eq!(route.split_times().len(), 8);
    }

    Ok(())
}

#[cfg(all(test, windows))]
#[test]
#[ignore = "requiert les données de l’installation PC"]
fn loads_installed_france_and_follows_route_to_finish() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let data = DriveData::load_installed(&game, true, Stage::France)?;
    assert!(data.stage.ground.iter().any(|m| !m.vertices.is_empty()));
    assert!(!data.stage.scenery.is_empty());
    // Single sponsor sheets must show their reverse, and authored pairs must cull it.
    let faces_at = |point: Vec3| {
        data.stage.scenery.iter().flat_map(move |material| {
            material
                .cells
                .iter()
                .flat_map(move |(&(_, _, double_sided), vertices)| {
                    vertices.chunks_exact(3).filter_map(move |face| {
                        let center = face.iter().map(|v| v.vertex.position).sum::<Vec3>() / 3.0;
                        (center.distance(point) < 0.02).then_some(double_sided)
                    })
                })
        })
    };
    assert_eq!(
        faces_at(vec3(-1436.8734, 26.774872, 534.01044)).collect::<Vec<_>>(),
        [true]
    );
    assert_eq!(
        faces_at(vec3(-734.67706, 13.019028, 858.4135)).collect::<Vec<_>>(),
        [false, false]
    );
    assert_eq!(data.ground.surface, terrain::ASPHALT);
    let textures = decode(&game.join("Game/Cars/206a1.bfl"))?;
    let setup = Stage::France.default_206_setup();
    let (geometry, _) = load_race_206(&game, &textures, setup.tires)?;
    let mut axles = geometry
        .axles
        .with_profile(suspension_profile::DEFAULT_PROFILE)?;
    axles.apply_suspension_setup(setup);
    let spawn = Car::at_start(data.position, data.heading, data.ground, axles).with_setup(setup);
    let nearby = data.obstacles.at(billboard_basis(
        camera_target(&spawn),
        chase_camera(&spawn, &data.terrain),
    ));
    assert!(
        !nearby.overlaps(&geometry.collider, spawn.pose()),
        "Grille occupée par le décor"
    );
    // Start each controlled sweep just before the rigid hit preceding an F9 marker.
    let mut props = data.stage.props;
    let sites = [
        (
            vec3(-1424.4073, 15.906762, 948.24695),
            4.751742,
            0.012264207,
            0.045477286,
            vec2(-9.799708, 0.4880467),
            vec2(-1426.478, 946.93304),
        ),
        (
            vec3(-1600.0785, 37.492508, 433.09482),
            2.8379803,
            0.0067265476,
            -0.035593037,
            vec2(4.6077375, -9.191246),
            vec2(-1600.3229, 430.83606),
        ),
    ];
    for (position, heading, pitch, roll, velocity, shrub_center) in sites {
        let direction = velocity.normalize();
        let billboard = BillboardBasis::new(vec3(direction.x, 0.0, direction.y));
        let fixed = data.obstacles.at(billboard);
        let mut car = Car::at_start(position, heading, data.ground, axles);
        car.position = position;
        car.pitch = pitch;
        car.roll = roll;
        car.set_rolling_velocity(velocity, axles);
        for _ in 0..48 {
            let before = car;
            let travel = vec3(car.velocity.x, 0.0, car.velocity.y) * STEP;
            assert!(
                fixed.cast(&geometry.collider, car.pose(), travel).is_none(),
                "Rigid obstacle at {}",
                car.position
            );
            car.position += travel;
            step_props(
                &mut props,
                &data.obstacles,
                &geometry.collider,
                &data.terrain,
                billboard,
                before,
                &mut car,
                axles,
                None,
            );
        }
        let shrub = props
            .iter()
            .filter_map(|prop| prop.transform(billboard, 1.0))
            .find(|pose| pose.origin.xz().distance(shrub_center) < 0.05)
            .expect("The shrub at the F9 marker must bend");
        assert!(shrub.axes.y_axis.xz().dot(direction) > 0.8);
        let speed_lost = velocity.length() - car.velocity.length();
        println!("Shrub at {shrub_center}: speed loss {speed_lost:.2} m/s");
        assert!((0.85..1.6).contains(&speed_lost), "{speed_lost:.2} m/s");
        assert!((car.position - position).xz().dot(direction) > 3.0);
        props.iter_mut().for_each(Prop::reset);
    }

    // The red sign struck by the Stratos at the second session's F9 location.
    let package = vehicle::Package::load(&game, "stratos")?;
    let (stratos, _) = package.model()?;
    let stratos_axles = stratos.axles;
    let billboard = BillboardBasis::new(Vec3::Z);
    let position = vec3(-1601.747, 37.25214, 459.98007);
    let ground = data.terrain.ground(position.xz(), position.y).unwrap();
    let mut car = Car::at_start(position, 0.66596866, ground, stratos_axles);
    car.position = position;
    let velocity = vec2(2.2817788, 15.393917);
    car.set_rolling_velocity(velocity, stratos_axles);
    let mut peak_loss = 0.0_f32;
    for _ in 0..35 {
        let before = car;
        let travel = vec3(car.velocity.x, 0.0, car.velocity.y) * STEP;
        assert!(
            data.obstacles
                .at(billboard)
                .cast(&stratos.collider, car.pose(), travel)
                .is_none()
        );
        car.position += travel;
        step_props(
            &mut props,
            &data.obstacles,
            &stratos.collider,
            &data.terrain,
            billboard,
            before,
            &mut car,
            stratos_axles,
            None,
        );
        peak_loss = peak_loss.max(before.velocity.length() - car.velocity.length());
    }
    let sign = props
        .iter()
        .filter_map(|prop| prop.transform(billboard, 1.0))
        .find(|pose| pose.origin.xz().distance(vec2(-1600.9, 461.7)) < 0.1)
        .expect("The roadside sign at the F9 collision must fold");
    assert_eq!(sign.position, sign.origin);
    assert!(sign.axes.y_axis.z > 0.9);
    println!(
        "Red sign: initial hit {peak_loss:.2} m/s at {:.1} km/h",
        velocity.length() * 3.6
    );
    assert!(peak_loss > 3.2, "Initial hit: {peak_loss:.2} m/s");

    // A fresh pass presses the already flat sign on the chosen side of the car.
    let sign_tip = sign.origin.xz() + vec2(0.15, 1.2);
    for (offset, expected_yaw) in [(-0.55, 1.0), (0.55, -1.0), (2.0, 0.0)] {
        let point = sign_tip + vec2(offset, 0.0);
        let ground = data.terrain.ground(point, sign.origin.y).unwrap();
        let mut crossing = Car::at_start(
            vec3(point.x, ground.height, point.y),
            0.0,
            ground,
            stratos_axles,
        );
        crossing.set_rolling_velocity(Vec2::Y * 8.0, stratos_axles);
        let before = crossing;
        crossing.position.z += 8.0 * STEP;
        step_props(
            &mut props,
            &data.obstacles,
            &stratos.collider,
            &data.terrain,
            billboard,
            before,
            &mut crossing,
            stratos_axles,
            None,
        );
        let loss = 8.0 - crossing.velocity.length();
        if expected_yaw == 0.0 {
            assert_eq!(loss, 0.0);
        } else {
            assert!((0.03..0.034).contains(&loss), "Flat sign: {loss:.3} m/s");
            assert!(crossing.angular_speed.y * expected_yaw > 0.005);
        }
    }

    // Cross the foliage near the marker from the track side. It brakes only
    // while the masked mesh touches the car, without moving any scenery.
    let hedge = vec2(-713.2254, 865.3571);
    let direction = vec2(0.915, -0.395).normalize();
    let approach = hedge - direction * 2.5;
    let ground = data.terrain.ground(approach, 12.6).unwrap();
    let mut crossing = Car::at_start(
        vec3(approach.x, ground.height, approach.y),
        direction.x.atan2(direction.y),
        ground,
        axles,
    );
    crossing.set_rolling_velocity(direction * 8.0, axles);
    props.iter_mut().for_each(Prop::reset);
    let mut brushes = 0;
    for _ in 0..80 {
        let before = crossing;
        let travel = vec3(crossing.velocity.x, 0.0, crossing.velocity.y) * STEP;
        crossing.position += travel;
        let brushing = data
            .obstacles
            .brush_contact(&geometry.collider, before.pose(), crossing.pose())
            .is_some();
        step_props(
            &mut props,
            &data.obstacles,
            &geometry.collider,
            &data.terrain,
            billboard,
            before,
            &mut crossing,
            axles,
            None,
        );
        let loss = before.velocity.length() - crossing.velocity.length();
        if brushing {
            assert!(
                data.obstacles
                    .at(billboard)
                    .cast(&geometry.collider, before.pose(), travel)
                    .is_none()
            );
            assert!((0.01..0.06).contains(&loss), "Brushing loss: {loss}");
            brushes += 1;
        } else {
            assert_eq!(loss, 0.0);
        }
    }
    assert!(brushes > 5 && brushes < 75, "{brushes} brush contact steps");
    assert!(
        props
            .iter()
            .all(|prop| prop.transform(billboard, 1.0).is_none())
    );

    assert_installed_sign_folds(
        &mut props,
        &data.obstacles,
        &data.terrain,
        &geometry.collider,
        axles,
        vec3(-995.8, 19.5, 361.8),
        vec2(0.966, -0.259),
    );

    let mut parked = spawn;
    for _ in 0..240 {
        assert!(parked.step(
            Controls {
                handbrake: true,
                ..Controls::default()
            },
            &data.terrain,
            nearby,
            &geometry.collider,
            axles
        ));
    }
    assert!(parked.position.xz().distance(spawn.position.xz()) < 0.15);
    let mut driving = parked;
    for _ in 0..360 {
        assert!(driving.step(
            Controls {
                accelerate: 0.65,
                ..Controls::default()
            },
            &data.terrain,
            nearby,
            &geometry.collider,
            axles
        ));
    }
    assert!(
        driving.position.xz().distance(parked.position.xz()) > 5.0,
        "Départ bloqué"
    );
    let bytes = decode(&game.join("Game/Tracks/France/fra01hi.bfl"))?;
    let entries = archive(&bytes)?;
    let cat = entries["fra01.cat"];
    let mut route = data.route.unwrap();
    assert_eq!(route.splits(), 8);
    let mut previous = data.position.xz();
    let mut elapsed = 0.0;
    let mut calls = 0;
    let mut coverage = 0;
    let mut surfaces = std::collections::BTreeMap::<u16, usize>::new();
    for node in cat.chunks_exact(44).skip(2) {
        let fixed = |offset| -> Result<f32> {
            Ok(i32::from_le_bytes(crate::field(node, offset)?) as f32 / 65536.0)
        };
        let point = track_to_world(vec3(fixed(0)?, fixed(4)?, fixed(8)?));
        if let Some(hit) = data.terrain.ground(point.xz(), point.y) {
            coverage += 1;
            *surfaces.entry(hit.surface).or_default() += 1;
        }
        let from = previous;
        for step in 1..=10 {
            let current = from.lerp(point.xz(), step as f32 / 10.0);
            elapsed += 0.05;
            calls += usize::from(route.next_call(previous, 22.0).is_some());
            if route.update(previous, current, elapsed) {
                println!(
                    "France 1: sol sur {coverage} points, surfaces {surfaces:?}, {calls} annonces, départ {:?}",
                    data.ground.surface
                );
                assert_eq!(route.progress(), 1.0);
                assert_eq!(route.split_times().len(), 8);
                assert!(route.split_times().windows(2).all(|p| p[0] < p[1]));
                assert!(calls > 10);
                assert!(coverage > 490);
                assert!(surfaces.get(&terrain::ASPHALT).copied().unwrap_or(0) > 490);
                return Ok(());
            }
            previous = current;
        }
    }
    Err("Arrivée de France 1 non atteinte".into())
}
