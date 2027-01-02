use std::{
    collections::BTreeMap,
    path::Path,
    sync::OnceLock,
};

use crate::gfx::{Vec3, vec2, vec3};
use glam::Vec3Swizzles;

use crate::frontend::{RaceOverlay, RaceResult};
use crate::gamepad::Gamepads;
use crate::{Result, archive, collision_mesh, decode};
use super::{
    DEFAULT_CAR, championship_calendar, damage, drive, frame_log, map_sdk,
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

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(crate) enum RallyCountry {
    #[default]
    Finland,
    Greece,
    France,
    Sweden,
    Australia,
    Kenya,
    Italy,
    Uk,
}

impl RallyCountry {
    pub(crate) const ALL: [Self; 8] = [
        Self::Finland,
        Self::Greece,
        Self::France,
        Self::Sweden,
        Self::Australia,
        Self::Kenya,
        Self::Italy,
        Self::Uk,
    ];

    pub(crate) const fn code(self) -> &'static str {
        match self {
            Self::Finland => "fin",
            Self::Greece => "gre",
            Self::France => "fra",
            Self::Sweden => "swe",
            Self::Australia => "aus",
            Self::Kenya => "ken",
            Self::Italy => "ita",
            Self::Uk => "uk",
        }
    }

    pub(crate) const fn folder(self) -> &'static str {
        match self {
            Self::Finland => "Finland",
            Self::Greece => "Greece",
            Self::France => "France",
            Self::Sweden => "Sweden",
            Self::Australia => "Aus",
            Self::Kenya => "Kenya",
            Self::Italy => "Italy",
            Self::Uk => "Uk",
        }
    }

    pub(crate) const fn cli_prefix(self) -> &'static str {
        match self {
            Self::Finland => "finland",
            Self::Greece => "greece",
            Self::France => "france",
            Self::Sweden => "sweden",
            Self::Australia => "australia",
            Self::Kenya => "kenya",
            Self::Italy => "italy",
            Self::Uk => "uk",
        }
    }

    pub(crate) const fn display_name(self) -> &'static str {
        match self {
            Self::Finland => "Finlande",
            Self::Greece => "Grèce",
            Self::France => "France",
            Self::Sweden => "Suède",
            Self::Australia => "Australie",
            Self::Kenya => "Kenya",
            Self::Italy => "Italie",
            Self::Uk => "Royaume-Uni",
        }
    }

    pub(crate) const fn stage_count(self) -> u8 {
        match self {
            Self::Finland | Self::France | Self::Australia | Self::Italy => 10,
            Self::Greece | Self::Sweden | Self::Kenya | Self::Uk => 11,
        }
    }

    /// Number of validated playable stages in the current data-driven table.
    pub(crate) const fn supported_stage_count(self) -> u8 {
        self.stage_count()
    }

    pub(crate) const fn is_tarmac(self) -> bool {
        matches!(self, Self::France | Self::Italy)
    }

    pub(crate) const fn uses_gravel_dust_wake(self) -> bool {
        matches!(
            self,
            Self::Finland | Self::Greece | Self::Australia | Self::Kenya | Self::Uk
        )
    }

    pub(crate) const fn from_index(index: usize) -> Option<Self> {
        match index {
            0 => Some(Self::Finland),
            1 => Some(Self::Greece),
            2 => Some(Self::France),
            3 => Some(Self::Sweden),
            4 => Some(Self::Australia),
            5 => Some(Self::Kenya),
            6 => Some(Self::Italy),
            7 => Some(Self::Uk),
            _ => None,
        }
    }

    pub(crate) const fn index(self) -> usize {
        match self {
            Self::Finland => 0,
            Self::Greece => 1,
            Self::France => 2,
            Self::Sweden => 3,
            Self::Australia => 4,
            Self::Kenya => 5,
            Self::Italy => 6,
            Self::Uk => 7,
        }
    }

    pub(crate) fn from_cli_prefix(prefix: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|c| c.cli_prefix() == prefix)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(crate) struct Stage {
    pub rally: RallyCountry,
    pub number: u8,
}

impl Default for Stage {
    fn default() -> Self {
        Self::FINLAND
    }
}

impl serde::Serialize for Stage {
    fn serialize<S: serde::Serializer>(
        &self,
        serializer: S,
    ) -> std::result::Result<S::Ok, S::Error> {
        if self.number <= 1 {
            serializer.serialize_str(self.rally.cli_prefix())
        } else {
            serializer.serialize_str(&format!("{}{}", self.rally.cli_prefix(), self.number))
        }
    }
}

impl<'de> serde::Deserialize<'de> for Stage {
    fn deserialize<D: serde::Deserializer<'de>>(
        deserializer: D,
    ) -> std::result::Result<Self, D::Error> {
        let raw = String::deserialize(deserializer)?;
        Self::from_serde_key(&raw)
            .ok_or_else(|| serde::de::Error::custom(format!("spéciale inconnue : {raw:?}")))
    }
}

impl Stage {
    pub(crate) const FINLAND: Self = Self::new(RallyCountry::Finland, 1);
    pub(crate) const GREECE: Self = Self::new(RallyCountry::Greece, 1);
    pub(crate) const FRANCE: Self = Self::new(RallyCountry::France, 1);
    pub(crate) const SWEDEN: Self = Self::new(RallyCountry::Sweden, 1);
    pub(crate) const AUSTRALIA: Self = Self::new(RallyCountry::Australia, 1);
    pub(crate) const KENYA: Self = Self::new(RallyCountry::Kenya, 1);
    pub(crate) const ITALY: Self = Self::new(RallyCountry::Italy, 1);
    pub(crate) const UK: Self = Self::new(RallyCountry::Uk, 1);

    pub(crate) const CLI_STAGE_LIST: &'static str = "finland-1..finland-10, greece-1..greece-11, france-1..france-10, sweden-1..sweden-11, australia-1..australia-10, kenya-1..kenya-11, italy-1..italy-10, uk-1..uk-11";

    pub(crate) const fn new(rally: RallyCountry, number: u8) -> Self {
        Self { rally, number }
    }

    pub(crate) const fn is_supported(self) -> bool {
        self.number >= 1 && self.number <= self.rally.supported_stage_count()
    }

    pub(crate) fn from_serde_key(key: &str) -> Option<Self> {
        let split = key.find(|c: char| c.is_ascii_digit()).unwrap_or(key.len());
        let (prefix, digits) = key.split_at(split);
        let rally = RallyCountry::from_cli_prefix(prefix)?;
        let number = if digits.is_empty() {
            1
        } else {
            digits.parse::<u8>().ok()?
        };
        if number == 0 || number > rally.stage_count() {
            return None;
        }
        Some(Self::new(rally, number))
    }

    pub(crate) fn from_cli_id(id: &str) -> Option<Self> {
        let (prefix, num_str) = id.split_once('-')?;
        let rally = RallyCountry::from_cli_prefix(prefix)?;
        let number = num_str.parse::<u8>().ok()?;
        let stage = Self::new(rally, number);
        stage.is_supported().then_some(stage)
    }

    pub(crate) const fn calendar_id(self) -> (&'static str, u8) {
        (self.rally.code(), self.number)
    }

    pub fn is_finland(&self) -> bool {
        *self == Self::FINLAND
    }

    pub fn is_finland_stage(self) -> bool {
        self.rally == RallyCountry::Finland
    }

    pub fn is_greece_stage(self) -> bool {
        self.rally == RallyCountry::Greece
    }

    pub fn is_tarmac_stage(self) -> bool {
        self.rally.is_tarmac()
    }

    pub fn uses_gravel_dust_wake(self) -> bool {
        self.rally.uses_gravel_dust_wake()
    }

    pub(crate) fn default_206_setup(self) -> CarSetup {
        match self.rally {
            RallyCountry::Finland => CarSetup::stock(Tires::DryGravel, -20, 5, 15, -1, false),
            RallyCountry::Greece => CarSetup::stock(Tires::DryGravel, -25, 5, 15, -1, false),
            RallyCountry::France => CarSetup::stock(Tires::DryTarmac, -35, 15, 15, -1, true),
            RallyCountry::Sweden => CarSetup::stock(Tires::Snow, -25, 0, 10, -1, false),
            RallyCountry::Australia => CarSetup::stock(Tires::DryGravel, -25, 0, 15, -1, false),
            RallyCountry::Kenya => CarSetup::stock(Tires::DryGravel, -15, 5, 15, -1, false),
            RallyCountry::Italy => CarSetup::stock(Tires::DryTarmac, -40, 15, 20, -1, true),
            RallyCountry::Uk => CarSetup::stock(Tires::DryMud, -25, 5, 15, -1, false),
        }
    }

    pub(crate) fn default_car_setup(self, id: Option<&str>, tires: Tires) -> CarSetup {
        match id {
            None | Some(DEFAULT_CAR) => self.default_206_setup(),
            Some("205") => match self.rally {
                RallyCountry::France => CarSetup::stock(Tires::DryTarmac, -20, 10, 15, -1, true),
                RallyCountry::Italy => CarSetup::stock(Tires::DryTarmac, -25, 10, 15, -1, true),
                RallyCountry::Sweden => CarSetup::stock(Tires::Snow, -20, 3, 15, -1, false),
                RallyCountry::Uk => CarSetup::stock(Tires::DryMud, -20, 5, 15, -1, false),
                RallyCountry::Finland => CarSetup::stock(Tires::DryGravel, -15, 5, 15, -1, false),
                RallyCountry::Greece | RallyCountry::Australia => {
                    CarSetup::stock(Tires::DryGravel, -20, 4, 15, -1, false)
                }
                RallyCountry::Kenya => CarSetup::stock(Tires::DryGravel, -15, 2, 15, -1, false),
            },
            Some("stratos") => match self.rally {
                RallyCountry::France | RallyCountry::Italy => {
                    CarSetup::stock(Tires::DryTarmac, -25, 10, 20, -1, true)
                }
                RallyCountry::Sweden => CarSetup::stock(Tires::Snow, -15, 5, 15, -1, false),
                RallyCountry::Uk => CarSetup::stock(Tires::DryMud, -25, 5, 20, -1, false),
                RallyCountry::Finland
                | RallyCountry::Greece
                | RallyCountry::Australia
                | RallyCountry::Kenya => CarSetup::stock(Tires::DryGravel, -25, 5, 20, -1, false),
            },
            Some("impreza") => match self.rally {
                RallyCountry::France | RallyCountry::Italy => {
                    CarSetup::stock(Tires::DryTarmac, -15, 10, 20, -1, true)
                }
                RallyCountry::Sweden => CarSetup::stock(Tires::Snow, -15, 5, 15, -1, false),
                RallyCountry::Uk => CarSetup::stock(Tires::DryMud, -15, 5, 15, -1, false),
                RallyCountry::Finland
                | RallyCountry::Greece
                | RallyCountry::Australia
                | RallyCountry::Kenya => CarSetup::stock(Tires::DryGravel, -15, 5, 15, -1, false),
            },
            Some("lancer") => match self.rally {
                RallyCountry::France | RallyCountry::Italy => {
                    CarSetup::stock(Tires::DryTarmac, -15, 10, 20, -1, true)
                }
                RallyCountry::Sweden => CarSetup::stock(Tires::Snow, -15, 5, 15, -1, false),
                RallyCountry::Uk => CarSetup::stock(Tires::DryMud, -15, 5, 15, -1, false),
                RallyCountry::Kenya => CarSetup::stock(Tires::DryGravel, -15, 3, 15, -1, false),
                RallyCountry::Finland | RallyCountry::Greece | RallyCountry::Australia => {
                    CarSetup::stock(Tires::DryGravel, -15, 5, 15, -1, false)
                }
            },
            Some("sierra") => match self.rally {
                RallyCountry::France | RallyCountry::Italy => {
                    CarSetup::stock(Tires::DryTarmac, -20, 10, 20, -1, true)
                }
                RallyCountry::Sweden => CarSetup::stock(Tires::Snow, -15, 4, 15, -1, false),
                RallyCountry::Uk => CarSetup::stock(Tires::DryMud, -20, 5, 15, -1, false),
                RallyCountry::Kenya => CarSetup::stock(Tires::DryGravel, -15, 3, 15, -1, false),
                RallyCountry::Finland | RallyCountry::Greece | RallyCountry::Australia => {
                    CarSetup::stock(Tires::DryGravel, -20, 5, 15, -1, false)
                }
            },
            Some("escort") => match self.rally {
                RallyCountry::France | RallyCountry::Italy => {
                    CarSetup::stock(Tires::DryTarmac, -20, 10, 20, -1, true)
                }
                RallyCountry::Sweden => CarSetup::stock(Tires::Snow, -15, 4, 15, -1, false),
                RallyCountry::Uk => CarSetup::stock(Tires::DryMud, -20, 5, 15, -1, false),
                RallyCountry::Kenya => CarSetup::stock(Tires::DryGravel, -15, 3, 15, -1, false),
                RallyCountry::Finland | RallyCountry::Greece | RallyCountry::Australia => {
                    CarSetup::stock(Tires::DryGravel, -20, 5, 15, -1, false)
                }
            },
            Some("focus") | Some("focus99") => match self.rally {
                RallyCountry::France | RallyCountry::Italy => {
                    CarSetup::stock(Tires::DryTarmac, -15, 10, 20, -1, true)
                }
                RallyCountry::Sweden => CarSetup::stock(Tires::Snow, -15, 5, 15, -1, false),
                RallyCountry::Uk => CarSetup::stock(Tires::DryMud, -15, 5, 15, -1, false),
                RallyCountry::Kenya => CarSetup::stock(Tires::DryGravel, -15, 3, 15, -1, false),
                RallyCountry::Finland | RallyCountry::Greece | RallyCountry::Australia => {
                    CarSetup::stock(Tires::DryGravel, -15, 5, 15, -1, false)
                }
            },
            Some("metro") => match self.rally {
                RallyCountry::France => CarSetup::stock(Tires::DryTarmac, -20, 10, 20, -1, true),
                RallyCountry::Italy => CarSetup::stock(Tires::DryTarmac, -20, 10, 20, -1, true),
                RallyCountry::Sweden => CarSetup::stock(Tires::Snow, -15, 4, 15, -1, false),
                RallyCountry::Uk => CarSetup::stock(Tires::DryMud, -20, 5, 15, -1, false),
                RallyCountry::Kenya => CarSetup::stock(Tires::DryGravel, -15, 3, 15, -1, false),
                RallyCountry::Finland | RallyCountry::Greece | RallyCountry::Australia => {
                    CarSetup::stock(Tires::DryGravel, -20, 5, 15, -1, false)
                }
            },
            Some("puma") => match self.rally {
                RallyCountry::France | RallyCountry::Italy => {
                    CarSetup::stock(Tires::DryTarmac, -20, 10, 20, -1, true)
                }
                RallyCountry::Sweden => CarSetup::stock(Tires::Snow, -15, 4, 15, -1, false),
                RallyCountry::Uk => CarSetup::stock(Tires::DryMud, -20, 5, 15, -1, false),
                RallyCountry::Kenya => CarSetup::stock(Tires::DryGravel, -15, 3, 15, -1, false),
                RallyCountry::Finland | RallyCountry::Greece | RallyCountry::Australia => {
                    CarSetup::stock(Tires::DryGravel, -20, 5, 15, -1, false)
                }
            },
            Some("mini") => match self.rally {
                RallyCountry::France | RallyCountry::Italy => {
                    CarSetup::stock(Tires::DryTarmac, -25, 5, 15, -1, false)
                }
                RallyCountry::Sweden => CarSetup::stock(Tires::Snow, -20, 10, 15, -1, false),
                RallyCountry::Uk => CarSetup::stock(Tires::DryMud, -20, 10, 15, -1, false),
                RallyCountry::Finland
                | RallyCountry::Greece
                | RallyCountry::Australia
                | RallyCountry::Kenya => CarSetup::stock(Tires::DryGravel, -20, 10, 15, -1, false),
            },
            Some(_) => CarSetup::with_tires(tires),
        }
    }

    pub fn name(self) -> String {
        format!("{} {}", self.rally.display_name(), self.number)
    }
}

#[derive(Debug, serde::Deserialize)]
struct StageSurfacesFile {
    countries: BTreeMap<String, CountrySurfaces>,
}

#[derive(Debug, serde::Deserialize)]
struct CountrySurfaces {
    #[serde(default)]
    default: BTreeMap<String, String>,
    #[serde(default)]
    stages: BTreeMap<String, BTreeMap<String, String>>,
}

const EMBEDDED_STAGE_SURFACES_JSON: &str = include_str!("../../data/stage_surfaces.json");

fn stage_surfaces_table() -> &'static StageSurfacesFile {
    static TABLE: OnceLock<StageSurfacesFile> = OnceLock::new();
    TABLE.get_or_init(|| {
        serde_json::from_str(EMBEDDED_STAGE_SURFACES_JSON)
            .expect("embedded data/stage_surfaces.json must be valid JSON")
    })
}

fn surface_remaps_for(stage: Stage) -> Vec<(u16, u16)> {
    let table = stage_surfaces_table();
    let Some(country) = table.countries.get(stage.rally.code()) else {
        return Vec::new();
    };
    let mut merged: BTreeMap<u16, u16> = BTreeMap::new();
    for (orig, target_name) in &country.default {
        if let (Ok(orig_id), Some(target_id)) = (
            orig.parse::<u16>(),
            terrain::SurfaceKind::id_from_name(target_name),
        ) {
            merged.insert(orig_id, target_id);
        }
    }
    let stage_key = stage.number.to_string();
    if let Some(overrides) = country.stages.get(&stage_key) {
        for (orig, target_name) in overrides {
            if let (Ok(orig_id), Some(target_id)) = (
                orig.parse::<u16>(),
                terrain::SurfaceKind::id_from_name(target_name),
            ) {
                merged.insert(orig_id, target_id);
            }
        }
    }
    merged.into_iter().collect()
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
        Self::load_installed(game, timed, Stage::FINLAND)
    }

    pub(crate) fn load_installed(game: &Path, timed: bool, selected: Stage) -> Result<Self> {
        let country = selected.rally.folder();
        let prefix = selected.rally.code();
        let number = selected.number;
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
        let mut collision = collision_mesh(entry("hpc")?)?;
        // Keep PC identifiers scoped to the stage that supplied them.
        for (original, surface) in surface_remaps_for(selected) {
            if let Some(faces) = collision.surfaces.remove(&original) {
                collision.surfaces.entry(surface).or_default().extend(faces);
            }
        }
        let mut terrain = Terrain::new(collision);
        let (mut stage, mut obstacles) =
            StageModel::load_with_terrain(&entries, &archive(&textures)?, Some(&terrain))?;
        let unknown_surfaces = terrain.unknown_surface_ids();
        if !unknown_surfaces.is_empty() && std::env::var_os("CMR2_VERBOSE").is_some() {
            eprintln!(
                "Spéciale PC {} : identifiants de surface HPC non mappés : {:?}",
                selected.name(),
                unknown_surfaces
            );
        }
        terrain.set_road_cables(std::mem::take(&mut stage.road_cables));
        let uncovered = stage.add_uncovered_terrain_slopes(&terrain, &mut obstacles)?;
        if std::env::var_os("CMR2_VERBOSE").is_some() {
            eprintln!("Spéciale PC : {uncovered} faces de talus hors HPC ajoutées aux obstacles");
        }
        let uncovered_ground = stage.add_uncovered_drivable_ground(&mut terrain);
        if std::env::var_os("CMR2_VERBOSE").is_some() {
            eprintln!("Spéciale PC : {uncovered_ground} faces de sol plat hors HPC ajoutées au terrain");
        }
        let (mut position, mut heading) = start_pose(entry("bsp")?)?;
        let cat_bytes = entry("cat")?;
        let mut ground = match terrain.ground(position.xz(), position.y) {
            Some(g) => g,
            None => {
                // Some PC archives (e.g. swe06.bsp) store an identity matrix at (0, 0, 0);
                // fall back to the first CAT route pose when no HPC ground exists at BSP.
                let (lane_xz, lane_heading) = route::first_lane_pose(cat_bytes)?;
                let lane_ground = terrain
                    .ground(lane_xz, 0.0)
                    .ok_or_else(|| format!("Sol absent au départ de {}", selected.name()))?;
                position = vec3(lane_xz.x, lane_ground.height, lane_xz.y);
                heading = lane_heading;
                lane_ground
            }
        };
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
            stage_label: selected.name(),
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
            if self.sdk_asphalt
                && matches!(
                    id,
                    None | Some(DEFAULT_CAR)
                        | Some("205")
                        | Some("stratos")
                        | Some("impreza")
                        | Some("focus")
                        | Some("focus99")
                        | Some("lancer")
                        | Some("metro")
                        | Some("puma")
                        | Some("sierra")
                        | Some("escort")
                )
            {
                Stage::FRANCE
            } else {
                Stage::FINLAND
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
        terrain.init_ground_colors(&stage.ground)?;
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
            package.vehicle.steering_wheel_max_deg,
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
        overlay.stage_label = stage.name();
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
        frame_log::launch_failure(id, &stage.name(), timed, error.as_ref());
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
        Some(car) => Ok(stage.default_car_setup(
            id,
            vehicle::read_manifest(&vehicle::directory(game, car)?)?.tires,
        )),
    }
}

pub(crate) fn check_car(game: &Path, id: &str) -> Result<()> {
    let package = vehicle::Package::load(game, id)?;
    package.validate_assets(game)?;
    println!("{} ({id}) : dossier SDK valide", package.vehicle.name);
    Ok(())
}

#[cfg(test)]
mod stage_tests {
    use super::*;

    #[test]
    fn stage_serde_round_trip() {
        for (key, expected) in [
            ("finland", Stage::FINLAND),
            ("finland10", Stage::new(RallyCountry::Finland, 10)),
            ("greece11", Stage::new(RallyCountry::Greece, 11)),
            ("france", Stage::FRANCE),
            ("france2", Stage::new(RallyCountry::France, 2)),
            ("uk", Stage::UK),
        ] {
            let parsed: Stage = serde_json::from_str(&format!("\"{key}\""))
                .unwrap_or_else(|e| panic!("failed to parse {key}: {e}"));
            assert_eq!(parsed, expected);
            let encoded = serde_json::to_string(&parsed).unwrap();
            assert_eq!(encoded, format!("\"{key}\""));
        }
        assert!(serde_json::from_str::<Stage>("\"finland0\"").is_err());
        assert!(serde_json::from_str::<Stage>("\"finland11\"").is_err());
        assert!(serde_json::from_str::<Stage>("\"unknown\"").is_err());
    }

    #[test]
    fn stage_cli_ids_resolve_supported_stages() {
        assert_eq!(Stage::from_cli_id("finland-1"), Some(Stage::FINLAND));
        assert_eq!(
            Stage::from_cli_id("finland-10"),
            Some(Stage::new(RallyCountry::Finland, 10))
        );
        assert_eq!(Stage::from_cli_id("greece-1"), Some(Stage::GREECE));
        assert_eq!(
            Stage::from_cli_id("greece-11"),
            Some(Stage::new(RallyCountry::Greece, 11))
        );
        assert_eq!(Stage::from_cli_id("france-1"), Some(Stage::FRANCE));
        assert_eq!(
            Stage::from_cli_id("france-2"),
            Some(Stage::new(RallyCountry::France, 2))
        );
        assert_eq!(
            Stage::from_cli_id("france-10"),
            Some(Stage::new(RallyCountry::France, 10))
        );
        assert_eq!(Stage::from_cli_id("france-11"), None);
        assert_eq!(Stage::from_cli_id("sweden-1"), Some(Stage::SWEDEN));
        assert_eq!(
            Stage::from_cli_id("sweden-2"),
            Some(Stage::new(RallyCountry::Sweden, 2))
        );
        assert_eq!(
            Stage::from_cli_id("sweden-11"),
            Some(Stage::new(RallyCountry::Sweden, 11))
        );
        assert_eq!(Stage::from_cli_id("sweden-12"), None);
        assert_eq!(Stage::from_cli_id("australia-1"), Some(Stage::AUSTRALIA));
        assert_eq!(
            Stage::from_cli_id("australia-2"),
            Some(Stage::new(RallyCountry::Australia, 2))
        );
        assert_eq!(
            Stage::from_cli_id("australia-10"),
            Some(Stage::new(RallyCountry::Australia, 10))
        );
        assert_eq!(Stage::from_cli_id("australia-11"), None);
        assert_eq!(Stage::from_cli_id("kenya-1"), Some(Stage::KENYA));
        assert_eq!(
            Stage::from_cli_id("kenya-2"),
            Some(Stage::new(RallyCountry::Kenya, 2))
        );
        assert_eq!(
            Stage::from_cli_id("kenya-11"),
            Some(Stage::new(RallyCountry::Kenya, 11))
        );
        assert_eq!(Stage::from_cli_id("kenya-12"), None);
        assert_eq!(Stage::from_cli_id("uk-1"), Some(Stage::UK));
        assert_eq!(
            Stage::from_cli_id("uk-2"),
            Some(Stage::new(RallyCountry::Uk, 2))
        );
        assert_eq!(
            Stage::from_cli_id("uk-11"),
            Some(Stage::new(RallyCountry::Uk, 11))
        );
        assert_eq!(Stage::from_cli_id("uk-12"), None);
        assert_eq!(Stage::from_cli_id("italy-1"), Some(Stage::ITALY));
        assert_eq!(
            Stage::from_cli_id("italy-2"),
            Some(Stage::new(RallyCountry::Italy, 2))
        );
        assert_eq!(
            Stage::from_cli_id("italy-10"),
            Some(Stage::new(RallyCountry::Italy, 10))
        );
        assert_eq!(Stage::from_cli_id("italy-11"), None);
        assert_eq!(Stage::from_cli_id("uk-1"), Some(Stage::UK));
        assert_eq!(Stage::from_cli_id("unknown"), None);
    }

    #[test]
    fn stage_surfaces_json_is_valid() {
        let table = stage_surfaces_table();
        for rally in RallyCountry::ALL {
            let country = table
                .countries
                .get(rally.code())
                .unwrap_or_else(|| panic!("missing country {} in stage_surfaces.json", rally.code()));
            for (orig, target) in &country.default {
                orig.parse::<u16>()
                    .unwrap_or_else(|_| panic!("invalid surface id {orig:?} in {}", rally.code()));
                assert!(
                    terrain::SurfaceKind::id_from_name(target).is_some(),
                    "unknown target surface {target:?} in {}",
                    rally.code()
                );
            }
            for (stage_num, overrides) in &country.stages {
                let n: u8 = stage_num
                    .parse()
                    .unwrap_or_else(|_| panic!("invalid stage number {stage_num:?} in {}", rally.code()));
                assert!(n >= 1 && n <= rally.stage_count());
                for (orig, target) in overrides {
                    orig.parse::<u16>().unwrap_or_else(|_| {
                        panic!("invalid surface id {orig:?} in {} stage {n}", rally.code())
                    });
                    assert!(
                        terrain::SurfaceKind::id_from_name(target).is_some(),
                        "unknown target surface {target:?} in {} stage {n}",
                        rally.code()
                    );
                }
            }
        }
        assert_eq!(surface_remaps_for(Stage::FINLAND).len(), 0);
        assert_eq!(surface_remaps_for(Stage::new(RallyCountry::Finland, 2)).len(), 6);
        assert_eq!(surface_remaps_for(Stage::GREECE).len(), 23);
        assert_eq!(surface_remaps_for(Stage::FRANCE).len(), 10);
        assert!(surface_remaps_for(Stage::FRANCE).contains(&(0, terrain::ASPHALT)));
        assert_eq!(surface_remaps_for(Stage::SWEDEN).len(), 9);
        assert_eq!(surface_remaps_for(Stage::AUSTRALIA).len(), 19);
        assert_eq!(surface_remaps_for(Stage::KENYA).len(), 26);
        assert_eq!(surface_remaps_for(Stage::ITALY).len(), 8);
        assert_eq!(surface_remaps_for(Stage::UK).len(), 18);
    }
}

