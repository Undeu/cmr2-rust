use std::{collections::BTreeMap, fs, io, path::PathBuf};

use crate::gfx::KeyCode;
use serde::{Deserialize, Serialize};

use super::assets::Strings;
use crate::drive::{Adjustment, CarSetup, Stage as DriveStage};

pub const COUNTRIES: [(&str, usize); 8] = [
    ("fin", 10),
    ("gre", 11),
    ("fra", 10),
    ("swe", 11),
    ("aus", 10),
    ("ken", 11),
    ("ita", 10),
    ("uk", 11),
];

pub const CARS: [(&str, &str, &[usize]); 15] = [
    ("f2000", "01", &[0x98, 0x9a, 0x9b]),
    ("f99", "01", &[0x99]),
    ("lncer", "01", &[0x9c, 0x9d, 0x9e, 0x9f]),
    ("crlla", "01", &[0xa0]),
    ("sub", "01", &[0xa1]),
    ("206", "01", &[0xa2]),
    ("crdba", "01", &[0xa3]),
    ("delta", "01", &[0xa4, 0xa5, 0xa6]),
    ("serra", "01", &[0xa7]),
    ("mini", "01", &[0xa8]),
    ("6r4", "01", &[0xa9]),
    ("strts", "01", &[0xaa]),
    ("205", "01", &[0xab]),
    ("puma", "01", &[0xac]),
    ("escort", "01", &[0xad]),
];

pub const PARTS: [&str; 12] = [
    "tyres", "gear", "turbo", "susp", "differ", "brakes", "body", "steer", "elec", "exhaust",
    "drive", "axles",
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Page {
    Language,
    Main,
    Pilots,
    Profile,
    Name,
    ProfileDelete,
    Rally,
    NewChampionship,
    Load,
    Difficulty,
    Players,
    Class,
    Cars,
    Transmission,
    Livery,
    Country,
    Stage,
    Weather,
    Parts,
    Setup,
    ServiceSave,
    ServiceStart,
    ServiceExit,
    Sdk,
    SdkCar,
    Arcade,
    Network,
    NetworkBrowser,
    NetworkHost,
    Options,
    Graphics,
    GraphicsAdvanced,
    Hdr,
    GraphicsDetail,
    Sound,
    Controls,
    GamepadControls,
    Records,
    RecordTable,
    Credits,
    Quit,
}

impl Page {
    pub fn title(self) -> usize {
        match self {
            Self::Language => 0x01,
            Self::Main => 0,
            Self::Pilots => 0x0b,
            Self::Profile => 0x21,
            Self::Name => 0x17b,
            Self::ProfileDelete => 0x89,
            Self::Rally => 0xd9,
            Self::NewChampionship => 0xda,
            Self::Load => 0x8a,
            Self::Difficulty => 0x1d,
            Self::Players => 0x1c,
            Self::Class => 0x26,
            Self::Cars => 0x33,
            Self::Transmission => 0x97,
            Self::Livery => 0xc4,
            Self::Country => 0x24,
            Self::Stage => 0x25,
            Self::Weather => 0x155,
            Self::Parts => 0x1ee,
            Self::Setup => 0x1a7,
            Self::ServiceSave => 0x8a,
            Self::ServiceStart => 0x03f,
            Self::ServiceExit => 0x88,
            Self::Sdk | Self::SdkCar => 0x33,
            Self::Arcade => 0x94,
            Self::Network => 0x12,
            Self::NetworkBrowser => 0x1ec,
            Self::NetworkHost => 0x1d8,
            Self::Options => 0x13,
            Self::Graphics => 0x14,
            Self::GraphicsAdvanced => 0x8e,
            Self::Hdr => 0x8e,
            Self::GraphicsDetail => 0x1b4,
            Self::Sound => 0x15,
            Self::Controls => 0x18,
            Self::GamepadControls => 0x18,
            Self::Records => 0x16,
            Self::RecordTable => 0x82,
            Self::Credits => 0x34,
            Self::Quit => 0x03,
        }
    }

    pub fn title_text<'a>(self, labels: &'a [String]) -> &'a str {
        match self {
            Self::Hdr => "HDR",
            Self::GamepadControls => "MANETTE / VOLANT",
            _ => &labels[self.title()],
        }
    }

    pub fn horizontal(self) -> bool {
        matches!(
            self,
            Self::Language
                | Self::Main
                | Self::Players
                | Self::Country
                | Self::Stage
                | Self::Cars
                | Self::Transmission
                | Self::Livery
                | Self::Credits
                | Self::Records
        )
    }

    pub fn initial(self) -> usize {
        match self {
            Self::Language | Self::Main | Self::ServiceExit => 1,
            Self::Cars => 5,
            _ => 0,
        }
    }
}

#[derive(Clone, Copy)]
pub enum Action {
    Open(Page),
    Back,
    Exit,
    Language(usize),
    Profile(usize),
    SaveName,
    DeleteProfile,
    Mode(usize, Page),
    Players(usize),
    Class(usize),
    RandomStage,
    Car(usize),
    Livery(usize),
    Country(usize),
    Stage(usize),
    RecordTable(usize),
    PlayVideo,
    Drive,
    SaveService,
    LoadService,
    LoadChampionship,
    Change(Setting, usize),
    ChangeSetup(Adjustment),
    ToggleRepair(usize),
    SdkCar(usize),
    Bind(usize),
    BindPad(usize),
}

pub struct Row {
    pub label: String,
    pub value: Option<String>,
    pub action: Option<Action>,
}

impl Row {
    pub(super) fn new(label: impl Into<String>, action: Option<Action>) -> Self {
        Self {
            label: label.into(),
            value: None,
            action,
        }
    }
}

#[derive(Clone, Copy)]
pub enum Setting {
    Music,
    Effects,
    Copilot,
    Binaural,
    Fullscreen,
    AspectRatio,
    Resolution,
    Units,
    Dash,
    View,
    HdrMode,
    HdrPeak,
    HdrPaperWhite,
    HdrUiNits,
    RtReflections,
    LensEffects,
    CockpitFov,
    CockpitHeadMotion,
    Rumble,
    FfbGain,
    TimeOfDay,
    Weather,
    Transmission,
    Difficulty,
}

pub struct AspectRatio {
    pub label: &'static str,
    pub resolutions: &'static [(u32, u32)],
}

pub const ASPECT_RATIOS: [AspectRatio; 5] = [
    AspectRatio {
        label: "4:3",
        resolutions: &[
            (640, 480),
            (800, 600),
            (1024, 768),
            (1280, 960),
            (1600, 1200),
            (1920, 1440),
        ],
    },
    AspectRatio {
        label: "16:10",
        resolutions: &[
            (1280, 800),
            (1440, 900),
            (1680, 1050),
            (1920, 1200),
            (2560, 1600),
        ],
    },
    AspectRatio {
        label: "16:9",
        resolutions: &[
            (1280, 720),
            (1600, 900),
            (1920, 1080),
            (2560, 1440),
            (3840, 2160),
        ],
    },
    AspectRatio {
        label: "21:9",
        resolutions: &[
            (2560, 1080),
            (3440, 1440),
            (3840, 1600),
            (5120, 2160),
        ],
    },
    AspectRatio {
        label: "32:9",
        resolutions: &[(3840, 1080), (5120, 1440), (7680, 2160)],
    },
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ViewDistance {
    Meters(f32),
    Infinite,
}

pub const VIEW_DISTANCES: [ViewDistance; 6] = [
    ViewDistance::Meters(145.0),
    ViewDistance::Meters(210.0),
    ViewDistance::Meters(280.0),
    ViewDistance::Meters(450.0),
    ViewDistance::Meters(750.0),
    ViewDistance::Infinite,
];

impl ViewDistance {
    pub fn label(self) -> String {
        match self {
            Self::Meters(distance) => format!("{} m", distance.round() as u32),
            Self::Infinite => "∞".to_owned(),
        }
    }

    pub fn camera_z_far(self) -> f32 {
        match self {
            Self::Meters(distance) => distance * 1.02,
            Self::Infinite => 5000.0,
        }
    }

    pub fn fog_range(self) -> [f32; 2] {
        match self {
            Self::Meters(distance) => [(distance * 0.28).clamp(35.0, 180.0), distance],
            Self::Infinite => [0.0, 0.0],
        }
    }

    pub fn scenery_distance(self) -> Option<f32> {
        match self {
            Self::Meters(distance) => Some(distance * 1.02),
            Self::Infinite => None,
        }
    }

    pub fn mirror_z_far(self) -> f32 {
        match self {
            Self::Meters(distance) => distance.clamp(60.0, 350.0),
            Self::Infinite => 350.0,
        }
    }

    pub fn mirror_fog_range(self) -> [f32; 2] {
        match self {
            Self::Meters(distance) => {
                let far = distance.clamp(60.0, 350.0);
                [(far * 0.28).clamp(25.0, 140.0), far]
            }
            Self::Infinite => [220.0, 350.0],
        }
    }

    pub fn marks_distance(self) -> f32 {
        match self {
            Self::Meters(distance) => (distance * 0.55).clamp(75.0, 220.0),
            Self::Infinite => 300.0,
        }
    }

    pub fn particles_distance(self) -> f32 {
        match self {
            Self::Meters(distance) => distance.clamp(100.0, 260.0),
            Self::Infinite => 350.0,
        }
    }
}

fn aspect_ratio_label(language: usize) -> &'static str {
    [
        "Aspect Ratio",
        "Ratio",
        "Proporción",
        "Proporzioni",
        "Seitenverhältnis",
    ][language.min(4)]
}

pub const HDR_PEAK_NITS: [Option<u32>; 8] = [
    None,
    Some(300),
    Some(400),
    Some(450),
    Some(500),
    Some(600),
    Some(800),
    Some(1000),
];

pub const HDR_SCENE_WHITE_NITS: [Option<u32>; 9] = [
    None,
    Some(100),
    Some(120),
    Some(150),
    Some(180),
    Some(200),
    Some(220),
    Some(250),
    Some(300),
];

pub const HDR_UI_WHITE_NITS: [Option<u32>; 9] = [
    None,
    Some(80),
    Some(100),
    Some(120),
    Some(150),
    Some(180),
    Some(200),
    Some(250),
    Some(300),
];

fn hdr_peak_label(language: usize) -> &'static str {
    [
        "Peak Brightness",
        "Luminosité max",
        "Brillo máximo",
        "Luminosità max",
        "Spitzenhelligkeit",
    ][language.min(4)]
}

fn hdr_scene_white_label(language: usize) -> &'static str {
    [
        "HDR White",
        "Blancs HDR",
        "Blanco HDR",
        "Bianco HDR",
        "HDR-Weiß",
    ][language.min(4)]
}

fn hdr_ui_white_label(language: usize) -> &'static str {
    [
        "UI Brightness",
        "Luminosité UI",
        "Brillo interfaz",
        "Luminosità UI",
        "UI-Helligkeit",
    ][language.min(4)]
}

fn hdr_nits_label(value: Option<u32>) -> String {
    match value {
        None => "Auto".to_owned(),
        Some(nits) => format!("{nits} nits"),
    }
}
pub const BIND_LABELS: [usize; 10] = [0x6b, 0x6c, 0x6d, 0x6e, 0x6f, 0x72, 0x74, 0x73, 0x70, 0x71];
pub const DEFAULT_KEYS: [KeyCode; 10] = [
    KeyCode::Left,
    KeyCode::Right,
    KeyCode::Up,
    KeyCode::Down,
    KeyCode::Space,
    KeyCode::C,
    KeyCode::Escape,
    KeyCode::V,
    KeyCode::A,
    KeyCode::Z,
];

fn default_true() -> bool {
    true
}

fn is_default_car_setup(setup: &CarSetup) -> bool {
    *setup == CarSetup::default()
}

pub const COCKPIT_FOV_DEGREES: [u32; 7] = [52, 56, 60, 64, 68, 72, 76];
pub const COCKPIT_HEAD_MOTION_LEVELS: [u32; 3] = [0, 50, 100];
pub const RUMBLE_LEVELS: [u32; 3] = [0, 50, 100];
pub const FFB_GAIN_LEVELS: [u32; 5] = [0, 25, 50, 75, 100];

pub const PAD_BIND_COUNT: usize = 7;
pub const DEFAULT_PAD_BUTTONS: [crate::gamepad::Button; PAD_BIND_COUNT] = [
    crate::gamepad::Button::West,          // 0: Handbrake
    crate::gamepad::Button::Back,          // 1: Camera
    crate::gamepad::Button::RightStick,    // 2: Rear view
    crate::gamepad::Button::RightShoulder, // 3: Shift up
    crate::gamepad::Button::LeftShoulder,  // 4: Shift down
    crate::gamepad::Button::Start,         // 5: Pause
    crate::gamepad::Button::North,         // 6: Restart
];
const PAD_BIND_LABELS_FR: [&str; PAD_BIND_COUNT] = [
    "Frein à main",
    "Caméra",
    "Rétroviseur",
    "Vitesse +",
    "Vitesse -",
    "Pause",
    "Recommencer",
];
const PAD_BIND_LABELS_EN: [&str; PAD_BIND_COUNT] = [
    "Handbrake",
    "Camera",
    "Rear View",
    "Shift Up",
    "Shift Down",
    "Pause",
    "Restart",
];

fn default_cockpit_fov() -> usize {
    3
}

fn default_cockpit_head_motion() -> usize {
    2
}

fn default_rumble() -> usize {
    2
}

mod setups_serde {
    use std::collections::BTreeMap;

    use serde::{Deserialize, Deserializer, Serialize, Serializer};

    use crate::drive::{CarSetup, Stage as DriveStage};

    pub fn serialize<S>(
        map: &BTreeMap<(String, DriveStage), CarSetup>,
        serializer: S,
    ) -> Result<S::Ok, S::Error>
    where
        S: Serializer,
    {
        let mut string_map = BTreeMap::new();
        for ((car, stage), setup) in map {
            let stage_json = serde_json::to_string(stage).map_err(serde::ser::Error::custom)?;
            let stage_key = stage_json.trim_matches('"');
            string_map.insert(format!("{car}::{stage_key}"), *setup);
        }
        string_map.serialize(serializer)
    }

    pub fn deserialize<'de, D>(
        deserializer: D,
    ) -> Result<BTreeMap<(String, DriveStage), CarSetup>, D::Error>
    where
        D: Deserializer<'de>,
    {
        let string_map = BTreeMap::<String, CarSetup>::deserialize(deserializer)?;
        let mut out = BTreeMap::new();
        for (key, setup) in string_map {
            if let Some((car, stage_key)) = key.split_once("::") {
                let stage_json = format!("\"{stage_key}\"");
                if let Ok(stage) = serde_json::from_str::<DriveStage>(&stage_json) {
                    out.insert((car.to_owned(), stage), setup);
                }
            }
        }
        Ok(out)
    }
}

/// WRC 2000 8-country championship order mapped to `COUNTRIES` indices:
/// Sweden (3), Kenya (5), Greece (1), Finland (0), Australia (4), France (2), Italy (6), UK (7).
pub const CHAMPIONSHIP_COUNTRIES: [usize; 8] = [3, 5, 1, 0, 4, 2, 6, 7];

/// FIA WRC 2000 points awarded to top 6 finishers per rally.
pub const WRC_POINTS: [u32; 6] = [10, 6, 4, 3, 2, 1];

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
pub struct ChampionshipStanding {
    pub driver: String,
    pub car: String,
    pub points: u32,
    pub is_player: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ChampionshipSave {
    pub rally: Selection,
    pub round: usize,
    pub setup: CarSetup,
    #[serde(default)]
    pub rally_stage_times: Vec<(DriveStage, f32)>,
    #[serde(default)]
    pub standings: Vec<ChampionshipStanding>,
    #[serde(default)]
    pub finished: bool,
}

impl ChampionshipSave {
    pub fn new(rally: Selection, setup: CarSetup, pilot: &str, car_label: &str) -> Self {
        let mut rally = rally;
        rally.mode = 0x0c;
        rally.country = CHAMPIONSHIP_COUNTRIES[0];
        rally.stage = 0;
        let standings = vec![ChampionshipStanding {
            driver: pilot.to_owned(),
            car: car_label.to_owned(),
            points: 0,
            is_player: true,
        }];
        Self {
            rally,
            round: 0,
            setup,
            rally_stage_times: Vec::new(),
            standings,
            finished: false,
        }
    }

    pub fn award_rally_points(&mut self, classification: &[(String, String, bool)]) {
        for (pos, (driver, car, is_player)) in classification.iter().enumerate() {
            let pts = WRC_POINTS.get(pos).copied().unwrap_or(0);
            if let Some(entry) = self
                .standings
                .iter_mut()
                .find(|s| s.is_player == *is_player && (*is_player || s.driver == *driver))
            {
                entry.points += pts;
            } else {
                self.standings.push(ChampionshipStanding {
                    driver: driver.clone(),
                    car: car.clone(),
                    points: pts,
                    is_player: *is_player,
                });
            }
        }
        self.standings
            .sort_by(|a, b| b.points.cmp(&a.points).then_with(|| a.driver.cmp(&b.driver)));
    }

    pub fn advance_round(&mut self) -> bool {
        self.rally_stage_times.clear();
        if self.round + 1 < CHAMPIONSHIP_COUNTRIES.len() {
            self.round += 1;
            self.rally.country = CHAMPIONSHIP_COUNTRIES[self.round];
            self.rally.stage = 0;
            true
        } else {
            self.finished = true;
            false
        }
    }
}

#[derive(Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    pub language: usize,
    pub fullscreen: bool,
    #[serde(default)]
    pub aspect_ratio: usize,
    pub resolution: usize,
    pub miles: bool,
    pub dash: usize,
    pub view: usize,
    #[serde(default)]
    pub hdr_mode: usize,
    #[serde(default)]
    pub hdr_peak: usize,
    #[serde(default)]
    pub hdr_paper_white: usize,
    #[serde(default)]
    pub hdr_ui_nits: usize,
    #[serde(default = "default_true")]
    pub rt_reflections: bool,
    #[serde(default = "default_true")]
    pub lens_effects: bool,
    #[serde(default = "default_cockpit_fov")]
    pub cockpit_fov: usize,
    #[serde(default = "default_cockpit_head_motion")]
    pub cockpit_head_motion: usize,
    #[serde(default)]
    pub time_of_day: usize,
    pub music: usize,
    pub effects: usize,
    pub copilot: usize,
    #[serde(default)]
    pub binaural: bool,
    pub profiles: Vec<String>,
    pub active: Option<usize>,
    pub bindings: Vec<Option<String>>,
    #[serde(default = "default_rumble")]
    pub rumble: usize,
    #[serde(default)]
    pub pad_bindings: Vec<Option<String>>,
    #[serde(default)]
    pub wheel: crate::gamepad::WheelConfig,
    pub best: Vec<Record>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty", with = "setups_serde")]
    pub setups: BTreeMap<(String, DriveStage), CarSetup>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub service_save: Option<ServiceSave>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub championship_save: Option<ChampionshipSave>,
    #[serde(default, skip_serializing_if = "is_default_car_setup")]
    pub car_setup: CarSetup,
    #[serde(default, skip_serializing)]
    france_206_setup: Option<CarSetup>,
    #[serde(default, skip_serializing)]
    sweden_206_setup: Option<CarSetup>,
    #[serde(default, skip_serializing)]
    rally_206_setups: BTreeMap<DriveStage, CarSetup>,
    #[serde(default, skip_serializing)]
    sdk_setups: BTreeMap<String, CarSetup>,
    #[serde(default, skip_serializing)]
    stratos_setups: BTreeMap<DriveStage, CarSetup>,
}

#[derive(Serialize, Deserialize, Clone)]
pub struct Record {
    pub name: String,
    pub mode: usize,
    pub time: f32,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub splits: Vec<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub car: Option<String>,
    #[serde(default, skip_serializing_if = "DriveStage::is_finland")]
    pub stage: DriveStage,
    // Revision 0 France records belong to the old procedural SDK example.
    #[serde(default)]
    pub course_revision: u8,
}

impl Record {
    pub fn matches(&self, mode: usize, car: Option<&str>, stage: DriveStage) -> bool {
        self.mode == mode
            && self.car.as_deref() == car
            && self.stage == stage
            && self.course_revision == u8::from(stage == DriveStage::France)
    }
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            language: 1,
            fullscreen: false,
            aspect_ratio: 2,
            resolution: 0,
            miles: false,
            dash: 0,
            view: VIEW_DISTANCES.len() - 1,
            hdr_mode: 0,
            hdr_peak: 0,
            hdr_paper_white: 0,
            hdr_ui_nits: 0,
            rt_reflections: true,
            lens_effects: true,
            cockpit_fov: default_cockpit_fov(),
            cockpit_head_motion: default_cockpit_head_motion(),
            time_of_day: 0,
            music: 7,
            effects: 8,
            copilot: 8,
            binaural: false,
            profiles: Vec::new(),
            active: None,
            bindings: vec![None; DEFAULT_KEYS.len()],
            rumble: default_rumble(),
            pad_bindings: vec![None; PAD_BIND_COUNT],
            wheel: crate::gamepad::WheelConfig::default(),
            best: Vec::new(),
            setups: BTreeMap::new(),
            service_save: None,
            championship_save: None,
            car_setup: CarSetup::default(),
            france_206_setup: None,
            sweden_206_setup: None,
            rally_206_setups: BTreeMap::new(),
            sdk_setups: BTreeMap::new(),
            stratos_setups: BTreeMap::new(),
        }
    }
}

impl Settings {
    pub fn resolutions(&self) -> &'static [(u32, u32)] {
        ASPECT_RATIOS[self.aspect_ratio.min(ASPECT_RATIOS.len() - 1)].resolutions
    }

    pub fn resolution_size(&self) -> (u32, u32) {
        let list = self.resolutions();
        list[self.resolution.min(list.len() - 1)]
    }

    pub fn set_aspect_ratio(&mut self, next_ratio: usize) {
        let (prev_w, prev_h) = self.resolution_size();
        self.aspect_ratio = next_ratio.min(ASPECT_RATIOS.len() - 1);
        let list = self.resolutions();
        self.resolution = list
            .iter()
            .enumerate()
            .min_by_key(|&(_, &(w, h))| (h.abs_diff(prev_h), w.abs_diff(prev_w)))
            .map_or(0, |(index, _)| index);
    }

    pub fn view_distance(&self) -> ViewDistance {
        VIEW_DISTANCES[self.view.min(VIEW_DISTANCES.len() - 1)]
    }

    pub fn time_of_day(&self) -> crate::drive::atmosphere::TimeOfDay {
        crate::drive::atmosphere::TimeOfDay::from_index(self.time_of_day)
    }

    pub fn cockpit_fov_degrees(&self) -> u32 {
        COCKPIT_FOV_DEGREES[self.cockpit_fov.min(COCKPIT_FOV_DEGREES.len() - 1)]
    }

    pub fn cockpit_fov_rad(&self) -> f32 {
        (self.cockpit_fov_degrees() as f32).to_radians()
    }

    pub fn cockpit_head_motion_percent(&self) -> u32 {
        COCKPIT_HEAD_MOTION_LEVELS
            [self.cockpit_head_motion.min(COCKPIT_HEAD_MOTION_LEVELS.len() - 1)]
    }

    pub fn cockpit_head_motion_scale(&self) -> f32 {
        self.cockpit_head_motion_percent() as f32 / 100.0
    }

    pub fn rumble_percent(&self) -> u32 {
        RUMBLE_LEVELS[self.rumble.min(RUMBLE_LEVELS.len() - 1)]
    }

    pub fn rumble_scale(&self) -> f32 {
        self.rumble_percent() as f32 / 100.0
    }

    pub fn ffb_gain_percent(&self) -> u32 {
        (self.wheel.ffb_gain.clamp(0.0, 1.0) * 100.0).round() as u32
    }

    pub fn pad_buttons(&self) -> [crate::gamepad::Button; PAD_BIND_COUNT] {
        std::array::from_fn(|index| {
            self.pad_bindings
                .get(index)
                .and_then(|name| name.as_deref())
                .and_then(crate::gamepad::button_from_name)
                .unwrap_or(DEFAULT_PAD_BUTTONS[index])
        })
    }

    pub fn hdr_config(&self) -> crate::gfx::HdrConfig {
        crate::gfx::HdrConfig {
            mode: if self.hdr_mode == 0 {
                crate::gfx::HdrMode::Auto
            } else {
                crate::gfx::HdrMode::Off
            },
            peak_nits: HDR_PEAK_NITS[self.hdr_peak.min(HDR_PEAK_NITS.len() - 1)]
                .map(|n| n as f32),
            scene_paper_white_nits: HDR_SCENE_WHITE_NITS
                [self.hdr_paper_white.min(HDR_SCENE_WHITE_NITS.len() - 1)]
            .map(|n| n as f32),
            ui_paper_white_nits: HDR_UI_WHITE_NITS
                [self.hdr_ui_nits.min(HDR_UI_WHITE_NITS.len() - 1)]
            .map(|n| n as f32),
        }
    }

    pub fn migrate_legacy_setups(&mut self) {
        let default_car = crate::drive::DEFAULT_CAR.to_owned();
        if let Some(setup) = self.france_206_setup.take() {
            self.setups
                .entry((default_car.clone(), DriveStage::France))
                .or_insert(setup);
        }
        if let Some(setup) = self.sweden_206_setup.take() {
            self.setups
                .entry((default_car.clone(), DriveStage::Sweden))
                .or_insert(setup);
        }
        if self.car_setup != CarSetup::default() {
            self.setups
                .entry((default_car.clone(), DriveStage::Finland))
                .or_insert(self.car_setup);
        }
        for (stage, setup) in std::mem::take(&mut self.rally_206_setups) {
            self.setups
                .entry((default_car.clone(), stage))
                .or_insert(setup);
        }
        for (stage, setup) in std::mem::take(&mut self.stratos_setups) {
            self.setups
                .entry(("stratos".to_owned(), stage))
                .or_insert(setup);
        }
        for (id, setup) in std::mem::take(&mut self.sdk_setups) {
            let stage = if id == "stratos" {
                DriveStage::France
            } else {
                DriveStage::Finland
            };
            self.setups.entry((id, stage)).or_insert(setup);
        }
    }

    pub fn from_json_bytes(bytes: &[u8]) -> serde_json::Result<Self> {
        let mut settings: Self = serde_json::from_slice(bytes)?;
        settings.migrate_legacy_setups();
        Ok(settings)
    }

    pub fn saved_setup(&self, id: Option<&str>, stage: DriveStage) -> Option<CarSetup> {
        let car_key = id.unwrap_or(crate::drive::DEFAULT_CAR);
        let lookup = |s: DriveStage| self.setups.get(&(car_key.to_owned(), s)).copied();
        let found = lookup(stage)
            .or_else(|| {
                (stage.is_finland_stage() && stage != DriveStage::Finland)
                    .then(|| lookup(DriveStage::Finland))
                    .flatten()
            })
            .or_else(|| {
                (stage.is_greece_stage() && stage != DriveStage::Greece)
                    .then(|| lookup(DriveStage::Greece))
                    .flatten()
            })
            .or_else(|| {
                (id.is_some() && id != Some(crate::drive::DEFAULT_CAR) && id != Some("stratos"))
                    .then(|| lookup(DriveStage::Finland))
                    .flatten()
            })
            .or_else(|| match id {
                Some("stratos") => self
                    .stratos_setups
                    .get(&stage)
                    .or_else(|| {
                        (stage.is_finland_stage() && stage != DriveStage::Finland)
                            .then(|| self.stratos_setups.get(&DriveStage::Finland))
                            .flatten()
                    })
                    .or_else(|| {
                        (stage.is_greece_stage() && stage != DriveStage::Greece)
                            .then(|| self.stratos_setups.get(&DriveStage::Greece))
                            .flatten()
                    })
                    .or_else(|| {
                        (stage == DriveStage::France)
                            .then(|| self.sdk_setups.get("stratos"))
                            .flatten()
                    })
                    .copied(),
                None | Some(crate::drive::DEFAULT_CAR) => match stage {
                    DriveStage::France => self.france_206_setup,
                    DriveStage::Sweden => self.sweden_206_setup,
                    s if s.is_finland_stage() => {
                        (self.car_setup != CarSetup::default()).then_some(self.car_setup)
                    }
                    other => self
                        .rally_206_setups
                        .get(&other)
                        .or_else(|| {
                            (other.is_greece_stage() && other != DriveStage::Greece)
                                .then(|| self.rally_206_setups.get(&DriveStage::Greece))
                                .flatten()
                        })
                        .copied(),
                },
                Some(other) => self.sdk_setups.get(other).copied(),
            });
        match id {
            None | Some(crate::drive::DEFAULT_CAR) => {
                let stock = stage.default_206_setup();
                Some(found.unwrap_or(stock).fit_range(stock))
            }
            Some("stratos") => {
                found.map(|setup| setup.fit_range(stage.default_car_setup(id, Default::default())))
            }
            Some(_) => found.map(|setup| setup.fit_range(CarSetup::default())),
        }
    }

    pub fn set_setup(&mut self, id: Option<&str>, stage: DriveStage, setup: CarSetup) {
        let car_key = id.unwrap_or(crate::drive::DEFAULT_CAR).to_owned();
        let target_stage = if id.is_none() || id == Some(crate::drive::DEFAULT_CAR) {
            if stage.is_finland_stage() {
                self.car_setup = setup;
                DriveStage::Finland
            } else {
                stage
            }
        } else {
            stage
        };
        self.setups.insert((car_key, target_stage), setup);
    }
    pub(super) fn path() -> PathBuf {
        #[cfg(feature = "demo")]
        return crate::demo::data_dir().join("frontend-settings.json");
        #[cfg(not(feature = "demo"))]
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("target/frontend-settings.json")
    }

    pub fn load() -> Self {
        let path = Self::path();
        let mut settings: Self = fs::read(&path)
            .ok()
            .and_then(|bytes| {
                Self::from_json_bytes(&bytes)
                    .inspect_err(|error| eprintln!("{} : {error}", path.display()))
                    .ok()
            })
            .unwrap_or_default();
        settings.language = settings.language.min(4);
        settings.aspect_ratio = settings.aspect_ratio.min(ASPECT_RATIOS.len() - 1);
        settings.resolution = settings.resolution.min(settings.resolutions().len() - 1);
        settings.dash = settings.dash.min(2);
        settings.view = settings.view.min(VIEW_DISTANCES.len() - 1);
        settings.time_of_day = settings
            .time_of_day
            .min(crate::drive::atmosphere::TimeOfDay::ALL.len() - 1);
        settings.hdr_mode = settings.hdr_mode.min(1);
        settings.hdr_peak = settings.hdr_peak.min(HDR_PEAK_NITS.len() - 1);
        settings.hdr_paper_white = settings.hdr_paper_white.min(HDR_SCENE_WHITE_NITS.len() - 1);
        settings.hdr_ui_nits = settings.hdr_ui_nits.min(HDR_UI_WHITE_NITS.len() - 1);
        settings.cockpit_fov = settings.cockpit_fov.min(COCKPIT_FOV_DEGREES.len() - 1);
        settings.cockpit_head_motion = settings
            .cockpit_head_motion
            .min(COCKPIT_HEAD_MOTION_LEVELS.len() - 1);
        settings.music = settings.music.min(10);
        settings.effects = settings.effects.min(10);
        settings.copilot = settings.copilot.min(10);
        settings.bindings.resize(DEFAULT_KEYS.len(), None);
        settings.rumble = settings.rumble.min(RUMBLE_LEVELS.len() - 1);
        settings.pad_bindings.resize(PAD_BIND_COUNT, None);
        settings.wheel.ffb_gain = settings.wheel.ffb_gain.clamp(0.0, 1.0);
        settings.active = settings
            .active
            .filter(|index| *index < settings.profiles.len());
        settings
            .best
            .retain(|record| record.time.is_finite() && record.time > 0.0);
        settings
    }

    pub fn save(&self) -> io::Result<()> {
        use std::io::Write;
        let path = Self::path();
        let temporary = path.with_extension(format!("{}.tmp", std::process::id()));
        let mut file = fs::File::create(&temporary)?;
        file.write_all(&serde_json::to_vec_pretty(self)?)?;
        file.sync_all()?;
        drop(file);
        fs::rename(&temporary, &path)
    }

    pub fn pilot(&self) -> Option<&str> {
        self.active
            .and_then(|index| self.profiles.get(index))
            .map(String::as_str)
    }

    pub fn keys(&self) -> [KeyCode; 10] {
        std::array::from_fn(|index| {
            self.bindings
                .get(index)
                .and_then(|key| key.as_deref())
                .and_then(|name| {
                    KEY_CODES
                        .iter()
                        .copied()
                        .find(|key| format!("{key:?}") == name)
                })
                .unwrap_or(DEFAULT_KEYS[index])
        })
    }
}

pub const KEY_CODES: &[KeyCode] = &[
    KeyCode::Left,
    KeyCode::Right,
    KeyCode::Up,
    KeyCode::Down,
    KeyCode::Space,
    KeyCode::Escape,
    KeyCode::A,
    KeyCode::B,
    KeyCode::C,
    KeyCode::D,
    KeyCode::E,
    KeyCode::F,
    KeyCode::G,
    KeyCode::H,
    KeyCode::I,
    KeyCode::J,
    KeyCode::K,
    KeyCode::L,
    KeyCode::M,
    KeyCode::N,
    KeyCode::O,
    KeyCode::P,
    KeyCode::Q,
    KeyCode::S,
    KeyCode::T,
    KeyCode::U,
    KeyCode::V,
    KeyCode::W,
    KeyCode::X,
    KeyCode::Y,
    KeyCode::Z,
    KeyCode::LeftShift,
    KeyCode::RightShift,
    KeyCode::LeftControl,
    KeyCode::RightControl,
];

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Selection {
    pub country: usize,
    pub stage: usize,
    pub car: usize,
    pub livery: usize,
    pub class: usize,
    pub mode: usize,
    pub difficulty: usize,
    pub players: usize,
    pub weather: usize,
    pub transmission: usize,
    #[serde(skip)]
    pub record: usize,
}

#[derive(Serialize, Deserialize)]
pub struct ServiceSave {
    pub rally: Selection,
    pub setup: CarSetup,
}

impl Default for Selection {
    fn default() -> Self {
        Self {
            country: 0,
            stage: 0,
            car: 5,
            livery: 0,
            class: 0,
            mode: 0x0f,
            difficulty: 0,
            players: 1,
            weather: 0,
            transmission: 1,
            record: 0x164,
        }
    }
}

impl Selection {
    pub fn drive_stage(&self, stage: usize) -> Option<DriveStage> {
        match (self.country, stage) {
            (0, 0) => Some(DriveStage::Finland),
            (0, 1) => Some(DriveStage::Finland2),
            (0, 2) => Some(DriveStage::Finland3),
            (0, 3) => Some(DriveStage::Finland4),
            (0, 4) => Some(DriveStage::Finland5),
            (0, 5) => Some(DriveStage::Finland6),
            (0, 6) => Some(DriveStage::Finland7),
            (0, 7) => Some(DriveStage::Finland8),
            (0, 8) => Some(DriveStage::Finland9),
            (0, 9) => Some(DriveStage::Finland10),
            (1, 0) => Some(DriveStage::Greece),
            (1, 1) => Some(DriveStage::Greece2),
            (1, 2) => Some(DriveStage::Greece3),
            (1, 3) => Some(DriveStage::Greece4),
            (1, 4) => Some(DriveStage::Greece5),
            (1, 5) => Some(DriveStage::Greece6),
            (1, 6) => Some(DriveStage::Greece7),
            (1, 7) => Some(DriveStage::Greece8),
            (1, 8) => Some(DriveStage::Greece9),
            (1, 9) => Some(DriveStage::Greece10),
            (1, 10) => Some(DriveStage::Greece11),
            (2, 0) => Some(DriveStage::France),
            (3, 0) => Some(DriveStage::Sweden),
            (4, 0) => Some(DriveStage::Australia),
            (5, 0) => Some(DriveStage::Kenya),
            (6, 0) => Some(DriveStage::Italy),
            (7, 0) => Some(DriveStage::Uk),
            _ => None,
        }
    }

    pub fn is_single_rally(&self) -> bool {
        self.mode == 0x0d
    }

    pub fn is_championship(&self) -> bool {
        self.mode == 0x0c
    }

    pub fn is_multi_stage(&self) -> bool {
        self.is_single_rally() || self.is_championship()
    }

    pub fn rally_stages(&self) -> &'static [usize] {
        match (self.country, self.difficulty) {
            (0, 0) => &[0, 1, 2, 3],
            (0, 1) => &[0, 1, 2, 3, 4, 5, 6, 7],
            (0, _) => &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9],
            (1, 0) => &[0, 1, 2, 3],
            (1, 1) => &[0, 1, 2, 3, 4, 5, 6, 7],
            (1, _) => &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10],
            _ if self.is_championship() => &[0],
            _ => &[],
        }
    }

    pub fn next_rally_stage(&self) -> Option<usize> {
        if !self.is_multi_stage() {
            return None;
        }
        let stages = self.rally_stages();
        let pos = stages.iter().position(|&stage| stage == self.stage)?;
        stages.get(pos + 1).copied()
    }

    /// PC Single Rally / Championship services between pairs of stages (after ES2 before ES3),
    /// while ES1->ES2 and ES3->ES4 chain directly without service.
    pub fn service_after_stage(&self, stage: usize) -> bool {
        self.is_multi_stage()
            && self.next_rally_stage().is_some()
            && stage % 2 == 1
    }

    pub fn stage_name(&self, stage: usize) -> String {
        format!("{}{:02}", COUNTRIES[self.country].0, stage + 1)
    }

    pub fn service_pack(&self) -> String {
        let country = COUNTRIES[self.country].0;
        format!(
            "SetupRep/1024/{country}Day{}.bfl",
            (self.stage / 4 + 1).min(3)
        )
    }

    pub fn vehicle_package(&self) -> Option<&'static str> {
        match CARS.get(self.car)?.0 {
            "strts" => Some("stratos"),
            "mini" => Some("mini"),
            _ => None,
        }
    }

    pub fn playable(&self) -> bool {
        let mode_ok = match self.mode {
            0x0c | 0x0d => self.rally_stages().contains(&self.stage),
            0x0f | 0x10 => true,
            _ => false,
        };
        mode_ok
            && self.drive_stage(self.stage).is_some()
            && (self.car == 5 || self.vehicle_package().is_some())
            && self.livery == 0
            && self.players == 1
    }

    pub fn resumable(&self) -> bool {
        self.playable() && self.weather < 10 && self.transmission < 2
    }
}

#[derive(Clone, Default, Debug)]
pub struct SingleRallyProgress {
    pub stages: Vec<(DriveStage, f32)>,
}

impl SingleRallyProgress {
    pub fn record_stage(&mut self, stage: DriveStage, time: f32) {
        if let Some((_, existing)) = self.stages.iter_mut().find(|(s, _)| *s == stage) {
            *existing = time;
        } else {
            self.stages.push((stage, time));
        }
    }

    pub fn total_time(&self) -> f32 {
        self.stages.iter().map(|(_, time)| *time).sum()
    }

    pub fn clear(&mut self) {
        self.stages.clear();
    }
}

pub fn rows(page: Page, text: &Strings, settings: &Settings, select: &Selection) -> Vec<Row> {
    use Action::*;
    use Page as P;
    use Setting as S;
    let labels = &text.menu;
    let row = |id: usize, action| Row::new(labels[id].as_str(), action);
    let open = |id, screen| row(id, Some(Open(screen)));
    let back = || row(0x67, Some(Back));
    let dim = |id| row(id, None);
    let change = |id: usize, value: String, setting, max| Row {
        label: labels[id].clone(),
        value: Some(value),
        action: Some(Change(setting, max)),
    };
    let toggle = |value| labels[0x133 + usize::from(value)].clone();
    let volume = |value| format!("{} %", value * 10);
    match page {
        P::Language => (0..5).map(|i| row(6 + i, Some(Language(i)))).collect(),
        P::Main if cfg!(feature = "demo") => vec![
            open(0x4f, P::Pilots),
            open(0x50, P::Rally),
            open(0x53, P::Options),
            open(0x54, P::Credits),
            open(0x56, P::Quit),
        ],
        P::Main => vec![
            open(0x4f, P::Pilots),
            open(0x50, P::Rally),
            open(0x51, P::Arcade),
            open(0x52, P::Network),
            open(0x53, P::Options),
            open(0x54, P::Credits),
            open(0x56, P::Quit),
        ],
        P::Pilots => {
            let mut rows = vec![row(0xe5, Some(Profile(usize::MAX))), open(0x17b, P::Name)];
            rows.extend(
                settings
                    .profiles
                    .iter()
                    .enumerate()
                    .map(|(i, name)| Row::new(name, Some(Profile(i)))),
            );
            rows
        }
        P::Profile => vec![
            Row::new(settings.pilot().unwrap_or(&labels[0x1f]), None),
            open(0x17c, P::Records),
            open(0x81, P::ProfileDelete),
            back(),
        ],
        P::Name => vec![row(0x67, Some(SaveName)), row(0x11a, Some(Back))],
        P::ProfileDelete => vec![row(4, Some(Back)), row(5, Some(DeleteProfile))],
        P::Rally if cfg!(feature = "demo") => vec![
            row(0x0f, Some(Mode(0x0f, P::Cars))),
            row(0x10, Some(Mode(0x10, P::Cars))),
            super::service::resume_row(settings),
            back(),
        ],
        P::Rally => vec![
            row(0x0c, Some(Mode(0x0c, P::NewChampionship))),
            row(0x0d, Some(Mode(0x0d, P::Difficulty))),
            row(0x0f, Some(Mode(0x0f, P::Difficulty))),
            row(0x10, Some(Mode(0x10, P::Players))),
            row(0x11, Some(Mode(0x11, P::Players))),
            super::service::resume_row(settings),
        ],
        P::NewChampionship => vec![open(0x95, P::Difficulty), open(0x8a, P::Load)],
        P::Load => {
            if let Some(save) = settings
                .championship_save
                .as_ref()
                .filter(|save| !save.finished && save.rally.resumable())
            {
                let country = labels
                    .get(0x27 + save.rally.country)
                    .map(String::as_str)
                    .unwrap_or("Rally");
                let label = format!(
                    "{} — R{}/{} ES{}",
                    country,
                    save.round + 1,
                    CHAMPIONSHIP_COUNTRIES.len(),
                    save.rally.stage + 1
                );
                vec![Row::new(label, Some(LoadChampionship)), back()]
            } else {
                vec![dim(0x20d), back()]
            }
        }
        P::Difficulty => (0..3)
            .map(|i| row(0xd0 + i, Some(Change(S::Difficulty, 3))))
            .collect(),
        P::Players => (0..4)
            .map(|i| row(0xc5 + i, Some(Players(i + 1))))
            .collect(),
        P::Class => vec![row(0xe8, Some(Class(0))), row(0xe9, Some(Class(1)))],
        P::Cars if cfg!(feature = "demo") => [5, 9, 11]
            .into_iter()
            .map(|index| row(CARS[index].2[0], Some(Car(index))))
            .collect(),
        P::Cars => CARS
            .iter()
            .enumerate()
            .filter(|(index, _)| (*index > 6) == (select.class == 1))
            .map(|(index, (_, _, ids))| row(ids[0], Some(Car(index))))
            .collect(),
        P::Livery => CARS[select.car]
            .2
            .iter()
            .enumerate()
            .map(|(i, id)| row(*id, Some(Livery(i))))
            .collect(),
        P::Transmission => [0x131, 0x132]
            .into_iter()
            .map(|id| row(id, Some(Change(S::Transmission, 2))))
            .collect(),
        P::Country if cfg!(feature = "demo") => [0, 2, 3]
            .into_iter()
            .map(|i| row(0x27 + i, Some(Country(i))))
            .collect(),
        P::Country => COUNTRIES
            .iter()
            .enumerate()
            .map(|(i, _)| row(0x27 + i, Some(Country(i))))
            .collect(),
        P::Stage => {
            let mut list: Vec<Row> = (0..COUNTRIES[select.country].1)
                .map(|i| Row::new(format!("{:02}", i + 1), Some(Stage(i))))
                .collect();
            let random_label =
                ["Random", "Aléatoire", "Aleatorio", "Casuale", "Zufällig"][settings.language.min(4)];
            list.push(Row::new(random_label, Some(RandomStage)));
            list
        }
        P::Weather => (0..10)
            .map(|i| row(0x156 + i, Some(Change(S::Weather, 10))))
            .collect(),
        P::ServiceExit => vec![
            Row::new(&text.service[0x100], Some(Open(P::Main))),
            Row::new(&text.service[0x101], Some(Open(P::ServiceStart))),
        ],
        P::ServiceStart => vec![row(0x03f, select.playable().then_some(Drive))],
        P::ServiceSave => vec![Row::new(
            super::service::label(P::ServiceSave, settings.language),
            select.playable().then_some(SaveService),
        )],
        P::Parts => (1..PARTS.len())
            .map(|i| Row::new(&text.service[i], Some(ToggleRepair(i))))
            .collect(),
        P::Setup => Adjustment::ALL
            .into_iter()
            .enumerate()
            .map(|(i, item)| Row::new(&text.service[0xa6 + i], Some(ChangeSetup(item))))
            .collect(),
        P::Sdk | P::SdkCar => vec![back()],
        P::Arcade => vec![
            row(0xd6, Some(Mode(0xd6, P::Difficulty))),
            row(0xe2, Some(Mode(0xd7, P::Players))),
            row(0x10, Some(Mode(0xd8, P::Players))),
            row(0x55, Some(Mode(0xd7, P::Country))),
        ],
        P::Network => vec![
            open(0x36, P::NetworkHost),
            open(0x37, P::NetworkBrowser),
            open(0x38, P::NetworkBrowser),
            back(),
        ],
        P::NetworkHost => vec![
            dim(0x1bf),
            dim(0x1c0),
            dim(0x1c2),
            dim(0x1c3),
            dim(0x36),
            back(),
        ],
        P::NetworkBrowser => vec![dim(0x3a), back()],
        P::Options => vec![
            open(0x14, P::Graphics),
            open(0x15, P::Sound),
            open(0x16, P::Records),
            open(0x18, P::Controls),
            open(0x19, P::Language),
            back(),
        ],
        P::Graphics => vec![
            change(0x90, toggle(settings.fullscreen), S::Fullscreen, 2),
            change(
                0x96,
                labels[0x135 + usize::from(settings.miles)].clone(),
                S::Units,
                2,
            ),
            change(0x151, labels[0x152 + settings.dash].clone(), S::Dash, 3),
            dim(0x93),
            open(0x8e, P::GraphicsAdvanced),
            back(),
        ],
        P::GraphicsAdvanced => {
            let ratio_index = settings.aspect_ratio.min(ASPECT_RATIOS.len() - 1);
            let resolutions = settings.resolutions();
            let (width, height) = settings.resolution_size();
            vec![
                Row {
                    label: aspect_ratio_label(settings.language).to_owned(),
                    value: Some(ASPECT_RATIOS[ratio_index].label.to_owned()),
                    action: Some(Change(S::AspectRatio, ASPECT_RATIOS.len())),
                },
                change(
                    0x1d1,
                    format!("{width} × {height}"),
                    S::Resolution,
                    resolutions.len(),
                ),
                change(
                    0x1d3,
                    settings.view_distance().label(),
                    S::View,
                    VIEW_DISTANCES.len(),
                ),
                Row {
                    label: crate::drive::atmosphere::TimeOfDay::setting_label(settings.language)
                        .to_owned(),
                    value: Some(
                        settings
                            .time_of_day()
                            .label(settings.language)
                            .to_owned(),
                    ),
                    action: Some(Change(
                        S::TimeOfDay,
                        crate::drive::atmosphere::TimeOfDay::ALL.len(),
                    )),
                },
                Row::new("HDR", Some(Open(P::Hdr))),
                if crate::gfx::rt_supported_or_default() {
                    Row {
                        label: rt_reflections_label(settings.language).to_owned(),
                        value: Some(toggle(settings.rt_reflections)),
                        action: Some(Change(S::RtReflections, 2)),
                    }
                } else {
                    Row {
                        label: rt_reflections_label(settings.language).to_owned(),
                        value: Some("N/A".to_owned()),
                        action: None,
                    }
                },
                Row {
                    label: lens_effects_label(settings.language).to_owned(),
                    value: Some(toggle(settings.lens_effects)),
                    action: Some(Change(S::LensEffects, 2)),
                },
                Row {
                    label: cockpit_fov_label(settings.language).to_owned(),
                    value: Some(format!("{}°", settings.cockpit_fov_degrees())),
                    action: Some(Change(S::CockpitFov, COCKPIT_FOV_DEGREES.len())),
                },
                Row {
                    label: cockpit_head_motion_label(settings.language).to_owned(),
                    value: Some(format!("{} %", settings.cockpit_head_motion_percent())),
                    action: Some(Change(
                        S::CockpitHeadMotion,
                        COCKPIT_HEAD_MOTION_LEVELS.len(),
                    )),
                },
                open(0x1b4, P::GraphicsDetail),
                back(),
            ]
        }
        P::Hdr => {
            let mode_value = if settings.hdr_mode == 0 {
                "Auto".to_owned()
            } else {
                toggle(false)
            };
            let peak = HDR_PEAK_NITS[settings.hdr_peak.min(HDR_PEAK_NITS.len() - 1)];
            let scene_white =
                HDR_SCENE_WHITE_NITS[settings.hdr_paper_white.min(HDR_SCENE_WHITE_NITS.len() - 1)];
            let ui_white =
                HDR_UI_WHITE_NITS[settings.hdr_ui_nits.min(HDR_UI_WHITE_NITS.len() - 1)];
            vec![
                Row {
                    label: "HDR".to_owned(),
                    value: Some(mode_value),
                    action: Some(Change(S::HdrMode, 2)),
                },
                Row {
                    label: hdr_peak_label(settings.language).to_owned(),
                    value: Some(hdr_nits_label(peak)),
                    action: Some(Change(S::HdrPeak, HDR_PEAK_NITS.len())),
                },
                Row {
                    label: hdr_scene_white_label(settings.language).to_owned(),
                    value: Some(hdr_nits_label(scene_white)),
                    action: Some(Change(S::HdrPaperWhite, HDR_SCENE_WHITE_NITS.len())),
                },
                Row {
                    label: hdr_ui_white_label(settings.language).to_owned(),
                    value: Some(hdr_nits_label(ui_white)),
                    action: Some(Change(S::HdrUiNits, HDR_UI_WHITE_NITS.len())),
                },
                back(),
            ]
        }
        P::GraphicsDetail => vec![dim(0x1b8), dim(0x1b7), dim(0x1b6), back()],
        P::Sound => vec![
            change(0x5e, volume(settings.music), S::Music, 11),
            change(0x5f, volume(settings.effects), S::Effects, 11),
            change(0x60, volume(settings.copilot), S::Copilot, 11),
            Row {
                label: binaural_label(settings.language).to_owned(),
                value: Some(toggle(settings.binaural)),
                action: Some(Change(S::Binaural, 2)),
            },
            back(),
        ],
        P::Controls => settings
            .keys()
            .into_iter()
            .enumerate()
            .map(|(i, key)| Row {
                label: labels[BIND_LABELS[i]].clone(),
                value: Some(format!("{key:?}")),
                action: Some(Bind(i)),
            })
            .chain([
                Row::new(
                    if settings.language == 1 {
                        "Manette / Volant"
                    } else {
                        "Gamepad / Wheel"
                    },
                    Some(Open(P::GamepadControls)),
                ),
                back(),
            ])
            .collect(),
        P::GamepadControls => {
            let pad_labels = if settings.language == 1 {
                &PAD_BIND_LABELS_FR
            } else {
                &PAD_BIND_LABELS_EN
            };
            let mut list = vec![
                Row {
                    label: if settings.language == 1 {
                        "Vibrations (Rumble)"
                    } else {
                        "Rumble"
                    }
                    .to_owned(),
                    value: Some(format!("{} %", settings.rumble_percent())),
                    action: Some(Change(S::Rumble, RUMBLE_LEVELS.len())),
                },
                Row {
                    label: if settings.language == 1 {
                        "Retour de force (FFB)"
                    } else {
                        "Force Feedback (FFB)"
                    }
                    .to_owned(),
                    value: Some(format!("{} %", settings.ffb_gain_percent())),
                    action: Some(Change(S::FfbGain, FFB_GAIN_LEVELS.len())),
                },
            ];
            for (i, button) in settings.pad_buttons().into_iter().enumerate() {
                list.push(Row {
                    label: pad_labels[i].to_owned(),
                    value: Some(crate::gamepad::button_name(button).to_owned()),
                    action: Some(Action::BindPad(i)),
                });
            }
            list.push(back());
            list
        }
        P::Records => (0x162..=0x166)
            .map(|id| row(id, Some(RecordTable(id))))
            .collect(),
        P::RecordTable | P::Credits => vec![back()],
        P::Quit => vec![row(4, Some(Back)), row(5, Some(Exit))],
    }
}

pub fn race_time(time: f32) -> String {
    let centiseconds = (time * 100.0).round() as u32;
    format!(
        "{:02}:{:02}.{:02}",
        centiseconds / 6000,
        centiseconds / 100 % 60,
        centiseconds % 100
    )
}

fn rt_reflections_label(language: usize) -> &'static str {
    match language {
        1 => "Reflets Ray Tracing",
        2 => "Reflejos Ray Tracing",
        3 => "Riflessi Ray Tracing",
        4 => "Raytracing-Reflexionen",
        _ => "RT Reflections",
    }
}

pub fn binaural_label(language: usize) -> &'static str {
    match language {
        1 => "Casque 3D (HRTF)",
        2 => "Auriculares 3D (HRTF)",
        3 => "Cuffie 3D (HRTF)",
        4 => "3D-Kopfhörer (HRTF)",
        _ => "Headphones 3D (HRTF)",
    }
}

pub fn lens_effects_label(language: usize) -> &'static str {
    match language {
        1 => "Effets de lentille",
        2 => "Efectos de lente",
        3 => "Effetti lente",
        4 => "Linseneffekte",
        _ => "Lens Effects",
    }
}

pub fn cockpit_fov_label(language: usize) -> &'static str {
    match language {
        1 => "FOV Cockpit",
        2 => "FOV Cabina",
        3 => "FOV Abitacolo",
        4 => "Cockpit-FOV",
        _ => "Cockpit FOV",
    }
}

pub fn cockpit_head_motion_label(language: usize) -> &'static str {
    match language {
        1 => "Mouvement tête",
        2 => "Movimiento cabeza",
        3 => "Movimento testa",
        4 => "Kopfbewegung",
        _ => "Head Motion",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stage_selection_lists_only_numbers_for_every_country() {
        let text = Strings {
            menu: Vec::new(),
            race: Vec::new(),
            service: Vec::new(),
            credits: String::new(),
        };
        let settings = Settings::default();
        for (country, &(_, count)) in COUNTRIES.iter().enumerate() {
            let selection = Selection {
                country,
                ..Selection::default()
            };
            let stages = rows(Page::Stage, &text, &settings, &selection);
            assert_eq!(stages.len(), count + 1);
            for (i, row) in stages[..count].iter().enumerate() {
                assert_eq!(row.label, format!("{:02}", i + 1));
                assert!(matches!(row.action, Some(Action::Stage(index)) if index == i));
            }
            assert!(matches!(stages[count].action, Some(Action::RandomStage)));
        }
    }

    #[test]
    fn starts_supported_cars_from_the_finland_service() {
        let text = Strings {
            menu: vec![String::new(); 0x40],
            race: Vec::new(),
            service: Vec::new(),
            credits: String::new(),
        };
        for (car, id) in [(5, None), (9, Some("mini")), (11, Some("stratos"))] {
            let mut selection = Selection {
                car,
                ..Selection::default()
            };
            let available = true;
            assert_eq!(
                selection.vehicle_package(),
                if available { id } else { None }
            );
            for mode in [0x0d, 0x0f, 0x10] {
                selection.mode = mode;
                assert_eq!(selection.playable(), available);
                let start = rows(Page::ServiceStart, &text, &Settings::default(), &selection);
                assert_eq!(matches!(start[0].action, Some(Action::Drive)), available);
            }
            for stage in 1..10 {
                selection.stage = stage;
                assert!(selection.playable());
            }
            selection.stage = 10;
            assert!(!selection.playable());
        }
        assert!(
            !Selection {
                car: 10,
                ..Selection::default()
            }
            .playable()
        );
    }

    #[test]
    fn single_rally_chains_finland_stages_1_to_4_and_tracks_cumulative_time() {
        let mut selection = Selection {
            country: 0,
            stage: 0,
            mode: 0x0d,
            ..Selection::default()
        };
        assert!(selection.is_single_rally());
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3]);
        assert!(selection.playable());
        assert_eq!(selection.drive_stage(0), Some(DriveStage::Finland));
        assert_eq!(selection.drive_stage(1), Some(DriveStage::Finland2));
        assert_eq!(selection.drive_stage(2), Some(DriveStage::Finland3));
        assert_eq!(selection.drive_stage(3), Some(DriveStage::Finland4));
        assert_eq!(selection.next_rally_stage(), Some(1));

        selection.stage = 1;
        assert!(selection.playable());
        assert_eq!(selection.next_rally_stage(), Some(2));

        selection.stage = 2;
        assert!(selection.playable());
        assert_eq!(selection.next_rally_stage(), Some(3));

        selection.stage = 3;
        assert!(selection.playable());
        assert_eq!(selection.next_rally_stage(), None);

        selection.stage = 4;
        assert!(!selection.playable());

        // Greece supports Single Rally across all three difficulties (4 / 8 / 11 stages).
        let mut greece_rally = Selection {
            country: 1,
            stage: 0,
            mode: 0x0d,
            difficulty: 0,
            ..Selection::default()
        };
        assert_eq!(greece_rally.rally_stages(), &[0, 1, 2, 3]);
        assert!(greece_rally.playable());
        greece_rally.difficulty = 1;
        assert_eq!(greece_rally.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7]);
        greece_rally.difficulty = 2;
        assert_eq!(
            greece_rally.rally_stages(),
            &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10]
        );
        for (i, expected) in [
            DriveStage::Greece,
            DriveStage::Greece2,
            DriveStage::Greece3,
            DriveStage::Greece4,
            DriveStage::Greece5,
            DriveStage::Greece6,
            DriveStage::Greece7,
            DriveStage::Greece8,
            DriveStage::Greece9,
            DriveStage::Greece10,
            DriveStage::Greece11,
        ]
        .into_iter()
        .enumerate()
        {
            assert_eq!(greece_rally.drive_stage(i), Some(expected));
        }

        // Unfinished countries are not yet playable in Single Rally.
        let france_rally = Selection {
            country: 2,
            stage: 0,
            mode: 0x0d,
            ..Selection::default()
        };
        assert!(france_rally.rally_stages().is_empty());
        assert!(!france_rally.playable());

        let mut progress = SingleRallyProgress::default();
        progress.record_stage(DriveStage::Finland, 142.5);
        progress.record_stage(DriveStage::Finland2, 138.25);
        progress.record_stage(DriveStage::Finland3, 96.5);
        progress.record_stage(DriveStage::Finland4, 144.0);
        assert!((progress.total_time() - 521.25).abs() < 1e-4);
        progress.record_stage(DriveStage::Finland2, 135.0);
        assert_eq!(progress.stages.len(), 4);
        assert!((progress.total_time() - 518.0).abs() < 1e-4);
        progress.clear();
        assert!(progress.stages.is_empty());
    }

    #[test]
    fn finland_stages_1_to_10_wire_difficulty_service_packs_and_shared_setups() {
        let mut selection = Selection {
            country: 0,
            stage: 0,
            mode: 0x0d,
            difficulty: 0,
            ..Selection::default()
        };
        let expected = [
            DriveStage::Finland,
            DriveStage::Finland2,
            DriveStage::Finland3,
            DriveStage::Finland4,
            DriveStage::Finland5,
            DriveStage::Finland6,
            DriveStage::Finland7,
            DriveStage::Finland8,
            DriveStage::Finland9,
            DriveStage::Finland10,
        ];
        for (idx, stage) in expected.iter().copied().enumerate() {
            assert_eq!(selection.drive_stage(idx), Some(stage));
        }
        assert_eq!(selection.drive_stage(10), None);

        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3]);
        selection.difficulty = 1;
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7]);
        selection.difficulty = 2;
        assert_eq!(selection.rally_stages(), &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]);

        for idx in 0..10 {
            selection.stage = idx;
            assert!(selection.playable());
            let want_service = matches!(idx, 1 | 3 | 5 | 7);
            assert_eq!(selection.service_after_stage(idx), want_service, "stage {idx}");
            let expected_day = (idx / 4 + 1).min(3);
            assert_eq!(
                selection.service_pack(),
                format!("SetupRep/1024/finDay{expected_day}.bfl")
            );
        }

        let mut settings = Settings::default();
        let mut custom = DriveStage::Finland.default_206_setup();
        custom.adjust(Adjustment::Suspension, 2);
        settings.set_setup(None, DriveStage::Finland5, custom);
        for stage in expected {
            assert_eq!(settings.saved_setup(None, stage), Some(custom));
        }
    }

    #[test]
    fn service_save_restores_the_weather_transmission_and_captured_setup() -> crate::Result<()> {
        let rally = Selection {
            weather: 5,
            transmission: 0,
            ..Selection::default()
        };
        let mut setup = CarSetup::default();
        setup.adjust(Adjustment::Suspension, 3);
        let settings = Settings {
            service_save: Some(ServiceSave { rally, setup }),
            ..Settings::default()
        };
        let restored: Settings = serde_json::from_slice(&serde_json::to_vec(&settings)?)?;
        let save = restored.service_save.expect("saved stage");
        assert!(save.rally.resumable());
        assert_eq!(save.rally.weather, 5);
        assert_eq!(save.rally.transmission, 0);
        assert_eq!(save.setup, setup);
        assert!(
            serde_json::from_str::<Settings>("{}")?
                .service_save
                .is_none()
        );
        Ok(())
    }

    #[test]
    fn france_briefing_and_records_use_the_selected_stage() -> crate::Result<()> {
        let mut selection = Selection {
            country: 2,
            ..Selection::default()
        };
        for mode in [0x0f, 0x10] {
            selection.mode = mode;
            assert!(selection.playable());
        }
        selection.stage = 1;
        assert!(!selection.playable());

        let mut record: Record =
            serde_json::from_str(r#"{"name":"Pilote","mode":356,"time":125.0}"#)?;
        assert!(record.matches(0x164, None, DriveStage::Finland));
        assert!(!record.matches(0x164, None, DriveStage::France));
        record.stage = DriveStage::France;
        assert!(!record.matches(0x164, None, DriveStage::France));
        record.course_revision = 1;
        let record: Record = serde_json::from_str(&serde_json::to_string(&record)?)?;
        assert!(record.matches(0x164, None, DriveStage::France));
        assert!(!record.matches(0x164, None, DriveStage::Finland));
        Ok(())
    }

    #[test]
    fn sweden_rally_uses_its_own_winter_setup() -> crate::Result<()> {
        let mut selection = Selection {
            country: 3,
            ..Selection::default()
        };
        for mode in [0x0f, 0x10] {
            selection.mode = mode;
            assert!(selection.playable());
        }
        assert_eq!(selection.stage_name(0), "swe01");
        selection.stage = 1;
        assert!(!selection.playable());

        let mut settings = Settings::default();
        let stage = DriveStage::Sweden;
        let mut winter = settings.saved_setup(None, stage).unwrap();
        assert_eq!(winter.tires, crate::drive::Tires::Snow);
        winter.tires = crate::drive::Tires::WetGravel;
        settings.set_setup(None, stage, winter);
        let restored: Settings = serde_json::from_str(&serde_json::to_string(&settings)?)?;
        assert_eq!(restored.saved_setup(None, stage), Some(winter));
        for other in [DriveStage::Finland, DriveStage::France] {
            assert_eq!(
                restored.saved_setup(None, other),
                Some(other.default_206_setup())
            );
        }
        Ok(())
    }

    #[test]
    fn france_206_stock_setup_and_saved_edits_are_independent_of_finland() {
        let mut settings: Settings = serde_json::from_str(
            r#"{"car_setup":{"tires":"wet_gravel","gearing":-5,"suspension":8}}"#,
        )
        .unwrap();
        let finland = settings.saved_setup(None, DriveStage::Finland).unwrap();
        let stock = DriveStage::France.default_206_setup();
        let mut france = settings.saved_setup(None, DriveStage::France).unwrap();
        assert_eq!(france, stock);
        assert_eq!(france.tires, crate::drive::Tires::DryTarmac);
        assert_eq!(france.final_drive_percent(), 167.5);
        assert_eq!(france.spring_rate_percent(), 125.0);
        assert_eq!(france.ride_height_mm(), -44);
        assert_eq!(france.front_power_percent(), 50);
        assert_eq!(france.front_brake_percent(), 64);
        assert_eq!(france.brake_power_percent(), 160);
        assert_eq!(france.steering_rate_percent(), 91);
        for adjustment in Adjustment::ALL.into_iter().skip(1) {
            assert_eq!(
                france.position_from(adjustment, stock),
                adjustment.last_position() / 2
            );
        }
        for (level, ratio) in [182.5, 175.0, 167.5, 160.0, 152.5].into_iter().enumerate() {
            france.set_position_from(Adjustment::Gearing, level as i32, stock);
            assert_eq!(france.final_drive_percent(), ratio);
        }
        france.set_position_from(Adjustment::Gearing, 0, stock);
        france.set_position_from(Adjustment::Suspension, 10, stock);
        france.tires = crate::drive::Tires::WetTarmac;
        settings.set_setup(None, DriveStage::France, france);
        let restored: Settings =
            serde_json::from_slice(&serde_json::to_vec(&settings).unwrap()).unwrap();
        assert_eq!(restored.saved_setup(None, DriveStage::France), Some(france));
        assert_eq!(france.ride_height_mm(), -49);
        assert_eq!(
            restored.saved_setup(None, DriveStage::Finland),
            Some(finland)
        );
        assert_eq!(
            restored.saved_setup(Some("stratos"), DriveStage::France),
            None
        );
    }

    #[test]
    fn rally_setups_keep_each_stage_and_round_trip_the_new_detent_ends() -> crate::Result<()> {
        let mut settings: Settings = serde_json::from_str(
            r#"{"sdk_setups":{"stratos":{"tires":"dry_tarmac","suspension":10}}}"#,
        )?;
        let stratos = Some("stratos");
        let france = DriveStage::France;
        let sweden = DriveStage::Sweden;
        let stock = france.default_car_setup(stratos, Default::default());
        assert_eq!(settings.saved_setup(stratos, france), Some(stock));
        assert_eq!(settings.saved_setup(stratos, sweden), None);
        assert_eq!(stock.ride_height_mm(), -24);
        assert_eq!(stock.position_from(Adjustment::Steering, stock), 5);

        let mut stratos_france = stock;
        stratos_france.set_position_from(Adjustment::Steering, 0, stock);
        settings.set_setup(stratos, france, stratos_france);
        let stock = sweden.default_206_setup();
        assert_eq!(stock.ride_height_mm(), 25);
        let mut sweden_206 = stock;
        sweden_206.set_position_from(Adjustment::Suspension, 0, stock);
        settings.set_setup(Some(crate::drive::DEFAULT_CAR), sweden, sweden_206);

        let restored: Settings = serde_json::from_slice(&serde_json::to_vec(&settings)?)?;
        assert_eq!(restored.saved_setup(stratos, france), Some(stratos_france));
        assert_eq!(restored.saved_setup(stratos, sweden), None);
        assert_eq!(restored.saved_setup(None, sweden), Some(sweden_206));
        assert_eq!(restored.saved_setup(None, france), Some(france.default_206_setup()));
        Ok(())
    }

    #[test]
    fn legacy_settings_use_the_default_setup_and_edits_survive_serialization() {
        let mut settings: Settings =
            serde_json::from_str(r#"{"language":1,"resolution":4}"#).unwrap();
        assert_eq!(
            settings.saved_setup(Some("stratos"), DriveStage::Finland),
            None
        );
        assert_eq!(settings.car_setup, CarSetup::default());
        assert_eq!(settings.car_setup.tires, crate::drive::Tires::DryGravel);
        assert_eq!(settings.car_setup.final_drive_percent(), 137.5);
        assert_eq!(settings.car_setup.spring_rate_percent(), 130.0);
        assert_eq!(settings.car_setup.ride_height_mm(), 0);
        assert_eq!(settings.car_setup.front_power_percent(), 50);
        assert_eq!(settings.car_setup.front_brake_percent(), 64);
        assert_eq!(settings.car_setup.brake_power_percent(), 160);
        assert_eq!(settings.car_setup.steering_rate_percent(), 91);
        for adjustment in Adjustment::ALL.into_iter().skip(1) {
            assert_eq!(
                settings.car_setup.position(adjustment),
                adjustment.last_position() / 2
            );
        }
        for (gearing, expected) in [
            (-15.0, 152.5),
            (-10.0, 145.0),
            (-7.5, 137.5),
            (-5.0, 130.0),
            (-2.5, 122.5),
            (0.0, 122.5),
            (10.0, 122.5),
        ] {
            let legacy: Settings =
                serde_json::from_value(serde_json::json!({ "car_setup": { "gearing": gearing } }))
                    .unwrap();
            assert_eq!(
                legacy
                    .saved_setup(None, DriveStage::Finland)
                    .unwrap()
                    .final_drive_percent(),
                expected
            );
        }
        for (saved, rate, height) in [
            (-15, 115.0, 25),
            (-10, 115.0, 25),
            (-6, 124.0, 10),
            (-5, 130.0, 0),
        ] {
            let setup: CarSetup =
                serde_json::from_value(serde_json::json!({ "suspension": saved })).unwrap();
            assert_eq!(setup.spring_rate_percent(), rate);
            assert_eq!(setup.ride_height_mm(), height);
        }
        settings.car_setup.adjust(Adjustment::Tires, 1);
        settings.car_setup.adjust(Adjustment::BrakeBias, -2);
        settings.car_setup.adjust(Adjustment::Gearing, -1);
        settings.car_setup.adjust(Adjustment::Suspension, 5);
        let mut stratos = CarSetup::default();
        stratos.adjust(Adjustment::Suspension, -1);
        settings.set_setup(Some("stratos"), DriveStage::Finland, stratos);
        let restored: Settings =
            serde_json::from_slice(&serde_json::to_vec(&settings).unwrap()).unwrap();
        assert_eq!(
            restored.saved_setup(Some("stratos"), DriveStage::Finland),
            Some(stratos)
        );
        assert_eq!(restored.saved_setup(Some("stratos"), DriveStage::France), None);
        assert_eq!(
            restored.saved_setup(Some("mini"), DriveStage::Finland),
            None
        );
        assert_eq!(restored.car_setup, settings.car_setup);
        assert_eq!(restored.car_setup.final_drive_percent(), 145.0);
        assert_eq!(restored.car_setup.ride_height_mm(), -25);
        assert_eq!(restored.resolution, 4);
    }

    #[test]
    fn aspect_ratio_switches_to_closest_resolution_and_preserves_legacy_json() {
        let legacy: Settings = serde_json::from_str(r#"{"language":1,"resolution":4}"#).unwrap();
        assert_eq!(legacy.aspect_ratio, 0);
        assert_eq!(legacy.resolution_size(), (1600, 1200));

        let mut settings = legacy;
        settings.set_aspect_ratio(2);
        assert_eq!(ASPECT_RATIOS[settings.aspect_ratio].label, "16:9");
        assert_eq!(settings.resolution_size(), (1920, 1080));

        settings.set_aspect_ratio(3);
        assert_eq!(ASPECT_RATIOS[settings.aspect_ratio].label, "21:9");
        assert_eq!(settings.resolution_size(), (2560, 1080));

        settings.set_aspect_ratio(4);
        assert_eq!(ASPECT_RATIOS[settings.aspect_ratio].label, "32:9");
        assert_eq!(settings.resolution_size(), (3840, 1080));

        let fresh = Settings::default();
        assert_eq!(ASPECT_RATIOS[fresh.aspect_ratio].label, "16:9");
        assert_eq!(fresh.resolution_size(), (1280, 720));
    }

    #[test]
    fn view_distances_expose_effective_ranges_and_infinite_mode() {
        assert_eq!(VIEW_DISTANCES[0].label(), "145 m");
        assert_eq!(VIEW_DISTANCES[2].label(), "280 m");
        assert_eq!(VIEW_DISTANCES[5], ViewDistance::Infinite);
        assert_eq!(VIEW_DISTANCES[5].label(), "∞");
        assert_eq!(VIEW_DISTANCES[5].fog_range(), [0.0, 0.0]);
        assert_eq!(VIEW_DISTANCES[5].scenery_distance(), None);
        assert!(VIEW_DISTANCES[5].camera_z_far() >= 5000.0);

        for distance in &VIEW_DISTANCES[..5] {
            let [start, end] = distance.fog_range();
            assert!(start > 0.0 && end > start);
            assert!(distance.camera_z_far() >= end);
            assert!(distance.scenery_distance().unwrap() >= end);
        }
    }

    #[test]
    fn first_stage_of_all_eight_rallies_is_playable_with_independent_setups() {
        let new_rallies = [
            (1, DriveStage::Greece, "SetupRep/1024/greDay1.bfl", false),
            (4, DriveStage::Australia, "SetupRep/1024/ausDay1.bfl", false),
            (5, DriveStage::Kenya, "SetupRep/1024/kenDay1.bfl", false),
            (6, DriveStage::Italy, "SetupRep/1024/itaDay1.bfl", true),
            (7, DriveStage::Uk, "SetupRep/1024/ukDay1.bfl", false),
        ];
        for country in 0..COUNTRIES.len() {
            let selection = Selection {
                country,
                stage: 0,
                ..Selection::default()
            };
            assert!(
                selection.drive_stage(0).is_some(),
                "ES1 du pays {country} doit être raccordée"
            );
        }
        let mut settings = Settings::default();
        let finland_before = settings.saved_setup(None, DriveStage::Finland).unwrap();
        let france_before = settings.saved_setup(None, DriveStage::France).unwrap();
        let sweden_before = settings.saved_setup(None, DriveStage::Sweden).unwrap();

        for (country, stage, expected_pack, tarmac) in new_rallies {
            let mut selection = Selection {
                country,
                stage: 0,
                mode: 0x0f,
                ..Selection::default()
            };
            assert_eq!(selection.drive_stage(0), Some(stage));
            if country == 1 {
                assert_eq!(selection.drive_stage(1), Some(DriveStage::Greece2));
            } else {
                assert_eq!(selection.drive_stage(1), None);
            }
            assert!(selection.playable());
            assert_eq!(selection.service_pack(), expected_pack);
            selection.mode = 0x10;
            assert!(selection.playable());
            selection.mode = 0x0d;
            assert_eq!(selection.playable(), country == 1);
            selection.mode = 0x0f;
            selection.stage = 1;
            assert_eq!(selection.playable(), country == 1);

            let stock_206 = stage.default_206_setup();
            let stock_stratos = stage.default_car_setup(Some("stratos"), Default::default());
            if tarmac {
                assert_eq!(stock_206, DriveStage::France.default_206_setup());
                assert_eq!(
                    stock_stratos,
                    DriveStage::France.default_car_setup(Some("stratos"), Default::default())
                );
            } else {
                assert_eq!(stock_206, DriveStage::Finland.default_206_setup());
            }

            let mut edited = stock_206;
            edited.set_position_from(Adjustment::Steering, 1, stock_206);
            settings.set_setup(None, stage, edited);
        }

        let restored: Settings =
            serde_json::from_slice(&serde_json::to_vec(&settings).unwrap()).unwrap();
        assert_eq!(
            restored.saved_setup(None, DriveStage::Finland),
            Some(finland_before)
        );
        assert_eq!(
            restored.saved_setup(None, DriveStage::France),
            Some(france_before)
        );
        assert_eq!(
            restored.saved_setup(None, DriveStage::Sweden),
            Some(sweden_before)
        );
        for (_, stage, _, _) in new_rallies {
            let stock = stage.default_206_setup();
            let mut expected = stock;
            expected.set_position_from(Adjustment::Steering, 1, stock);
            assert_eq!(restored.saved_setup(None, stage), Some(expected));
        }
    }

    #[test]
    fn hdr_settings_preserve_legacy_json_clamp_and_menu_rows() {
        let legacy: Settings = serde_json::from_str(r#"{"language":1,"resolution":2}"#).unwrap();
        assert_eq!(legacy.hdr_mode, 0);
        assert_eq!(legacy.hdr_peak, 0);
        assert_eq!(legacy.hdr_paper_white, 0);
        assert_eq!(legacy.hdr_ui_nits, 0);
        assert!(legacy.rt_reflections);
        let cfg = legacy.hdr_config();
        assert_eq!(cfg.mode, crate::gfx::HdrMode::Auto);
        assert_eq!(cfg.peak_nits, None);
        assert_eq!(cfg.scene_paper_white_nits, None);
        assert_eq!(cfg.ui_paper_white_nits, None);

        // Out-of-range indices clamp safely in hdr_config() and row rendering.
        let oob = Settings {
            hdr_mode: 99,
            hdr_peak: 99,
            hdr_paper_white: 99,
            hdr_ui_nits: 99,
            ..Settings::default()
        };
        let oob_cfg = oob.hdr_config();
        assert_eq!(oob_cfg.mode, crate::gfx::HdrMode::Off);
        assert_eq!(oob_cfg.peak_nits, Some(1000.0));
        assert_eq!(oob_cfg.scene_paper_white_nits, Some(300.0));
        assert_eq!(oob_cfg.ui_paper_white_nits, Some(300.0));

        let mut menu_labels = vec![String::new(); 0x200];
        menu_labels[0x67] = "Retour".to_owned();
        menu_labels[0x133] = "Non".to_owned();
        menu_labels[0x134] = "Oui".to_owned();
        menu_labels[0x1b4] = "Détail".to_owned();
        menu_labels[0x1d1] = "Résolution".to_owned();
        menu_labels[0x1d3] = "Vue".to_owned();
        let text = Strings {
            menu: menu_labels,
            race: Vec::new(),
            service: Vec::new(),
            credits: String::new(),
        };
        let rally = Selection::default();
        let adv = rows(Page::GraphicsAdvanced, &text, &legacy, &rally);
        assert_eq!(adv.len(), 11);
        assert!(matches!(adv[0].action, Some(Action::Change(Setting::AspectRatio, _))));
        assert!(matches!(adv[1].action, Some(Action::Change(Setting::Resolution, _))));
        assert!(matches!(adv[2].action, Some(Action::Change(Setting::View, _))));
        assert_eq!(adv[3].label, "Heure du jour");
        assert!(matches!(
            adv[3].action,
            Some(Action::Change(Setting::TimeOfDay, 8))
        ));
        assert_eq!(adv[4].label, "HDR");
        assert!(matches!(adv[4].action, Some(Action::Open(Page::Hdr))));
        assert_eq!(adv[5].label, "Reflets Ray Tracing");
        assert!(matches!(adv[5].action, Some(Action::Change(Setting::RtReflections, 2))));
        assert_eq!(adv[6].label, "Effets de lentille");
        assert!(matches!(adv[6].action, Some(Action::Change(Setting::LensEffects, 2))));
        assert!(legacy.lens_effects);
        assert_eq!(adv[7].label, "FOV Cockpit");
        assert!(matches!(
            adv[7].action,
            Some(Action::Change(Setting::CockpitFov, 7))
        ));
        assert_eq!(adv[8].label, "Mouvement tête");
        assert!(matches!(
            adv[8].action,
            Some(Action::Change(Setting::CockpitHeadMotion, 3))
        ));
        assert_eq!(legacy.cockpit_fov_degrees(), 64);
        assert!((legacy.cockpit_fov_rad() - 64.0_f32.to_radians()).abs() < 1e-5);
        assert_eq!(legacy.cockpit_head_motion_percent(), 100);
        assert!((legacy.cockpit_head_motion_scale() - 1.0).abs() < 1e-5);
        assert_eq!(Page::Hdr.title_text(&text.menu), "HDR");
        assert_eq!(legacy.time_of_day, 0);
        assert_eq!(Settings::default().view_distance(), ViewDistance::Infinite);

        for lang in 0..5 {
            let mut s = Settings::default();
            s.language = lang;
            s.hdr_peak = 2; // 400 nits
            s.hdr_paper_white = 5; // 200 nits
            s.hdr_ui_nits = 4; // 150 nits
            let hdr_rows = rows(Page::Hdr, &text, &s, &rally);
            assert_eq!(hdr_rows.len(), 5);
            assert_eq!(hdr_rows[1].value.as_deref(), Some("400 nits"));
            assert_eq!(hdr_rows[2].value.as_deref(), Some("200 nits"));
            assert_eq!(hdr_rows[3].value.as_deref(), Some("150 nits"));
            for row in &hdr_rows {
                assert!(!row.label.contains('²'));
                if let Some(v) = &row.value {
                    assert!(!v.contains('²'));
                }
            }
        }
    }

    #[test]
    fn binaural_label_covers_all_five_languages() {
        assert_eq!(binaural_label(0), "Headphones 3D (HRTF)");
        assert_eq!(binaural_label(1), "Casque 3D (HRTF)");
        assert_eq!(binaural_label(2), "Auriculares 3D (HRTF)");
        assert_eq!(binaural_label(3), "Cuffie 3D (HRTF)");
        assert_eq!(binaural_label(4), "3D-Kopfhörer (HRTF)");
    }

    #[test]
    fn legacy_setups_migrate_transparently_into_unified_btreemap() {
        let stock_fr = DriveStage::France.default_206_setup();
        let mut custom_fr = stock_fr;
        custom_fr.set_position_from(Adjustment::BrakePower, 4, stock_fr);
        let stock_stratos = DriveStage::Greece.default_car_setup(Some("stratos"), Default::default());
        let mut custom_stratos = stock_stratos;
        custom_stratos.set_position_from(Adjustment::Gearing, 1, stock_stratos);
        let json = serde_json::json!({
            "france_206_setup": custom_fr,
            "stratos_setups": { "greece": custom_stratos },
            "sdk_setups": { "mini": custom_stratos }
        });
        let loaded = Settings::from_json_bytes(&serde_json::to_vec(&json).unwrap()).unwrap();
        assert_eq!(
            loaded
                .saved_setup(None, DriveStage::France)
                .unwrap()
                .position_from(Adjustment::BrakePower, stock_fr),
            4
        );
        assert_eq!(
            loaded
                .saved_setup(Some("stratos"), DriveStage::Greece)
                .unwrap()
                .position_from(Adjustment::Gearing, stock_stratos),
            1
        );
        assert_eq!(
            loaded
                .saved_setup(Some("mini"), DriveStage::Finland)
                .unwrap()
                .position_from(Adjustment::Gearing, CarSetup::default()),
            1
        );
        // Round-trip via unified `setups` map.
        let bytes = serde_json::to_vec(&loaded).unwrap();
        let round_trip = Settings::from_json_bytes(&bytes).unwrap();
        assert_eq!(
            round_trip
                .saved_setup(None, DriveStage::France)
                .unwrap()
                .position_from(Adjustment::BrakePower, stock_fr),
            4
        );
        assert_eq!(
            round_trip
                .saved_setup(Some("stratos"), DriveStage::Greece)
                .unwrap()
                .position_from(Adjustment::Gearing, stock_stratos),
            1
        );
    }

    #[test]
    fn championship_progresses_across_eight_countries_and_awards_wrc_points() {
        let mut champ = ChampionshipSave::new(
            Selection::default(),
            CarSetup::default(),
            "Driver",
            "Peugeot 206 WRC",
        );
        assert_eq!(champ.rally.mode, 0x0c);
        assert_eq!(champ.rally.country, CHAMPIONSHIP_COUNTRIES[0]);
        assert!(champ.rally.playable());
        champ.award_rally_points(&[
            ("Driver".into(), "Peugeot 206 WRC".into(), true),
            ("Colin McRae".into(), "Ford Focus WRC".into(), false),
            ("Richard Burns".into(), "Subaru Impreza WRC".into(), false),
        ]);
        assert_eq!(champ.standings[0].driver, "Driver");
        assert_eq!(champ.standings[0].points, 10);
        assert_eq!(champ.standings[1].points, 6);
        assert_eq!(champ.standings[2].points, 4);
        for expected_round in 1..CHAMPIONSHIP_COUNTRIES.len() {
            assert!(champ.advance_round());
            assert_eq!(champ.round, expected_round);
            assert_eq!(champ.rally.country, CHAMPIONSHIP_COUNTRIES[expected_round]);
            assert!(champ.rally.playable());
        }
        assert!(!champ.advance_round());
        assert!(champ.finished);
    }
}
