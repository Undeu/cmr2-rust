use std::{collections::BTreeMap, fs, io, path::PathBuf};

use macroquad::prelude::KeyCode;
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
    GraphicsDetail,
    Sound,
    Controls,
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
            Self::GraphicsDetail => 0x1b4,
            Self::Sound => 0x15,
            Self::Controls => 0x18,
            Self::Records => 0x16,
            Self::RecordTable => 0x82,
            Self::Credits => 0x34,
            Self::Quit => 0x03,
        }
    }

    pub fn horizontal(self) -> bool {
        matches!(
            self,
            Self::Language
                | Self::Main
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
    Car(usize),
    Livery(usize),
    Country(usize),
    Stage(usize),
    RecordTable(usize),
    PlayVideo,
    Drive,
    SaveService,
    LoadService,
    Change(Setting, usize),
    ChangeSetup(Adjustment),
    SdkCar(usize),
    Bind(usize),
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
    Fullscreen,
    Resolution,
    Units,
    Dash,
    View,
    Weather,
    Transmission,
    Difficulty,
}

pub const RESOLUTIONS: [(u32, u32); 5] = [
    (640, 480),
    (960, 720),
    (1024, 768),
    (1280, 960),
    (1600, 1200),
];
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

#[derive(Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    pub language: usize,
    pub fullscreen: bool,
    pub resolution: usize,
    pub miles: bool,
    pub dash: usize,
    pub view: usize,
    pub music: usize,
    pub effects: usize,
    pub copilot: usize,
    pub profiles: Vec<String>,
    pub active: Option<usize>,
    pub bindings: Vec<Option<String>>,
    pub best: Vec<Record>,
    pub car_setup: CarSetup,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub service_save: Option<ServiceSave>,
    #[serde(skip_serializing_if = "Option::is_none")]
    france_206_setup: Option<CarSetup>,
    #[serde(skip_serializing_if = "Option::is_none")]
    sweden_206_setup: Option<CarSetup>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    sdk_setups: BTreeMap<String, CarSetup>,
}

#[derive(Serialize, Deserialize, Clone)]
pub struct Record {
    pub name: String,
    pub mode: usize,
    pub time: f32,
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
            resolution: if cfg!(feature = "demo") { 1 } else { 3 },
            miles: false,
            dash: 0,
            view: 2,
            music: 7,
            effects: 8,
            copilot: 8,
            profiles: Vec::new(),
            active: None,
            bindings: vec![None; DEFAULT_KEYS.len()],
            best: Vec::new(),
            car_setup: CarSetup::default(),
            service_save: None,
            france_206_setup: None,
            sweden_206_setup: None,
            sdk_setups: BTreeMap::new(),
        }
    }
}

impl Settings {
    pub fn saved_setup(&self, id: Option<&str>, stage: DriveStage) -> Option<CarSetup> {
        match id {
            Some(id) => self
                .sdk_setups
                .get(id)
                .map(|setup| setup.fit_range(CarSetup::default())),
            None => {
                let stock = stage.default_206_setup();
                let setup = match stage {
                    DriveStage::France => self.france_206_setup.unwrap_or(stock),
                    DriveStage::Sweden => self.sweden_206_setup.unwrap_or(stock),
                    DriveStage::Finland => self.car_setup,
                };
                Some(setup.fit_range(stock))
            }
        }
    }

    pub fn set_setup(&mut self, id: Option<&str>, stage: DriveStage, setup: CarSetup) {
        match id {
            Some(id) => {
                self.sdk_setups.insert(id.to_owned(), setup);
            }
            None if stage == DriveStage::France => self.france_206_setup = Some(setup),
            None if stage == DriveStage::Sweden => self.sweden_206_setup = Some(setup),
            None => self.car_setup = setup,
        }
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
                serde_json::from_slice(&bytes)
                    .inspect_err(|error| eprintln!("{} : {error}", path.display()))
                    .ok()
            })
            .unwrap_or_default();
        settings.language = settings.language.min(4);
        settings.resolution = settings.resolution.min(RESOLUTIONS.len() - 1);
        settings.dash = settings.dash.min(2);
        settings.view = settings.view.min(2);
        settings.music = settings.music.min(10);
        settings.effects = settings.effects.min(10);
        settings.copilot = settings.copilot.min(10);
        settings.bindings.resize(DEFAULT_KEYS.len(), None);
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

#[derive(Clone, Serialize, Deserialize)]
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
            (2, 0) if !cfg!(feature = "demo") => Some(DriveStage::France),
            (3, 0) if !cfg!(feature = "demo") => Some(DriveStage::Sweden),
            _ => None,
        }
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
        if cfg!(feature = "demo") {
            return None;
        }
        match CARS.get(self.car)?.0 {
            "strts" => Some("stratos"),
            "mini" => Some("mini"),
            _ => None,
        }
    }

    pub fn playable(&self) -> bool {
        self.drive_stage(self.stage).is_some()
            && (self.car == 5 || self.vehicle_package().is_some())
            && self.livery == 0
            && self.players == 1
            && matches!(self.mode, 0x0f | 0x10)
    }

    pub fn resumable(&self) -> bool {
        self.playable() && self.weather < 10 && self.transmission < 2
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
            row(0x0f, Some(Mode(0x0f, P::Transmission))),
            row(0x10, Some(Mode(0x10, P::Transmission))),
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
        P::Load => vec![dim(0x20d), back()],
        P::Difficulty => (0..3)
            .map(|i| row(0xd0 + i, Some(Change(S::Difficulty, 3))))
            .collect(),
        P::Players => (0..4)
            .map(|i| row(0xc5 + i, Some(Players(i + 1))))
            .collect(),
        P::Class => vec![row(0xe8, Some(Class(0))), row(0xe9, Some(Class(1)))],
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
        P::Country => COUNTRIES
            .iter()
            .enumerate()
            .map(|(i, _)| row(0x27 + i, Some(Country(i))))
            .collect(),
        P::Stage => (0..COUNTRIES[select.country].1)
            .map(|i| Row::new(format!("{:02}", i + 1), Some(Stage(i))))
            .collect(),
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
            .map(|i| Row::new(&text.service[i], None))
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
            let (width, height) = RESOLUTIONS[settings.resolution];
            vec![
                change(
                    0x1d1,
                    format!("{width} × {height}"),
                    S::Resolution,
                    RESOLUTIONS.len(),
                ),
                change(
                    0x1d3,
                    format!("{} m", [145, 210, 280][settings.view]),
                    S::View,
                    3,
                ),
                open(0x1b4, P::GraphicsDetail),
                back(),
            ]
        }
        P::GraphicsDetail => vec![dim(0x1b8), dim(0x1b7), dim(0x1b6), back()],
        P::Sound => vec![
            change(0x5e, volume(settings.music), S::Music, 11),
            change(0x5f, volume(settings.effects), S::Effects, 11),
            change(0x60, volume(settings.copilot), S::Copilot, 11),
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
            .chain([back()])
            .collect(),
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
            assert_eq!(stages.len(), count);
            for (i, row) in stages.iter().enumerate() {
                assert_eq!(row.label, format!("{:02}", i + 1));
                assert!(matches!(row.action, Some(Action::Stage(index)) if index == i));
            }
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
            let available = car == 5 || !cfg!(feature = "demo");
            assert_eq!(
                selection.vehicle_package(),
                if available { id } else { None }
            );
            for mode in [0x0f, 0x10] {
                selection.mode = mode;
                assert_eq!(selection.playable(), available);
                let start = rows(Page::ServiceStart, &text, &Settings::default(), &selection);
                assert_eq!(matches!(start[0].action, Some(Action::Drive)), available);
            }
            selection.stage = 1;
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
            assert_eq!(selection.playable(), !cfg!(feature = "demo"));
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
            assert_eq!(selection.playable(), !cfg!(feature = "demo"));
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
        assert_eq!(france.final_drive_percent(), 152.5);
        assert_eq!(france.spring_rate_percent(), 100.0);
        assert_eq!(france.ride_height_mm(), -32);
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
        for (level, ratio) in [167.5, 160.0, 152.5, 145.0, 137.5].into_iter().enumerate() {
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
        assert_eq!(france.ride_height_mm(), -52);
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
        assert_eq!(
            restored.saved_setup(Some("mini"), DriveStage::Finland),
            None
        );
        assert_eq!(restored.car_setup, settings.car_setup);
        assert_eq!(restored.car_setup.final_drive_percent(), 145.0);
        assert_eq!(restored.car_setup.ride_height_mm(), -25);
        assert_eq!(restored.resolution, 4);
    }
}
