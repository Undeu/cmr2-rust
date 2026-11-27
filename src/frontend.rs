mod assets;
mod codriver;
mod flags;
mod media;
mod menu;
mod race;
mod service;
mod setup;
mod view;

use std::path::{Path, PathBuf};

use macroquad::prelude::*;
use rodio::Sink;

use crate::gamepad::{Button, Gamepads, PadInput};
use crate::{Result, drive};
use assets::{Assets, EUROPE, Strings};
use media::{Media, poll_audio};
use menu::{
    Action, KEY_CODES, Page, RESOLUTIONS, Record, Row, Selection, ServiceSave, Setting, Settings,
    rows,
};
use setup::{Hit as SetupHit, SetupView};
use view::{CAROUSEL_SCALE, CAROUSEL_SPACING, Canvas, Frame, View};

pub use assets::{export, validate};
pub use race::{FinishInput, RaceInput, RaceOverlay, Telemetry};

pub struct RaceResult {
    pub time: f32,
    pub splits: Vec<f32>,
}

pub fn run(game: &Path, skip_intro: bool) -> Result<()> {
    run_window(game, skip_intro, Launch::Menu)
}

pub fn run_drive(
    game: &Path,
    car: Option<String>,
    manual: bool,
    stage: drive::Stage,
) -> Result<()> {
    run_window(game, true, Launch::Drive { car, manual, stage })
}

pub(crate) fn run_map(
    game: &Path,
    folder: PathBuf,
    timed: bool,
    checkpoint: usize,
    car: Option<String>,
) -> Result<()> {
    run_window(
        game,
        true,
        Launch::Map {
            folder,
            timed,
            checkpoint,
            car,
        },
    )
}

pub fn run_sdk(game: &Path) -> Result<()> {
    run_window(game, true, Launch::Sdk)
}

enum Launch {
    Menu,
    Drive {
        car: Option<String>,
        manual: bool,
        stage: drive::Stage,
    },
    Map {
        folder: PathBuf,
        timed: bool,
        checkpoint: usize,
        car: Option<String>,
    },
    Sdk,
}

fn run_window(game: &Path, skip_intro: bool, launch: Launch) -> Result<()> {
    validate_layout(game)?;
    let game = game.to_owned();
    let first_launch = !Settings::path().is_file();
    let mut settings = Settings::load();
    if std::env::var_os("CMR2_SERVICE_REVIEW").is_some() {
        settings.fullscreen = false;
        settings.language = 1;
    }
    let (width, height) = RESOLUTIONS[settings.resolution];
    let conf = Conf {
        window_title: if cfg!(feature = "demo") {
            "Colin McRae Rally 2.0 — Démo"
        } else {
            "Colin McRae Rally 2.0"
        }
        .to_owned(),
        window_width: width as i32,
        window_height: height as i32,
        window_resizable: true,
        high_dpi: true,
        fullscreen: settings.fullscreen,
        sample_count: if cfg!(feature = "demo") { 1 } else { 4 },
        ..Default::default()
    };
    macroquad::Window::from_config(conf, async move {
        prevent_quit();
        if let Err(error) = frontend(&game, settings, skip_intro, first_launch, launch).await {
            #[cfg(feature = "demo")]
            crate::demo::report_error(&error.to_string());
            #[cfg(not(feature = "demo"))]
            eprintln!("Interface Colin McRae Rally 2.0 : {error}");
            std::process::exit(1);
        }
    });
    Ok(())
}

fn validate_layout(game: &Path) -> Result<()> {
    if !game.join(assets::MENU).is_file() {
        return Err(format!("Installation PC introuvable dans {}", game.display()).into());
    }
    Ok(())
}

fn confirm() -> bool {
    is_key_pressed(KeyCode::Enter) || is_key_pressed(KeyCode::KpEnter)
}

fn cancel() -> bool {
    is_key_pressed(KeyCode::Escape) || is_key_pressed(KeyCode::Backspace)
}

fn skip(pad: &PadInput) -> bool {
    is_quit_requested()
        || confirm()
        || cancel()
        || pad.pressed(Button::South)
        || pad.pressed(Button::East)
        || pad.pressed(Button::Start)
        || is_key_pressed(KeyCode::Space)
        || is_mouse_button_pressed(MouseButton::Left)
}

async fn hold(seconds: f64, pads: &mut Gamepads, draw: impl Fn()) {
    let end = get_time() + seconds;
    while get_time() < end && !skip(&pads.poll()) {
        draw();
        next_frame().await;
    }
}

async fn boot(
    game: &Path,
    view: &View,
    media: &Media,
    volume: f32,
    prompt: &str,
    pads: &mut Gamepads,
) {
    hold(2.3, pads, || view.legal()).await;
    hold(1.4, pads, || {
        clear_background(BLACK);
        Canvas::menu().sprite(&view.bink, Rect::new(240.0, 160.0, 160.0, 160.0), WHITE);
    })
    .await;
    for file in ["cm.bik", "intro.bik"] {
        if is_quit_requested() {
            return;
        }
        if let Err(error) = media
            .video(&game.join("FrontEnd/Videos").join(file), 0, volume, || {
                skip(&pads.poll())
            })
            .await
        {
            eprintln!("{file} : {error}");
        }
        // A skip applies to the current screen only.
        next_frame().await;
    }
    while !skip(&pads.poll()) {
        view.title(prompt);
        next_frame().await;
    }
    next_frame().await;
}

struct Menu {
    page: Page,
    index: usize,
    path: Vec<(Page, usize)>,
    rally: Selection,
    sdk_car: usize,
    name: String,
    bind: Option<usize>,
    service_zoom: bool,
    setup_draft: Option<drive::CarSetup>,
    changed: f32,
    slide: f32,
    message: Option<String>,
}

impl Menu {
    fn new(page: Page) -> Self {
        Self {
            page,
            index: page.initial(),
            path: Vec::new(),
            rally: Selection::default(),
            sdk_car: 0,
            name: String::new(),
            bind: None,
            service_zoom: false,
            setup_draft: None,
            changed: get_time() as f32,
            slide: 0.0,
            message: None,
        }
    }

    fn show(&mut self, page: Page, index: usize) {
        self.setup_draft = None;
        self.page = page;
        self.index = index;
        self.changed = get_time() as f32;
        self.slide = 0.0;
        self.message = None;
    }

    fn open(&mut self, page: Page) {
        self.path.push((self.page, self.index));
        let index = match page {
            Page::Cars if self.rally.class > 0 => 0,
            Page::Stage => self.rally.stage,
            Page::Country => self.rally.country,
            Page::Transmission => self.rally.transmission,
            Page::Weather => self.rally.weather,
            Page::Difficulty => self.rally.difficulty,
            _ => page.initial(),
        };
        if page == Page::Name {
            self.name.clear();
        }
        self.show(page, index);
    }

    fn back(&mut self) {
        if let Some((page, index)) = self.path.pop() {
            self.show(page, index);
        } else if self.page == Page::Main {
            self.open(Page::Quit);
        } else if self.page == Page::Language {
            self.show(Page::Main, Page::Main.initial());
        }
    }

    fn show_service_tab(&mut self, page: Page) {
        if page != self.page {
            self.show(
                page,
                if page == Page::ServiceExit {
                    1
                } else if page == Page::Weather {
                    self.rally.weather
                } else {
                    0
                },
            );
        }
    }

    fn slide(&self, now: f32) -> f32 {
        self.slide * (1.0 - (now - self.changed) / 0.20).clamp(0.0, 1.0).powi(3)
    }
}

fn frontend_rows(
    menu: &Menu,
    text: &Strings,
    settings: &Settings,
    sdk_cars: Option<&[(Option<String>, String)]>,
    setup: Option<&SetupView>,
) -> Vec<Row> {
    match menu.page {
        Page::Sdk => sdk_cars
            .expect("SDK catalogue")
            .iter()
            .enumerate()
            .map(|(index, (_, name))| Row::new(name.as_str(), Some(Action::SdkCar(index))))
            .collect(),
        Page::SdkCar => vec![
            Row::new(&text.service[0x3c], Some(Action::Drive)),
            Row::new(&text.service[0x47], Some(Action::Open(Page::Setup))),
            Row::new(&text.menu[0x67], Some(Action::Back)),
        ],
        page => {
            let mut list = rows(page, text, settings, &menu.rally);
            if page == Page::Setup && setup.is_some_and(|view| !view.adjustable_power_split()) {
                list.retain(|row| {
                    !matches!(
                        row.action,
                        Some(Action::ChangeSetup(drive::Adjustment::PowerSplit))
                    )
                });
            }
            list
        }
    }
}

fn save(config: &Settings) {
    if let Err(error) = config.save() {
        eprintln!("Sauvegarde des options : {error}");
    }
}

fn adjust(value: usize, direction: i32, count: usize) -> usize {
    (value as i32 + direction).rem_euclid(count as i32) as usize
}

fn change(config: &mut Settings, menu: &mut Menu, setting: Setting, count: usize, direction: i32) {
    let step = |value| adjust(value, direction, count);
    match setting {
        Setting::Fullscreen => {
            config.fullscreen = !config.fullscreen;
            set_fullscreen(config.fullscreen);
        }
        Setting::Resolution => {
            config.resolution = step(config.resolution);
            let (width, height) = RESOLUTIONS[config.resolution];
            if !config.fullscreen {
                request_new_screen_size(width as f32, height as f32);
            }
        }
        Setting::Units => config.miles = !config.miles,
        Setting::Dash => config.dash = step(config.dash),
        Setting::View => config.view = step(config.view),
        Setting::Music => config.music = step(config.music),
        Setting::Effects => config.effects = step(config.effects),
        Setting::Copilot => config.copilot = step(config.copilot),
        Setting::Weather => {
            menu.rally.weather = menu.index;
            return;
        }
        Setting::Difficulty => {
            menu.rally.difficulty = menu.index;
            menu.open(Page::Class);
        }
        Setting::Transmission => {
            menu.rally.transmission = menu.index;
            menu.open(if cfg!(feature = "demo") {
                Page::Weather
            } else {
                Page::Country
            });
        }
    }
    save(config);
}

fn select_row(menu: &mut Menu, list: &[menu::Row], direction: i32, view: &View) {
    let from = menu.index;
    let to = adjust(from, direction, list.len());
    menu.index = to;
    menu.changed = get_time() as f32;
    menu.message = None;
    if menu.page.horizontal() {
        let previous = if direction > 0 { from } else { to };
        menu.slide = direction as f32
            * (view.big.width(&list[previous].label.to_lowercase()) * CAROUSEL_SCALE
                + CAROUSEL_SPACING);
    }
}

fn play_effect(media: &Media, effects: &[Vec<u8>; 4], id: usize, volume: usize) {
    if volume > 0
        && let Some(sink) = media.play(effects[id].clone(), volume as f32 / 10.0, false)
    {
        sink.detach();
    }
}

async fn frontend(
    game: &Path,
    mut config: Settings,
    skip_intro: bool,
    first_launch: bool,
    launch: Launch,
) -> Result<()> {
    let mut pads = Gamepads::new();
    let mut assets = Assets::new(game);
    let view = View::load(&mut assets)?;
    let mut text = assets.strings(config.language)?;
    #[cfg(not(feature = "demo"))]
    if let Some(output) = std::env::var_os("CMR2_SERVICE_REVIEW") {
        service_review(
            game,
            &view,
            &mut assets,
            &text,
            &config,
            std::path::Path::new(&output),
        )
        .await?;
        return Ok(());
    }
    let media = Media::new();
    let sdk_cars = match launch {
        Launch::Menu => None,
        Launch::Drive {
            car: id,
            manual,
            stage,
        } => {
            let mut overlay =
                RaceOverlay::new(game, &mut assets, &view, &text, &config, &media, None)?;
            overlay.manual = manual;
            drive::run_frontend(
                game,
                overlay,
                config.saved_setup(id.as_deref(), stage),
                &mut pads,
                false,
                id.as_deref(),
                stage,
            )
            .await?;
            return Ok(());
        }
        Launch::Map {
            folder,
            timed,
            checkpoint,
            car,
        } => {
            let mut overlay =
                RaceOverlay::new(game, &mut assets, &view, &text, &config, &media, None)?;
            overlay.manual = true;
            drive::run_map(
                game,
                overlay,
                config.saved_setup(car.as_deref(), drive::Stage::Finland),
                &mut pads,
                car.as_deref(),
                &folder,
                timed,
                checkpoint,
            )
            .await?;
            return Ok(());
        }
        Launch::Sdk => {
            let mut cars = vec![(None, "Peugeot 206 WRC".to_owned())];
            cars.extend(
                drive::catalog()?
                    .into_iter()
                    .map(|(id, name)| (Some(id), name)),
            );
            Some(cars)
        }
    };
    let sdk = sdk_cars.is_some();
    let effects = [
        assets.sound("move.wav")?,
        assets.sound("select.wav")?,
        assets.sound("back.wav")?,
        assets.sound("error.wav")?,
    ];
    if !skip_intro {
        boot(
            game,
            &view,
            &media,
            config.music as f32 / 10.0,
            &text.menu[0x121],
            &mut pads,
        )
        .await;
    }
    let mut pending_music = None;
    let mut music: Option<Sink> = None;
    if cfg!(feature = "demo") {
        if let Ok(bytes) = std::fs::read(game.join("Sounds/Music/select1.ogg")) {
            music = media.play(bytes, config.music as f32 / 10.0, true);
        }
    } else if !sdk {
        pending_music = media.audio(&game.join("Sounds/Music/select1.adp")).ok();
    }
    let started = get_time() as f32;
    let initial = if sdk {
        Page::Sdk
    } else if first_launch && !skip_intro {
        Page::Language
    } else {
        Page::Main
    };
    let mut menu = Menu::new(initial);
    let mut setup_view: Option<SetupView> = None;
    while !is_quit_requested() {
        let pad = pads.poll();
        if let Some(audio) = poll_audio(&mut pending_music) {
            music = media.play(audio, config.music as f32 / 10.0, true);
        }
        if let Some(music) = &music {
            music.set_volume(config.music as f32 / 10.0);
        }

        let car = sdk_cars.as_ref().map_or_else(
            || menu.rally.vehicle_package(),
            |cars| cars[menu.sdk_car].0.as_deref(),
        );
        let setup_stage = if sdk {
            drive::Stage::Finland
        } else {
            menu.rally.drive_stage(menu.rally.stage).unwrap_or_default()
        };
        let in_setup = menu.page == Page::Setup;
        let in_service = !sdk && service::contains(menu.page);
        if !in_service && !in_setup {
            setup_view = None;
        }
        if (in_setup || (menu.page == Page::Parts && menu.rally.playable())) && setup_view.is_none()
        {
            match SetupView::load(
                &mut assets,
                game,
                car,
                setup_stage,
                config.saved_setup(car, setup_stage),
            ) {
                Ok(view) => setup_view = Some(view),
                Err(error) => {
                    if in_service {
                        menu.show_service_tab(Page::Weather);
                    } else {
                        menu.back();
                    }
                    menu.message = Some(error.to_string());
                    next_frame().await;
                    continue;
                }
            }
        }
        let list = frontend_rows(
            &menu,
            &text,
            &config,
            sdk_cars.as_deref(),
            setup_view.as_ref(),
        );
        menu.index = menu.index.min(list.len() - 1);
        let active_setup = || {
            config
                .saved_setup(car, setup_stage)
                .unwrap_or_else(|| setup_view.as_ref().expect("setup view").default_setup())
        };
        let clicked = is_mouse_button_pressed(MouseButton::Left) && menu.page != Page::Credits;
        let clicked_row = (clicked && !in_setup)
            .then(|| {
                if in_service {
                    service::page_row_at(menu.page, Canvas::service().pointer(), list.len())
                        .map(|index| (index, 1))
                } else {
                    view.clicked(menu.page, &list, menu.index, menu.slide(get_time() as f32))
                }
            })
            .flatten();
        if menu.bind.is_none()
            && let Some((index, _)) = clicked_row
        {
            menu.index = index;
        }
        let mut clicked_action = (clicked && in_service)
            .then(|| {
                service::tab_at(
                    &view,
                    config.language,
                    Canvas::service().pointer(),
                    menu.rally.playable(),
                    menu.rally.mode == 0x0c,
                )
            })
            .flatten()
            .map(Action::Open);
        if menu.page == Page::ServiceStart && is_key_pressed(KeyCode::F5) {
            clicked_action = Some(Action::PlayVideo);
        }
        if clicked && menu.page == Page::Weather && !Canvas::portrait() && clicked_action.is_none()
        {
            let point = Canvas::service().pointer();
            if Rect::new(28.0, 114.0, 256.0, 246.0).contains(point)
                || Rect::new(450.0, 292.0, 162.0, 24.0).contains(point)
            {
                clicked_action = Some(Action::Change(Setting::Weather, 10));
            }
        }
        if clicked && in_setup && clicked_action.is_none() {
            match setup_view.as_ref().expect("setup view").hit(
                Canvas::service().pointer(),
                list.len(),
                sdk,
            ) {
                Some(SetupHit::Row(index)) => {
                    if menu.index != index {
                        menu.setup_draft = None;
                        menu.index = index;
                    }
                    clicked_action = list[index].action;
                }
                Some(SetupHit::Slider(position)) => {
                    if let Some(Action::ChangeSetup(item)) = list[menu.index].action {
                        let draft = menu.setup_draft.get_or_insert_with(active_setup);
                        let level = (position * item.last_position() as f32).round() as i32;
                        let stock = setup_view.as_ref().expect("setup view").default_setup();
                        draft.set_position_from(item, level, stock);
                    }
                }
                Some(SetupHit::Tab(action)) => clicked_action = Some(action),
                None => {}
            }
        }
        let action = clicked_action.or(list[menu.index].action);
        if let Some(index) = menu.bind {
            if is_key_pressed(KeyCode::Escape) || pad.pressed(Button::East) {
                menu.bind = None;
                menu.message = None;
            } else if let Some(key) = get_last_key_pressed().filter(|key| KEY_CODES.contains(key)) {
                if config
                    .keys()
                    .iter()
                    .enumerate()
                    .any(|(i, bound)| i != index && *bound == key)
                {
                    play_effect(&media, &effects, 3, config.effects);
                } else {
                    config.bindings[index] = Some(format!("{key:?}"));
                    save(&config);
                    menu.bind = None;
                    menu.message = None;
                }
            }
        } else {
            if menu.page == Page::Name {
                while let Some(character) = get_char_pressed() {
                    if menu.name.chars().count() < 22
                        && (character.is_alphanumeric() || matches!(character, ' ' | '-' | '\''))
                    {
                        menu.name.push(character);
                    }
                }
                if is_key_pressed(KeyCode::Backspace) {
                    menu.name.pop();
                }
            } else {
                while get_char_pressed().is_some() {}
            }
            if is_key_pressed(KeyCode::Escape)
                || pad.pressed(Button::East)
                || (menu.page != Page::Name && cancel())
            {
                play_effect(&media, &effects, 2, config.effects);
                if menu.setup_draft.take().is_none() {
                    if menu.page == Page::Sdk {
                        break;
                    }
                    menu.back();
                }
            } else if confirm()
                || pad.pressed(Button::South)
                || clicked_row.is_some()
                || clicked_action.is_some()
            {
                play_effect(
                    &media,
                    &effects,
                    if action.is_some() { 1 } else { 3 },
                    config.effects,
                );
                match action {
                    Some(Action::Open(page)) if in_service && service::contains(page) => {
                        menu.show_service_tab(page);
                    }
                    Some(Action::Open(Page::Main)) if in_service => {
                        menu.path.clear();
                        menu.show(Page::Main, Page::Main.initial());
                    }
                    Some(Action::Open(page)) => menu.open(page),
                    Some(Action::Back) => menu.back(),
                    Some(Action::Exit) => break,
                    Some(Action::Language(language)) => {
                        text = assets.strings(language)?;
                        config.language = language;
                        save(&config);
                        menu.back();
                    }
                    Some(Action::Mode(mode, next)) => {
                        menu.rally = Selection {
                            mode,
                            ..Selection::default()
                        };
                        menu.open(next);
                    }
                    Some(Action::Players(count)) => {
                        menu.rally.players = count;
                        menu.open(Page::Class);
                    }
                    Some(Action::Class(index)) => {
                        menu.rally.class = index;
                        menu.open(Page::Cars);
                    }
                    Some(Action::Car(index)) => {
                        menu.rally.car = index;
                        menu.rally.livery = 0;
                        menu.open(if menu::CARS[index].2.len() > 1 {
                            Page::Livery
                        } else {
                            Page::Transmission
                        });
                    }
                    Some(Action::Livery(index)) => {
                        menu.rally.livery = index;
                        menu.open(Page::Transmission);
                    }
                    Some(Action::Country(index)) => {
                        if menu.rally.country != index {
                            menu.rally.stage = 0;
                        }
                        menu.rally.country = index;
                        menu.open(Page::Stage);
                    }
                    Some(Action::Stage(index)) => {
                        menu.rally.stage = index;
                        menu.open(Page::Weather);
                    }
                    Some(Action::SaveService) => {
                        let result = config
                            .saved_setup(car, setup_stage)
                            .map_or_else(|| drive::stock_setup(game, car, setup_stage), Ok)
                            .and_then(|setup| {
                                let previous = config.service_save.replace(ServiceSave {
                                    rally: menu.rally.clone(),
                                    setup,
                                });
                                if let Err(error) = config.save() {
                                    config.service_save = previous;
                                    return Err(error.into());
                                }
                                Ok(())
                            });
                        menu.message = Some(match result {
                            Ok(()) => [
                                "Stage saved",
                                "Spéciale sauvegardée",
                                "Tramo guardado",
                                "Prova salvata",
                                "Etappe gespeichert",
                            ][config.language]
                                .to_owned(),
                            Err(error) => error.to_string(),
                        });
                    }
                    Some(Action::LoadService) => {
                        if let Some(saved) = config
                            .service_save
                            .as_ref()
                            .filter(|saved| saved.rally.resumable())
                        {
                            menu.rally = saved.rally.clone();
                            let stage = menu
                                .rally
                                .drive_stage(menu.rally.stage)
                                .expect("saved stage");
                            config.set_setup(menu.rally.vehicle_package(), stage, saved.setup);
                            save(&config);
                            menu.open(Page::Weather);
                        }
                    }
                    Some(Action::Profile(index)) => {
                        config.active = (index != usize::MAX).then_some(index);
                        save(&config);
                        if config.active.is_some() {
                            menu.open(Page::Profile);
                        } else {
                            menu.back();
                        }
                    }
                    Some(Action::SaveName) => {
                        let name = menu.name.trim();
                        if !name.is_empty() {
                            let i = config
                                .profiles
                                .iter()
                                .position(|value| value.eq_ignore_ascii_case(name))
                                .unwrap_or_else(|| {
                                    config.profiles.push(name.to_owned());
                                    config.profiles.len() - 1
                                });
                            config.active = Some(i);
                            save(&config);
                            menu.back();
                            menu.open(Page::Profile);
                        }
                    }
                    Some(Action::DeleteProfile) => {
                        if let Some(i) = config.active.take() {
                            config.profiles.remove(i);
                            save(&config);
                        }
                        menu.back();
                        menu.back();
                    }
                    Some(Action::Change(Setting::Weather, _)) if in_service => {
                        menu.rally.weather = menu.index;
                        menu.service_zoom = !menu.service_zoom;
                    }
                    Some(Action::Change(setting, steps)) => {
                        change(&mut config, &mut menu, setting, steps, 1)
                    }
                    Some(Action::ChangeSetup(_)) => {
                        let current = active_setup();
                        if let Some(draft) = menu.setup_draft.take() {
                            if draft != current {
                                config.set_setup(car, setup_stage, draft);
                                save(&config);
                            }
                        } else {
                            menu.setup_draft = Some(current);
                        }
                    }
                    Some(Action::SdkCar(index)) => {
                        menu.sdk_car = index;
                        menu.open(Page::SdkCar);
                    }
                    Some(Action::Bind(index)) => {
                        menu.bind = Some(index);
                        menu.message = Some(text.menu[0x147].clone());
                    }
                    Some(Action::RecordTable(id)) => {
                        menu.rally.record = id;
                        menu.open(Page::RecordTable);
                    }
                    Some(Action::PlayVideo) => {
                        let filename = ["Fin", "Gre", "Fra", "Swe", "Aus", "Ken", "Ita", "UK"]
                            [menu.rally.country];
                        if let Some(song) = &music {
                            song.pause();
                        }
                        next_frame().await;
                        let path = game.join(format!("{EUROPE}/{filename}.bik"));
                        if let Err(error) = media
                            .video(&path, config.language, config.music as f32 / 10.0, || {
                                skip(&pads.poll())
                            })
                            .await
                        {
                            menu.message = Some(error.to_string());
                        }
                        if let Some(song) = &music {
                            song.play();
                        }
                        next_frame().await;
                    }
                    Some(Action::Drive) if sdk || menu.rally.playable() => {
                        let stage = if sdk {
                            drive::Stage::Finland
                        } else {
                            menu.rally
                                .drive_stage(menu.rally.stage)
                                .expect("playable stage")
                        };
                        if let Some(song) = &music {
                            song.pause();
                        }
                        view.title(&text.menu[0x1ef]);
                        next_frame().await;
                        let pilot = config.pilot().unwrap_or(&text.menu[0x1f]).to_owned();
                        let mode = 0x164;
                        let best = if sdk {
                            None
                        } else {
                            config
                                .best
                                .iter()
                                .find(|record| record.matches(mode, car, stage))
                                .map(|record| record.time)
                        };
                        let overlay = RaceOverlay::new(
                            game,
                            &mut assets,
                            &view,
                            &text,
                            &config,
                            &media,
                            best,
                        );
                        let result = match overlay {
                            Ok(mut overlay) => {
                                overlay.manual = !sdk && menu.rally.transmission == 0;
                                overlay.weather_choice = Some(menu.rally.weather);
                                drive::run_frontend(
                                    game,
                                    overlay,
                                    config.saved_setup(car, stage),
                                    &mut pads,
                                    !sdk,
                                    car,
                                    stage,
                                )
                                .await
                            }
                            Err(error) => Err(error),
                        };
                        match result {
                            Ok(Some(result)) => {
                                store_record(&mut config, mode, car, pilot, result.time, stage);
                            }
                            Ok(None) => {}
                            Err(error) => {
                                eprintln!("Chargement de l’étape : {error}");
                                menu.message = Some(error.to_string());
                            }
                        }
                        if is_quit_requested() {
                            break;
                        }
                        if let Some(song) = &music {
                            song.play();
                        }
                        next_frame().await;
                    }
                    _ => {}
                }
            } else {
                let left = is_key_pressed(KeyCode::Left) || pad.navigate(Button::DPadLeft);
                let right = is_key_pressed(KeyCode::Right) || pad.navigate(Button::DPadRight);
                let up = is_key_pressed(KeyCode::Up) || pad.navigate(Button::DPadUp);
                let down = is_key_pressed(KeyCode::Down) || pad.navigate(Button::DPadDown);
                let tab_direction = i32::from(right || pad.pressed(Button::RightShoulder))
                    - i32::from(left || pad.pressed(Button::LeftShoulder));
                let direction = i32::from(right || down) - i32::from(left || up);
                if in_service && menu.setup_draft.is_none() && tab_direction != 0 {
                    play_effect(&media, &effects, 0, config.effects);
                    menu.show_service_tab(service::next(
                        menu.page,
                        tab_direction,
                        menu.rally.playable(),
                        menu.rally.mode == 0x0c,
                    ));
                } else if direction != 0 {
                    play_effect(&media, &effects, 0, config.effects);
                    if in_setup && let Some(draft) = &mut menu.setup_draft {
                        if (left || right)
                            && let Some(Action::ChangeSetup(item)) = action
                        {
                            let stock = setup_view.as_ref().expect("setup view").default_setup();
                            let position = draft.position_from(item, stock) + i32::from(right)
                                - i32::from(left);
                            draft.set_position_from(item, position, stock);
                        }
                    } else if (left || right)
                        && !menu.page.horizontal()
                        && matches!(
                            menu.page,
                            Page::Graphics | Page::GraphicsAdvanced | Page::Sound
                        )
                        && let Some(Action::Change(setting, steps)) = action
                    {
                        change(&mut config, &mut menu, setting, steps, direction);
                    } else {
                        select_row(&mut menu, &list, direction, &view);
                    }
                }
            }
        }

        let list = frontend_rows(
            &menu,
            &text,
            &config,
            sdk_cars.as_deref(),
            setup_view.as_ref(),
        );
        menu.index = menu.index.min(list.len() - 1);
        let now = get_time() as f32;
        let age = now - menu.changed;
        let frame = Frame {
            page: menu.page,
            path: &menu.path,
            selection: menu.index,
            rows: &list,
            text: &text,
            config: &config,
            rally: &menu.rally,
            name: &menu.name,
            message: menu.message.as_deref(),
            time: now - started,
            age,
            service_zoom: menu.service_zoom,
            slide: menu.slide(now),
        };
        // Normally the view is initialized at the start of the loop. Defer
        // drawing on entry for one frame so its session starts before input.
        if frame.page == Page::Setup {
            if in_setup {
                let setup_view = setup_view.as_mut().expect("setup view");
                let setup = config
                    .saved_setup(car, setup_stage)
                    .unwrap_or(setup_view.default_setup());
                setup_view.draw(&view, &frame, setup, menu.setup_draft, sdk);
            }
        } else if !sdk && service::contains(frame.page) {
            if frame.page == Page::Parts && frame.rally.playable() && !Canvas::portrait() {
                if let Some(preview) = setup_view.as_mut() {
                    let setup = config
                        .saved_setup(car, setup_stage)
                        .unwrap_or(preview.default_setup());
                    preview.draw_repairs(&view, &frame, setup);
                }
            } else {
                service::draw(&view, &mut assets, &frame)?;
            }
        } else {
            view.draw(&mut assets, &frame)?;
        }
        next_frame().await;
    }
    if !sdk && !is_quit_requested() {
        let exit = assets.exit_texture()?;
        hold(2.0, &mut pads, || {
            clear_background(BACKGROUND_EXIT);
            Canvas::menu().sprite(&exit, Rect::new(0.0, 0.0, 640.0, 480.0), WHITE);
        })
        .await;
    }
    save(&config);
    Ok(())
}

const BACKGROUND_EXIT: Color = WHITE;

fn store_record(
    config: &mut Settings,
    mode: usize,
    car: Option<&str>,
    name: String,
    time: f32,
    stage: drive::Stage,
) {
    let result = Record {
        name,
        mode,
        time,
        car: car.map(str::to_owned),
        stage,
        course_revision: u8::from(stage == drive::Stage::France),
    };
    if let Some(record) = config
        .best
        .iter_mut()
        .find(|record| record.matches(mode, car, stage))
    {
        if time < record.time {
            *record = result;
        }
    } else {
        config.best.push(result);
    }
    save(config);
}

pub fn default_game() -> Option<PathBuf> {
    std::env::var_os("CMR2_GAME")
        .map(PathBuf::from)
        .or_else(|| {
            std::env::var_os("ProgramFiles(x86)")
                .map(|root| PathBuf::from(root).join("Codemasters/Colin McRae Rally 2"))
        })
}

#[cfg(not(feature = "demo"))]
async fn service_review(
    game: &Path,
    view: &View,
    assets: &mut Assets,
    text: &Strings,
    config: &Settings,
    output: &Path,
) -> Result<()> {
    std::fs::create_dir_all(output)?;
    let rally = Selection::default();
    let mut preview = SetupView::load(assets, game, None, drive::Stage::Finland, None)?;
    let mut changed_setup = preview.default_setup();
    let stock = preview.default_setup();
    let steering = drive::Adjustment::Steering;
    changed_setup.set_position_from(
        steering,
        changed_setup.position_from(steering, stock) + 1,
        stock,
    );
    for (width, height) in [(1920, 1080), (1024, 768), (480, 800), (800, 480)] {
        request_new_screen_size(width as f32, height as f32);
        for _ in 0..8 {
            next_frame().await;
        }
        for (page, zoom) in [
            (Page::Weather, false),
            (Page::Weather, true),
            (Page::Setup, false),
            (Page::Parts, false),
            (Page::ServiceStart, false),
            (Page::ServiceExit, false),
        ] {
            let rows = rows(page, text, config, &rally);
            let mut frame = Frame {
                page,
                path: &[],
                selection: if page == Page::ServiceExit { 1 } else { 0 },
                rows: &rows,
                text,
                config,
                rally: &rally,
                name: "",
                message: None,
                time: 1.0,
                age: 1.0,
                slide: 0.0,
                service_zoom: zoom,
            };
            for phase in [0.0, 0.3] {
                frame.time = phase;
                if page == Page::Setup {
                    preview.draw(view, &frame, changed_setup, None, false);
                } else if page == Page::Parts && !Canvas::portrait() {
                    preview.draw_repairs(view, &frame, preview.default_setup());
                } else {
                    service::draw(view, assets, &frame)?;
                }
                get_screen_data().export_png(
                    output
                        .join(format!(
                            "{width}x{height}-{page:?}-{zoom}-{}.png",
                            if phase == 0.0 { "bright" } else { "dim" }
                        ))
                        .to_str()
                        .ok_or("Chemin de capture invalide")?,
                );
                next_frame().await;
            }
        }
    }
    Ok(())
}
