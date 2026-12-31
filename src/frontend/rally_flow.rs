use std::path::Path;

use crate::gfx::*;
use rodio::Sink;

use crate::gamepad::{Button, Gamepads, PadInput};
use crate::{Result, drive};

use super::assets::{Assets, EUROPE, Strings};
use super::media::{Media, poll_audio};
use super::menu::{
    self, Action, KEY_CODES, Page, Record, Row, Selection, ServiceSave, Setting, Settings, rows,
};
use super::race::{self, FinishExit, RaceOverlay};
#[cfg(not(feature = "demo"))]
use super::review::{finish_review, graphics_review, service_review};
use super::service;
use super::setup::{Hit as SetupHit, SetupView};
use super::view::{CAROUSEL_SCALE, CAROUSEL_SPACING, Canvas, Frame, View};
use super::{Launch, boot, cancel, confirm, hold, save, skip};

pub(super) struct Menu {
    pub(super) page: Page,
    pub(super) index: usize,
    pub(super) path: Vec<(Page, usize)>,
    pub(super) rally: Selection,
    rally_progress: menu::SingleRallyProgress,
    championship: Option<menu::ChampionshipSave>,
    pub(super) rally_car: drive::PersistentCarState,
    pub(super) repair_selection: [bool; drive::damage::PART_COUNT],
    pub(super) service_preview_stage: usize,
    sdk_car: usize,
    name: String,
    bind: Option<usize>,
    pub(super) service_zoom: bool,
    service_zoom_t: f32,
    setup_draft: Option<drive::CarSetup>,
    changed: f32,
    slide: f32,
    message: Option<String>,
}

impl Menu {
    pub(super) fn new(page: Page) -> Self {
        Self {
            page,
            index: page.initial(),
            path: Vec::new(),
            rally: Selection::default(),
            rally_progress: menu::SingleRallyProgress::default(),
            championship: None,
            rally_car: drive::PersistentCarState::default(),
            repair_selection: [false; drive::damage::PART_COUNT],
            service_preview_stage: 0,
            sdk_car: 0,
            name: String::new(),
            bind: None,
            service_zoom: false,
            service_zoom_t: 0.0,
            setup_draft: None,
            changed: get_time() as f32,
            slide: 0.0,
            message: None,
        }
    }

    fn reset_rally_state(&mut self) {
        self.rally_progress.clear();
        self.rally_car = drive::PersistentCarState::default();
        self.repair_selection = [false; drive::damage::PART_COUNT];
        self.service_preview_stage = 0;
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
            Page::Cars if cfg!(feature = "demo") => [4, 5, 9, 11]
                .iter()
                .position(|&id| id == self.rally.car)
                .unwrap_or(0),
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

    pub(super) fn show_service_tab(&mut self, page: Page) {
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

    pub(super) fn finished(&mut self, exit: FinishExit) {
        match exit {
            FinishExit::Service => {
                self.service_zoom = false;
                self.show(Page::Weather, self.rally.weather);
            }
            FinishExit::Quit => {
                self.path.clear();
                self.show(Page::Main, Page::Main.initial());
            }
            FinishExit::Restart => {}
        }
    }

    fn slide(&self, now: f32) -> f32 {
        self.slide * (1.0 - (now - self.changed) / 0.20).clamp(0.0, 1.0).powi(3)
    }
}

pub(super) fn frontend_rows(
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


fn adjust(value: usize, direction: i32, count: usize) -> usize {
    (value as i32 + direction).rem_euclid(count as i32) as usize
}

fn change(
    config: &mut Settings,
    menu: &mut Menu,
    text: &Strings,
    setting: Setting,
    count: usize,
    direction: i32,
) {
    let step = |value| adjust(value, direction, count);
    match setting {
        Setting::Fullscreen => {
            config.fullscreen = !config.fullscreen;
            set_fullscreen(config.fullscreen);
            if !config.fullscreen {
                let (width, height) = config.resolution_size();
                request_new_screen_size(width as f32, height as f32);
            }
        }
        Setting::AspectRatio => {
            config.set_aspect_ratio(step(config.aspect_ratio));
            if !config.fullscreen {
                let (width, height) = config.resolution_size();
                request_new_screen_size(width as f32, height as f32);
            }
        }
        Setting::Resolution => {
            config.resolution = step(config.resolution);
            let (width, height) = config.resolution_size();
            if !config.fullscreen {
                request_new_screen_size(width as f32, height as f32);
            }
        }
        Setting::Units => config.miles = !config.miles,
        Setting::Dash => config.dash = step(config.dash),
        Setting::GhostCar => config.ghost_car = !config.ghost_car,
        Setting::View => config.view = step(config.view),
        Setting::HdrMode => {
            config.hdr_mode = step(config.hdr_mode);
            set_hdr_config(config.hdr_config());
        }
        Setting::HdrPeak => {
            config.hdr_peak = step(config.hdr_peak);
            set_hdr_config(config.hdr_config());
        }
        Setting::HdrPaperWhite => {
            config.hdr_paper_white = step(config.hdr_paper_white);
            set_hdr_config(config.hdr_config());
        }
        Setting::HdrUiNits => {
            config.hdr_ui_nits = step(config.hdr_ui_nits);
            set_hdr_config(config.hdr_config());
        }
        Setting::RtReflections => {
            config.rt_reflections = !config.rt_reflections;
            set_rt_reflections_enabled(config.rt_reflections);
        }
        Setting::Taa => {
            config.taa = !config.taa;
            crate::gfx::set_taa_enabled(config.taa);
        }
        Setting::LensEffects => {
            config.lens_effects = !config.lens_effects;
            set_lens_effects_enabled(config.lens_effects);
        }
        Setting::ParticleQuality => {
            config.particle_quality = step(config.particle_quality);
            crate::gfx::set_particle_quality(crate::gfx::ParticleQuality::from_index(
                config.particle_quality,
            ));
        }
        Setting::CockpitFov => config.cockpit_fov = step(config.cockpit_fov),
        Setting::CockpitHeadMotion => config.cockpit_head_motion = step(config.cockpit_head_motion),
        Setting::Rumble => config.rumble = step(config.rumble),
        Setting::FfbGain => {
            let current = menu::FFB_GAIN_LEVELS
                .iter()
                .position(|&p| p >= config.ffb_gain_percent())
                .unwrap_or(menu::FFB_GAIN_LEVELS.len() - 1);
            let next = step(current);
            config.wheel.ffb_gain = menu::FFB_GAIN_LEVELS[next] as f32 / 100.0;
        }
        Setting::Binaural => {
            config.binaural = !config.binaural;
        }
        Setting::TimeOfDay => config.time_of_day = step(config.time_of_day),
        Setting::Music => config.music = step(config.music),
        Setting::Effects => config.effects = step(config.effects),
        Setting::Copilot => config.copilot = step(config.copilot),
        Setting::Weather => {
            menu.rally.weather = menu.index;
            return;
        }
        Setting::Difficulty => {
            menu.rally.difficulty = menu.index;
            if cfg!(feature = "demo") {
                menu.rally.players = 1;
                menu.open(Page::Cars);
            } else if menu.rally.is_single_rally() {
                menu.open(Page::Players);
            } else {
                menu.open(Page::Class);
            }
        }
        Setting::Transmission => {
            menu.rally.transmission = menu.index;
            if menu.rally.is_championship() {
                let pilot = config.pilot().unwrap_or("Driver").to_owned();
                let car_label = text
                    .menu
                    .get(
                        menu::CARS[menu.rally.car]
                            .2
                            .get(menu.rally.livery)
                            .copied()
                            .unwrap_or(menu::CARS[menu.rally.car].2[0]),
                    )
                    .map(String::as_str)
                    .unwrap_or("Peugeot 206 WRC");
                let setup = config
                    .saved_setup(menu.rally.vehicle_package(), drive::Stage::SWEDEN)
                    .unwrap_or_else(|| {
                        drive::Stage::SWEDEN
                            .default_car_setup(menu.rally.vehicle_package(), Default::default())
                    });
                let champ =
                    menu::ChampionshipSave::new(menu.rally.clone(), setup, &pilot, car_label);
                menu.rally = champ.rally.clone();
                menu.reset_rally_state();
                menu.championship = Some(champ);
                menu.open(Page::Weather);
            } else {
                menu.open(Page::Country);
            }
        }
    }
    save(config);
}

fn handle_bind_input(
    menu: &mut Menu,
    config: &mut Settings,
    pad: &PadInput,
    media: &Media,
    effects: &[Vec<u8>; 4],
    index: usize,
) {
    if menu.page == Page::GamepadControls {
        if is_key_pressed(KeyCode::Escape) {
            menu.bind = None;
            menu.message = None;
        } else if let Some(button) = pad.first_pressed_button() {
            config.pad_bindings[index] = Some(crate::gamepad::button_name(button).to_owned());
            save(config);
            menu.bind = None;
            menu.message = None;
        }
    } else if is_key_pressed(KeyCode::Escape) || pad.pressed(Button::East) {
        menu.bind = None;
        menu.message = None;
    } else if let Some(key) = get_last_key_pressed().filter(|key| KEY_CODES.contains(key)) {
        if config
            .keys()
            .iter()
            .enumerate()
            .any(|(i, bound)| i != index && *bound == key)
        {
            play_effect(media, effects, 3, config.effects);
        } else {
            config.bindings[index] = Some(format!("{key:?}"));
            save(config);
            menu.bind = None;
            menu.message = None;
        }
    }
}

fn handle_name_input(menu: &mut Menu) {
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
}

fn handle_navigation(
    menu: &mut Menu,
    config: &mut Settings,
    text: &Strings,
    pad: &PadInput,
    media: &Media,
    effects: &[Vec<u8>; 4],
    list: &[Row],
    view: &View,
    setup_view: Option<&SetupView>,
    in_service: bool,
    in_setup: bool,
    action: Option<Action>,
) {
    let left = is_key_pressed(KeyCode::Left) || pad.navigate(Button::DPadLeft);
    let right = is_key_pressed(KeyCode::Right) || pad.navigate(Button::DPadRight);
    let up = is_key_pressed(KeyCode::Up) || pad.navigate(Button::DPadUp);
    let down = is_key_pressed(KeyCode::Down) || pad.navigate(Button::DPadDown);
    let tab_direction = i32::from(right || pad.pressed(Button::RightShoulder))
        - i32::from(left || pad.pressed(Button::LeftShoulder));
    let direction = i32::from(right || down) - i32::from(left || up);
    if in_service && menu.setup_draft.is_none() && tab_direction != 0 {
        play_effect(media, effects, 0, config.effects);
        menu.show_service_tab(service::next(
            menu.page,
            tab_direction,
            menu.rally.playable(),
            menu.rally.is_championship(),
        ));
    } else if direction != 0 {
        play_effect(media, effects, 0, config.effects);
        if in_setup && let Some(draft) = &mut menu.setup_draft {
            if (left || right)
                && let Some(Action::ChangeSetup(item)) = action
            {
                let stock = setup_view.expect("setup view").default_setup();
                let position =
                    draft.position_from(item, stock) + i32::from(right) - i32::from(left);
                draft.set_position_from(item, position, stock);
            }
        } else if (left || right)
            && !menu.page.horizontal()
            && matches!(
                menu.page,
                Page::Graphics | Page::GraphicsAdvanced | Page::Hdr | Page::Sound
            )
            && let Some(Action::Change(setting, steps)) = action
        {
            change(config, menu, text, setting, steps, direction);
        } else if menu.page == Page::Weather && menu.rally.is_multi_stage() {
            let pair_start = (menu.rally.stage / 2) * 2;
            let pair_len = menu
                .rally
                .rally_stages()
                .iter()
                .filter(|&&s| s >= pair_start && s < pair_start + 2)
                .count()
                .max(1);
            let rel = menu
                .service_preview_stage
                .saturating_sub(pair_start)
                .min(pair_len - 1);
            let next_rel = adjust(rel, direction, pair_len);
            menu.service_preview_stage = pair_start + next_rel;
        } else {
            select_row(menu, list, direction, view);
        }
    }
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


enum DirectDriveTarget<'a> {
    Stage {
        car: Option<&'a str>,
        manual: bool,
        stage: drive::Stage,
    },
    Map {
        folder: &'a Path,
        timed: bool,
        spawn: drive::map_sdk::MapSpawn,
        car: Option<&'a str>,
    },
}

#[allow(clippy::too_many_arguments)]
async fn run_direct_drive_loop(
    game: &Path,
    assets: &mut Assets,
    view: &View,
    text: &Strings,
    config: &mut Settings,
    media: &Media,
    pads: &mut Gamepads,
    target: DirectDriveTarget<'_>,
) -> Result<()> {
    loop {
        let (result, pause_snap) = {
            let mut overlay = RaceOverlay::new(game, assets, view, text, config, media, None)?;
            let result = match target {
                DirectDriveTarget::Stage { car, manual, stage } => {
                    overlay.manual = manual;
                    overlay.stage = stage;
                    drive::run_frontend(
                        game,
                        &mut overlay,
                        config.saved_setup(car, stage),
                        pads,
                        false,
                        car,
                        stage,
                        None,
                    )
                    .await?
                }
                DirectDriveTarget::Map {
                    folder,
                    timed,
                    spawn,
                    car,
                } => {
                    overlay.manual = true;
                    drive::run_map(
                        game,
                        &mut overlay,
                        |stage| config.saved_setup(car, stage),
                        pads,
                        car,
                        folder,
                        timed,
                        spawn,
                    )
                    .await?
                }
            };
            (result, overlay.pause_settings_snapshot())
        };
        if pause_snap.apply_to(config) {
            save(config);
        }
        if result.is_some_and(|result| result.exit == FinishExit::Restart)
            && !is_quit_requested()
        {
            continue;
        }
        break;
    }
    Ok(())
}

pub(super) async fn frontend(
    game: &Path,
    mut config: Settings,
    skip_intro: bool,
    first_launch: bool,
    launch: Launch,
) -> Result<()> {
    set_rt_reflections_enabled(config.rt_reflections);
    crate::gfx::set_taa_enabled(config.taa);
    set_lens_effects_enabled(config.lens_effects);
    #[cfg(not(feature = "demo"))]
    let env_pq = crate::gfx::ParticleQuality::from_env();
    #[cfg(feature = "demo")]
    let env_pq: Option<crate::gfx::ParticleQuality> = None;
    crate::gfx::set_particle_quality(
        env_pq.unwrap_or_else(|| crate::gfx::ParticleQuality::from_index(config.particle_quality)),
    );
    let mut pads = Gamepads::new_deferred();
    let mut assets = Assets::new(game);
    let view = View::load(&mut assets)?;
    let mut text = assets.strings(config.language)?;
    #[cfg(not(feature = "demo"))]
    if let Some(output) = std::env::var_os("CMR2_GRAPHICS_REVIEW") {
        graphics_review(&view, &mut assets, &text, Path::new(&output)).await?;
        return Ok(());
    }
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
    #[cfg(not(feature = "demo"))]
    if let Some(output) = std::env::var_os("CMR2_FINISH_REVIEW") {
        finish_review(
            game,
            &view,
            &mut assets,
            &text,
            &config,
            &media,
            &mut pads,
            Path::new(&output),
        )
        .await?;
        return Ok(());
    }
    let sdk_cars = match launch {
        Launch::Menu => None,
        Launch::Drive {
            car: id,
            manual,
            stage,
        } => {
            run_direct_drive_loop(
                game,
                &mut assets,
                &view,
                &text,
                &mut config,
                &media,
                &mut pads,
                DirectDriveTarget::Stage {
                    car: id.as_deref(),
                    manual,
                    stage,
                },
            )
            .await?;
            return Ok(());
        }
        Launch::Map {
            folder,
            timed,
            spawn,
            car,
        } => {
            run_direct_drive_loop(
                game,
                &mut assets,
                &view,
                &text,
                &mut config,
                &media,
                &mut pads,
                DirectDriveTarget::Map {
                    folder: &folder,
                    timed,
                    spawn,
                    car: car.as_deref(),
                },
            )
            .await?;
            return Ok(());
        }
        Launch::Sdk => {
            let cars = drive::catalog()?
                .into_iter()
                .map(|(id, name)| ((id != drive::DEFAULT_CAR).then_some(id), name))
                .collect::<Vec<_>>();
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
            drive::Stage::FINLAND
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
        menu.index = menu.index.min(list.len().saturating_sub(1));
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
            let service_canvas = Canvas::service();
            match service::weather_hit(&service_canvas, service_canvas.pointer(), &menu.rally) {
                Some(service::WeatherHit::ToggleZoom) => {
                    clicked_action = Some(Action::Change(Setting::Weather, 10));
                }
                Some(service::WeatherHit::PreviewStage(stage_idx)) => {
                    if menu.service_preview_stage == stage_idx {
                        clicked_action = Some(Action::Change(Setting::Weather, 10));
                    } else {
                        menu.service_preview_stage = stage_idx;
                    }
                }
                None => {}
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
            handle_bind_input(&mut menu, &mut config, &pad, &media, &effects, index);
        } else {
            handle_name_input(&mut menu);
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
                        assets.purge_service_archives();
                        menu.reset_rally_state();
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
                        menu.reset_rally_state();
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
                        menu.open(if !cfg!(feature = "demo") && menu::CARS[index].2.len() > 1 {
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
                        menu.reset_rally_state();
                        if menu.rally.country != index {
                            menu.rally.stage = 0;
                        }
                        menu.rally.country = index;
                        let playable_stages = (0..menu::COUNTRIES[index].1)
                            .filter(|&s| menu.rally.drive_stage(s).is_some())
                            .count();
                        if menu.rally.is_single_rally() || (cfg!(feature = "demo") && playable_stages <= 1) {
                            menu.rally.stage = 0;
                            menu.service_preview_stage = 0;
                            if menu.rally.is_single_rally() && !cfg!(feature = "demo") {
                                let country_name = text.menu[0x27 + index].clone();
                                let filename =
                                    ["Fin", "Gre", "Fra", "Swe", "Aus", "Ken", "Ita", "UK"][index];
                                if let Some(song) = &music {
                                    song.pause();
                                }
                                hold(1.5, &mut pads, || {
                                    view.welcome_country(&country_name, config.language);
                                })
                                .await;
                                next_frame().await;
                                let path = game.join(format!("{EUROPE}/{filename}.bik"));
                                let _ = media
                                    .video(
                                        &path,
                                        config.language,
                                        config.music as f32 / 10.0,
                                        || skip(&pads.poll()),
                                    )
                                    .await;
                                if let Some(song) = &music {
                                    song.play();
                                }
                                next_frame().await;
                            }
                            menu.open(Page::Weather);
                        } else {
                            menu.open(Page::Stage);
                        }
                    }
                    Some(Action::Stage(index)) => {
                        menu.rally.stage = index;
                        menu.open(Page::Weather);
                    }
                    Some(Action::RandomStage) => {
                        let playable: Vec<usize> = (0..menu::COUNTRIES[menu.rally.country].1)
                            .filter(|&s| menu.rally.drive_stage(s).is_some())
                            .collect();
                        let rally_code = menu::COUNTRIES[menu.rally.country].0;
                        let seed = std::time::SystemTime::now()
                            .duration_since(std::time::UNIX_EPOCH)
                            .map_or(0, |d| d.as_nanos() as u64);
                        let picked =
                            crate::drive::championship_calendar::ChampionshipCalendar::wrc_2000()
                                .pick_random_stage(rally_code, seed)
                                .map(|entry| usize::from(entry.stage.number.saturating_sub(1)))
                                .filter(|s| playable.contains(s));
                        menu.rally.stage = picked
                            .or_else(|| {
                                (!playable.is_empty())
                                    .then(|| playable[(seed as usize) % playable.len()])
                            })
                            .unwrap_or(0);
                        menu.open(Page::Weather);
                    }
                    Some(Action::SaveService) => {
                        let result = config
                            .saved_setup(car, setup_stage)
                            .map_or_else(|| drive::stock_setup(game, car, setup_stage), Ok)
                            .and_then(|setup| {
                                if menu.rally.is_championship() {
                                    let pilot = config.pilot().unwrap_or(&text.menu[0x1f]);
                                    let car_label = car.unwrap_or("Peugeot 206 WRC");
                                    let mut champ = menu.championship.clone().unwrap_or_else(|| {
                                        menu::ChampionshipSave::new(
                                            menu.rally.clone(),
                                            setup,
                                            pilot,
                                            car_label,
                                        )
                                    });
                                    champ.rally = menu.rally.clone();
                                    champ.setup = setup;
                                    champ.rally_stage_times = menu.rally_progress.stages.clone();
                                    champ.car_state = menu.rally_car.clone();
                                    let previous = config.championship_save.replace(champ.clone());
                                    if let Err(error) = config.save() {
                                        config.championship_save = previous;
                                        return Err(error.into());
                                    }
                                    menu.championship = Some(champ);
                                } else {
                                    let previous = config.service_save.replace(ServiceSave {
                                        rally: menu.rally.clone(),
                                        setup,
                                        car_state: menu.rally_car.clone(),
                                    });
                                    if let Err(error) = config.save() {
                                        config.service_save = previous;
                                        return Err(error.into());
                                    }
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
                    Some(Action::LoadChampionship) => {
                        if let Some(saved) = config
                            .championship_save
                            .clone()
                            .filter(|saved| !saved.finished && saved.rally.resumable())
                        {
                            menu.rally = saved.rally.clone();
                            menu.rally_progress.stages = saved.rally_stage_times.clone();
                            menu.rally_car = saved.car_state.clone();
                            menu.repair_selection = [false; drive::damage::PART_COUNT];
                            menu.service_preview_stage = menu.rally.stage;
                            setup_view = None;
                            if let Some(stage) = menu.rally.drive_stage(menu.rally.stage) {
                                config.set_setup(menu.rally.vehicle_package(), stage, saved.setup);
                                save(&config);
                            }
                            menu.championship = Some(saved);
                            menu.open(Page::Weather);
                        }
                    }
                    Some(Action::LoadService) => {
                        if let Some(saved) = config
                            .service_save
                            .as_ref()
                            .filter(|saved| saved.rally.resumable())
                        {
                            menu.rally = saved.rally.clone();
                            menu.rally_car = saved.car_state.clone();
                            menu.repair_selection = [false; drive::damage::PART_COUNT];
                            menu.rally_progress.clear();
                            menu.service_preview_stage = menu.rally.stage;
                            setup_view = None;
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
                        change(&mut config, &mut menu, &text, setting, steps, 1)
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
                    Some(Action::ToggleRepair(part_idx))
                        if part_idx < drive::damage::PART_COUNT =>
                    {
                        let part = drive::damage::PartId::ALL[part_idx];
                        if menu.repair_selection[part_idx] {
                            menu.repair_selection[part_idx] = false;
                        } else {
                            let mins = menu.rally_car.damage.repair_minutes(part);
                            let setup_used = setup_view
                                .as_ref()
                                .map_or(0, |view| view.setup_used_minutes(active_setup()));
                            let repair_used: u32 = drive::damage::PartId::ALL
                                .into_iter()
                                .filter(|&p| menu.repair_selection[p.index()])
                                .map(|p| menu.rally_car.damage.repair_minutes(p))
                                .sum();
                            if mins > 0 && setup_used + repair_used + mins <= 60 {
                                menu.repair_selection[part_idx] = true;
                            }
                        }
                    }
                    Some(Action::SdkCar(index)) => {
                        menu.sdk_car = index;
                        menu.open(Page::SdkCar);
                    }
                    Some(Action::Bind(index)) | Some(Action::BindPad(index)) => {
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
                            drive::Stage::FINLAND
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
                        // Each completed run returns exactly once, including a restart.
                        // Persist its record before creating the next overlay and best-time snapshot.
                        let rolled_setup = config.saved_setup(car, stage);
                        if !sdk && menu.rally.is_multi_stage() {
                            for part in drive::damage::PartId::ALL {
                                if menu.repair_selection[part.index()] {
                                    menu.rally_car.repair_part(part);
                                }
                            }
                            menu.repair_selection = [false; drive::damage::PART_COUNT];
                        }
                        loop {
                            let active_stage = if sdk {
                                drive::Stage::FINLAND
                            } else {
                                menu.rally
                                    .drive_stage(menu.rally.stage)
                                    .expect("playable stage")
                            };
                            let initial_car = (!sdk && menu.rally.is_multi_stage())
                                .then(|| menu.rally_car.clone());
                            let best_record = if sdk {
                                None
                            } else {
                                config
                                    .best
                                    .iter()
                                    .find(|record| record.matches(mode, car, active_stage))
                            };
                            let best = best_record.map(|record| record.time);
                            let best_record_name = best_record.map(|r| r.name.clone());
                            let best_record_splits = best_record
                                .map(|r| r.splits.clone())
                                .unwrap_or_default();
                            let overlay = RaceOverlay::new(
                                game,
                                &mut assets,
                                &view,
                                &text,
                                &config,
                                &media,
                                best,
                            );
                            let (result, pause_snap) = match overlay {
                                Ok(mut overlay) => {
                                    overlay.manual = !sdk && menu.rally.transmission == 0;
                                    overlay.time_trial = !sdk && menu.rally.is_time_trial();
                                    overlay.weather_choice = Some(menu.rally.weather);
                                    overlay.stage_label = active_stage.name();
                                    overlay.difficulty = menu.rally.difficulty;
                                    overlay.stage = active_stage;
                                    overlay.championship_finale = !sdk
                                        && menu.rally.is_championship()
                                        && menu.championship.as_ref().is_some_and(|c| {
                                            c.round + 1 >= menu::CHAMPIONSHIP_COUNTRIES.len()
                                        })
                                        && menu.rally.next_rally_stage().is_none();
                                    overlay.best_record_name = best_record_name;
                                    overlay.best_record_splits = best_record_splits;
                                    if let Some(id) = car {
                                        overlay.vehicle_label = id.to_owned();
                                    }
                                    if !sdk && menu.rally.is_multi_stage() {
                                        let stages = menu.rally.rally_stages();
                                        let stage_index = stages
                                            .iter()
                                            .position(|&s| s == menu.rally.stage)
                                            .unwrap_or(0);
                                        overlay.rally_summary = Some(race::RallyFinishContext {
                                            country_label: text.menu[0x27 + menu.rally.country]
                                                .clone(),
                                            stage_index,
                                            total_stages: stages.len(),
                                            previous_stages: menu
                                                .rally_progress
                                                .stages
                                                .iter()
                                                .filter(|(s, _)| *s != active_stage)
                                                .map(|(s, time)| (s.name().to_owned(), *time))
                                                .collect(),
                                        });
                                    }
                                    let run_res = drive::run_frontend(
                                        game,
                                        &mut overlay,
                                        rolled_setup,
                                        &mut pads,
                                        !sdk,
                                        car,
                                        active_stage,
                                        initial_car,
                                    )
                                    .await;
                                    (run_res, Some(overlay.pause_settings_snapshot()))
                                }
                                Err(error) => (Err(error), None),
                            };
                            if let Some(snap) = pause_snap
                                && snap.apply_to(&mut config)
                            {
                                save(&config);
                            }
                            match result {
                                Ok(Some(result)) => {
                                    store_record(
                                        &mut config,
                                        mode,
                                        car,
                                        pilot.clone(),
                                        result.time,
                                        result.section_times(),
                                        active_stage,
                                    );
                                    if !sdk && menu.rally.is_multi_stage() {
                                        match result.exit {
                                            FinishExit::Service => {
                                                if let Some(next_stage) =
                                                    menu.rally.next_rally_stage()
                                                {
                                                    let need_service = menu
                                                        .rally
                                                        .service_after_stage(menu.rally.stage);
                                                    menu.rally_car = result.car_state;
                                                    menu.repair_selection =
                                                        [false; drive::damage::PART_COUNT];
                                                    menu.rally_progress
                                                        .record_stage(active_stage, result.time);
                                                    menu.rally.stage = next_stage;
                                                    menu.service_preview_stage = next_stage;
                                                    if !need_service && !is_quit_requested() {
                                                        let country_name =
                                                            text.menu[0x27 + menu.rally.country]
                                                                .clone();
                                                        view.loading_stage(
                                                            &country_name,
                                                            next_stage + 1,
                                                            config.language,
                                                            0.6,
                                                        );
                                                        next_frame().await;
                                                        continue;
                                                    }
                                                } else if menu.rally.is_championship() {
                                                    menu.rally_car =
                                                        drive::PersistentCarState::default();
                                                    menu.repair_selection =
                                                        [false; drive::damage::PART_COUNT];
                                                    menu.rally_progress
                                                        .record_stage(active_stage, result.time);
                                                    let car_name =
                                                        car.unwrap_or("Peugeot 206 WRC");
                                                    let classification =
                                                        race::generate_rally_classification(
                                                            &menu.rally_progress.stages,
                                                            menu.rally.difficulty,
                                                            &pilot,
                                                            car_name,
                                                        );
                                                    menu.rally_progress.clear();
                                                    if let Some(champ) = &mut menu.championship {
                                                        let entries: Vec<(String, String, bool)> =
                                                            classification
                                                                .into_iter()
                                                                .map(|c| {
                                                                    (c.driver, c.car, c.is_player)
                                                                })
                                                                .collect();
                                                        champ.award_rally_points(&entries);
                                                        if champ.advance_round() {
                                                            menu.rally = champ.rally.clone();
                                                            menu.service_preview_stage = 0;
                                                            setup_view = None;
                                                            config.championship_save =
                                                                Some(champ.clone());
                                                            save(&config);
                                                        } else {
                                                            config.championship_save = None;
                                                            save(&config);
                                                            menu.championship = None;
                                                            menu.finished(FinishExit::Quit);
                                                            break;
                                                        }
                                                    }
                                                } else {
                                                    menu.rally_car =
                                                        drive::PersistentCarState::default();
                                                    menu.repair_selection =
                                                        [false; drive::damage::PART_COUNT];
                                                    menu.rally_progress.clear();
                                                    menu.rally.stage = 0;
                                                    menu.service_preview_stage = 0;
                                                }
                                                menu.finished(FinishExit::Service);
                                            }
                                            FinishExit::Restart => {
                                                menu.rally_car =
                                                    drive::PersistentCarState::default();
                                                menu.repair_selection =
                                                    [false; drive::damage::PART_COUNT];
                                                menu.rally_progress.clear();
                                                menu.rally.stage = 0;
                                                menu.service_preview_stage = 0;
                                                menu.finished(FinishExit::Service);
                                            }
                                            FinishExit::Quit => {
                                                menu.rally_car =
                                                    drive::PersistentCarState::default();
                                                menu.repair_selection =
                                                    [false; drive::damage::PART_COUNT];
                                                menu.rally_progress.clear();
                                                menu.service_preview_stage = 0;
                                                menu.finished(FinishExit::Quit);
                                            }
                                        }
                                    } else {
                                        if result.exit == FinishExit::Restart
                                            && !is_quit_requested()
                                        {
                                            next_frame().await;
                                            continue;
                                        }
                                        menu.finished(result.exit);
                                    }
                                }
                                Ok(None) => {}
                                Err(error) => {
                                    eprintln!("Chargement de l’étape : {error}");
                                    menu.message = Some(error.to_string());
                                }
                            }
                            break;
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
                handle_navigation(
                    &mut menu,
                    &mut config,
                    &text,
                    &pad,
                    &media,
                    &effects,
                    &list,
                    &view,
                    setup_view.as_ref(),
                    in_service,
                    in_setup,
                    action,
                );
            }
        }

        let list = frontend_rows(
            &menu,
            &text,
            &config,
            sdk_cars.as_deref(),
            setup_view.as_ref(),
        );
        menu.index = menu.index.min(list.len().saturating_sub(1));
        let now = get_time() as f32;
        let age = now - menu.changed;
        let zoom_step = get_frame_time().min(0.05) / 0.35;
        if menu.service_zoom {
            menu.service_zoom_t = (menu.service_zoom_t + zoom_step).min(1.0);
        } else {
            menu.service_zoom_t = (menu.service_zoom_t - zoom_step).max(0.0);
        }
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
            service_zoom_t: menu.service_zoom_t,
            service_preview_stage: menu.service_preview_stage,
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
                setup_view.draw(
                    &view,
                    &frame,
                    setup,
                    menu.setup_draft,
                    sdk,
                    &menu.rally_car,
                    &menu.repair_selection,
                );
            }
        } else if !sdk && service::contains(frame.page) {
            if frame.page == Page::Parts && frame.rally.playable() && !Canvas::portrait() {
                if let Some(preview) = setup_view.as_mut() {
                    let setup = config
                        .saved_setup(car, setup_stage)
                        .unwrap_or(preview.default_setup());
                    preview.draw_repairs(
                        &view,
                        &frame,
                        setup,
                        &menu.rally_car,
                        &menu.repair_selection,
                    );
                }
            } else {
                service::draw(&view, &mut assets, &frame, &menu.rally_car, &menu.repair_selection)?;
            }
        } else {
            view.draw(&mut assets, &frame)?;
        }
        let _ = crate::gfx::lens_ui::tick_and_draw();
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
    splits: Vec<f32>,
    stage: drive::Stage,
) {
    update_record(config, mode, car, name, time, splits, stage);
    save(config);
}

pub(super) fn update_record(
    config: &mut Settings,
    mode: usize,
    car: Option<&str>,
    name: String,
    time: f32,
    splits: Vec<f32>,
    stage: drive::Stage,
) {
    let result = Record {
        name,
        mode,
        time,
        splits,
        car: car.map(str::to_owned),
        stage,
        course_revision: u8::from(stage == drive::Stage::FRANCE),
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
}

