use std::{collections::HashMap, path::Path};

use crate::gfx::{
    BLACK, Color, KeyCode, MouseButton, Rect, Texture2D, WHITE, color_u8, draw_rectangle,
    get_frame_time, get_screen_data, is_key_down, is_key_pressed, is_mouse_button_pressed,
    is_quit_requested, screen_height, screen_width, set_lens_effects_enabled, set_taa_enabled, vec2,
};
use rodio::Sink;

use super::{
    RaceResult,
    assets::{Assets, EUROPE, Font, HUD, Strings},
    codriver::Call,
    media::Media,
    menu::{Settings, VIEW_DISTANCES, ViewDistance, race_time},
    view::{Canvas, INK, View},
};
use crate::gamepad::{Button, PadInput};
use crate::{Result, archive, decode};

pub enum RaceInput {
    Run,
    Pause,
    LiveTuning,
    Restart,
    Return,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FinishExit {
    Restart,
    Service,
    Quit,
}

#[derive(Debug, PartialEq, Eq)]
pub enum FinishInput {
    None,
    Exit(FinishExit),
    Rewind,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum FinishPage {
    #[default]
    Replay,
    Times,
    Record,
    Classification,
    RallyClassification,
    Options,
}

#[derive(Default)]
struct FinishFlow {
    age: f32,
    page: FinishPage,
    selection: usize,
    new_record: bool,
    has_rally_classification: bool,
    rally_finished: bool,
    exit: Option<(FinishExit, f32)>,
}

impl FinishFlow {
    fn option_count(&self) -> usize {
        if self.has_rally_classification && self.rally_finished {
            2
        } else {
            3
        }
    }
}

#[derive(Default)]
struct FinishControls {
    confirm: bool,
    back: bool,
    direction: i32,
    click: bool,
    option: Option<usize>,
    rewind: bool,
    hide: bool,
}

const ARRIVAL_HOLD: f32 = 4.0;
const ARRIVAL_FADE: f32 = 0.35;
const REPLAY_FADE: f32 = 0.5;
const EXIT_FADE: f32 = 0.4;

impl FinishFlow {
    fn input(&mut self, controls: FinishControls) -> FinishInput {
        if self.page == FinishPage::Options {
            let count = self.option_count() as i32;
            self.selection = (self.selection as i32 + controls.direction).rem_euclid(count) as usize;
            if let Some(index) = controls.option.filter(|&i| i < self.option_count()) {
                self.selection = index;
            }
            if controls.confirm || controls.option.is_some() {
                let exit = if self.has_rally_classification && self.rally_finished {
                    [FinishExit::Restart, FinishExit::Quit][self.selection]
                } else if self.has_rally_classification {
                    [FinishExit::Service, FinishExit::Restart, FinishExit::Quit][self.selection]
                } else {
                    [FinishExit::Restart, FinishExit::Service, FinishExit::Quit][self.selection]
                };
                self.exit = Some((exit, 0.0));
            } else if controls.back {
                self.back();
            }
        } else if controls.back {
            self.back();
        } else if controls.confirm || controls.click {
            self.next();
        } else if controls.rewind {
            return FinishInput::Rewind;
        } else if controls.hide {
            self.page = FinishPage::Replay;
        }
        FinishInput::None
    }
    fn holding(&self) -> bool {
        self.age < ARRIVAL_HOLD + ARRIVAL_FADE
    }

    fn ready(&self) -> bool {
        self.age >= ARRIVAL_HOLD + ARRIVAL_FADE + REPLAY_FADE && self.exit.is_none()
    }

    fn next(&mut self) {
        self.page = match self.page {
            FinishPage::Replay => FinishPage::Times,
            FinishPage::Times if self.new_record => FinishPage::Record,
            FinishPage::Times | FinishPage::Record => FinishPage::Classification,
            FinishPage::Classification if self.has_rally_classification => {
                FinishPage::RallyClassification
            }
            FinishPage::Classification
            | FinishPage::RallyClassification
            | FinishPage::Options => FinishPage::Options,
        };
    }

    fn back(&mut self) {
        self.page = match self.page {
            FinishPage::Options if self.has_rally_classification => FinishPage::RallyClassification,
            FinishPage::Options | FinishPage::RallyClassification => FinishPage::Classification,
            FinishPage::Classification if self.new_record => FinishPage::Record,
            FinishPage::Classification | FinishPage::Record => FinishPage::Times,
            FinishPage::Times | FinishPage::Replay => FinishPage::Replay,
        };
    }
}

fn pause_canvas() -> Canvas {
    if Canvas::portrait() {
        Canvas::responsive().inset(-79.0, 72.0, 1.04)
    } else {
        Canvas::menu()
    }
}

fn pause_row_step(count: usize) -> f32 {
    ((430.0 - 190.0) / count.max(1) as f32).min(36.0)
}

fn finish_option_rect(index: usize, portrait: bool, left_edge: f32) -> Rect {
    let x = if portrait { 40.0 } else { left_edge + 92.0 };
    Rect::new(
        x,
        181.0 + index as f32 * 56.0,
        if portrait { 352.0 } else { 420.0 },
        48.0,
    )
}

#[derive(Clone, Debug)]
pub struct RallyFinishContext {
    pub country_label: String,
    pub stage_index: usize,
    pub total_stages: usize,
    pub previous_stages: Vec<(String, f32)>,
}

pub struct RaceOverlay<'a> {
    text: &'a Strings,
    config: &'a Settings,
    media: &'a Media,
    view: &'a View,
    keys: [KeyCode; 10],
    pad_buttons: [Button; super::menu::PAD_BIND_COUNT],
    rumble_scale: f32,
    wheel: crate::gamepad::WheelConfig,
    digits: Font,
    clock: Font,
    dial: Texture2D,
    digital: Texture2D,
    units: [Texture2D; 2],
    logo: Texture2D,
    arrows: Texture2D,
    voice: [Vec<u8>; 4],
    speech: HashMap<String, Vec<u8>>,
    move_wav: Vec<u8>,
    voice_sink: Option<Sink>,
    call_sink: Option<Sink>,
    current_call: Option<(Call, f32)>,
    best: Option<f32>,
    pause: Option<(PauseMenu, usize)>,
    pub camera: usize,
    dash: usize,
    ghost_car: bool,
    miles: bool,
    time_of_day: usize,
    taa: bool,
    lens_effects: bool,
    particle_quality: usize,
    cockpit_fov: usize,
    cockpit_head_motion: usize,
    effects: f32,
    copilot: f32,
    binaural: bool,
    clock_state: RaceClock,
    pub manual: bool,
    pub time_trial: bool,
    pub weather_choice: Option<usize>,
    pub championship_finale: bool,
    shift: i32,
    finish: FinishFlow,
    pub stage_label: String,
    pub vehicle_label: String,
    pub difficulty: usize,
    pub stage: crate::drive::Stage,
    pub best_record_name: Option<String>,
    pub best_record_splits: Vec<f32>,
    pub rally_summary: Option<RallyFinishContext>,
    #[cfg(not(feature = "demo"))]
    pub review: Option<(std::path::PathBuf, FinishExit)>,
    review_page_age: f32,
}

#[derive(Default)]
struct RaceClock {
    countdown: Option<f32>,
    elapsed: f32,
    stable_launch_time: f64,
}

impl RaceClock {
    fn stage(&mut self, holding_launch_rpm: bool, step: f32) -> bool {
        if self.countdown.is_some() {
            return false;
        }
        if !holding_launch_rpm {
            self.stable_launch_time = 0.0;
            return false;
        }
        self.stable_launch_time += f64::from(step);
        if self.stable_launch_time >= 1.0 {
            self.countdown = Some(3.0);
            true
        } else {
            false
        }
    }

    fn tick(&mut self, delta: f32) -> Option<usize> {
        let remaining = self.countdown.as_mut()?;
        self.elapsed += (delta - *remaining).max(0.0);
        let before = remaining.ceil();
        *remaining = (*remaining - delta).max(0.0);
        let after = remaining.ceil();
        (before != after).then_some(3 - after as usize)
    }
}

#[derive(Clone, Copy)]
enum PauseMenu {
    Main,
    Graphics,
    Sound,
    Controls,
    Quit,
    Restart,
}

#[derive(Clone, Copy, Debug)]
pub struct PauseSettingsSnapshot {
    pub dash: usize,
    pub ghost_car: bool,
    pub miles: bool,
    pub time_of_day: usize,
    pub taa: bool,
    pub lens_effects: bool,
    pub particle_quality: usize,
    pub cockpit_fov: usize,
    pub cockpit_head_motion: usize,
    pub effects: usize,
    pub copilot: usize,
}

impl PauseSettingsSnapshot {
    pub fn apply_to(self, config: &mut Settings) -> bool {
        let changed = config.dash != self.dash
            || config.ghost_car != self.ghost_car
            || config.miles != self.miles
            || config.time_of_day != self.time_of_day
            || config.taa != self.taa
            || config.lens_effects != self.lens_effects
            || config.particle_quality != self.particle_quality
            || config.cockpit_fov != self.cockpit_fov
            || config.cockpit_head_motion != self.cockpit_head_motion
            || config.effects != self.effects
            || config.copilot != self.copilot;
        if changed {
            config.dash = self.dash;
            config.ghost_car = self.ghost_car;
            config.miles = self.miles;
            config.time_of_day = self.time_of_day;
            config.taa = self.taa;
            config.lens_effects = self.lens_effects;
            config.particle_quality = self.particle_quality;
            config.cockpit_fov = self.cockpit_fov;
            config.cockpit_head_motion = self.cockpit_head_motion;
            config.effects = self.effects;
            config.copilot = self.copilot;
        }
        changed
    }
}

pub struct Telemetry {
    pub speed: f32,
    pub rpm: f32,
    pub gear: i8,
    pub progress: f32,
    pub splits: usize,
    pub last_split: Option<f32>,
    pub last_split_index: Option<usize>,
    pub reset_hold: f32,
}

#[derive(Clone, Debug, PartialEq)]
pub struct CompetitorTime {
    pub driver: String,
    pub car: String,
    pub time: f32,
    pub is_player: bool,
}

const WRC_AI_ROSTER: [(&str, &str, f32); 7] = [
    ("Colin McRae", "FORD FOCUS WRC", 0.992),
    ("Richard Burns", "SUBARU IMPREZA WRC", 0.996),
    ("Tommi Mäkinen", "MITSUBISHI LANCER EVO VI", 1.000),
    ("Marcus Grönholm", "PEUGEOT 206 WRC", 1.004),
    ("Carlos Sainz", "FORD FOCUS WRC", 1.010),
    ("Didier Auriol", "SEAT CORDOBA WRC", 1.018),
    ("Juha Kankkunen", "SUBARU IMPREZA WRC", 1.024),
];

fn parse_length_km(raw: &str) -> Option<f32> {
    let trimmed = raw.trim();
    let numeric = trimmed
        .strip_suffix("km")
        .or_else(|| trimmed.strip_suffix("KM"))
        .unwrap_or(trimmed)
        .trim();
    let km: f32 = numeric.parse().ok()?;
    (km.is_finite() && km > 0.0).then_some(km)
}

fn surface_avg_speed_kmh(kind: &str) -> f32 {
    match kind {
        "tarmac" => 112.0,
        "gravel" => 98.0,
        "sand" => 94.0,
        "snow" => 92.0,
        "mud" => 86.0,
        _ => 95.0,
    }
}

pub fn ai_reference_time_s(stage: crate::drive::Stage) -> f32 {
    let Some(meta) = super::service::stage_meta(
        stage.rally.index(),
        stage.number.saturating_sub(1) as usize,
    ) else {
        return 180.0;
    };
    if let Some(par) = meta.par_time_s
        && par.is_finite()
        && par > 10.0
    {
        return par;
    }
    let Some(length_km) = parse_length_km(&meta.length_km) else {
        return 180.0;
    };
    let mut weight_sum = 0.0_f32;
    let mut speed_sum = 0.0_f32;
    for (surface, pct) in &meta.surfaces {
        let w = *pct as f32;
        if w > 0.0 {
            weight_sum += w;
            speed_sum += w * surface_avg_speed_kmh(surface);
        }
    }
    let avg_speed_kmh = if weight_sum > 0.0 {
        speed_sum / weight_sum
    } else {
        95.0
    };
    ((length_km / avg_speed_kmh) * 3600.0).max(45.0)
}

fn ai_stage_factor(stage: crate::drive::Stage, driver_idx: usize, difficulty: usize) -> f32 {
    let diff_scale = match difficulty {
        0 => 1.12, // Novice: AI slower
        1 => 1.03, // Intermediate
        _ => 0.96, // Expert: AI faster
    };
    let stage_key = stage.rally.index() as u32 * 32 + stage.number as u32;
    let mut hash = stage_key.wrapping_mul(2_654_435_761)
        ^ ((driver_idx as u32 + 1).wrapping_mul(224_682_251));
    hash ^= hash >> 13;
    hash = hash.wrapping_mul(326_648_991);
    let jitter = ((hash & 0xFF) as f32 / 255.0 - 0.5) * 0.04;
    (WRC_AI_ROSTER[driver_idx].2 * diff_scale + jitter).max(0.85)
}

pub fn generate_stage_classification(
    stage: crate::drive::Stage,
    difficulty: usize,
    player_name: &str,
    player_car: &str,
    player_time: f32,
) -> Vec<CompetitorTime> {
    let reference = ai_reference_time_s(stage);
    let mut entries = Vec::with_capacity(WRC_AI_ROSTER.len() + 1);
    entries.push(CompetitorTime {
        driver: player_name.to_owned(),
        car: player_car.to_uppercase(),
        time: player_time,
        is_player: true,
    });
    for (idx, &(driver, car, _)) in WRC_AI_ROSTER.iter().enumerate() {
        if driver.eq_ignore_ascii_case(player_name) {
            continue;
        }
        let time = reference * ai_stage_factor(stage, idx, difficulty);
        entries.push(CompetitorTime {
            driver: driver.to_owned(),
            car: car.to_owned(),
            time,
            is_player: false,
        });
    }
    entries.sort_by(|a, b| a.time.total_cmp(&b.time));
    entries
}

pub fn generate_rally_classification(
    stages: &[(crate::drive::Stage, f32)],
    difficulty: usize,
    player_name: &str,
    player_car: &str,
) -> Vec<CompetitorTime> {
    let player_total: f32 = stages.iter().map(|(_, t)| *t).sum();
    let mut entries = Vec::with_capacity(WRC_AI_ROSTER.len() + 1);
    entries.push(CompetitorTime {
        driver: player_name.to_owned(),
        car: player_car.to_uppercase(),
        time: player_total,
        is_player: true,
    });
    for (idx, &(driver, car, _)) in WRC_AI_ROSTER.iter().enumerate() {
        if driver.eq_ignore_ascii_case(player_name) {
            continue;
        }
        let total: f32 = stages
            .iter()
            .map(|&(stage, _)| ai_reference_time_s(stage) * ai_stage_factor(stage, idx, difficulty))
            .sum();
        entries.push(CompetitorTime {
            driver: driver.to_owned(),
            car: car.to_owned(),
            time: total,
            is_player: false,
        });
    }
    entries.sort_by(|a, b| a.time.total_cmp(&b.time));
    entries
}

pub fn split_delta_seconds(
    best_section_splits: &[f32],
    split_index: usize,
    elapsed_at_split: f32,
) -> Option<f32> {
    if split_index >= best_section_splits.len() {
        return None;
    }
    let ref_cumulative: f32 = best_section_splits[..=split_index].iter().sum();
    if ref_cumulative <= 0.0 || !ref_cumulative.is_finite() {
        return None;
    }
    Some(elapsed_at_split - ref_cumulative)
}

impl<'a> RaceOverlay<'a> {
    pub fn new(
        game: &Path,
        assets: &mut Assets,
        view: &'a View,
        text: &'a Strings,
        config: &'a Settings,
        media: &'a Media,
        best: Option<f32>,
    ) -> Result<Self> {
        let language = super::assets::LANGUAGES[config.language];
        let speech = decode(&game.join(format!("{EUROPE}/{language}speech.bfl")))?;
        let speech = archive(&speech)?;
        let sample = |file| {
            speech
                .get(file)
                .map(|bytes| bytes.to_vec())
                .ok_or_else(|| format!("{file} absent de la voix du copilote"))
        };
        Ok(Self {
            text,
            config,
            media,
            view,
            keys: config.keys(),
            pad_buttons: config.pad_buttons(),
            rumble_scale: config.rumble_scale(),
            wheel: config.wheel,
            digits: assets.font(HUD, "ocr_60pt")?,
            clock: assets.font(HUD, "lcd_640")?,
            dial: assets.texture(HUD, "rev_640.tga")?,
            digital: assets.texture(HUD, "revdigital.tga")?,
            units: [
                assets.texture(HUD, "kph.tga")?,
                assets.texture(HUD, "mph.tga")?,
            ],
            logo: assets.texture(HUD, "crtna640.tga")?,
            arrows: assets.texture(HUD, "arrows4.tga")?,
            voice: [
                sample("countdown_3.wav")?,
                sample("countdown_2.wav")?,
                sample("countdown_1.wav")?,
                sample("go.wav")?,
            ],
            move_wav: assets.sound("move.wav")?,
            speech: speech
                .into_iter()
                .map(|(name, sample)| (name.trim_end_matches(".wav").to_owned(), sample.to_vec()))
                .collect(),
            voice_sink: None,
            call_sink: None,
            current_call: None,
            best,
            pause: None,
            camera: 0,
            dash: config.dash,
            ghost_car: config.ghost_car,
            miles: config.miles,
            time_of_day: config.time_of_day,
            taa: config.taa,
            lens_effects: config.lens_effects,
            particle_quality: config.particle_quality,
            cockpit_fov: config.cockpit_fov,
            cockpit_head_motion: config.cockpit_head_motion,
            effects: config.effects as f32 / 10.0,
            copilot: config.copilot as f32 / 10.0,
            binaural: config.binaural,
            clock_state: RaceClock::default(),
            manual: false,
            time_trial: false,
            weather_choice: None,
            championship_finale: false,
            shift: 0,
            finish: FinishFlow::default(),
            stage_label: String::new(),
            vehicle_label: "Peugeot 206 WRC".to_owned(),
            difficulty: 0,
            stage: crate::drive::Stage::FINLAND,
            best_record_name: None,
            best_record_splits: Vec::new(),
            rally_summary: None,
            #[cfg(not(feature = "demo"))]
            review: None,
            review_page_age: 0.0,
        })
    }

    pub fn keys(&self) -> [KeyCode; 10] {
        self.keys
    }

    pub fn pad_buttons(&self) -> [Button; super::menu::PAD_BIND_COUNT] {
        self.pad_buttons
    }

    pub fn rumble_scale(&self) -> f32 {
        self.rumble_scale
    }

    pub fn wheel_config(&self) -> crate::gamepad::WheelConfig {
        self.wheel
    }

    pub fn effects(&self) -> f32 {
        self.effects
    }

    pub fn binaural(&self) -> bool {
        self.binaural
    }

    pub fn ghost_car_enabled(&self) -> bool {
        self.ghost_car
    }

    pub fn pause_settings_snapshot(&self) -> PauseSettingsSnapshot {
        PauseSettingsSnapshot {
            dash: self.dash,
            ghost_car: self.ghost_car,
            miles: self.miles,
            time_of_day: self.time_of_day,
            taa: self.taa,
            lens_effects: self.lens_effects,
            particle_quality: self.particle_quality,
            cockpit_fov: self.cockpit_fov,
            cockpit_head_motion: self.cockpit_head_motion,
            effects: (self.effects * 10.0).round().clamp(0.0, 10.0) as usize,
            copilot: (self.copilot * 10.0).round().clamp(0.0, 10.0) as usize,
        }
    }

    pub fn play_effect(&self, sample: &[u8]) -> Option<Sink> {
        self.media.play(sample.to_vec(), self.effects(), false)
    }

    pub fn view_distance(&self) -> ViewDistance {
        #[cfg(not(feature = "demo"))]
        if let Some(index) = std::env::var("CMR2_VIEW_DISTANCE_INDEX")
            .ok()
            .and_then(|value| value.parse::<usize>().ok())
        {
            return VIEW_DISTANCES[index.min(VIEW_DISTANCES.len() - 1)];
        }
        self.config.view_distance()
    }

    pub fn time_of_day(&self) -> crate::drive::atmosphere::TimeOfDay {
        #[cfg(not(feature = "demo"))]
        if let Some(env_time) = crate::drive::atmosphere::TimeOfDay::from_env() {
            return env_time;
        }
        crate::drive::atmosphere::TimeOfDay::from_index(self.time_of_day)
    }

    pub fn cycle_time_of_day(&mut self) -> crate::drive::atmosphere::TimeOfDay {
        let next = crate::drive::atmosphere::TimeOfDay::from_index(self.time_of_day).next();
        self.time_of_day = next.index();
        next
    }

    pub fn cockpit_fov_degrees(&self) -> u32 {
        super::menu::COCKPIT_FOV_DEGREES
            [self.cockpit_fov.min(super::menu::COCKPIT_FOV_DEGREES.len() - 1)]
    }

    pub fn cockpit_fov_rad(&self) -> f32 {
        (self.cockpit_fov_degrees() as f32).to_radians()
    }

    pub fn cockpit_head_motion_percent(&self) -> u32 {
        super::menu::COCKPIT_HEAD_MOTION_LEVELS
            [self.cockpit_head_motion.min(super::menu::COCKPIT_HEAD_MOTION_LEVELS.len() - 1)]
    }

    pub fn cockpit_head_motion_scale(&self) -> f32 {
        self.cockpit_head_motion_percent() as f32 / 100.0
    }

    pub fn rear_view(&self) -> bool {
        is_key_down(self.keys[7])
    }

    pub fn input_with_overlay(
        &mut self,
        pad: &PadInput,
        overlay_open: bool,
        capturing_text: bool,
    ) -> RaceInput {
        let paused = self.pause.is_some();
        if is_quit_requested() {
            return RaceInput::Return;
        }
        let cancel = paused && pad.pressed(Button::East);
        if cancel
            && self
                .pause
                .is_some_and(|(page, _)| !matches!(page, PauseMenu::Main))
        {
            self.pause = Some((PauseMenu::Main, 0));
            self.effect();
            return RaceInput::Pause;
        }
        let toggle_pause = if overlay_open && !paused {
            // While the Pitwall overlay is open in live mode, right-click resets sliders
            // and keyboard text entry owns Escape/letters; only explicit pause key or pad Start pauses.
            !capturing_text && (is_key_pressed(self.keys[6]) || pad.pressed(self.pad_buttons[5]))
        } else {
            is_key_pressed(self.keys[6])
                || is_key_pressed(KeyCode::Escape)
                || is_mouse_button_pressed(MouseButton::Right)
                || pad.pressed(self.pad_buttons[5])
                || cancel
        };
        if toggle_pause {
            self.pause = if paused {
                None
            } else {
                Some((PauseMenu::Main, 0))
            };
            self.effect();
            if let Some(sink) = &self.voice_sink {
                if paused {
                    sink.play();
                } else {
                    sink.pause();
                }
            }
            if let Some(sink) = &self.call_sink {
                if paused {
                    sink.play();
                } else {
                    sink.pause();
                }
            }
            return RaceInput::Pause;
        }
        if let Some((page, index)) = self.pause {
            let next = i32::from(
                is_key_pressed(KeyCode::Down)
                    || is_key_pressed(KeyCode::Right)
                    || pad.navigate(Button::DPadDown)
                    || pad.navigate(Button::DPadRight),
            ) - i32::from(
                is_key_pressed(KeyCode::Up)
                    || is_key_pressed(KeyCode::Left)
                    || pad.navigate(Button::DPadUp)
                    || pad.navigate(Button::DPadLeft),
            );
            let count = match page {
                PauseMenu::Main => 7,
                PauseMenu::Graphics => 10,
                PauseMenu::Sound => 3,
                PauseMenu::Controls => 1,
                _ => 2,
            };
            if next != 0 {
                self.pause = Some((page, (index as i32 + next).rem_euclid(count) as usize));
                self.effect();
            }
            let pos = pause_canvas().pointer();
            let row_step = pause_row_step(count as usize);
            let click = is_mouse_button_pressed(MouseButton::Left)
                && (99.0..401.0).contains(&pos.x)
                && (190.0..190.0 + count as f32 * row_step).contains(&pos.y);
            if click
                || is_key_pressed(KeyCode::Enter)
                || is_key_pressed(KeyCode::KpEnter)
                || pad.pressed(Button::South)
            {
                self.effect();
                let index = if click {
                    ((pos.y - 190.0) / row_step) as usize
                } else {
                    index
                };
                match (page, index) {
                    (PauseMenu::Main, 0) => {
                        self.pause = None;
                        if let Some(sink) = &self.voice_sink {
                            sink.play();
                        }
                        if let Some(sink) = &self.call_sink {
                            sink.play();
                        }
                    }
                    (PauseMenu::Main, 1) => self.pause = Some((PauseMenu::Graphics, 0)),
                    (PauseMenu::Main, 2) => self.pause = Some((PauseMenu::Sound, 0)),
                    (PauseMenu::Main, 3) => self.pause = Some((PauseMenu::Controls, 0)),
                    (PauseMenu::Main, 4) => {
                        self.pause = None;
                        return RaceInput::LiveTuning;
                    }
                    (PauseMenu::Main, 5) => self.pause = Some((PauseMenu::Restart, 0)),
                    (PauseMenu::Main, 6) => self.pause = Some((PauseMenu::Quit, 0)),
                    (PauseMenu::Graphics, 0) => self.dash = (self.dash + 1) % 3,
                    (PauseMenu::Graphics, 1) => self.miles = !self.miles,
                    (PauseMenu::Graphics, 2) => {
                        let _ = self.cycle_time_of_day();
                    }
                    (PauseMenu::Graphics, 3) => {
                        self.taa = !self.taa;
                        set_taa_enabled(self.taa);
                    }
                    (PauseMenu::Graphics, 4) => {
                        self.lens_effects = !self.lens_effects;
                        set_lens_effects_enabled(self.lens_effects);
                    }
                    (PauseMenu::Graphics, 5) => {
                        self.cockpit_fov =
                            (self.cockpit_fov + 1) % super::menu::COCKPIT_FOV_DEGREES.len();
                    }
                    (PauseMenu::Graphics, 6) => {
                        self.cockpit_head_motion = (self.cockpit_head_motion + 1)
                            % super::menu::COCKPIT_HEAD_MOTION_LEVELS.len();
                    }
                    (PauseMenu::Graphics, 7) => {
                        self.ghost_car = !self.ghost_car;
                    }
                    (PauseMenu::Graphics, 8) => {
                        self.particle_quality = (self.particle_quality + 1) % 3;
                        crate::gfx::set_particle_quality(crate::gfx::ParticleQuality::from_index(
                            self.particle_quality,
                        ));
                    }
                    (PauseMenu::Sound, 0) => self.effects = next_volume(self.effects),
                    (PauseMenu::Sound, 1) => self.copilot = next_volume(self.copilot),
                    (PauseMenu::Restart, 1) => {
                        self.pause = None;
                        return RaceInput::Restart;
                    }
                    (PauseMenu::Quit, 1) => return RaceInput::Return,
                    _ => self.pause = Some((PauseMenu::Main, 0)),
                }
            }
            return RaceInput::Pause;
        }
        if capturing_text {
            return RaceInput::Run;
        }
        if is_key_pressed(self.keys[5]) || pad.pressed(self.pad_buttons[1]) {
            self.camera = (self.camera + 1) % 5;
        }
        if self.manual {
            self.shift = (self.shift
                + i32::from(is_key_pressed(self.keys[8]) || pad.pressed(self.pad_buttons[3]))
                - i32::from(is_key_pressed(self.keys[9]) || pad.pressed(self.pad_buttons[4])))
            .clamp(-1, 1);
        }
        if pad.pressed(self.pad_buttons[7]) {
            RaceInput::Restart
        } else {
            RaceInput::Run
        }
    }

    pub fn begin_replay(&mut self, result: &RaceResult) {
        self.voice_sink = None;
        self.call_sink = None;
        self.current_call = None;
        let rally_finished = self
            .rally_summary
            .as_ref()
            .is_some_and(|r| r.stage_index + 1 >= r.total_stages);
        self.finish = FinishFlow {
            new_record: self.best.is_none_or(|best| result.time < best),
            has_rally_classification: self.rally_summary.is_some(),
            rally_finished,
            ..Default::default()
        };
    }

    pub fn holding_arrival(&self) -> bool {
        self.finish.holding()
    }

    #[cfg(not(feature = "demo"))]
    pub fn review_clock(&mut self, time: f32) {
        self.clock_state.countdown = Some(0.0);
        self.clock_state.elapsed = time;
    }

    #[cfg(not(feature = "demo"))]
    pub fn capture_review(&self) {
        if let Some((path, _)) = &self.review {
            let name = if self.finish.holding() {
                "Arrival".to_owned()
            } else {
                format!("{:?}", self.finish.page)
            };
            let file = path.join(format!("{name}.png"));
            if !file.exists()
                && self.finish.exit.is_none()
                && ((self.finish.holding() && self.finish.age > 0.5)
                    || (self.finish.ready() && self.review_page_age > 0.25))
            {
                get_screen_data().export_png(&file.to_string_lossy());
            }
        }
    }

    pub fn finish_input(&mut self, pad: &PadInput) -> FinishInput {
        self.finish.age += get_frame_time().min(0.1);
        if is_quit_requested() {
            return FinishInput::Exit(FinishExit::Quit);
        }
        if let Some((exit, age)) = &mut self.finish.exit {
            *age += get_frame_time().min(0.1);
            return if *age >= EXIT_FADE {
                FinishInput::Exit(*exit)
            } else {
                FinishInput::None
            };
        }
        if !self.finish.ready() {
            return FinishInput::None;
        }
        let c = Canvas::responsive();
        let point = c.pointer();
        let click = is_mouse_button_pressed(MouseButton::Left);
        let mut confirm = super::confirm() || pad.pressed(Button::South);
        #[cfg(not(feature = "demo"))]
        if let Some((_, exit)) = &self.review {
            self.review_page_age += get_frame_time().min(0.1);
            // Keep the short fixture replay running long enough to wrap.
            let wait = if self.finish.page == FinishPage::Replay {
                16.0
            } else {
                1.0
            };
            if self.review_page_age >= wait {
                self.review_page_age = 0.0;
                self.finish.selection = match exit {
                    FinishExit::Restart => 0,
                    FinishExit::Service => 1,
                    FinishExit::Quit => 2,
                };
                confirm = true;
            }
        }
        let controls = FinishControls {
            confirm,
            back: super::cancel() || pad.pressed(Button::East),
            direction: i32::from(is_key_pressed(KeyCode::Down) || pad.navigate(Button::DPadDown))
                - i32::from(is_key_pressed(KeyCode::Up) || pad.navigate(Button::DPadUp)),
            click,
            option: (0..self.finish.option_count()).find(|&i| {
                click && finish_option_rect(i, Canvas::portrait(), c.left_edge()).contains(point)
            }),
            rewind: is_key_pressed(KeyCode::R) || pad.pressed(Button::North),
            hide: is_key_pressed(KeyCode::Space) || pad.pressed(Button::West),
        };
        if controls.confirm || controls.back || controls.direction != 0 || controls.click {
            self.effect();
        }
        let page = self.finish.page;
        let input = self.finish.input(controls);
        if self.finish.page != page {
            self.review_page_age = 0.0;
        }
        input
    }

    fn tr<'b>(&self, labels: [&'b str; 5]) -> &'b str {
        labels[self.config.language.min(4)]
    }

    pub fn draw_finish(&self, result: &RaceResult, arrival: Telemetry) {
        let c = Canvas::responsive();
        let portrait = Canvas::portrait();
        let left = if portrait { 28.0 } else { c.left_edge() };
        let right = if portrait { 404.0 } else { c.right_edge() };
        let pilot = self.config.pilot().unwrap_or(&self.text.menu[0x1f]);
        let dim = color_u8!(178, 188, 218, 255);
        let orange = color_u8!(237, 111, 35, 255);
        let active_blue = color_u8!(48, 62, 185, 255);
        let draw_piped_title = |parts: &[&str], x_start: f32, y: f32, scale: f32| {
            let mut x = x_start;
            for (idx, part) in parts.iter().enumerate() {
                c.text(&self.view.regular, part, x, y, scale, WHITE);
                x += self.view.regular.width(part) * scale + 10.0;
                if idx + 1 < parts.len() {
                    c.rect(Rect::new(x, y - 8.0, 1.0, 28.0 * scale + 4.0), WHITE);
                    x += 10.0;
                }
            }
        };
        if self.finish.holding() {
            self.draw(arrival);
        } else {
            if self.finish.page != FinishPage::Replay {
                draw_rectangle(
                    0.0,
                    0.0,
                    screen_width(),
                    screen_height(),
                    color_u8!(77, 88, 128, 186),
                );
            }
            match self.finish.page {
                FinishPage::Replay => {
                    draw_piped_title(
                        &[
                            self.tr(["replay", "rejouer", "repetición", "replay", "wiederholung"]),
                            pilot,
                        ],
                        left,
                        42.0,
                        0.85,
                    );
                }
                FinishPage::Times => {
                    c.text(
                        &self.view.regular,
                        self.tr([
                            "stage times",
                            "temps de l’étape",
                            "tiempos de tramo",
                            "tempi di prova",
                            "etappenzeiten",
                        ]),
                        left,
                        42.0,
                        0.88,
                        WHITE,
                    );
                    c.crop(
                        &self.logo,
                        Rect::new(right - 74.0, 28.0, 74.0, 30.0),
                        Rect::new(35.0, 93.0, 184.0, 76.0),
                        WHITE,
                    );
                    let player_time_x = if portrait {
                        right
                    } else {
                        left + (right - left) * 0.34
                    };
                    let rec_label_x = left + (right - left) * 0.62;
                    c.text(
                        &self.view.small,
                        self.tr(["section", "section", "sección", "settore", "abschnitt"]),
                        left,
                        130.0,
                        0.72,
                        WHITE,
                    );
                    c.text(
                        &self.view.small,
                        &format!(
                            "{} : {pilot}",
                            self.tr(["driver", "joueur", "piloto", "pilota", "fahrer"])
                        ),
                        left,
                        158.0,
                        0.72,
                        WHITE,
                    );
                    let sections = result.section_times();
                    for (index, time) in sections.iter().enumerate() {
                        let y = 130.0 + index as f32 * 28.0;
                        c.right(
                            &self.view.regular,
                            &race_time(*time),
                            player_time_x,
                            y - 2.0,
                            0.60,
                            WHITE,
                        );
                    }
                    let total_y = 148.0 + sections.len().max(8) as f32 * 28.0;
                    c.text(&self.view.small, "total", left, total_y, 0.78, WHITE);
                    c.right(
                        &self.view.regular,
                        &race_time(result.time),
                        player_time_x,
                        total_y - 2.0,
                        0.62,
                        WHITE,
                    );
                    if !portrait {
                        let rec_name = self.best_record_name.as_deref().unwrap_or("cmr");
                        c.text(
                            &self.view.small,
                            self.tr([
                                "stage record",
                                "record étape",
                                "récord de tramo",
                                "record prova",
                                "etappenrekord",
                            ]),
                            rec_label_x,
                            130.0,
                            0.72,
                            dim,
                        );
                        c.text(
                            &self.view.small,
                            &format!(
                                "{} : {rec_name}",
                                self.tr(["driver", "joueur", "piloto", "pilota", "fahrer"])
                            ),
                            rec_label_x,
                            158.0,
                            0.72,
                            dim,
                        );
                        for index in 0..sections.len().max(8) {
                            let y = 130.0 + index as f32 * 28.0;
                            let split_str = self
                                .best_record_splits
                                .get(index)
                                .map(|&t| race_time(t))
                                .unwrap_or_else(|| "01:00.00".to_owned());
                            c.right(&self.view.regular, &split_str, right, y - 2.0, 0.60, dim);
                        }
                        let rec_total = self.best.map(race_time).unwrap_or_else(|| "08:00.00".to_owned());
                        c.text(&self.view.small, "total", rec_label_x, total_y, 0.78, dim);
                        c.right(&self.view.regular, &rec_total, right, total_y - 2.0, 0.62, dim);
                    }
                }
                FinishPage::Record => {
                    let y = 216.0;
                    draw_piped_title(
                        &[
                            self.tr([
                                "congratulations",
                                "félicitations",
                                "enhorabuena",
                                "congratulazioni",
                                "glückwunsch",
                            ]),
                            self.tr([
                                "best score",
                                "meilleur score",
                                "mejor tiempo",
                                "miglior tempo",
                                "bestzeit",
                            ]),
                        ],
                        left,
                        y,
                        0.82,
                    );
                    let suffix = self.tr([
                        "YOU HAVE SET THE FASTEST TIME FOR THIS STAGE",
                        "VOUS AVEZ EFFECTUÉ LE MEILLEUR TEMPS POUR CETTE ÉTAPE",
                        "HAS LOGRADO EL MEJOR TIEMPO EN ESTE TRAMO",
                        "HAI STABILITO IL MIGLIOR TEMPO IN QUESTA PROVA",
                        "DU HAST DIE BESTZEIT FÜR DIESE ETAPPE AUFGESTELLT",
                    ]);
                    let msg = format!("{}, {suffix}", pilot.to_uppercase());
                    c.text(&self.view.small, &msg, left, y + 32.0, 0.56, WHITE);
                    c.text(&self.view.regular, &race_time(result.time), left, y + 66.0, 0.78, WHITE);
                }
                FinishPage::Classification => {
                    if let Some(rally) = &self.rally_summary {
                        let country = rally.country_label.to_lowercase();
                        let day = format!(
                            "{} {}",
                            self.tr(["day", "jour", "día", "giorno", "tag"]),
                            rally.stage_index / 4 + 1
                        );
                        let stage = format!(
                            "{} {}",
                            self.tr(["stage", "étape", "tramo", "prova", "etappe"]),
                            rally.stage_index + 1
                        );
                        draw_piped_title(&[&country, &day, &stage], left, 42.0, 0.88);
                    } else {
                        c.text(
                            &self.view.regular,
                            self.tr([
                                "stage result",
                                "résultat de l’étape",
                                "resultado del tramo",
                                "risultato prova",
                                "etappenergebnis",
                            ]),
                            left,
                            42.0,
                            0.88,
                            WHITE,
                        );
                    }
                    let standings = generate_stage_classification(
                        self.stage,
                        self.difficulty,
                        pilot,
                        &self.vehicle_label,
                        result.time,
                    );
                    let leader_time = standings.first().map_or(result.time, |e| e.time);
                    for (rank, entry) in standings.iter().take(8).enumerate() {
                        let y = 110.0 + rank as f32 * 40.0;
                        let badge = Rect::new(left, y, 26.0, 26.0);
                        c.rect(badge, if entry.is_player { orange } else { active_blue });
                        c.centered(
                            &self.view.regular,
                            &(rank + 1).to_string(),
                            badge.center().x,
                            badge.y + 5.0,
                            0.58,
                            WHITE,
                        );
                        let tint = if entry.is_player { WHITE } else { dim };
                        c.text(&self.view.regular, &entry.driver, left + 42.0, y - 2.0, 0.62, tint);
                        c.text(&self.view.small, &entry.car, left + 42.0, y + 18.0, 0.48, dim);
                        let time_str = if rank == 0 {
                            race_time(entry.time)
                        } else {
                            format!("+{}", race_time(entry.time - leader_time))
                        };
                        c.right(&self.view.regular, &time_str, right, y + 2.0, 0.58, tint);
                    }
                }
                FinishPage::RallyClassification => {
                    if let Some(rally) = &self.rally_summary {
                        let country = rally.country_label.to_lowercase();
                        let rally_word = self.tr(["rally", "rallye", "rally", "rally", "rallye"]);
                        if self.finish.rally_finished {
                            draw_piped_title(
                                &[
                                    &country,
                                    rally_word,
                                    self.tr([
                                        "total time",
                                        "temps total",
                                        "tiempo total",
                                        "tempo totale",
                                        "gesamtzeit",
                                    ]),
                                ],
                                left,
                                42.0,
                                0.88,
                            );
                        } else {
                            draw_piped_title(&[&country, rally_word], left, 42.0, 0.88);
                        }
                    }
                    let mut total = result.time;
                    if let Some(rally) = &self.rally_summary {
                        for (_, time) in &rally.previous_stages {
                            total += *time;
                        }
                    }
                    let standings = generate_stage_classification(
                        self.stage,
                        self.difficulty,
                        pilot,
                        &self.vehicle_label,
                        total,
                    );
                    let leader_time = standings.first().map_or(total, |e| e.time);
                    for (rank, entry) in standings.iter().take(6).enumerate() {
                        let y = 110.0 + rank as f32 * 38.0;
                        let badge = Rect::new(left, y, 26.0, 26.0);
                        c.rect(badge, if entry.is_player { orange } else { active_blue });
                        c.centered(
                            &self.view.regular,
                            &(rank + 1).to_string(),
                            badge.center().x,
                            badge.y + 5.0,
                            0.58,
                            WHITE,
                        );
                        let tint = if entry.is_player { WHITE } else { dim };
                        c.text(&self.view.regular, &entry.driver, left + 42.0, y - 2.0, 0.62, tint);
                        c.text(&self.view.small, &entry.car, left + 42.0, y + 18.0, 0.48, dim);
                        let time_str = if rank == 0 {
                            race_time(entry.time)
                        } else {
                            format!("+{}", race_time(entry.time - leader_time))
                        };
                        c.right(&self.view.regular, &time_str, right, y + 2.0, 0.58, tint);
                    }
                }
                FinishPage::Options => {
                    c.text(
                        &self.view.regular,
                        self.tr(["options", "options", "opciones", "opzioni", "optionen"]),
                        left,
                        42.0,
                        0.88,
                        WHITE,
                    );
                    let items: Vec<(&str, &str)> = if self.finish.has_rally_classification
                        && self.finish.rally_finished
                    {
                        vec![
                            (
                                self.tr([
                                    "restart rally",
                                    "recommencer le rallye",
                                    "reiniciar rally",
                                    "riavvia rally",
                                    "rallye neu starten",
                                ]),
                                self.tr([
                                    "RETURN TO START OF RALLY",
                                    "RETOURNER AU DEBUT DU RALLYE",
                                    "VOLVER AL INICIO DEL RALLY",
                                    "TORNA ALL'INIZIO DEL RALLY",
                                    "ZURÜCK ZUM RALLYE-START",
                                ]),
                            ),
                            (
                                self.tr([
                                    "quit game",
                                    "quitter la partie",
                                    "salir",
                                    "esci",
                                    "beenden",
                                ]),
                                self.tr([
                                    "RETURN TO MAIN MENU",
                                    "RETOURNER AU MENU PRINCIPAL",
                                    "VOLVER AL MENÚ PRINCIPAL",
                                    "TORNA AL MENU PRINCIPALE",
                                    "ZURÜCK ZUM HAUPTMENÜ",
                                ]),
                            ),
                        ]
                    } else if self.finish.has_rally_classification {
                        vec![
                            (
                                self.tr([
                                    "continue",
                                    "continuer",
                                    "continuar",
                                    "continua",
                                    "weiter",
                                ]),
                                self.tr([
                                    "CONTINUE TO NEXT STAGE",
                                    "PASSER A L'ETAPE SUIVANTE",
                                    "CONTINUAR AL SIGUIENTE TRAMO",
                                    "PROSEGUI ALLA PROVA SUCCESSIVA",
                                    "WEITER ZUR NÄCHSTEN ETAPPE",
                                ]),
                            ),
                            (
                                self.tr([
                                    "restart rally",
                                    "recommencer le rallye",
                                    "reiniciar rally",
                                    "riavvia rally",
                                    "rallye neu starten",
                                ]),
                                self.tr([
                                    "RETURN TO START OF RALLY",
                                    "RETOURNER AU DEBUT DU RALLYE",
                                    "VOLVER AL INICIO DEL RALLY",
                                    "TORNA ALL'INIZIO DEL RALLY",
                                    "ZURÜCK ZUM RALLYE-START",
                                ]),
                            ),
                            (
                                self.tr(["quit", "quitter", "salir", "esci", "beenden"]),
                                self.tr([
                                    "RETURN TO MAIN MENU",
                                    "RETOURNER AU MENU PRINCIPAL",
                                    "VOLVER AL MENÚ PRINCIPAL",
                                    "TORNA AL MENU PRINCIPALE",
                                    "ZURÜCK ZUM HAUPTMENÜ",
                                ]),
                            ),
                        ]
                    } else {
                        vec![
                            (
                                self.tr([
                                    "restart stage",
                                    "recommencer l’étape",
                                    "reiniciar tramo",
                                    "riavvia prova",
                                    "etappe neu starten",
                                ]),
                                self.tr([
                                    "SAME CAR AND SETUP",
                                    "MÊME VOITURE ET MÊMES RÉGLAGES",
                                    "MISMO COCHE Y REGLAJE",
                                    "STESSA AUTO E ASSETTO",
                                    "GLEICHES AUTO UND SETUP",
                                ]),
                            ),
                            (
                                self.tr([
                                    "return to service",
                                    "revenir à l’aire de réparation",
                                    "volver al servicio",
                                    "torna all'assistenza",
                                    "zurück zum service",
                                ]),
                                self.tr([
                                    "SERVICE INFORMATION",
                                    "INFORMATIONS DE SERVICE",
                                    "INFORMACIÓN DE SERVICIO",
                                    "INFORMAZIONI ASSISTENZA",
                                    "SERVICE-INFORMATIONEN",
                                ]),
                            ),
                            (
                                self.tr([
                                    "quit game",
                                    "quitter la partie",
                                    "salir",
                                    "esci",
                                    "beenden",
                                ]),
                                self.tr([
                                    "RETURN TO MAIN MENU",
                                    "RETOURNER AU MENU PRINCIPAL",
                                    "VOLVER AL MENÚ PRINCIPAL",
                                    "TORNA AL MENU PRINCIPALE",
                                    "ZURÜCK ZUM HAUPTMENÜ",
                                ]),
                            ),
                        ]
                    };
                    for (index, (label, desc)) in items.iter().enumerate() {
                        let rect = finish_option_rect(index, portrait, c.left_edge());
                        let selected = self.finish.selection == index;
                        let tint = if selected { WHITE } else { dim };
                        // Exact PC square arrow badge: filled indigo when active, outlined when inactive.
                        let sq = Rect::new(rect.x, rect.y + 8.0, 12.0, 12.0);
                        if selected {
                            c.rect(sq, active_blue);
                        } else {
                            c.hairline(Rect::new(sq.x, sq.y, sq.w, 1.0), dim);
                            c.hairline(Rect::new(sq.x, sq.bottom() - 1.0, sq.w, 1.0), dim);
                            c.hairline(Rect::new(sq.x, sq.y, 1.0, sq.h), dim);
                            c.hairline(Rect::new(sq.right() - 1.0, sq.y, 1.0, sq.h), dim);
                        }
                        c.text(
                            &self.view.small,
                            ">",
                            sq.x + 2.5,
                            sq.y - 1.0,
                            0.55,
                            tint,
                        );
                        c.text(
                            &self.view.regular,
                            label,
                            rect.x + 26.0,
                            rect.y + 4.0,
                            0.64,
                            tint,
                        );
                        c.text(
                            &self.view.small,
                            desc,
                            rect.x + 26.0,
                            rect.y + 26.0,
                            0.46,
                            tint,
                        );
                    }
                }
            }
            let hint_y = if portrait { 674.0 } else { 454.0 };
            c.text(
                &self.view.small,
                self.tr([
                    "Enter / A: confirm   Esc / B: back",
                    "Entrée / A : valider   Échap / B : retour",
                    "Intro / A: confirmar   Esc / B: volver",
                    "Invio / A: conferma   Esc / B: indietro",
                    "Enter / A: bestätigen   Esc / B: zurück",
                ]),
                left,
                hint_y,
                0.60,
                dim,
            );
        }
        let age = self.finish.age;
        let alpha = if self.finish.holding() {
            ((age - ARRIVAL_HOLD) / ARRIVAL_FADE).clamp(0.0, 1.0)
        } else {
            (1.0 - (age - ARRIVAL_HOLD - ARRIVAL_FADE) / REPLAY_FADE).clamp(0.0, 1.0)
        };
        if alpha > 0.0 {
            draw_rectangle(
                0.0,
                0.0,
                screen_width(),
                screen_height(),
                Color::new(0.0, 0.0, 0.0, alpha),
            );
        }
        if let Some((exit, age)) = self.finish.exit {
            let tint = if exit == FinishExit::Service {
                color_u8!(153, 176, 167, 255)
            } else {
                BLACK
            };
            draw_rectangle(
                0.0,
                0.0,
                screen_width(),
                screen_height(),
                Color::new(tint.r, tint.g, tint.b, (age / EXIT_FADE).min(1.0)),
            );
        }
    }

    pub fn reset(&mut self) {
        self.clock_state = RaceClock::default();
        self.call_sink = None;
        self.current_call = None;
        self.shift = 0;
        self.voice_sink = None;
    }

    pub fn take_shift(&mut self) -> i32 {
        std::mem::take(&mut self.shift)
    }

    pub fn call(&mut self, word: u32) {
        let call = Call::from_word(word);
        if self.copilot > 0.0 && !call.words.is_empty() {
            let volume = self.copilot;
            let samples = call
                .words
                .iter()
                .filter_map(|name| self.speech.get(*name).cloned());
            if let Some(sink) = self.call_sink.as_ref().filter(|sink| !sink.empty()) {
                self.media.append_copilot(sink, samples);
            } else {
                self.call_sink = self.media.sequence_copilot(samples, volume);
            }
        }
        if call.sprite.is_some() {
            self.current_call = Some((call, self.elapsed()));
        }
    }

    pub fn stage_start(&mut self, holding_launch_rpm: bool, step: f32) {
        if self.clock_state.stage(holding_launch_rpm, step) {
            self.voice_sink = self.media.play_copilot(self.voice[0].clone(), self.copilot);
        }
    }

    pub fn countdown(&self) -> Option<f32> {
        self.clock_state.countdown
    }

    pub fn elapsed(&self) -> f32 {
        self.clock_state.elapsed
    }

    pub fn add_penalty(&mut self, seconds: f32) {
        self.clock_state.elapsed += seconds.max(0.0);
    }

    pub fn tick(&mut self, delta: f32) {
        if let Some(cue) = self.clock_state.tick(delta) {
            self.voice_sink = self
                .media
                .play_copilot(self.voice[cue].clone(), self.copilot);
        }
    }

    fn effect(&self) {
        if let Some(sink) = self
            .media
            .play(self.move_wav.clone(), self.effects(), false)
        {
            sink.detach();
        }
    }

    pub fn draw(&self, data: Telemetry) {
        let c = Canvas::menu();
        let scale = 0.45;
        if self.countdown() == Some(0.0) {
            c.text(
                &self.clock,
                &race_time(self.elapsed()),
                25.0,
                27.0,
                scale,
                WHITE,
            );
        }
        if let Some(time) = self.best {
            c.text(
                &self.view.small,
                &self.text.race[0x30],
                25.0,
                44.0,
                0.63,
                INK,
            );
            c.text(&self.clock, &race_time(time), 25.0, 59.0, scale, WHITE);
        }
        if let Some(time) = data.last_split.filter(|time| self.elapsed() - time < 4.0) {
            c.centered(&self.clock, &race_time(time), 320.0, 31.0, 0.54, WHITE);
            if let Some(idx) = data.last_split_index
                && let Some(delta) = split_delta_seconds(&self.best_record_splits, idx, time)
            {
                let delta_color = if delta <= 0.0 {
                    color_u8!(82, 232, 122, 255)
                } else {
                    color_u8!(245, 86, 72, 255)
                };
                c.centered(
                    &self.view.regular,
                    &format!("{delta:+.2}"),
                    320.0,
                    54.0,
                    0.56,
                    delta_color,
                );
            }
        }
        let width = 117.0;
        c.rect(
            Rect::new(25.0, 446.0, width, 4.0),
            color_u8!(22, 53, 59, 140),
        );
        c.rect(
            Rect::new(25.0, 446.0, width * data.progress, 4.0),
            color_u8!(223, 227, 203, 220),
        );
        for i in 1..data.splits {
            let x = 25.0 + width * i as f32 / data.splits as f32;
            c.rect(Rect::new(x, 445.0, 1.0, 6.0), WHITE);
        }
        self.draw_dash(&c, &data);
        if let Some((call, since)) = self
            .current_call
            .as_ref()
            .filter(|(_, since)| self.elapsed() - since < 3.0)
            && let Some(icon) = call.sprite
        {
            let mut source = Rect::new(
                1.0 + (icon % 4) as f32 * 102.0,
                (icon / 4) as f32 * 102.0,
                102.0,
                102.0,
            );
            if icon == 7 {
                source = Rect::new(307.0, 109.0, 107.0, 92.0);
            }
            let tint = if call.caution {
                color_u8!(255, 245, 86, 255)
            } else {
                WHITE
            };
            let dest = Rect::new(294.0, 39.0, 52.0, 52.0);
            let alpha = ((3.0 - (self.elapsed() - since)) * 3.0).clamp(0.0, 1.0);
            c.sprite_region(
                &self.arrows,
                dest,
                source,
                Color::new(tint.r, tint.g, tint.b, alpha),
                call.left,
            );
        }
        if let Some(countdown) = self.countdown() {
            if countdown > 0.0 {
                c.centered(
                    &self.digits,
                    &format!("{:.0}", countdown.ceil()),
                    320.0,
                    192.0,
                    0.9,
                    WHITE,
                );
            } else if self.elapsed() < 0.75 {
                c.centered(&self.view.big, "GO", 320.0, 192.0, 0.72, WHITE);
            }
        }
        if data.reset_hold > 0.05 && self.pause.is_none() {
            let ratio = data.reset_hold.clamp(0.0, 1.0);
            let bar_w = 140.0;
            let bar_h = 6.0;
            let bar_x = 320.0 - bar_w * 0.5;
            let bar_y = 148.0;
            let label = self.tr([
                "RESETTING CAR",
                "REMISE EN PISTE",
                "FAHRZEUG ZURÜCKSETZEN",
                "RIPRISTINO AUTO",
                "RECOLOCANDO COCHE",
            ]);
            c.centered(&self.view.small, label, 320.0, bar_y - 9.0, 0.55, WHITE);
            c.rect(
                Rect::new(bar_x - 1.0, bar_y - 1.0, bar_w + 2.0, bar_h + 2.0),
                color_u8!(12, 16, 24, 190),
            );
            c.rect(
                Rect::new(bar_x, bar_y, bar_w * ratio, bar_h),
                color_u8!(237, 111, 35, 235),
            );
        }
        if let Some((page, row)) = self.pause {
            self.draw_pause(&pause_canvas(), page, row);
        }
    }

    fn draw_dash(&self, c: &Canvas, data: &Telemetry) {
        let speed = if self.miles {
            data.speed * 0.621_371
        } else {
            data.speed
        };
        let rpm = (data.rpm / 8000.0).clamp(0.0, 1.0);
        let gear = match data.gear {
            -1 => "R".into(),
            0 => "N".into(),
            gear => gear.to_string(),
        };
        if self.dash == 1 {
            c.crop(
                &self.digital,
                Rect::new(513.0, 343.0, 100.0, 61.0),
                Rect::new(0.0, 0.0, 300.0, 183.0),
                WHITE,
            );
            if rpm > 0.0 {
                c.crop(
                    &self.digital,
                    Rect::new(513.0, 343.0, 100.0 * rpm, 61.0),
                    Rect::new(0.0, 200.0, 300.0 * rpm, 183.0),
                    WHITE,
                );
            }
            c.text(&self.view.regular, &gear, 507.0, 405.0, 1.05, WHITE);
            c.right(
                &self.digits,
                &format!("{speed:.0}"),
                604.0,
                408.0,
                0.47,
                WHITE,
            );
        } else {
            c.sprite(&self.dial, Rect::new(506.0, 334.0, 126.0, 126.0), WHITE);
            let center = vec2(568.0, 394.0);
            let angle = (32.0 + rpm * 288.0_f32).to_radians();
            c.line(
                center,
                center + vec2(angle.cos(), angle.sin()) * 46.0,
                1.5,
                color_u8!(236, 44, 32, 255),
            );
            c.centered(&self.view.regular, &gear, 568.0, 374.0, 0.90, WHITE);
            c.right(
                &self.digits,
                &format!("{speed:.0}"),
                586.0,
                409.0,
                0.34,
                WHITE,
            );
        }
        c.crop(
            &self.units[usize::from(self.miles)],
            Rect::new(602.0, 425.0, 11.0, 16.0),
            Rect::new(22.0, 0.0, 21.0, 33.0),
            WHITE,
        );
        c.crop(
            &self.logo,
            Rect::new(536.0, 446.0, 57.0, 22.0),
            Rect::new(35.0, 93.0, 184.0, 76.0),
            WHITE,
        );
    }

    fn draw_pause(&self, c: &Canvas, page: PauseMenu, row: usize) {
        draw_rectangle(
            0.0,
            0.0,
            screen_width(),
            screen_height(),
            color_u8!(16, 35, 35, 155),
        );
        let game = &self.text.race;
        let menu = &self.text.menu;
        let pitwall_label = self.tr([
            "pitwall setup (f6)",
            "atelier réglages (f6)",
            "taller ajustes (f6)",
            "assetto pitwall (f6)",
            "setup-werkstatt (f6)",
        ]);
        let (title, labels, values): (String, Vec<&str>, Vec<String>) = match page {
            PauseMenu::Main => (
                format!("{} {}", game[0x17], game[0x18]),
                vec![
                    game[0x13].as_str(),
                    game[0x09].as_str(),
                    game[0x0b].as_str(),
                    game[0x0d].as_str(),
                    pitwall_label,
                    game[0x0f].as_str(),
                    game[0x11].as_str(),
                ],
                Vec::new(),
            ),
            PauseMenu::Graphics => (
                game[0x09].clone(),
                vec![
                    menu[0x151].as_str(),
                    game[0x39].as_str(),
                    crate::drive::atmosphere::TimeOfDay::setting_label(self.config.language),
                    super::menu::taa_label(self.config.language),
                    super::menu::lens_effects_label(self.config.language),
                    super::menu::cockpit_fov_label(self.config.language),
                    super::menu::cockpit_head_motion_label(self.config.language),
                    super::menu::ghost_car_label(self.config.language),
                    super::menu::particle_quality_label(self.config.language),
                    game[0x63].as_str(),
                ],
                vec![
                    menu[0x152 + self.dash].clone(),
                    game[0x9e + usize::from(self.miles)].clone(),
                    self.time_of_day().label(self.config.language).to_owned(),
                    menu[0x133 + usize::from(self.taa)].clone(),
                    menu[0x133 + usize::from(self.lens_effects)].clone(),
                    format!("{}°", self.cockpit_fov_degrees()),
                    format!("{} %", self.cockpit_head_motion_percent()),
                    menu[0x133 + usize::from(self.ghost_car)].clone(),
                    super::menu::particle_quality_value(
                        self.particle_quality,
                        self.config.language,
                    )
                    .to_owned(),
                ],
            ),
            PauseMenu::Sound => (
                game[0x0b].clone(),
                vec![game[0x1a].as_str(), game[0x1b].as_str(), game[0x63].as_str()],
                vec![
                    format!("{:.0} %", self.effects * 100.0),
                    format!("{:.0} %", self.copilot * 100.0),
                ],
            ),
            PauseMenu::Controls => (game[0x0d].clone(), vec![game[0x63].as_str()], Vec::new()),
            PauseMenu::Quit => (
                game[0x76].clone(),
                vec![menu[4].as_str(), menu[5].as_str()],
                Vec::new(),
            ),
            PauseMenu::Restart => (
                menu[0x89].clone(),
                vec![menu[4].as_str(), menu[5].as_str()],
                Vec::new(),
            ),
        };
        let title = title.to_lowercase();
        c.text(
            &self.view.big,
            &title,
            102.0,
            127.0,
            (302.0 / self.view.big.width(&title).max(1.0)).min(0.63),
            WHITE,
        );
        c.rect(Rect::new(99.0, 189.0, 302.0, 0.8), INK);
        let row_step = pause_row_step(labels.len());
        let text_offset = ((row_step - 16.0) * 0.5).max(6.0);
        for (i, label) in labels.iter().enumerate() {
            let top = 190.0 + i as f32 * row_step;
            let tint = if i == row { WHITE } else { INK };
            c.text(&self.view.regular, label, 122.0, top + text_offset, 0.69, tint);
            if let Some(value) = values.get(i) {
                c.right(&self.view.regular, value, 391.0, top + text_offset, 0.61, tint);
            }
            c.rect(Rect::new(99.0, top + row_step - 1.0, 302.0, 0.8), tint);
        }
        let pitwall_help = self.tr([
            "LIVE VEHICLE TUNING WORKSHOP (F6)",
            "ATELIER DE RÉGLAGE VÉHICULE EN TEMPS RÉEL (F6)",
            "TALLER DE AJUSTE EN TIEMPO REAL (F6)",
            "OFFICINA ASSETTO IN TEMPO REALE (F6)",
            "LIVE-FAHRZEUG-SETUP-WERKSTATT (F6)",
        ]);
        let help = match page {
            PauseMenu::Main => match row {
                0 => game[0x14].as_str(),
                1 => game[0x0a].as_str(),
                2 => game[0x0c].as_str(),
                3 => game[0x0e].as_str(),
                4 => pitwall_help,
                5 => game[0x10].as_str(),
                _ => game[0x12].as_str(),
            },
            _ => menu[0xf9].as_str(),
        };
        for (i, line) in help.split('^').take(2).enumerate() {
            let size = (299.0 / self.view.small.width(line).max(1.0)).min(0.66);
            c.text(
                &self.view.small,
                line,
                102.0,
                439.0 + i as f32 * 13.0,
                size,
                INK,
            );
        }
        if matches!(page, PauseMenu::Controls) {
            for (i, label) in super::menu::BIND_LABELS.iter().enumerate() {
                let y = 237.0 + i as f32 * 17.0;
                c.text(&self.view.small, &menu[*label], 122.0, y, 0.65, INK);
                c.right(
                    &self.view.small,
                    &format!("{:?}", self.keys[i]),
                    392.0,
                    y,
                    0.65,
                    WHITE,
                );
            }
        }
    }
}

fn next_volume(value: f32) -> f32 {
    (((value * 10.0).round() as u32 + 1) % 11) as f32 / 10.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn section_durations_include_the_finish_and_preserve_the_measured_total() {
        let durations = [
            23.734, 17.864, 18.144, 17.374, 21.834, 20.574, 22.044, 36.904,
        ];
        let mut total = 0.0;
        let splits = durations
            .iter()
            .map(|duration| {
                total += duration;
                total
            })
            .collect();
        let result = RaceResult {
            time: total,
            splits,
            exit: FinishExit::Service,
            car_state: Default::default(),
        };
        let sections = result.section_times();
        assert_eq!(sections.len(), 8);
        for (actual, expected) in sections.iter().zip(durations) {
            assert!((actual - expected).abs() < 0.00002);
        }
        assert!((sections.iter().sum::<f32>() - result.time).abs() < 0.00002);
        // Formatting each duration independently need not preserve the rounded total.
        let displayed_sum: i32 = sections
            .iter()
            .map(|time| (time * 100.0).round() as i32)
            .sum();
        assert_ne!(displayed_sum, (result.time * 100.0).round() as i32);
        assert!(
            RaceResult {
                time: 0.0,
                splits: vec![],
                exit: FinishExit::Quit,
                car_state: Default::default(),
            }
            .section_times()
            .is_empty()
        );
    }

    #[test]
    fn finish_navigation_includes_only_the_applicable_record_branch() {
        for new_record in [false, true] {
            let mut flow = FinishFlow {
                new_record,
                ..Default::default()
            };
            assert!(flow.holding());
            assert!(!flow.ready());
            flow.age = ARRIVAL_HOLD + ARRIVAL_FADE + REPLAY_FADE;
            assert!(!flow.holding());
            assert!(flow.ready());
            flow.next();
            assert_eq!(flow.page, FinishPage::Times);
            flow.next();
            if new_record {
                assert_eq!(flow.page, FinishPage::Record);
                flow.next();
            }
            assert_eq!(flow.page, FinishPage::Classification);
            flow.next();
            assert_eq!(flow.page, FinishPage::Options);
            flow.back();
            flow.back();
            assert_eq!(
                flow.page,
                if new_record {
                    FinishPage::Record
                } else {
                    FinishPage::Times
                }
            );
            if new_record {
                flow.back();
            }
            flow.back();
            assert_eq!(flow.page, FinishPage::Replay);
            flow.exit = Some((FinishExit::Restart, 0.0));
            assert!(!flow.ready());
        }

        // Single rally adds RallyClassification between Classification and Options,
        // and maps Options to [Service (continue), Restart (restart rally), Quit].
        let mut rally_flow = FinishFlow {
            has_rally_classification: true,
            ..Default::default()
        };
        rally_flow.next();
        assert_eq!(rally_flow.page, FinishPage::Times);
        rally_flow.next();
        assert_eq!(rally_flow.page, FinishPage::Classification);
        rally_flow.next();
        assert_eq!(rally_flow.page, FinishPage::RallyClassification);
        rally_flow.next();
        assert_eq!(rally_flow.page, FinishPage::Options);
        rally_flow.input(FinishControls {
            confirm: true,
            ..Default::default()
        });
        assert_eq!(rally_flow.exit, Some((FinishExit::Service, 0.0)));
    }

    #[test]
    fn finish_options_support_navigation_and_the_same_click_rectangles_as_rendering() {
        for (index, expected) in [FinishExit::Restart, FinishExit::Service, FinishExit::Quit]
            .into_iter()
            .enumerate()
        {
            let mut flow = FinishFlow {
                page: FinishPage::Options,
                ..Default::default()
            };
            flow.input(FinishControls {
                direction: -1,
                ..Default::default()
            });
            assert_eq!(flow.selection, 2);
            flow.input(FinishControls {
                direction: 1,
                ..Default::default()
            });
            assert_eq!(flow.selection, 0);
            for _ in 0..index {
                flow.input(FinishControls {
                    direction: 1,
                    ..Default::default()
                });
            }
            flow.input(FinishControls {
                confirm: true,
                ..Default::default()
            });
            assert_eq!(flow.exit, Some((expected, 0.0)));
            for (portrait, left_edge) in [(false, 0.0), (false, 106.0), (true, 0.0)] {
                let point = finish_option_rect(index, portrait, left_edge).center();
                let option = (0..3)
                    .find(|&i| finish_option_rect(i, portrait, left_edge).contains(point));
                let mut flow = FinishFlow {
                    page: FinishPage::Options,
                    ..Default::default()
                };
                flow.input(FinishControls {
                    click: true,
                    option,
                    ..Default::default()
                });
                assert_eq!(flow.exit, Some((expected, 0.0)));
            }
        }
    }

    #[test]
    fn a_second_at_launch_rpm_starts_a_countdown_that_survives_lifting() {
        let mut clock = RaceClock::default();
        let step = 1.0 / 120.0;
        assert_eq!(clock.tick(30.0), None);
        for _ in 0..119 {
            assert!(!clock.stage(true, step));
        }
        assert_eq!(clock.countdown, None);
        assert_eq!(clock.elapsed, 0.0);

        assert!(!clock.stage(false, step));
        for _ in 0..119 {
            assert!(!clock.stage(true, step));
        }
        assert_eq!(clock.countdown, None);
        assert!(clock.stage(true, step));
        assert_eq!(clock.countdown, Some(3.0));
        assert!(!clock.stage(false, step));
        assert_eq!(clock.tick(1.0), Some(1));
        assert_eq!(clock.tick(1.0), Some(2));
        assert_eq!(clock.elapsed, 0.0);
        assert_eq!(clock.tick(1.25), Some(3));
        assert_eq!(clock.countdown, Some(0.0));
        assert!(!clock.stage(true, step));
        assert_eq!(clock.tick(0.25), None);
        assert_eq!(clock.elapsed, 0.5);
    }

    #[test]
    fn ai_classification_sorts_competitors_and_scales_with_difficulty() {
        let novice = generate_stage_classification(
            crate::drive::Stage::FINLAND,
            0,
            "Player",
            "Peugeot 206 WRC",
            180.0,
        );
        let expert = generate_stage_classification(
            crate::drive::Stage::FINLAND,
            2,
            "Player",
            "Peugeot 206 WRC",
            180.0,
        );
        assert_eq!(novice.len(), 8);
        assert!(novice.windows(2).all(|w| w[0].time <= w[1].time));
        assert_eq!(novice.iter().filter(|e| e.is_player).count(), 1);
        let novice_ai_avg: f32 = novice
            .iter()
            .filter(|e| !e.is_player)
            .map(|e| e.time)
            .sum::<f32>()
            / 7.0;
        let expert_ai_avg: f32 = expert
            .iter()
            .filter(|e| !e.is_player)
            .map(|e| e.time)
            .sum::<f32>()
            / 7.0;
        assert!(novice_ai_avg > expert_ai_avg);
    }

    #[test]
    fn slow_player_finishes_last_even_in_novice() {
        let standings = generate_stage_classification(
            crate::drive::Stage::FINLAND,
            0,
            "Player",
            "Peugeot 206 WRC",
            600.0,
        );
        assert_eq!(standings.len(), 8);
        assert!(standings.last().unwrap().is_player);
    }

    #[test]
    fn fast_player_finishes_first_even_in_expert() {
        let standings = generate_stage_classification(
            crate::drive::Stage::FINLAND,
            2,
            "Player",
            "Peugeot 206 WRC",
            60.0,
        );
        assert_eq!(standings.len(), 8);
        assert!(standings.first().unwrap().is_player);
    }

    #[test]
    fn ai_times_are_independent_of_player_time() {
        let slow = generate_stage_classification(
            crate::drive::Stage::FRANCE,
            1,
            "Player",
            "Peugeot 206 WRC",
            400.0,
        );
        let fast = generate_stage_classification(
            crate::drive::Stage::FRANCE,
            1,
            "Player",
            "Peugeot 206 WRC",
            90.0,
        );
        let slow_ai: Vec<(&str, f32)> = slow
            .iter()
            .filter(|e| !e.is_player)
            .map(|e| (e.driver.as_str(), e.time))
            .collect();
        let fast_ai: Vec<(&str, f32)> = fast
            .iter()
            .filter(|e| !e.is_player)
            .map(|e| (e.driver.as_str(), e.time))
            .collect();
        assert_eq!(slow_ai, fast_ai);
        assert!(slow_ai.iter().all(|(_, t)| t.is_finite() && *t > 0.0));
    }

    #[test]
    fn rally_classification_awards_full_wrc_points_including_ai() {
        let stages = vec![
            (crate::drive::Stage::FINLAND, 200.0),
            (crate::drive::Stage::new(crate::drive::RallyCountry::Finland, 2), 195.0),
        ];
        let classification =
            generate_rally_classification(&stages, 1, "Player", "Peugeot 206 WRC");
        assert_eq!(classification.len(), 8);
        assert!(classification.windows(2).all(|w| w[0].time <= w[1].time));
        let mut champ = super::super::menu::ChampionshipSave::new(
            super::super::menu::Selection::default(),
            crate::drive::CarSetup::default(),
            "Player",
            "Peugeot 206 WRC",
        );
        let entries: Vec<(String, String, bool)> = classification
            .into_iter()
            .map(|c| (c.driver, c.car, c.is_player))
            .collect();
        champ.award_rally_points(&entries);
        let awarded: Vec<u32> = champ
            .standings
            .iter()
            .map(|s| s.points)
            .filter(|&p| p > 0)
            .collect();
        assert_eq!(awarded, vec![10, 6, 4, 3, 2, 1]);
        assert!(champ.standings.iter().filter(|s| !s.is_player && s.points > 0).count() >= 5);
    }

    #[test]
    fn split_delta_computes_signed_gap_against_cumulative_reference() {
        let best_sections = [25.0, 30.0, 28.0];
        assert!((split_delta_seconds(&best_sections, 0, 24.25).unwrap() - (-0.75)).abs() < 1e-4);
        assert!((split_delta_seconds(&best_sections, 1, 56.5).unwrap() - 1.5).abs() < 1e-4);
        assert_eq!(split_delta_seconds(&best_sections, 3, 90.0), None);
        assert_eq!(split_delta_seconds(&[], 0, 25.0), None);
    }
}
