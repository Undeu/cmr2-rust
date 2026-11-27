use std::{collections::HashMap, path::Path};

use macroquad::prelude::*;
use rodio::Sink;

use super::{
    RaceResult,
    assets::{Assets, EUROPE, Font, HUD, Strings},
    codriver::Call,
    media::Media,
    menu::{Settings, race_time},
    view::{Canvas, INK, View},
};
use crate::gamepad::{Button, PadInput};
use crate::{Result, archive, decode};

pub enum RaceInput {
    Run,
    Pause,
    Restart,
    Return,
}

pub enum FinishInput {
    None,
    Continue,
    ToggleOverlay,
    Rewind,
}

const REPLAY_BUTTON: Rect = Rect::new(26.0, 412.0, 160.0, 40.0);
const CONTINUE_BUTTON: Rect = Rect::new(454.0, 412.0, 160.0, 40.0);

fn pause_canvas() -> Canvas {
    if Canvas::portrait() {
        Canvas::responsive().inset(-79.0, 72.0, 1.04)
    } else {
        Canvas::menu()
    }
}

fn finish_layout() -> (Canvas, Rect, Rect, f32) {
    if Canvas::portrait() {
        (
            Canvas::responsive(),
            Rect::new(26.0, 650.0, 184.0, 44.0),
            Rect::new(222.0, 650.0, 184.0, 44.0),
            214.0,
        )
    } else {
        (Canvas::menu(), REPLAY_BUTTON, CONTINUE_BUTTON, 422.0)
    }
}

pub struct RaceOverlay<'a> {
    text: &'a Strings,
    config: &'a Settings,
    media: &'a Media,
    view: &'a View,
    keys: [KeyCode; 10],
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
    miles: bool,
    effects: f32,
    copilot: f32,
    clock_state: RaceClock,
    pub manual: bool,
    pub weather_choice: Option<usize>,
    pub championship_finale: bool,
    shift: i32,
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

pub struct Telemetry {
    pub speed: f32,
    pub rpm: f32,
    pub gear: i8,
    pub progress: f32,
    pub splits: usize,
    pub last_split: Option<f32>,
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
            miles: config.miles,
            effects: config.effects as f32 / 10.0,
            copilot: config.copilot as f32 / 10.0,
            clock_state: RaceClock::default(),
            manual: false,
            weather_choice: None,
            championship_finale: false,
            shift: 0,
        })
    }

    pub fn keys(&self) -> [KeyCode; 10] {
        self.keys
    }

    pub fn effects(&self) -> f32 {
        self.effects
    }

    pub fn play_effect(&self, sample: &[u8]) -> Option<Sink> {
        self.media.play(sample.to_vec(), self.effects(), false)
    }

    pub fn view_distance(&self) -> f32 {
        [145.0, 210.0, 280.0][self.config.view]
    }

    pub fn rear_view(&self) -> bool {
        is_key_down(self.keys[7])
    }

    pub fn input(&mut self, pad: &PadInput) -> RaceInput {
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
        if is_key_pressed(self.keys[6])
            || is_key_pressed(KeyCode::Escape)
            || is_mouse_button_pressed(MouseButton::Right)
            || pad.pressed(Button::Start)
            || cancel
        {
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
                PauseMenu::Main => 6,
                PauseMenu::Graphics | PauseMenu::Sound => 3,
                PauseMenu::Controls => 1,
                _ => 2,
            };
            if next != 0 {
                self.pause = Some((page, (index as i32 + next).rem_euclid(count) as usize));
                self.effect();
            }
            let pos = pause_canvas().pointer();
            let click = is_mouse_button_pressed(MouseButton::Left)
                && (99.0..401.0).contains(&pos.x)
                && (190.0..190.0 + count as f32 * 36.0).contains(&pos.y);
            if click
                || is_key_pressed(KeyCode::Enter)
                || is_key_pressed(KeyCode::KpEnter)
                || pad.pressed(Button::South)
            {
                self.effect();
                let index = if click {
                    ((pos.y - 190.0) / 36.0) as usize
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
                    (PauseMenu::Main, 4) => self.pause = Some((PauseMenu::Restart, 0)),
                    (PauseMenu::Main, 5) => self.pause = Some((PauseMenu::Quit, 0)),
                    (PauseMenu::Graphics, 0) => self.dash = (self.dash + 1) % 3,
                    (PauseMenu::Graphics, 1) => self.miles = !self.miles,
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
        if is_key_pressed(self.keys[5]) || pad.pressed(Button::Back) {
            self.camera = (self.camera + 1) % 3;
        }
        if self.manual {
            self.shift = (self.shift
                + i32::from(is_key_pressed(self.keys[8]) || pad.pressed(Button::RightShoulder))
                - i32::from(is_key_pressed(self.keys[9]) || pad.pressed(Button::LeftShoulder)))
            .clamp(-1, 1);
        }
        if is_key_pressed(KeyCode::R) || pad.pressed(Button::North) {
            RaceInput::Restart
        } else {
            RaceInput::Run
        }
    }

    pub fn begin_replay(&mut self) {
        self.voice_sink = None;
        self.call_sink = None;
    }

    pub fn finish_input(&self, pad: &PadInput, fullscreen: bool) -> FinishInput {
        let (canvas, replay, next, _) = finish_layout();
        let pointer = canvas.pointer();
        let click = is_mouse_button_pressed(MouseButton::Left);
        let confirm = super::confirm() || pad.pressed(Button::South);
        let back = super::cancel() || pad.pressed(Button::East);
        if is_quit_requested() {
            FinishInput::Continue
        } else if is_key_pressed(KeyCode::Space)
            || pad.pressed(Button::West)
            || (!fullscreen && click && replay.contains(pointer))
            || (fullscreen && (confirm || back || click))
        {
            FinishInput::ToggleOverlay
        } else if confirm || back || (click && next.contains(pointer)) {
            FinishInput::Continue
        } else if is_key_pressed(KeyCode::R) || pad.pressed(Button::North) {
            FinishInput::Rewind
        } else {
            FinishInput::None
        }
    }

    pub fn draw_finish(&self, result: &RaceResult, fullscreen: bool) {
        if fullscreen {
            return;
        }
        let (canvas, replay_button, continue_button, panel_x) = finish_layout();
        let c = canvas.inset(panel_x - 422.0, 0.0, 1.0);
        let language = self.config.language;
        let panel = color_u8!(15, 31, 37, 226);
        let accent = color_u8!(236, 197, 119, 255);
        let splits = &result.splits[..result.splits.len().saturating_sub(1)];
        let splits = &splits[splits.len().saturating_sub(8)..];
        let best_y = 117.0 + splits.len() as f32 * 21.0;
        c.rect(Rect::new(422.0, 28.0, 192.0, best_y - 28.0 + 31.0), panel);
        c.rect(Rect::new(422.0, 28.0, 192.0, 2.0), accent);
        c.text(
            &self.view.regular,
            &self.text.race[0x48],
            436.0,
            43.0,
            0.84,
            INK,
        );
        c.text(
            &self.clock,
            &race_time(result.time),
            436.0,
            69.0,
            0.61,
            WHITE,
        );
        for (i, split) in splits.iter().enumerate() {
            let y = 110.0 + i as f32 * 21.0;
            let number = result.splits.len() - splits.len() + i;
            c.text(
                &self.view.small,
                &format!("{number:02}"),
                436.0,
                y,
                0.86,
                INK,
            );
            c.right(&self.clock, &race_time(*split), 599.0, y, 0.30, WHITE);
        }
        let best = self.best.map_or(result.time, |best| best.min(result.time));
        c.text(
            &self.view.small,
            &self.text.race[0x30],
            436.0,
            best_y,
            0.79,
            INK,
        );
        c.right(&self.clock, &race_time(best), 599.0, best_y, 0.30, accent);
        let replay = ["Replay", "Replay", "Repetición", "Replay", "Wiederholung"][language];
        let next = ["Continue", "Continuer", "Continuar", "Continua", "Weiter"][language];
        for (rect, label) in [(replay_button, replay), (continue_button, next)] {
            canvas.rect(rect, panel);
            let tint = if rect.contains(canvas.pointer()) {
                accent
            } else {
                WHITE
            };
            canvas.centered(
                &self.view.regular,
                label,
                rect.center().x,
                rect.y + 13.0,
                0.86,
                tint,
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
                self.media.append(sink, samples);
            } else {
                self.call_sink = self.media.sequence(samples, volume);
            }
        }
        if call.sprite.is_some() {
            self.current_call = Some((call, self.elapsed()));
        }
    }

    pub fn stage_start(&mut self, holding_launch_rpm: bool, step: f32) {
        if self.clock_state.stage(holding_launch_rpm, step) {
            self.voice_sink = self.media.play(self.voice[0].clone(), self.copilot, false);
        }
    }

    pub fn countdown(&self) -> Option<f32> {
        self.clock_state.countdown
    }

    pub fn elapsed(&self) -> f32 {
        self.clock_state.elapsed
    }

    pub fn tick(&mut self, delta: f32) {
        if let Some(cue) = self.clock_state.tick(delta) {
            self.voice_sink = self
                .media
                .play(self.voice[cue].clone(), self.copilot, false);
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
        let (title, labels, values) = match page {
            PauseMenu::Main => (
                format!("{} {}", game[0x17], game[0x18]),
                vec![
                    &game[0x13],
                    &game[0x09],
                    &game[0x0b],
                    &game[0x0d],
                    &game[0x0f],
                    &game[0x11],
                ],
                Vec::new(),
            ),
            PauseMenu::Graphics => (
                game[0x09].clone(),
                vec![&menu[0x151], &game[0x39], &game[0x63]],
                vec![
                    menu[0x152 + self.dash].clone(),
                    game[0x9e + usize::from(self.miles)].clone(),
                ],
            ),
            PauseMenu::Sound => (
                game[0x0b].clone(),
                vec![&game[0x1a], &game[0x1b], &game[0x63]],
                vec![
                    format!("{:.0} %", self.effects * 100.0),
                    format!("{:.0} %", self.copilot * 100.0),
                ],
            ),
            PauseMenu::Controls => (game[0x0d].clone(), vec![&game[0x63]], Vec::new()),
            PauseMenu::Quit => (game[0x76].clone(), vec![&menu[4], &menu[5]], Vec::new()),
            PauseMenu::Restart => (menu[0x89].clone(), vec![&menu[4], &menu[5]], Vec::new()),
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
        for (i, label) in labels.iter().enumerate() {
            let top = 190.0 + i as f32 * 36.0;
            let tint = if i == row { WHITE } else { INK };
            c.text(&self.view.regular, label, 122.0, top + 10.0, 0.69, tint);
            if let Some(value) = values.get(i) {
                c.right(&self.view.regular, value, 391.0, top + 10.0, 0.61, tint);
            }
            c.rect(Rect::new(99.0, top + 35.0, 302.0, 0.8), tint);
        }
        let help = match page {
            PauseMenu::Main => &game[[0x14, 0x0a, 0x0c, 0x0e, 0x10, 0x12][row]],
            _ => &menu[0xf9],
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
    use super::RaceClock;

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
}
