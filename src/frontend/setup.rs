use std::path::Path;

use macroquad::prelude::*;

use super::{
    assets::{Assets, Font, Strings},
    menu::Action,
    service,
    view::{Canvas, Frame, View},
};
use crate::{
    Result,
    drive::{Adjustment, CarSetup, SetupCar, Stage},
};

const TRACK: Color = color_u8!(199, 199, 212, 255);
const ROW_HEIGHT: f32 = 34.0;
const SDK_TABS: [usize; 3] = [0x47, 0x3c, 0x88];
const MINUTES: [u32; 7] = [2, 5, 8, 7, 4, 4, 5];
const ENDS: [(usize, usize); 6] = [
    (0xc9, 0xca),
    (0xcb, 0xcc),
    (0xce, 0xcd),
    (0xce, 0xcd),
    (0xcf, 0xd0),
    (0xd2, 0xd1),
];

struct Layout {
    preview: Rect,
    settings: Rect,
    editor: Rect,
}

impl Layout {
    fn current() -> Self {
        if Canvas::portrait() {
            Self {
                preview: Rect::new(24.0, 72.0, 384.0, 190.0),
                editor: Rect::new(24.0, 273.0, 384.0, 150.0),
                settings: Rect::new(24.0, 434.0, 384.0, 276.0),
            }
        } else {
            Self {
                preview: Rect::new(24.0, 78.0, 346.0, 220.0),
                editor: Rect::new(24.0, 310.0, 346.0, 150.0),
                settings: Rect::new(384.0, 78.0, 232.0, 382.0),
            }
        }
    }

    fn row(&self, index: usize) -> Rect {
        let y = if Canvas::portrait() { 32.0 } else { 112.0 };
        Rect::new(
            self.settings.x + 8.0,
            self.settings.y + y + index as f32 * ROW_HEIGHT,
            self.settings.w - 16.0,
            ROW_HEIGHT - 2.0,
        )
    }

    fn slider(&self) -> Rect {
        Rect::new(
            self.editor.x + 18.0,
            self.editor.y + 75.0,
            self.editor.w - 36.0,
            32.0,
        )
    }

    fn sdk_tabs(&self) -> impl Iterator<Item = (usize, Rect)> {
        let available = self.settings.right() - 24.0;
        let width = (available / 3.0).min(143.0);
        SDK_TABS.into_iter().enumerate().map(move |(index, id)| {
            (
                id,
                Rect::new(24.0 + index as f32 * width, 22.0, width - 3.0, 36.0),
            )
        })
    }
}

pub enum Hit {
    Row(usize),
    Slider(f32),
    Tab(Action),
}

pub struct SetupView {
    digits: Font,
    illustrations: Vec<Texture2D>,
    arrow: Texture2D,
    checkbox: Texture2D,
    tick: Texture2D,
    car: SetupCar,
    entry: CarSetup,
    angle: Vec2,
    start: Vec2,
    selected: usize,
    transition_at: f32,
}

impl SetupView {
    pub fn load(
        assets: &mut Assets,
        game: &Path,
        id: Option<&str>,
        stage: Stage,
        saved: Option<CarSetup>,
    ) -> Result<Self> {
        let mut car = SetupCar::load(game, id)?;
        if id.is_none() {
            car.default_setup = stage.default_206_setup();
        }
        Ok(Self {
            digits: assets.font(service_pack(), "handel")?,
            illustrations: super::menu::PARTS
                .iter()
                .map(|name| assets.texture(service_pack(), &format!("{name}.tga")))
                .collect::<Result<Vec<_>>>()?,
            arrow: assets.texture(service_pack(), "ar_640d.tga")?,
            checkbox: assets.texture(service_pack(), "box.tga")?,
            tick: assets.texture(service_pack(), "tick.tga")?,
            entry: saved.unwrap_or(car.default_setup),
            car,
            angle: vec2(22.0, 14.0),
            start: vec2(22.0, 14.0),
            selected: 0,
            transition_at: 0.0,
        })
    }

    pub fn default_setup(&self) -> CarSetup {
        self.car.default_setup
    }

    pub fn adjustable_power_split(&self) -> bool {
        self.car.adjustable_power_split
    }

    pub fn hit(&self, point: Vec2, rows: usize, sdk: bool) -> Option<Hit> {
        let layout = Layout::current();
        if !Canvas::portrait() {
            if sdk && point.y >= 28.0 && point.y <= 52.0 {
                if point.x >= 70.0 && point.x < 115.0 {
                    return Some(Hit::Tab(Action::Drive));
                }
                if point.x >= 115.0 && point.x < 150.0 {
                    return Some(Hit::Tab(Action::Back));
                }
            }
            for index in 0..rows {
                if Rect::new(450.0, 242.0 + index as f32 * 24.0, 162.0, 24.0).contains(point) {
                    return Some(Hit::Row(index));
                }
            }
            let slider = Rect::new(28.0, 351.0, 326.0, 14.0);
            return slider
                .contains(point)
                .then_some(Hit::Slider((point.x - slider.x) / slider.w));
        }
        if let Some(row) = (0..rows).find(|&row| layout.row(row).contains(point)) {
            return Some(Hit::Row(row));
        }
        let slider = layout.slider();
        if slider.contains(point) {
            return Some(Hit::Slider((point.x - slider.x) / slider.w));
        }
        if sdk {
            for (id, rect) in layout.sdk_tabs() {
                if rect.contains(point) {
                    return match id {
                        0x3c => Some(Hit::Tab(Action::Drive)),
                        0x88 => Some(Hit::Tab(Action::Back)),
                        _ => None,
                    };
                }
            }
        }
        None
    }

    pub fn draw(
        &mut self,
        view: &View,
        frame: &Frame<'_>,
        setup: CarSetup,
        draft: Option<CarSetup>,
        sdk: bool,
    ) {
        if !Canvas::portrait() {
            self.draw_pc(view, frame, setup, draft, sdk, false);
            return;
        }
        clear_background(service::BACKGROUND);
        let c = Canvas::responsive();
        let layout = Layout::current();
        let portrait = Canvas::portrait();
        let text = &frame.text.service;
        let selected = frame.selection;
        let stock = self.default_setup();
        let running = draft.unwrap_or(setup);
        let Some(Action::ChangeSetup(item)) = frame.rows[selected].action else {
            unreachable!("setup row");
        };
        let i = item.index();

        if sdk {
            for (id, rect) in layout.sdk_tabs() {
                let active = id == 0x47;
                c.rect(
                    rect,
                    if active {
                        service::ILLUSTRATION
                    } else {
                        service::PANEL
                    },
                );
                if active {
                    c.rect(Rect::new(rect.x, rect.bottom() - 2.0, rect.w, 2.0), WHITE);
                }
                c.centered(
                    &view.service_regular,
                    &text[id],
                    rect.center().x,
                    rect.y + 11.0,
                    text_scale(&view.service_regular, &text[id], rect.w - 10.0, 0.79),
                    service::TEXT,
                );
            }
        } else {
            service::draw_tabs(view, &c, frame);
        }

        c.rect(layout.preview, service::PANEL);
        let model = Rect::new(
            layout.preview.x,
            layout.preview.y + 36.0,
            layout.preview.w,
            layout.preview.h - 46.0,
        );
        self.preview(&c, model, i, frame.time, running);
        let name = self
            .car
            .sdk_description
            .as_ref()
            .map_or(text[0x5c].as_str(), |car| &car.0);
        c.text(
            &view.service_regular,
            name,
            layout.preview.x + 16.0,
            layout.preview.y + 14.0,
            text_scale(&view.service_regular, name, layout.preview.w - 32.0, 0.85),
            service::TEXT,
        );

        let mut used = 0;
        c.rect(layout.settings, service::PANEL);
        for (index, row) in frame.rows.iter().enumerate() {
            let Some(Action::ChangeSetup(item)) = row.action else {
                continue;
            };
            let rect = layout.row(index);
            let active = index == selected;
            let changed = setup.position_from(item, stock) != self.entry.position_from(item, stock);
            if changed {
                used += MINUTES[item.index()];
            }
            if active {
                c.rect(rect, service::ILLUSTRATION);
                c.rect(Rect::new(rect.x, rect.y, 3.0, rect.h), service::TEXT);
            } else {
                c.rect(
                    Rect::new(rect.x + 8.0, rect.bottom(), rect.w - 16.0, 1.0),
                    TRACK,
                );
            }
            c.text(
                &view.service_regular,
                &row.label,
                rect.x + 12.0,
                rect.y + 8.0,
                text_scale(&view.service_regular, &row.label, rect.w * 0.58, 0.77),
                service::TEXT,
            );
            let value = setup_value(if active { running } else { setup }, item, frame.text);
            c.right(
                &view.service_small,
                &value,
                rect.right() - 13.0,
                rect.y + 8.0,
                text_scale(&view.service_small, &value, rect.w * 0.36 - 13.0, 0.91),
                service::TEXT,
            );
            if changed {
                c.rect(
                    Rect::new(rect.right() - 9.0, rect.center().y - 2.0, 4.0, 4.0),
                    service::TEXT,
                );
            }
        }
        let left = layout.settings.x + 17.0;
        let y = layout.settings.y + 11.0;
        let time = format!("{:02}:00", 60 - used);
        c.text(
            &view.service_small,
            &text[0x90],
            left,
            y,
            0.84,
            service::TEXT,
        );
        if portrait {
            c.right(
                &self.digits,
                &time,
                layout.settings.right() - 16.0,
                y - 2.0,
                0.50,
                service::TEXT,
            );
        } else {
            c.text(&self.digits, &time, left, y + 25.0, 0.62, service::TEXT);
            c.rect(
                Rect::new(left, y + 84.0, layout.settings.w - 34.0, 1.0),
                TRACK,
            );
        }

        c.rect(layout.editor, service::ILLUSTRATION);
        if draft.is_some() {
            c.rect(
                Rect::new(layout.editor.x, layout.editor.y, layout.editor.w, 3.0),
                WHITE,
            );
        }
        let label = &frame.rows[selected].label;
        let editor = layout.editor;
        let cost = format!("{:02}:00", MINUTES[i]);
        c.text(
            &view.service_regular,
            label,
            editor.x + 18.0,
            editor.y + 12.0,
            text_scale(&view.service_regular, label, editor.w - 110.0, 0.95),
            service::TEXT,
        );
        c.right(
            &self.digits,
            &cost,
            editor.right() - 18.0,
            editor.y + 11.0,
            0.34,
            service::TEXT,
        );
        c.text(
            &view.service_regular,
            &setup_value(running, item, frame.text),
            editor.x + 18.0,
            editor.y + 40.0,
            0.82,
            service::TEXT,
        );

        let slider = layout.slider();
        let track_y = slider.center().y;
        let last = item.last_position();
        let pos = running.position_from(item, stock);
        c.rect(
            Rect::new(slider.x - 6.0, track_y - 8.0, slider.w + 12.0, 16.0),
            TRACK,
        );
        for detent in 0..=last {
            let x = slider.x + slider.w * detent as f32 / last as f32;
            let (size, color) = if detent == pos {
                (12.0, service::TEXT)
            } else if draft.is_some() && detent == setup.position_from(item, stock) {
                (8.0, WHITE)
            } else {
                (4.0, service::TEXT)
            };
            c.rect(
                Rect::new(x - size / 2.0, track_y - size / 2.0, size, size),
                color,
            );
        }
        if i != 0 {
            let (left, right) = ENDS[i - 1];
            let width = slider.w * 0.48;
            let y = slider.bottom() + 3.0;
            c.text(
                &view.service_small,
                &text[left],
                slider.x,
                y,
                text_scale(&view.service_small, &text[left], width, 0.86),
                service::TEXT,
            );
            c.right(
                &view.service_small,
                &text[right],
                slider.right(),
                y,
                text_scale(&view.service_small, &text[right], width, 0.86),
                service::TEXT,
            );
        }
        let hints = if draft.is_some() {
            [
                "Enter to apply · Esc to cancel",
                "Entrée pour appliquer · Échap pour annuler",
                "Intro para aplicar · Esc para cancelar",
                "Invio per applicare · Esc per annullare",
                "Enter zum Anwenden · Esc zum Abbrechen",
            ]
        } else {
            [
                "Enter or select the scale to edit",
                "Entrée ou clic sur la réglette pour modifier",
                "Intro o clic en la escala para editar",
                "Invio o clic sulla scala per modificare",
                "Enter oder Skala wählen zum Ändern",
            ]
        };
        let hint = hints[frame.config.language];
        c.text(
            &view.service_small,
            hint,
            slider.x,
            editor.bottom() - 22.0,
            text_scale(&view.service_small, hint, slider.w, 0.75),
            service::TEXT,
        );
    }

    fn preview(&mut self, c: &Canvas, rect: Rect, index: usize, time: f32, setup: CarSetup) {
        const ANGLES: [Vec2; 7] = [
            vec2(22.0, 14.0),
            vec2(12.0, 39.0),
            vec2(10.0, 11.0),
            vec2(24.0, 30.0),
            vec2(-14.0, 18.0),
            vec2(-14.0, 18.0),
            vec2(-20.0, 22.0),
        ];
        if index != self.selected {
            self.selected = index;
            self.transition_at = time;
            self.start = self.angle;
        }
        let t = ((time - self.transition_at) / 0.25).clamp(0.0, 1.0);
        self.angle = self.start.lerp(ANGLES[index], t * t * (3.0 - 2.0 * t));
        let rotation = Quat::from_rotation_y((self.angle.x + 22.0).to_radians());
        let target = vec3(0.0, -0.20, 0.0);
        let elevation = self.angle.y.to_radians();
        let distance = (6.3_f32.hypot(1.2)) * elevation.cos();
        let camera = Camera3D {
            position: target + vec3(distance, 6.4 * elevation.sin(), 0.9),
            target,
            up: Vec3::Y,
            fovy: 29.0_f32.to_radians(),
            aspect: Some(rect.w / rect.h),
            viewport: Some(c.viewport(rect)),
            z_near: 0.5,
            z_far: 35.0,
            ..Default::default()
        };
        self.car.draw(
            &camera,
            rotation,
            setup.tires,
            setup.ride_height_mm() as f32 * 0.001,
        );
    }
}

fn text_scale(font: &Font, text: &str, width: f32, max: f32) -> f32 {
    (width / font.width(text).max(1.0)).min(max)
}

fn setup_value(setup: CarSetup, item: Adjustment, text: &Strings) -> String {
    match item {
        Adjustment::Tires => {
            let index = crate::drive::Tires::ALL
                .iter()
                .position(|&tires| tires == setup.tires)
                .unwrap();
            if index == 6 {
                text.service[0x40].clone()
            } else {
                format!(
                    "{} · {}",
                    text.service[0x3d + index / 2],
                    text.service[0x41 + index % 2]
                )
            }
        }
        Adjustment::Gearing => format!("{:.1} %", setup.final_drive_percent()),
        Adjustment::Suspension => format!("{:+} mm", setup.ride_height_mm()),
        Adjustment::PowerSplit => format!(
            "{} / {}",
            setup.front_power_percent(),
            100 - setup.front_power_percent()
        ),
        Adjustment::BrakeBias => format!(
            "{} / {}",
            setup.front_brake_percent(),
            100 - setup.front_brake_percent()
        ),
        Adjustment::BrakePower => format!("{} %", setup.brake_power_percent()),
        Adjustment::Steering => format!("{} %", setup.steering_rate_percent()),
    }
}

fn service_pack() -> &'static str {
    super::assets::SERVICE
}

impl SetupView {
    pub fn draw_repairs(&mut self, view: &View, frame: &Frame<'_>, setup: CarSetup) {
        if !Canvas::portrait() {
            self.draw_pc(view, frame, setup, None, false, true);
        }
    }

    fn draw_pc(
        &mut self,
        view: &View,
        frame: &Frame<'_>,
        setup: CarSetup,
        draft: Option<CarSetup>,
        sdk: bool,
        repairs: bool,
    ) {
        clear_background(service::BACKGROUND);
        let c = Canvas::service();
        if !sdk {
            service::draw_tabs(view, &c, frame);
        } else {
            for (id, x) in [(0x47, 28.0), (0x3c, 70.0), (0x88, 115.0)] {
                c.text(
                    &view.service_regular,
                    &frame.text.service[id],
                    x,
                    35.0,
                    0.5,
                    if id == 0x47 { WHITE } else { service::TEXT },
                );
            }
        }
        let text = &frame.text.service;
        let running = draft.unwrap_or(setup);
        let item = frame.rows[frame.selection].action.and_then(|a| {
            if let Action::ChangeSetup(i) = a {
                Some(i)
            } else {
                None
            }
        });
        let i = item.map_or(frame.selection, |item| item.index());
        // Orthographic views preserve the side/top silhouettes of the PC service.
        let rect = Rect::new(if repairs { 28.0 } else { 39.0 }, 85.0, 326.0, 145.0);
        let rotation = Quat::from_rotation_y(std::f32::consts::FRAC_PI_2);
        let camera = Camera3D {
            position: if repairs {
                vec3(0.0, 8.0, 0.001)
            } else {
                vec3(0.0, 0.05, 8.0)
            },
            target: vec3(0.0, 0.05, 0.0),
            up: if repairs { -Vec3::Z } else { Vec3::Y },
            projection: Projection::Orthographics,
            fovy: if repairs { 2.3 } else { 1.95 },
            aspect: Some(rect.w / rect.h),
            viewport: Some(c.viewport(rect)),
            z_near: 0.1,
            z_far: 30.0,
            ..Default::default()
        };
        self.car.draw(
            &camera,
            rotation,
            running.tires,
            running.ride_height_mm() as f32 * 0.001,
        );
        if repairs {
            let anchor = vec2(226.0, 154.0);
            c.line(anchor, vec2(anchor.x, 254.0), 0.3, WHITE);
            c.rect(Rect::new(anchor.x - 1.8, anchor.y - 2.4, 3.6, 4.8), WHITE);
        } else {
            for (x, y) in [
                (104.0, 208.0),
                (135.0, 195.0),
                (279.0, 195.0),
                (299.0, 208.0),
            ] {
                c.line(vec2(x, y), vec2(x, 245.0), 0.3, WHITE);
                c.rect(Rect::new(x - 1.8, y - 2.4, 3.6, 4.8), WHITE);
            }
            c.line(vec2(104.0, 245.0), vec2(299.0, 245.0), 0.3, WHITE);
            c.line(vec2(192.0, 245.0), vec2(192.0, 254.0), 0.3, WHITE);
        }
        let mut used = 0;
        if !repairs {
            for row in frame.rows {
                if let Some(Action::ChangeSetup(item)) = row.action {
                    if setup.position_from(item, self.default_setup())
                        != self.entry.position_from(item, self.default_setup())
                    {
                        used += MINUTES[item.index()];
                    }
                }
            }
        }
        c.text(
            &view.service_regular,
            &text[0x90],
            450.0,
            83.0,
            0.5,
            service::TEXT,
        );
        c.text(
            &view.service_small,
            &text[0x91].replace("%d", "60"),
            450.0,
            102.0,
            0.5,
            service::TEXT,
        );
        let time = format!("{:02}:00", 60 - used);
        c.text(&self.digits, &time, 450.0, 132.0, 0.5, WHITE);
        c.text(
            &view.service_regular,
            "(mins)",
            450.0 + c.text_width(&self.digits, &time, 0.5),
            135.0,
            0.5,
            WHITE,
        );
        if !repairs {
            let name = self
                .car
                .sdk_description
                .as_ref()
                .map_or(text[0x5c].as_str(), |car| &car.0);
            c.text(
                &view.service_regular,
                name,
                450.0,
                170.0,
                0.5,
                service::TEXT,
            );
            if self.car.sdk_description.is_none() {
                for n in 0..3 {
                    c.text(
                        &view.service_small,
                        &text[0x5d + n],
                        450.0,
                        187.0 + n as f32 * 14.0,
                        0.5,
                        service::TEXT,
                    );
                }
            }
        }
        for (index, row) in frame.rows.iter().enumerate() {
            let y = if repairs { 170.0 } else { 242.0 } + index as f32 * 24.0;
            let active = index == frame.selection;
            let tint = if active {
                service::selection_tint(frame.time)
            } else {
                service::TEXT
            };
            service::row_edges(
                &c,
                Rect::new(450.0, y, 162.0, 24.0),
                index,
                frame.selection,
                frame.time,
            );
            c.sprite(&self.arrow, Rect::new(450.0, y + 5.0, 11.0, 14.0), tint);
            c.text(
                &view.service_regular,
                &row.label,
                470.0,
                y + 7.0,
                text_scale(&view.service_regular, &row.label, 130.0, 0.5),
                tint,
            );
            if !repairs {
                c.sprite(
                    &self.checkbox,
                    Rect::new(596.0, y + 6.0, 10.67, 14.22),
                    tint,
                );
                if let Some(Action::ChangeSetup(item)) = row.action {
                    if setup.position_from(item, self.default_setup())
                        != self.entry.position_from(item, self.default_setup())
                    {
                        c.sprite(&self.tick, Rect::new(596.0, y + 6.0, 10.67, 14.22), tint);
                    }
                }
            }
        }
        c.rect(Rect::new(28.0, 254.0, 201.0, 93.0), service::ILLUSTRATION);
        c.rect(Rect::new(229.0, 297.0, 126.0, 50.0), service::PANEL);
        let art = if repairs {
            i + 1
        } else {
            [0, 1, 3, 4, 5, 5, 7][i]
        };
        c.sprite(
            &self.illustrations[art],
            Rect::new(45.0, 254.0, 201.0, 110.0),
            WHITE,
        );
        c.centered(
            &view.service_small,
            &text[if repairs { 0x134 } else { 0x135 }],
            292.0,
            284.0,
            0.5,
            service::TEXT,
        );
        let cost = if repairs {
            "16:00".to_owned()
        } else {
            format!("{:02}:00", MINUTES[i])
        };
        c.centered(&self.digits, &cost, 292.0, 318.0, 0.5, WHITE);
        let slider = Rect::new(28.0, 351.0, 326.0, 13.0);
        c.rect(slider, TRACK);
        if let Some(item) = item {
            let last = item.last_position();
            let pos = running.position_from(item, self.default_setup());
            let x = slider.x + slider.w * (pos as f32 + 0.5) / (last as f32 + 1.0);
            c.rect(Rect::new(x - 9.0, slider.y, 18.0, slider.h), service::TEXT);
            if i == 0 {
                for n in 0..7 {
                    c.centered(
                        &view.service_small,
                        &text[if n == 6 { 0x40 } else { 0x41 + n % 2 }],
                        28.0 + n as f32 * 326.0 / 6.0,
                        365.0,
                        0.5,
                        service::TEXT,
                    );
                }
                for n in 0..3 {
                    c.centered(
                        &view.service_small,
                        &text[0x3d + n],
                        62.0 + n as f32 * 103.0,
                        378.0,
                        0.5,
                        service::TEXT,
                    );
                }
            } else {
                let (left, right) = ENDS[i - 1];
                c.text(
                    &view.service_small,
                    &text[left],
                    28.0,
                    370.0,
                    0.5,
                    service::TEXT,
                );
                c.right(
                    &view.service_small,
                    &text[right],
                    354.0,
                    370.0,
                    0.5,
                    service::TEXT,
                );
                c.centered(
                    &view.service_small,
                    &setup_value(running, item, frame.text),
                    191.0,
                    370.0,
                    0.5,
                    service::TEXT,
                );
            }
        } else {
            const DAMAGE: [[u8; 3]; 21] = [
                [255, 255, 255],
                [165, 195, 110],
                [156, 190, 119],
                [147, 185, 129],
                [139, 179, 138],
                [130, 174, 148],
                [121, 169, 157],
                [113, 163, 167],
                [104, 158, 176],
                [95, 153, 186],
                [87, 148, 196],
                [97, 142, 192],
                [108, 137, 188],
                [118, 132, 185],
                [129, 127, 181],
                [140, 122, 178],
                [150, 117, 174],
                [161, 112, 170],
                [171, 107, 167],
                [182, 102, 163],
                [193, 97, 160],
            ];
            for (n, rgb) in DAMAGE.iter().enumerate() {
                c.rect(
                    Rect::new(28.0 + n as f32 * 326.0 / 21.0, 351.0, 326.0 / 21.0, 13.0),
                    Color::from_rgba(rgb[0], rgb[1], rgb[2], 255),
                );
            }
            c.rect(Rect::new(28.0, 351.0, 18.0, 13.0), WHITE);
            c.text(&view.service_regular, "0", 28.0, 370.0, 0.5, service::TEXT);
            c.right(
                &view.service_regular,
                "100",
                354.0,
                370.0,
                0.5,
                service::TEXT,
            );
            c.centered(
                &view.service_small,
                &text[0xf9],
                191.0,
                372.0,
                0.5,
                service::TEXT,
            );
        }
        let description = if repairs { 0x10 + i * 4 } else { 0xad + i * 4 };
        service::paragraph(
            view,
            &c,
            &text[description..description + 4],
            28.0,
            402.0,
            326.0,
        );
        if sdk {
            c.text(&view.service_small, "Esc", 28.0, 464.0, 0.5, service::TEXT);
        }
    }
}
