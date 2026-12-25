use std::path::Path;

use crate::gfx::{
    Camera3D, Color, Projection, Quat, Rect, Texture2D, Vec2, Vec3, WHITE, clear_background,
    color_u8, get_frame_time, vec2, vec3,
};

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

/// Unified parametric layout shared between PC (landscape/ultrawide) and portrait modes,
/// guaranteeing exact parity between rendering and click hit-testing.
struct SetupLayout {
    preview: Rect,
    settings: Rect,
    editor: Rect,
    slider: Rect,
    rows_origin: Vec2,
    row_width: f32,
    row_height: f32,
    sdk_tabs: [(usize, Rect); 3],
    left: f32,
    right_col: f32,
    col_w: f32,
    left_w: f32,
}

impl SetupLayout {
    fn compute(c: &Canvas, portrait: bool) -> Self {
        if portrait {
            let preview = Rect::new(24.0, 72.0, 384.0, 190.0);
            let editor = Rect::new(24.0, 273.0, 384.0, 150.0);
            let settings = Rect::new(24.0, 434.0, 384.0, 276.0);
            let slider = Rect::new(editor.x + 18.0, editor.y + 75.0, editor.w - 36.0, 32.0);
            let available = settings.right() - 24.0;
            let tab_w = (available / 3.0).min(143.0);
            let sdk_tabs = std::array::from_fn(|index| {
                (
                    SDK_TABS[index],
                    Rect::new(24.0 + index as f32 * tab_w, 22.0, tab_w - 3.0, 36.0),
                )
            });
            Self {
                preview,
                settings,
                editor,
                slider,
                rows_origin: vec2(settings.x + 8.0, settings.y + 32.0),
                row_width: settings.w - 16.0,
                row_height: ROW_HEIGHT,
                sdk_tabs,
                left: 24.0,
                right_col: settings.x,
                col_w: settings.w,
                left_w: preview.w,
            }
        } else {
            let left = c.left_edge();
            let col_w = ((c.right_edge() - left) * 0.285).clamp(178.0, 218.0);
            let right_col = c.right_edge() - col_w;
            let left_w = (right_col - left - 68.0).clamp(326.0, 440.0);
            let preview = Rect::new(left, 78.0, left_w, 220.0);
            let editor = Rect::new(left, 310.0, left_w, 150.0);
            let settings = Rect::new(right_col, 78.0, col_w, 382.0);
            let slider = Rect::new(left, 351.0, left_w, 16.0);
            let sdk_tabs = [
                (SDK_TABS[0], Rect::new(left, 28.0, 42.0, 24.0)),
                (SDK_TABS[1], Rect::new(left + 42.0, 28.0, 45.0, 24.0)),
                (SDK_TABS[2], Rect::new(left + 87.0, 28.0, 35.0, 24.0)),
            ];
            Self {
                preview,
                settings,
                editor,
                slider,
                rows_origin: vec2(right_col, 242.0),
                row_width: col_w,
                row_height: 24.0,
                sdk_tabs,
                left,
                right_col,
                col_w,
                left_w,
            }
        }
    }

    fn row(&self, index: usize) -> Rect {
        Rect::new(
            self.rows_origin.x,
            self.rows_origin.y + index as f32 * self.row_height,
            self.row_width,
            self.row_height - 2.0,
        )
    }

    fn slider(&self) -> Rect {
        self.slider
    }

    fn sdk_tabs(&self) -> impl Iterator<Item = (usize, Rect)> + '_ {
        self.sdk_tabs.iter().copied()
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
    cross: Texture2D,
    danger: [Texture2D; 3],
    car: SetupCar,
    entry: CarSetup,
    angle: Vec2,
    start: Vec2,
    selected: usize,
    transition_at: f32,
    cam_from: Quat,
    cam_to: Quat,
    cam_t: f32,
    last_view_key: (bool, usize),
    desc_t: f32,
}

impl SetupView {
    pub fn load(
        assets: &mut Assets,
        game: &Path,
        id: Option<&str>,
        stage: Stage,
        saved: Option<CarSetup>,
    ) -> Result<Self> {
        let car = SetupCar::load(game, id, stage)?;
        Ok(Self {
            digits: assets.font(service_pack(), "handel")?,
            illustrations: super::menu::PARTS
                .iter()
                .map(|name| assets.texture(service_pack(), &format!("{name}.tga")))
                .collect::<Result<Vec<_>>>()?,
            arrow: assets.texture(service_pack(), "ar_640d.tga")?,
            checkbox: assets.texture(service_pack(), "box.tga")?,
            tick: assets.texture(service_pack(), "tick.tga")?,
            cross: assets.texture(service_pack(), "cross.tga")?,
            danger: [
                assets.texture(service_pack(), "danyel.tga")?,
                assets.texture(service_pack(), "danora.tga")?,
                assets.texture(service_pack(), "danred.tga")?,
            ],
            entry: saved.unwrap_or(car.default_setup),
            car,
            angle: vec2(22.0, 14.0),
            start: vec2(22.0, 14.0),
            selected: 0,
            transition_at: 0.0,
            cam_from: Quat::from_rotation_y(std::f32::consts::FRAC_PI_2),
            cam_to: Quat::from_rotation_y(std::f32::consts::FRAC_PI_2),
            cam_t: 1.0,
            last_view_key: (false, 0),
            desc_t: 1.0,
        })
    }

    pub fn default_setup(&self) -> CarSetup {
        self.car.default_setup
    }

    pub fn adjustable_power_split(&self) -> bool {
        self.car.adjustable_power_split
    }

    pub fn setup_used_minutes(&self, setup: CarSetup) -> u32 {
        let stock = self.default_setup();
        Adjustment::ALL
            .into_iter()
            .filter(|&item| {
                (item != Adjustment::PowerSplit || self.adjustable_power_split())
                    && setup.position_from(item, stock) != self.entry.position_from(item, stock)
            })
            .map(|item| MINUTES[item.index()])
            .sum()
    }

    fn pc_metrics(c: &Canvas) -> (f32, f32, f32, f32) {
        let layout = SetupLayout::compute(c, false);
        (layout.left, layout.right_col, layout.col_w, layout.left_w)
    }

    pub fn hit(&self, point: Vec2, rows: usize, sdk: bool) -> Option<Hit> {
        let portrait = Canvas::portrait();
        let c = if portrait {
            Canvas::responsive()
        } else {
            Canvas::service()
        };
        let layout = SetupLayout::compute(&c, portrait);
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
        if let Some(row) = (0..rows).find(|&row| layout.row(row).contains(point)) {
            return Some(Hit::Row(row));
        }
        let slider = layout.slider();
        slider
            .contains(point)
            .then_some(Hit::Slider((point.x - slider.x) / slider.w))
    }

    pub fn draw(
        &mut self,
        view: &View,
        frame: &Frame<'_>,
        setup: CarSetup,
        draft: Option<CarSetup>,
        sdk: bool,
        car_state: &crate::drive::PersistentCarState,
        repairs_selected: &[bool; crate::drive::damage::PART_COUNT],
    ) {
        if !Canvas::portrait() {
            self.draw_pc(view, frame, setup, draft, sdk, false, car_state, repairs_selected);
            return;
        }
        clear_background(service::BACKGROUND);
        let c = Canvas::responsive();
        let portrait = Canvas::portrait();
        let layout = SetupLayout::compute(&c, portrait);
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
            None,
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
                .expect("setup wheel projection must have at least one sample");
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
        Adjustment::Steering => format!("{:.0} ms", 1000.0 * setup.steering_response_seconds()),
    }
}

fn service_pack() -> &'static str {
    super::assets::SERVICE
}

impl SetupView {
    pub fn draw_repairs(
        &mut self,
        view: &View,
        frame: &Frame<'_>,
        setup: CarSetup,
        car_state: &crate::drive::PersistentCarState,
        repairs_selected: &[bool; crate::drive::damage::PART_COUNT],
    ) {
        if !Canvas::portrait() {
            self.draw_pc(view, frame, setup, None, false, true, car_state, repairs_selected);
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
        car_state: &crate::drive::PersistentCarState,
        repairs_selected: &[bool; crate::drive::damage::PART_COUNT],
    ) {
        let damage = &car_state.damage;
        clear_background(service::BACKGROUND);
        let c = Canvas::service();
        let (left, right_col, col_w, left_w) = Self::pc_metrics(&c);
        if !sdk {
            service::draw_tabs(view, &c, frame);
        } else {
            for (id, x) in [(0x47, left), (0x3c, left + 42.0), (0x88, left + 87.0)] {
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
        let selected_part_idx = (i + 1).min(crate::drive::damage::PART_COUNT - 1);
        let selected_part = crate::drive::damage::PartId::ALL[selected_part_idx];
        // Smooth 0.30s 3D car rotation matching the 5 exact PC angles (side, top, underneath, front-3/4, front).
        let target_rot = if repairs {
            match selected_part {
                crate::drive::damage::PartId::Gear | crate::drive::damage::PartId::Body => {
                    Quat::from_rotation_x(std::f32::consts::FRAC_PI_2)
                        * Quat::from_rotation_y(std::f32::consts::FRAC_PI_2)
                }
                crate::drive::damage::PartId::Exhaust
                | crate::drive::damage::PartId::Drive
                | crate::drive::damage::PartId::Axles
                | crate::drive::damage::PartId::Differ => {
                    Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2)
                        * Quat::from_rotation_y(std::f32::consts::FRAC_PI_2)
                }
                crate::drive::damage::PartId::Steer => {
                    Quat::from_rotation_y(std::f32::consts::FRAC_PI_2 - 0.55)
                        * Quat::from_rotation_x(0.14)
                }
                crate::drive::damage::PartId::Elec => {
                    Quat::from_rotation_y(0.0) * Quat::from_rotation_x(0.18)
                }
                _ => Quat::from_rotation_y(std::f32::consts::FRAC_PI_2),
            }
        } else {
            match i {
                1 => {
                    Quat::from_rotation_x(std::f32::consts::FRAC_PI_2)
                        * Quat::from_rotation_y(std::f32::consts::FRAC_PI_2)
                }
                3 => {
                    Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2)
                        * Quat::from_rotation_y(std::f32::consts::FRAC_PI_2)
                }
                6 => {
                    Quat::from_rotation_y(std::f32::consts::FRAC_PI_2 - 0.55)
                        * Quat::from_rotation_x(0.14)
                }
                _ => Quat::from_rotation_y(std::f32::consts::FRAC_PI_2),
            }
        };
        let view_key = (repairs, i);
        if self.last_view_key != view_key {
            if frame.time == 0.0 && frame.age >= 0.35 {
                self.cam_from = target_rot;
                self.cam_to = target_rot;
                self.cam_t = 1.0;
                self.desc_t = 1.0;
            } else {
                let ease = 1.0 - (1.0 - self.cam_t).powi(3);
                self.cam_from = self.cam_from.slerp(self.cam_to, ease);
                self.cam_to = target_rot;
                self.cam_t = 0.0;
                self.desc_t = 0.0;
            }
            self.last_view_key = view_key;
        }
        let dt = get_frame_time().min(0.05);
        self.cam_t = (self.cam_t + dt / 0.30).min(1.0);
        self.desc_t = (self.desc_t + dt / 0.35).min(1.0);
        let ease = 1.0 - (1.0 - self.cam_t).powi(3);
        let rotation = self.cam_from.slerp(self.cam_to, ease);
        let rect = Rect::new(left, 85.0, left_w, 145.0);
        let camera = Camera3D {
            position: vec3(0.0, 0.05, 8.0),
            target: vec3(0.0, 0.05, 0.0),
            up: Vec3::Y,
            projection: Projection::Orthographics,
            fovy: 2.05,
            aspect: Some(rect.w / rect.h),
            viewport: Some(c.viewport(rect)),
            z_near: 0.1,
            z_far: 30.0,
            ..Default::default()
        };
        let ride_height = running.ride_height_mm() as f32 * 0.001;
        let preview_damage = (!repairs_selected[crate::drive::damage::PartId::Body.index()])
            .then_some(car_state);
        self.car.draw(
            &camera,
            rotation,
            running.tires,
            ride_height,
            preview_damage,
        );
        // True 3D-projected white pointer lines anchored directly to real car geometry.
        let illus_w = (left_w * 0.616).round();
        let cost_w = left_w - illus_w;
        if self.cam_t > 0.85 {
            let anchors_3d = if repairs {
                self.car.repair_anchor_points(selected_part)
            } else {
                self.car.setup_anchor_points(i)
            };
            let proj = camera.matrix();
            let mut projected: Vec<(f32, f32)> = anchors_3d
                .into_iter()
                .map(|(local_p, on_body)| {
                    let offset = if on_body { Vec3::Y * ride_height } else { Vec3::ZERO };
                    let world_p = rotation * (local_p + offset);
                    let ndc = proj.project_point3(world_p);
                    let sx = rect.x + (ndc.x * 0.5 + 0.5) * rect.w;
                    let sy = rect.y + (0.5 - ndc.y * 0.5) * rect.h;
                    (sx, sy)
                })
                .collect();
            projected.sort_by(|a, b| a.0.total_cmp(&b.0));
            let stem_min = left + 8.0;
            let stem_max = left + illus_w - 8.0;
            if projected.len() == 1 {
                let (ax, ay) = projected[0];
                if ax >= stem_min && ax <= stem_max {
                    c.line(vec2(ax, ay), vec2(ax, 254.0), 0.35, WHITE);
                } else {
                    let target_x = ax.clamp(stem_min, stem_max);
                    c.line(vec2(ax, ay), vec2(ax, 244.0), 0.35, WHITE);
                    c.line(vec2(ax, 244.0), vec2(target_x, 244.0), 0.35, WHITE);
                    c.line(vec2(target_x, 244.0), vec2(target_x, 254.0), 0.35, WHITE);
                }
                c.rect(Rect::new(ax - 1.6, ay - 1.6, 3.2, 3.2), WHITE);
            } else if projected.len() > 1 {
                let min_x = projected.first().expect("projected slice is non-empty").0;
                let max_x = projected.last().expect("projected slice is non-empty").0;
                for &(ax, ay) in &projected {
                    c.line(vec2(ax, ay), vec2(ax, 244.0), 0.35, WHITE);
                    c.rect(Rect::new(ax - 1.6, ay - 1.6, 3.2, 3.2), WHITE);
                }
                c.line(vec2(min_x, 244.0), vec2(max_x, 244.0), 0.35, WHITE);
                let mid = (min_x + max_x) * 0.5;
                if mid >= stem_min && mid <= stem_max {
                    c.line(vec2(mid, 244.0), vec2(mid, 254.0), 0.35, WHITE);
                } else {
                    // Stepped connector into the right edge of the illustration box (matches PC Steering view).
                    c.line(vec2(mid, 244.0), vec2(mid, 276.0), 0.35, WHITE);
                    c.line(vec2(mid, 276.0), vec2(left + illus_w, 276.0), 0.35, WHITE);
                }
            }
        }
        let repair_used: u32 = crate::drive::damage::PartId::ALL
            .into_iter()
            .filter(|&part| repairs_selected[part.index()])
            .map(|part| damage.repair_minutes(part))
            .sum();
        let used = self.setup_used_minutes(setup) + repair_used;
        c.text(
            &view.service_regular,
            &text[0x90],
            right_col,
            83.0,
            0.5,
            service::TEXT,
        );
        c.text(
            &view.service_small,
            &text[0x91].replace("%d", "60"),
            right_col,
            102.0,
            0.5,
            service::TEXT,
        );
        let time = format!("{:02}:00", 60u32.saturating_sub(used));
        c.text(&self.digits, &time, right_col, 132.0, 0.5, WHITE);
        c.text(
            &view.service_regular,
            "(mins)",
            right_col + c.text_width(&self.digits, &time, 0.5),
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
                right_col,
                170.0,
                0.5,
                service::TEXT,
            );
            if self.car.sdk_description.is_none() {
                for n in 0..3 {
                    c.text(
                        &view.service_small,
                        &text[0x5d + n],
                        right_col,
                        187.0 + n as f32 * 14.0,
                        0.5,
                        service::TEXT,
                    );
                }
            }
        }
        let row_h = if repairs { 23.5 } else { 24.0 };
        let box_x = right_col + col_w - 20.0;
        let warn_x = right_col + col_w - 46.0;
        for (index, row) in frame.rows.iter().enumerate() {
            let y = if repairs { 170.0 } else { 242.0 } + index as f32 * row_h;
            let active = index == frame.selection;
            let tint = if active {
                service::selection_tint(frame.time)
            } else {
                service::TEXT
            };
            service::row_edges(
                &c,
                Rect::new(right_col, y, col_w, row_h),
                index,
                frame.selection,
                frame.time,
            );
            c.sprite(&self.arrow, Rect::new(right_col, y + 6.0, 11.0, 11.0), tint);
            c.text(
                &view.service_regular,
                &row.label,
                right_col + 22.0,
                y + 6.5,
                text_scale(&view.service_regular, &row.label, col_w - 72.0, 0.47),
                tint,
            );
            if !repairs {
                c.sprite(&self.checkbox, Rect::new(box_x, y + 5.5, 12.0, 12.0), tint);
                if let Some(Action::ChangeSetup(item)) = row.action {
                    if setup.position_from(item, self.default_setup())
                        != self.entry.position_from(item, self.default_setup())
                    {
                        c.sprite(&self.tick, Rect::new(box_x, y + 5.5, 12.0, 12.0), tint);
                    }
                }
            } else {
                let part_idx = (index + 1).min(crate::drive::damage::PART_COUNT - 1);
                let part = crate::drive::damage::PartId::ALL[part_idx];
                let level = damage.level(part);
                let mins = damage.repair_minutes(part);
                // Hide warning triangle once checked for repair (matches PC `17-service-es3-repairs-checked-cross.png`).
                if level >= 0.01 && !repairs_selected[part_idx] {
                    let severity = if level >= 0.70 {
                        2
                    } else if level >= 0.35 {
                        1
                    } else {
                        0
                    };
                    c.sprite(
                        &self.danger[severity],
                        Rect::new(warn_x, y + 5.5, 13.0, 12.0),
                        WHITE,
                    );
                }
                c.sprite(&self.checkbox, Rect::new(box_x, y + 5.5, 12.0, 12.0), tint);
                if repairs_selected[part_idx] {
                    c.sprite(&self.tick, Rect::new(box_x, y + 5.5, 12.0, 12.0), tint);
                } else if mins > 0 && used + mins > 60 {
                    c.sprite(&self.cross, Rect::new(box_x, y + 5.5, 12.0, 12.0), tint);
                }
            }
        }
        c.rect(Rect::new(left, 254.0, illus_w, 93.0), service::ILLUSTRATION);
        c.rect(Rect::new(left + illus_w, 297.0, cost_w, 50.0), service::PANEL);
        let art = if repairs {
            i + 1
        } else {
            [0, 1, 3, 4, 5, 5, 7][i]
        };
        c.sprite(
            &self.illustrations[art],
            Rect::new(left + 17.0, 254.0, illus_w, 110.0),
            WHITE,
        );
        let cost_cx = left + illus_w + cost_w * 0.5;
        c.centered(
            &view.service_small,
            &text[if repairs { 0x134 } else { 0x135 }],
            cost_cx,
            284.0,
            0.5,
            service::TEXT,
        );
        let cost = if repairs {
            format!("{:02}:00", damage.repair_minutes(selected_part))
        } else {
            format!("{:02}:00", MINUTES[i])
        };
        c.centered(&self.digits, &cost, cost_cx, 318.0, 0.5, WHITE);
        let slider = Rect::new(left, 351.0, left_w, 13.0);
        c.rect(slider, TRACK);
        if let Some(item) = item {
            let last = item.last_position();
            let pos = running.position_from(item, self.default_setup());
            if i == 0 {
                // Exact PC 7-slot tire selector with 3 vertical family dividers and exact label alignment.
                let slot_w = slider.w / 7.0;
                let slot_cx = |n: usize| slider.x + (n as f32 + 0.5) * slot_w;
                let cursor_w = (slot_w * 0.45).clamp(18.0, 26.0);
                c.rect(
                    Rect::new(
                        slot_cx(pos.clamp(0, 6) as usize) - cursor_w * 0.5,
                        slider.y,
                        cursor_w,
                        slider.h,
                    ),
                    service::TEXT,
                );
                for n in 0..7 {
                    c.centered(
                        &view.service_small,
                        &text[if n == 6 { 0x40 } else { 0x41 + n % 2 }],
                        slot_cx(n),
                        366.0,
                        0.48,
                        service::TEXT,
                    );
                }
                for n in 0..3 {
                    c.centered(
                        &view.service_small,
                        &text[0x3d + n],
                        slider.x + (n as f32 * 2.0 + 1.0) * slot_w,
                        379.0,
                        0.48,
                        service::TEXT,
                    );
                }
                for div in [2usize, 4, 6] {
                    let dx = slider.x + div as f32 * slot_w;
                    c.hairline(Rect::new(dx, slider.bottom(), 0.7, 26.0), service::TEXT);
                }
            } else {
                // Exact PC framed slider: outer border, center stock-detent outline box, solid white cursor.
                let frame_rect = Rect::new(slider.x, slider.y, slider.w, 32.0);
                let frame_col = color_u8!(222, 228, 232, 255);
                c.hairline(Rect::new(frame_rect.x, frame_rect.y, frame_rect.w, 0.8), frame_col);
                c.hairline(
                    Rect::new(frame_rect.x, frame_rect.bottom(), frame_rect.w, 0.8),
                    frame_col,
                );
                c.hairline(Rect::new(frame_rect.x, frame_rect.y, 0.8, frame_rect.h), frame_col);
                c.hairline(
                    Rect::new(frame_rect.right(), frame_rect.y, 0.8, frame_rect.h),
                    frame_col,
                );
                let cursor_w = 24.0;
                let default_pos = self.default_setup().position_from(item, self.default_setup());
                let def_x = slider.x
                    + (default_pos as f32 / last.max(1) as f32) * (slider.w - cursor_w);
                c.hairline(Rect::new(def_x, slider.y + 1.0, cursor_w, 0.8), service::TEXT);
                c.hairline(
                    Rect::new(def_x, slider.bottom() - 1.0, cursor_w, 0.8),
                    service::TEXT,
                );
                c.hairline(
                    Rect::new(def_x, slider.y + 1.0, 0.8, slider.h - 2.0),
                    service::TEXT,
                );
                c.hairline(
                    Rect::new(def_x + cursor_w, slider.y + 1.0, 0.8, slider.h - 2.0),
                    service::TEXT,
                );
                let cur_x =
                    slider.x + (pos as f32 / last.max(1) as f32) * (slider.w - cursor_w);
                c.rect(Rect::new(cur_x, slider.y + 0.5, cursor_w, slider.h - 1.0), WHITE);
                let (left_lbl, right_lbl) = ENDS[i - 1];
                c.text(
                    &view.service_small,
                    &text[left_lbl],
                    slider.x + 2.0,
                    368.0,
                    0.48,
                    service::TEXT,
                );
                c.right(
                    &view.service_small,
                    &text[right_lbl],
                    slider.right() - 2.0,
                    368.0,
                    0.48,
                    service::TEXT,
                );
            }
        } else {
            const DAMAGE: [[u8; 3]; 21] = [
                [174, 200, 101],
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
                    Rect::new(
                        slider.x + n as f32 * slider.w / 21.0,
                        slider.y,
                        slider.w / 21.0,
                        slider.h,
                    ),
                    Color::from_rgba(rgb[0], rgb[1], rgb[2], 255),
                );
            }
            let level = damage.level(selected_part).clamp(0.0, 1.0);
            let cursor_x = slider.x + level * (slider.w - 18.0);
            c.rect(Rect::new(cursor_x, slider.y, 18.0, slider.h), WHITE);
            c.text(&view.service_regular, "0", slider.x, 370.0, 0.5, service::TEXT);
            c.right(
                &view.service_regular,
                "100",
                slider.right(),
                370.0,
                0.5,
                service::TEXT,
            );
            c.centered(
                &view.service_small,
                &text[0xf9],
                slider.center().x,
                372.0,
                0.5,
                service::TEXT,
            );
        }
        let description = if repairs { 0x10 + i * 4 } else { 0xad + i * 4 };
        let desc_lines: Vec<String> = text[description..description + 4]
            .iter()
            .map(|line| {
                if self.desc_t >= 0.99 {
                    line.clone()
                } else {
                    let count = ((line.chars().count() as f32) * self.desc_t).ceil() as usize;
                    line.chars().take(count).collect()
                }
            })
            .collect();
        service::paragraph(view, &c, &desc_lines, left, 402.0, left_w);
        if sdk {
            c.text(&view.service_small, "Esc", left, 464.0, 0.5, service::TEXT);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn setup_layout_is_parametric_and_consistent_in_landscape_and_portrait() {
        for portrait in [false, true] {
            let c = if portrait {
                Canvas::responsive()
            } else {
                Canvas::service()
            };
            let layout = SetupLayout::compute(&c, portrait);
            assert!(layout.preview.w > 0.0 && layout.preview.h > 0.0);
            assert!(layout.editor.w > 0.0 && layout.editor.h > 0.0);
            assert!(layout.settings.w > 0.0 && layout.settings.h > 0.0);
            assert!(layout.editor.contains(layout.slider().center()));
            assert!(layout.settings.contains(layout.row(0).center()));
            let tabs: Vec<_> = layout.sdk_tabs().collect();
            assert_eq!(tabs.len(), 3);
            for pair in tabs.windows(2) {
                assert!(pair[0].1.right() <= pair[1].1.x + 0.01);
            }
        }
    }
}
