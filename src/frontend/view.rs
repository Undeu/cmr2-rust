use crate::gfx::*;

use super::flags::FLAGS;
use super::{
    assets::{Assets, COMMON, Font, HUD, LEGAL, MENU, Strings, draw_sprite},
    menu::{Action, CARS, COUNTRIES, Page, Row, Selection, Settings, race_time},
};
use crate::Result;

pub const BACKGROUND: Color = color_u8!(153, 176, 167, 255);
pub const INK: Color = color_u8!(215, 235, 218, 255);
pub const DIM: Color = color_u8!(61, 100, 95, 255);
pub const CAROUSEL_SCALE: f32 = 0.42;
pub const CAROUSEL_SPACING: f32 = 24.0;

const LIST_X: f32 = 99.0;

struct ListLayout {
    y: f32,
    width: f32,
    row_height: f32,
    visible: usize,
}

impl ListLayout {
    fn for_page(page: Page, count: usize, portrait: bool) -> Self {
        if portrait {
            let has_preview = matches!(
                page,
                Page::Language
                    | Page::Country
                    | Page::Main
                    | Page::Cars
                    | Page::Transmission
                    | Page::Livery
                    | Page::Stage
                    | Page::Name
                    | Page::Records
                    | Page::RecordTable
            );
            return Self {
                y: if has_preview { 336.0 } else { 105.0 },
                width: PORTRAIT_WIDTH - 40.0,
                row_height: 39.0,
                visible: if has_preview { 8 } else { 14 },
            };
        }
        let split = page == Page::RecordTable;
        Self {
            y: list_top(page, count, split),
            width: if split { 278.0 } else { 360.0 },
            row_height: 35.0,
            visible: 8,
        }
    }

    fn first_row(&self, selection: usize) -> usize {
        selection.saturating_sub(self.visible - 1)
    }
}

pub struct Canvas {
    scale: f32,
    horizontal: f32,
    text_aspect: Vec2,
    origin: Vec2,
    logical_width: f32,
}

pub const PORTRAIT_WIDTH: f32 = 432.0;
pub const PORTRAIT_HEIGHT: f32 = 720.0;

impl Canvas {
    pub fn menu() -> Self {
        Self::fit(640.0, 480.0)
    }

    pub fn portrait() -> bool {
        screen_width() < screen_height()
    }

    pub fn responsive() -> Self {
        if Self::portrait() {
            Self::fit(PORTRAIT_WIDTH, PORTRAIT_HEIGHT)
        } else {
            Self::widescreen()
        }
    }

    /// Uniform 1:1 widescreen canvas: 640×480 at 4:3, 853.3×480 at 16:9,
    /// 1146.7×480 at 21:9, 1706.7×480 at 32:9 — zero horizontal stretching.
    pub fn widescreen() -> Self {
        let sw = screen_width().max(1.0);
        let sh = screen_height().max(1.0);
        if sw / sh < 640.0 / 480.0 {
            return Self::fit(640.0, 480.0);
        }
        let scale = sh / 480.0;
        Self {
            scale,
            horizontal: scale,
            text_aspect: Vec2::ONE,
            origin: Vec2::ZERO,
            logical_width: (sw / scale).max(640.0),
        }
    }

    pub fn service() -> Self {
        if Self::portrait() {
            return Self::fit(PORTRAIT_WIDTH, PORTRAIT_HEIGHT);
        }
        let mut c = Self::widescreen();
        c.text_aspect = vec2(1.0, 0.85);
        c
    }

    pub fn width(&self) -> f32 {
        self.logical_width
    }

    /// Progressive side margin beyond 16:9 (0 at 4:3..16:9, gentle inset at 21:9..32:9+).
    pub fn side_margin(&self) -> f32 {
        ((self.logical_width - 853.33).max(0.0) * 0.25).clamp(0.0, 260.0)
    }

    pub fn left_edge(&self) -> f32 {
        28.0 + self.side_margin()
    }

    pub fn right_edge(&self) -> f32 {
        self.logical_width - 28.0 - self.side_margin()
    }

    pub fn center_offset_x(&self) -> f32 {
        (self.logical_width - 640.0) * 0.5
    }

    fn fit(width: f32, height: f32) -> Self {
        let screen = vec2(screen_width(), screen_height());
        let size = vec2(width, height);
        let scale = (screen.x / size.x).min(screen.y / size.y).max(f32::EPSILON);
        Self {
            scale,
            horizontal: scale,
            text_aspect: Vec2::ONE,
            origin: (screen - size * scale) * 0.5,
            logical_width: width,
        }
    }

    pub fn inset(&self, x: f32, y: f32, scale: f32) -> Self {
        Self {
            scale: self.scale * scale,
            horizontal: self.horizontal * scale,
            text_aspect: self.text_aspect,
            origin: self.point(x, y),
            logical_width: self.logical_width,
        }
    }

    fn point(&self, x: f32, y: f32) -> Vec2 {
        self.origin + vec2(x * self.horizontal, y * self.scale)
    }

    pub fn viewport(&self, rect: Rect) -> (i32, i32, i32, i32) {
        let dpi = screen_dpi_scale();
        let start = (self.point(rect.x, rect.y) * dpi).round();
        let end = (self.point(rect.right(), rect.bottom()) * dpi).round();
        (
            start.x as i32,
            start.y as i32,
            (end.x - start.x).max(1.0) as i32,
            (end.y - start.y).max(1.0) as i32,
        )
    }

    pub fn pointer(&self) -> Vec2 {
        let (x, y) = mouse_position();
        (vec2(x, y) - self.origin) / vec2(self.horizontal, self.scale)
    }

    pub fn text(&self, font: &Font, text: &str, x: f32, y: f32, size: f32, tint: Color) {
        let pos = self.point(x, y);
        font.draw_scaled(
            text,
            pos.x,
            pos.y,
            vec2(self.horizontal, self.scale) * self.text_aspect * size,
            tint,
        );
    }

    pub fn rect(&self, rect: Rect, color: Color) {
        let pos = self.point(rect.x, rect.y);
        draw_rectangle(
            pos.x,
            pos.y,
            rect.w * self.horizontal,
            rect.h * self.scale,
            color,
        );
    }

    /// Axis-aligned UI rules stay on whole pixels at every window size.
    pub fn hairline(&self, rect: Rect, color: Color) {
        let pos = self.point(rect.x, rect.y).round();
        draw_rectangle(
            pos.x,
            pos.y,
            (rect.w * self.horizontal).round().max(1.0),
            (rect.h * self.scale).round().max(1.0),
            color,
        );
    }

    pub fn sprite(&self, texture: &Texture2D, rect: Rect, tint: Color) {
        let pos = self.point(rect.x, rect.y);
        draw_sprite(
            texture,
            Rect::new(pos.x, pos.y, rect.w * self.horizontal, rect.h * self.scale),
            tint,
        );
    }

    pub fn crop(&self, texture: &Texture2D, rect: Rect, source: Rect, tint: Color) {
        self.sprite_region(texture, rect, source, tint, false);
    }

    pub fn sprite_region(
        &self,
        texture: &Texture2D,
        rect: Rect,
        source: Rect,
        tint: Color,
        flip_x: bool,
    ) {
        let pos = self.point(rect.x, rect.y);
        draw_texture_ex(
            texture,
            pos.x,
            pos.y,
            tint,
            DrawTextureParams {
                dest_size: Some(rect.size() * vec2(self.horizontal, self.scale)),
                source: Some(source),
                flip_x,
                ..Default::default()
            },
        );
    }

    pub fn text_height(&self, font: &Font, text: &str, size: f32) -> f32 {
        font.height(text) * size * self.text_aspect.y
    }

    pub fn text_width(&self, font: &Font, text: &str, size: f32) -> f32 {
        font.width(text) * size * self.text_aspect.x
    }

    pub fn right(&self, font: &Font, text: &str, x: f32, y: f32, size: f32, tint: Color) {
        self.text(
            font,
            text,
            x - font.width(text) * size * self.text_aspect.x,
            y,
            size,
            tint,
        );
    }

    pub fn centered(&self, font: &Font, text: &str, x: f32, y: f32, size: f32, tint: Color) {
        self.text(
            font,
            text,
            x - font.width(text) * size * self.text_aspect.x * 0.5,
            y,
            size,
            tint,
        );
    }

    pub fn line(&self, a: Vec2, b: Vec2, width: f32, tint: Color) {
        let a = self.point(a.x, a.y);
        let b = self.point(b.x, b.y);
        draw_line(a.x, a.y, b.x, b.y, width * self.scale, tint);
    }
}

pub struct View {
    pub small: Font,
    pub regular: Font,
    pub big: Font,
    pub service_regular: Font,
    pub service_small: Font,
    clock: Font,
    arrows: [Texture2D; 2],
    matrix: Texture2D,
    dot: Texture2D,
    logo: Texture2D,
    legal: [Texture2D; 4],
    pub bink: Texture2D,
}

pub struct Frame<'a> {
    pub page: Page,
    pub path: &'a [(Page, usize)],
    pub selection: usize,
    pub rows: &'a [Row],
    pub text: &'a Strings,
    pub config: &'a Settings,
    pub rally: &'a Selection,
    pub name: &'a str,
    pub message: Option<&'a str>,
    pub time: f32,
    pub age: f32,
    pub service_zoom: bool,
    pub service_zoom_t: f32,
    pub service_preview_stage: usize,
    pub slide: f32,
}

impl View {
    pub fn load(assets: &mut Assets) -> Result<Self> {
        Ok(Self {
            small: assets.font(MENU, "hel_12pt")?,
            regular: assets.font(MENU, "hel_15pt")?,
            big: assets.font(MENU, "hel_36pt")?,
            service_regular: assets.font(super::assets::SERVICE, "hel_15pt")?,
            service_small: assets.font(super::assets::SERVICE, "hel_12pt")?,
            clock: assets.font(HUD, "lcd_14pt")?,
            arrows: [
                assets.texture(MENU, "ar_640d.tga")?,
                assets.texture(MENU, "ar_640a.tga")?,
            ],
            matrix: assets.texture(MENU, "lgmatrix.tga")?,
            dot: assets.texture(MENU, "dot00.tga")?,
            logo: assets.texture(MENU, "cmr2.tga")?,
            legal: [
                assets.texture(LEGAL, "copyright1.tga")?,
                assets.texture(LEGAL, "copyright2.tga")?,
                assets.texture(LEGAL, "copyright3.tga")?,
                assets.texture(LEGAL, "copyright4.tga")?,
            ],
            bink: assets.texture(MENU, "bink.tga")?,
        })
    }

    pub fn legal(&self) {
        clear_background(BACKGROUND);
        let c = Canvas::menu();
        c.sprite(&self.logo, Rect::new(43.0, 202.0, 320.0, 40.0), WHITE);
        for (i, texture) in self.legal.iter().enumerate() {
            let x = 43.0 + i as f32 * 148.0;
            c.sprite(texture, Rect::new(x, 260.0, 148.0, 148.0), WHITE);
        }
    }

    pub fn title(&self, label: &str) {
        clear_background(BACKGROUND);
        let c = Canvas::menu();
        c.sprite(&self.logo, Rect::new(43.0, 202.0, 380.0, 47.5), WHITE);
        c.text(&self.regular, label, 43.0, 282.0, 0.64, INK);
    }

    pub fn welcome_country(&self, country: &str, language: usize) {
        clear_background(BLACK);
        let c = Canvas::widescreen();
        let welcome = if language == 1 { "bienvenue" } else { "welcome" };
        let x = c.left_edge();
        let y = 230.0;
        let scale = 0.68;
        c.text(&self.regular, welcome, x, y, scale, WHITE);
        let sep_x = x + self.regular.width(welcome) * scale + 10.0;
        c.rect(Rect::new(sep_x, y - 8.0, 1.0, 26.0), WHITE);
        c.text(
            &self.regular,
            &country.to_lowercase(),
            sep_x + 10.0,
            y,
            scale,
            WHITE,
        );
    }

    pub fn loading_stage(&self, country: &str, stage_num: usize, language: usize, progress: f32) {
        clear_background(BACKGROUND);
        let c = Canvas::widescreen();
        let (load_word, rally_word, stage_word) = if language == 1 {
            ("charge", "rallye", "étape")
        } else {
            ("loading", "rally", "stage")
        };
        let stage_label = format!("{stage_word} {stage_num}");
        let parts = [load_word, rally_word, country, stage_label.as_str()];
        let mut x = c.left_edge();
        let y = 228.0;
        let scale = 0.72;
        for (i, part) in parts.iter().enumerate() {
            let label = part.to_lowercase();
            let tint = if i + 1 == parts.len() { WHITE } else { INK };
            c.text(&self.regular, &label, x, y, scale, tint);
            x += self.regular.width(&label) * scale + 10.0;
            if i + 1 != parts.len() {
                c.rect(Rect::new(x, y - 10.0, 1.0, 30.0), INK);
                x += 10.0;
            }
        }
        // Dotted white progress bar at bottom right (matching PC `charge` screen).
        let segments = 10usize;
        let seg_w = 6.0;
        let seg_gap = 3.0;
        let total_w = segments as f32 * (seg_w + seg_gap) - seg_gap;
        let bar_x = c.right_edge() - total_w;
        let bar_y = 446.0;
        let filled = ((progress.clamp(0.0, 1.0) * segments as f32).ceil() as usize).max(1);
        for i in 0..segments {
            let color = if i < filled { WHITE } else { DIM };
            c.rect(
                Rect::new(bar_x + i as f32 * (seg_w + seg_gap), bar_y, seg_w, 8.0),
                color,
            );
        }
    }

    pub fn draw(&self, assets: &mut Assets, frame: &Frame<'_>) -> Result<()> {
        clear_background(BACKGROUND);
        if Canvas::portrait() {
            return self.draw_portrait(assets, frame);
        }
        let wide = Canvas::widescreen();
        let c = Canvas::menu();
        let text = &frame.text.menu;
        let clock = race_time(frame.time);
        let size = 0.48;
        let clock_right = wide.right_edge();
        wide.right(&self.clock, &clock, clock_right, 33.0, size, INK);
        let label_x = clock_right - self.clock.width(&clock) * size - 10.0;
        wide.right(&self.regular, &text[0x4e], label_x, 31.0, 0.59, INK);
        let mut heading = vec![text[0].as_str()];
        if frame.page != Page::Main {
            if let Some(section) = frame.path.iter().map(|(page, _)| *page).find(|page| {
                matches!(
                    page,
                    Page::Rally | Page::Arcade | Page::Options | Page::Pilots | Page::Network
                )
            }) {
                heading.push(section.title_text(text));
            }
            heading.push(frame.page.title_text(text));
        }
        let width = heading
            .iter()
            .map(|title| self.regular.width(title))
            .sum::<f32>();
        let left_start = wide.left_edge();
        let available = label_x - self.regular.width(&text[0x4e]) * 0.59 - left_start - 15.0;
        let scale = ((available - 15.0 * (heading.len() - 1) as f32) / width.max(1.0)).min(0.59);
        let mut x = left_start;
        for (i, title) in heading.iter().enumerate() {
            let tint = if i + 1 == heading.len() { WHITE } else { INK };
            wide.text(&self.regular, title, x, 31.0, scale, tint);
            x += self.regular.width(title) * scale + 7.0;
            if i + 1 != heading.len() {
                wide.rect(Rect::new(x, 29.0, 0.7, 13.0), INK);
                x += 7.0;
            }
        }

        self.panel(assets, &c, frame)?;
        if frame.page == Page::Credits {
            c.text(&self.small, &text[0x172], 102.0, 449.0, 0.63, INK);
            return Ok(());
        }
        if frame.page.horizontal() {
            self.carousel(&c, frame);
        } else {
            let layout = ListLayout::for_page(frame.page, frame.rows.len(), false);
            self.list(&c, frame.rows, frame.selection, layout, LIST_X);
            if let Some((_, main)) = frame.path.first().filter(|(page, _)| *page == Page::Main) {
                let items = super::menu::rows(Page::Main, frame.text, frame.config, frame.rally);
                for (index, x, width, _) in self.carousel_positions(&items, *main, 0.0) {
                    self.carousel_item(&c, &items[index], x, width, false);
                }
            }
        }

        let help = frame.message.unwrap_or(&text[0x57]);
        for (i, line) in help.split('^').take(2).enumerate() {
            let size = (524.0 / self.regular.width(line).max(1.0)).min(0.61);
            c.text(
                &self.regular,
                line,
                102.0,
                441.0 + self.regular.line * 0.32 * i as f32,
                size,
                INK,
            );
        }
        Ok(())
    }

    fn draw_portrait(&self, assets: &mut Assets, frame: &Frame<'_>) -> Result<()> {
        let c = Canvas::responsive();
        let title = frame.page.title_text(&frame.text.menu);
        let scale = (392.0 / self.regular.width(title).max(1.0)).min(1.18);
        c.text(&self.regular, title, 20.0, 43.0, scale, DIM);
        c.rect(Rect::new(20.0, 80.0, 392.0, 1.0), DIM);
        if frame.page == Page::Credits {
            self.panel(assets, &c.inset(4.0, 82.0, 0.66), frame)?;
            return Ok(());
        }
        let layout = ListLayout::for_page(frame.page, frame.rows.len(), true);
        if layout.y > 105.0 {
            if frame.page == Page::RecordTable {
                // The record summary normally lives to the right of the list.
                self.panel(assets, &c.inset(-238.0, 31.0, 0.66), frame)?;
            } else {
                self.panel(assets, &c.inset(4.0, 84.0, 0.66), frame)?;
            }
        }
        self.list(&c, frame.rows, frame.selection, layout, 20.0);
        let help = frame.message.unwrap_or(&frame.text.menu[0x57]);
        for (i, line) in help.split('^').take(2).enumerate() {
            let size = (392.0 / self.regular.width(line).max(1.0)).min(0.72);
            c.text(
                &self.regular,
                line,
                20.0,
                671.0 + i as f32 * 16.0,
                size,
                DIM,
            );
        }
        Ok(())
    }

    fn carousel(&self, c: &Canvas, frame: &Frame<'_>) {
        for (index, x, width, selected) in
            self.carousel_positions(frame.rows, frame.selection, frame.slide)
        {
            self.carousel_item(c, &frame.rows[index], x, width, selected);
        }
    }

    fn carousel_positions(
        &self,
        rows: &[Row],
        current: usize,
        slide: f32,
    ) -> Vec<(usize, f32, f32, bool)> {
        let count = rows.len();
        let width = |i: usize| self.big.width(&rows[i].label.to_lowercase()) * CAROUSEL_SCALE;
        let wide = Canvas::widescreen();
        let left_bound = -wide.center_offset_x();
        let right_bound = 640.0 + wide.center_offset_x();
        let center = 102.0 + slide;
        let mut items = Vec::new();
        let mut x = center;
        for offset in 0.. {
            let i = (current + offset) % count;
            let w = width(i);
            items.push((i, x, w, offset == 0));
            x += w + CAROUSEL_SPACING;
            if x > right_bound {
                break;
            }
        }
        x = center;
        for offset in 1.. {
            let i = (current + count - offset % count) % count;
            let w = width(i);
            x -= w + CAROUSEL_SPACING;
            if x + w <= left_bound {
                break;
            }
            items.push((i, x, w, false));
        }
        items
    }

    pub fn clicked(
        &self,
        page: Page,
        rows: &[Row],
        current: usize,
        slide: f32,
    ) -> Option<(usize, i32)> {
        let portrait = Canvas::portrait();
        let pos = if portrait {
            Canvas::responsive().pointer()
        } else {
            Canvas::menu().pointer()
        };
        if page.horizontal() && !portrait {
            if !(384.0..429.0).contains(&pos.y) {
                return None;
            }
            return self
                .carousel_positions(rows, current, slide)
                .into_iter()
                .find(|(_, x, width, _)| ((x - 10.0)..(x + width + 10.0)).contains(&pos.x))
                .map(|(index, _, _, _)| (index, 1));
        }
        let layout = ListLayout::for_page(page, rows.len(), portrait);
        let x = if portrait { 20.0 } else { LIST_X };
        if !(x..x + layout.width).contains(&pos.x) || pos.y < layout.y {
            return None;
        }
        let visible_row = ((pos.y - layout.y) / layout.row_height) as usize;
        if visible_row >= layout.visible {
            return None;
        }
        let index = layout.first_row(current) + visible_row;
        rows.get(index).map(|_| (index, 1))
    }

    fn carousel_item(&self, c: &Canvas, row: &Row, x: f32, width: f32, selected: bool) {
        let tint = if selected {
            WHITE
        } else if row.action.is_some() {
            INK
        } else {
            DIM
        };
        c.text(
            &self.big,
            &row.label.to_lowercase(),
            x,
            400.0,
            CAROUSEL_SCALE,
            tint,
        );
        c.rect(Rect::new(x + width + 12.0, 384.0, 0.65, 45.0), tint);
    }

    fn list(&self, c: &Canvas, rows: &[Row], selection: usize, layout: ListLayout, x: f32) {
        let first = layout.first_row(selection);
        c.rect(Rect::new(x, layout.y, layout.width, 0.8), INK);
        for (visible, (i, row)) in rows
            .iter()
            .enumerate()
            .skip(first)
            .take(layout.visible)
            .enumerate()
        {
            let top = layout.y + visible as f32 * layout.row_height;
            let text_y = top + (layout.row_height - 13.0) * 0.5;
            let selected = i == selection;
            let tint = if row.action.is_none() {
                DIM
            } else if selected {
                WHITE
            } else {
                INK
            };
            let arrow_size = 18.0;
            let value_width = row.value.as_deref().map_or(0.0, |value| {
                (self.regular.width(value) * 0.63).min(layout.width * 0.40)
            });
            let label_width = layout.width - 39.0 - value_width;
            let label_scale = (label_width / self.regular.width(&row.label).max(1.0)).min(0.78);
            c.sprite(
                &self.arrows[usize::from(selected)],
                Rect::new(x + 1.0, text_y + 1.0, arrow_size, arrow_size),
                tint,
            );
            c.text(
                &self.regular,
                &row.label,
                x + 23.0,
                text_y,
                label_scale,
                tint,
            );
            if let Some(value) = &row.value {
                c.right(
                    &self.regular,
                    value,
                    x + layout.width - 8.0,
                    text_y,
                    value_width / self.regular.width(value).max(1.0),
                    tint,
                );
            }
            c.rect(
                Rect::new(x, top + layout.row_height, layout.width, 0.8),
                if selected { WHITE } else { INK },
            );
        }
    }

    fn panel(&self, assets: &mut Assets, c: &Canvas, frame: &Frame<'_>) -> Result<()> {
        let selection = frame.selection;
        let rally = frame.rally;
        match frame.page {
            Page::Main => {
                let animation = match frame.rows[selection].action {
                    Some(Action::Open(Page::Rally)) => 1,
                    Some(Action::Open(Page::Arcade)) => 2,
                    Some(Action::Open(Page::Network)) => 3,
                    Some(Action::Open(Page::Options)) => 4,
                    Some(Action::Open(Page::Credits)) => 5,
                    Some(Action::Open(Page::Quit)) => 6,
                    _ => 0,
                };
                self.animation(c, animation, frame.time);
            }
            Page::Players => {
                self.players(c, frame.selection + 1, frame.time);
            }
            Page::Language | Page::Country => {
                let flag = if frame.page == Page::Language {
                    [10, 2, 9, 6, 8][selection]
                } else if let Some(Action::Country(index)) =
                    frame.rows.get(selection).and_then(|row| row.action)
                {
                    index
                } else {
                    selection
                };
                self.flag(c, flag, frame.time);
            }
            Page::Cars => {
                let index = if let Some(Action::Car(index)) =
                    frame.rows.get(selection).and_then(|row| row.action)
                {
                    index
                } else if rally.class == 0 {
                    selection
                } else {
                    selection + 7
                };
                self.car(assets, c, frame, index)?;
            }
            Page::Transmission => self.car(assets, c, frame, rally.car)?,
            Page::Livery => {
                self.car(assets, c, frame, rally.car)?;
                let texture = assets.texture(MENU, &format!("livery{}.tga", selection % 3 + 1))?;
                c.crop(
                    &texture,
                    Rect::new(491.0, 124.0, 92.0, 82.0),
                    Rect::new(12.0, 12.0, 212.0, 189.0),
                    WHITE,
                );
            }
            Page::Stage => {
                let (prefix, count) = COUNTRIES[rally.country];
                let banner = assets.texture(MENU, &format!("b{prefix}.tga"))?;
                c.sprite(&banner, Rect::new(360.0, 141.0, 218.0, 109.0), WHITE);
                if selection < count {
                    self.map(assets, c, rally, selection, vec2(56.0, 78.0), 7.6)?;
                    c.text(
                        &self.regular,
                        &format!("{} {:02}", frame.text.menu[0x31], selection + 1),
                        360.0,
                        237.0,
                        0.72,
                        WHITE,
                    );
                    if let Some(entry) =
                        crate::drive::championship_calendar::ChampionshipCalendar::wrc_2000()
                            .stage_by_code(prefix, (selection + 1) as u8)
                    {
                        c.text(
                            &self.small,
                            &format!("{}  {}", entry.stage.date, entry.stage.local_time),
                            360.0,
                            259.0,
                            0.62,
                            INK,
                        );
                        c.text(
                            &self.small,
                            &entry.stage.locale,
                            360.0,
                            274.0,
                            0.58,
                            INK,
                        );
                    }
                } else {
                    let random_label = ["Random", "Aléatoire", "Aleatorio", "Casuale", "Zufällig"]
                        [frame.config.language.min(4)];
                    c.text(&self.regular, random_label, 360.0, 237.0, 0.72, WHITE);
                }
            }
            Page::Name => {
                c.text(
                    &self.regular,
                    &frame.text.menu[0x8c],
                    102.0,
                    165.0,
                    0.75,
                    INK,
                );
                c.text(
                    &self.big,
                    &format!("{}_", frame.name),
                    102.0,
                    194.0,
                    0.64,
                    WHITE,
                );
            }
            Page::Records => {
                let trophy = assets.texture(MENU, "tgold.tga")?;
                c.sprite(&trophy, Rect::new(224.0, 102.0, 193.0, 193.0), WHITE);
            }
            Page::RecordTable => {
                let mut records: Vec<_> = frame
                    .config
                    .best
                    .iter()
                    .filter(|record| record.mode == rally.record)
                    .collect();
                records.sort_by(|a, b| a.stage.cmp(&b.stage).then_with(|| a.time.total_cmp(&b.time)));
                c.text(
                    &self.regular,
                    &frame.text.menu[rally.record],
                    398.0,
                    117.0,
                    0.58,
                    INK,
                );
                if records.is_empty() {
                    c.text(
                        &self.regular,
                        &frame.text.menu[0x171],
                        398.0,
                        145.0,
                        0.7,
                        WHITE,
                    );
                } else {
                    for (idx, record) in records.iter().take(10).enumerate() {
                        let car_tag = record
                            .car
                            .as_deref()
                            .map(|id| format!(" [{id}]"))
                            .unwrap_or_default();
                        let line = format!(
                            "{}{} · {}  {}",
                            record.stage.name(),
                            car_tag,
                            record.name,
                            race_time(record.time)
                        );
                        c.text(
                            &self.small,
                            &line,
                            398.0,
                            145.0 + idx as f32 * 22.0,
                            0.56,
                            WHITE,
                        );
                    }
                }
            }
            Page::Credits => {
                let travel =
                    (frame.age * 38.0) % (frame.text.credits.lines().count() as f32 * 17.0 + 350.0);
                for (i, line) in frame.text.credits.lines().enumerate() {
                    let y = 376.0 + i as f32 * 17.0 - travel;
                    let mut values = line.split('"').skip(1).step_by(2);
                    if (62.0..417.0).contains(&y)
                        && let (Some(role), Some(name)) = (values.next(), values.next())
                    {
                        c.right(&self.regular, role, 314.0, y, 0.67, INK);
                        c.text(&self.regular, name, 326.0, y, 0.67, WHITE);
                    }
                }
            }
            _ => {}
        }
        Ok(())
    }

    fn car(&self, assets: &mut Assets, c: &Canvas, frame: &Frame<'_>, index: usize) -> Result<()> {
        let (prefix, variant, names) = CARS[index];
        let texture = assets.texture(
            MENU,
            &format!(
                "{prefix}{}{}.tga",
                if (frame.age as u32 / 4).is_multiple_of(2) {
                    'f'
                } else {
                    'b'
                },
                variant
            ),
        )?;
        c.crop(
            &texture,
            Rect::new(131.0, 87.0, 377.0, 225.0),
            Rect::new(0.0, 210.0, 512.0, 302.0),
            WHITE,
        );
        c.centered(
            &self.regular,
            &frame.text.menu[names[0]],
            320.0,
            307.0,
            0.72,
            WHITE,
        );
        let stat = 0x4c + index.saturating_sub(usize::from(index > 0)) * 4;
        for i in 1..=3 {
            c.centered(
                &self.small,
                &frame.text.service[stat + i],
                320.0,
                327.0 + 13.0 * i as f32,
                0.67,
                INK,
            );
        }
        Ok(())
    }

    fn map(
        &self,
        assets: &mut Assets,
        c: &Canvas,
        rally: &Selection,
        stage: usize,
        origin: Vec2,
        step: f32,
    ) -> Result<()> {
        let sprite = assets.texture(MENU, "smmatrix.tga")?;
        let bytes = assets.data(COMMON, &format!("{}.dmd", rally.stage_name(stage)))?;
        for (i, byte) in bytes.iter().take(324).enumerate() {
            for pixel in 0..4 {
                let value = (byte >> (2 * pixel)) & 3;
                let color = match value {
                    1 => WHITE,
                    2 => color_u8!(220, 62, 48, 255),
                    3 => color_u8!(57, 204, 104, 255),
                    _ => continue,
                };
                c.sprite(
                    &sprite,
                    Rect::new(
                        origin.x + ((i % 9) * 4 + pixel) as f32 * step,
                        origin.y + (i / 9) as f32 * step,
                        step * 1.45,
                        step * 1.45,
                    ),
                    color,
                );
            }
        }
        Ok(())
    }

    fn players(&self, c: &Canvas, count: usize, time: f32) {
        // Exact PC dotted-matrix human silhouette (9x16 grid, matching `sheet-01.jpg` at 00:00:40).
        const FIGURE: [&[u8; 9]; 16] = [
            b"...111...",
            b"..11111..",
            b"..11111..",
            b"...111...",
            b"....1....",
            b".1111111.",
            b"111111111",
            b"1.11111.1",
            b"1.11111.1",
            b"1.11111.1",
            b"..11111..",
            b"..11.11..",
            b"..11.11..",
            b"..11.11..",
            b"..11.11..",
            b"..11.11..",
        ];
        let count = count.clamp(1, 4);
        let step = 7.5;
        let fig_w = 9.0 * step;
        let fig_h = 16.0 * step;
        let gap = 24.0;
        let total_w = count as f32 * fig_w + (count.saturating_sub(1)) as f32 * gap;
        let start_x = 320.0 - total_w * 0.5;
        let start_y = 225.0 - fig_h * 0.5;
        for f in 0..count {
            let ox = start_x + f as f32 * (fig_w + gap);
            for (row, line) in FIGURE.iter().enumerate() {
                for (col, &cell) in line.iter().enumerate() {
                    if cell != b'1' {
                        continue;
                    }
                    let x = ox + col as f32 * step;
                    let y = start_y + row as f32 * step;
                    let wave = 0.78 + 0.22 * ((x * 0.04 + y * 0.03 - time * 3.8).sin());
                    c.sprite(
                        &self.dot,
                        Rect::new(x, y, 6.5, 6.5),
                        Color::new(wave, wave, wave, 0.92),
                    );
                }
            }
        }
    }

    fn flag(&self, c: &Canvas, index: usize, time: f32) {
        for (cell, value) in FLAGS[index].iter().copied().enumerate() {
            let x = 157.0 + (cell % 18) as f32 * 18.0;
            let y = 100.0 + (cell / 18) as f32 * 18.0;
            let position = vec2(x, y);
            let waves = ((position.length() * 0.035 - time * 4.0).sin()
                + (position.distance(vec2(640.0, 0.0)) * 0.019 - time * 2.1).sin())
                / 2.0;
            let base = match value {
                b'0' => color_u8!(64, 64, 64, 255),
                b'1' => WHITE,
                b'2' => RED,
                b'3' => GREEN,
                b'4' => BLUE,
                b'5' => YELLOW,
                b'6' => color_u8!(8, 156, 222, 255),
                b'f' => MAGENTA,
                _ => BLACK,
            };
            let shade = 0.77 + waves * 0.22;
            c.sprite(
                &self.matrix,
                Rect::new(x - waves * 3.0, y - waves * 3.0, 20.0, 20.0),
                Color::new(base.r * shade, base.g * shade, base.b * shade, 1.0),
            );
        }
    }

    fn animation(&self, c: &Canvas, selection: usize, time: f32) {
        let path = &PATHS[selection];
        const LETTERS: [&str; 10] = ["c", "o", "l", "i", "n", "m", "c", "r", "a", "e"];
        for i in 0..200 {
            let t = (i as f32 / 200.0 + time * 0.048).fract();
            let p = path_point(path, t);
            c.text(
                &self.small,
                LETTERS[i % 10],
                p.x,
                p.y,
                0.53,
                color_u8!(255, 255, 255, 128),
            );
        }
        let streams = match selection {
            1 => 1,
            2 => 6,
            _ => 0,
        };
        for stream in 0..streams {
            for dot in (0..12).rev() {
                let t = (time * (0.095 + stream as f32 * 0.009) + stream as f32 / 6.0
                    - dot as f32 * 0.0018)
                    .rem_euclid(1.0);
                let p = path_point(path, t);
                c.sprite(
                    &self.dot,
                    Rect::new(p.x - 1.5, p.y + 2.0, 13.0, 13.0),
                    Color::new(1.0, 1.0, 1.0, 1.0 - dot as f32 / 12.0),
                );
            }
        }
    }
}

fn list_top(page: Page, count: usize, split: bool) -> f32 {
    if split {
        115.0
    } else if page == Page::Name {
        245.0
    } else {
        215.0 - 17.0 * count.min(8) as f32
    }
}

fn path_point(points: &[[i16; 2]; 19], t: f32) -> Vec2 {
    let segment = t * 16.0;
    let i = (segment as usize).min(15);
    let u = segment - i as f32;
    let [previous, a, b, next] = std::array::from_fn(|j| {
        let [x, y] = points[i + j];
        vec2(f32::from(x), f32::from(y))
    });
    let u2 = u * u;
    let u3 = u2 * u;
    a * (2.0 * u3 - 3.0 * u2 + 1.0)
        + b * (3.0 * u2 - 2.0 * u3)
        + (b - previous) * (0.5 * (u3 - 2.0 * u2 + u))
        + (next - a) * (0.5 * (u3 - u2))
}

// Coordinates in the original 640 × 480 menu view.
const PATHS: [[[i16; 2]; 19]; 7] = [
    [
        [216, 133],
        [260, 100],
        [307, 89],
        [349, 95],
        [398, 127],
        [426, 172],
        [430, 229],
        [405, 306],
        [340, 314],
        [261, 315],
        [266, 279],
        [286, 224],
        [252, 194],
        [207, 197],
        [177, 192],
        [192, 176],
        [216, 133],
        [260, 100],
        [307, 89],
    ],
    [
        [536, 122],
        [520, 113],
        [479, 110],
        [437, 112],
        [494, 131],
        [468, 144],
        [404, 144],
        [349, 156],
        [439, 174],
        [509, 192],
        [404, 212],
        [219, 203],
        [75, 215],
        [153, 242],
        [142, 284],
        [234, 320],
        [400, 294],
        [536, 294],
        [648, 238],
    ],
    [
        [221, 108],
        [279, 104],
        [340, 108],
        [400, 117],
        [473, 148],
        [505, 192],
        [499, 240],
        [459, 274],
        [393, 272],
        [315, 262],
        [232, 271],
        [144, 291],
        [93, 254],
        [84, 205],
        [108, 154],
        [165, 121],
        [221, 108],
        [279, 104],
        [340, 108],
    ],
    [
        [49, 158],
        [512, 158],
        [608, 171],
        [542, 188],
        [608, 204],
        [544, 226],
        [608, 244],
        [543, 264],
        [587, 294],
        [110, 301],
        [27, 283],
        [85, 264],
        [25, 247],
        [87, 224],
        [24, 206],
        [87, 185],
        [49, 158],
        [512, 158],
        [608, 171],
    ],
    [
        [219, 115],
        [302, 88],
        [385, 112],
        [441, 188],
        [465, 312],
        [428, 322],
        [405, 278],
        [387, 235],
        [355, 216],
        [303, 239],
        [245, 216],
        [219, 232],
        [197, 276],
        [175, 322],
        [138, 303],
        [167, 189],
        [219, 115],
        [302, 88],
        [385, 112],
    ],
    [
        [291, 88],
        [312, 73],
        [329, 86],
        [326, 118],
        [354, 134],
        [367, 187],
        [350, 217],
        [342, 309],
        [360, 331],
        [313, 327],
        [268, 330],
        [284, 306],
        [271, 219],
        [253, 185],
        [267, 131],
        [294, 117],
        [291, 88],
        [312, 73],
        [329, 86],
    ],
    [
        [178, 224],
        [199, 282],
        [250, 326],
        [322, 334],
        [386, 306],
        [421, 254],
        [428, 191],
        [404, 143],
        [354, 174],
        [303, 210],
        [256, 243],
        [201, 276],
        [178, 225],
        [186, 163],
        [232, 107],
        [296, 86],
        [358, 99],
        [407, 140],
        [428, 191],
    ],
];
