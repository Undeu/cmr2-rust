use std::{collections::BTreeMap, sync::OnceLock};

use crate::gfx::{Color, GRAY, Rect, Vec2, WHITE, clear_background, color_u8, vec2};
use serde::Deserialize;

use super::{
    assets::{Assets, SERVICE},
    menu::{Action, CARS, PARTS, Page, Row, Selection, Settings},
    view::{Canvas, Frame, PORTRAIT_WIDTH, View},
};

// Clear, text and slider colors from the PC UI, with surface colors sampled
// from the championship capture where the installed art supplies the fill.
pub const BACKGROUND: Color = color_u8!(140, 150, 158, 255);
pub const TEXT: Color = color_u8!(79, 79, 79, 255);
pub const PANEL: Color = color_u8!(201, 214, 216, 255);
pub const ILLUSTRATION: Color = color_u8!(231, 235, 198, 255);
const HELP: Color = color_u8!(51, 56, 61, 255);
const PAGES: [Page; 6] = [
    Page::Weather,
    Page::Setup,
    Page::Parts,
    Page::ServiceStart,
    Page::ServiceSave,
    Page::ServiceExit,
];
fn row_layout() -> (Rect, f32) {
    if Canvas::portrait() {
        (Rect::new(24.0, 317.0, PORTRAIT_WIDTH - 48.0, 336.0), 28.0)
    } else {
        (Rect::new(343.0, 111.0, 273.0, 300.0), 24.0)
    }
}

pub fn contains(page: Page) -> bool {
    PAGES.contains(&page)
}

pub fn next(page: Page, direction: i32, setup_available: bool, championship: bool) -> Page {
    let mut index = PAGES
        .iter()
        .position(|&tab| tab == page)
        .expect("service page must exist in PAGES") as i32;
    loop {
        index = (index + direction).rem_euclid(PAGES.len() as i32);
        let tab = PAGES[index as usize];
        if (tab != Page::Setup || setup_available) && (tab != Page::ServiceSave || championship) {
            return tab;
        }
    }
}

pub fn label(page: Page, language: usize) -> &'static str {
    let labels = match page {
        Page::Weather => ["Info.", "Info.", "Info.", "Info.", "Info."],
        Page::Parts => [
            "Repairs",
            "Réparation",
            "Reparación",
            "Riparazioni",
            "Reparatur",
        ],
        Page::Setup => ["Setup", "Réglage", "Ajustes", "Assetto", "Setup"],
        Page::ServiceSave => ["Save", "Enreg.", "Guardar", "Salva", "Speichern"],
        Page::ServiceStart => ["Run", "Exécuter", "Salir", "Esegui", "Start"],
        Page::ServiceExit => ["End", "Fin", "Fin", "Fine", "Ende"],
        _ => unreachable!("service tab"),
    };
    labels[language]
}

pub fn resume_row(settings: &Settings) -> Row {
    Row::new(
        [
            "Resume stage",
            "Reprendre la spéciale",
            "Cargar tramo",
            "Riprendi prova",
            "Etappe laden",
        ][settings.language],
        settings
            .service_save
            .as_ref()
            .filter(|save| save.rally.resumable())
            .map(|_| Action::LoadService),
    )
}

fn tabs(
    widths: [f32; 6],
    championship: bool,
    portrait: bool,
    start_x: f32,
) -> impl Iterator<Item = (Page, Rect)> {
    let mut x = if portrait { 24.0 } else { start_x };
    PAGES
        .into_iter()
        .enumerate()
        .filter(move |(_, page)| *page != Page::ServiceSave || championship)
        .map(move |(i, page)| {
            let rect = Rect::new(
                x,
                if portrait { 22.0 } else { 28.0 },
                widths[i],
                if portrait { 36.0 } else { 24.0 },
            );
            x += widths[i];
            (page, rect)
        })
}

fn tab_layout(
    view: &View,
    c: &Canvas,
    language: usize,
    championship: bool,
) -> (Vec<(Page, Rect)>, f32) {
    let portrait = Canvas::portrait();
    let mut size = if portrait { 0.65 } else { 0.5 };
    let padding = 3.0;
    let total: f32 = PAGES
        .iter()
        .filter(|&&page| page != Page::ServiceSave || championship)
        .map(|&page| c.text_width(&view.service_regular, label(page, language), size) + padding)
        .sum();
    if portrait && total > PORTRAIT_WIDTH - 48.0 {
        let gaps = if championship { 6.0 } else { 5.0 } * padding;
        size *= (PORTRAIT_WIDTH - 48.0 - gaps) / (total - gaps);
    }
    let widths = PAGES
        .map(|page| c.text_width(&view.service_regular, label(page, language), size) + padding);
    (tabs(widths, championship, portrait, c.left_edge()).collect(), size)
}

pub fn tab_at(
    view: &View,
    language: usize,
    point: Vec2,
    setup_available: bool,
    championship: bool,
) -> Option<Page> {
    let c = Canvas::service();
    tab_layout(view, &c, language, championship)
        .0
        .into_iter()
        .find(|&(page, rect)| rect.contains(point) && (page != Page::Setup || setup_available))
        .map(|(page, _)| page)
}

pub fn row_at(point: Vec2, count: usize) -> Option<usize> {
    let (rows, height) = row_layout();
    if !rows.contains(point) {
        return None;
    }
    let row = ((point.y - rows.y) / height) as usize;
    (row < count).then_some(row)
}

#[derive(Clone, Debug, Deserialize)]
pub struct StageMeta {
    pub location: String,
    pub hour: String,
    pub length_km: String,
    pub surfaces: Vec<(String, u8)>,
    pub map_pos: [f32; 2],
    pub temp_c: i32,
    pub temp_frac: f32,
    pub forecast: [String; 3],
    #[serde(default)]
    pub par_time_s: Option<f32>,
}

fn stages_meta_db() -> &'static BTreeMap<String, Vec<StageMeta>> {
    static DB: OnceLock<BTreeMap<String, Vec<StageMeta>>> = OnceLock::new();
    DB.get_or_init(|| {
        serde_json::from_str(include_str!("../../data/stages_meta.json"))
            .expect("valid data/stages_meta.json")
    })
}

pub fn stage_meta(country_index: usize, stage_index: usize) -> Option<&'static StageMeta> {
    let (code, _) = super::menu::COUNTRIES.get(country_index)?;
    stages_meta_db().get(*code)?.get(stage_index)
}

fn surface_label<'a>(kind: &str, text: &'a [String]) -> &'a str {
    match kind {
        "gravel" => &text[0xd5],
        "tarmac" => &text[0xd4],
        "snow" => &text[0xd6],
        "sand" => &text[0xd7],
        _ => &text[0xd8], // mud
    }
}

pub fn draw_portrait(
    view: &View,
    assets: &mut Assets,
    frame: &Frame<'_>,
    car_state: &crate::drive::PersistentCarState,
    repair_selection: &[bool; crate::drive::damage::PART_COUNT],
) -> crate::Result<()> {
    clear_background(BACKGROUND);
    let c = Canvas::responsive();
    let portrait = Canvas::portrait();
    let (rows, row_height) = row_layout();
    draw_tabs(view, &c, frame);
    if matches!(
        frame.page,
        Page::ServiceStart | Page::ServiceExit | Page::ServiceSave
    ) {
        let text = &frame.text.service;
        let message = match frame.page {
            Page::ServiceExit => 0x133,
            Page::ServiceSave => 0x132,
            _ => 0x131,
        };
        c.centered(
            &view.service_regular,
            &text[message],
            216.0,
            310.0,
            0.65,
            TEXT,
        );
        if frame.page != Page::ServiceStart {
            for (i, row) in frame.rows.iter().enumerate() {
                rule_row(
                    view,
                    assets,
                    &c,
                    &row.label,
                    Rect::new(70.0, 350.0 + i as f32 * 36.0, 292.0, 36.0),
                    i,
                    frame.selection,
                    frame.time,
                )?;
            }
        }
        return Ok(());
    }
    let rally = frame.rally;
    let language = frame.config.language;
    let stage = format!(
        "{} / {} {:02}",
        frame.text.menu[0x27 + rally.country],
        frame.text.menu[0x31],
        rally.stage + 1,
    );
    c.text(&view.service_regular, &stage, 24.0, 77.0, 0.94, HELP);
    let car = &frame.text.menu[CARS[rally.car].2[rally.livery]];
    let car_width = (rows.right() - 42.0 - view.service_regular.width(&stage) * 0.94).max(80.0);
    c.right(
        &view.service_regular,
        car,
        rows.right(),
        77.0,
        (car_width / view.service_regular.width(car).max(1.0)).min(0.80),
        HELP,
    );
    let preview = if portrait {
        Rect::new(24.0, 104.0, rows.w, 192.0)
    } else {
        Rect::new(24.0, rows.y, 305.0, 300.0)
    };
    c.rect(preview, BACKGROUND);
    let cursor = c.pointer();
    for (index, row) in frame.rows.iter().enumerate() {
        let rect = Rect::new(
            rows.x,
            rows.y + index as f32 * row_height,
            rows.w,
            row_height - 2.0,
        );
        let selected = index == frame.selection;
        c.rect(
            Rect::new(rect.x, rect.y, rect.w, 0.4),
            if selected { WHITE } else { TEXT },
        );
        if selected || rect.contains(cursor) {
            c.rect(Rect::new(rect.x, rect.y, 3.0, rect.h), WHITE);
        }
        let tint = if !rally.playable()
            && matches!(frame.page, Page::ServiceStart | Page::ServiceSave)
            && row.action.is_none()
        {
            GRAY
        } else {
            TEXT
        };
        c.text(
            &view.service_regular,
            &row.label,
            rect.x + 12.0,
            rect.y + 2.0,
            0.74,
            tint,
        );
        if frame.page == Page::Weather && index == rally.weather {
            c.right(
                &view.service_small,
                &["Selected", "Choisie", "Elegido", "Scelto", "Gewählt"][language],
                rect.right() - 9.0,
                rect.y + 3.0,
                0.76,
                TEXT,
            );
        }
    }

    if frame.page == Page::Parts {
        let index = frame.selection;
        let part = assets.texture(SERVICE, &format!("{}.tga", PARTS[index + 1]))?;
        let art = Rect::new(preview.x + 17.0, preview.y + 12.0, 271.0, 129.0);
        c.rect(art, ILLUSTRATION);
        c.sprite(
            &part,
            Rect::new(art.x + 13.0, art.y + 3.0, 245.0, 122.5),
            WHITE,
        );
        c.text(
            &view.service_regular,
            &frame.rows[index].label,
            41.0,
            art.bottom() + 10.0,
            0.90,
            TEXT,
        );
        let part_idx = (index + 1).min(crate::drive::damage::PART_COUNT - 1);
        let part_id = crate::drive::damage::PartId::ALL[part_idx];
        let damage_pct = car_state.damage.percent(part_id);
        let repair_mins = car_state.damage.repair_minutes(part_id);
        let selected_for_repair = repair_selection[part_idx];
        let status_text = if repair_mins == 0 {
            [
                "No repairs needed",
                "Aucune réparation nécessaire",
                "Sin reparaciones",
                "Nessuna riparazione",
                "Keine Reparaturen nötig",
            ][language]
                .to_owned()
        } else {
            let mark = if selected_for_repair { "[X] " } else { "[ ] " };
            format!("{mark}{damage_pct}%  ({repair_mins} min)")
        };
        c.text(
            &view.service_regular,
            &status_text,
            41.0,
            art.bottom() + 31.0,
            0.75,
            TEXT,
        );
    } else {
        if let Ok(map) = assets.texture(
            &rally.service_pack(),
            &if frame.page == Page::Weather && !frame.service_zoom {
                "mainmap.tga".to_owned()
            } else {
                format!("{}.tga", rally.stage_name(rally.stage))
            },
        ) {
            let size = if portrait { 176.0 } else { 224.0 };
            c.sprite(&map, Rect::new(42.0, preview.y + 8.0, size, size), WHITE);
        }
        if matches!(frame.page, Page::Weather | Page::ServiceStart) {
            let index = if frame.page == Page::Weather {
                frame.selection
            } else {
                rally.weather
            };
            let icon = [
                "cloudy", "bright", "clear", "cloudy", "drizzle", "rain", "storm", "snow",
                "sshower", "blizzard",
            ][index];
            let texture = assets.texture(SERVICE, &format!("{icon}.tga"))?;
            let (x, y) = if portrait {
                (251.0, 165.0)
            } else {
                (238.0, 329.0)
            };
            c.sprite(&texture, Rect::new(x, y, 64.0, 64.0), WHITE);
            c.text(
                &view.service_regular,
                &frame.text.menu[0x156 + index],
                if portrait { x } else { 42.0 },
                if portrait { y + 72.0 } else { 359.0 },
                0.85,
                TEXT,
            );
            if frame.page == Page::ServiceStart
                && let Some((datetime, locale)) = stage_schedule_briefing(rally)
            {
                let bx = if portrait { 42.0 } else { 42.0 };
                let by = if portrait { 359.0 } else { 382.0 };
                c.text(&view.service_small, &datetime, bx, by, 0.62, TEXT);
                c.text(&view.service_small, &locale, bx, by + 16.0, 0.58, TEXT);
            }
        }
    }

    let help = frame.message.unwrap_or_else(|| {
        if !rally.playable() {
            [
                "Stage unavailable",
                "Épreuve indisponible",
                "Tramo no disponible",
                "Prova non disponibile",
                "Etappe nicht verfügbar",
            ][language]
        } else if frame.page == Page::ServiceSave {
            [
                "Resume from the Rally menu",
                "Reprise depuis le menu Rallye",
                "Reanuda desde el menú Rally",
                "Riprendi dal menu Rally",
                "Fortsetzen im Rallye-Menü",
            ][language]
        } else {
            [
                "Left / Right: tabs    Up / Down: list    Enter: confirm",
                "Gauche / Droite : onglets    Haut / Bas : liste    Entrée : valider",
                "Izq. / Der.: pestañas    Arriba / Abajo: lista    Intro: confirmar",
                "Sinistra / Destra: schede    Su / Giù: elenco    Invio: conferma",
                "Links / Rechts: Reiter    Hoch / Runter: Liste    Eingabe: bestätigen",
            ][language]
        }
    });
    let help = help.split('^').next().unwrap_or_default();
    c.text(
        &view.service_small,
        help,
        24.0,
        if portrait { 677.0 } else { 438.0 },
        ((rows.right() - 24.0) / view.service_small.width(help).max(1.0)).min(0.86),
        HELP,
    );
    Ok(())
}

/// The supplied 30 fps PC recording measures a 0.60 s sinusoidal cycle,
/// from white to approximately RGB 128, shared by text, edges and icons.
pub fn selection_tint(time: f32) -> Color {
    let level = (191.5 + 63.5 * (std::f32::consts::TAU * time / 0.6).cos()) / 255.0;
    Color::new(level, level, level, 1.0)
}

fn row_boundary_tint(boundary: usize, selected: usize, time: f32) -> Color {
    if boundary == selected || selected.checked_add(1) == Some(boundary) {
        selection_tint(time)
    } else {
        TEXT
    }
}

pub fn row_edges(c: &Canvas, rect: Rect, index: usize, selected: usize, time: f32) {
    // Neighbouring rows share the same boundary colour, irrespective of draw order.
    for (boundary, y) in [(index, rect.y), (index + 1, rect.bottom())] {
        let tint = row_boundary_tint(boundary, selected, time);
        c.hairline(Rect::new(rect.x, y, rect.w, 0.3), tint);
    }
}

pub fn draw_tabs(view: &View, c: &Canvas, frame: &Frame<'_>) {
    let (tabs, size) = tab_layout(view, c, frame.config.language, frame.rally.mode == 0x0c);
    let tint = selection_tint(frame.time);
    let height = c.text_height(&view.service_regular, "Réglage", size);
    for (page, rect) in &tabs {
        c.text(
            &view.service_regular,
            label(*page, frame.config.language),
            rect.x,
            rect.center().y - height * 0.5,
            size,
            if *page == frame.page { tint } else { TEXT },
        );
    }
    for adjacent in tabs.windows(2) {
        let active = adjacent.iter().any(|(page, _)| *page == frame.page);
        let rect = adjacent[0].1;
        c.hairline(
            Rect::new(rect.right() - 1.5, rect.y, 0.25, rect.h),
            if active { tint } else { TEXT },
        );
    }
    if !Canvas::portrait() {
        let right_col = c.right_edge() - 162.0;
        let pilot = format!("{} 1", frame.text.service[0x4a]);
        let y = 40.0 - height * 0.5;
        c.text(&view.service_regular, &pilot, right_col, y, size, TEXT);
        let x = right_col + c.text_width(&view.service_regular, &pilot, size) + 2.0;
        c.hairline(Rect::new(x, 28.0, 0.25, 24.0), TEXT);
        c.text(
            &view.service_regular,
            frame.config.pilot().unwrap_or(""),
            x + 2.0,
            y,
            size,
            TEXT,
        );
    }
}

pub fn page_row_at(page: Page, point: Vec2, count: usize) -> Option<usize> {
    if Canvas::portrait() {
        if matches!(page, Page::ServiceExit | Page::ServiceSave) {
            let row = ((point.y - 350.0) / 36.0).floor();
            return (point.x >= 70.0 && point.x < 362.0 && row >= 0.0 && row < count as f32)
                .then_some(row as usize);
        }
        return row_at(point, count);
    }
    let c = Canvas::service();
    let right_col = c.right_edge() - 162.0;
    let center_x = c.width() * 0.5 - 81.0;
    let (x, y, width, height) = match page {
        Page::Parts => (right_col, 170.0, 162.0, 24.0),
        Page::ServiceSave => (center_x, 240.0, 162.0, 24.0),
        Page::Weather => return None,
        Page::ServiceExit => (center_x, 214.0, 162.0, 24.0),
        _ => return None,
    };
    let rect = Rect::new(x, y, width, height * count as f32);
    rect.contains(point)
        .then_some(((point.y - y) / height) as usize)
}

pub fn rule_row(
    view: &View,
    assets: &mut Assets,
    c: &Canvas,
    label: &str,
    rect: Rect,
    index: usize,
    selected: usize,
    time: f32,
) -> crate::Result<()> {
    let tint = if index == selected {
        selection_tint(time)
    } else {
        TEXT
    };
    row_edges(c, rect, index, selected, time);
    let arrow = assets.texture(SERVICE, "ar_640d.tga")?;
    c.sprite(&arrow, Rect::new(rect.x, rect.y + 5.0, 11.0, 14.0), tint);
    c.text(
        &view.service_regular,
        label,
        rect.x + 20.0,
        rect.y + 7.0,
        ((rect.w - 25.0) / view.service_regular.width(label).max(1.0)).min(0.5),
        tint,
    );
    Ok(())
}

pub fn paragraph(view: &View, c: &Canvas, lines: &[String], x: f32, y: f32, width: f32) {
    let scale = lines
        .iter()
        .map(|line| width / view.service_small.width(line).max(1.0))
        .fold(0.5_f32, f32::min);
    for (i, line) in lines.iter().enumerate() {
        c.text(
            &view.service_small,
            line,
            x,
            y + i as f32 * 14.0,
            scale,
            TEXT,
        );
    }
}

fn stage_schedule_briefing(rally: &super::menu::Selection) -> Option<(String, String)> {
    let (code, _) = super::menu::COUNTRIES.get(rally.country)?;
    let entry = crate::drive::championship_calendar::ChampionshipCalendar::wrc_2000()
        .stage_by_code(code, (rally.stage + 1) as u8)?;
    Some((
        format!("{}  {}", entry.stage.date, entry.stage.local_time),
        entry.stage.locale.clone(),
    ))
}

pub enum WeatherHit {
    ToggleZoom,
    PreviewStage(usize),
}

pub fn weather_map_rect(c: &Canvas) -> Rect {
    let left = c.left_edge();
    let right_col = c.right_edge() - 162.0;
    let map_w = (right_col - left - 110.0).clamp(256.0, 340.0);
    Rect::new(left, 114.0, map_w, 246.0)
}

pub fn weather_stage_row_rect(c: &Canvas, idx: usize) -> Rect {
    let right_col = c.right_edge() - 162.0;
    Rect::new(right_col, 292.0 + idx as f32 * 24.0, 162.0, 24.0)
}

pub fn weather_hit(c: &Canvas, point: Vec2, rally: &Selection) -> Option<WeatherHit> {
    if weather_map_rect(c).contains(point) {
        return Some(WeatherHit::ToggleZoom);
    }
    if rally.is_multi_stage() {
        let pair_start = (rally.stage / 2) * 2;
        let stages = rally.rally_stages();
        let pair: Vec<usize> = stages
            .iter()
            .copied()
            .filter(|&s| s >= pair_start && s < pair_start + 2)
            .collect();
        for (idx, &stage_idx) in pair.iter().enumerate() {
            if weather_stage_row_rect(c, idx).contains(point) {
                return Some(WeatherHit::PreviewStage(stage_idx));
            }
        }
    } else if weather_stage_row_rect(c, 0).contains(point) {
        return Some(WeatherHit::ToggleZoom);
    }
    None
}

pub fn draw(
    view: &View,
    assets: &mut Assets,
    frame: &Frame<'_>,
    car_state: &crate::drive::PersistentCarState,
    repair_selection: &[bool; crate::drive::damage::PART_COUNT],
) -> crate::Result<()> {
    if Canvas::portrait() {
        return draw_portrait(view, assets, frame, car_state, repair_selection);
    }
    clear_background(BACKGROUND);
    let c = Canvas::service();
    let left = c.left_edge();
    let right_col = c.right_edge() - 162.0;
    let center_x = c.width() * 0.5;
    draw_tabs(view, &c, frame);
    let text = &frame.text.service;
    match frame.page {
        Page::ServiceStart => {
            c.centered(&view.service_regular, &text[0x131], center_x, 231.0, 0.5, TEXT);
            if let Some((datetime, locale)) = stage_schedule_briefing(frame.rally) {
                c.centered(&view.service_small, &datetime, center_x, 258.0, 0.55, TEXT);
                c.centered(&view.service_small, &locale, center_x, 276.0, 0.52, TEXT);
            }
        }
        Page::ServiceSave => {
            c.centered(&view.service_regular, &text[0x132], center_x, 215.0, 0.5, TEXT);
            for (i, row) in frame.rows.iter().enumerate() {
                rule_row(
                    view,
                    assets,
                    &c,
                    &row.label,
                    Rect::new(center_x - 81.0, 240.0 + i as f32 * 24.0, 162.0, 24.0),
                    i,
                    frame.selection,
                    frame.time,
                )?;
            }
        }
        Page::ServiceExit => {
            c.text(
                &view.service_regular,
                &text[0x133],
                center_x - 81.0,
                190.0,
                0.5,
                TEXT,
            );
            for (i, row) in frame.rows.iter().enumerate() {
                rule_row(
                    view,
                    assets,
                    &c,
                    &row.label,
                    Rect::new(center_x - 81.0, 214.0 + i as f32 * 24.0, 162.0, 24.0),
                    i,
                    frame.selection,
                    frame.time,
                )?;
            }
        }
        Page::Weather => {
            let rally = frame.rally;
            let pack = rally.service_pack();
            let shown_stage = if rally.is_multi_stage() {
                frame.service_preview_stage
            } else {
                rally.stage
            };
            let map = weather_map_rect(&c);
            let main = assets.texture(&pack, "mainmap.tga")?;
            let meta = stage_meta(rally.country, shown_stage);
            let (nx, ny) = meta.map_or((0.50_f32, 0.50_f32), |m| (m.map_pos[0], m.map_pos[1]));
            let t = frame.service_zoom_t.clamp(0.0, 1.0);
            let ease = t * t * (3.0 - 2.0 * t);
            let orange = color_u8!(255, 82, 0, 255);
            let green_bg = color_u8!(164, 210, 173, 255);
            if ease <= 0.001 {
                c.sprite(&main, map, WHITE);
                if rally.country == 0 && shown_stage < 10 {
                    c.rect(
                        Rect::new(map.x + nx * map.w, map.y + ny * map.h, 10.0, 9.0),
                        orange,
                    );
                }
            } else if ease < 0.60 {
                // Phase 1 of PC zoom animation: crop-zoom into `mainmap` and expand orange stage square.
                let u = ease / 0.60;
                let tw = main.width();
                let th = main.height();
                let zoom = 1.0 + u * 2.4;
                let src_w = tw / zoom;
                let src_h = th / zoom;
                let src_x = (nx * tw - src_w * 0.5).clamp(0.0, (tw - src_w).max(0.0));
                let src_y = (ny * th - src_h * 0.5).clamp(0.0, (th - src_h).max(0.0));
                c.crop(&main, map, Rect::new(src_x, src_y, src_w, src_h), WHITE);
                let mx = (map.x + nx * map.w) + (map.x - (map.x + nx * map.w)) * u;
                let my = (map.y + ny * map.h) + (map.y - (map.y + ny * map.h)) * u;
                let mw = 10.0 + (map.w - 10.0) * u;
                let mh = 9.0 + (map.h - 9.0) * u;
                c.rect(
                    Rect::new(mx, my, mw, mh),
                    Color::new(orange.r, orange.g, orange.b, 0.85),
                );
            } else {
                // Phase 2: reveal green stage detail panel with weather forecast & minimap.
                let v = ((ease - 0.60) / 0.40).clamp(0.0, 1.0);
                let route =
                    assets.texture(&pack, &format!("{}.tga", rally.stage_name(shown_stage)))?;
                let bg = Color::new(
                    orange.r + (green_bg.r - orange.r) * v,
                    orange.g + (green_bg.g - orange.g) * v,
                    orange.b + (green_bg.b - orange.b) * v,
                    1.0,
                );
                c.rect(map, bg);
                let fade = Color::new(1.0, 1.0, 1.0, v);
                let text_fade = Color::new(TEXT.r, TEXT.g, TEXT.b, v);
                c.sprite(&route, Rect::new(map.x, map.y + 18.0, 180.0, 218.0), fade);
                c.sprite(
                    &main,
                    Rect::new(map.right() - 72.0, map.y + 10.0, 62.0, 58.0),
                    fade,
                );
                c.text(
                    &view.service_small,
                    &text[0x136],
                    map.x + 13.0,
                    130.0,
                    0.5,
                    text_fade,
                );
                let second_of_pair = shown_stage % 2 == 1;
                let box_x = if second_of_pair {
                    map.x + 69.0
                } else {
                    map.x + 13.0
                };
                c.rect(
                    Rect::new(box_x, 141.0, 112.0, 40.0),
                    Color::new(123.0 / 255.0, 157.0 / 255.0, 132.0 / 255.0, v),
                );
                let default_forecast = ["clear", "clear", "clear"];
                for i in 0..3 {
                    let icon = meta
                        .map(|m| m.forecast[i].as_str())
                        .unwrap_or(default_forecast[i]);
                    let ix = map.x + 23.0 + i as f32 * 56.0;
                    c.sprite(
                        &assets.texture(SERVICE, &format!("{icon}.tga"))?,
                        Rect::new(ix, 151.0, 18.0, 18.0),
                        fade,
                    );
                    if i < 2 {
                        c.sprite(
                            &assets.texture(SERVICE, "arrow.tga")?,
                            Rect::new(ix + 31.0, 158.0, 8.0, 7.0),
                            Color::new(0.0, 0.0, 0.0, v),
                        );
                    }
                }
                if rally.country == 0 && shown_stage < 10 {
                    c.rect(
                        Rect::new(
                            map.right() - 72.0 + nx * 62.0,
                            map.y + 10.0 + ny * 58.0,
                            4.0,
                            4.0,
                        ),
                        Color::new(orange.r, orange.g, orange.b, v),
                    );
                }
            }
            let icon_col_x = map.right() + 26.0;
            for (i, icon) in ["bright", "clear", "cloudy", "drizzle", "rain", "storm"]
                .iter()
                .enumerate()
            {
                let y = 114.0 + i as f32 * 47.0;
                c.sprite(
                    &assets.texture(SERVICE, &format!("{icon}.tga"))?,
                    Rect::new(icon_col_x - 12.0, y - 5.0, 25.0, 25.0),
                    WHITE,
                );
                c.centered(
                    &view.service_small,
                    &text[0x9d + i],
                    icon_col_x,
                    y + 24.0,
                    0.5,
                    TEXT,
                );
            }
            c.line(vec2(map.x, map.y), vec2(map.right(), map.y), 0.3, TEXT);
            c.line(
                vec2(map.x, map.bottom()),
                vec2(map.right(), map.bottom()),
                0.3,
                TEXT,
            );
            c.line(vec2(map.x, map.y), vec2(map.x, map.bottom()), 0.3, TEXT);
            c.line(
                vec2(map.right(), map.y),
                vec2(map.right(), map.bottom()),
                0.3,
                TEXT,
            );
            for (i, rgb) in [
                [151, 193, 202],
                [161, 199, 190],
                [178, 200, 166],
                [192, 201, 146],
                [206, 204, 127],
                [221, 208, 111],
                [233, 193, 87],
                [241, 176, 61],
                [247, 158, 36],
                [253, 143, 15],
                [255, 128, 0],
            ]
            .iter()
            .enumerate()
            {
                c.rect(
                    Rect::new(map.x + i as f32 * map.w / 11.0, 367.0, map.w / 11.0, 12.0),
                    Color::from_rgba(rgb[0], rgb[1], rgb[2], 255),
                );
            }
            if let Some(m) = meta {
                let temp_str = format!("{}°c", m.temp_c);
                c.centered(
                    &view.service_regular,
                    &temp_str,
                    map.x + map.w * m.temp_frac,
                    369.0,
                    0.5,
                    TEXT,
                );
            }
            paragraph(
                view,
                &c,
                &text[0xd9 + rally.country * 4..0xdd + rally.country * 4],
                left,
                404.0,
                map.w + 48.0,
            );
            let banner = assets.texture(
                &pack,
                &format!("b{}.tga", super::menu::COUNTRIES[rally.country].0),
            )?;
            c.sprite(&banner, Rect::new(right_col, 111.0, 84.0, 57.0), WHITE);
            if rally.is_single_rally() {
                let total = rally.rally_stages().len().max(1);
                let day = shown_stage / 4 + 1;
                let day_lbl = if frame.config.language == 1 {
                    format!("Jour {day}")
                } else {
                    format!("Day {day}")
                };
                let stage_lbl = format!(
                    "{} {} {} {}",
                    text[0x9b],
                    shown_stage + 1,
                    if frame.config.language == 1 { "de" } else { "of" },
                    total
                );
                c.text(&view.service_regular, &day_lbl, right_col, 180.0, 0.5, TEXT);
                let sep_x = right_col + c.text_width(&view.service_regular, &day_lbl, 0.5) + 4.0;
                c.hairline(Rect::new(sep_x, 174.0, 0.5, 22.0), TEXT);
                c.text(
                    &view.service_regular,
                    &stage_lbl,
                    sep_x + 4.0,
                    180.0,
                    0.5,
                    TEXT,
                );
            } else {
                c.text(
                    &view.service_regular,
                    &format!("{} {}", text[0x9b], shown_stage + 1),
                    right_col,
                    180.0,
                    0.5,
                    TEXT,
                );
            }
            if let Some(m) = meta {
                let mut lines = vec![
                    format!("{}: {}", text[0xff], m.location),
                    format!("{}: {}", text[0xfb], m.hour),
                    format!("{}: {}", text[0xfc], m.length_km),
                    format!("{}:", text[0xfd]),
                ];
                for (kind, pct) in &m.surfaces {
                    lines.push(format!("{pct}% {}", surface_label(kind, text)));
                }
                for (i, line) in lines.iter().enumerate() {
                    c.text(
                        &view.service_small,
                        line,
                        right_col,
                        203.0 + i as f32 * 14.0,
                        0.5,
                        TEXT,
                    );
                }
            } else {
                c.text(
                    &view.service_small,
                    &rally.stage_name(shown_stage),
                    right_col,
                    203.0,
                    0.5,
                    TEXT,
                );
            }
            if rally.is_multi_stage() {
                let pair_start = (rally.stage / 2) * 2;
                let stages = rally.rally_stages();
                let pair: Vec<usize> = stages
                    .iter()
                    .copied()
                    .filter(|&s| s >= pair_start && s < pair_start + 2)
                    .collect();
                for (idx, &stage_idx) in pair.iter().enumerate() {
                    let selected_idx = pair
                        .iter()
                        .position(|&s| s == shown_stage)
                        .unwrap_or(0);
                    rule_row(
                        view,
                        assets,
                        &c,
                        &format!("{} {}", text[0x9b], stage_idx + 1),
                        weather_stage_row_rect(&c, idx),
                        idx,
                        selected_idx,
                        frame.time,
                    )?;
                }
            } else {
                rule_row(
                    view,
                    assets,
                    &c,
                    &format!("{} {}", text[0x9b], rally.stage + 1),
                    Rect::new(right_col, 292.0, 162.0, 24.0),
                    0,
                    if frame.service_zoom { 0 } else { usize::MAX },
                    frame.time,
                )?;
            }
            c.text(&view.service_small, &text[0x13e], right_col, 373.0, 0.5, TEXT);
        }
        Page::Parts => {
            // The model and lower technical panel are rendered by SetupView.
            for (i, row) in frame.rows.iter().enumerate() {
                rule_row(
                    view,
                    assets,
                    &c,
                    &row.label,
                    Rect::new(right_col, 170.0 + i as f32 * 24.0, 162.0, 24.0),
                    i,
                    frame.selection,
                    frame.time,
                )?;
            }
        }
        _ => {}
    }
    if let Some(message) = frame.message {
        c.centered(
            &view.service_small,
            message.split('^').next().unwrap_or_default(),
            center_x,
            464.0,
            0.5,
            TEXT,
        );
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn single_stage_service_follows_the_pc_tabs_without_a_save_tab() {
        let expected = [
            Page::Weather,
            Page::Setup,
            Page::Parts,
            Page::ServiceStart,
            Page::ServiceExit,
        ];
        for i in 0..expected.len() {
            assert_eq!(
                next(expected[i], 1, true, false),
                expected[(i + 1) % expected.len()]
            );
            assert_eq!(
                next(expected[i], -1, true, false),
                expected[(i + expected.len() - 1) % expected.len()]
            );
        }
        assert_eq!(Page::ServiceExit.initial(), 1);
    }

    #[test]
    fn championship_keeps_save_and_unavailable_setup_is_skipped() {
        assert_eq!(next(Page::ServiceStart, 1, true, true), Page::ServiceSave);
        assert_eq!(next(Page::Weather, 1, false, false), Page::Parts);
        for championship in [false, true] {
            let visible: Vec<_> =
                tabs([19.0, 33.0, 43.0, 37.0, 27.0, 19.0], championship, false, 28.0).collect();
            for pair in visible.windows(2) {
                assert!(pair[0].1.right() <= pair[1].1.x);
            }
            assert_eq!(
                visible.iter().any(|(page, _)| *page == Page::ServiceSave),
                championship
            );
        }
    }
    #[test]
    fn selected_row_keeps_both_shared_edges_in_the_same_pulse() {
        for selected in 0..7 {
            for time in [0.0, 0.15, 0.3, 0.6] {
                assert_eq!(
                    row_boundary_tint(selected, selected, time),
                    selection_tint(time)
                );
                assert_eq!(
                    row_boundary_tint(selected + 1, selected, time),
                    selection_tint(time)
                );
                assert_eq!(row_boundary_tint(selected + 2, selected, time), TEXT);
            }
        }
        assert!((selection_tint(0.0).r - 1.0).abs() < 0.001);
        assert!((selection_tint(0.3).r - 128.0 / 255.0).abs() < 0.001);
        assert!((selection_tint(0.6).r - selection_tint(0.0).r).abs() < 0.001);
    }

    #[test]
    fn weather_hit_matches_map_and_stage_row_rects() {
        let c = Canvas::service();
        let map = weather_map_rect(&c);
        assert!(map.w >= 256.0 && map.h == 246.0);
        let single_stage = Selection::default();
        assert!(matches!(
            weather_hit(&c, map.center(), &single_stage),
            Some(WeatherHit::ToggleZoom)
        ));
        let row0 = weather_stage_row_rect(&c, 0);
        assert!(matches!(
            weather_hit(&c, row0.center(), &single_stage),
            Some(WeatherHit::ToggleZoom)
        ));
        let rally = Selection {
            mode: 0x0d,
            country: 0,
            stage: 0,
            ..Selection::default()
        };
        let row1 = weather_stage_row_rect(&c, 1);
        assert!(matches!(
            weather_hit(&c, row1.center(), &rally),
            Some(WeatherHit::PreviewStage(1))
        ));
    }

    #[test]
    fn stages_meta_covers_all_eight_countries_and_fixes_kuopio() {
        for (country_idx, &(code, stage_count)) in super::super::menu::COUNTRIES.iter().enumerate()
        {
            for stage_idx in 0..stage_count {
                let meta = stage_meta(country_idx, stage_idx)
                    .unwrap_or_else(|| panic!("missing metadata for {code} stage {}", stage_idx + 1));
                assert!(!meta.location.is_empty());
                assert!(!meta.surfaces.is_empty());
            }
        }
        assert_eq!(stage_meta(0, 1).unwrap().location, "Kuopio");
    }
}
