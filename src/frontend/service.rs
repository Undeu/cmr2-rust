use macroquad::prelude::*;

use super::{
    assets::{Assets, SERVICE},
    menu::{Action, CARS, PARTS, Page, Row, Settings},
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
    let mut index = PAGES.iter().position(|&tab| tab == page).unwrap() as i32;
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
) -> impl Iterator<Item = (Page, Rect)> {
    let mut x = if portrait { 24.0 } else { 28.0 };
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
    (tabs(widths, championship, portrait).collect(), size)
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

pub fn draw_portrait(view: &View, assets: &mut Assets, frame: &Frame<'_>) -> crate::Result<()> {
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
        c.text(
            &view.service_regular,
            &[
                "No repairs needed",
                "Aucune réparation nécessaire",
                "Sin reparaciones",
                "Nessuna riparazione",
                "Keine Reparaturen nötig",
            ][language],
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
        let pilot = format!("{} 1", frame.text.service[0x4a]);
        let y = 40.0 - height * 0.5;
        c.text(&view.service_regular, &pilot, 450.0, y, size, TEXT);
        let x = 450.0 + c.text_width(&view.service_regular, &pilot, size) + 2.0;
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
    let (x, y, width, height) = match page {
        Page::Parts => (450.0, 170.0, 162.0, 24.0),
        Page::ServiceSave => (240.0, 240.0, 162.0, 24.0),
        Page::Weather => return None,
        Page::ServiceExit => (240.0, 214.0, 162.0, 24.0),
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

pub fn draw(view: &View, assets: &mut Assets, frame: &Frame<'_>) -> crate::Result<()> {
    if Canvas::portrait() {
        return draw_portrait(view, assets, frame);
    }
    clear_background(BACKGROUND);
    let c = Canvas::service();
    draw_tabs(view, &c, frame);
    let text = &frame.text.service;
    match frame.page {
        Page::ServiceStart => {
            c.centered(&view.service_regular, &text[0x131], 320.0, 231.0, 0.5, TEXT);
        }
        Page::ServiceSave => {
            c.centered(&view.service_regular, &text[0x132], 320.0, 215.0, 0.5, TEXT);
            for (i, row) in frame.rows.iter().enumerate() {
                rule_row(
                    view,
                    assets,
                    &c,
                    &row.label,
                    Rect::new(240.0, 240.0 + i as f32 * 24.0, 162.0, 24.0),
                    i,
                    frame.selection,
                    frame.time,
                )?;
            }
        }
        Page::ServiceExit => {
            c.text(&view.service_regular, &text[0x133], 240.0, 190.0, 0.5, TEXT);
            for (i, row) in frame.rows.iter().enumerate() {
                rule_row(
                    view,
                    assets,
                    &c,
                    &row.label,
                    Rect::new(240.0, 214.0 + i as f32 * 24.0, 162.0, 24.0),
                    i,
                    frame.selection,
                    frame.time,
                )?;
            }
        }
        Page::Weather => {
            let rally = frame.rally;
            let pack = rally.service_pack();
            let map = Rect::new(28.0, 114.0, 256.0, 246.0);
            let main = assets.texture(&pack, "mainmap.tga")?;
            if frame.service_zoom {
                let route =
                    assets.texture(&pack, &format!("{}.tga", rally.stage_name(rally.stage)))?;
                c.rect(map, color_u8!(164, 210, 173, 255));
                c.sprite(&route, Rect::new(map.x, map.y, 170.67, 218.0), WHITE);
                c.sprite(&main, Rect::new(216.0, 124.0, 59.0, 57.0), WHITE);
                c.text(&view.service_small, &text[0x136], 41.0, 130.0, 0.5, TEXT);
                c.rect(
                    Rect::new(41.0, 141.0, 98.0, 40.0),
                    color_u8!(123, 157, 132, 255),
                );
                for (icon, x) in [("bright", 51.0), ("clear", 112.0)] {
                    c.sprite(
                        &assets.texture(SERVICE, &format!("{icon}.tga"))?,
                        Rect::new(x, 151.0, 18.0, 18.0),
                        WHITE,
                    );
                }
                c.sprite(
                    &assets.texture(SERVICE, "arrow.tga")?,
                    Rect::new(86.0, 158.0, 8.0, 7.0),
                    BLACK,
                );
            } else {
                c.sprite(&main, map, WHITE);
            }
            // Measured position for the Finland 1 reference.
            // Finland 1 reference: Mikkeli, southeast of the country map.
            if rally.country == 0 && rally.stage == 0 {
                let marker = if frame.service_zoom {
                    Rect::new(250.0, 158.0, 4.0, 4.0)
                } else {
                    Rect::new(176.0, 267.0, 10.0, 9.0)
                };
                c.rect(marker, color_u8!(255, 82, 0, 255));
            }
            for (i, icon) in ["bright", "clear", "cloudy", "drizzle", "rain", "storm"]
                .iter()
                .enumerate()
            {
                let y = 114.0 + i as f32 * 47.0;
                c.sprite(
                    &assets.texture(SERVICE, &format!("{icon}.tga"))?,
                    Rect::new(298.0, y - 5.0, 25.0, 25.0),
                    WHITE,
                );
                c.centered(
                    &view.service_small,
                    &text[0x9d + i],
                    310.0,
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
                    Rect::new(28.0 + i as f32 * 256.0 / 11.0, 367.0, 256.0 / 11.0, 12.0),
                    Color::from_rgba(rgb[0], rgb[1], rgb[2], 255),
                );
            }
            if rally.country == 0 {
                c.text(&view.service_regular, "6°c", 117.0, 369.0, 0.5, TEXT);
            }
            paragraph(
                view,
                &c,
                &text[0xd9 + rally.country * 4..0xdd + rally.country * 4],
                28.0,
                404.0,
                330.0,
            );
            let banner = assets.texture(
                &pack,
                &format!("b{}.tga", super::menu::COUNTRIES[rally.country].0),
            )?;
            c.sprite(&banner, Rect::new(450.0, 111.0, 84.0, 57.0), WHITE);
            c.text(
                &view.service_regular,
                &format!("{} {}", text[0x9b], rally.stage + 1),
                450.0,
                180.0,
                0.5,
                TEXT,
            );
            if rally.country == 0 && rally.stage == 0 {
                for (i, line) in [
                    format!("{}: Mikkeli", text[0xff]),
                    format!("{}: 06.00", text[0xfb]),
                    format!("{}: 5.0km", text[0xfc]),
                    format!("{}:", text[0xfd]),
                    format!("80% {}", text[0xd5]),
                    format!("20% {}", text[0xd8]),
                ]
                .iter()
                .enumerate()
                {
                    c.text(
                        &view.service_small,
                        line,
                        450.0,
                        203.0 + i as f32 * 14.0,
                        0.5,
                        TEXT,
                    );
                }
            } else {
                c.text(
                    &view.service_small,
                    &rally.stage_name(rally.stage),
                    450.0,
                    203.0,
                    0.5,
                    TEXT,
                );
            }
            rule_row(
                view,
                assets,
                &c,
                &format!("{} {}", text[0x9b], rally.stage + 1),
                Rect::new(450.0, 292.0, 162.0, 24.0),
                0,
                if frame.service_zoom { 0 } else { usize::MAX },
                frame.time,
            )?;
            c.text(&view.service_small, &text[0x13e], 450.0, 373.0, 0.5, TEXT);
        }
        Page::Parts => {
            // The model and lower technical panel are rendered by SetupView.
            for (i, row) in frame.rows.iter().enumerate() {
                rule_row(
                    view,
                    assets,
                    &c,
                    &row.label,
                    Rect::new(450.0, 170.0 + i as f32 * 24.0, 162.0, 24.0),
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
            320.0,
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
                tabs([19.0, 33.0, 43.0, 37.0, 27.0, 19.0], championship, false).collect();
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
}
