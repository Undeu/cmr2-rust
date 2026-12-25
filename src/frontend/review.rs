use std::path::Path;

use crate::gamepad::Gamepads;
use crate::gfx::*;
use crate::{Result, drive};

use super::assets::{Assets, Strings};
use super::media::Media;
use super::menu::{Page, Selection, Settings, rows};
use super::race::{FinishExit, RaceOverlay};
use super::rally_flow::{Menu, frontend_rows, update_record};
use super::service;
use super::setup::SetupView;
use super::view::{Canvas, Frame, View};

#[cfg(not(feature = "demo"))]
pub(super) async fn finish_review(
    game: &Path,
    view: &View,
    assets: &mut Assets,
    text: &Strings,
    settings: &Settings,
    media: &Media,
    pads: &mut Gamepads,
    output: &Path,
) -> Result<()> {
    std::fs::create_dir_all(output)?;
    let mut config: Settings = serde_json::from_slice(&serde_json::to_vec(settings)?)?;
    config.best.clear();
    let mut menu = Menu::new(Page::ServiceStart);
    let setup = config.saved_setup(None, drive::Stage::FINLAND);
    for (exit, width, height) in [
        (FinishExit::Restart, 1920, 1080),
        (FinishExit::Service, 480, 800),
        (FinishExit::Quit, 1720, 720),
    ] {
        request_new_screen_size(width as f32, height as f32);
        for _ in 0..8 {
            next_frame().await;
        }
        let folder = output.join(format!("{exit:?}"));
        std::fs::create_dir_all(&folder)?;
        let best = config.best.first().map(|record| record.time);
        let mut overlay = RaceOverlay::new(game, assets, view, text, &config, media, best)?;
        overlay.stage_label = "Finlande 1".to_owned();
        overlay.review = Some((folder.clone(), exit));
        let result = drive::run_frontend(
            game,
            &mut overlay,
            setup,
            pads,
            true,
            None,
            drive::Stage::FINLAND,
            None,
        )
        .await?
        .ok_or("Review interrupted before finish")?;
        assert_eq!(result.exit, exit);
        assert_eq!(result.section_times().len(), 8);
        update_record(
            &mut config,
            0x164,
            None,
            "Review fixture".to_owned(),
            result.time,
            result.section_times(),
            drive::Stage::FINLAND,
        );
        assert_eq!(config.best.len(), 1);
        menu.service_zoom = true;
        menu.finished(exit);
        match exit {
            FinishExit::Restart => assert_eq!(menu.page, Page::ServiceStart),
            FinishExit::Service => {
                assert_eq!(menu.page, Page::Weather);
                assert!(!menu.service_zoom);
            }
            FinishExit::Quit => {
                assert_eq!(menu.page, Page::Main);
                assert!(menu.path.is_empty());
            }
        }
        let list = rows(menu.page, text, &config, &menu.rally);
        let frame = Frame {
            page: menu.page,
            path: &[],
            selection: menu.index,
            rows: &list,
            text,
            config: &config,
            rally: &menu.rally,
            name: "",
            message: None,
            time: 1.0,
            age: 1.0,
            slide: 0.0,
            service_zoom: menu.service_zoom,
            service_zoom_t: if menu.service_zoom { 1.0 } else { 0.0 },
            service_preview_stage: menu.service_preview_stage,
        };
        if service::contains(menu.page) {
            service::draw(
                view,
                assets,
                &frame,
                &menu.rally_car,
                &menu.repair_selection,
            )?;
        } else {
            view.draw(assets, &frame)?;
        }
        get_screen_data().export_png(&folder.join("Destination.png").to_string_lossy());
        next_frame().await;
        eprintln!("Finish review verified {exit:?} at {width}x{height}; preferences untouched");
    }
    Ok(())
}

#[cfg(not(feature = "demo"))]
pub(super) async fn service_review(
    game: &Path,
    view: &View,
    assets: &mut Assets,
    text: &Strings,
    config: &Settings,
    output: &Path,
) -> Result<()> {
    std::fs::create_dir_all(output)?;
    let rally = Selection {
        mode: 0x0d,
        country: 0,
        stage: 2,
        ..Selection::default()
    };
    let mut sample_car = drive::PersistentCarState::default();
    sample_car.damage.levels = [
        0.25, 0.45, 0.30, 0.35, 0.50, 0.60, 0.40, 0.75, 0.25, 0.20, 0.30, 0.40,
    ];
    sample_car.broken_windows = [false, false, true, false];
    let mut sample_repairs = [false; drive::damage::PART_COUNT];
    sample_repairs[drive::damage::PartId::Turbo.index()] = true;
    sample_repairs[drive::damage::PartId::Susp.index()] = true;
    let mut preview = SetupView::load(assets, game, None, drive::Stage::FINLAND, None)?;
    let mut changed_setup = preview.default_setup();
    let stock = preview.default_setup();
    let brake_power = drive::Adjustment::BrakePower;
    changed_setup.set_position_from(
        brake_power,
        changed_setup.position_from(brake_power, stock) + 1,
        stock,
    );
    for (width, height) in [(1024, 768), (1920, 1080), (1920, 810), (1920, 540)] {
        request_new_screen_size(width as f32, height as f32);
        for _ in 0..8 {
            next_frame().await;
        }
        for (page, zoom, sel, tag) in [
            (Page::Players, false, 0usize, "Players"),
            (Page::Country, false, 0, "Country"),
            (Page::Weather, false, 0, "Weather-out"),
            (Page::Weather, true, 0, "Weather-zoom"),
            (Page::Setup, false, 0, "Setup-Pneus"),
            (Page::Setup, false, 1, "Setup-Vitesses"),
            (Page::Parts, false, 4, "Parts-Freins"),
            (Page::Parts, false, 10, "Parts-Essieux"),
        ] {
            let rows = rows(page, text, config, &rally);
            let frame = Frame {
                page,
                path: &[],
                selection: sel.min(rows.len().saturating_sub(1)),
                rows: &rows,
                text,
                config,
                rally: &rally,
                name: "",
                message: None,
                time: 0.0,
                age: 1.0,
                slide: 0.0,
                service_zoom: zoom,
                service_zoom_t: if zoom { 1.0 } else { 0.0 },
                service_preview_stage: 2,
            };
            if page == Page::Setup {
                preview.draw(
                    view,
                    &frame,
                    changed_setup,
                    None,
                    false,
                    &sample_car,
                    &sample_repairs,
                );
            } else if page == Page::Parts && !Canvas::portrait() {
                preview.draw_repairs(
                    view,
                    &frame,
                    changed_setup,
                    &sample_car,
                    &sample_repairs,
                );
            } else if service::contains(page) {
                service::draw(
                    view,
                    assets,
                    &frame,
                    &drive::PersistentCarState::default(),
                    &[false; drive::damage::PART_COUNT],
                )?;
            } else {
                view.draw(assets, &frame)?;
            }
            get_screen_data().export_png(
                output
                    .join(format!("{width}x{height}-{tag}.png"))
                    .to_str()
                    .ok_or("Chemin de capture invalide")?,
            );
            next_frame().await;
        }
    }
    Ok(())
}

#[cfg(not(feature = "demo"))]
pub(super) async fn graphics_review(
    view: &View,
    assets: &mut Assets,
    text: &Strings,
    output: &Path,
) -> Result<()> {
    std::fs::create_dir_all(output)?;
    let rally = Selection::default();
    let presets = [
        ("16x9-infinite", 1280, 720, 2usize, 2usize, 5usize, 2usize),
        ("4x3-280m", 1024, 768, 0, 4, 2, 1),
        ("21x9-750m", 1280, 540, 3, 1, 4, 0),
    ];
    for (tag, width, height, aspect_ratio, resolution, view_index, selection) in presets {
        request_new_screen_size(width as f32, height as f32);
        for _ in 0..8 {
            next_frame().await;
        }
        let mut sample = Settings::default();
        sample.language = 1;
        sample.aspect_ratio = aspect_ratio;
        sample.resolution = resolution;
        sample.view = view_index;
        let list = rows(Page::GraphicsAdvanced, text, &sample, &rally);
        let frame = Frame {
            page: Page::GraphicsAdvanced,
            path: &[],
            selection: selection.min(list.len().saturating_sub(1)),
            rows: &list,
            text,
            config: &sample,
            rally: &rally,
            name: "",
            message: None,
            time: 0.0,
            age: 1.0,
            slide: 0.0,
            service_zoom: false,
            service_zoom_t: 0.0,
            service_preview_stage: 0,
        };
        view.draw(assets, &frame)?;
        get_screen_data().export_png(
            output
                .join(format!("{tag}.png"))
                .to_str()
                .ok_or("Chemin de capture invalide")?,
        );
        next_frame().await;
    }
    let hdr_path = [(Page::Options, 0), (Page::Graphics, 4), (Page::GraphicsAdvanced, 3)];
    let hdr_presets = [
        ("16x9-hdr-auto", 1280, 720, 0usize, 0usize, 0usize, 0usize, 0usize),
        ("21x9-hdr-custom", 1280, 540, 0, 2, 5, 4, 1),
    ];
    for (tag, width, height, hdr_mode, hdr_peak, hdr_paper_white, hdr_ui_nits, selection) in
        hdr_presets
    {
        request_new_screen_size(width as f32, height as f32);
        for _ in 0..8 {
            next_frame().await;
        }
        let mut sample = Settings::default();
        sample.language = 1;
        sample.hdr_mode = hdr_mode;
        sample.hdr_peak = hdr_peak;
        sample.hdr_paper_white = hdr_paper_white;
        sample.hdr_ui_nits = hdr_ui_nits;
        let list = rows(Page::Hdr, text, &sample, &rally);
        let frame = Frame {
            page: Page::Hdr,
            path: &hdr_path,
            selection: selection.min(list.len().saturating_sub(1)),
            rows: &list,
            text,
            config: &sample,
            rally: &rally,
            name: "",
            message: None,
            time: 0.0,
            age: 1.0,
            slide: 0.0,
            service_zoom: false,
            service_zoom_t: 0.0,
            service_preview_stage: 0,
        };
        view.draw(assets, &frame)?;
        get_screen_data().export_png(
            output
                .join(format!("{tag}.png"))
                .to_str()
                .ok_or("Chemin de capture invalide")?,
        );
        next_frame().await;
    }
    Ok(())
}
