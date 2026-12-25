mod assets;
mod codriver;
mod copilot_dsp;
mod flags;
mod media;
mod menu;
mod race;
mod rally_flow;
#[cfg(not(feature = "demo"))]
mod review;
mod service;
mod setup;
mod view;

use std::path::{Path, PathBuf};

use crate::gfx::*;

use crate::gamepad::{Button, Gamepads, PadInput};
use crate::{Result, drive};
use media::Media;
use menu::Settings;
use rally_flow::frontend;
#[cfg(test)]
use rally_flow::update_record;
use view::{Canvas, View};

pub use assets::{export, validate};
pub use menu::ViewDistance;
pub use race::{FinishExit, FinishInput, RaceInput, RaceOverlay, Telemetry};

pub struct RaceResult {
    pub time: f32,
    /// Cumulative times at every timing gate, including the finish gate.
    pub splits: Vec<f32>,
    pub exit: FinishExit,
    pub car_state: drive::PersistentCarState,
}

impl RaceResult {
    pub fn section_times(&self) -> Vec<f32> {
        let mut previous = 0.0;
        self.splits
            .iter()
            .map(|&cumulative| {
                let duration = cumulative - previous;
                previous = cumulative;
                duration
            })
            .collect()
    }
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
    spawn: drive::map_sdk::MapSpawn,
    car: Option<String>,
) -> Result<()> {
    run_window(
        game,
        true,
        Launch::Map {
            folder,
            timed,
            spawn,
            car,
        },
    )
}

pub fn run_sdk(game: &Path) -> Result<()> {
    run_window(game, true, Launch::Sdk)
}

pub(super) enum Launch {
    Menu,
    Drive {
        car: Option<String>,
        manual: bool,
        stage: drive::Stage,
    },
    Map {
        folder: PathBuf,
        timed: bool,
        spawn: drive::map_sdk::MapSpawn,
        car: Option<String>,
    },
    Sdk,
}

fn run_window(game: &Path, skip_intro: bool, launch: Launch) -> Result<()> {
    validate_layout(game)?;
    let game = game.to_owned();
    let first_launch = !Settings::path().is_file();
    let mut settings = Settings::load();
    let automated_review = crate::storage::is_automated_review_env();
    if automated_review {
        settings.fullscreen = false;
        settings.language = 1;
    }
    let mut hdr = settings.hdr_config();
    if automated_review && std::env::var_os("CMR2_HDR").is_none() {
        hdr.mode = HdrMode::Off;
    }
    let (width, height) = settings.resolution_size();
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
        sample_count: 4,
        hdr,
    };
    let exit_error = std::rc::Rc::new(std::cell::RefCell::new(None));
    crate::gfx::run_window(
        conf,
        window_task(
            game,
            settings,
            skip_intro,
            first_launch,
            launch,
            exit_error.clone(),
        ),
    )?;
    if let Some(error) = exit_error.borrow_mut().take() {
        #[cfg(feature = "demo")]
        crate::demo::report_error(&error);
        #[cfg(not(feature = "demo"))]
        if automated_review {
            eprintln!("Interface Colin McRae Rally 2.0 : {error}");
        } else {
            crate::win_dialog::report_error(&error);
        }
        return Err(error.into());
    }
    Ok(())
}

// Keep the frontend's suspended race state out of the native window loop's
// stack frame. Construct it before entering the synchronous event loop.
#[inline(never)]
fn window_task(
    game: PathBuf,
    settings: Settings,
    skip_intro: bool,
    first_launch: bool,
    launch: Launch,
    exit_error: std::rc::Rc<std::cell::RefCell<Option<String>>>,
) -> std::pin::Pin<Box<dyn std::future::Future<Output = ()>>> {
    Box::pin(async move {
        prevent_quit();
        if let Err(error) = frontend(&game, settings, skip_intro, first_launch, launch).await {
            *exit_error.borrow_mut() = Some(error.to_string());
        }
    })
}

fn validate_layout(game: &Path) -> Result<()> {
    if !game.join(assets::MENU).is_file() {
        return Err(format!("Installation PC introuvable dans {}", game.display()).into());
    }
    Ok(())
}

pub(super) fn confirm() -> bool {
    is_key_pressed(KeyCode::Enter) || is_key_pressed(KeyCode::KpEnter)
}

pub(super) fn cancel() -> bool {
    is_key_pressed(KeyCode::Escape) || is_key_pressed(KeyCode::Backspace)
}

pub(super) fn skip(pad: &PadInput) -> bool {
    is_quit_requested()
        || confirm()
        || cancel()
        || pad.pressed(Button::South)
        || pad.pressed(Button::East)
        || pad.pressed(Button::Start)
        || is_key_pressed(KeyCode::Space)
        || is_mouse_button_pressed(MouseButton::Left)
}

pub(super) async fn hold(seconds: f64, pads: &mut Gamepads, draw: impl Fn()) {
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


pub(super) fn save(config: &Settings) {
    if let Err(error) = config.save() {
        eprintln!("Sauvegarde des options : {error}");
    }
}


pub fn default_game() -> Option<PathBuf> {
    std::env::var_os("CMR2_GAME")
        .map(PathBuf::from)
        .or_else(|| {
            std::env::var_os("ProgramFiles(x86)")
                .map(|root| PathBuf::from(root).join("Codemasters/Colin McRae Rally 2"))
        })
}


#[cfg(test)]
mod finish_tests {
    use super::*;

    #[test]
    fn repeated_arrivals_preserve_legacy_record_keys_and_other_courses() {
        let mut config: Settings =
            serde_json::from_str(r#"{"best":[{"name":"old","mode":356,"time":180.0}]}"#).unwrap();
        assert!(config.best[0].matches(0x164, None, drive::Stage::FINLAND));
        update_record(
            &mut config,
            0x164,
            None,
            "slower".to_owned(),
            190.0,
            Vec::new(),
            drive::Stage::FINLAND,
        );
        assert_eq!(config.best[0].time, 180.0);
        update_record(
            &mut config,
            0x164,
            None,
            "new".to_owned(),
            170.0,
            Vec::new(),
            drive::Stage::FINLAND,
        );
        update_record(
            &mut config,
            0x164,
            None,
            "equal".to_owned(),
            170.0,
            Vec::new(),
            drive::Stage::FINLAND,
        );
        update_record(
            &mut config,
            0x164,
            Some("mini"),
            "mini".to_owned(),
            200.0,
            Vec::new(),
            drive::Stage::FINLAND,
        );
        update_record(
            &mut config,
            0x164,
            None,
            "France".to_owned(),
            160.0,
            Vec::new(),
            drive::Stage::FRANCE,
        );
        assert_eq!(config.best.len(), 3);
        assert_eq!(config.best[0].name, "new");
        let restored: Settings =
            serde_json::from_slice(&serde_json::to_vec(&config).unwrap()).unwrap();
        assert!(restored.best[0].matches(0x164, None, drive::Stage::FINLAND));
        assert!(restored.best[1].matches(0x164, Some("mini"), drive::Stage::FINLAND));
        assert!(restored.best[2].matches(0x164, None, drive::Stage::FRANCE));
    }
}

