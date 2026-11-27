use std::{
    env, fs,
    path::{Component, Path, PathBuf},
};

use crate::{Result, archive, frontend};

// The packaging script supplies a raw BFL containing the files read by the demo.
const ASSETS: &[u8] = include_bytes!(env!("CMR2_DEMO_ASSETS"));
const ASSET_VERSION: &str = env!("CMR2_DEMO_ASSET_VERSION");

pub fn data_dir() -> PathBuf {
    env::var_os("LOCALAPPDATA")
        .map(PathBuf::from)
        .filter(|path| path.is_absolute())
        .unwrap_or_else(env::temp_dir)
        .join("CMR2-Rust-Demo")
}

pub fn run() -> Result<()> {
    let game = data_dir().join(format!("assets-{ASSET_VERSION}"));
    for (name, data) in archive(ASSETS)? {
        let relative = Path::new(name);
        if name.contains(['\\', ':'])
            || !relative
                .components()
                .all(|part| matches!(part, Component::Normal(_)))
        {
            return Err(format!("Chemin de ressource invalide : {name}").into());
        }
        let path = game.join(relative);
        let ready = || fs::metadata(&path).is_ok_and(|file| file.len() == data.len() as u64);
        if ready() {
            continue;
        }
        fs::create_dir_all(path.parent().unwrap())?;
        let temporary = path.with_extension(format!("{}.tmp", std::process::id()));
        if let Err(error) = fs::write(&temporary, data).and_then(|()| fs::rename(&temporary, &path))
        {
            let _ = fs::remove_file(temporary);
            if !ready() {
                return Err(format!("Impossible de préparer {} : {error}", path.display()).into());
            }
        }
    }
    frontend::run(&game, true)
}

pub fn report_error(message: &str) {
    eprintln!("Démo Colin McRae Rally 2.0 : {message}");
    #[cfg(windows)]
    {
        use windows::{
            Win32::UI::WindowsAndMessaging::{MB_ICONERROR, MessageBoxW},
            core::{HSTRING, w},
        };
        unsafe {
            MessageBoxW(
                None,
                &HSTRING::from(message),
                w!("Colin McRae Rally 2.0 — Démo"),
                MB_ICONERROR,
            );
        }
    }
}
