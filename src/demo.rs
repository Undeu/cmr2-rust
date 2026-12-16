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

pub(crate) fn validate_asset_path(name: &str) -> Result<&Path> {
    let relative = Path::new(name);
    if name.is_empty()
        || name.contains(['\\', ':'])
        || !relative
            .components()
            .all(|part| matches!(part, Component::Normal(_)))
    {
        return Err(format!("Chemin de ressource invalide : {name}").into());
    }
    Ok(relative)
}

pub fn run() -> Result<()> {
    let game = data_dir().join(format!("assets-{ASSET_VERSION}"));
    for (name, data) in archive(ASSETS)? {
        let relative = validate_asset_path(name)?;
        let path = game.join(relative);
        let ready = || fs::metadata(&path).is_ok_and(|file| file.len() == data.len() as u64);
        if ready() {
            continue;
        }
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)?;
        }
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validate_asset_path_accepts_normal_relative_paths() {
        assert_eq!(
            validate_asset_path("Game/Cars/206a1N.c3d").unwrap(),
            Path::new("Game/Cars/206a1N.c3d")
        );
    }

    #[test]
    fn validate_asset_path_rejects_traversal_and_windows_separators() {
        assert!(validate_asset_path("").is_err());
        assert!(validate_asset_path("../secret.txt").is_err());
        assert!(validate_asset_path("Game/../secret.txt").is_err());
        assert!(validate_asset_path(r"Game\Cars\206.c3d").is_err());
        assert!(validate_asset_path("C:/Windows/win.ini").is_err());
        assert!(validate_asset_path("/etc/passwd").is_err());
    }
}
