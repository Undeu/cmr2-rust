use std::{
    env,
    path::{Path, PathBuf},
};

const GAME_DIR_NAME: &str = "Colin McRae Rally 2 Remaster";

/// Root directory for persistent user data (settings, tuning, Time Trial ghosts).
///
/// - In demo builds, delegates to `crate::demo::data_dir()`.
/// - If `CMR2_USER_DATA_DIR` is set and non-empty, uses that path.
/// - On Windows, uses `%USERPROFILE%\Documents\My Games\Colin McRae Rally 2 Remaster`
///   (falling back to `%OneDrive%\Documents\...` if `USERPROFILE\Documents` does not exist).
/// - On non-Windows platforms, uses `$XDG_DATA_HOME/...` or `$HOME/.local/share/...`.
pub(crate) fn user_data_dir() -> PathBuf {
    #[cfg(feature = "demo")]
    {
        return crate::demo::data_dir();
    }
    #[cfg(not(feature = "demo"))]
    {
        if let Some(override_dir) = env::var_os("CMR2_USER_DATA_DIR")
            && !override_dir.is_empty()
        {
            return PathBuf::from(override_dir);
        }
        #[cfg(windows)]
        {
            let user_profile = env::var_os("USERPROFILE").map(PathBuf::from);
            if let Some(profile) = &user_profile {
                let docs = profile.join("Documents");
                if docs.is_dir() {
                    return docs.join("My Games").join(GAME_DIR_NAME);
                }
            }
            if let Some(onedrive) = env::var_os("OneDrive").map(PathBuf::from) {
                let docs = onedrive.join("Documents");
                if docs.is_dir() {
                    return docs.join("My Games").join(GAME_DIR_NAME);
                }
            }
            if let Some(profile) = user_profile {
                return profile
                    .join("Documents")
                    .join("My Games")
                    .join(GAME_DIR_NAME);
            }
            env::temp_dir().join(GAME_DIR_NAME)
        }
        #[cfg(not(windows))]
        {
            if let Some(xdg) = env::var_os("XDG_DATA_HOME")
                && !xdg.is_empty()
            {
                return PathBuf::from(xdg).join(GAME_DIR_NAME);
            }
            if let Some(home) = env::var_os("HOME").map(PathBuf::from) {
                return home.join(".local").join("share").join(GAME_DIR_NAME);
            }
            env::temp_dir().join(GAME_DIR_NAME)
        }
    }
}

pub(crate) fn exe_dir() -> Option<PathBuf> {
    env::current_exe()
        .ok()
        .and_then(|path| path.parent().map(Path::to_path_buf))
}

pub(crate) fn config_dir() -> PathBuf {
    user_data_dir().join("Config")
}

pub(crate) fn settings_path() -> PathBuf {
    config_dir().join("settings.json")
}

pub(crate) fn lens_tuning_path() -> PathBuf {
    config_dir().join("lens-tuning.json")
}

pub(crate) fn sanitize_component(value: &str) -> String {
    let sanitized: String = value
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect();
    if sanitized.is_empty() {
        "unknown".to_owned()
    } else {
        sanitized
    }
}

pub(crate) fn time_trial_ghost_path(stage_id: &str, car_id: &str) -> PathBuf {
    time_trial_ghost_path_under(&user_data_dir(), stage_id, car_id)
}

fn time_trial_ghost_path_under(root: &Path, stage_id: &str, car_id: &str) -> PathBuf {
    root.join("Replays")
        .join("TimeTrial")
        .join(sanitize_component(stage_id))
        .join(format!("{}-best.cmr2rep.gz", sanitize_component(car_id)))
}

pub(crate) const AUTOMATED_REVIEW_ENV_VARS: &[&str] = &[
    "CMR2_SERVICE_REVIEW",
    "CMR2_FINISH_REVIEW",
    "CMR2_GRAPHICS_REVIEW",
    "CMR2_COCKPIT_REVIEW",
    "CMR2_SKY_REVIEW",
    "CMR2_SMOKE_REVIEW",
    "CMR2_MARKS_REVIEW",
    "CMR2_LENS_REVIEW",
    "CMR2_CLOTH_REVIEW",
    "CMR2_LIGHTS_REVIEW",
    "CMR2_MAP_REVIEW",
    "CMR2_RETRO_REVIEW",
];

pub(crate) fn is_automated_review_env() -> bool {
    #[cfg(feature = "demo")]
    {
        false
    }
    #[cfg(not(feature = "demo"))]
    {
        AUTOMATED_REVIEW_ENV_VARS
            .iter()
            .any(|key| env::var_os(key).is_some())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn resolve_paths_under(root: &Path) -> (PathBuf, PathBuf, PathBuf) {
        (
            root.join("Config").join("settings.json"),
            root.join("Config").join("lens-tuning.json"),
            time_trial_ghost_path_under(root, "Finlande 1", "Peugeot 206 WRC"),
        )
    }

    #[test]
    fn sanitize_component_replaces_unsafe_chars_and_handles_empty() {
        assert_eq!(sanitize_component("Finlande 1"), "Finlande_1");
        assert_eq!(sanitize_component("Peugeot 206 WRC"), "Peugeot_206_WRC");
        assert_eq!(sanitize_component("stratos-v2_0"), "stratos-v2_0");
        assert_eq!(sanitize_component("a/b\\c:d"), "a_b_c_d");
        assert_eq!(sanitize_component(""), "unknown");
    }

    #[test]
    fn resolve_paths_under_builds_expected_layout() {
        let root = Path::new("My Games").join(GAME_DIR_NAME);
        let (settings, lens, ghost) = resolve_paths_under(&root);
        assert_eq!(settings, root.join("Config").join("settings.json"));
        assert_eq!(lens, root.join("Config").join("lens-tuning.json"));
        assert_eq!(
            ghost,
            root.join("Replays")
                .join("TimeTrial")
                .join("Finlande_1")
                .join("Peugeot_206_WRC-best.cmr2rep.gz")
        );
    }

    #[test]
    fn automated_review_env_vars_are_unique_and_well_formed() {
        let mut seen = std::collections::HashSet::new();
        for &var in AUTOMATED_REVIEW_ENV_VARS {
            assert!(
                var.starts_with("CMR2_") && var.ends_with("_REVIEW"),
                "unexpected review env var name: {var}"
            );
            assert!(seen.insert(var), "duplicate review env var: {var}");
        }
        let expected = if cfg!(feature = "demo") {
            false
        } else {
            AUTOMATED_REVIEW_ENV_VARS
                .iter()
                .any(|key| env::var_os(key).is_some())
        };
        assert_eq!(is_automated_review_env(), expected);
    }
}
