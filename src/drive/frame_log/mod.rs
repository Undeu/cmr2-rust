mod f9_snap;
mod perf_log;
mod suspension_log;

use std::{
    fs::{self, File},
    io::{self, Write},
    path::PathBuf,
    time::SystemTime,
};

pub(in crate::drive) use f9_snap::{F9PoseSample, F9SnapRecord, F9SnapRecorder};
pub(in crate::drive) use perf_log::{FrameLog, FrameTiming};
pub(in crate::drive) use suspension_log::SuspensionLog;

pub(super) fn create_log(prefix: &str) -> io::Result<(File, PathBuf)> {
    create_log_file(prefix, "csv")
}

pub(super) fn create_log_file(prefix: &str, extension: &str) -> io::Result<(File, PathBuf)> {
    #[cfg(feature = "demo")]
    let dir = crate::demo::data_dir().join("drive-logs");
    #[cfg(not(feature = "demo"))]
    let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("target/drive-logs");
    fs::create_dir_all(&dir)?;
    let timestamp = SystemTime::now()
        .duration_since(SystemTime::UNIX_EPOCH)
        .map_err(io::Error::other)?
        .as_millis();
    let path = dir.join(format!(
        "{prefix}-{timestamp}-{}.{extension}",
        std::process::id()
    ));
    Ok((File::create_new(&path)?, path))
}

pub(in crate::drive) fn launch_failure(
    car: Option<&str>,
    stage: &str,
    timed: bool,
    error: &dyn std::error::Error,
) {
    let result = create_log_file("launch", "txt").and_then(|(mut file, _)| {
        writeln!(file, "Voiture : {}", car.unwrap_or("206"))?;
        writeln!(file, "Étape : {stage}. Chronométrée : {timed}")?;
        writeln!(file, "Erreur : {error}")
    });
    if let Err(error) = result {
        eprintln!("Journal de lancement indisponible : {error}");
    }
}
