#![cfg_attr(
    all(windows, feature = "demo", not(test)),
    windows_subsystem = "windows"
)]

mod car;
#[cfg(feature = "demo")]
mod demo;
mod drive;
mod export;
mod frontend;
mod gamepad;
mod gfx;

pub(crate) use export::{CarMaterials, CollisionMesh, car_materials, collision_mesh};

use flate2::read::GzDecoder;
use std::{
    collections::BTreeMap,
    env,
    ffi::OsString,
    fs,
    io::{self, Read},
    path::{Path, PathBuf},
};

pub(crate) type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

pub(crate) fn field<const N: usize>(data: &[u8], offset: usize) -> io::Result<[u8; N]> {
    data.get(offset..offset + N)
        .and_then(|bytes| bytes.try_into().ok())
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "Champ binaire tronqué"))
}

pub(crate) fn u16_at(data: &[u8], offset: usize) -> io::Result<u16> {
    Ok(u16::from_le_bytes(field(data, offset)?))
}

pub(crate) fn u32_at(data: &[u8], offset: usize) -> io::Result<u32> {
    Ok(u32::from_le_bytes(field(data, offset)?))
}

pub(crate) fn decode(path: &Path) -> Result<Vec<u8>> {
    let mut data = Vec::new();
    GzDecoder::new(fs::File::open(path)?)
        .take(64 * 1024 * 1024 + 1)
        .read_to_end(&mut data)?;
    if data.len() > 64 * 1024 * 1024
        || field::<4>(&data, 0)? != *b"CMPR"
        || u32_at(&data, 4)? as usize != data.len() - 8
    {
        return Err(format!("Enveloppe CMPR invalide dans {}", path.display()).into());
    }
    Ok(data.split_off(8))
}

pub(crate) fn archive(data: &[u8]) -> Result<BTreeMap<&str, &[u8]>> {
    let end = data.len().checked_sub(4).ok_or("Archive tronquée")?;
    let mut offset = u32_at(data, end)? as usize;
    let directory = offset;
    if directory > end {
        return Err("Répertoire BFL hors de l’archive".into());
    }
    let mut entries = BTreeMap::new();
    while offset < end {
        let size = u32_at(data, offset)? as usize;
        let start = u32_at(data, offset + 4)? as usize;
        let name_size = u32_at(data, offset + 8)? as usize;
        let name_start = offset + 12;
        offset = name_start + name_size.next_multiple_of(4);
        if name_size == 0 || offset > end || start + size > directory {
            return Err("Entrée BFL invalide".into());
        }
        let name = std::str::from_utf8(&data[name_start..name_start + name_size])?;
        if entries.insert(name, &data[start..start + size]).is_some() {
            return Err(format!("Entrée BFL en double : {name}").into());
        }
    }
    Ok(entries)
}

#[derive(Debug, PartialEq)]
enum CliCommand {
    Help,
    Play {
        skip_intro: bool,
        game: Option<PathBuf>,
    },
    ExportUi {
        game: Option<PathBuf>,
    },
    CheckUi {
        game: Option<PathBuf>,
    },
    #[cfg(not(feature = "demo"))]
    CheckMap {
        folder: PathBuf,
        json: bool,
    },
    #[cfg(not(feature = "demo"))]
    ExportMapExample {
        folder: PathBuf,
    },
    #[cfg(not(feature = "demo"))]
    InventoryPcStage {
        country: String,
        number: u8,
        game: Option<PathBuf>,
    },
    #[cfg(not(feature = "demo"))]
    DriveMap {
        folder: PathBuf,
        timed: bool,
        spawn: drive::map_sdk::MapSpawn,
        car: Option<String>,
        game: Option<PathBuf>,
    },
    Export206SdkProfile {
        folder: PathBuf,
    },
    ListCars,
    CheckCar {
        id: String,
        game: Option<PathBuf>,
    },
    Sdk {
        game: Option<PathBuf>,
    },
    Drive {
        manual: bool,
        stage: drive::Stage,
        car: Option<String>,
        game: Option<PathBuf>,
    },
    LegacyExport {
        export_car: bool,
        game: PathBuf,
        output: PathBuf,
    },
}

fn print_help() {
    println!(
        "\
cmr2-import — Colin McRae Rally 2.0 (moteur Rust)

USAGE :
  cmr2-import [--play] [--skip-intro] [dossier du jeu]
  cmr2-import --drive [--manual] [--stage <id>] [--car <id>] [dossier du jeu]
  cmr2-import --sdk [dossier du jeu]
  cmr2-import --cars
  cmr2-import --check-car <id> [dossier du jeu]
  cmr2-import --export-206-sdk-profile <nouveau dossier>
  cmr2-import --export-ui [dossier du jeu]
  cmr2-import --check-ui [dossier du jeu]
  cmr2-import --check-map <dossier SDK Map> [--json]
  cmr2-import --export-map-example <dossier SDK Map>
  cmr2-import --inventory-pc-stage <pays> <numéro> [dossier du jeu]
  cmr2-import --drive-map <dossier> [--timed | --at <passage> | --at-m <mètres>] [--car <id>] [dossier du jeu]
  cmr2-import [--car] <dossier du jeu> [fichier.obj]
  cmr2-import --help | -h

SPÉCIALES (--stage) :
  {}

Les options d'une sous-commande peuvent être passées dans n'importe quel ordre.",
        drive::Stage::CLI_STAGE_LIST
    );
}

fn is_flag(arg: &OsString) -> bool {
    arg.to_str().is_some_and(|s| s.starts_with('-'))
}

fn parse_cli(args: impl IntoIterator<Item = OsString>) -> Result<CliCommand> {
    let all: Vec<OsString> = args.into_iter().collect();
    if all.iter().any(|arg| arg == "--help" || arg == "-h") {
        return Ok(CliCommand::Help);
    }
    let mut iter = all.into_iter().peekable();
    let Some(first) = iter.peek() else {
        return Ok(CliCommand::Play {
            skip_intro: false,
            game: None,
        });
    };

    if first == "--play" {
        iter.next();
        let mut skip_intro = false;
        let mut game = None;
        while let Some(arg) = iter.next() {
            if arg == "--skip-intro" {
                skip_intro = true;
            } else if is_flag(&arg) {
                return Err("Usage : cmr2-import --play [--skip-intro] [dossier du jeu]".into());
            } else if game.is_none() {
                game = Some(PathBuf::from(arg));
            } else {
                return Err("Usage : cmr2-import --play [--skip-intro] [dossier du jeu]".into());
            }
        }
        return Ok(CliCommand::Play { skip_intro, game });
    }

    if first == "--export-ui" || first == "--check-ui" {
        let is_export = first == "--export-ui";
        iter.next();
        let usage = if is_export {
            "Usage : cmr2-import --export-ui [dossier du jeu]"
        } else {
            "Usage : cmr2-import --check-ui [dossier du jeu]"
        };
        let mut game = None;
        for arg in iter {
            if is_flag(&arg) || game.is_some() {
                return Err(usage.into());
            }
            game = Some(PathBuf::from(arg));
        }
        return Ok(if is_export {
            CliCommand::ExportUi { game }
        } else {
            CliCommand::CheckUi { game }
        });
    }

    #[cfg(not(feature = "demo"))]
    if first == "--check-map" || first == "--export-map-example" {
        let is_check = first == "--check-map";
        iter.next();
        let usage = "Usage : --check-map <dossier SDK Map> [--json] ou --export-map-example <dossier SDK Map>";
        let mut folder = None;
        let mut json = false;
        for arg in iter {
            if is_check && arg == "--json" {
                json = true;
            } else if is_flag(&arg) || folder.is_some() {
                return Err(usage.into());
            } else {
                folder = Some(PathBuf::from(arg));
            }
        }
        let folder = folder.ok_or("Indiquer le dossier SDK Map")?;
        return Ok(if is_check {
            CliCommand::CheckMap { folder, json }
        } else {
            CliCommand::ExportMapExample { folder }
        });
    }

    #[cfg(not(feature = "demo"))]
    if first == "--inventory-pc-stage" {
        iter.next();
        let country = iter
            .next()
            .and_then(|s| s.into_string().ok())
            .ok_or("Indiquer le pays PC")?;
        let number = iter
            .next()
            .and_then(|s| s.into_string().ok())
            .and_then(|s| s.parse().ok())
            .ok_or("Indiquer le numéro de spéciale PC")?;
        let game = iter.next().map(PathBuf::from);
        if iter.next().is_some() {
            return Err("Usage : --inventory-pc-stage <pays> <numéro> [dossier du jeu]".into());
        }
        return Ok(CliCommand::InventoryPcStage {
            country,
            number,
            game,
        });
    }

    #[cfg(not(feature = "demo"))]
    if first == "--drive-map" {
        iter.next();
        let usage = "Usage : --drive-map <dossier> [--timed | --at <passage> | --at-m <mètres>] [--car <id>] [dossier du jeu]";
        let mut folder = None;
        let mut game = None;
        let mut timed = false;
        let mut spawn: Option<drive::map_sdk::MapSpawn> = None;
        let mut car: Option<String> = None;
        while let Some(arg) = iter.next() {
            if arg == "--timed" {
                if spawn.is_some() {
                    return Err(usage.into());
                }
                timed = true;
            } else if arg == "--at" {
                if timed || spawn.is_some() {
                    return Err(usage.into());
                }
                let checkpoint = iter
                    .next()
                    .and_then(|s| s.into_string().ok())
                    .and_then(|s| s.parse().ok())
                    .ok_or("Indiquer un numéro de passage après --at")?;
                spawn = Some(drive::map_sdk::MapSpawn::Checkpoint(checkpoint));
            } else if arg == "--at-m" {
                if timed || spawn.is_some() {
                    return Err(usage.into());
                }
                let meters = iter
                    .next()
                    .and_then(|s| s.into_string().ok())
                    .and_then(|s| s.parse().ok())
                    .ok_or("Indiquer une distance en mètres après --at-m")?;
                spawn = Some(drive::map_sdk::MapSpawn::StationMeters(meters));
            } else if arg == "--car" {
                let id = iter
                    .next()
                    .and_then(|s| s.into_string().ok())
                    .ok_or("Indiquer un identifiant de voiture")?;
                car = (id != drive::DEFAULT_CAR).then_some(id);
            } else if is_flag(&arg) {
                return Err(usage.into());
            } else if folder.is_none() {
                folder = Some(PathBuf::from(arg));
            } else if game.is_none() {
                game = Some(PathBuf::from(arg));
            } else {
                return Err(usage.into());
            }
        }
        let folder = folder.ok_or("Indiquer le dossier SDK Map")?;
        return Ok(CliCommand::DriveMap {
            folder,
            timed,
            spawn: spawn.unwrap_or(drive::map_sdk::MapSpawn::Start),
            car,
            game,
        });
    }

    if first == "--export-206-sdk-profile" {
        iter.next();
        let usage = "Usage : cmr2-import --export-206-sdk-profile <nouveau dossier>";
        let folder = PathBuf::from(iter.next().ok_or(usage)?);
        if iter.next().is_some() {
            return Err(usage.into());
        }
        return Ok(CliCommand::Export206SdkProfile { folder });
    }

    if first == "--cars" {
        iter.next();
        if iter.next().is_some() {
            return Err("Usage : cmr2-import --cars".into());
        }
        return Ok(CliCommand::ListCars);
    }

    if first == "--check-car" {
        iter.next();
        let usage = "Usage : cmr2-import --check-car <id> [dossier du jeu]";
        let id = iter
            .next()
            .ok_or(usage)?
            .into_string()
            .map_err(|_| "Identifiant de voiture invalide")?;
        let game = iter.next().map(PathBuf::from);
        if iter.next().is_some() {
            return Err(usage.into());
        }
        return Ok(CliCommand::CheckCar { id, game });
    }

    if first == "--sdk" {
        iter.next();
        let game = iter.next().map(PathBuf::from);
        if iter.next().is_some() {
            return Err("Usage : cmr2-import --sdk [dossier du jeu]".into());
        }
        return Ok(CliCommand::Sdk { game });
    }

    if first == "--drive" {
        iter.next();
        let usage =
            "Usage : cmr2-import --drive [--manual] [--stage <id>] [--car <id>] [dossier du jeu]";
        let mut manual = false;
        let mut stage = drive::Stage::Finland;
        let mut car: Option<String> = None;
        let mut game: Option<PathBuf> = None;
        while let Some(arg) = iter.next() {
            if arg == "--manual" {
                manual = true;
            } else if arg == "--stage" {
                let stage_id = iter.next();
                stage = stage_id
                    .as_deref()
                    .and_then(std::ffi::OsStr::to_str)
                    .and_then(drive::Stage::from_cli_id)
                    .ok_or_else(|| {
                        format!(
                            "Spéciale indisponible. Valeurs en développement : {}",
                            drive::Stage::CLI_STAGE_LIST
                        )
                    })?;
            } else if arg == "--car" {
                let id = iter
                    .next()
                    .ok_or("Indiquer l’identifiant après --drive --car")?
                    .into_string()
                    .map_err(|_| "Identifiant de voiture invalide")?;
                car = (id != drive::DEFAULT_CAR).then_some(id);
            } else if is_flag(&arg) {
                return Err(usage.into());
            } else if game.is_none() {
                game = Some(PathBuf::from(arg));
            } else {
                return Err(usage.into());
            }
        }
        return Ok(CliCommand::Drive {
            manual,
            stage,
            car,
            game,
        });
    }

    let export_car = iter.next_if(|arg| arg == "--car").is_some();
    let game = PathBuf::from(iter.next().ok_or(
        "Usage : cmr2-import [--car] <dossier du jeu> [fichier.obj]\n        cmr2-import --drive [dossier du jeu]",
    )?);
    let default_output = if export_car {
        "target/exports/peugeot-206-export/peugeot-206.obj"
    } else {
        "target/exports/finlande-01-collision.obj"
    };
    let output = iter
        .next()
        .map_or_else(|| PathBuf::from(default_output), PathBuf::from);
    if iter.next().is_some() {
        return Err("Trop d’arguments".into());
    }
    Ok(CliCommand::LegacyExport {
        export_car,
        game,
        output,
    })
}

fn resolve_game(game: Option<PathBuf>, error: &str) -> Result<PathBuf> {
    game.or_else(frontend::default_game)
        .ok_or_else(|| error.into())
}

fn main() -> Result<()> {
    let raw_args: Vec<OsString> = env::args_os().skip(1).collect();
    #[cfg(feature = "demo")]
    if raw_args.is_empty() {
        std::panic::set_hook(Box::new(|panic| demo::report_error(&panic.to_string())));
        return demo::run().inspect_err(|error| demo::report_error(&error.to_string()));
    }
    match parse_cli(raw_args)? {
        CliCommand::Help => {
            print_help();
            Ok(())
        }
        CliCommand::Play { skip_intro, game } => {
            let game = resolve_game(game, "Indiquer le dossier du jeu après --play")?;
            frontend::run(&game, skip_intro)
        }
        CliCommand::ExportUi { game } => {
            let game = resolve_game(game, "Indiquer le dossier du jeu après --export-ui")?;
            frontend::validate(&game)?;
            frontend::export(
                &game,
                &PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("target/exports/frontend-original"),
            )
        }
        CliCommand::CheckUi { game } => {
            let game = resolve_game(game, "Indiquer le dossier du jeu après --check-ui")?;
            frontend::validate(&game)
        }
        #[cfg(not(feature = "demo"))]
        CliCommand::CheckMap { folder, json } => drive::map_sdk::check_with_options(&folder, json),
        #[cfg(not(feature = "demo"))]
        CliCommand::ExportMapExample { folder } => drive::map_sdk::export_example(&folder),
        #[cfg(not(feature = "demo"))]
        CliCommand::InventoryPcStage {
            country,
            number,
            game,
        } => {
            let game = resolve_game(game, "Indiquer le dossier du jeu")?;
            drive::map_sdk::inventory(&game, &country, number)
        }
        #[cfg(not(feature = "demo"))]
        CliCommand::DriveMap {
            folder,
            timed,
            spawn,
            car,
            game,
        } => {
            let game = resolve_game(game, "Indiquer le dossier du jeu")?;
            frontend::run_map(&game, folder, timed, spawn, car)
        }
        CliCommand::Export206SdkProfile { folder } => drive::export_206_profile(&folder),
        CliCommand::ListCars => {
            for (id, name) in drive::catalog()? {
                println!("{id}\t{name}");
            }
            Ok(())
        }
        CliCommand::CheckCar { id, game } => {
            let game = resolve_game(game, "Indiquer le dossier du jeu")?;
            drive::check_car(&game, &id)
        }
        CliCommand::Sdk { game } => {
            let game = resolve_game(game, "Indiquer le dossier du jeu")?;
            frontend::run_sdk(&game)
        }
        CliCommand::Drive {
            manual,
            stage,
            car,
            game,
        } => {
            let game = resolve_game(game, "Indiquer le dossier du jeu après --drive")?;
            frontend::run_drive(&game, car, manual, stage)
        }
        CliCommand::LegacyExport {
            export_car,
            game,
            output,
        } => export::run_legacy_export(export_car, &game, &output),
    }
}

#[cfg(test)]
mod cli_tests {
    use super::*;

    fn os(items: &[&str]) -> Vec<OsString> {
        items.iter().map(OsString::from).collect()
    }

    #[test]
    fn help_flag_works_anywhere() {
        assert_eq!(parse_cli(os(&["--help"])).unwrap(), CliCommand::Help);
        assert_eq!(parse_cli(os(&["-h"])).unwrap(), CliCommand::Help);
        assert_eq!(
            parse_cli(os(&["--drive", "--help"])).unwrap(),
            CliCommand::Help
        );
    }

    #[test]
    fn drive_options_are_order_agnostic() {
        let a = parse_cli(os(&[
            "--drive",
            "--manual",
            "--stage",
            "sweden-1",
            "--car",
            "stratos",
            "C:/Games/CMR2",
        ]))
        .unwrap();
        let b = parse_cli(os(&[
            "--drive",
            "--car",
            "stratos",
            "C:/Games/CMR2",
            "--stage",
            "sweden-1",
            "--manual",
        ]))
        .unwrap();
        assert_eq!(a, b);
        assert_eq!(
            a,
            CliCommand::Drive {
                manual: true,
                stage: drive::Stage::Sweden,
                car: Some("stratos".to_owned()),
                game: Some(PathBuf::from("C:/Games/CMR2")),
            }
        );
    }

    #[test]
    fn drive_rejects_invalid_stage() {
        assert!(parse_cli(os(&["--drive", "--stage", "mars-1"])).is_err());
    }

    #[test]
    fn stage_from_cli_id_covers_known_stages() {
        assert_eq!(drive::Stage::from_cli_id("finland-1"), Some(drive::Stage::Finland));
        assert_eq!(drive::Stage::from_cli_id("finland-10"), Some(drive::Stage::Finland10));
        assert_eq!(drive::Stage::from_cli_id("greece-11"), Some(drive::Stage::Greece11));
        assert_eq!(drive::Stage::from_cli_id("uk-1"), Some(drive::Stage::Uk));
        assert_eq!(drive::Stage::from_cli_id("unknown"), None);
    }

    #[cfg(not(feature = "demo"))]
    #[test]
    fn drive_map_and_check_map_are_order_agnostic() {
        let a = parse_cli(os(&["--drive-map", "maps/test", "--car", "mini", "--at-m", "150"])).unwrap();
        let b = parse_cli(os(&["--drive-map", "--at-m", "150", "--car", "mini", "maps/test"])).unwrap();
        assert_eq!(a, b);
        assert!(parse_cli(os(&["--drive-map", "maps/test", "--timed", "--at", "2"])).is_err());

        let c = parse_cli(os(&["--check-map", "maps/test", "--json"])).unwrap();
        let d = parse_cli(os(&["--check-map", "--json", "maps/test"])).unwrap();
        assert_eq!(c, d);
    }
}
