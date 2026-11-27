#![cfg_attr(
    all(windows, feature = "demo", not(test)),
    windows_subsystem = "windows"
)]

mod car;
#[cfg(feature = "demo")]
mod demo;
mod drive;
mod frontend;
mod gamepad;

use flate2::read::GzDecoder;
use std::{
    collections::BTreeMap,
    env, fs,
    io::{self, Read, Write},
    path::{Path, PathBuf},
};

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

fn field<const N: usize>(data: &[u8], offset: usize) -> io::Result<[u8; N]> {
    data.get(offset..offset + N)
        .and_then(|bytes| bytes.try_into().ok())
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "Champ binaire tronqué"))
}

fn u16_at(data: &[u8], offset: usize) -> io::Result<u16> {
    Ok(u16::from_le_bytes(field(data, offset)?))
}

fn u32_at(data: &[u8], offset: usize) -> io::Result<u32> {
    Ok(u32::from_le_bytes(field(data, offset)?))
}

fn decode(path: &Path) -> Result<Vec<u8>> {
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

fn archive(data: &[u8]) -> Result<BTreeMap<&str, &[u8]>> {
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

struct CollisionMesh {
    vertices: Vec<[f64; 3]>,
    surfaces: BTreeMap<u16, Vec<[usize; 3]>>,
}

fn collision_mesh(data: &[u8]) -> Result<CollisionMesh> {
    let mut vertex_count_offset = 20;
    for offset in (8..18).step_by(2) {
        let count = i16::from_le_bytes(field(data, offset)?);
        vertex_count_offset += usize::try_from(count)? * 8;
    }
    let vertices = u16_at(data, vertex_count_offset)? as usize;
    let vertex_start = vertex_count_offset + 4;
    let triangle_count_offset = vertex_start + vertices * 12;
    let triangles = u16_at(data, triangle_count_offset)? as usize;
    let triangle_start = triangle_count_offset + 4;
    let vertex_data = data
        .get(vertex_start..triangle_count_offset)
        .ok_or("Sommets HPC tronqués")?;
    let triangle_data = data
        .get(triangle_start..triangle_start + triangles * 8)
        .ok_or("Triangles HPC tronqués")?;

    let mut positions = Vec::with_capacity(vertices);
    for vertex in vertex_data.chunks_exact(12) {
        let fixed = |offset| -> io::Result<f64> {
            Ok(f64::from(i32::from_le_bytes(field(vertex, offset)?)) / 65536.0)
        };
        // Reflect the PC track's X axis, then express the result in Z-up OBJ axes.
        positions.push([-fixed(0)?, -fixed(8)?, fixed(4)?]);
    }

    let mut surfaces = BTreeMap::<u16, Vec<[usize; 3]>>::new();
    for triangle in triangle_data.chunks_exact(8) {
        let indices = [
            u16_at(triangle, 0)?,
            u16_at(triangle, 4)?,
            u16_at(triangle, 2)?,
        ];
        if indices.iter().any(|&index| usize::from(index) >= vertices) {
            return Err("Indice de sommet HPC hors limites".into());
        }
        let surface = u16_at(triangle, 6)? & 0x7f;
        surfaces
            .entry(surface)
            .or_default()
            .push(indices.map(usize::from));
    }
    Ok(CollisionMesh {
        vertices: positions,
        surfaces,
    })
}

impl CollisionMesh {
    fn obj(&self) -> io::Result<Vec<u8>> {
        let mut obj = Vec::new();
        writeln!(obj, "# Finlande 1 - collisions, axe vertical Z")?;
        for [x, y, z] in &self.vertices {
            writeln!(obj, "v {x} {y} {z}")?;
        }
        for (surface, faces) in &self.surfaces {
            writeln!(obj, "g surface_{surface}")?;
            for face in faces {
                let [a, b, c] = face.map(|index| index + 1);
                writeln!(obj, "f {a} {b} {c}")?;
            }
        }
        Ok(obj)
    }
}

fn write_export(output: &Path, obj: &[u8]) -> Result<()> {
    if let Some(parent) = output.parent().filter(|path| !path.as_os_str().is_empty()) {
        fs::create_dir_all(parent)?;
    }
    fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(output)?
        .write_all(obj)?;
    println!("Export : {}", output.display());
    Ok(())
}

struct CarMaterials<'a> {
    mtl: Vec<u8>,
    textures: BTreeMap<String, &'a [u8]>,
}

fn car_materials<'a>(car: &car::Export, texture_archive: &'a [u8]) -> Result<CarMaterials<'a>> {
    let archive = archive(texture_archive)?;
    let mut materials = Vec::new();
    let mut textures = BTreeMap::new();
    for name in &car.textures {
        let filename = format!("{name}.dds");
        let dds = archive
            .get(filename.as_str())
            .ok_or_else(|| format!("Texture absente : {filename}"))?;
        if !dds.starts_with(b"DDS ") {
            return Err(format!("Texture DDS invalide : {filename}").into());
        }
        writeln!(materials, "newmtl {name}\nKd 1 1 1\nmap_Kd {filename}")?;
        if matches!(name.as_str(), "ap2glodf" | "ap2glidf") {
            writeln!(materials, "map_d -imfchan m {filename}")?;
        }
        writeln!(materials)?;
        textures.insert(filename, *dds);
    }
    if let Some(texture) = car.exhaust_texture {
        writeln!(
            materials,
            "newmtl {}\nKd 1 1 1\nmap_Kd {texture}.dds\nmap_d -imfchan m {texture}.dds\n",
            car::EXHAUST_MATERIAL,
        )?;
    }
    Ok(CarMaterials {
        mtl: materials,
        textures,
    })
}

fn write_car_export(output: &Path, car_data: &[u8], texture_archive: &[u8]) -> Result<()> {
    let stem = output
        .file_stem()
        .and_then(|stem| stem.to_str())
        .filter(|stem| !stem.contains(['\n', '\r']))
        .ok_or("Nom d’export de la 206 invalide")?;
    let asset_dir_name = format!("{stem}-textures");
    let assets = output.with_file_name(&asset_dir_name);
    let mtl_name = format!("{asset_dir_name}/peugeot-206.mtl");
    let car = car::export_206(car_data, &mtl_name)?;
    let materials = car_materials(&car, texture_archive)?;
    if output.exists() || assets.exists() {
        return Err("Le fichier OBJ ou son dossier de textures existe déjà".into());
    }
    if let Some(parent) = output.parent().filter(|path| !path.as_os_str().is_empty()) {
        fs::create_dir_all(parent)?;
    }
    fs::create_dir(&assets)?;
    for (filename, dds) in materials.textures {
        fs::write(assets.join(filename), dds)?;
    }
    fs::write(assets.join("peugeot-206.mtl"), materials.mtl)?;
    println!(
        "206 : {} pièces, {} sommets, {} triangles, {} textures",
        car.parts,
        car.vertices,
        car.triangles,
        car.textures.len()
    );
    write_export(output, &car.obj)
}

fn main() -> Result<()> {
    let mut args = env::args_os().skip(1).peekable();
    #[cfg(feature = "demo")]
    if args.peek().is_none() {
        std::panic::set_hook(Box::new(|panic| demo::report_error(&panic.to_string())));
        return demo::run().inspect_err(|error| demo::report_error(&error.to_string()));
    }
    if args.peek().is_none() || args.next_if(|arg| arg == "--play").is_some() {
        let skip_intro = args.next_if(|arg| arg == "--skip-intro").is_some();
        let game = args
            .next()
            .map(PathBuf::from)
            .or_else(frontend::default_game)
            .ok_or("Indiquer le dossier du jeu après --play")?;
        if args.next().is_some() {
            return Err("Usage : cmr2-import --play [--skip-intro] [dossier du jeu]".into());
        }
        return frontend::run(&game, skip_intro);
    }
    if args.next_if(|arg| arg == "--export-ui").is_some() {
        let game = args
            .next()
            .map(PathBuf::from)
            .or_else(frontend::default_game)
            .ok_or("Indiquer le dossier du jeu après --export-ui")?;
        if args.next().is_some() {
            return Err("Usage : cmr2-import --export-ui [dossier du jeu]".into());
        }
        frontend::validate(&game)?;
        return frontend::export(
            &game,
            &PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("target/exports/frontend-original"),
        );
    }
    if args.next_if(|arg| arg == "--check-ui").is_some() {
        let game = args
            .next()
            .map(PathBuf::from)
            .or_else(frontend::default_game)
            .ok_or("Indiquer le dossier du jeu après --check-ui")?;
        if args.next().is_some() {
            return Err("Usage : cmr2-import --check-ui [dossier du jeu]".into());
        }
        return frontend::validate(&game);
    }
    if !cfg!(feature = "demo") {
        if let Some(command) =
            args.next_if(|arg| arg == "--check-map" || arg == "--export-map-example")
        {
            let folder = PathBuf::from(args.next().ok_or("Indiquer le dossier SDK Map")?);
            if args.next().is_some() {
                return Err("Usage : --check-map ou --export-map-example <dossier SDK Map>".into());
            }
            return if command == "--check-map" {
                drive::map_sdk::check(&folder)
            } else {
                drive::map_sdk::export_example(&folder)
            };
        }
        if args.next_if(|arg| arg == "--inventory-pc-stage").is_some() {
            let country = args
                .next()
                .and_then(|s| s.into_string().ok())
                .ok_or("Indiquer le pays PC")?;
            let number = args
                .next()
                .and_then(|s| s.into_string().ok())
                .and_then(|s| s.parse().ok())
                .ok_or("Indiquer le numéro de spéciale PC")?;
            let game = args
                .next()
                .map(PathBuf::from)
                .or_else(frontend::default_game)
                .ok_or("Indiquer le dossier du jeu")?;
            if args.next().is_some() {
                return Err("Usage : --inventory-pc-stage <pays> <numéro> [dossier du jeu]".into());
            }
            return drive::map_sdk::inventory(&game, &country, number);
        }
        if args.next_if(|arg| arg == "--drive-map").is_some() {
            let folder = PathBuf::from(args.next().ok_or("Indiquer le dossier SDK Map")?);
            let timed = args.next_if(|s| s == "--timed").is_some();
            let checkpoint = if !timed && args.next_if(|s| s == "--at").is_some() {
                args.next()
                    .and_then(|s| s.into_string().ok())
                    .and_then(|s| s.parse().ok())
                    .ok_or("Indiquer un numéro de passage après --at")?
            } else {
                0
            };
            let car = if args.next_if(|s| s == "--car").is_some() {
                let id = args
                    .next()
                    .and_then(|s| s.into_string().ok())
                    .ok_or("Indiquer un identifiant de voiture")?;
                (id != "206").then_some(id)
            } else {
                None
            };
            let game = args
                .next()
                .map(PathBuf::from)
                .or_else(frontend::default_game)
                .ok_or("Indiquer le dossier du jeu")?;
            if args.next().is_some() {
                return Err("Usage : --drive-map <dossier> [--timed | --at <passage>] [--car <id>] [dossier du jeu]".into());
            }
            return frontend::run_map(&game, folder, timed, checkpoint, car);
        }
    }
    if args.next_if(|arg| arg == "--cars").is_some() {
        if args.next().is_some() {
            return Err("Usage : cmr2-import --cars".into());
        }
        println!("206\tPeugeot 206 WRC");
        for (id, name) in drive::catalog()? {
            println!("{id}\t{name}");
        }
        return Ok(());
    }
    if args.next_if(|arg| arg == "--check-car").is_some() {
        let id = args
            .next()
            .ok_or("Usage : cmr2-import --check-car <id> [dossier du jeu]")?;
        let game = args
            .next()
            .map(PathBuf::from)
            .or_else(frontend::default_game)
            .ok_or("Indiquer le dossier du jeu")?;
        if args.next().is_some() {
            return Err("Usage : cmr2-import --check-car <id> [dossier du jeu]".into());
        }
        return drive::check_car(&game, id.to_str().ok_or("Identifiant de voiture invalide")?);
    }
    if args.next_if(|arg| arg == "--sdk").is_some() {
        let game = args
            .next()
            .map(PathBuf::from)
            .or_else(frontend::default_game)
            .ok_or("Indiquer le dossier du jeu")?;
        if args.next().is_some() {
            return Err("Usage : cmr2-import --sdk [dossier du jeu]".into());
        }
        return frontend::run_sdk(&game);
    }
    if args.next_if(|arg| arg == "--drive").is_some() {
        let manual = args.next_if(|arg| arg == "--manual").is_some();
        let stage = if args.next_if(|arg| arg == "--stage").is_some() {
            match args.next().as_deref().and_then(std::ffi::OsStr::to_str) {
                Some("finland-1") => drive::Stage::Finland,
                Some("france-1") if !cfg!(feature = "demo") => drive::Stage::France,
                Some("sweden-1") if !cfg!(feature = "demo") => drive::Stage::Sweden,
                _ => {
                    return Err(
                        "Spéciale indisponible. Valeurs en développement : finland-1, france-1, sweden-1"
                            .into(),
                    );
                }
            }
        } else {
            drive::Stage::Finland
        };
        let id = if args.next_if(|arg| arg == "--car").is_some() {
            Some(
                args.next()
                    .ok_or("Indiquer l’identifiant après --drive --car")?,
            )
        } else {
            None
        };
        let game = args
            .next()
            .map(PathBuf::from)
            .or_else(frontend::default_game)
            .ok_or("Indiquer le dossier du jeu après --drive")?;
        if args.next().is_some() {
            return Err(
                "Usage : cmr2-import --drive [--manual] [--stage <id>] [--car <id>] [dossier du jeu]".into(),
            );
        }
        let id = id
            .filter(|id| id != "206")
            .map(|id| id.into_string())
            .transpose()
            .map_err(|_| "Identifiant de voiture invalide")?;
        return frontend::run_drive(&game, id, manual, stage);
    }
    let export_car = args.next_if(|arg| arg == "--car").is_some();
    let game = PathBuf::from(
        args.next()
            .ok_or("Usage : cmr2-import [--car] <dossier du jeu> [fichier.obj]\n        cmr2-import --drive [dossier du jeu]")?,
    );
    let default_output = if export_car {
        "target/exports/peugeot-206-export/peugeot-206.obj"
    } else {
        "target/exports/finlande-01-collision.obj"
    };
    let output = args
        .next()
        .map_or_else(|| PathBuf::from(default_output), PathBuf::from);
    if args.next().is_some() {
        return Err("Trop d’arguments".into());
    }

    let car = decode(&game.join("Game/Cars/206a1N.c3d"))?;
    let textures = decode(&game.join("Game/Cars/206a1.bfl"))?;
    if export_car {
        return write_car_export(&output, &car, &textures);
    }
    if field::<4>(&car, 0)? != *b"PP_F" {
        return Err("Signature C3D de la 206 invalide".into());
    }
    println!(
        "206 : {} maillages déclarés, {} textures DDS dans son archive",
        u16_at(&car, 0x1a)?,
        archive(&textures)?
            .keys()
            .filter(|name| name.ends_with(".dds"))
            .count()
    );

    let stage = decode(&game.join("Game/Tracks/Finland/fin01hi.bfl"))?;
    let entries = archive(&stage)?;
    let hpc = entries
        .get("fin01.hpc")
        .ok_or("fin01.hpc absent de fin01hi.bfl")?;
    let collision = collision_mesh(hpc)?;
    let vertices = collision.vertices.len();
    let triangles: usize = collision.surfaces.values().map(Vec::len).sum();
    let surfaces = collision.surfaces.len();
    println!(
        "Finlande 1 : {vertices} sommets, {triangles} triangles, {surfaces} identifiants de surface"
    );
    write_export(&output, &collision.obj()?)
}
