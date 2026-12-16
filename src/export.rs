use std::{
    collections::BTreeMap,
    fmt, fs,
    io::{self, Write},
    path::Path,
};

use crate::{Result, archive, car, decode, field, u16_at};

/// Typed error enum at C3D/HPC binary parsing boundaries.
#[derive(Debug)]
#[allow(dead_code)]
pub(crate) enum C3dError {
    Format(cmr2_formats::FormatError),
    Io(io::Error),
    InvalidHeader(&'static str),
    MissingSection(&'static str),
    InvalidData(String),
}

impl fmt::Display for C3dError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Format(err) => write!(f, "{err}"),
            Self::Io(err) => write!(f, "{err}"),
            Self::InvalidHeader(msg) | Self::MissingSection(msg) => f.write_str(msg),
            Self::InvalidData(msg) => f.write_str(msg),
        }
    }
}

impl std::error::Error for C3dError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Format(err) => Some(err),
            Self::Io(err) => Some(err),
            _ => None,
        }
    }
}

impl From<io::Error> for C3dError {
    fn from(err: io::Error) -> Self {
        Self::Io(err)
    }
}

impl From<cmr2_formats::FormatError> for C3dError {
    fn from(err: cmr2_formats::FormatError) -> Self {
        Self::Format(err)
    }
}

pub(crate) struct CollisionMesh {
    pub(crate) vertices: Vec<[f64; 3]>,
    pub(crate) surfaces: BTreeMap<u16, Vec<[usize; 3]>>,
}

pub(crate) fn collision_mesh(data: &[u8]) -> Result<CollisionMesh> {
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
        .ok_or(C3dError::MissingSection("Sommets HPC tronqués"))?;
    let triangle_data = data
        .get(triangle_start..triangle_start + triangles * 8)
        .ok_or(C3dError::MissingSection("Triangles HPC tronqués"))?;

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

pub(crate) struct CarMaterials<'a> {
    pub(crate) mtl: Vec<u8>,
    pub(crate) textures: BTreeMap<String, &'a [u8]>,
}

pub(crate) fn car_materials<'a>(car: &car::Export, texture_archive: &'a [u8]) -> Result<CarMaterials<'a>> {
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

pub(crate) fn run_legacy_export(export_car: bool, game: &Path, output: &Path) -> Result<()> {
    let car = decode(&game.join("Game/Cars/206a1N.c3d"))?;
    let textures = decode(&game.join("Game/Cars/206a1.bfl"))?;
    if export_car {
        return write_car_export(output, &car, &textures);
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
    write_export(output, &collision.obj()?)
}

#[cfg(test)]
mod tests {
    use std::error::Error;

    use super::*;

    #[test]
    fn typed_io_error_enums_display_and_chain_sources() {
        let c3d_fmt = C3dError::from(cmr2_formats::FormatError::TruncatedArchive);
        assert_eq!(c3d_fmt.to_string(), "Archive tronquée");
        assert!(c3d_fmt.source().is_some());

        let c3d_sec = C3dError::MissingSection("Sommets HPC tronqués");
        assert_eq!(c3d_sec.to_string(), "Sommets HPC tronqués");
        assert!(c3d_sec.source().is_none());

        let map_io = crate::drive::map_sdk::MapSdkError::from(io::Error::other("io"));
        assert_eq!(map_io.to_string(), "io");
        assert!(map_io.source().is_some());

        let map_inv = crate::drive::map_sdk::MapSdkError::InvalidManifest("bad".into());
        assert_eq!(map_inv.to_string(), "bad");
        assert!(map_inv.source().is_none());

        let car_io = crate::car::CarSdkError::from(io::Error::other("missing"));
        assert_eq!(car_io.to_string(), "missing");
        assert!(car_io.source().is_some());

        let car_spec = crate::car::CarSdkError::InvalidSpec("bad spec".into());
        assert_eq!(car_spec.to_string(), "bad spec");
        assert!(car_spec.source().is_none());
    }
}
