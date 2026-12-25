use std::{
    collections::BTreeMap,
    fs,
    io::{self, Write},
    path::Path,
};

use crate::{Result, archive, car, decode, field, u16_at};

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
        .ok_or("Sommets HPC tronqués")?;
    let triangle_data = data
        .get(triangle_start..triangle_start + triangles * 8)
        .ok_or("Triangles HPC tronqués")?;

    let mut positions = Vec::with_capacity(vertices);
    for vertex in vertex_data.chunks_exact(12) {
        let fixed = |offset| -> io::Result<f64> {
            Ok(f64::from(i32::from_le_bytes(field(vertex, offset)?)) / 65536.0)
        };
        // Reflect the PC track's X axis and keep native Y-up engine axes (Y up, +Z forward, +X left).
        positions.push([-fixed(0)?, fixed(4)?, fixed(8)?]);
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
            // Convert native Y-up engine axes to Z-up OBJ axes on export only.
            writeln!(obj, "v {x} {} {y}", -z)?;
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
    use super::*;

    #[test]
    fn collision_mesh_obj_converts_native_y_up_to_z_up() {
        let mesh = CollisionMesh {
            vertices: vec![[-1.5, 2.0, 3.5], [4.0, -0.5, -2.25], [0.0, 1.0, 0.0]],
            surfaces: BTreeMap::from([(7, vec![[0, 1, 2]])]),
        };
        let obj = String::from_utf8(mesh.obj().expect("serialize obj")).expect("utf8 obj");
        assert_eq!(
            obj,
            concat!(
                "# Finlande 1 - collisions, axe vertical Z\n",
                "v -1.5 -3.5 2\n",
                "v 4 2.25 -0.5\n",
                "v 0 -0 1\n",
                "g surface_7\n",
                "f 1 2 3\n",
            )
        );
    }
}
