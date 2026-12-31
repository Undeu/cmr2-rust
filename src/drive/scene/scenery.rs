use crate::Result;
use crate::drive::props::PropTransform;
use crate::drive::stage_model::{GroundMaterial, SceneryMaterial};
use crate::drive::track_to_world;
use crate::gfx::{
    Mat4, Mesh, RtSceneBuilder, StaticMesh, Texture2D, Vec2, Vec3, Vec4, Vertex, WHITE,
    draw_mesh, draw_static_mesh, vec2, vec3,
};
use glam::Vec3Swizzles;

use super::car_mesh::car_image;

pub(super) const DYNAMIC_SCENERY_BATCH: usize = 3_000;
pub(super) const TERRAIN_CHUNK_SIZE: f32 = 96.0;

pub(super) struct TerrainChunk {
    pub(super) mesh: StaticMesh,
    pub(super) min: Vec3,
    pub(super) max: Vec3,
}

#[inline]
pub(super) fn aabb_in_headlight_reach(
    min: Vec3,
    max: Vec3,
    origin: Vec3,
    dir: Vec3,
    range: f32,
) -> bool {
    let closest = origin.clamp(min, max);
    let r = range + 4.0;
    if closest.distance_squared(origin) > r * r {
        return false;
    }
    let fx = if dir.x >= 0.0 { max.x } else { min.x };
    let fy = if dir.y >= 0.0 { max.y } else { min.y };
    let fz = if dir.z >= 0.0 { max.z } else { min.z };
    (vec3(fx, fy, fz) - origin).dot(dir) > 0.0
}

fn bin_terrain_triangles(
    vertices: &[Vertex],
) -> std::collections::BTreeMap<(i32, i32), (Vec<Vertex>, Vec3, Vec3)> {
    let mut cells: std::collections::BTreeMap<(i32, i32), (Vec<Vertex>, Vec3, Vec3)> =
        std::collections::BTreeMap::new();
    let inv_size = 1.0 / TERRAIN_CHUNK_SIZE;
    for tri in vertices.chunks_exact(3) {
        let avg_x = (tri[0].position.x + tri[1].position.x + tri[2].position.x) * (1.0 / 3.0);
        let avg_z = (tri[0].position.z + tri[1].position.z + tri[2].position.z) * (1.0 / 3.0);
        let key = ((avg_x * inv_size).floor() as i32, (avg_z * inv_size).floor() as i32);
        let entry = cells.entry(key).or_insert_with(|| {
            (
                Vec::new(),
                Vec3::splat(f32::INFINITY),
                Vec3::splat(f32::NEG_INFINITY),
            )
        });
        for &v in tri {
            entry.1 = entry.1.min(v.position);
            entry.2 = entry.2.max(v.position);
            entry.0.push(v);
        }
    }
    cells
}

pub(super) struct Frustum {
    pub(super) planes: [Vec4; 6],
}

impl Frustum {
    pub(super) fn from_view_proj(vp: Mat4) -> Self {
        let r0 = vp.row(0);
        let r1 = vp.row(1);
        let r2 = vp.row(2);
        let r3 = vp.row(3);
        Self {
            planes: [
                r3 + r0, // left
                r3 - r0, // right
                r3 + r1, // bottom
                r3 - r1, // top
                r2,      // near (wgpu z >= 0)
                r3 - r2, // far  (wgpu z <= w)
            ],
        }
    }

    #[inline]
    pub(super) fn intersects_aabb(&self, min: Vec3, max: Vec3) -> bool {
        for p in &self.planes {
            let px = if p.x >= 0.0 { max.x } else { min.x };
            let py = if p.y >= 0.0 { max.y } else { min.y };
            let pz = if p.z >= 0.0 { max.z } else { min.z };
            if p.x * px + p.y * py + p.z * pz + p.w < 0.0 {
                return false;
            }
        }
        true
    }
}

pub(super) enum SceneryMesh {
    Static(StaticMesh),
    Dynamic {
        rest: StaticMesh,
        mesh: Mesh,
        prop_ids: Vec<usize>,
    },
}

pub(super) struct SceneryBatch {
    pub(super) mesh: SceneryMesh,
    pub(super) prop_vertices: Vec<PropVertex>,
    pub(super) min: Vec3,
    pub(super) max: Vec3,
    pub(super) dynamic_min: Vec3,
    pub(super) dynamic_max: Vec3,
    pub(super) double_sided: bool,
    pub(super) has_retro: bool,
}

pub(super) struct PropVertex {
    pub(super) index: usize,
    pub(super) prop: usize,
    pub(super) original: Vertex,
    pub(super) pole_stump: bool,
}

pub(super) fn mirror_lod_culled(min: Vec3, max: Vec3, eye: Vec2, res_scale: f32) -> bool {
    let center = ((min + max) * 0.5).xz();
    let dist = eye.distance(center);
    let radius = (max - min).length() * 0.5;
    let s = res_scale.clamp(0.20, 1.0);
    dist > 25.0 * s.max(0.35) && radius / dist < 0.015 / s
}

#[inline]
fn aabb_is_visible(
    min: Vec3,
    max: Vec3,
    eye: Vec2,
    max_distance: Option<f32>,
    frustum: &Frustum,
    mirror_lod_scale: Option<f32>,
) -> bool {
    if let Some(limit) = max_distance
        && eye.distance_squared(eye.clamp(min.xz(), max.xz())) >= limit * limit
    {
        return false;
    }
    if let Some(res_scale) = mirror_lod_scale
        && mirror_lod_culled(min, max, eye, res_scale)
    {
        return false;
    }
    frustum.intersects_aabb(min, max)
}

impl SceneryBatch {
    #[inline]
    pub(super) fn has_moved_prop(&self, props: &[Option<PropTransform>]) -> bool {
        match &self.mesh {
            SceneryMesh::Static(_) => false,
            SceneryMesh::Dynamic { prop_ids, .. } => {
                prop_ids.iter().any(|&id| props[id].is_some())
            }
        }
    }

    fn update_prop_vertices(&mut self, props: &[Option<PropTransform>]) -> bool {
        if !self.has_moved_prop(props) {
            self.dynamic_min = self.min;
            self.dynamic_max = self.max;
            return false;
        }
        let SceneryMesh::Dynamic { mesh, .. } = &mut self.mesh else {
            return false;
        };
        let (mut min, mut max) = (self.min, self.max);
        for PropVertex {
            index,
            prop,
            original,
            pole_stump,
        } in &self.prop_vertices
        {
            let vertex = &mut mesh.vertices[*index];
            if let Some(transform) = props[*prop].filter(|p| !(*pole_stump && p.detached)) {
                let offset = original.aux.truncate();
                vertex.position = transform.position
                    + transform.axes * (original.position + offset - transform.origin);
                // These vertices are already in world space.
                vertex.aux = Vec4::new(0.0, 0.0, 0.0, original.aux.w);
                vertex.normal = (transform.axes * original.normal).normalize_or_zero();
                min = min.min(vertex.position);
                max = max.max(vertex.position);
            } else {
                vertex.position = original.position;
                vertex.aux = original.aux;
                vertex.normal = original.normal;
            }
        }
        self.dynamic_min = min;
        self.dynamic_max = max;
        true
    }

    pub(super) fn update_props_for_shadows(&mut self, props: &[Option<PropTransform>]) {
        self.update_prop_vertices(props);
    }

    pub(super) fn draw_if_visible(
        &mut self,
        props: &[Option<PropTransform>],
        eye: Vec2,
        max_distance: Option<f32>,
        frustum: &Frustum,
        mirror_lod_scale: Option<f32>,
        headlights: Option<(Vec3, Vec3, f32, f32)>,
    ) {
        let moved = self.update_prop_vertices(props);
        let (bmin, bmax) = if moved {
            (self.dynamic_min, self.dynamic_max)
        } else {
            (self.min, self.max)
        };
        if !aabb_is_visible(bmin, bmax, eye, max_distance, frustum, mirror_lod_scale) {
            return;
        }
        if let Some((hl_origin, hl_dir, base_range, retro_range)) = headlights {
            let eff_range = if self.has_retro {
                retro_range
            } else {
                base_range
            };
            crate::gfx::set_rt_headlights_allowed(aabb_in_headlight_reach(
                bmin, bmax, hl_origin, hl_dir, eff_range,
            ));
        }
        if !moved {
            match &self.mesh {
                SceneryMesh::Static(mesh) | SceneryMesh::Dynamic { rest: mesh, .. } => {
                    draw_static_mesh(mesh);
                }
            }
            return;
        }
        if let SceneryMesh::Dynamic { mesh, .. } = &self.mesh {
            draw_mesh(mesh);
        }
    }
}

#[cfg(test)]
mod mirror_lod_tests {
    use super::*;

    #[test]
    fn mirror_lod_culls_small_distant_batches_and_keeps_large_or_near_ones() {
        let eye = vec2(0.0, 0.0);
        // Small prop (radius ~0.87m) at 100m -> ratio 0.0087 < 0.015 -> culled
        assert!(mirror_lod_culled(
            vec3(-0.5, 0.0, 99.5),
            vec3(0.5, 1.0, 100.5),
            eye,
            1.0
        ));
        // Same small prop at 15m -> within 25m -> kept at full scale
        assert!(!mirror_lod_culled(
            vec3(-0.5, 0.0, 14.5),
            vec3(0.5, 1.0, 15.5),
            eye,
            1.0
        ));
        // At chase scale (0.25), small prop at 15m is culled aggressively
        assert!(mirror_lod_culled(
            vec3(-0.5, 0.0, 14.5),
            vec3(0.5, 1.0, 15.5),
            eye,
            0.25
        ));
        // Large forest/building batch (radius ~12m) at 100m -> ratio 0.12 -> kept
        assert!(!mirror_lod_culled(
            vec3(-10.0, 0.0, 90.0),
            vec3(10.0, 10.0, 110.0),
            eye,
            1.0
        ));
    }

    #[test]
    fn terrain_binning_preserves_all_triangles_and_exact_aabbs() {
        let make_tri = |x: f32, z: f32| {
            [
                Vertex::lit(vec3(x, 1.0, z), Vec2::ZERO, WHITE, Vec3::Y),
                Vertex::lit(vec3(x + 2.0, 2.0, z), Vec2::ZERO, WHITE, Vec3::Y),
                Vertex::lit(vec3(x, 1.5, z + 3.0), Vec2::ZERO, WHITE, Vec3::Y),
            ]
        };
        let mut verts = Vec::new();
        verts.extend(make_tri(10.0, 10.0));
        verts.extend(make_tri(120.0, 10.0));
        verts.extend(make_tri(-50.0, 210.0));
        let cells = bin_terrain_triangles(&verts);
        assert_eq!(cells.len(), 3);
        let total: usize = cells.values().map(|(v, _, _)| v.len()).sum();
        assert_eq!(total, verts.len());
        for (cv, mn, mx) in cells.values() {
            for v in cv {
                assert!(v.position.x >= mn.x && v.position.x <= mx.x);
                assert!(v.position.y >= mn.y && v.position.y <= mx.y);
                assert!(v.position.z >= mn.z && v.position.z <= mx.z);
            }
        }
    }

    #[test]
    fn headlight_reach_culls_far_and_rear_aabbs() {
        let origin = Vec3::ZERO;
        let dir = Vec3::Z;
        // Ahead within range -> true
        assert!(aabb_in_headlight_reach(
            vec3(-5.0, -1.0, 20.0),
            vec3(5.0, 3.0, 40.0),
            origin,
            dir,
            70.0
        ));
        // Behind camera/headlights -> false
        assert!(!aabb_in_headlight_reach(
            vec3(-5.0, -1.0, -30.0),
            vec3(5.0, 3.0, -5.0),
            origin,
            dir,
            70.0
        ));
        // Far ahead beyond range -> false
        assert!(!aabb_in_headlight_reach(
            vec3(-5.0, -1.0, 150.0),
            vec3(5.0, 3.0, 220.0),
            origin,
            dir,
            70.0
        ));
    }
}

pub(super) fn stage_texture(bytes: &[u8], repeat: bool) -> Result<Texture2D> {
    let img = car_image(bytes)?;
    Ok(Texture2D::from_image_3d(&img, repeat))
}

pub(super) fn backdrop_plane(ground: &[GroundMaterial]) -> (Vec3, Vec2) {
    let mut min = Vec3::splat(f32::INFINITY);
    let mut max = Vec3::splat(f32::NEG_INFINITY);
    for material in ground {
        for vertex in &material.vertices {
            min = min.min(vertex.position);
            max = max.max(vertex.position);
        }
    }
    if min.y.is_finite() {
        let center = vec3((min.x + max.x) * 0.5, min.y - 1.0, (min.z + max.z) * 0.5);
        let size = vec2(
            (max.x - min.x).max(1500.0) + 600.0,
            (max.z - min.z).max(1500.0) + 600.0,
        );
        (center, size)
    } else {
        (
            track_to_world(vec3(850.0, -0.7, 750.0)),
            vec2(1500.0, 1500.0),
        )
    }
}

pub(super) fn stage_meshes(
    ground: Vec<GroundMaterial>,
    mut rt: Option<&mut RtSceneBuilder>,
) -> Result<(Vec<TerrainChunk>, Vec<TerrainChunk>)> {
    let mut opaque = Vec::new();
    let mut cutout = Vec::new();
    for material in ground
        .into_iter()
        .filter(|material| !material.vertices.is_empty())
    {
        let img = car_image(&material.texture)?;
        let alpha_cutout = img.bytes.chunks_exact(4).any(|px| px[3] < 128);
        let texture = Texture2D::from_image_3d(&img, material.repeat);
        let vertices: Vec<_> = material
            .vertices
            .iter()
            .map(|vertex| {
                Vertex::lit(
                    vertex.position,
                    vertex.uv,
                    WHITE,
                    vertex.normal.normalize_or_zero(),
                )
            })
            .collect();
        let indices: Vec<u32> = (0..vertices.len() as u32).collect();
        // Push once per GroundMaterial before spatial chunking to preserve RT TLAS geometry count.
        if let Some(rt) = rt.as_deref_mut() {
            rt.push_mesh(
                &vertices,
                &indices,
                Some(&texture),
                material.repeat,
                alpha_cutout,
                true,
                false,
            );
        }
        let target = if alpha_cutout {
            &mut cutout
        } else {
            &mut opaque
        };
        for (cell_verts, min, max) in bin_terrain_triangles(&vertices).into_values() {
            if cell_verts.is_empty() {
                continue;
            }
            let cell_indices: Vec<u32> = (0..cell_verts.len() as u32).collect();
            let mesh = StaticMesh::new(&cell_verts, &cell_indices, Some(texture.clone()));
            target.push(TerrainChunk { mesh, min, max });
        }
    }
    Ok((opaque, cutout))
}

fn build_scenery_vertices(
    cell: &[crate::drive::stage_model::SceneryVertex],
    retro: f32,
    mut prop_vertices: Option<&mut Vec<PropVertex>>,
) -> (Vec<Vertex>, Vec3, Vec3) {
    let mut min = Vec3::splat(f32::INFINITY);
    let mut max = Vec3::splat(f32::NEG_INFINITY);
    let vertices: Vec<_> = cell
        .iter()
        .enumerate()
        .map(|(index, scenery)| {
            let source = scenery.vertex;
            let offset = scenery.billboard_offset.unwrap_or_default();
            let r_xz = offset.xz().length();
            min = min.min(vec3(
                source.position.x - r_xz,
                source.position.y + offset.y.min(0.0),
                source.position.z - r_xz,
            ));
            max = max.max(vec3(
                source.position.x + r_xz,
                source.position.y + offset.y.max(0.0),
                source.position.z + r_xz,
            ));
            let normal = scenery
                .billboard_offset
                .map_or_else(|| source.normal.normalize_or_zero(), |_| Vec3::Y);
            let mut vertex = Vertex::lit(source.position, source.uv, WHITE, normal);
            vertex.aux = offset.extend(retro);
            if let (Some(out), Some(prop)) = (prop_vertices.as_deref_mut(), scenery.prop) {
                out.push(PropVertex {
                    index,
                    prop,
                    original: vertex,
                    pole_stump: scenery.pole_stump,
                });
            }
            vertex
        })
        .collect();
    (vertices, min, max)
}

pub(super) fn scenery_meshes(
    materials: Vec<SceneryMaterial>,
    mut rt: Option<&mut RtSceneBuilder>,
) -> Result<Vec<SceneryBatch>> {
    let mut meshes = Vec::new();
    for material in materials
        .into_iter()
        .filter(|material| !material.cells.is_empty())
    {
        let img = car_image(&material.texture)?;
        let texture = Texture2D::from_image_3d(&img, false);
        let retro = material.retroreflectivity;
        let has_retro = retro > 0.001;
        for ((_, _, double_sided), cell) in material.cells {
            let has_props = cell.iter().any(|s| s.prop.is_some());
            if !has_props {
                let (vertices, min, max) = build_scenery_vertices(&cell, retro, None);
                let indices: Vec<u32> = (0..vertices.len() as u32).collect();
                if let Some(rt) = rt.as_deref_mut() {
                    rt.push_mesh(
                        &vertices,
                        &indices,
                        Some(&texture),
                        false,
                        true,
                        false,
                        double_sided,
                    );
                }
                meshes.push(SceneryBatch {
                    mesh: SceneryMesh::Static(StaticMesh::new(
                        &vertices,
                        &indices,
                        Some(texture.clone()),
                    )),
                    prop_vertices: Vec::new(),
                    min,
                    max,
                    dynamic_min: min,
                    dynamic_max: max,
                    double_sided,
                    has_retro,
                });
                continue;
            }
            for chunk in cell.chunks(DYNAMIC_SCENERY_BATCH * 3) {
                let mut prop_vertices = Vec::new();
                let (vertices, min, max) =
                    build_scenery_vertices(chunk, retro, Some(&mut prop_vertices));
                let indices_u32: Vec<u32> = (0..vertices.len() as u32).collect();
                if let Some(rt) = rt.as_deref_mut() {
                    // Exclude movable/knockable props from the static RT TLAS so fallen signs,
                    // posts and shrubs never leave invisible ghost shadows in headlight rays.
                    let static_verts: Vec<_> = chunk
                        .chunks_exact(3)
                        .zip(vertices.chunks_exact(3))
                        .filter(|(src_tri, _)| src_tri.iter().all(|s| s.prop.is_none()))
                        .flat_map(|(_, dst_tri)| dst_tri.iter().copied())
                        .collect();
                    if !static_verts.is_empty() {
                        let static_indices: Vec<u32> = (0..static_verts.len() as u32).collect();
                        rt.push_mesh(
                            &static_verts,
                            &static_indices,
                            Some(&texture),
                            false,
                            true,
                            false,
                            double_sided,
                        );
                    }
                }
                let rest = StaticMesh::new(&vertices, &indices_u32, Some(texture.clone()));
                let mut prop_ids: Vec<usize> = prop_vertices.iter().map(|pv| pv.prop).collect();
                prop_ids.sort_unstable();
                prop_ids.dedup();
                meshes.push(SceneryBatch {
                    mesh: SceneryMesh::Dynamic {
                        rest,
                        mesh: Mesh {
                            indices: (0..vertices.len() as u16).collect(),
                            vertices,
                            texture: Some(texture.clone()),
                        },
                        prop_ids,
                    },
                    prop_vertices,
                    min,
                    max,
                    dynamic_min: min,
                    dynamic_max: max,
                    double_sided,
                    has_retro,
                });
            }
        }
    }
    Ok(meshes)
}
