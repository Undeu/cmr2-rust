#[allow(unused_imports)]
use super::*;
pub(super) const DYNAMIC_SCENERY_BATCH: usize = 3_000;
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
}

pub(super) struct PropVertex {
    pub(super) index: usize,
    pub(super) prop: usize,
    pub(super) original: Vertex,
    pub(super) pole_stump: bool,
}

pub(super) fn mirror_lod_culled(min: Vec3, max: Vec3, eye: Vec2) -> bool {
    let center = ((min + max) * 0.5).xz();
    let dist = eye.distance(center);
    let radius = (max - min).length() * 0.5;
    dist > 25.0 && radius / dist < 0.015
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

    pub(super) fn update_props_for_shadows(&mut self, props: &[Option<PropTransform>]) {
        if !self.has_moved_prop(props) {
            self.dynamic_min = self.min;
            self.dynamic_max = self.max;
            return;
        }
        let SceneryMesh::Dynamic { mesh, .. } = &mut self.mesh else {
            return;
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
    }

    pub(super) fn draw_if_visible(
        &mut self,
        props: &[Option<PropTransform>],
        eye: Vec2,
        max_distance: Option<f32>,
        frustum: &Frustum,
        mirror_lod: bool,
    ) {
        if !self.has_moved_prop(props) {
            if let Some(limit) = max_distance
                && eye.distance_squared(eye.clamp(self.min.xz(), self.max.xz())) >= limit * limit
            {
                return;
            }
            if mirror_lod && mirror_lod_culled(self.min, self.max, eye) {
                return;
            }
            if !frustum.intersects_aabb(self.min, self.max) {
                return;
            }
            match &self.mesh {
                SceneryMesh::Static(mesh) | SceneryMesh::Dynamic { rest: mesh, .. } => {
                    draw_static_mesh(mesh);
                }
            }
            return;
        }
        let SceneryMesh::Dynamic { mesh, .. } = &mut self.mesh else {
            return;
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
        if let Some(limit) = max_distance
            && eye.distance_squared(eye.clamp(min.xz(), max.xz())) >= limit * limit
        {
            return;
        }
        if mirror_lod && mirror_lod_culled(min, max, eye) {
            return;
        }
        if !frustum.intersects_aabb(min, max) {
            return;
        }
        draw_mesh(mesh);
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
            eye
        ));
        // Same small prop at 15m -> within 25m -> kept
        assert!(!mirror_lod_culled(
            vec3(-0.5, 0.0, 14.5),
            vec3(0.5, 1.0, 15.5),
            eye
        ));
        // Large forest/building batch (radius ~12m) at 100m -> ratio 0.12 -> kept
        assert!(!mirror_lod_culled(
            vec3(-10.0, 0.0, 90.0),
            vec3(10.0, 10.0, 110.0),
            eye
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
) -> Result<(Vec<StaticMesh>, Vec<StaticMesh>)> {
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
        let mesh = StaticMesh::new(&vertices, &indices, Some(texture));
        if alpha_cutout {
            cutout.push(mesh);
        } else {
            opaque.push(mesh);
        }
    }
    Ok((opaque, cutout))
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
        for ((_, _, double_sided), cell) in material.cells {
            let has_props = cell.iter().any(|s| s.prop.is_some());
            if !has_props {
                let mut min = Vec3::splat(f32::INFINITY);
                let mut max = Vec3::splat(f32::NEG_INFINITY);
                let vertices: Vec<_> = cell
                    .iter()
                    .map(|scenery| {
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
                        vertex
                    })
                    .collect();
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
                });
                continue;
            }
            for chunk in cell.chunks(DYNAMIC_SCENERY_BATCH * 3) {
                let mut min = Vec3::splat(f32::INFINITY);
                let mut max = Vec3::splat(f32::NEG_INFINITY);
                let mut prop_vertices = Vec::new();
                let vertices: Vec<_> = chunk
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
                        if let Some(prop) = scenery.prop {
                            prop_vertices.push(PropVertex {
                                index,
                                prop,
                                original: vertex,
                                pole_stump: scenery.pole_stump,
                            });
                        }
                        vertex
                    })
                    .collect();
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
                });
            }
        }
    }
    Ok(meshes)
}

