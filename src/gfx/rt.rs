use std::collections::HashMap;
use std::sync::Arc;

use bytemuck::{Pod, Zeroable};
use wgpu::util::DeviceExt;

use super::gpu::{GpuTexture, srgb_to_linear_f32};
use super::types::{Texture2D, Vec3, Vertex};

pub(crate) const RT_MAX_TEXTURES: usize = 256;

pub(crate) const RT_FLAG_REPEAT: u32 = 1 << 0;
pub(crate) const RT_FLAG_ALPHA_TEST: u32 = 1 << 1;
pub(crate) const RT_FLAG_IS_TERRAIN: u32 = 1 << 2;
pub(crate) const RT_FLAG_DOUBLE_SIDED: u32 = 1 << 3;

const IDENTITY_3X4: [f32; 12] = [
    1.0, 0.0, 0.0, 0.0,
    0.0, 1.0, 0.0, 0.0,
    0.0, 0.0, 1.0, 0.0,
];

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub(crate) struct RtVertex {
    pub pos_u: [f32; 4],
    pub norm_v: [f32; 4],
    pub color: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub(crate) struct RtMeshMeta {
    pub first_vertex: u32,
    pub first_index: u32,
    pub tex_index: u32,
    pub flags: u32,
}

struct RtPartInput {
    vertices: Vec<RtVertex>,
    indices: Vec<u32>,
    tex_index: u32,
    flags: u32,
}

pub struct RtSceneBuilder {
    opaque_parts: Vec<RtPartInput>,
    alpha_parts: Vec<RtPartInput>,
    textures: Vec<Arc<GpuTexture>>,
    texture_map: HashMap<*const GpuTexture, u32>,
    warned_texture_overflow: bool,
}

impl Default for RtSceneBuilder {
    fn default() -> Self {
        Self::new()
    }
}

fn vertex_to_rt(v: &Vertex, pos: Vec3, normal: Vec3) -> RtVertex {
    let r = srgb_to_linear_f32(f32::from(v.color[0]) / 255.0);
    let g = srgb_to_linear_f32(f32::from(v.color[1]) / 255.0);
    let b = srgb_to_linear_f32(f32::from(v.color[2]) / 255.0);
    let a = f32::from(v.color[3]) / 255.0;
    RtVertex {
        pos_u: [pos.x, pos.y, pos.z, v.uv.x],
        norm_v: [normal.x, normal.y, normal.z, v.uv.y],
        color: [r, g, b, a],
    }
}

impl RtSceneBuilder {
    pub fn new() -> Self {
        Self {
            opaque_parts: Vec::new(),
            alpha_parts: Vec::new(),
            textures: Vec::new(),
            texture_map: HashMap::new(),
            warned_texture_overflow: false,
        }
    }

    fn intern_texture(&mut self, texture: Option<&Texture2D>) -> u32 {
        let Some(tex) = texture else {
            return 0;
        };
        let ptr = Arc::as_ptr(&tex.inner);
        if let Some(&idx) = self.texture_map.get(&ptr) {
            return idx;
        }
        // Slot 0 is reserved for white_texture.
        let next_idx = self.textures.len() + 1;
        if next_idx >= RT_MAX_TEXTURES {
            if !self.warned_texture_overflow {
                self.warned_texture_overflow = true;
                eprintln!(
                    "[rt] warning: RT_MAX_TEXTURES ({RT_MAX_TEXTURES}) atteint, repli sur texture blanche"
                );
            }
            return 0;
        }
        self.textures.push(tex.inner.clone());
        let idx = next_idx as u32;
        self.texture_map.insert(ptr, idx);
        idx
    }

    #[allow(clippy::too_many_arguments)]
    pub fn push_mesh(
        &mut self,
        vertices: &[Vertex],
        indices: &[u32],
        texture: Option<&Texture2D>,
        repeat: bool,
        alpha_test: bool,
        is_terrain: bool,
        double_sided: bool,
    ) {
        if vertices.is_empty() || indices.len() < 3 {
            return;
        }
        let tex_index = self.intern_texture(texture);
        let mut flags = 0u32;
        if repeat {
            flags |= RT_FLAG_REPEAT;
        }
        if alpha_test {
            flags |= RT_FLAG_ALPHA_TEST;
        }
        if is_terrain {
            flags |= RT_FLAG_IS_TERRAIN;
        }
        if double_sided {
            flags |= RT_FLAG_DOUBLE_SIDED;
        }

        let has_billboards = vertices
            .iter()
            .any(|v| v.aux.truncate().length_squared() > 1e-6);

        let (rt_verts, rt_indices) = if !has_billboards {
            let valid_tri_count = indices.len() / 3;
            let mut out_indices = Vec::with_capacity(valid_tri_count * 3);
            let vlen = vertices.len() as u32;
            for tri in indices.chunks_exact(3) {
                if tri[0] < vlen && tri[1] < vlen && tri[2] < vlen {
                    out_indices.extend_from_slice(tri);
                }
            }
            if out_indices.is_empty() {
                return;
            }
            let out_verts: Vec<RtVertex> = vertices
                .iter()
                .map(|v| vertex_to_rt(v, v.position, v.normal))
                .collect();
            (out_verts, out_indices)
        } else {
            let mut out_verts = Vec::with_capacity(indices.len());
            let mut out_indices = Vec::with_capacity(indices.len());
            let vlen = vertices.len();
            for tri in indices.chunks_exact(3) {
                let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
                if i0 >= vlen || i1 >= vlen || i2 >= vlen {
                    continue;
                }
                let vs = [&vertices[i0], &vertices[i1], &vertices[i2]];
                let is_bb = vs
                    .iter()
                    .any(|v| v.aux.truncate().length_squared() > 1e-6);
                if is_bb {
                    // Card A (oriented along X)
                    let base_a = out_verts.len() as u32;
                    for v in vs {
                        let off = Vec3::new(v.aux.x, v.aux.y, v.aux.z);
                        out_verts.push(vertex_to_rt(v, v.position + off, Vec3::Y));
                    }
                    out_indices.extend_from_slice(&[base_a, base_a + 1, base_a + 2]);
                    // Card B (perpendicular, rotated 90 deg around Y)
                    let base_b = out_verts.len() as u32;
                    for v in vs {
                        let off = Vec3::new(-v.aux.z, v.aux.y, v.aux.x);
                        out_verts.push(vertex_to_rt(v, v.position + off, Vec3::Y));
                    }
                    out_indices.extend_from_slice(&[base_b, base_b + 1, base_b + 2]);
                } else {
                    let base = out_verts.len() as u32;
                    for v in vs {
                        out_verts.push(vertex_to_rt(v, v.position, v.normal));
                    }
                    out_indices.extend_from_slice(&[base, base + 1, base + 2]);
                }
            }
            if out_indices.is_empty() {
                return;
            }
            (out_verts, out_indices)
        };

        let part = RtPartInput {
            vertices: rt_verts,
            indices: rt_indices,
            tex_index,
            flags,
        };
        if alpha_test {
            self.alpha_parts.push(part);
        } else {
            self.opaque_parts.push(part);
        }
    }

    pub fn is_empty(&self) -> bool {
        self.opaque_parts.is_empty() && self.alpha_parts.is_empty()
    }
}

pub(crate) struct GpuRtScene {
    pub id: u64,
    _opaque_blas: Option<wgpu::Blas>,
    _alpha_blas: Option<wgpu::Blas>,
    _tlas: wgpu::Tlas,
    _vertex_buf: wgpu::Buffer,
    _index_buf: wgpu::Buffer,
    _meta_buf: wgpu::Buffer,
    _textures: Vec<Arc<GpuTexture>>,
    pub bind_group: wgpu::BindGroup,
}

impl GpuRtScene {
    #[allow(clippy::too_many_arguments)]
    pub fn build(
        id: u64,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        rt_layout: &wgpu::BindGroupLayout,
        sampler_repeat: &wgpu::Sampler,
        sampler_clamp: &wgpu::Sampler,
        white_texture: &Arc<GpuTexture>,
        builder: RtSceneBuilder,
    ) -> Option<Self> {
        if builder.is_empty() {
            return None;
        }

        let opaque_count = builder.opaque_parts.len();
        let alpha_count = builder.alpha_parts.len();
        let total_parts = opaque_count + alpha_count;

        let total_verts: usize = builder
            .opaque_parts
            .iter()
            .chain(builder.alpha_parts.iter())
            .map(|p| p.vertices.len())
            .sum();
        let total_indices: usize = builder
            .opaque_parts
            .iter()
            .chain(builder.alpha_parts.iter())
            .map(|p| p.indices.len())
            .sum();

        if total_verts == 0 || total_indices < 3 {
            return None;
        }

        let mut all_verts = Vec::with_capacity(total_verts);
        let mut all_indices = Vec::with_capacity(total_indices);
        let mut all_metas = Vec::with_capacity(total_parts);

        let mut opaque_size_descs = Vec::with_capacity(opaque_count);
        let mut alpha_size_descs = Vec::with_capacity(alpha_count);

        for part in builder.opaque_parts {
            let first_vertex = all_verts.len() as u32;
            let first_index = all_indices.len() as u32;
            let vertex_count = part.vertices.len() as u32;
            let index_count = part.indices.len() as u32;
            all_verts.extend(part.vertices);
            all_indices.extend(part.indices);
            all_metas.push(RtMeshMeta {
                first_vertex,
                first_index,
                tex_index: part.tex_index,
                flags: part.flags,
            });
            opaque_size_descs.push(wgpu::BlasTriangleGeometrySizeDescriptor {
                vertex_format: wgpu::VertexFormat::Float32x3,
                vertex_count,
                index_format: Some(wgpu::IndexFormat::Uint32),
                index_count: Some(index_count),
                flags: wgpu::AccelerationStructureGeometryFlags::OPAQUE,
            });
        }

        for part in builder.alpha_parts {
            let first_vertex = all_verts.len() as u32;
            let first_index = all_indices.len() as u32;
            let vertex_count = part.vertices.len() as u32;
            let index_count = part.indices.len() as u32;
            all_verts.extend(part.vertices);
            all_indices.extend(part.indices);
            all_metas.push(RtMeshMeta {
                first_vertex,
                first_index,
                tex_index: part.tex_index,
                flags: part.flags,
            });
            alpha_size_descs.push(wgpu::BlasTriangleGeometrySizeDescriptor {
                vertex_format: wgpu::VertexFormat::Float32x3,
                vertex_count,
                index_format: Some(wgpu::IndexFormat::Uint32),
                index_count: Some(index_count),
                flags: wgpu::AccelerationStructureGeometryFlags::empty(),
            });
        }

        let vertex_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("rt-vertices"),
            contents: bytemuck::cast_slice(&all_verts),
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::BLAS_INPUT,
        });
        let index_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("rt-indices"),
            contents: bytemuck::cast_slice(&all_indices),
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::BLAS_INPUT,
        });
        let meta_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("rt-meshes"),
            contents: bytemuck::cast_slice(&all_metas),
            usage: wgpu::BufferUsages::STORAGE,
        });

        let opaque_blas = if !opaque_size_descs.is_empty() {
            Some(device.create_blas(
                &wgpu::CreateBlasDescriptor {
                    label: Some("rt-opaque-blas"),
                    flags: wgpu::AccelerationStructureFlags::PREFER_FAST_TRACE,
                    update_mode: wgpu::AccelerationStructureUpdateMode::Build,
                },
                wgpu::BlasGeometrySizeDescriptors::Triangles {
                    descriptors: opaque_size_descs.clone(),
                },
            ))
        } else {
            None
        };

        let alpha_blas = if !alpha_size_descs.is_empty() {
            Some(device.create_blas(
                &wgpu::CreateBlasDescriptor {
                    label: Some("rt-alpha-blas"),
                    flags: wgpu::AccelerationStructureFlags::PREFER_FAST_TRACE,
                    update_mode: wgpu::AccelerationStructureUpdateMode::Build,
                },
                wgpu::BlasGeometrySizeDescriptors::Triangles {
                    descriptors: alpha_size_descs.clone(),
                },
            ))
        } else {
            None
        };

        let mut tlas = device.create_tlas(&wgpu::CreateTlasDescriptor {
            label: Some("rt-stage-tlas"),
            max_instances: 2,
            flags: wgpu::AccelerationStructureFlags::PREFER_FAST_TRACE,
            update_mode: wgpu::AccelerationStructureUpdateMode::Build,
        });

        let mut slot = 0usize;
        if let Some(blas) = &opaque_blas {
            tlas[slot] = Some(wgpu::TlasInstance::new(
                blas,
                IDENTITY_3X4,
                0,
                0xff,
                0,
                wgpu::AccelerationStructureInstanceFlags::empty(),
            ));
            slot += 1;
        }
        if let Some(blas) = &alpha_blas {
            tlas[slot] = Some(wgpu::TlasInstance::new(
                blas,
                IDENTITY_3X4,
                opaque_count as u32,
                0xff,
                0,
                wgpu::AccelerationStructureInstanceFlags::empty(),
            ));
        }

        let stride = std::mem::size_of::<RtVertex>() as wgpu::BufferAddress;
        let opaque_geos: Vec<wgpu::BlasTriangleGeometry<'_>> = opaque_size_descs
            .iter()
            .enumerate()
            .map(|(i, size)| {
                let meta = all_metas[i];
                wgpu::BlasTriangleGeometry {
                    size,
                    vertex_buffer: &vertex_buf,
                    first_vertex: meta.first_vertex,
                    vertex_stride: stride,
                    index_buffer: Some(&index_buf),
                    first_index: Some(meta.first_index),
                    transform_buffer: None,
                    transform_buffer_offset: None,
                }
            })
            .collect();
        let alpha_geos: Vec<wgpu::BlasTriangleGeometry<'_>> = alpha_size_descs
            .iter()
            .enumerate()
            .map(|(i, size)| {
                let meta = all_metas[opaque_count + i];
                wgpu::BlasTriangleGeometry {
                    size,
                    vertex_buffer: &vertex_buf,
                    first_vertex: meta.first_vertex,
                    vertex_stride: stride,
                    index_buffer: Some(&index_buf),
                    first_index: Some(meta.first_index),
                    transform_buffer: None,
                    transform_buffer_offset: None,
                }
            })
            .collect();

        let mut blas_entries = Vec::with_capacity(2);
        if let Some(blas) = &opaque_blas {
            blas_entries.push(wgpu::BlasBuildEntry {
                blas,
                geometry: wgpu::BlasGeometries::TriangleGeometries(opaque_geos),
            });
        }
        if let Some(blas) = &alpha_blas {
            blas_entries.push(wgpu::BlasBuildEntry {
                blas,
                geometry: wgpu::BlasGeometries::TriangleGeometries(alpha_geos),
            });
        }

        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("rt-build-as"),
        });
        encoder.build_acceleration_structures(blas_entries.iter(), [&tlas]);
        queue.submit(std::iter::once(encoder.finish()));

        let mut tex_views: Vec<&wgpu::TextureView> = vec![&white_texture.view; RT_MAX_TEXTURES];
        for (i, tex) in builder.textures.iter().enumerate() {
            if i + 1 < RT_MAX_TEXTURES {
                tex_views[i + 1] = &tex.view;
            }
        }

        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("rt-scene-bg"),
            layout: rt_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: tlas.as_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: vertex_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: index_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: meta_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: wgpu::BindingResource::Sampler(sampler_repeat),
                },
                wgpu::BindGroupEntry {
                    binding: 5,
                    resource: wgpu::BindingResource::Sampler(sampler_clamp),
                },
                wgpu::BindGroupEntry {
                    binding: 6,
                    resource: wgpu::BindingResource::TextureViewArray(&tex_views),
                },
            ],
        });

        eprintln!(
            "Scène RT construite : {} pièces ({} opaques, {} alpha), {} triangles, {} textures",
            total_parts,
            opaque_count,
            alpha_count,
            total_indices / 3,
            builder.textures.len() + 1,
        );

        Some(Self {
            id,
            _opaque_blas: opaque_blas,
            _alpha_blas: alpha_blas,
            _tlas: tlas,
            _vertex_buf: vertex_buf,
            _index_buf: index_buf,
            _meta_buf: meta_buf,
            _textures: builder.textures,
            bind_group,
        })
    }
}

pub struct RtSceneHandle {
    id: u64,
}

impl RtSceneHandle {
    pub(crate) fn new(id: u64) -> Self {
        Self { id }
    }
}

impl Drop for RtSceneHandle {
    fn drop(&mut self) {
        super::clear_rt_scene(self.id);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gfx::{Vec2, Vec4, WHITE};

    #[test]
    fn rt_builder_expands_billboards_into_crossed_cards_and_skips_empty() {
        let mut b = RtSceneBuilder::new();
        // Empty mesh is ignored.
        b.push_mesh(&[], &[], None, false, false, true, false);
        assert!(b.is_empty());

        // Regular opaque triangle stays 1 triangle.
        let v_reg = [
            Vertex::lit(Vec3::new(0.0, 0.0, 0.0), Vec2::ZERO, WHITE, Vec3::Y),
            Vertex::lit(Vec3::new(1.0, 0.0, 0.0), Vec2::X, WHITE, Vec3::Y),
            Vertex::lit(Vec3::new(0.0, 0.0, 1.0), Vec2::Y, WHITE, Vec3::Y),
        ];
        b.push_mesh(&v_reg, &[0, 1, 2], None, true, false, true, false);
        assert_eq!(b.opaque_parts.len(), 1);
        assert_eq!(b.opaque_parts[0].indices.len(), 3);
        assert_eq!(b.opaque_parts[0].flags, RT_FLAG_REPEAT | RT_FLAG_IS_TERRAIN);

        // Billboard triangle expands to 2 crossed triangles (6 vertices, 6 indices).
        let mut bb = [
            Vertex::lit(Vec3::new(10.0, 0.0, 5.0), Vec2::ZERO, WHITE, Vec3::Y),
            Vertex::lit(Vec3::new(10.0, 0.0, 5.0), Vec2::X, WHITE, Vec3::Y),
            Vertex::lit(Vec3::new(10.0, 0.0, 5.0), Vec2::ONE, WHITE, Vec3::Y),
        ];
        bb[0].aux = Vec4::new(-1.0, 0.0, 0.0, 0.0);
        bb[1].aux = Vec4::new(1.0, 0.0, 0.0, 0.0);
        bb[2].aux = Vec4::new(1.0, 3.0, 0.0, 0.0);
        b.push_mesh(&bb, &[0, 1, 2], None, false, true, false, true);
        assert_eq!(b.alpha_parts.len(), 1);
        assert_eq!(b.alpha_parts[0].vertices.len(), 6);
        assert_eq!(b.alpha_parts[0].indices.len(), 6);
        // Card A vertex 0 has X offset -1 -> x=9.0; Card B vertex 3 has Z offset -1 -> z=4.0.
        assert!((b.alpha_parts[0].vertices[0].pos_u[0] - 9.0).abs() < 1e-5);
        assert!((b.alpha_parts[0].vertices[3].pos_u[0] - 10.0).abs() < 1e-5);
        assert!((b.alpha_parts[0].vertices[3].pos_u[2] - 4.0).abs() < 1e-5);
    }

    #[test]
    fn rt_vertex_and_meta_alignment_matches_wgsl_std430() {
        assert_eq!(std::mem::size_of::<RtVertex>(), 48);
        assert_eq!(std::mem::size_of::<RtMeshMeta>(), 16);
    }
}
