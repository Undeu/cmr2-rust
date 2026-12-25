use std::sync::{Arc, Mutex};

use wgpu::util::DeviceExt;

use super::super::rt::{GpuRtScene, RtSceneBuilder, RtSceneHandle};
use super::super::types::{FilterMode, StaticMesh, Texture2D, Vertex};
use super::color::generate_mip_chain_rgba8;
use super::{ENABLE_3D_MIPMAPS_AF16, GpuState, GpuStaticMesh, GpuTexture, GpuVertex};

impl GpuState {
    pub fn set_rt_scene(&mut self, builder: RtSceneBuilder) -> Option<RtSceneHandle> {
        if !self.rt.rt_supported {
            return None;
        }
        self.ensure_3d_ready();
        let rt_layout = self
            .pipelines
            .gpu_3d
            .as_ref()
            .expect("3D GPU ready")
            .pipelines
            .rt_layout
            .as_ref()?;
        let id = self.rt.next_rt_scene_id;
        self.rt.next_rt_scene_id = self.rt.next_rt_scene_id.wrapping_add(1).max(1);
        let scene = GpuRtScene::build(
            id,
            &self.device,
            &self.queue,
            rt_layout,
            &self.samplers.sampler_mip_af16_repeat,
            &self.samplers.sampler_mip_af16_clamp,
            &self.ui.white_texture,
            builder,
        );
        self.rt.rt_scene = scene;
        self.rt.rt_scene.as_ref().map(|_| RtSceneHandle::new(id))
    }

    pub fn clear_rt_scene(&mut self, id: u64) {
        if self.rt.rt_scene.as_ref().is_some_and(|s| s.id == id) {
            self.rt.rt_scene = None;
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn create_texture_raw(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        layout: &wgpu::BindGroupLayout,
        sampler: &wgpu::Sampler,
        width: u32,
        height: u32,
        bytes: &[u8],
        repeat: bool,
        mipmapped: bool,
        srgb: bool,
    ) -> Arc<GpuTexture> {
        let w = width.max(1);
        let h = height.max(1);
        let levels = if mipmapped {
            generate_mip_chain_rgba8(w, h, bytes, srgb)
        } else {
            vec![(w, h, bytes.to_vec())]
        };
        let mip_level_count = levels.len() as u32;
        let format = if srgb {
            wgpu::TextureFormat::Rgba8UnormSrgb
        } else {
            wgpu::TextureFormat::Rgba8Unorm
        };
        let texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("tex2d"),
            size: wgpu::Extent3d {
                width: w,
                height: h,
                depth_or_array_layers: 1,
            },
            mip_level_count,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            texture_binding_view_dimension: None,
            format,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
        });
        for (mip_level, (lw, lh, data)) in levels.iter().enumerate() {
            queue.write_texture(
                wgpu::TexelCopyTextureInfo {
                    texture: &texture,
                    mip_level: mip_level as u32,
                    origin: wgpu::Origin3d::ZERO,
                    aspect: wgpu::TextureAspect::All,
                },
                data,
                wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(lw * 4),
                    rows_per_image: Some(*lh),
                },
                wgpu::Extent3d {
                    width: *lw,
                    height: *lh,
                    depth_or_array_layers: 1,
                },
            );
        }
        let view = texture.create_view(&Default::default());
        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("tex2d-bg"),
            layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(sampler),
                },
            ],
        });
        Arc::new(GpuTexture {
            width: w,
            height: h,
            texture,
            view,
            repeat,
            mipmapped,
            bind_group: Mutex::new(bind_group),
        })
    }

    pub fn create_texture_rgba8(
        &self,
        width: u16,
        height: u16,
        bytes: &[u8],
        repeat: bool,
        allow_mipmaps: bool,
        srgb: bool,
    ) -> Texture2D {
        let use_mips = allow_mipmaps && ENABLE_3D_MIPMAPS_AF16;
        let sampler = match (use_mips, repeat) {
            (true, true) => &self.samplers.sampler_mip_af16_repeat,
            (true, false) => &self.samplers.sampler_mip_af16_clamp,
            (false, true) => &self.samplers.sampler_linear_repeat,
            (false, false) => &self.samplers.sampler_linear_clamp,
        };
        let inner = Self::create_texture_raw(
            &self.device,
            &self.queue,
            &self.layouts.texture_layout,
            sampler,
            u32::from(width),
            u32::from(height),
            bytes,
            repeat,
            use_mips,
            srgb,
        );
        Texture2D { inner }
    }

    pub fn set_texture_filter(&self, tex: &Texture2D, filter: FilterMode) {
        let sampler = if tex.inner.mipmapped {
            if tex.inner.repeat {
                &self.samplers.sampler_mip_af16_repeat
            } else {
                &self.samplers.sampler_mip_af16_clamp
            }
        } else {
            match (filter, tex.inner.repeat) {
                (FilterMode::Nearest, _) => &self.samplers.sampler_nearest_clamp,
                (FilterMode::Linear, true) => &self.samplers.sampler_linear_repeat,
                (FilterMode::Linear, false) => &self.samplers.sampler_linear_clamp,
            }
        };
        let bg = self.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("tex2d-bg"),
            layout: &self.layouts.texture_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&tex.inner.view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(sampler),
                },
            ],
        });
        *tex.inner.bind_group.lock().unwrap_or_else(|e| e.into_inner()) = bg;
    }

    pub fn update_texture_bytes(&self, tex: &Texture2D, width: u32, height: u32, bytes: &[u8]) {
        self.queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &tex.inner.texture,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            bytes,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(width * 4),
                rows_per_image: Some(height),
            },
            wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
        );
    }


    pub fn create_static_mesh(
        &self,
        vertices: &[Vertex],
        indices: &[u32],
        texture: Option<Texture2D>,
    ) -> StaticMesh {
        let gpu_verts: Vec<GpuVertex> = vertices.iter().map(GpuVertex::from_vertex).collect();
        let vertex_buffer = self
            .device
            .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("static-vb"),
                contents: bytemuck::cast_slice(&gpu_verts),
                usage: wgpu::BufferUsages::VERTEX,
            });
        let index_buffer = self
            .device
            .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("static-ib"),
                contents: bytemuck::cast_slice(indices),
                usage: wgpu::BufferUsages::INDEX,
            });
        StaticMesh {
            inner: Arc::new(GpuStaticMesh {
                vertex_buffer,
                index_buffer,
                index_count: indices.len() as u32,
                texture,
            }),
        }
    }

}
