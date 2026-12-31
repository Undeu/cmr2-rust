use std::sync::Arc;

use wgpu::util::DeviceExt;
use winit::window::Window;

use super::super::debug_font::DebugFontAtlas;
use super::super::lens_types::{LensFrameParams, LensTelemetry, LensTuningConfig};
use super::super::rt::RT_MAX_TEXTURES;
use super::super::types::{HdrConfig, LightingParams, SkyCelestialUniforms, Vec3};
use super::color::generate_lens_dirt_rgba8;
use super::hdr::{
    probe_display_hdr, read_env_hdr_overrides, resolve_hdr_state, select_present_mode,
};
use super::layouts::create_bind_group_layouts;
use super::pipelines::{Gpu2dPipelines, create_2d_pipelines, create_3d_pipelines};
use super::profiler::GpuProfiler;
use super::{
    Deferred3dGpu, DepthResolveUniforms, EyeAdaptUniforms, GpuState, GpuVertex, LensUniforms,
    SHADOW_CASCADES, SHADOW_MAP_SIZE, ScenePostUniforms, TaaUniforms, TargetKind, TonemapUniforms,
};

impl GpuState {
    pub fn new(
        window: Arc<Window>,
        _requested_samples: i32,
        hdr_config: HdrConfig,
    ) -> crate::Result<Self> {
        let env_backend = std::env::var("CMR2_BACKEND")
            .ok()
            .map(|s| s.trim().to_ascii_lowercase());
        let env_rt_override = std::env::var("CMR2_RT_REFLECTIONS")
            .ok()
            .and_then(|raw| match raw.trim().to_ascii_lowercase().as_str() {
                "0" | "off" | "false" => Some(false),
                "1" | "on" | "true" => Some(true),
                _ => None,
            });
        let env_taa_override = if cfg!(feature = "demo") {
            None
        } else {
            std::env::var("CMR2_TAA")
                .ok()
                .and_then(|raw| match raw.trim().to_ascii_lowercase().as_str() {
                    "0" | "off" | "false" => Some(false),
                    "1" | "on" | "true" => Some(true),
                    _ => None,
                })
        };
        let env_lens_override = if cfg!(feature = "demo") {
            None
        } else {
            std::env::var("CMR2_LENS_EFFECTS")
                .ok()
                .and_then(|raw| match raw.trim().to_ascii_lowercase().as_str() {
                    "0" | "off" | "false" => Some(false),
                    "1" | "on" | "true" => Some(true),
                    _ => None,
                })
        };
        let backends = match env_backend.as_deref() {
            Some("dx12") => wgpu::Backends::DX12,
            Some("vulkan") => wgpu::Backends::VULKAN,
            _ => wgpu::Backends::DX12 | wgpu::Backends::VULKAN,
        };
        let mut desc = wgpu::InstanceDescriptor::new_without_display_handle();
        desc.backends = backends;
        desc.backend_options = wgpu::BackendOptions {
            dx12: wgpu::Dx12BackendOptions {
                shader_compiler: wgpu::Dx12Compiler::Fxc,
                ..Default::default()
            },
            ..Default::default()
        };
        let instance = wgpu::Instance::new(desc);
        let surface = instance
            .create_surface(window.clone())
            .map_err(|err| format!("Création de surface wgpu impossible : {err}"))?;

        let rt_required_features = wgpu::Features::EXPERIMENTAL_RAY_QUERY
            | wgpu::Features::TEXTURE_BINDING_ARRAY
            | wgpu::Features::SAMPLED_TEXTURE_AND_STORAGE_BUFFER_ARRAY_NON_UNIFORM_INDEXING;
        let adapter_supports_rt = |a: &wgpu::Adapter| -> bool {
            if !a.features().contains(rt_required_features) {
                return false;
            }
            let l = a.limits();
            l.max_binding_array_elements_per_shader_stage >= RT_MAX_TEXTURES as u32
                && l.max_blas_primitive_count >= 500_000
                && l.max_blas_geometry_count >= 512
                && l.max_tlas_instance_count >= 16
                && l.max_acceleration_structures_per_shader_stage >= 1
        };

        // Prefer a hardware adapter with RT ray queries (typically Vulkan on RTX GPUs, zero DXC DLLs),
        // without sacrificing HDR when another hardware adapter supports HDR on an HDR-enabled display.
        // Probe each adapter's HDR capability once and reuse the selected adapter's probe below.
        let (adapter, precomputed_probe) = {
            let hw_adapters: Vec<wgpu::Adapter> = pollster::block_on(instance.enumerate_adapters(backends))
                .into_iter()
                .filter(|a| {
                    a.is_surface_supported(&surface)
                        && a.get_info().device_type != wgpu::DeviceType::Cpu
                })
                .collect();
            let probes: Vec<_> = hw_adapters
                .iter()
                .map(|a| probe_display_hdr(&surface, a))
                .collect();
            let any_hdr_active = probes
                .iter()
                .any(|p| p.hdr_supported && p.display_hdr_enabled);
            let force_backend = env_backend.is_some();
            let rt_hw = hw_adapters.iter().enumerate().position(|(i, a)| {
                if !adapter_supports_rt(a) {
                    return false;
                }
                if any_hdr_active && !force_backend {
                    probes[i].hdr_supported
                } else {
                    true
                }
            });
            let hdr_hw = if any_hdr_active && !force_backend {
                probes
                    .iter()
                    .position(|p| p.hdr_supported && p.display_hdr_enabled)
                    .or_else(|| probes.iter().position(|p| p.hdr_supported))
            } else {
                None
            };
            if let Some(idx) = rt_hw.or(hdr_hw) {
                let probe = probes[idx];
                let chosen = hw_adapters
                    .into_iter()
                    .nth(idx)
                    .expect("selected hardware adapter index must be in bounds");
                (chosen, Some(probe))
            } else if let Some(first) = hw_adapters.into_iter().next() {
                (first, probes.first().copied())
            } else {
                let chosen = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
                    power_preference: wgpu::PowerPreference::HighPerformance,
                    compatible_surface: Some(&surface),
                    force_fallback_adapter: false,
                    ..Default::default()
                }))
                .map_err(|err| format!("Aucun adaptateur GPU compatible wgpu : {err}"))?;
                (chosen, None)
            }
        };

        let rg11b10_renderable = adapter
            .features()
            .contains(wgpu::Features::RG11B10UFLOAT_RENDERABLE);
        let hdr_scene_format = if rg11b10_renderable {
            wgpu::TextureFormat::Rg11b10Ufloat
        } else {
            wgpu::TextureFormat::Rgba16Float
        };
        let rt_supported = adapter_supports_rt(&adapter);
        let profile_enabled = !cfg!(feature = "demo");
        let ts_supported = profile_enabled
            && adapter.features().contains(wgpu::Features::TIMESTAMP_QUERY);
        let inside_pass_features = wgpu::Features::TIMESTAMP_QUERY_INSIDE_ENCODERS
            | wgpu::Features::TIMESTAMP_QUERY_INSIDE_PASSES;
        let ts_inside_passes =
            ts_supported && adapter.features().contains(inside_pass_features);
        let (mut required_features, required_limits, experimental_features) = if rt_supported {
            let al = adapter.limits();
            let mut lim = wgpu::Limits::default();
            lim.max_binding_array_elements_per_shader_stage = RT_MAX_TEXTURES as u32;
            lim.max_blas_primitive_count = al.max_blas_primitive_count.min(4_000_000);
            lim.max_blas_geometry_count = al.max_blas_geometry_count.min(4_096);
            lim.max_tlas_instance_count = al.max_tlas_instance_count.min(4_096);
            lim.max_acceleration_structures_per_shader_stage =
                al.max_acceleration_structures_per_shader_stage.min(16);
            lim.max_buffers_and_acceleration_structures_per_shader_stage = lim
                .max_buffers_and_acceleration_structures_per_shader_stage
                .max(16)
                .min(al.max_buffers_and_acceleration_structures_per_shader_stage);
            lim.max_storage_buffers_per_shader_stage = lim
                .max_storage_buffers_per_shader_stage
                .max(8)
                .min(al.max_storage_buffers_per_shader_stage);
            lim.max_storage_buffer_binding_size = al
                .max_storage_buffer_binding_size
                .min(256 * 1024 * 1024);
            (
                rt_required_features,
                lim,
                unsafe { wgpu::ExperimentalFeatures::enabled() },
            )
        } else {
            let al = adapter.limits();
            let mut lim = wgpu::Limits::default();
            lim.max_storage_buffers_per_shader_stage = lim
                .max_storage_buffers_per_shader_stage
                .max(8)
                .min(al.max_storage_buffers_per_shader_stage);
            lim.max_storage_buffer_binding_size = al
                .max_storage_buffer_binding_size
                .min(256 * 1024 * 1024);
            (
                wgpu::Features::empty(),
                lim,
                wgpu::ExperimentalFeatures::disabled(),
            )
        };
        if rg11b10_renderable {
            required_features |= wgpu::Features::RG11B10UFLOAT_RENDERABLE;
        }
        if ts_supported {
            required_features |= wgpu::Features::TIMESTAMP_QUERY;
            if ts_inside_passes {
                required_features |= inside_pass_features;
            }
        }

        let (device, queue) = pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
            label: Some("cmr2-device"),
            required_features,
            required_limits,
            experimental_features,
            ..Default::default()
        }))
        .map_err(|err| format!("Création du device wgpu impossible : {err}"))?;

        let size = window.inner_size();
        let width = size.width.max(1);
        let height = size.height.max(1);

        let caps = surface.get_capabilities(&adapter);
        let first_format = caps
            .formats
            .first()
            .copied()
            .ok_or("La surface graphique ne propose aucun format compatible")?;
        let sdr_swapchain_format = caps
            .formats
            .iter()
            .copied()
            .find(|f| matches!(f, wgpu::TextureFormat::Bgra8Unorm | wgpu::TextureFormat::Rgba8Unorm))
            .unwrap_or_else(|| first_format.remove_srgb_suffix());

        let probe = precomputed_probe.unwrap_or_else(|| probe_display_hdr(&surface, &adapter));
        let env_hdr = read_env_hdr_overrides();
        let (
            output_hdr_active,
            effective_peak_nits,
            effective_scene_paper_white_nits,
            effective_ui_paper_white_nits,
        ) = resolve_hdr_state(hdr_config, probe, env_hdr);
        let output_format = if output_hdr_active {
            wgpu::TextureFormat::Rgba16Float
        } else {
            wgpu::TextureFormat::Rgba8Unorm
        };
        let scene_paper_white_scale = effective_scene_paper_white_nits / 80.0;
        let ui_paper_white_scale = effective_ui_paper_white_nits / 80.0;
        let peak_ratio = (effective_peak_nits / effective_scene_paper_white_nits).max(1.0);

        let present_mode = select_present_mode(&caps.present_modes);
        let surface_config = wgpu::SurfaceConfiguration {
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            format: if output_hdr_active {
                wgpu::TextureFormat::Rgba16Float
            } else {
                sdr_swapchain_format
            },
            width,
            height,
            present_mode,
            alpha_mode: caps
                .alpha_modes
                .first()
                .copied()
                .ok_or("La surface graphique ne propose aucun mode alpha compatible")?,
            view_formats: vec![],
            desired_maximum_frame_latency: 1,
            color_space: if output_hdr_active {
                wgpu::SurfaceColorSpace::ExtendedSrgbLinear
            } else {
                wgpu::SurfaceColorSpace::Srgb
            },
        };
        surface.configure(&device, &surface_config);
        let adapter_info = adapter.get_info();
        eprintln!(
            "GPU wgpu : {} ({:?}) | RT Ray Queries : {} | HDR3D : {:?} | {}",
            adapter_info.name,
            adapter_info.backend,
            if rt_supported { "actifs" } else { "indisponibles" },
            hdr_scene_format,
            if output_hdr_active {
                format!(
                    "HDR scRGB actif (pic {:.0} nits, blancs {:.0} nits, UI {:.0} nits)",
                    effective_peak_nits,
                    effective_scene_paper_white_nits,
                    effective_ui_paper_white_nits,
                )
            } else {
                "SDR".to_owned()
            },
        );

        // Native 1x HDR scene rendering + MRT motion vectors + Temporal Anti-Aliasing (no MSAA).
        let hdr_msaa_samples: u32 = 1;

        let uniform_stride = device
            .limits()
            .min_uniform_buffer_offset_alignment
            .max(256);

        let layouts = create_bind_group_layouts(&device);
        let bg_layouts = layouts.clone();
        let super::layouts::GpuLayouts {
            texture_layout,
            scene_pass_layout,
            light_pass_layout,
            draw_uniform_layout,
            shadow_pass_layout,
            ui_uniform_layout,
            taa_layout,
            eye_adapt_layout,
            bloom_layout,
            lens_flare_layout,
            scene_post_layout,
            tonemap_layout,
            blit_layout,
            sky_celestial_layout: _,
            sky_lut_gen_layout,
        } = layouts;

        let sampler_linear_clamp = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("linear-clamp"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Nearest,
            anisotropy_clamp: 1,
            ..Default::default()
        });
        let sampler_nearest_clamp = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("nearest-clamp"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Nearest,
            min_filter: wgpu::FilterMode::Nearest,
            mipmap_filter: wgpu::MipmapFilterMode::Nearest,
            anisotropy_clamp: 1,
            ..Default::default()
        });
        let sampler_linear_repeat = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("linear-repeat"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            address_mode_w: wgpu::AddressMode::Repeat,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Nearest,
            anisotropy_clamp: 1,
            ..Default::default()
        });
        let sampler_mip_af16_clamp = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("mip-af16-clamp"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Linear,
            anisotropy_clamp: 16,
            ..Default::default()
        });
        let sampler_mip_af16_repeat = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("mip-af16-repeat"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            address_mode_w: wgpu::AddressMode::Repeat,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Linear,
            anisotropy_clamp: 16,
            ..Default::default()
        });
        let sampler_shadow = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("csm-shadow-cmp"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Nearest,
            compare: Some(wgpu::CompareFunction::LessEqual),
            ..Default::default()
        });

        let sampler_sky_lut = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("sky-lut-sampler"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Nearest,
            ..Default::default()
        });

        let sky_lut_texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("sky-view-lut"),
            size: wgpu::Extent3d {
                width: 192,
                height: 96,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            texture_binding_view_dimension: Some(wgpu::TextureViewDimension::D2),
            format: wgpu::TextureFormat::Rgba16Float,
            usage: wgpu::TextureUsages::TEXTURE_BINDING
                | wgpu::TextureUsages::COPY_DST
                | wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        });
        let sky_lut_view = sky_lut_texture.create_view(&Default::default());
        let trans_lut_texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("atmo-trans-lut"),
            size: wgpu::Extent3d {
                width: 128,
                height: 32,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            texture_binding_view_dimension: Some(wgpu::TextureViewDimension::D2),
            format: wgpu::TextureFormat::Rgba16Float,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
        });
        let trans_lut_view = trans_lut_texture.create_view(&Default::default());
        let ms_lut_texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("atmo-ms-lut"),
            size: wgpu::Extent3d {
                width: 32,
                height: 32,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            texture_binding_view_dimension: Some(wgpu::TextureViewDimension::D2),
            format: wgpu::TextureFormat::Rgba16Float,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
        });
        let ms_lut_view = ms_lut_texture.create_view(&Default::default());
        let sky_lut_uniform_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("sky-lut-uniforms"),
            size: std::mem::size_of::<super::super::types::SkyLutUniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let sky_lut_gen_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("sky-lut-gen-bg"),
            layout: &sky_lut_gen_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&trans_lut_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(&ms_lut_view),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::Sampler(&sampler_linear_clamp),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: sky_lut_uniform_buf.as_entire_binding(),
                },
            ],
        });
        {
            // Initialize Sky-View LUT with neutral sky blue so no uninitialized read can ever occur.
            let mut init_lut = Vec::with_capacity(192 * 96 * 8);
            let px: [u8; 8] = [
                0x00, 0x35, // ~0.3125 R
                0x00, 0x38, // 0.5000 G
                0x00, 0x3b, // 0.8750 B
                0x00, 0x3c, // 1.0000 A
            ];
            for _ in 0..(192 * 96) {
                init_lut.extend_from_slice(&px);
            }
            queue.write_texture(
                wgpu::TexelCopyTextureInfo {
                    texture: &sky_lut_texture,
                    mip_level: 0,
                    origin: wgpu::Origin3d::ZERO,
                    aspect: wgpu::TextureAspect::All,
                },
                &init_lut,
                wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(192 * 8),
                    rows_per_image: Some(96),
                },
                wgpu::Extent3d {
                    width: 192,
                    height: 96,
                    depth_or_array_layers: 1,
                },
            );
        }


        let celestial_uniform_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("sky-celestial-uniforms"),
            size: std::mem::size_of::<SkyCelestialUniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        queue.write_buffer(
            &celestial_uniform_buf,
            0,
            bytemuck::bytes_of(&SkyCelestialUniforms::default()),
        );

        let shadow_texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("csm-shadow-map"),
            size: wgpu::Extent3d {
                width: SHADOW_MAP_SIZE,
                height: SHADOW_MAP_SIZE,
                depth_or_array_layers: SHADOW_CASCADES,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            texture_binding_view_dimension: Some(wgpu::TextureViewDimension::D2Array),
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let shadow_array_view = shadow_texture.create_view(&wgpu::TextureViewDescriptor {
            label: Some("csm-shadow-array-view"),
            dimension: Some(wgpu::TextureViewDimension::D2Array),
            base_array_layer: 0,
            array_layer_count: Some(SHADOW_CASCADES),
            ..Default::default()
        });
        let shadow_layer_views = std::array::from_fn(|layer| {
            shadow_texture.create_view(&wgpu::TextureViewDescriptor {
                label: Some("csm-shadow-layer-view"),
                dimension: Some(wgpu::TextureViewDimension::D2),
                base_array_layer: layer as u32,
                array_layer_count: Some(1),
                ..Default::default()
            })
        });

        // Initialize both CSM shadow layers to 1.0 immediately so SetupCar
        // never read uninitialized depth.
        {
            let mut init_enc = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("init-shadow-clear"),
            });
            for view in &shadow_layer_views {
                let _rpass = init_enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("init-shadow-clear-pass"),
                    color_attachments: &[],
                    depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                        view,
                        depth_ops: Some(wgpu::Operations {
                            load: wgpu::LoadOp::Clear(1.0),
                            store: wgpu::StoreOp::Store,
                        }),
                        stencil_ops: None,
                    }),
                    timestamp_writes: None,
                    occlusion_query_set: None,
                    multiview_mask: None,
                });
            }
            queue.submit(std::iter::once(init_enc.finish()));
        }

        // Compile only the 2D UI & blit pipelines synchronously so the intro/menu opens immediately.
        let Gpu2dPipelines {
            pipeline_ui2d_sdr,
            pipeline_ui2d_hdr,
            pipeline_blit_sdr,
            pipeline_blit_hdr,
        } = create_2d_pipelines(&device, &bg_layouts, sdr_swapchain_format);

        // Compile 3D/RT/post-process pipelines and upload celestial/lens-dirt textures in the background.
        let (gpu_3d_tx, gpu_3d_rx) = std::sync::mpsc::sync_channel::<Deferred3dGpu>(1);
        {
            let bg_device = device.clone();
            let bg_queue = queue.clone();
            let bg_sampler_sky_lut = sampler_sky_lut.clone();
            let bg_celestial_ub = celestial_uniform_buf.clone();
            std::thread::Builder::new()
                .name("cmr2-gpu-3d-init".to_owned())
                .spawn(move || {
                    let pipelines = create_3d_pipelines(
                        &bg_device,
                        &bg_layouts,
                        hdr_scene_format,
                        rt_supported,
                    );
                    let upload_embedded_srgb_tex = |label: &str, bytes: &[u8]| -> (wgpu::Texture, wgpu::TextureView) {
                        let (tw, th, rgba) = match image::load_from_memory(bytes) {
                            Ok(img) => {
                                let rgba = img.to_rgba8();
                                let (w, h) = rgba.dimensions();
                                (w, h, rgba.into_raw())
                            }
                            Err(err) => {
                                eprintln!(
                                    "Texture céleste « {label} » illisible ({err}) ; repli neutre 1×1."
                                );
                                (1, 1, vec![0, 0, 0, 255])
                            }
                        };
                        let tex = bg_device.create_texture(&wgpu::TextureDescriptor {
                            label: Some(label),
                            size: wgpu::Extent3d {
                                width: tw,
                                height: th,
                                depth_or_array_layers: 1,
                            },
                            mip_level_count: 1,
                            sample_count: 1,
                            dimension: wgpu::TextureDimension::D2,
                            texture_binding_view_dimension: Some(wgpu::TextureViewDimension::D2),
                            format: wgpu::TextureFormat::Rgba8UnormSrgb,
                            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
                            view_formats: &[],
                        });
                        bg_queue.write_texture(
                            wgpu::TexelCopyTextureInfo {
                                texture: &tex,
                                mip_level: 0,
                                origin: wgpu::Origin3d::ZERO,
                                aspect: wgpu::TextureAspect::All,
                            },
                            &rgba,
                            wgpu::TexelCopyBufferLayout {
                                offset: 0,
                                bytes_per_row: Some(tw * 4),
                                rows_per_image: Some(th),
                            },
                            wgpu::Extent3d {
                                width: tw,
                                height: th,
                                depth_or_array_layers: 1,
                            },
                        );
                        let view = tex.create_view(&Default::default());
                        (tex, view)
                    };
                    let (moon_texture, moon_view) = upload_embedded_srgb_tex(
                        "moon-albedo-tex",
                        include_bytes!("../../../data/moon_albedo.jpg"),
                    );
                    let (milky_way_texture, milky_way_view) = upload_embedded_srgb_tex(
                        "milky-way-gal-tex",
                        include_bytes!("../../../data/milky_way_gal.jpg"),
                    );
                    let sky_celestial_bg = bg_device.create_bind_group(&wgpu::BindGroupDescriptor {
                        label: Some("sky-celestial-bg"),
                        layout: &bg_layouts.sky_celestial_layout,
                        entries: &[
                            wgpu::BindGroupEntry {
                                binding: 0,
                                resource: bg_celestial_ub.as_entire_binding(),
                            },
                            wgpu::BindGroupEntry {
                                binding: 1,
                                resource: wgpu::BindingResource::TextureView(&moon_view),
                            },
                            wgpu::BindGroupEntry {
                                binding: 2,
                                resource: wgpu::BindingResource::TextureView(&milky_way_view),
                            },
                            wgpu::BindGroupEntry {
                                binding: 3,
                                resource: wgpu::BindingResource::Sampler(&bg_sampler_sky_lut),
                            },
                        ],
                    });
                    let lens_dirt_size = 512u32;
                    let lens_dirt_rgba = generate_lens_dirt_rgba8(lens_dirt_size);
                    let lens_dirt_texture = bg_device.create_texture(&wgpu::TextureDescriptor {
                        label: Some("lens-dirt-tex"),
                        size: wgpu::Extent3d {
                            width: lens_dirt_size,
                            height: lens_dirt_size,
                            depth_or_array_layers: 1,
                        },
                        mip_level_count: 1,
                        sample_count: 1,
                        dimension: wgpu::TextureDimension::D2,
                        texture_binding_view_dimension: None,
                        format: wgpu::TextureFormat::Rgba8Unorm,
                        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
                        view_formats: &[],
                    });
                    bg_queue.write_texture(
                        wgpu::TexelCopyTextureInfo {
                            texture: &lens_dirt_texture,
                            mip_level: 0,
                            origin: wgpu::Origin3d::ZERO,
                            aspect: wgpu::TextureAspect::All,
                        },
                        &lens_dirt_rgba,
                        wgpu::TexelCopyBufferLayout {
                            offset: 0,
                            bytes_per_row: Some(lens_dirt_size * 4),
                            rows_per_image: Some(lens_dirt_size),
                        },
                        wgpu::Extent3d {
                            width: lens_dirt_size,
                            height: lens_dirt_size,
                            depth_or_array_layers: 1,
                        },
                    );
                    let lens_dirt_view = lens_dirt_texture.create_view(&Default::default());
                    let _ = gpu_3d_tx.send(Deferred3dGpu {
                        pipelines,
                        _moon_texture: moon_texture,
                        _milky_way_texture: milky_way_texture,
                        sky_celestial_bg,
                        _lens_dirt_texture: lens_dirt_texture,
                        lens_dirt_view,
                    });
                })
                .map_err(|err| format!("Création du thread d’init GPU 3D impossible : {err}"))?;
        }
        let initial_tonemap_u = TonemapUniforms {
            params: [
                scene_paper_white_scale,
                peak_ratio,
                if output_hdr_active { 1.0 } else { 0.0 },
                0.0,
            ],
            post_params: [0.0; 4],
            post_params2: [0.0; 4],
        };
        let tonemap_uniform_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("tonemap-ub"),
            contents: bytemuck::bytes_of(&initial_tonemap_u),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        });
        let initial_taa_u = TaaUniforms {
            params0: [1.0 / (width.max(1) as f32), 1.0 / (height.max(1) as f32), 1.0, 0.92],
            params1: [
                0.0,
                0.0,
                if hdr_scene_format == wgpu::TextureFormat::Rg11b10Ufloat {
                    1.0
                } else {
                    0.0
                },
                0.0,
            ],
        };
        let taa_uniform_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("taa-ub"),
            contents: bytemuck::bytes_of(&initial_taa_u),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        });
        let initial_eye_adapt_u = EyeAdaptUniforms {
            params0: [1.0 / 60.0, 0.5, 0.45, 0.0],
            params1: [1.0, 0.24, 3.0, 1.1],
            params2: [0.0; 4],
        };
        let eye_adapt_uniform_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("eye-adapt-ub"),
            contents: bytemuck::bytes_of(&initial_eye_adapt_u),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        });
        let initial_lens_u = LensUniforms {
            sun_screen: [-10.0, -10.0, 0.0, 0.005],
            sun_color_vis: [1.0, 1.0, 1.0, 0.0],
            params0: [16.0 / 9.0, 0.0, 0.0, 0.0],
            params1: [0.0, 0.0, 1.0, 1.0],
            params2: [width as f32, height as f32, 0.0, 0.0],
            inv_vp: glam::Mat4::IDENTITY.to_cols_array_2d(),
            headlight_shadow_vp: glam::Mat4::IDENTITY.to_cols_array_2d(),
            cam_pos_scatter: [0.0; 4],
            head_l_pos: [0.0; 4],
            head_l_dir: [0.0, 0.0, 1.0, 65.0],
            head_r_pos: [0.0; 4],
            head_r_dir: [0.0, 0.0, 1.0, 0.0],
            light_right: [-1.0, 0.0, 0.0, 0.0],
            light_up: [0.0, 1.0, 0.0, 0.0],
            head_l_screen: [-10.0, -10.0, 0.0, 0.0],
            head_r_screen: [-10.0, -10.0, 0.0, 0.0],
        };
        let lens_uniform_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("lens-flare-ub"),
            contents: bytemuck::bytes_of(&initial_lens_u),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        });
        let initial_scene_post_u = ScenePostUniforms {
            curr_to_prev: glam::Mat4::IDENTITY.to_cols_array_2d(),
            cam_params: [0.1, 1000.0, 16.0 / 9.0, 0.0],
            dof_params: [0.0, 6.0, 1.0, 0.0],
            motion_drop: [0.0, 0.0, 0.0, 0.0],
            exhaust_params: [-10.0, -10.0, 0.0, 0.0],
        };
        let scene_post_uniform_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("scene-post-ub"),
            contents: bytemuck::bytes_of(&initial_scene_post_u),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        });

        let output_target = Self::create_output_target(
            &device,
            &blit_layout,
            &sampler_nearest_clamp,
            width,
            height,
            output_format,
        );

        let dyn_vertex_cap = 65_536;
        let dyn_index_cap = 131_072;
        let dyn_uniform_cap = (uniform_stride as usize) * 2048;

        let dyn_vertex_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("dyn-vb"),
            size: (dyn_vertex_cap * std::mem::size_of::<GpuVertex>()) as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let dyn_index_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("dyn-ib"),
            size: (dyn_index_cap * std::mem::size_of::<u32>()) as u64,
            usage: wgpu::BufferUsages::INDEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let dyn_uniform_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("dyn-ub"),
            size: dyn_uniform_cap as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let (scene_pass_bg, light_pass_bg, draw_uniform_bg, shadow_pass_bg, ui_uniform_bg) =
            Self::create_uniform_bind_groups(
                &device,
                &scene_pass_layout,
                &light_pass_layout,
                &draw_uniform_layout,
                &shadow_pass_layout,
                &ui_uniform_layout,
                &shadow_array_view,
                &sampler_shadow,
                &sky_lut_view,
                &sampler_sky_lut,
                &dyn_uniform_buf,
            );

        let white_texture = Self::create_texture_raw(
            &device,
            &queue,
            &texture_layout,
            &sampler_nearest_clamp,
            1,
            1,
            &[255, 255, 255, 255],
            false,
            false,
            false,
        );
        let debug_font = DebugFontAtlas::build();
        let debug_font_texture = Self::create_texture_raw(
            &device,
            &queue,
            &texture_layout,
            &sampler_linear_clamp,
            debug_font.width,
            debug_font.height,
            &debug_font.rgba,
            false,
            false,
            false,
        );

        let backend_name = match adapter_info.backend {
            wgpu::Backend::Vulkan => "Vulkan",
            wgpu::Backend::Dx12 => "DX12",
            wgpu::Backend::Metal => "Metal",
            wgpu::Backend::Gl => "GL",
            _ => "GPU",
        };
        let profiler = profile_enabled.then(|| {
            GpuProfiler::new(
                &device,
                &queue,
                ts_supported,
                ts_inside_passes,
                backend_name,
                adapter_info.name.clone(),
            )
        });

        Ok(Self {
            adapter,
            device: device.clone(),
            queue,
            surface: super::SwapchainState {
                surface,
                surface_config,
                sdr_swapchain_format,
                hdr_scene_format,
                hdr_msaa_samples,
                uniform_stride,
                output_target,
            },
            hdr: super::HdrState {
                hdr_supported: probe.hdr_supported,
                display_hdr_enabled: probe.display_hdr_enabled,
                detected_peak_nits: probe.detected_peak_nits,
                detected_sdr_white_nits: probe.detected_sdr_white_nits,
                display_hdr_config: hdr_config,
                output_hdr_active,
                output_format,
                effective_peak_nits,
                effective_scene_paper_white_nits,
                effective_ui_paper_white_nits,
                scene_paper_white_scale,
                ui_paper_white_scale,
                peak_ratio,
            },
            layouts: super::BindGroupLayouts {
                texture_layout,
                scene_pass_layout,
                light_pass_layout,
                draw_uniform_layout,
                shadow_pass_layout,
                ui_uniform_layout,
                taa_layout,
                eye_adapt_layout,
                bloom_layout,
                lens_flare_layout,
                scene_post_layout,
                tonemap_layout,
                blit_layout,
            },
            samplers: super::SamplerSet {
                sampler_linear_clamp,
                sampler_nearest_clamp,
                sampler_linear_repeat,
                sampler_mip_af16_clamp,
                sampler_mip_af16_repeat,
                sampler_shadow,
                sampler_sky_lut,
            },
            shadows: super::ShadowResources {
                shadow_texture,
                shadow_array_view,
                shadow_layer_views,
            },
            sky: super::SkyResources {
                sky_lut_texture,
                sky_lut_view,
                trans_lut_texture,
                ms_lut_texture,
                sky_lut_uniform_buf,
                sky_lut_gen_bg,
                sky_lut_dirty: false,
                celestial_uniform_buf,
                pending_sky_lut_uniforms: None,
                pending_celestial_uniforms: None,
            },
            pipelines: super::PipelineCache {
                gpu_3d: None,
                gpu_3d_rx: Some(gpu_3d_rx),
                pipeline_ui2d_sdr,
                pipeline_ui2d_hdr,
                pipeline_blit_sdr,
                pipeline_blit_hdr,
            },
            ui: super::UiResources {
                white_texture,
                debug_font,
                debug_font_texture,
            },
            post: super::PostProcessResources {
                tonemap_uniform_buf,
                taa_uniform_buf,
                eye_adapt_uniform_buf,
                lens_uniform_buf,
                scene_post_uniform_buf,
                targets_3d: None,
                overlay_hdr: None,
                taa_enabled: true,
                env_taa_override,
                taa_history_valid: false,
                taa_ping: 0,
                taa_frame_index: 0,
                lens_effects_enabled: true,
                env_lens_override,
                review_lens_override: None,
                lens_tuning: if !cfg!(feature = "demo")
                    && std::env::var_os("CMR2_LENS_REVIEW").is_none()
                {
                    LensTuningConfig::load_default().unwrap_or_default()
                } else {
                    LensTuningConfig::default()
                },
                exposure_ping: 0,
                exposure_needs_reset: true,
                prev_camera_vp: None,
                prev_camera_profile: None,
                last_lens_telemetry: LensTelemetry::default(),
                post_time_sec: 0.0,
            },
            render_targets: Vec::new(),
            staging: super::FrameStaging {
                dyn_vertex_buf,
                dyn_vertex_cap,
                dyn_index_buf,
                dyn_index_cap,
                dyn_uniform_buf,
                dyn_uniform_cap,
                scene_pass_bg,
                light_pass_bg,
                draw_uniform_bg,
                shadow_pass_bg,
                ui_uniform_bg,
                cpu_vertices: Vec::with_capacity(16_384),
                cpu_indices: Vec::with_capacity(32_768),
                cpu_uniforms: Vec::with_capacity(65_536),
                last_pass_uniform: None,
                last_draw_uniform: None,
                passes: Vec::with_capacity(16),
                main_color_initialized: false,
                belt: wgpu::util::StagingBelt::new(device.clone(), 4 * 1024 * 1024),
            },
            active: super::ActivePassState {
                active_target: TargetKind::Main,
                active_camera_mvp: None,
                active_camera_unjittered_mvp: None,
                active_prev_camera_mvp: None,
                active_camera_eye: Vec3::ZERO,
                active_camera_fovy: 60.0_f32.to_radians(),
                active_camera_z_near: 0.1,
                active_camera_z_far: 1000.0,
                active_taa_eligible: false,
                active_jitter_uv: [0.0, 0.0],
                active_viewport: None,
                active_scissor: None,
                ui_scissor_stack: Vec::new(),
                active_material: None,
                active_lighting: LightingParams::default(),
                active_lens_params: LensFrameParams::default(),
                active_shadow_pass: None,
                active_profile_scope: super::SceneGpuScope::Other,
                active_rt_headlights_allowed: true,
            },
            rt: super::RtResources {
                rt_supported,
                rt_reflections_enabled: true,
                env_rt_override,
                rt_scene: None,
                next_rt_scene_id: 1,
            },
            profiler,
            cloth: None,
            particles: None,
            particle_quality: {
                #[cfg(not(feature = "demo"))]
                {
                    super::ParticleQuality::from_env().unwrap_or_default()
                }
                #[cfg(feature = "demo")]
                {
                    super::ParticleQuality::default()
                }
            },
        })
    }

    pub(super) fn poll_3d_ready(&mut self) {
        if self.pipelines.gpu_3d.is_some() {
            return;
        }
        if let Some(rx) = &self.pipelines.gpu_3d_rx
            && let Ok(deferred) = rx.try_recv()
        {
            self.pipelines.gpu_3d = Some(deferred);
            self.pipelines.gpu_3d_rx = None;
        }
    }

    pub(super) fn ensure_3d_ready(&mut self) {
        if self.pipelines.gpu_3d.is_none() {
            let rx = self
                .pipelines
                .gpu_3d_rx
                .take()
                .expect("3D GPU init receiver missing before 3D init finished");
            let deferred = rx
                .recv()
                .expect("Le thread d’initialisation GPU 3D s’est arrêté de manière inattendue");
            self.pipelines.gpu_3d = Some(deferred);
        }
        if self.particles.is_none() {
            self.particles = Some(super::gpu_particles::GpuParticleSystem::new(
                &self.device,
                &self.queue,
                &self.layouts.scene_pass_layout,
                self.surface.hdr_scene_format,
                self.surface.hdr_msaa_samples,
                self.particle_quality,
            ));
        }
        if self.post.targets_3d.is_none() {
            let lens_dirt_view = &self
                .pipelines
                .gpu_3d
                .as_ref()
                .expect("3D GPU ready")
                .lens_dirt_view;
            let lens_splash_buf = &self
                .particles
                .as_ref()
                .expect("GPU particles ready")
                .lens_splash_buf;
            self.post.targets_3d = Some(Self::create_3d_targets(
                &self.device,
                &self.queue,
                &self.layouts.taa_layout,
                &self.post.taa_uniform_buf,
                &self.layouts.eye_adapt_layout,
                &self.post.eye_adapt_uniform_buf,
                &self.layouts.bloom_layout,
                &self.layouts.lens_flare_layout,
                &self.post.lens_uniform_buf,
                lens_dirt_view,
                &self.shadows.shadow_array_view,
                &self.samplers.sampler_shadow,
                &self.layouts.scene_post_layout,
                &self.post.scene_post_uniform_buf,
                lens_splash_buf,
                &self.layouts.tonemap_layout,
                &self.post.tonemap_uniform_buf,
                &self.samplers.sampler_linear_clamp,
                self.surface.output_target.width,
                self.surface.output_target.height,
                self.surface.hdr_scene_format,
            ));
        }
    }
}
