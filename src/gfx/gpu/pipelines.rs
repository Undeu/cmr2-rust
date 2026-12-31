use std::collections::HashMap;
use std::num::{NonZeroU32, NonZeroU64};

use super::super::material::PipelineKind;
use super::super::rt::{RT_MAX_TEXTURES, RtMeshMeta, RtVertex};
use super::layouts::GpuLayouts;
use super::shader_preproc::preprocess_wgsl;
use super::{ENABLE_TARGETED_DEPTH_WRITE_OFF, GpuVertex};

pub(super) struct Gpu2dPipelines {
    pub(super) pipeline_ui2d_sdr: wgpu::RenderPipeline,
    pub(super) pipeline_ui2d_hdr: wgpu::RenderPipeline,
    pub(super) pipeline_blit_sdr: wgpu::RenderPipeline,
    pub(super) pipeline_blit_hdr: wgpu::RenderPipeline,
}

pub(super) struct Gpu3dPipelines {
    pub(super) pipelines_main: HashMap<PipelineKind, wgpu::RenderPipeline>,
    pub(super) pipelines_rt: HashMap<PipelineKind, wgpu::RenderPipeline>,
    pub(super) rt_layout: Option<wgpu::BindGroupLayout>,
    pub(super) pipelines_main_rt: Option<HashMap<PipelineKind, wgpu::RenderPipeline>>,
    pub(super) pipeline_shadow_opaque: wgpu::RenderPipeline,
    pub(super) pipeline_shadow_alpha: wgpu::RenderPipeline,
    pub(super) pipeline_depth_resolve: wgpu::RenderPipeline,
    pub(super) pipeline_taa: wgpu::ComputePipeline,
    pub(super) pipeline_eye_adapt: wgpu::RenderPipeline,
    pub(super) pipeline_bloom_down_first: wgpu::RenderPipeline,
    pub(super) pipeline_bloom_down: wgpu::RenderPipeline,
    pub(super) pipeline_bloom_up: wgpu::RenderPipeline,
    pub(super) pipeline_lens_flare: wgpu::RenderPipeline,
    pub(super) pipeline_scene_post: wgpu::RenderPipeline,
    pub(super) pipeline_sky_lut: wgpu::RenderPipeline,
    pub(super) pipeline_tonemap_sdr: wgpu::RenderPipeline,
    pub(super) pipeline_tonemap_hdr: wgpu::RenderPipeline,
    pub(super) pipeline_tonemap_overlay_sdr: wgpu::RenderPipeline,
    pub(super) pipeline_tonemap_overlay_hdr: wgpu::RenderPipeline,
}

pub(super) fn create_2d_pipelines(
    device: &wgpu::Device,
    layouts: &GpuLayouts,
    sdr_swapchain_format: wgpu::TextureFormat,
) -> Gpu2dPipelines {
    let shader_ui2d = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("ui2d.wgsl"),
        source: wgpu::ShaderSource::Wgsl(preprocess_wgsl(include_str!("../shaders/ui2d.wgsl")).into()),
    });
    let shader_blit = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("blit.wgsl"),
        source: wgpu::ShaderSource::Wgsl(preprocess_wgsl(include_str!("../shaders/blit.wgsl")).into()),
    });
    let layout_ui2d = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("ui2d-layout"),
        bind_group_layouts: &[Some(&layouts.ui_uniform_layout), Some(&layouts.texture_layout)],
        immediate_size: 0,
    });
    let layout_blit = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("blit-layout"),
        bind_group_layouts: &[Some(&layouts.blit_layout)],
        immediate_size: 0,
    });

    let make_ui2d = |label: &str, format: wgpu::TextureFormat| {
        device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some(label),
            layout: Some(&layout_ui2d),
            vertex: wgpu::VertexState {
                module: &shader_ui2d,
                entry_point: Some("vs_main"),
                buffers: &[Some(GpuVertex::layout())],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader_ui2d,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState {
                    format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                ..Default::default()
            },
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            multiview_mask: None,
            cache: None,
        })
    };
    let pipeline_ui2d_sdr = make_ui2d("ui2d-sdr", wgpu::TextureFormat::Rgba8Unorm);
    let pipeline_ui2d_hdr = make_ui2d("ui2d-hdr", wgpu::TextureFormat::Rgba16Float);

    let make_blit = |label: &str, entry: &str, format: wgpu::TextureFormat| {
        device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some(label),
            layout: Some(&layout_blit),
            vertex: wgpu::VertexState {
                module: &shader_blit,
                entry_point: Some("vs_main"),
                buffers: &[],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader_blit,
                entry_point: Some(entry),
                targets: &[Some(wgpu::ColorTargetState {
                    format,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                ..Default::default()
            },
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            multiview_mask: None,
            cache: None,
        })
    };
    let pipeline_blit_sdr = make_blit("blit-sdr", "fs_main", sdr_swapchain_format);
    let pipeline_blit_hdr =
        make_blit("blit-hdr", "fs_main_hdr", wgpu::TextureFormat::Rgba16Float);

    Gpu2dPipelines {
        pipeline_ui2d_sdr,
        pipeline_ui2d_hdr,
        pipeline_blit_sdr,
        pipeline_blit_hdr,
    }
}

pub(super) fn create_3d_pipelines(
    device: &wgpu::Device,
    layouts: &GpuLayouts,
    hdr_msaa_samples: u32,
    rt_supported: bool,
) -> Gpu3dPipelines {
    let shader_scene3d = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("scene3d.wgsl"),
        source: wgpu::ShaderSource::Wgsl(preprocess_wgsl(include_str!("../shaders/scene3d.wgsl")).into()),
    });
    let shader_sky = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("sky.wgsl"),
        source: wgpu::ShaderSource::Wgsl(preprocess_wgsl(include_str!("../shaders/sky.wgsl")).into()),
    });
    let shader_stars = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("stars.wgsl"),
        source: wgpu::ShaderSource::Wgsl(preprocess_wgsl(include_str!("../shaders/stars.wgsl")).into()),
    });
    let shader_effects = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("effects.wgsl"),
        source: wgpu::ShaderSource::Wgsl(preprocess_wgsl(include_str!("../shaders/effects.wgsl")).into()),
    });
    let shader_smoke = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("smoke.wgsl"),
        source: wgpu::ShaderSource::Wgsl(preprocess_wgsl(include_str!("../shaders/smoke.wgsl")).into()),
    });
    let shader_skidmarks = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("skidmarks.wgsl"),
        source: wgpu::ShaderSource::Wgsl(preprocess_wgsl(include_str!("../shaders/skidmarks.wgsl")).into()),
    });
    let shader_mirror = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("mirror_mask.wgsl"),
        source: wgpu::ShaderSource::Wgsl(preprocess_wgsl(include_str!("../shaders/mirror_mask.wgsl")).into()),
    });
    let shader_depth_resolve = if hdr_msaa_samples > 1 {
        device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("depth_resolve_msaa.wgsl"),
            source: wgpu::ShaderSource::Wgsl(
                include_str!("../shaders/depth_resolve_msaa.wgsl").into(),
            ),
        })
    } else {
        device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("depth_resolve_1x.wgsl"),
            source: wgpu::ShaderSource::Wgsl(
                include_str!("../shaders/depth_resolve_1x.wgsl").into(),
            ),
        })
    };
    let shader_taa = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("taa.wgsl"),
        source: wgpu::ShaderSource::Wgsl(include_str!("../shaders/taa.wgsl").into()),
    });
    let shader_eye_adapt = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("eye_adapt.wgsl"),
        source: wgpu::ShaderSource::Wgsl(preprocess_wgsl(include_str!("../shaders/eye_adapt.wgsl")).into()),
    });
    let shader_bloom = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("bloom.wgsl"),
        source: wgpu::ShaderSource::Wgsl(preprocess_wgsl(include_str!("../shaders/bloom.wgsl")).into()),
    });
    let shader_lens_flare = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("lens_flare.wgsl"),
        source: wgpu::ShaderSource::Wgsl(preprocess_wgsl(include_str!("../shaders/lens_flare.wgsl")).into()),
    });
    let shader_scene_post = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("scene_post.wgsl"),
        source: wgpu::ShaderSource::Wgsl(preprocess_wgsl(include_str!("../shaders/scene_post.wgsl")).into()),
    });
    let shader_sky_lut = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("sky_lut.wgsl"),
        source: wgpu::ShaderSource::Wgsl(include_str!("../shaders/sky_lut.wgsl").into()),
    });
    let shader_tonemap = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("tonemap.wgsl"),
        source: wgpu::ShaderSource::Wgsl(preprocess_wgsl(include_str!("../shaders/tonemap.wgsl")).into()),
    });
    let shader_shadow = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("shadow.wgsl"),
        source: wgpu::ShaderSource::Wgsl(preprocess_wgsl(include_str!("../shaders/shadow.wgsl")).into()),
    });

    let layout_scene = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("scene3d-layout"),
        bind_group_layouts: &[
            Some(&layouts.scene_pass_layout),
            Some(&layouts.draw_uniform_layout),
            Some(&layouts.texture_layout),
        ],
        immediate_size: 0,
    });
    let layout_sky = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("sky-celestial-pipeline-layout"),
        bind_group_layouts: &[
            Some(&layouts.scene_pass_layout),
            Some(&layouts.draw_uniform_layout),
            Some(&layouts.sky_celestial_layout),
        ],
        immediate_size: 0,
    });
    let layout_effects = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("effects-layout"),
        bind_group_layouts: &[Some(&layouts.scene_pass_layout), Some(&layouts.texture_layout)],
        immediate_size: 0,
    });
    let layout_mirror = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("mirror-layout"),
        bind_group_layouts: &[
            Some(&layouts.light_pass_layout),
            Some(&layouts.texture_layout),
            Some(&layouts.texture_layout),
            Some(&layouts.draw_uniform_layout),
        ],
        immediate_size: 0,
    });
    let layout_taa = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("taa-layout"),
        bind_group_layouts: &[Some(&layouts.taa_layout)],
        immediate_size: 0,
    });
    let layout_depth_resolve = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("depth-resolve-layout"),
        bind_group_layouts: &[Some(&layouts.depth_resolve_layout)],
        immediate_size: 0,
    });
    let layout_eye_adapt = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("eye-adapt-layout"),
        bind_group_layouts: &[Some(&layouts.eye_adapt_layout)],
        immediate_size: 0,
    });
    let layout_bloom = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("bloom-layout"),
        bind_group_layouts: &[Some(&layouts.bloom_layout)],
        immediate_size: 0,
    });
    let layout_lens_flare = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("lens-flare-layout"),
        bind_group_layouts: &[Some(&layouts.lens_flare_layout)],
        immediate_size: 0,
    });
    let layout_scene_post = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("scene-post-layout"),
        bind_group_layouts: &[Some(&layouts.scene_post_layout)],
        immediate_size: 0,
    });
    let layout_tonemap = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("tonemap-layout"),
        bind_group_layouts: &[Some(&layouts.tonemap_layout)],
        immediate_size: 0,
    });
    let layout_shadow_opaque =
        device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("shadow-opaque-layout"),
            bind_group_layouts: &[Some(&layouts.shadow_pass_layout), Some(&layouts.draw_uniform_layout)],
            immediate_size: 0,
        });
    let layout_shadow_alpha =
        device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("shadow-alpha-layout"),
            bind_group_layouts: &[
                Some(&layouts.shadow_pass_layout),
                Some(&layouts.draw_uniform_layout),
                Some(&layouts.texture_layout),
            ],
            immediate_size: 0,
        });

    let build_3d_pipelines = |with_velocity_mrt: bool| -> HashMap<PipelineKind, wgpu::RenderPipeline> {
        let mut map = HashMap::new();
        let alpha_blend = wgpu::BlendState::ALPHA_BLENDING;
        let additive_blend = wgpu::BlendState {
            color: wgpu::BlendComponent {
                src_factor: wgpu::BlendFactor::SrcAlpha,
                dst_factor: wgpu::BlendFactor::One,
                operation: wgpu::BlendOperation::Add,
            },
            alpha: wgpu::BlendComponent {
                src_factor: wgpu::BlendFactor::SrcAlpha,
                dst_factor: wgpu::BlendFactor::One,
                operation: wgpu::BlendOperation::Add,
            },
        };
        let premul_blend = wgpu::BlendState {
            color: wgpu::BlendComponent {
                src_factor: wgpu::BlendFactor::One,
                dst_factor: wgpu::BlendFactor::OneMinusSrcAlpha,
                operation: wgpu::BlendOperation::Add,
            },
            alpha: wgpu::BlendComponent {
                src_factor: wgpu::BlendFactor::One,
                dst_factor: wgpu::BlendFactor::OneMinusSrcAlpha,
                operation: wgpu::BlendOperation::Add,
            },
        };

        let make_biased = |label: &str,
                           layout: &wgpu::PipelineLayout,
                           shader: &wgpu::ShaderModule,
                           cull_mode: Option<wgpu::Face>,
                           blend: Option<wgpu::BlendState>,
                           depth_write: bool,
                           bias: wgpu::DepthBiasState,
                           write_velocity: bool| {
            let color_target = Some(wgpu::ColorTargetState {
                format: wgpu::TextureFormat::Rgba16Float,
                blend,
                write_mask: wgpu::ColorWrites::ALL,
            });
            let vel_target = Some(wgpu::ColorTargetState {
                format: wgpu::TextureFormat::Rg16Float,
                blend: None,
                write_mask: if write_velocity {
                    wgpu::ColorWrites::ALL
                } else {
                    wgpu::ColorWrites::empty()
                },
            });
            let mrt_targets = [color_target.clone(), vel_target];
            let single_targets = [color_target];
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(layout),
                vertex: wgpu::VertexState {
                    module: shader,
                    entry_point: Some("vs_main"),
                    buffers: &[Some(GpuVertex::layout())],
                    compilation_options: Default::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: shader,
                    entry_point: Some(if with_velocity_mrt {
                        "fs_main_mrt"
                    } else {
                        "fs_main"
                    }),
                    targets: if with_velocity_mrt {
                        &mrt_targets
                    } else {
                        &single_targets
                    },
                    compilation_options: Default::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    strip_index_format: None,
                    front_face: wgpu::FrontFace::Ccw,
                    cull_mode,
                    unclipped_depth: false,
                    polygon_mode: wgpu::PolygonMode::Fill,
                    conservative: false,
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: wgpu::TextureFormat::Depth32Float,
                    depth_write_enabled: Some(depth_write),
                    depth_compare: Some(wgpu::CompareFunction::LessEqual),
                    stencil: wgpu::StencilState::default(),
                    bias,
                }),
                multisample: wgpu::MultisampleState {
                    count: 1,
                    mask: !0,
                    alpha_to_coverage_enabled: false,
                },
                multiview_mask: None,
                cache: None,
            })
        };
        let make = |label: &str,
                    layout: &wgpu::PipelineLayout,
                    shader: &wgpu::ShaderModule,
                    cull_mode: Option<wgpu::Face>,
                    blend: Option<wgpu::BlendState>,
                    depth_write: bool,
                    write_velocity: bool| {
            make_biased(
                label,
                layout,
                shader,
                cull_mode,
                blend,
                depth_write,
                wgpu::DepthBiasState::default(),
                write_velocity,
            )
        };

        let dw_off = !ENABLE_TARGETED_DEPTH_WRITE_OFF;
        map.insert(
            PipelineKind::SceneSolid,
            make("scene-solid", &layout_scene, &shader_scene3d, None, None, true, true),
        );
        map.insert(
            PipelineKind::SceneFrontFaces,
            make(
                "scene-front",
                &layout_scene,
                &shader_scene3d,
                Some(wgpu::Face::Back),
                None,
                true,
                true,
            ),
        );
        map.insert(
            PipelineKind::SceneTransparent,
            make(
                "scene-transparent",
                &layout_scene,
                &shader_scene3d,
                None,
                Some(alpha_blend),
                true,
                true,
            ),
        );
        map.insert(
            PipelineKind::SceneTransparentNoDepthWrite,
            make(
                "scene-transparent-nodw",
                &layout_scene,
                &shader_scene3d,
                None,
                Some(alpha_blend),
                dw_off,
                false,
            ),
        );
        map.insert(
            PipelineKind::SceneAdditive,
            make(
                "scene-additive",
                &layout_scene,
                &shader_scene3d,
                None,
                Some(additive_blend),
                dw_off,
                false,
            ),
        );
        let pure_additive_blend = wgpu::BlendState {
            color: wgpu::BlendComponent {
                src_factor: wgpu::BlendFactor::One,
                dst_factor: wgpu::BlendFactor::One,
                operation: wgpu::BlendOperation::Add,
            },
            alpha: wgpu::BlendComponent {
                src_factor: wgpu::BlendFactor::Zero,
                dst_factor: wgpu::BlendFactor::One,
                operation: wgpu::BlendOperation::Add,
            },
        };
        map.insert(
            PipelineKind::Sky,
            make("sky-atmosphere", &layout_sky, &shader_sky, None, None, false, true),
        );
        map.insert(
            PipelineKind::Stars,
            make(
                "sky-stars",
                &layout_sky,
                &shader_stars,
                None,
                Some(pure_additive_blend),
                false,
                false,
            ),
        );
        map.insert(
            PipelineKind::Effects,
            make(
                "effects",
                &layout_effects,
                &shader_effects,
                None,
                Some(premul_blend),
                dw_off,
                false,
            ),
        );
        map.insert(
            PipelineKind::Smoke,
            make(
                "smoke",
                &layout_effects,
                &shader_smoke,
                None,
                Some(premul_blend),
                dw_off,
                false,
            ),
        );
        map.insert(
            PipelineKind::SkidMarks,
            make_biased(
                "skidmarks",
                &layout_effects,
                &shader_skidmarks,
                None,
                Some(premul_blend),
                dw_off,
                wgpu::DepthBiasState {
                    constant: -2,
                    slope_scale: -1.5,
                    clamp: 0.0,
                },
                false,
            ),
        );
        map.insert(
            PipelineKind::MirrorMask,
            make(
                "mirror-mask",
                &layout_mirror,
                &shader_mirror,
                None,
                Some(alpha_blend),
                true,
                true,
            ),
        );
        map
    };

    let pipelines_main = build_3d_pipelines(true);
    let pipelines_rt = build_3d_pipelines(false);

    let (rt_layout, pipelines_main_rt) = if rt_supported {
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("rt-scene-layout"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::AccelerationStructure {
                        vertex_return: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: true },
                        has_dynamic_offset: false,
                        min_binding_size: NonZeroU64::new(
                            std::mem::size_of::<RtVertex>() as u64,
                        ),
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: true },
                        has_dynamic_offset: false,
                        min_binding_size: NonZeroU64::new(std::mem::size_of::<u32>() as u64),
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: true },
                        has_dynamic_offset: false,
                        min_binding_size: NonZeroU64::new(
                            std::mem::size_of::<RtMeshMeta>() as u64,
                        ),
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 4,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 5,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 6,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: NonZeroU32::new(RT_MAX_TEXTURES as u32),
                },
            ],
        });
        let scope = device.push_error_scope(wgpu::ErrorFilter::Validation);
        let shader_scene3d_rt = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("scene3d_rt.wgsl"),
            source: wgpu::ShaderSource::Wgsl(preprocess_wgsl(include_str!("../shaders/scene3d_rt.wgsl")).into()),
        });
        let comp_info = pollster::block_on(shader_scene3d_rt.get_compilation_info());
        for msg in &comp_info.messages {
            let (ln, col) = msg
                .location
                .map_or((0, 0), |l| (l.line_number, l.line_position));
            eprintln!(
                "scene3d_rt.wgsl {:?} (L{ln}:C{col}): {}",
                msg.message_type, msg.message
            );
        }
        if let Some(err) = pollster::block_on(scope.pop()) {
            panic!("Erreur compilation scene3d_rt.wgsl : {err}");
        }
        let layout_scene_rt = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("scene3d-rt-layout"),
            bind_group_layouts: &[
                Some(&layouts.scene_pass_layout),
                Some(&layouts.draw_uniform_layout),
                Some(&layouts.texture_layout),
                Some(&layout),
            ],
            immediate_size: 0,
        });
        let alpha_blend = wgpu::BlendState::ALPHA_BLENDING;
        let make_rt = |label: &str,
                       cull_mode: Option<wgpu::Face>,
                       blend: Option<wgpu::BlendState>| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&layout_scene_rt),
                vertex: wgpu::VertexState {
                    module: &shader_scene3d_rt,
                    entry_point: Some("vs_main"),
                    buffers: &[Some(GpuVertex::layout())],
                    compilation_options: Default::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader_scene3d_rt,
                    entry_point: Some("fs_main_mrt"),
                    targets: &[
                        Some(wgpu::ColorTargetState {
                            format: wgpu::TextureFormat::Rgba16Float,
                            blend,
                            write_mask: wgpu::ColorWrites::ALL,
                        }),
                        Some(wgpu::ColorTargetState {
                            format: wgpu::TextureFormat::Rg16Float,
                            blend: None,
                            write_mask: wgpu::ColorWrites::ALL,
                        }),
                    ],
                    compilation_options: Default::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    strip_index_format: None,
                    front_face: wgpu::FrontFace::Ccw,
                    cull_mode,
                    unclipped_depth: false,
                    polygon_mode: wgpu::PolygonMode::Fill,
                    conservative: false,
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: wgpu::TextureFormat::Depth32Float,
                    depth_write_enabled: Some(true),
                    depth_compare: Some(wgpu::CompareFunction::LessEqual),
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState::default(),
                }),
                multisample: wgpu::MultisampleState {
                    count: 1,
                    mask: !0,
                    alpha_to_coverage_enabled: false,
                },
                multiview_mask: None,
                cache: None,
            })
        };
        let mut map = HashMap::new();
        map.insert(
            PipelineKind::SceneSolid,
            make_rt("scene-solid-rt", None, None),
        );
        map.insert(
            PipelineKind::SceneFrontFaces,
            make_rt("scene-front-rt", Some(wgpu::Face::Back), None),
        );
        map.insert(
            PipelineKind::SceneTransparent,
            make_rt("scene-transparent-rt", None, Some(alpha_blend)),
        );
        (Some(layout), Some(map))
    } else {
        (None, None)
    };

    let shadow_depth = Some(wgpu::DepthStencilState {
        format: wgpu::TextureFormat::Depth32Float,
        depth_write_enabled: Some(true),
        depth_compare: Some(wgpu::CompareFunction::LessEqual),
        stencil: wgpu::StencilState::default(),
        bias: wgpu::DepthBiasState {
            constant: 2,
            slope_scale: 2.0,
            clamp: 0.0,
        },
    });
    let pipeline_shadow_opaque =
        device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("shadow-opaque"),
            layout: Some(&layout_shadow_opaque),
            vertex: wgpu::VertexState {
                module: &shader_shadow,
                entry_point: Some("vs_main"),
                buffers: &[Some(GpuVertex::layout())],
                compilation_options: Default::default(),
            },
            fragment: None,
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                front_face: wgpu::FrontFace::Ccw,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: shadow_depth.clone(),
            multisample: wgpu::MultisampleState::default(),
            multiview_mask: None,
            cache: None,
        });
    let pipeline_shadow_alpha =
        device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("shadow-alpha"),
            layout: Some(&layout_shadow_alpha),
            vertex: wgpu::VertexState {
                module: &shader_shadow,
                entry_point: Some("vs_main"),
                buffers: &[Some(GpuVertex::layout())],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader_shadow,
                entry_point: Some("fs_alpha_test"),
                targets: &[],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                front_face: wgpu::FrontFace::Ccw,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: shadow_depth,
            multisample: wgpu::MultisampleState::default(),
            multiview_mask: None,
            cache: None,
        });

    let make_fullscreen_post = |label: &str,
                                layout: &wgpu::PipelineLayout,
                                shader: &wgpu::ShaderModule,
                                entry: &str,
                                format: wgpu::TextureFormat,
                                blend: Option<wgpu::BlendState>| {
        device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some(label),
            layout: Some(layout),
            vertex: wgpu::VertexState {
                module: shader,
                entry_point: Some("vs_main"),
                buffers: &[],
                compilation_options: Default::default(),
            },
            fragment: Some(wgpu::FragmentState {
                module: shader,
                entry_point: Some(entry),
                targets: &[Some(wgpu::ColorTargetState {
                    format,
                    blend,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                ..Default::default()
            },
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            multiview_mask: None,
            cache: None,
        })
    };
    let pipeline_depth_resolve = make_fullscreen_post(
        "depth-resolve",
        &layout_depth_resolve,
        &shader_depth_resolve,
        "fs_main",
        wgpu::TextureFormat::R32Float,
        None,
    );
    let pipeline_taa = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
        label: Some("taa-resolve"),
        layout: Some(&layout_taa),
        module: &shader_taa,
        entry_point: Some("cs_main"),
        compilation_options: Default::default(),
        cache: None,
    });
    let pipeline_eye_adapt = make_fullscreen_post(
        "eye-adapt",
        &layout_eye_adapt,
        &shader_eye_adapt,
        "fs_main",
        wgpu::TextureFormat::R32Float,
        None,
    );
    let bloom_additive = wgpu::BlendState {
        color: wgpu::BlendComponent {
            src_factor: wgpu::BlendFactor::One,
            dst_factor: wgpu::BlendFactor::One,
            operation: wgpu::BlendOperation::Add,
        },
        alpha: wgpu::BlendComponent {
            src_factor: wgpu::BlendFactor::One,
            dst_factor: wgpu::BlendFactor::One,
            operation: wgpu::BlendOperation::Add,
        },
    };
    let pipeline_bloom_down_first = make_fullscreen_post(
        "bloom-down-first",
        &layout_bloom,
        &shader_bloom,
        "fs_downsample_first",
        wgpu::TextureFormat::Rgba16Float,
        None,
    );
    let pipeline_bloom_down = make_fullscreen_post(
        "bloom-down",
        &layout_bloom,
        &shader_bloom,
        "fs_downsample",
        wgpu::TextureFormat::Rgba16Float,
        None,
    );
    let pipeline_bloom_up = make_fullscreen_post(
        "bloom-up",
        &layout_bloom,
        &shader_bloom,
        "fs_upsample",
        wgpu::TextureFormat::Rgba16Float,
        Some(bloom_additive),
    );
    let pipeline_lens_flare = make_fullscreen_post(
        "lens-flare",
        &layout_lens_flare,
        &shader_lens_flare,
        "fs_main",
        wgpu::TextureFormat::Rgba16Float,
        None,
    );
    let pipeline_scene_post = make_fullscreen_post(
        "scene-post",
        &layout_scene_post,
        &shader_scene_post,
        "fs_main",
        wgpu::TextureFormat::Rgba16Float,
        None,
    );

    let layout_sky_lut = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("sky-lut-gen-layout"),
        bind_group_layouts: &[Some(&layouts.sky_lut_gen_layout)],
        immediate_size: 0,
    });
    let pipeline_sky_lut = make_fullscreen_post(
        "sky-lut-gen",
        &layout_sky_lut,
        &shader_sky_lut,
        "fs_main",
        wgpu::TextureFormat::Rgba16Float,
        None,
    );

    let make_tonemap =
        |label: &str, entry: &str, format: wgpu::TextureFormat, blend: Option<wgpu::BlendState>| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&layout_tonemap),
                vertex: wgpu::VertexState {
                    module: &shader_tonemap,
                    entry_point: Some("vs_main"),
                    buffers: &[],
                    compilation_options: Default::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader_tonemap,
                    entry_point: Some(entry),
                    targets: &[Some(wgpu::ColorTargetState {
                        format,
                        blend,
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                    compilation_options: Default::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    ..Default::default()
                },
                depth_stencil: None,
                multisample: wgpu::MultisampleState::default(),
                multiview_mask: None,
                cache: None,
            })
        };
    let pipeline_tonemap_sdr =
        make_tonemap("tonemap-sdr", "fs_opaque", wgpu::TextureFormat::Rgba8Unorm, None);
    let pipeline_tonemap_hdr =
        make_tonemap("tonemap-hdr", "fs_opaque", wgpu::TextureFormat::Rgba16Float, None);
    let pipeline_tonemap_overlay_sdr = make_tonemap(
        "tonemap-overlay-sdr",
        "fs_overlay",
        wgpu::TextureFormat::Rgba8Unorm,
        Some(wgpu::BlendState::ALPHA_BLENDING),
    );
    let pipeline_tonemap_overlay_hdr = make_tonemap(
        "tonemap-overlay-hdr",
        "fs_overlay",
        wgpu::TextureFormat::Rgba16Float,
        Some(wgpu::BlendState::ALPHA_BLENDING),
    );

    Gpu3dPipelines {
        pipelines_main,
        pipelines_rt,
        rt_layout,
        pipelines_main_rt,
        pipeline_shadow_opaque,
        pipeline_shadow_alpha,
        pipeline_depth_resolve,
        pipeline_taa,
        pipeline_eye_adapt,
        pipeline_bloom_down_first,
        pipeline_bloom_down,
        pipeline_bloom_up,
        pipeline_lens_flare,
        pipeline_scene_post,
        pipeline_sky_lut,
        pipeline_tonemap_sdr,
        pipeline_tonemap_hdr,
        pipeline_tonemap_overlay_sdr,
        pipeline_tonemap_overlay_hdr,
    }
}
