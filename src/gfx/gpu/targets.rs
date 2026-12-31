use std::num::NonZeroU64;
use std::sync::{Arc, Mutex};

use wgpu::util::DeviceExt;

use super::super::types::{RenderTarget, RenderTargetGuard, RenderTargetParams, Texture2D};
use super::{
    AdaptMip, BLOOM_MIP_COUNT, BloomMip, BloomUniforms, DrawUniforms, GpuRenderTarget, GpuState,
    GpuTexture, Offscreen3dTargets, OutputTarget, PassUniforms, ShadowPassUniforms, UiUniforms,
};

impl GpuState {
    pub(super) fn create_uniform_bind_groups(
        device: &wgpu::Device,
        scene_pass_layout: &wgpu::BindGroupLayout,
        light_pass_layout: &wgpu::BindGroupLayout,
        draw_uniform_layout: &wgpu::BindGroupLayout,
        shadow_pass_layout: &wgpu::BindGroupLayout,
        ui_layout: &wgpu::BindGroupLayout,
        shadow_array_view: &wgpu::TextureView,
        sampler_shadow: &wgpu::Sampler,
        sky_lut_view: &wgpu::TextureView,
        sampler_sky_lut: &wgpu::Sampler,
        buf: &wgpu::Buffer,
    ) -> (
        wgpu::BindGroup,
        wgpu::BindGroup,
        wgpu::BindGroup,
        wgpu::BindGroup,
        wgpu::BindGroup,
    ) {
        let scene_pass_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("scene-pass-bg"),
            layout: scene_pass_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                        buffer: buf,
                        offset: 0,
                        size: NonZeroU64::new(std::mem::size_of::<PassUniforms>() as u64),
                    }),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(shadow_array_view),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::Sampler(sampler_shadow),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: wgpu::BindingResource::TextureView(sky_lut_view),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: wgpu::BindingResource::Sampler(sampler_sky_lut),
                },
            ],
        });
        let light_pass_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("light-pass-bg"),
            layout: light_pass_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                    buffer: buf,
                    offset: 0,
                    size: NonZeroU64::new(std::mem::size_of::<PassUniforms>() as u64),
                }),
            }],
        });
        let draw_uniform_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("draw-ub-bg"),
            layout: draw_uniform_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                    buffer: buf,
                    offset: 0,
                    size: NonZeroU64::new(std::mem::size_of::<DrawUniforms>() as u64),
                }),
            }],
        });
        let shadow_pass_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("shadow-pass-bg"),
            layout: shadow_pass_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                    buffer: buf,
                    offset: 0,
                    size: NonZeroU64::new(std::mem::size_of::<ShadowPassUniforms>() as u64),
                }),
            }],
        });
        let ui_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("ui-ub-bg"),
            layout: ui_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                    buffer: buf,
                    offset: 0,
                    size: NonZeroU64::new(std::mem::size_of::<UiUniforms>() as u64),
                }),
            }],
        });
        (
            scene_pass_bg,
            light_pass_bg,
            draw_uniform_bg,
            shadow_pass_bg,
            ui_bg,
        )
    }

    pub(super) fn create_output_target(
        device: &wgpu::Device,
        blit_layout: &wgpu::BindGroupLayout,
        blit_sampler: &wgpu::Sampler,
        width: u32,
        height: u32,
        output_format: wgpu::TextureFormat,
    ) -> OutputTarget {
        let extent = wgpu::Extent3d {
            width,
            height,
            depth_or_array_layers: 1,
        };
        let output_color = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("output-color"),
            size: extent,
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            texture_binding_view_dimension: None,
            format: output_format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT
                | wgpu::TextureUsages::COPY_SRC
                | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let output_color_view = output_color.create_view(&Default::default());
        let output_blit_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("output-blit-bg"),
            layout: blit_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&output_color_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(blit_sampler),
                },
            ],
        });
        OutputTarget {
            width,
            height,
            output_color,
            output_color_view,
            output_blit_bg,
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn create_3d_targets(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        taa_layout: &wgpu::BindGroupLayout,
        taa_uniform_buf: &wgpu::Buffer,
        eye_adapt_layout: &wgpu::BindGroupLayout,
        eye_adapt_uniform_buf: &wgpu::Buffer,
        bloom_layout: &wgpu::BindGroupLayout,
        lens_flare_layout: &wgpu::BindGroupLayout,
        lens_uniform_buf: &wgpu::Buffer,
        lens_dirt_view: &wgpu::TextureView,
        shadow_array_view: &wgpu::TextureView,
        sampler_shadow: &wgpu::Sampler,
        scene_post_layout: &wgpu::BindGroupLayout,
        scene_post_uniform_buf: &wgpu::Buffer,
        lens_splash_buf: &wgpu::Buffer,
        tonemap_layout: &wgpu::BindGroupLayout,
        tonemap_uniform_buf: &wgpu::Buffer,
        linear_sampler: &wgpu::Sampler,
        width: u32,
        height: u32,
        hdr_scene_format: wgpu::TextureFormat,
    ) -> Offscreen3dTargets {
        let extent = wgpu::Extent3d {
            width,
            height,
            depth_or_array_layers: 1,
        };
        let scene_hdr = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("scene-hdr"),
            size: extent,
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            texture_binding_view_dimension: None,
            format: hdr_scene_format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let scene_hdr_view = scene_hdr.create_view(&Default::default());
        let velocity_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("scene-velocity"),
            size: extent,
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            texture_binding_view_dimension: None,
            format: wgpu::TextureFormat::Rg16Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let velocity_view = velocity_tex.create_view(&Default::default());
        let make_resolved_hdr = |label: &str| {
            let tex = device.create_texture(&wgpu::TextureDescriptor {
                label: Some(label),
                size: extent,
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                texture_binding_view_dimension: None,
                format: hdr_scene_format,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT
                    | wgpu::TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            });
            let view = tex.create_view(&Default::default());
            (tex, view)
        };
        let (resolved_hdr_0, resolved_hdr_view_0) = make_resolved_hdr("resolved-hdr-0");
        let (resolved_hdr_1, resolved_hdr_view_1) = make_resolved_hdr("resolved-hdr-1");
        let resolved_hdr_views = [resolved_hdr_view_0, resolved_hdr_view_1];
        let depth_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("main-depth"),
            size: extent,
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            texture_binding_view_dimension: None,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let depth_view = depth_tex.create_view(&Default::default());
        let make_taa_bg = |dst: usize, label: &str| {
            device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some(label),
                layout: taa_layout,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: wgpu::BindingResource::TextureView(&scene_hdr_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::TextureView(&resolved_hdr_views[1 - dst]),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: wgpu::BindingResource::TextureView(&velocity_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 3,
                        resource: wgpu::BindingResource::TextureView(&depth_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 4,
                        resource: wgpu::BindingResource::Sampler(linear_sampler),
                    },
                    wgpu::BindGroupEntry {
                        binding: 5,
                        resource: taa_uniform_buf.as_entire_binding(),
                    },
                ],
            })
        };
        let taa_bgs = [make_taa_bg(0, "taa-bg-0"), make_taa_bg(1, "taa-bg-1")];

        // 6-level HDR bloom mip pyramid (half-res down to 1/64)
        let aspect = (width.max(1) as f32) / (height.max(1) as f32);
        let mut bloom_mips: Vec<BloomMip> = Vec::with_capacity(BLOOM_MIP_COUNT);
        let mut cur_w = width;
        let mut cur_h = height;
        for level in 0..BLOOM_MIP_COUNT {
            let src_w = cur_w;
            let src_h = cur_h;
            let dst_w = (cur_w / 2).max(1);
            let dst_h = (cur_h / 2).max(1);
            let tex = device.create_texture(&wgpu::TextureDescriptor {
                label: Some("bloom-mip"),
                size: wgpu::Extent3d {
                    width: dst_w,
                    height: dst_h,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                texture_binding_view_dimension: None,
                format: hdr_scene_format,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT
                    | wgpu::TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            });
            let view = tex.create_view(&Default::default());
            let down_u = BloomUniforms {
                texel_and_thresh: [
                    1.0 / (src_w.max(1) as f32),
                    1.0 / (src_h.max(1) as f32),
                    1.15,
                    0.45,
                ],
                filter_params: [0.0; 4],
            };
            let down_ub = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("bloom-down-ub"),
                contents: bytemuck::bytes_of(&down_u),
                usage: if level == 0 {
                    wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST
                } else {
                    wgpu::BufferUsages::UNIFORM
                },
            });
            let src_view = if level == 0 {
                &resolved_hdr_views[0]
            } else {
                &bloom_mips[level - 1].view
            };
            let down_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("bloom-down-bg"),
                layout: bloom_layout,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: wgpu::BindingResource::TextureView(src_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::Sampler(linear_sampler),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: down_ub.as_entire_binding(),
                    },
                ],
            });
            let (up_bg, up_ub) = if level > 0 {
                let base_r = 0.0052_f32;
                let up_u = BloomUniforms {
                    texel_and_thresh: [0.0; 4],
                    filter_params: [base_r / aspect.max(0.5), base_r, 0.85, 0.0],
                };
                let ub = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some("bloom-up-ub"),
                    contents: bytemuck::bytes_of(&up_u),
                    usage: wgpu::BufferUsages::UNIFORM,
                });
                let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some("bloom-up-bg"),
                    layout: bloom_layout,
                    entries: &[
                        wgpu::BindGroupEntry {
                            binding: 0,
                            resource: wgpu::BindingResource::TextureView(&view),
                        },
                        wgpu::BindGroupEntry {
                            binding: 1,
                            resource: wgpu::BindingResource::Sampler(linear_sampler),
                        },
                        wgpu::BindGroupEntry {
                            binding: 2,
                            resource: ub.as_entire_binding(),
                        },
                    ],
                });
                (Some(bg), Some(ub))
            } else {
                (None, None)
            };
            bloom_mips.push(BloomMip {
                _tex: tex,
                view,
                width: dst_w,
                height: dst_h,
                down_bg,
                up_bg,
                down_ub,
                _up_ub: up_ub,
            });
            cur_w = dst_w;
            cur_h = dst_h;
        }

        let make_bloom_down0_bg = |hdr_idx: usize, label: &str| {
            device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some(label),
                layout: bloom_layout,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: wgpu::BindingResource::TextureView(&resolved_hdr_views[hdr_idx]),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::Sampler(linear_sampler),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: bloom_mips[0].down_ub.as_entire_binding(),
                    },
                ],
            })
        };
        let bloom_down0_bgs = [
            make_bloom_down0_bg(0, "bloom-down0-bg-0"),
            make_bloom_down0_bg(1, "bloom-down0-bg-1"),
        ];

        let flare_w = (width / 2).max(1);
        let flare_h = (height / 2).max(1);
        let lens_flare_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("lens-flare-tex"),
            size: wgpu::Extent3d {
                width: flare_w,
                height: flare_h,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            texture_binding_view_dimension: None,
            format: hdr_scene_format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let lens_flare_view = lens_flare_tex.create_view(&Default::default());
        let make_lens_flare_bg = |hdr_idx: usize, label: &str| {
            device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some(label),
                layout: lens_flare_layout,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: wgpu::BindingResource::TextureView(&depth_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::TextureView(&resolved_hdr_views[hdr_idx]),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: wgpu::BindingResource::TextureView(&bloom_mips[0].view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 3,
                        resource: wgpu::BindingResource::TextureView(lens_dirt_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 4,
                        resource: wgpu::BindingResource::Sampler(linear_sampler),
                    },
                    wgpu::BindGroupEntry {
                        binding: 5,
                        resource: lens_uniform_buf.as_entire_binding(),
                    },
                    wgpu::BindGroupEntry {
                        binding: 6,
                        resource: wgpu::BindingResource::TextureView(shadow_array_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 7,
                        resource: wgpu::BindingResource::Sampler(sampler_shadow),
                    },
                ],
            })
        };
        let lens_flare_bgs = [
            make_lens_flare_bg(0, "lens-flare-bg-0"),
            make_lens_flare_bg(1, "lens-flare-bg-1"),
        ];

        // 1x1 R32Float ping-pong exposure targets for temporal eye adaptation (initialized to 1.0)
        let make_exp_tex = |label: &str| {
            let tex = device.create_texture(&wgpu::TextureDescriptor {
                label: Some(label),
                size: wgpu::Extent3d {
                    width: 1,
                    height: 1,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                texture_binding_view_dimension: None,
                format: wgpu::TextureFormat::R32Float,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT
                    | wgpu::TextureUsages::TEXTURE_BINDING
                    | wgpu::TextureUsages::COPY_DST,
                view_formats: &[],
            });
            queue.write_texture(
                wgpu::TexelCopyTextureInfo {
                    texture: &tex,
                    mip_level: 0,
                    origin: wgpu::Origin3d::ZERO,
                    aspect: wgpu::TextureAspect::All,
                },
                bytemuck::bytes_of(&1.0_f32),
                wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(4),
                    rows_per_image: Some(1),
                },
                wgpu::Extent3d {
                    width: 1,
                    height: 1,
                    depth_or_array_layers: 1,
                },
            );
            let view = tex.create_view(&Default::default());
            (tex, view)
        };
        // 5-level unthresholded HDR downsample pyramid (1/2 .. 1/32) feeding eye_adapt.wgsl
        // to eliminate sub-pixel temporal aliasing without bloom threshold bias.
        const ADAPT_MIP_COUNT: usize = 5;
        let mut adapt_mips: Vec<AdaptMip> = Vec::with_capacity(ADAPT_MIP_COUNT);
        let mut a_cur_w = width;
        let mut a_cur_h = height;
        for level in 0..ADAPT_MIP_COUNT {
            let src_w = a_cur_w;
            let src_h = a_cur_h;
            let dst_w = (a_cur_w / 2).max(1);
            let dst_h = (a_cur_h / 2).max(1);
            let tex = device.create_texture(&wgpu::TextureDescriptor {
                label: Some("adapt-mip"),
                size: wgpu::Extent3d {
                    width: dst_w,
                    height: dst_h,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                texture_binding_view_dimension: None,
                format: hdr_scene_format,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT
                    | wgpu::TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            });
            let view = tex.create_view(&Default::default());
            let down_u = BloomUniforms {
                texel_and_thresh: [
                    1.0 / (src_w.max(1) as f32),
                    1.0 / (src_h.max(1) as f32),
                    0.0,
                    0.0,
                ],
                filter_params: [0.0; 4],
            };
            let down_ub = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("adapt-down-ub"),
                contents: bytemuck::bytes_of(&down_u),
                usage: wgpu::BufferUsages::UNIFORM,
            });
            let src_view = if level == 0 {
                &resolved_hdr_views[0]
            } else {
                &adapt_mips[level - 1].view
            };
            let down_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("adapt-down-bg"),
                layout: bloom_layout,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: wgpu::BindingResource::TextureView(src_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::Sampler(linear_sampler),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: down_ub.as_entire_binding(),
                    },
                ],
            });
            adapt_mips.push(AdaptMip {
                _tex: tex,
                view,
                down_bg,
                _down_ub: down_ub,
            });
            a_cur_w = dst_w;
            a_cur_h = dst_h;
        }
        let make_adapt_down0_bg = |hdr_idx: usize, label: &str| {
            device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some(label),
                layout: bloom_layout,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: wgpu::BindingResource::TextureView(&resolved_hdr_views[hdr_idx]),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::Sampler(linear_sampler),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: adapt_mips[0]._down_ub.as_entire_binding(),
                    },
                ],
            })
        };
        let adapt_down0_bgs = [
            make_adapt_down0_bg(0, "adapt-down0-bg-0"),
            make_adapt_down0_bg(1, "adapt-down0-bg-1"),
        ];
        let adapt_input_view = &adapt_mips
            .last()
            .expect("eye adaptation mip chain is non-empty")
            .view;

        let (exp_tex0, exp_view0) = make_exp_tex("eye-adapt-0");
        let (exp_tex1, exp_view1) = make_exp_tex("eye-adapt-1");
        let make_eye_bg = |prev_view: &wgpu::TextureView, label: &str| {
            device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some(label),
                layout: eye_adapt_layout,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: wgpu::BindingResource::TextureView(adapt_input_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::TextureView(prev_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: wgpu::BindingResource::Sampler(linear_sampler),
                    },
                    wgpu::BindGroupEntry {
                        binding: 3,
                        resource: eye_adapt_uniform_buf.as_entire_binding(),
                    },
                ],
            })
        };
        let eye_adapt_bgs = [
            make_eye_bg(&exp_view1, "eye-adapt-bg-0"),
            make_eye_bg(&exp_view0, "eye-adapt-bg-1"),
        ];

        // Full-res HDR target for spatial cinema & weather pass (DoF, Motion Blur, Droplets, Heat Haze)
        let post_hdr_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("post-hdr"),
            size: extent,
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            texture_binding_view_dimension: None,
            format: hdr_scene_format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let post_hdr_view = post_hdr_tex.create_view(&Default::default());
        let make_scene_post_bg = |hdr_idx: usize, label: &str| {
            device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some(label),
                layout: scene_post_layout,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: wgpu::BindingResource::TextureView(&resolved_hdr_views[hdr_idx]),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::TextureView(&depth_view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: wgpu::BindingResource::Sampler(linear_sampler),
                    },
                    wgpu::BindGroupEntry {
                        binding: 3,
                        resource: scene_post_uniform_buf.as_entire_binding(),
                    },
                    wgpu::BindGroupEntry {
                        binding: 4,
                        resource: lens_splash_buf.as_entire_binding(),
                    },
                ],
            })
        };
        let scene_post_bgs = [
            make_scene_post_bg(0, "scene-post-bg-0"),
            make_scene_post_bg(1, "scene-post-bg-1"),
        ];

        let make_tonemap_bg =
            |hdr_view: &wgpu::TextureView, exp_view: &wgpu::TextureView, label: &str| {
                device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some(label),
                    layout: tonemap_layout,
                    entries: &[
                        wgpu::BindGroupEntry {
                            binding: 0,
                            resource: wgpu::BindingResource::TextureView(hdr_view),
                        },
                        wgpu::BindGroupEntry {
                            binding: 1,
                            resource: tonemap_uniform_buf.as_entire_binding(),
                        },
                        wgpu::BindGroupEntry {
                            binding: 2,
                            resource: wgpu::BindingResource::TextureView(&bloom_mips[0].view),
                        },
                        wgpu::BindGroupEntry {
                            binding: 3,
                            resource: wgpu::BindingResource::TextureView(&lens_flare_view),
                        },
                        wgpu::BindGroupEntry {
                            binding: 4,
                            resource: wgpu::BindingResource::Sampler(linear_sampler),
                        },
                        wgpu::BindGroupEntry {
                            binding: 5,
                            resource: wgpu::BindingResource::TextureView(exp_view),
                        },
                    ],
                })
            };
        let hdr_tonemap_bgs = [
            [
                make_tonemap_bg(&resolved_hdr_views[0], &exp_view0, "hdr-tonemap-bg-0-0"),
                make_tonemap_bg(&resolved_hdr_views[0], &exp_view1, "hdr-tonemap-bg-0-1"),
            ],
            [
                make_tonemap_bg(&resolved_hdr_views[1], &exp_view0, "hdr-tonemap-bg-1-0"),
                make_tonemap_bg(&resolved_hdr_views[1], &exp_view1, "hdr-tonemap-bg-1-1"),
            ],
        ];
        let post_tonemap_bgs = [
            make_tonemap_bg(&post_hdr_view, &exp_view0, "post-tonemap-bg-0"),
            make_tonemap_bg(&post_hdr_view, &exp_view1, "post-tonemap-bg-1"),
        ];

        Offscreen3dTargets {
            _scene_hdr: scene_hdr,
            scene_hdr_view,
            _velocity_tex: velocity_tex,
            velocity_view,
            _resolved_hdr: [resolved_hdr_0, resolved_hdr_1],
            resolved_hdr_views,
            taa_bgs,
            depth_view,
            _exposure_tex: [exp_tex0, exp_tex1],
            exposure_views: [exp_view0, exp_view1],
            eye_adapt_bgs,
            adapt_down0_bgs,
            adapt_mips,
            bloom_down0_bgs,
            bloom_mips,
            _lens_flare_tex: lens_flare_tex,
            lens_flare_view,
            lens_flare_bgs,
            _post_hdr_tex: post_hdr_tex,
            post_hdr_view,
            scene_post_bgs,
            hdr_tonemap_bgs,
            post_tonemap_bgs,
        }
    }

    pub(super) fn ensure_overlay_hdr(&mut self) {
        let w = self.surface.output_target.width.max(1);
        let h = self.surface.output_target.height.max(1);
        if self
            .post
            .overlay_hdr
            .as_ref()
            .is_some_and(|o| o.width == w && o.height == h)
        {
            return;
        }
        let targets_3d = self.post.targets_3d.as_ref().expect("3D targets ready");
        let tex = self.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("overlay-hdr"),
            size: wgpu::Extent3d {
                width: w,
                height: h,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            texture_binding_view_dimension: None,
            format: wgpu::TextureFormat::Rgba16Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let view = tex.create_view(&Default::default());
        let tonemap_bg = self.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("overlay-tonemap-bg"),
            layout: &self.layouts.tonemap_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: self.post.tonemap_uniform_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::TextureView(&targets_3d.bloom_mips[0].view),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: wgpu::BindingResource::TextureView(&targets_3d.lens_flare_view),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: wgpu::BindingResource::Sampler(&self.samplers.sampler_linear_clamp),
                },
                wgpu::BindGroupEntry {
                    binding: 5,
                    resource: wgpu::BindingResource::TextureView(&targets_3d.exposure_views[0]),
                },
            ],
        });
        self.post.overlay_hdr = Some(super::OverlayHdrTarget {
            width: w,
            height: h,
            _tex: tex,
            view,
            tonemap_bg,
        });
    }

    #[allow(clippy::too_many_arguments)]
    pub fn resize(&mut self, width: u32, height: u32) {
        if width == 0 || height == 0 {
            return;
        }
        if self.surface.surface_config.width == width && self.surface.surface_config.height == height {
            return;
        }
        self.surface.surface_config.width = width;
        self.surface.surface_config.height = height;
        self.surface.surface.configure(&self.device, &self.surface.surface_config);
        self.surface.output_target = Self::create_output_target(
            &self.device,
            &self.layouts.blit_layout,
            &self.samplers.sampler_nearest_clamp,
            width,
            height,
            self.hdr.output_format,
        );
        self.post.overlay_hdr = None;
        if self.post.targets_3d.is_some()
            && let Some(gpu_3d) = &self.pipelines.gpu_3d
            && let Some(particles) = &self.particles
        {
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
                &gpu_3d.lens_dirt_view,
                &self.shadows.shadow_array_view,
                &self.samplers.sampler_shadow,
                &self.layouts.scene_post_layout,
                &self.post.scene_post_uniform_buf,
                &particles.lens_splash_buf,
                &self.layouts.tonemap_layout,
                &self.post.tonemap_uniform_buf,
                &self.samplers.sampler_linear_clamp,
                width,
                height,
                self.surface.hdr_scene_format,
            ));
        }
        self.post.prev_camera_vp = None;
        self.post.taa_history_valid = false;
        self.post.exposure_needs_reset = true;
        self.staging.main_color_initialized = false;
    }


    pub fn create_render_target(&mut self, width: u32, height: u32, _params: RenderTargetParams) -> RenderTarget {
        let w = width.max(1);
        let h = height.max(1);
        let extent = wgpu::Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        };
        let color_tex_gpu = self.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("rt-color"),
            size: extent,
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            texture_binding_view_dimension: None,
            format: wgpu::TextureFormat::Rgba16Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let color_view = color_tex_gpu.create_view(&Default::default());
        let bind_group = self.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("rt-bg"),
            layout: &self.layouts.texture_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&color_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&self.samplers.sampler_linear_clamp),
                },
            ],
        });
        let color_tex = Arc::new(GpuTexture {
            width: w,
            height: h,
            texture: color_tex_gpu,
            view: color_view,
            repeat: false,
            mipmapped: false,
            bind_group: Mutex::new(bind_group),
        });
        let depth_tex = self.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("rt-depth"),
            size: extent,
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            texture_binding_view_dimension: None,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        });
        let depth_view = depth_tex.create_view(&Default::default());
        let id = alloc_render_target_slot(
            &mut self.render_targets,
            GpuRenderTarget {
                color_tex: color_tex.clone(),
                depth_view,
            },
        );
        RenderTarget {
            texture: Texture2D { inner: color_tex },
            id,
            _guard: Arc::new(RenderTargetGuard::new(id)),
        }
    }

    pub fn destroy_render_target(&mut self, id: usize) {
        free_render_target_slot(&mut self.render_targets, id);
    }

}

pub(super) fn alloc_render_target_slot<T>(slots: &mut Vec<Option<T>>, value: T) -> usize {
    if let Some(idx) = slots.iter().position(Option::is_none) {
        slots[idx] = Some(value);
        idx
    } else {
        let idx = slots.len();
        slots.push(Some(value));
        idx
    }
}

pub(super) fn free_render_target_slot<T>(slots: &mut [Option<T>], id: usize) -> bool {
    if let Some(slot) = slots.get_mut(id) {
        slot.take().is_some()
    } else {
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn render_target_slots_free_and_reuse() {
        let mut slots: Vec<Option<&'static str>> = Vec::new();
        let id0 = alloc_render_target_slot(&mut slots, "rt0");
        let id1 = alloc_render_target_slot(&mut slots, "rt1");
        assert_eq!((id0, id1), (0, 1));
        assert_eq!(slots.len(), 2);

        assert!(free_render_target_slot(&mut slots, id0));
        assert!(!free_render_target_slot(&mut slots, id0));
        assert!(!free_render_target_slot(&mut slots, 99));
        assert!(slots[id0].is_none());
        assert_eq!(slots[id1], Some("rt1"));

        let id_reused = alloc_render_target_slot(&mut slots, "rt2");
        assert_eq!(id_reused, id0);
        assert_eq!(slots.len(), 2);
        assert_eq!(slots[id0], Some("rt2"));
    }
}
