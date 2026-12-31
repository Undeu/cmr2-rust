use bytemuck::{Pod, Zeroable};
use wgpu::util::DeviceExt;

use super::shader_preproc::preprocess_wgsl;

pub const HEIGHT_RING_DIM: u32 = 256;
pub const HEIGHT_RING_SPAN_M: f32 = 96.0;
pub const MAX_GPU_WAKE_NODES: usize = 16;
pub const MAX_GPU_OBSTACLES: usize = 16;
pub const MAX_LENS_SPLASHES: usize = 16;

pub const PARTICLE_KIND_GRAVEL: u32 = 0;
pub const PARTICLE_KIND_SOIL: u32 = 1;
pub const PARTICLE_KIND_MUD_CLUMP: u32 = 2;
pub const PARTICLE_KIND_SNOW_CHUNK: u32 = 3;
pub const PARTICLE_KIND_SNOW_POWDER: u32 = 4;
pub const PARTICLE_KIND_WATER_DROP: u32 = 5;
pub const PARTICLE_KIND_GRASS_LEAF: u32 = 6;
pub const PARTICLE_KIND_SPARK: u32 = 7;
pub const PARTICLE_KIND_GLASS_SHARD: u32 = 8;
pub const PARTICLE_KIND_PAINT_CHIP: u32 = 9;
pub const PARTICLE_KIND_MUD_WATER_DROP: u32 = 10;

pub const PARTICLE_SIM_FLAG_ALLOW_LENS_SPLASH: u32 = 1 << 1;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum ParticleQuality {
    Medium = 0,
    #[default]
    High = 1,
    Ultra = 2,
}

impl ParticleQuality {
    pub const ALL: [Self; 3] = [Self::Medium, Self::High, Self::Ultra];

    pub const fn capacity(self) -> u32 {
        match self {
            Self::Medium => 16_384,
            Self::High => 32_768,
            Self::Ultra => 65_536,
        }
    }

    pub const fn from_index(idx: usize) -> Self {
        match idx {
            0 => Self::Medium,
            2 => Self::Ultra,
            _ => Self::High,
        }
    }

    pub const fn to_index(self) -> usize {
        self as usize
    }

    #[cfg(not(feature = "demo"))]
    pub fn from_env() -> Option<Self> {
        let raw = std::env::var("CMR2_PARTICLES_QUALITY").ok()?;
        match raw.trim().to_ascii_lowercase().as_str() {
            "medium" | "moyen" | "med" | "16k" => Some(Self::Medium),
            "high" | "haut" | "32k" => Some(Self::High),
            "ultra" | "64k" => Some(Self::Ultra),
            _ => None,
        }
    }
}

/// Packs `(kind, restitution [0..1], wake_coupling [0..2], seed_12)` into one `u32`.
#[inline]
pub fn pack_particle_meta(kind: u32, restitution: f32, wake_coupling: f32, seed: u32) -> u32 {
    let k = kind & 0xF;
    let r = (restitution.clamp(0.0, 1.0) * 255.0).round() as u32;
    let w = ((wake_coupling.clamp(0.0, 2.0) * 0.5) * 255.0).round() as u32;
    let s = seed & 0xFFF;
    k | (r << 4) | (w << 12) | (s << 20)
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, Pod, Zeroable)]
pub struct GpuSpawnEmitter {
    /// xyz = world origin, w = f32::from_bits(count)
    pub pos_count: [f32; 4],
    /// xyz = base world velocity (m/s), w = velocity spread (m/s)
    pub vel_spread: [f32; 4],
    /// xyz = emitter tangent/normal axis, w = position spread radius (m)
    pub dir_radius: [f32; 4],
    /// rgb = linear albedo, w = gloss/alpha (or initial Kelvin for sparks)
    pub color_alpha: [f32; 4],
    /// size_min, size_max, life_min, life_max
    pub params_a: [f32; 4],
    /// f32::from_bits(cursor_start), f32::from_bits(packed_meta), drag_coeff, f32::from_bits(seed)
    pub params_b: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, Pod, Zeroable)]
pub struct GpuObstaclePrimitive {
    /// Capsule: base_xyz, radius (> 0.0). Box: center_xyz, -1.0.
    pub obs_a: [f32; 4],
    /// Capsule: top_xyz, restitution. Box: half_xyz, restitution.
    pub obs_b: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, Pod, Zeroable)]
pub struct GpuWakeNode {
    /// xyz = world rear wake center, w = speed (m/s)
    pub pos_speed: [f32; 4],
    /// xyz = horizontal forward unit dir, w = age (s)
    pub fwd_age: [f32; 4],
}

#[derive(Clone, Debug)]
pub struct HeightRingRect {
    pub x: u32,
    pub y: u32,
    pub width: u32,
    pub height: u32,
    /// Packed RGBA16F (`[u16; 4]` per texel, row-major).
    pub data: Vec<u8>,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct ParticleSimUniforms {
    /// x = dt, y = sim_time, z = wetness, w = f32::from_bits(flags)
    pub dt_time_flags: [f32; 4],
    /// x = max_particles, y = emitter_count, z = wake_node_count, w = obstacle_count
    pub counts: [u32; 4],
    /// x = ring_center_x, y = ring_center_z, z = ring_span_m, w = ring_base_y
    pub height_ring: [f32; 4],
    /// xyz = wind (m/s), w = gravity (m/s^2)
    pub wind_gravity: [f32; 4],
    /// xyz = camera world pos, w = lens hit radius (m)
    pub camera_pos_rad: [f32; 4],
    /// xyz = camera right, w = aspect
    pub camera_right: [f32; 4],
    /// xyz = camera up, w = tan(fovy/2)
    pub camera_up: [f32; 4],
    /// xyz = camera forward, w = is_cockpit (0/1)
    pub camera_fwd: [f32; 4],
    pub car_inv_mat: [[f32; 4]; 4],
    pub car_fwd_mat: [[f32; 4]; 4],
    pub car_vel_speed: [f32; 4],
    pub car_box_center: [f32; 4],
    pub car_box_half: [f32; 4],
    pub wheels: [[f32; 4]; 4],
    pub wake_pos_speed: [[f32; 4]; MAX_GPU_WAKE_NODES],
    pub wake_fwd_age: [[f32; 4]; MAX_GPU_WAKE_NODES],
    pub obs_a: [[f32; 4]; MAX_GPU_OBSTACLES],
    pub obs_b: [[f32; 4]; MAX_GPU_OBSTACLES],
}

impl Default for ParticleSimUniforms {
    fn default() -> Self {
        Self {
            dt_time_flags: [0.0, 0.0, 0.0, 0.0],
            counts: [ParticleQuality::High.capacity(), 0, 0, 0],
            height_ring: [0.0, 0.0, HEIGHT_RING_SPAN_M, 0.0],
            wind_gravity: [0.75, 0.0, 0.22, 9.81],
            camera_pos_rad: [0.0, 0.0, 0.0, 0.35],
            camera_right: [1.0, 0.0, 0.0, 16.0 / 9.0],
            camera_up: [0.0, 1.0, 0.0, 0.55],
            camera_fwd: [0.0, 0.0, 1.0, 0.0],
            car_inv_mat: glam::Mat4::IDENTITY.to_cols_array_2d(),
            car_fwd_mat: glam::Mat4::IDENTITY.to_cols_array_2d(),
            car_vel_speed: [0.0; 4],
            car_box_center: [0.0, 0.48, 0.0, 0.14],
            car_box_half: [0.84, 0.52, 1.92, 1.0],
            wheels: [[0.0, 0.0, 0.0, 0.32]; 4],
            wake_pos_speed: [[0.0; 4]; MAX_GPU_WAKE_NODES],
            wake_fwd_age: [[0.0, 0.0, 1.0, 99.0]; MAX_GPU_WAKE_NODES],
            obs_a: [[0.0; 4]; MAX_GPU_OBSTACLES],
            obs_b: [[0.0; 4]; MAX_GPU_OBSTACLES],
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct GpuParticleFrame {
    pub reset: bool,
    pub uniforms: ParticleSimUniforms,
    pub emitters: Vec<GpuSpawnEmitter>,
    pub height_ring_rects: Vec<HeightRingRect>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GpuParticleDrawMode {
    Opaque,
    Translucent,
    MirrorLod,
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct ParticleRenderUniforms {
    params: [u32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct IndirectSlotInit {
    index_count: u32,
    instance_count: u32,
    first_index: u32,
    base_vertex: i32,
    first_instance: u32,
    pad: [u32; 3],
}

const PARTICLE_BYTES: u64 = 64;
const MAX_EMITTERS_PER_FRAME: usize = 256;
const LENS_SPLASH_BUF_BYTES: u64 = 16 + (MAX_LENS_SPLASHES as u64) * 32;

pub(super) struct GpuParticleSystem {
    pub(super) quality: ParticleQuality,
    capacity: u32,
    // Layouts
    sim_uniform_layout: wgpu::BindGroupLayout,
    spawn_layout: wgpu::BindGroupLayout,
    sim_rw_layout: wgpu::BindGroupLayout,
    render_layout: wgpu::BindGroupLayout,
    // Compute pipelines
    cs_reset: wgpu::ComputePipeline,
    cs_clear_args: wgpu::ComputePipeline,
    cs_spawn: wgpu::ComputePipeline,
    cs_sim: wgpu::ComputePipeline,
    // Render pipelines (main MSAA & mirror 1x)
    rp_opaque_main: wgpu::RenderPipeline,
    rp_translucent_main: wgpu::RenderPipeline,
    rp_opaque_main_nomrt: wgpu::RenderPipeline,
    rp_translucent_main_nomrt: wgpu::RenderPipeline,
    rp_opaque_mirror: wgpu::RenderPipeline,
    rp_translucent_mirror: wgpu::RenderPipeline,
    // Static buffers & textures
    index_buf: wgpu::Buffer,
    sim_uniform_buf: wgpu::Buffer,
    emitters_buf: wgpu::Buffer,
    pub(super) indirect_args_buf: wgpu::Buffer,
    pub(super) lens_splash_buf: wgpu::Buffer,
    height_ring_tex: wgpu::Texture,
    height_ring_view: wgpu::TextureView,
    height_ring_sampler: wgpu::Sampler,
    render_ub_opaque: wgpu::Buffer,
    render_ub_translucent: wgpu::Buffer,
    render_ub_mirror: wgpu::Buffer,
    // Capacity-dependent buffers
    particles_buf: wgpu::Buffer,
    alive_lists_buf: wgpu::Buffer,
    // Bind groups
    sim_uniform_bg: wgpu::BindGroup,
    spawn_bg: wgpu::BindGroup,
    sim_rw_bg: wgpu::BindGroup,
    render_bg_opaque: wgpu::BindGroup,
    render_bg_translucent: wgpu::BindGroup,
    render_bg_mirror: wgpu::BindGroup,
    // Pending frame work
    pending_frame: Option<GpuParticleFrame>,
    needs_initial_reset: bool,
    last_render_ub_params: Option<(u32, u32, u32)>,
    activity: ParticleActivityTracker,
}

#[derive(Clone, Copy, Debug, Default)]
struct ParticleActivityTracker {
    active_particles_ttl: f32,
    splash_particles_ttl: f32,
    lens_splash_ttl: f32,
    idle_cleared: bool,
}

impl ParticleActivityTracker {
    fn reset(&mut self, idle_cleared: bool) {
        self.active_particles_ttl = 0.0;
        self.splash_particles_ttl = 0.0;
        self.lens_splash_ttl = 0.0;
        self.idle_cleared = idle_cleared;
    }

    fn has_active_lens_splashes(&self) -> bool {
        self.lens_splash_ttl > 0.0
    }

    /// Updates TTLs for the current frame before deciding whether to run compute.
    /// Returns `true` if `cs_sim` must run this frame.
    fn begin_step(
        &mut self,
        emitters: &[GpuSpawnEmitter],
        allow_splash: bool,
        is_cockpit: bool,
    ) -> bool {
        for em in emitters {
            let life_max = em.params_a[3].max(0.1);
            self.active_particles_ttl = self.active_particles_ttl.max(life_max + 0.15);
            let kind = em.params_b[1].to_bits() & 0xF;
            if matches!(
                kind,
                PARTICLE_KIND_WATER_DROP | PARTICLE_KIND_MUD_WATER_DROP | PARTICLE_KIND_MUD_CLUMP
            ) {
                self.splash_particles_ttl = self.splash_particles_ttl.max(life_max + 0.15);
            }
        }
        if !emitters.is_empty() {
            self.idle_cleared = false;
        }
        if is_cockpit {
            self.lens_splash_ttl = 0.0;
        } else if allow_splash && self.splash_particles_ttl > 0.0 {
            // Max lens splash lifetime in particles_sim.wgsl is 3.2s (mud) + safety margin.
            self.lens_splash_ttl = self.lens_splash_ttl.max(3.35);
        }
        !emitters.is_empty() || self.active_particles_ttl > 0.0 || self.lens_splash_ttl > 0.0
    }

    fn finish_step(&mut self, dt: f32, allow_splash: bool, is_cockpit: bool) {
        self.active_particles_ttl = (self.active_particles_ttl - dt).max(0.0);
        self.splash_particles_ttl = (self.splash_particles_ttl - dt).max(0.0);
        if !is_cockpit && !(allow_splash && self.splash_particles_ttl > 0.0) {
            self.lens_splash_ttl = (self.lens_splash_ttl - dt).max(0.0);
        }
    }
}

impl GpuParticleSystem {
    pub(super) fn new(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        scene_pass_layout: &wgpu::BindGroupLayout,
        hdr_scene_format: wgpu::TextureFormat,
        hdr_msaa_samples: u32,
        quality: ParticleQuality,
    ) -> Self {
        let capacity = quality.capacity();

        let sim_uniform_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("particles-sim-ub-layout"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::COMPUTE,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });

        let spawn_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("particles-spawn-layout"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: true },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: false },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });

        let sim_rw_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("particles-sim-rw-layout"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: false },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: false },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: false },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: false },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 4,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 5,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });

        let render_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("particles-render-layout"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: true },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::VERTEX,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: true },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::VERTEX,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });

        let sim_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("particles_sim.wgsl"),
            source: wgpu::ShaderSource::Wgsl(
                preprocess_wgsl(include_str!("../shaders/particles_sim.wgsl")).into(),
            ),
        });
        let render_shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("particles_render.wgsl"),
            source: wgpu::ShaderSource::Wgsl(
                preprocess_wgsl(include_str!("../shaders/particles_render.wgsl")).into(),
            ),
        });

        let cs_spawn_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("particles-spawn-pipe-layout"),
            bind_group_layouts: &[Some(&sim_uniform_layout), Some(&spawn_layout)],
            immediate_size: 0,
        });
        let cs_sim_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("particles-sim-pipe-layout"),
            bind_group_layouts: &[Some(&sim_uniform_layout), None, Some(&sim_rw_layout)],
            immediate_size: 0,
        });

        let make_cs = |label: &str, layout: &wgpu::PipelineLayout, entry: &str| {
            device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                label: Some(label),
                layout: Some(layout),
                module: &sim_shader,
                entry_point: Some(entry),
                compilation_options: Default::default(),
                cache: None,
            })
        };
        let cs_reset = make_cs("cs-particle-reset", &cs_sim_layout, "cs_particle_reset");
        let cs_clear_args = make_cs(
            "cs-particle-clear-args",
            &cs_sim_layout,
            "cs_particle_clear_args",
        );
        let cs_spawn = make_cs("cs-particle-spawn", &cs_spawn_layout, "cs_particle_spawn");
        let cs_sim = make_cs("cs-particle-sim", &cs_sim_layout, "cs_particle_sim");

        let rp_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("particles-render-pipe-layout"),
            bind_group_layouts: &[Some(scene_pass_layout), Some(&render_layout)],
            immediate_size: 0,
        });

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

        let make_rp = |label: &str,
                       vs_entry: &str,
                       fs_entry: &str,
                       color_format: wgpu::TextureFormat,
                       with_velocity_mrt: bool,
                       blend: Option<wgpu::BlendState>,
                       depth_write: bool,
                       cull_mode: Option<wgpu::Face>| {
            let color_target = Some(wgpu::ColorTargetState {
                format: color_format,
                blend,
                write_mask: wgpu::ColorWrites::ALL,
            });
            let vel_target = Some(wgpu::ColorTargetState {
                format: wgpu::TextureFormat::Rg16Float,
                blend: None,
                write_mask: wgpu::ColorWrites::empty(),
            });
            let mrt_targets = [color_target.clone(), vel_target];
            let single_targets = [color_target];
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&rp_layout),
                vertex: wgpu::VertexState {
                    module: &render_shader,
                    entry_point: Some(vs_entry),
                    buffers: &[],
                    compilation_options: Default::default(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &render_shader,
                    entry_point: Some(fs_entry),
                    targets: if with_velocity_mrt {
                        &mrt_targets
                    } else {
                        &single_targets
                    },
                    compilation_options: Default::default(),
                }),
                primitive: wgpu::PrimitiveState {
                    topology: wgpu::PrimitiveTopology::TriangleList,
                    front_face: wgpu::FrontFace::Ccw,
                    cull_mode,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: wgpu::TextureFormat::Depth32Float,
                    depth_write_enabled: Some(depth_write),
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

        let _ = hdr_msaa_samples;
        let rp_opaque_main = make_rp(
            "particles-opaque-main",
            "vs_opaque",
            "fs_opaque_mrt",
            hdr_scene_format,
            true,
            None,
            true,
            Some(wgpu::Face::Back),
        );
        let rp_translucent_main = make_rp(
            "particles-translucent-main",
            "vs_translucent",
            "fs_translucent_mrt",
            hdr_scene_format,
            true,
            Some(premul_blend),
            false,
            None,
        );
        let rp_opaque_main_nomrt = make_rp(
            "particles-opaque-main-nomrt",
            "vs_opaque",
            "fs_opaque",
            hdr_scene_format,
            false,
            None,
            true,
            Some(wgpu::Face::Back),
        );
        let rp_translucent_main_nomrt = make_rp(
            "particles-translucent-main-nomrt",
            "vs_translucent",
            "fs_translucent",
            hdr_scene_format,
            false,
            Some(premul_blend),
            false,
            None,
        );
        let rp_opaque_mirror = make_rp(
            "particles-opaque-mirror",
            "vs_opaque",
            "fs_opaque",
            wgpu::TextureFormat::Rgba16Float,
            false,
            None,
            true,
            Some(wgpu::Face::Back),
        );
        let rp_translucent_mirror = make_rp(
            "particles-translucent-mirror",
            "vs_translucent",
            "fs_translucent",
            wgpu::TextureFormat::Rgba16Float,
            false,
            Some(premul_blend),
            false,
            None,
        );

        // 0..24: 8 unshared octahedral triangles; 24..30: translucent quad.
        let mut indices: Vec<u32> = (0..24).collect();
        indices.extend_from_slice(&[0, 1, 2, 3, 4, 5]);
        let index_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("particles-static-ib"),
            contents: bytemuck::cast_slice(&indices),
            usage: wgpu::BufferUsages::INDEX,
        });

        let sim_uniform_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("particles-sim-ub"),
            contents: bytemuck::bytes_of(&ParticleSimUniforms::default()),
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        });

        let emitters_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("particles-emitters-sb"),
            size: (MAX_EMITTERS_PER_FRAME * std::mem::size_of::<GpuSpawnEmitter>()) as u64,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        let init_slots = [
            IndirectSlotInit {
                index_count: 24,
                instance_count: 0,
                first_index: 0,
                base_vertex: 0,
                first_instance: 0,
                pad: [0; 3],
            },
            IndirectSlotInit {
                index_count: 6,
                instance_count: 0,
                first_index: 24,
                base_vertex: 0,
                first_instance: 0,
                pad: [0; 3],
            },
            IndirectSlotInit {
                index_count: 24,
                instance_count: 0,
                first_index: 0,
                base_vertex: 0,
                first_instance: 0,
                pad: [0; 3],
            },
        ];
        let indirect_args_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("particles-indirect-args"),
            contents: bytemuck::cast_slice(&init_slots),
            usage: wgpu::BufferUsages::INDIRECT
                | wgpu::BufferUsages::STORAGE
                | wgpu::BufferUsages::COPY_DST,
        });

        let lens_splash_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("particles-lens-splashes"),
            contents: &vec![0u8; LENS_SPLASH_BUF_BYTES as usize],
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
        });

        let height_ring_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("particles-height-ring"),
            size: wgpu::Extent3d {
                width: HEIGHT_RING_DIM,
                height: HEIGHT_RING_DIM,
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
        let height_ring_view = height_ring_tex.create_view(&Default::default());
        // Initialize height ring to sentinel very low height (-1000.0 f16 = 0xE3D0) so no phantom floor exists.
        {
            let px: [u8; 8] = [0xD0, 0xE3, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00];
            let mut init_data = Vec::with_capacity((HEIGHT_RING_DIM * HEIGHT_RING_DIM * 8) as usize);
            for _ in 0..(HEIGHT_RING_DIM * HEIGHT_RING_DIM) {
                init_data.extend_from_slice(&px);
            }
            queue.write_texture(
                wgpu::TexelCopyTextureInfo {
                    texture: &height_ring_tex,
                    mip_level: 0,
                    origin: wgpu::Origin3d::ZERO,
                    aspect: wgpu::TextureAspect::All,
                },
                &init_data,
                wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(HEIGHT_RING_DIM * 8),
                    rows_per_image: Some(HEIGHT_RING_DIM),
                },
                wgpu::Extent3d {
                    width: HEIGHT_RING_DIM,
                    height: HEIGHT_RING_DIM,
                    depth_or_array_layers: 1,
                },
            );
        }
        let height_ring_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("particles-height-ring-sampler"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Nearest,
            ..Default::default()
        });

        let render_ub_opaque = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("particles-render-ub-opaque"),
            size: 16,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let render_ub_translucent = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("particles-render-ub-translucent"),
            size: 16,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let render_ub_mirror = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("particles-render-ub-mirror"),
            size: 16,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        let sim_uniform_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("particles-sim-ub-bg"),
            layout: &sim_uniform_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: sim_uniform_buf.as_entire_binding(),
            }],
        });

        let (
            particles_buf,
            alive_lists_buf,
            spawn_bg,
            sim_rw_bg,
            render_bg_opaque,
            render_bg_translucent,
            render_bg_mirror,
        ) = Self::alloc_capacity_resources(
            device,
            queue,
            capacity,
            &spawn_layout,
            &sim_rw_layout,
            &render_layout,
            &emitters_buf,
            &indirect_args_buf,
            &lens_splash_buf,
            &height_ring_view,
            &height_ring_sampler,
            &render_ub_opaque,
            &render_ub_translucent,
            &render_ub_mirror,
        );

        Self {
            quality,
            capacity,
            sim_uniform_layout,
            spawn_layout,
            sim_rw_layout,
            render_layout,
            cs_reset,
            cs_clear_args,
            cs_spawn,
            cs_sim,
            rp_opaque_main,
            rp_translucent_main,
            rp_opaque_main_nomrt,
            rp_translucent_main_nomrt,
            rp_opaque_mirror,
            rp_translucent_mirror,
            index_buf,
            sim_uniform_buf,
            emitters_buf,
            indirect_args_buf,
            lens_splash_buf,
            height_ring_tex,
            height_ring_view,
            height_ring_sampler,
            render_ub_opaque,
            render_ub_translucent,
            render_ub_mirror,
            particles_buf,
            alive_lists_buf,
            sim_uniform_bg,
            spawn_bg,
            sim_rw_bg,
            render_bg_opaque,
            render_bg_translucent,
            render_bg_mirror,
            pending_frame: None,
            needs_initial_reset: true,
            last_render_ub_params: None,
            activity: ParticleActivityTracker::default(),
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn alloc_capacity_resources(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        capacity: u32,
        spawn_layout: &wgpu::BindGroupLayout,
        sim_rw_layout: &wgpu::BindGroupLayout,
        render_layout: &wgpu::BindGroupLayout,
        emitters_buf: &wgpu::Buffer,
        indirect_args_buf: &wgpu::Buffer,
        lens_splash_buf: &wgpu::Buffer,
        height_ring_view: &wgpu::TextureView,
        height_ring_sampler: &wgpu::Sampler,
        render_ub_opaque: &wgpu::Buffer,
        render_ub_translucent: &wgpu::Buffer,
        render_ub_mirror: &wgpu::Buffer,
    ) -> (
        wgpu::Buffer,
        wgpu::Buffer,
        wgpu::BindGroup,
        wgpu::BindGroup,
        wgpu::BindGroup,
        wgpu::BindGroup,
        wgpu::BindGroup,
    ) {
        let particles_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("particles-state-sb"),
            size: u64::from(capacity) * PARTICLE_BYTES,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        // Single partitioned alive_lists buffer: [0..cap) opaque, [cap..2*cap) translucent, [2*cap..3*cap) mirror_lod
        let alive_lists_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("particles-alive-lists-sb"),
            size: u64::from(capacity) * 3 * 4,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        let spawn_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("particles-spawn-bg"),
            layout: spawn_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: emitters_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: particles_buf.as_entire_binding(),
                },
            ],
        });

        let sim_rw_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("particles-sim-rw-bg"),
            layout: sim_rw_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: particles_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: alive_lists_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: indirect_args_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: lens_splash_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: wgpu::BindingResource::TextureView(height_ring_view),
                },
                wgpu::BindGroupEntry {
                    binding: 5,
                    resource: wgpu::BindingResource::Sampler(height_ring_sampler),
                },
            ],
        });

        queue.write_buffer(
            render_ub_opaque,
            0,
            bytemuck::bytes_of(&ParticleRenderUniforms {
                params: [0, capacity, 0, 720],
            }),
        );
        queue.write_buffer(
            render_ub_translucent,
            0,
            bytemuck::bytes_of(&ParticleRenderUniforms {
                params: [capacity, capacity, 1, 720],
            }),
        );
        queue.write_buffer(
            render_ub_mirror,
            0,
            bytemuck::bytes_of(&ParticleRenderUniforms {
                params: [capacity * 2, capacity, 2, 256],
            }),
        );

        let make_rbg = |label: &str, ub: &wgpu::Buffer| {
            device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some(label),
                layout: render_layout,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: particles_buf.as_entire_binding(),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: alive_lists_buf.as_entire_binding(),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: ub.as_entire_binding(),
                    },
                ],
            })
        };

        let render_bg_opaque = make_rbg("particles-render-bg-opaque", render_ub_opaque);
        let render_bg_translucent = make_rbg("particles-render-bg-translucent", render_ub_translucent);
        let render_bg_mirror = make_rbg("particles-render-bg-mirror", render_ub_mirror);

        (
            particles_buf,
            alive_lists_buf,
            spawn_bg,
            sim_rw_bg,
            render_bg_opaque,
            render_bg_translucent,
            render_bg_mirror,
        )
    }

    pub(super) fn set_quality(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        quality: ParticleQuality,
    ) {
        if self.quality == quality {
            return;
        }
        self.quality = quality;
        self.capacity = quality.capacity();
        let (pbuf, abuf, spbg, srwbg, rbo, rbt, rbm) = Self::alloc_capacity_resources(
            device,
            queue,
            self.capacity,
            &self.spawn_layout,
            &self.sim_rw_layout,
            &self.render_layout,
            &self.emitters_buf,
            &self.indirect_args_buf,
            &self.lens_splash_buf,
            &self.height_ring_view,
            &self.height_ring_sampler,
            &self.render_ub_opaque,
            &self.render_ub_translucent,
            &self.render_ub_mirror,
        );
        self.particles_buf = pbuf;
        self.alive_lists_buf = abuf;
        self.spawn_bg = spbg;
        self.sim_rw_bg = srwbg;
        self.render_bg_opaque = rbo;
        self.render_bg_translucent = rbt;
        self.render_bg_mirror = rbm;
        self.needs_initial_reset = true;
        self.last_render_ub_params = None;
        self.activity.reset(false);
    }

    pub(super) fn has_active_lens_splashes(&self) -> bool {
        self.activity.has_active_lens_splashes()
    }

    pub(super) fn queue_reset(&mut self) {
        self.needs_initial_reset = true;
        self.pending_frame = None;
        self.activity.reset(false);
    }

    pub(super) fn queue_frame(&mut self, frame: GpuParticleFrame) {
        if frame.reset {
            self.needs_initial_reset = true;
        }
        self.pending_frame = Some(frame);
    }

    pub(super) fn dispatch_compute(
        &mut self,
        queue: &wgpu::Queue,
        belt: &mut wgpu::util::StagingBelt,
        encoder: &mut wgpu::CommandEncoder,
        viewport_h_px: u32,
        mirror_h_px: u32,
        ts_writes: Option<wgpu::ComputePassTimestampWrites<'_>>,
    ) {
        // Keep viewport height fresh for anti-shimmer minimum pixel clamping.
        let vp_h = viewport_h_px.max(1);
        let mir_h = mirror_h_px.max(1);
        let render_ub_key = (self.capacity, vp_h, mir_h);
        if self.last_render_ub_params != Some(render_ub_key) {
            super::stage_write_buffer(
                belt,
                encoder,
                &self.render_ub_opaque,
                0,
                bytemuck::bytes_of(&ParticleRenderUniforms {
                    params: [0, self.capacity, 0, vp_h],
                }),
            );
            super::stage_write_buffer(
                belt,
                encoder,
                &self.render_ub_translucent,
                0,
                bytemuck::bytes_of(&ParticleRenderUniforms {
                    params: [self.capacity, self.capacity, 1, vp_h],
                }),
            );
            super::stage_write_buffer(
                belt,
                encoder,
                &self.render_ub_mirror,
                0,
                bytemuck::bytes_of(&ParticleRenderUniforms {
                    params: [self.capacity * 2, self.capacity, 2, mir_h],
                }),
            );
            self.last_render_ub_params = Some(render_ub_key);
        }

        let Some(mut frame) = self.pending_frame.take() else {
            if self.needs_initial_reset {
                let mut u = ParticleSimUniforms::default();
                u.counts[0] = self.capacity;
                super::stage_write_buffer(
                    belt,
                    encoder,
                    &self.sim_uniform_buf,
                    0,
                    bytemuck::bytes_of(&u),
                );
                let mut cpass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                    label: Some("particles-reset-only"),
                    timestamp_writes: ts_writes,
                });
                cpass.set_pipeline(&self.cs_reset);
                cpass.set_bind_group(0, &self.sim_uniform_bg, &[]);
                cpass.set_bind_group(2, &self.sim_rw_bg, &[]);
                cpass.dispatch_workgroups(self.capacity.div_ceil(64), 1, 1);
                self.needs_initial_reset = false;
                self.activity.reset(true);
            }
            return;
        };

        let do_reset = self.needs_initial_reset || frame.reset;
        let dt = frame.uniforms.dt_time_flags[0];
        let is_paused = dt <= 0.0;

        // Upload dirty TerrainHeightRing rectangles even on reset.
        for rect in &frame.height_ring_rects {
            if rect.width == 0 || rect.height == 0 {
                continue;
            }
            let expected = (rect.width * rect.height * 8) as usize;
            if rect.data.len() < expected {
                continue;
            }
            queue.write_texture(
                wgpu::TexelCopyTextureInfo {
                    texture: &self.height_ring_tex,
                    mip_level: 0,
                    origin: wgpu::Origin3d {
                        x: rect.x,
                        y: rect.y,
                        z: 0,
                    },
                    aspect: wgpu::TextureAspect::All,
                },
                &rect.data[..expected],
                wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(rect.width * 8),
                    rows_per_image: Some(rect.height),
                },
                wgpu::Extent3d {
                    width: rect.width,
                    height: rect.height,
                    depth_or_array_layers: 1,
                },
            );
        }

        // Strict pause invariant: when dt == 0 and no reset is requested, do NOT touch alive_lists or indirect_args!
        if is_paused && !do_reset {
            return;
        }

        let emitter_count = frame.emitters.len().min(MAX_EMITTERS_PER_FRAME);
        frame.uniforms.counts[0] = self.capacity;
        frame.uniforms.counts[1] = emitter_count as u32;
        frame.uniforms.counts[2] = frame.uniforms.counts[2].min(MAX_GPU_WAKE_NODES as u32);
        frame.uniforms.counts[3] = frame.uniforms.counts[3].min(MAX_GPU_OBSTACLES as u32);

        let flags = frame.uniforms.dt_time_flags[3].to_bits();
        let allow_splash = (flags & PARTICLE_SIM_FLAG_ALLOW_LENS_SPLASH) != 0;
        let is_cockpit = frame.uniforms.camera_fwd[3] > 0.5;
        if do_reset {
            self.activity.reset(false);
        }
        let sim_needed = !is_paused
            && self
                .activity
                .begin_step(&frame.emitters[..emitter_count], allow_splash, is_cockpit);

        if !is_paused && !sim_needed {
            if do_reset {
                super::stage_write_buffer(
                    belt,
                    encoder,
                    &self.sim_uniform_buf,
                    0,
                    bytemuck::bytes_of(&frame.uniforms),
                );
                let mut cpass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                    label: Some("particles-reset-only"),
                    timestamp_writes: ts_writes,
                });
                cpass.set_pipeline(&self.cs_reset);
                cpass.set_bind_group(0, &self.sim_uniform_bg, &[]);
                cpass.set_bind_group(2, &self.sim_rw_bg, &[]);
                cpass.dispatch_workgroups(self.capacity.div_ceil(64), 1, 1);
                self.needs_initial_reset = false;
                self.activity.reset(true);
                return;
            }
            if !self.activity.idle_cleared {
                super::stage_write_buffer(
                    belt,
                    encoder,
                    &self.sim_uniform_buf,
                    0,
                    bytemuck::bytes_of(&frame.uniforms),
                );
                let mut cpass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                    label: Some("particles-idle-clear-args"),
                    timestamp_writes: ts_writes,
                });
                cpass.set_pipeline(&self.cs_clear_args);
                cpass.set_bind_group(0, &self.sim_uniform_bg, &[]);
                cpass.set_bind_group(2, &self.sim_rw_bg, &[]);
                cpass.dispatch_workgroups(1, 1, 1);
                self.activity.idle_cleared = true;
            }
            return;
        }

        super::stage_write_buffer(
            belt,
            encoder,
            &self.sim_uniform_buf,
            0,
            bytemuck::bytes_of(&frame.uniforms),
        );
        if emitter_count > 0 && !is_paused {
            super::stage_write_buffer(
                belt,
                encoder,
                &self.emitters_buf,
                0,
                bytemuck::cast_slice(&frame.emitters[..emitter_count]),
            );
        }

        if do_reset || (!is_paused && emitter_count > 0) {
            let mut cpass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("particles-reset-clear-spawn-pass"),
                timestamp_writes: None,
            });
            cpass.set_bind_group(0, &self.sim_uniform_bg, &[]);
            if do_reset {
                cpass.set_pipeline(&self.cs_reset);
                cpass.set_bind_group(2, &self.sim_rw_bg, &[]);
                cpass.dispatch_workgroups(self.capacity.div_ceil(64), 1, 1);
                self.needs_initial_reset = false;
                if is_paused {
                    self.activity.reset(true);
                }
            }
            if !is_paused && emitter_count > 0 {
                cpass.set_pipeline(&self.cs_spawn);
                cpass.set_bind_group(1, &self.spawn_bg, &[]);
                cpass.dispatch_workgroups(emitter_count as u32, 1, 1);
            }
        }

        if !is_paused {
            let mut cpass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("particles-sim-pass"),
                timestamp_writes: ts_writes,
            });
            cpass.set_bind_group(0, &self.sim_uniform_bg, &[]);
            cpass.set_bind_group(2, &self.sim_rw_bg, &[]);
            cpass.set_pipeline(&self.cs_clear_args);
            cpass.dispatch_workgroups(1, 1, 1);
            cpass.set_pipeline(&self.cs_sim);
            cpass.dispatch_workgroups(self.capacity.div_ceil(64), 1, 1);
            self.activity.finish_step(dt, allow_splash, is_cockpit);
        }
    }

    pub(super) fn draw_into_pass<'a>(
        &'a self,
        rpass: &mut wgpu::RenderPass<'a>,
        scene_pass_bg: &'a wgpu::BindGroup,
        pass_offset: u32,
        mode: GpuParticleDrawMode,
        with_velocity_mrt: bool,
    ) {
        let (pipe, rbg, indirect_offset) = match (mode, with_velocity_mrt) {
            (GpuParticleDrawMode::Opaque, true) => {
                (&self.rp_opaque_main, &self.render_bg_opaque, 0_u64)
            }
            (GpuParticleDrawMode::Opaque, false) => {
                (&self.rp_opaque_main_nomrt, &self.render_bg_opaque, 0_u64)
            }
            (GpuParticleDrawMode::Translucent, true) => {
                (&self.rp_translucent_main, &self.render_bg_translucent, 32_u64)
            }
            (GpuParticleDrawMode::Translucent, false) => (
                &self.rp_translucent_main_nomrt,
                &self.render_bg_translucent,
                32_u64,
            ),
            (GpuParticleDrawMode::MirrorLod, _) => {
                (&self.rp_opaque_mirror, &self.render_bg_mirror, 64_u64)
            }
        };
        rpass.set_pipeline(pipe);
        rpass.set_bind_group(0, scene_pass_bg, &[pass_offset]);
        rpass.set_bind_group(1, rbg, &[]);
        rpass.set_index_buffer(self.index_buf.slice(..), wgpu::IndexFormat::Uint32);
        rpass.draw_indexed_indirect(&self.indirect_args_buf, indirect_offset);
    }

    #[allow(dead_code)]
    pub(super) fn draw_translucent_mirror<'a>(
        &'a self,
        rpass: &mut wgpu::RenderPass<'a>,
        scene_pass_bg: &'a wgpu::BindGroup,
        pass_offset: u32,
    ) {
        rpass.set_pipeline(&self.rp_translucent_mirror);
        rpass.set_bind_group(0, scene_pass_bg, &[pass_offset]);
        rpass.set_bind_group(1, &self.render_bg_translucent, &[]);
        rpass.set_index_buffer(self.index_buf.slice(..), wgpu::IndexFormat::Uint32);
        rpass.draw_indexed_indirect(&self.indirect_args_buf, 32_u64);
    }

    #[allow(dead_code)]
    pub(super) fn layouts(&self) -> (&wgpu::BindGroupLayout, &wgpu::BindGroupLayout) {
        (&self.sim_uniform_layout, &self.render_layout)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_emitter(kind: u32, life_max: f32) -> GpuSpawnEmitter {
        let mut em = GpuSpawnEmitter::default();
        em.params_a[3] = life_max;
        em.params_b[1] = f32::from_bits(pack_particle_meta(kind, 0.2, 0.5, 1));
        em
    }

    #[test]
    fn dry_gravel_never_triggers_lens_splashes_and_goes_idle() {
        let mut tr = ParticleActivityTracker::default();
        let gravel = [make_emitter(PARTICLE_KIND_GRAVEL, 0.4)];
        assert!(tr.begin_step(&gravel, true, false));
        assert!(!tr.has_active_lens_splashes());
        tr.finish_step(0.1, true, false);
        assert!(!tr.has_active_lens_splashes());

        // Step past life_max + 0.15s margin (0.55s total: 0.1s above + 5x0.1s here).
        for _ in 0..5 {
            assert!(tr.begin_step(&[], true, false));
            tr.finish_step(0.1, true, false);
        }
        assert!(!tr.begin_step(&[], true, false));
        assert!(!tr.has_active_lens_splashes());
    }

    #[test]
    fn water_and_mud_keep_lens_splashes_alive_until_ttl_expires_or_cockpit() {
        let mut tr = ParticleActivityTracker::default();
        let mud = [make_emitter(PARTICLE_KIND_MUD_CLUMP, 0.5)];
        assert!(tr.begin_step(&mud, true, false));
        assert!(tr.has_active_lens_splashes());
        tr.finish_step(0.1, true, false);
        assert!(tr.has_active_lens_splashes());

        // Cockpit clears active lens splashes immediately.
        tr.begin_step(&[], false, true);
        assert!(!tr.has_active_lens_splashes());

        // Exterior water emission keeps lens splashes alive for at least 3.35s after splash particles end.
        let mut tr2 = ParticleActivityTracker::default();
        let water = [make_emitter(PARTICLE_KIND_WATER_DROP, 0.2)];
        assert!(tr2.begin_step(&water, true, false));
        tr2.finish_step(0.1, true, false);
        // Drain splash_particles_ttl (0.35s total) while lens_splash_ttl refreshes to 3.35s.
        for _ in 0..3 {
            assert!(tr2.begin_step(&[], true, false));
            tr2.finish_step(0.1, true, false);
        }
        assert!(tr2.splash_particles_ttl <= 0.001);
        assert!(tr2.has_active_lens_splashes());
        // Advance 3.2s: still alive.
        assert!(tr2.begin_step(&[], true, false));
        tr2.finish_step(3.2, true, false);
        assert!(tr2.has_active_lens_splashes());
        // Advance another 0.2s: expired and idle.
        assert!(tr2.begin_step(&[], true, false));
        tr2.finish_step(0.2, true, false);
        assert!(!tr2.has_active_lens_splashes());
        assert!(!tr2.begin_step(&[], true, false));
    }
}
