use std::sync::{Arc, Mutex};

use bytemuck::{Pod, Zeroable};

use super::debug_font::DebugFontAtlas;
use super::lens_types::{LensCameraProfile, LensFrameParams, LensTelemetry, LensTuningConfig};
use super::material::{Material, PipelineKind};
use super::rt::GpuRtScene;
use super::types::{
    Color, HdrConfig, LightingParams, Texture2D, Vec3, Vertex,
};

/// Phase 1 quick win: CPU mipmaps + 16x anisotropic filtering on 3D textures.
pub(crate) const ENABLE_3D_MIPMAPS_AF16: bool = true;
/// Phase 1 quick win: depth_write=false + LessEqual on effects, additive exhaust, and car shadow.
pub(crate) const ENABLE_TARGETED_DEPTH_WRITE_OFF: bool = true;
/// CSM shadow map resolution (2 cascades, 2048x2048 Depth32Float).
pub(crate) const SHADOW_MAP_SIZE: u32 = 2048;
/// Layers 0-1: directional sun/moon CSM. Layer 2: projective headlight shadow fallback (non-RT).
pub(crate) const SHADOW_CASCADES: u32 = 3;



mod color;
mod gpu_particles;
mod hdr;
mod init;
mod layouts;
mod passes;
mod pipelines;
mod postprocess;
mod profiler;
mod record;
mod resources;
mod shader_preproc;
mod targets;

pub use gpu_particles::{
    GpuObstaclePrimitive, GpuParticleDrawMode, GpuParticleFrame, GpuSpawnEmitter, GpuWakeNode,
    HEIGHT_RING_DIM, HEIGHT_RING_SPAN_M, HeightRingRect, MAX_GPU_OBSTACLES, MAX_GPU_WAKE_NODES,
    PARTICLE_KIND_GLASS_SHARD, PARTICLE_KIND_GRASS_LEAF, PARTICLE_KIND_GRAVEL,
    PARTICLE_KIND_MUD_CLUMP, PARTICLE_KIND_MUD_WATER_DROP, PARTICLE_KIND_PAINT_CHIP,
    PARTICLE_KIND_SNOW_CHUNK, PARTICLE_KIND_SNOW_POWDER, PARTICLE_KIND_SOIL, PARTICLE_KIND_SPARK,
    PARTICLE_KIND_WATER_DROP, PARTICLE_SIM_FLAG_ALLOW_LENS_SPLASH, ParticleQuality,
    ParticleSimUniforms, pack_particle_meta,
};
pub use profiler::{GpuProfileStats, ProfileConsumer, SceneGpuScope};
use profiler::GpuProfiler;

pub(crate) use color::srgb_to_linear_f32;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct TaaUniforms {
    /// x = 1.0 / width, y = 1.0 / height, z = reset (1.0 = ignore history), w = max_feedback (0.92)
    params0: [f32; 4],
    /// x = jitter_uv.x, y = jitter_uv.y, z = vel_scale, w = frame_index
    params1: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct TonemapUniforms {
    params: [f32; 4],
    post_params: [f32; 4],
    post_params2: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct EyeAdaptUniforms {
    params0: [f32; 4],
    params1: [f32; 4],
    params2: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct ScenePostUniforms {
    curr_to_prev: [[f32; 4]; 4],
    cam_params: [f32; 4],
    dof_params: [f32; 4],
    motion_drop: [f32; 4],
    exhaust_params: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct DepthResolveUniforms {
    params: [u32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct BloomUniforms {
    texel_and_thresh: [f32; 4],
    filter_params: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct LensUniforms {
    sun_screen: [f32; 4],
    sun_color_vis: [f32; 4],
    params0: [f32; 4],
    params1: [f32; 4],
    params2: [f32; 4],
    inv_vp: [[f32; 4]; 4],
    headlight_shadow_vp: [[f32; 4]; 4],
    cam_pos_scatter: [f32; 4],
    head_l_pos: [f32; 4],
    head_l_dir: [f32; 4],
    head_r_pos: [f32; 4],
    head_r_dir: [f32; 4],
    light_right: [f32; 4],
    light_up: [f32; 4],
    head_l_screen: [f32; 4],
    head_r_screen: [f32; 4],
}

const BLOOM_MIP_COUNT: usize = 6;


#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub(crate) struct GpuVertex {
    pub position: [f32; 3],
    pub uv: [f32; 2],
    pub color: [u8; 4],
    pub aux: [f32; 4],
    pub normal: [f32; 3],
}

impl GpuVertex {
    const ATTRIBS: [wgpu::VertexAttribute; 5] = wgpu::vertex_attr_array![
        0 => Float32x3,
        1 => Float32x2,
        2 => Unorm8x4,
        3 => Float32x4,
        4 => Float32x3,
    ];

    fn layout() -> wgpu::VertexBufferLayout<'static> {
        wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<Self>() as wgpu::BufferAddress,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &Self::ATTRIBS,
        }
    }

    fn from_vertex(v: &Vertex) -> Self {
        Self {
            position: v.position.to_array(),
            uv: v.uv.to_array(),
            color: v.color,
            aux: v.aux.to_array(),
            normal: v.normal.to_array(),
        }
    }
}

/// Alpha mode bitflags packed into `DrawUniforms.flags.x` (shared with WGSL shaders).
pub(super) const ALPHA_FLAG_CUTOUT: u32 = super::material::AlphaMode::FLAG_CUTOUT;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub(super) struct PassUniforms {
    view_proj: [[f32; 4]; 4],
    unjittered_view_proj: [[f32; 4]; 4],
    prev_view_proj: [[f32; 4]; 4],
    light_vp_0: [[f32; 4]; 4],
    light_vp_1: [[f32; 4]; 4],
    camera_pos: [f32; 4],
    sun_dir: [f32; 4],
    sun_color: [f32; 4],
    sky_ambient: [f32; 4],
    ground_ambient: [f32; 4],
    fog_color: [f32; 4],
    fog_params: [f32; 4],
    billboard_right: [f32; 4],
    billboard_forward: [f32; 4],
    sky_zenith: [f32; 4],
    sky_horizon: [f32; 4],
    atmo_rayleigh: [f32; 4],
    atmo_mie: [f32; 4],
    atmo_sun_disc: [f32; 4],
    atmo_extra: [f32; 4],
    /// x = shadow_map_size, y = 1.0 / shadow_map_size, z = pass_viewport_w, w = pass_viewport_h
    shadow_params: [f32; 4],
    car_headlight_l_pos: [f32; 4],
    car_headlight_l_dir: [f32; 4],
    car_headlight_r_pos: [f32; 4],
    car_headlight_r_dir: [f32; 4],
    car_light_right: [f32; 4],
    car_light_up: [f32; 4],
    car_taillight_l_pos: [f32; 4],
    car_taillight_r_pos: [f32; 4],
    car_reverse_pos: [f32; 4],
    headlight_shadow_vp: [[f32; 4]; 4],
    car_bounce_pos: [f32; 4],
    car_bounce_color: [f32; 4],
    car_flame_light_pos: [f32; 4],
    car_flame_light_color: [f32; 4],
    car_spark_light_pos: [f32; 4],
    car_spark_light_color: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub(super) struct DrawUniforms {
    model: [[f32; 4]; 4],
    prev_model: [[f32; 4]; 4],
    normal_mat_0: [f32; 4],
    normal_mat_1: [f32; 4],
    normal_mat_2: [f32; 4],
    /// x = emissive_boost (1.0 default), y = terrain_wetness, z = spec_strength, w = draw_flags
    params: [f32; 4],
    /// x = alpha_flags (ALPHA_FLAG_*), y/z/w = reserved (0)
    flags: [u32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct ShadowPassUniforms {
    light_vp: [[f32; 4]; 4],
    billboard_right: [f32; 4],
    billboard_forward: [f32; 4],
    params: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct UiUniforms {
    screen_size: [f32; 4],
}

pub(crate) struct GpuTexture {
    pub width: u32,
    pub height: u32,
    pub texture: wgpu::Texture,
    pub view: wgpu::TextureView,
    pub repeat: bool,
    pub mipmapped: bool,
    pub bind_group: Mutex<wgpu::BindGroup>,
}

pub(crate) struct GpuStaticMesh {
    pub vertex_buffer: wgpu::Buffer,
    pub index_buffer: wgpu::Buffer,
    pub index_count: u32,
    pub texture: Option<Texture2D>,
}

struct GpuRenderTarget {
    color_tex: Arc<GpuTexture>,
    depth_view: wgpu::TextureView,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum TargetKind {
    Main,
    RenderTarget(usize),
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum PassKind {
    Ui2D,
    Scene3D { overlay: bool },
    ShadowCascade(usize),
}

enum DrawCmd {
    Dynamic3D {
        pipeline: PipelineKind,
        use_rt: bool,
        scope: SceneGpuScope,
        pass_offset: u32,
        draw_offset: u32,
        tex: Arc<GpuTexture>,
        mask_tex: Option<Arc<GpuTexture>>,
        first_index: u32,
        index_count: u32,
    },
    Static3D {
        pipeline: PipelineKind,
        use_rt: bool,
        scope: SceneGpuScope,
        pass_offset: u32,
        draw_offset: u32,
        mesh: Arc<GpuStaticMesh>,
        mask_tex: Option<Arc<GpuTexture>>,
    },
    Cloth3D {
        pipeline: PipelineKind,
        pass_offset: u32,
        draw_offset: u32,
        tex: Arc<GpuTexture>,
        first_index: u32,
        index_count: u32,
    },
    ShadowDynamic {
        alpha_test: bool,
        pass_offset: u32,
        draw_offset: u32,
        tex: Arc<GpuTexture>,
        first_index: u32,
        index_count: u32,
    },
    ShadowStatic {
        alpha_test: bool,
        pass_offset: u32,
        draw_offset: u32,
        mesh: Arc<GpuStaticMesh>,
    },
    Dynamic2D {
        uniform_offset: u32,
        tex: Arc<GpuTexture>,
        first_index: u32,
        index_count: u32,
        scissor: Option<[u32; 4]>,
    },
    GpuParticles {
        pass_offset: u32,
        mode: GpuParticleDrawMode,
    },
}

pub(super) struct RecordedPass {
    target: TargetKind,
    kind: PassKind,
    clear_color_srgb: Option<Color>,
    clear_depth: bool,
    viewport: Option<[f32; 4]>,
    scissor: Option<[u32; 4]>,
    camera_vp: glam::Mat4,
    camera_pos: glam::Vec3,
    camera_fovy: f32,
    camera_z_near: f32,
    camera_z_far: f32,
    taa_eligible: bool,
    jitter_uv: [f32; 2],
    lens_params: LensFrameParams,
    lighting: LightingParams,
    draws: Vec<DrawCmd>,
}

struct BloomMip {
    _tex: wgpu::Texture,
    view: wgpu::TextureView,
    #[allow(dead_code)]
    width: u32,
    #[allow(dead_code)]
    height: u32,
    down_bg: wgpu::BindGroup,
    up_bg: Option<wgpu::BindGroup>,
    down_ub: wgpu::Buffer,
    _up_ub: Option<wgpu::Buffer>,
}

struct AdaptMip {
    _tex: wgpu::Texture,
    view: wgpu::TextureView,
    down_bg: wgpu::BindGroup,
    _down_ub: wgpu::Buffer,
}

pub(super) struct OutputTarget {
    width: u32,
    height: u32,
    output_color: wgpu::Texture,
    output_color_view: wgpu::TextureView,
    output_blit_bg: wgpu::BindGroup,
}

pub(super) struct Offscreen3dTargets {
    _scene_hdr: wgpu::Texture,
    scene_hdr_view: wgpu::TextureView,
    _velocity_tex: wgpu::Texture,
    velocity_view: wgpu::TextureView,
    _resolved_hdr: [wgpu::Texture; 2],
    resolved_hdr_views: [wgpu::TextureView; 2],
    taa_bgs: [wgpu::BindGroup; 2],
    depth_view: wgpu::TextureView,
    depth_resolve_bg: wgpu::BindGroup,
    _resolved_depth: wgpu::Texture,
    resolved_depth_view: wgpu::TextureView,
    _exposure_tex: [wgpu::Texture; 2],
    exposure_views: [wgpu::TextureView; 2],
    eye_adapt_bgs: [wgpu::BindGroup; 2],
    adapt_down0_bgs: [wgpu::BindGroup; 2],
    adapt_mips: Vec<AdaptMip>,
    bloom_down0_bgs: [wgpu::BindGroup; 2],
    bloom_mips: Vec<BloomMip>,
    _lens_flare_tex: wgpu::Texture,
    lens_flare_view: wgpu::TextureView,
    lens_flare_bgs: [wgpu::BindGroup; 2],
    _post_hdr_tex: wgpu::Texture,
    post_hdr_view: wgpu::TextureView,
    scene_post_bgs: [wgpu::BindGroup; 2],
    hdr_tonemap_bgs: [[wgpu::BindGroup; 2]; 2],
    post_tonemap_bgs: [wgpu::BindGroup; 2],
}

pub(super) struct Deferred3dGpu {
    pipelines: pipelines::Gpu3dPipelines,
    _moon_texture: wgpu::Texture,
    _milky_way_texture: wgpu::Texture,
    sky_celestial_bg: wgpu::BindGroup,
    _lens_dirt_texture: wgpu::Texture,
    lens_dirt_view: wgpu::TextureView,
}

pub(super) struct SwapchainState {
    pub(super) surface: wgpu::Surface<'static>,
    pub(super) surface_config: wgpu::SurfaceConfiguration,
    pub(super) sdr_swapchain_format: wgpu::TextureFormat,
    pub(super) hdr_msaa_samples: u32,
    pub(super) uniform_stride: u32,
    pub(super) output_target: OutputTarget,
}

pub(super) struct HdrState {
    pub(super) hdr_supported: bool,
    pub(super) display_hdr_enabled: bool,
    pub(super) detected_peak_nits: f32,
    pub(super) detected_sdr_white_nits: f32,
    pub(super) display_hdr_config: HdrConfig,
    pub(super) output_hdr_active: bool,
    pub(super) output_format: wgpu::TextureFormat,
    pub(super) effective_peak_nits: f32,
    pub(super) effective_scene_paper_white_nits: f32,
    pub(super) effective_ui_paper_white_nits: f32,
    pub(super) scene_paper_white_scale: f32,
    pub(super) ui_paper_white_scale: f32,
    pub(super) peak_ratio: f32,
}

pub(super) struct BindGroupLayouts {
    pub(super) texture_layout: wgpu::BindGroupLayout,
    pub(super) scene_pass_layout: wgpu::BindGroupLayout,
    pub(super) light_pass_layout: wgpu::BindGroupLayout,
    pub(super) draw_uniform_layout: wgpu::BindGroupLayout,
    pub(super) shadow_pass_layout: wgpu::BindGroupLayout,
    pub(super) ui_uniform_layout: wgpu::BindGroupLayout,
    pub(super) depth_resolve_layout: wgpu::BindGroupLayout,
    pub(super) taa_layout: wgpu::BindGroupLayout,
    pub(super) eye_adapt_layout: wgpu::BindGroupLayout,
    pub(super) bloom_layout: wgpu::BindGroupLayout,
    pub(super) lens_flare_layout: wgpu::BindGroupLayout,
    pub(super) scene_post_layout: wgpu::BindGroupLayout,
    pub(super) tonemap_layout: wgpu::BindGroupLayout,
    pub(super) blit_layout: wgpu::BindGroupLayout,
}

pub(super) struct SamplerSet {
    pub(super) sampler_linear_clamp: wgpu::Sampler,
    pub(super) sampler_nearest_clamp: wgpu::Sampler,
    pub(super) sampler_linear_repeat: wgpu::Sampler,
    pub(super) sampler_mip_af16_clamp: wgpu::Sampler,
    pub(super) sampler_mip_af16_repeat: wgpu::Sampler,
    pub(super) sampler_shadow: wgpu::Sampler,
    pub(super) sampler_sky_lut: wgpu::Sampler,
}

pub(super) struct ShadowResources {
    #[allow(dead_code)]
    pub(super) shadow_texture: wgpu::Texture,
    pub(super) shadow_array_view: wgpu::TextureView,
    pub(super) shadow_layer_views: [wgpu::TextureView; SHADOW_CASCADES as usize],
}

pub(super) fn stage_write_buffer(
    belt: &mut wgpu::util::StagingBelt,
    encoder: &mut wgpu::CommandEncoder,
    target: &wgpu::Buffer,
    offset: u64,
    data: &[u8],
) {
    let Some(size) = wgpu::BufferSize::new(data.len() as u64) else {
        return;
    };
    belt.write_buffer(encoder, target, offset, size)
        .copy_from_slice(data);
}

pub(super) struct SkyResources {
    #[allow(dead_code)]
    pub(super) sky_lut_texture: wgpu::Texture,
    pub(super) sky_lut_view: wgpu::TextureView,
    pub(super) trans_lut_texture: wgpu::Texture,
    pub(super) ms_lut_texture: wgpu::Texture,
    pub(super) sky_lut_uniform_buf: wgpu::Buffer,
    pub(super) sky_lut_gen_bg: wgpu::BindGroup,
    pub(super) sky_lut_dirty: bool,
    pub(super) celestial_uniform_buf: wgpu::Buffer,
    pub(super) pending_sky_lut_uniforms: Option<super::types::SkyLutUniforms>,
    pub(super) pending_celestial_uniforms: Option<super::types::SkyCelestialUniforms>,
}

pub(super) struct PipelineCache {
    pub(super) gpu_3d: Option<Deferred3dGpu>,
    pub(super) gpu_3d_rx: Option<std::sync::mpsc::Receiver<Deferred3dGpu>>,
    pub(super) pipeline_ui2d_sdr: wgpu::RenderPipeline,
    pub(super) pipeline_ui2d_hdr: wgpu::RenderPipeline,
    pub(super) pipeline_blit_sdr: wgpu::RenderPipeline,
    pub(super) pipeline_blit_hdr: wgpu::RenderPipeline,
}

pub(super) struct UiResources {
    pub(super) white_texture: Arc<GpuTexture>,
    pub(super) debug_font: DebugFontAtlas,
    pub(super) debug_font_texture: Arc<GpuTexture>,
}

pub(super) struct PostProcessResources {
    pub(super) tonemap_uniform_buf: wgpu::Buffer,
    pub(super) depth_resolve_uniform_buf: wgpu::Buffer,
    pub(super) taa_uniform_buf: wgpu::Buffer,
    pub(super) eye_adapt_uniform_buf: wgpu::Buffer,
    pub(super) lens_uniform_buf: wgpu::Buffer,
    pub(super) scene_post_uniform_buf: wgpu::Buffer,
    pub(super) targets_3d: Option<Offscreen3dTargets>,
    pub(super) taa_enabled: bool,
    pub(super) env_taa_override: Option<bool>,
    pub(super) taa_history_valid: bool,
    pub(super) taa_ping: usize,
    pub(super) taa_frame_index: u32,
    pub(super) lens_effects_enabled: bool,
    pub(super) env_lens_override: Option<bool>,
    pub(super) review_lens_override: Option<bool>,
    pub(super) lens_tuning: LensTuningConfig,
    pub(super) exposure_ping: usize,
    pub(super) exposure_needs_reset: bool,
    pub(super) prev_camera_vp: Option<glam::Mat4>,
    pub(super) prev_camera_profile: Option<LensCameraProfile>,
    pub(super) last_lens_telemetry: LensTelemetry,
    pub(super) post_time_sec: f32,
}

pub(super) struct FrameStaging {
    // Dynamic per-frame arenas (auto-grow as needed)
    pub(super) dyn_vertex_buf: wgpu::Buffer,
    pub(super) dyn_vertex_cap: usize,
    pub(super) dyn_index_buf: wgpu::Buffer,
    pub(super) dyn_index_cap: usize,
    pub(super) dyn_uniform_buf: wgpu::Buffer,
    pub(super) dyn_uniform_cap: usize,
    pub(super) scene_pass_bg: wgpu::BindGroup,
    pub(super) light_pass_bg: wgpu::BindGroup,
    pub(super) draw_uniform_bg: wgpu::BindGroup,
    pub(super) shadow_pass_bg: wgpu::BindGroup,
    pub(super) ui_uniform_bg: wgpu::BindGroup,

    // CPU staging for the current frame
    pub(super) cpu_vertices: Vec<GpuVertex>,
    pub(super) cpu_indices: Vec<u32>,
    pub(super) cpu_uniforms: Vec<u8>,
    pub(super) last_pass_uniform: Option<(PassUniforms, u32)>,
    pub(super) last_draw_uniform: Option<(DrawUniforms, u32)>,
    pub(super) passes: Vec<RecordedPass>,
    pub(super) main_color_initialized: bool,
    pub(super) belt: wgpu::util::StagingBelt,
}

pub(super) struct ActivePassState {
    pub(super) active_target: TargetKind,
    pub(super) active_camera_mvp: Option<glam::Mat4>,
    pub(super) active_camera_unjittered_mvp: Option<glam::Mat4>,
    pub(super) active_prev_camera_mvp: Option<glam::Mat4>,
    pub(super) active_camera_eye: Vec3,
    pub(super) active_camera_fovy: f32,
    pub(super) active_camera_z_near: f32,
    pub(super) active_camera_z_far: f32,
    pub(super) active_taa_eligible: bool,
    pub(super) active_jitter_uv: [f32; 2],
    pub(super) active_viewport: Option<[f32; 4]>,
    pub(super) active_scissor: Option<[u32; 4]>,
    pub(super) ui_scissor_stack: Vec<[u32; 4]>,
    pub(super) active_material: Option<Material>,
    pub(super) active_lighting: LightingParams,
    pub(super) active_lens_params: LensFrameParams,
    pub(super) active_shadow_pass: Option<(usize, u32)>,
    pub(super) active_profile_scope: SceneGpuScope,
    pub(super) active_rt_headlights_allowed: bool,
}

pub(super) struct RtResources {
    pub(super) rt_supported: bool,
    pub(super) rt_reflections_enabled: bool,
    pub(super) env_rt_override: Option<bool>,
    pub(super) rt_scene: Option<GpuRtScene>,
    pub(super) next_rt_scene_id: u64,
}

pub(crate) struct GpuState {
    adapter: wgpu::Adapter,
    device: wgpu::Device,
    queue: wgpu::Queue,
    surface: SwapchainState,
    hdr: HdrState,
    layouts: BindGroupLayouts,
    samplers: SamplerSet,
    shadows: ShadowResources,
    sky: SkyResources,
    pipelines: PipelineCache,
    ui: UiResources,
    post: PostProcessResources,
    render_targets: Vec<Option<GpuRenderTarget>>,
    staging: FrameStaging,
    active: ActivePassState,
    rt: RtResources,

    // Opt-in GPU profiler (CMR2_PROFILE=1, non-demo only)
    profiler: Option<GpuProfiler>,

    // CPU-simulated sponsor banners (dynamic vertex upload)
    cloth: Option<BannerBuffers>,

    // GPU granular solid particle engine (Phase 2 compute + indirect draw)
    particles: Option<gpu_particles::GpuParticleSystem>,
    particle_quality: ParticleQuality,
}

struct BannerBuffers {
    vertex_buf: wgpu::Buffer,
    index_buf: wgpu::Buffer,
    pending_offset: Option<u32>,
    pending_verts: Vec<GpuVertex>,
}


impl GpuState {
    pub fn rt_supported(&self) -> bool {
        self.rt.rt_supported
    }

    pub fn rt_active(&self) -> bool {
        self.rt_reflections_active() && self.rt.rt_scene.is_some()
    }

    pub fn rt_reflections_active(&self) -> bool {
        if !self.rt.rt_supported {
            return false;
        }
        self.rt.env_rt_override.unwrap_or(self.rt.rt_reflections_enabled)
    }

    pub fn set_rt_reflections_enabled(&mut self, enabled: bool) {
        self.rt.rt_reflections_enabled = enabled;
    }

    pub fn rt_reflections_enabled(&self) -> bool {
        self.rt.env_rt_override.unwrap_or(self.rt.rt_reflections_enabled)
    }

    pub fn taa_active(&self) -> bool {
        self.post.env_taa_override.unwrap_or(self.post.taa_enabled)
    }

    pub fn taa_enabled(&self) -> bool {
        self.post.taa_enabled
    }

    pub fn set_taa_enabled(&mut self, enabled: bool) {
        if enabled != self.post.taa_enabled {
            self.post.taa_enabled = enabled;
            self.post.taa_history_valid = false;
        }
    }

    pub fn lens_effects_active(&self) -> bool {
        if let Some(ov) = self.post.review_lens_override.or(self.post.env_lens_override) {
            return ov;
        }
        self.post.lens_effects_enabled && self.post.lens_tuning.enabled
    }

    pub fn lens_effects_enabled(&self) -> bool {
        self.post.lens_effects_enabled
    }

    pub fn set_lens_effects_enabled(&mut self, enabled: bool) {
        self.post.lens_effects_enabled = enabled;
    }

    #[cfg(not(feature = "demo"))]
    pub fn set_lens_effects_review_override(&mut self, override_val: Option<bool>) {
        self.post.review_lens_override = override_val;
    }

    pub fn lens_tuning_config(&self) -> LensTuningConfig {
        self.post.lens_tuning
    }

    pub fn set_lens_tuning_config(&mut self, config: LensTuningConfig) {
        self.post.lens_tuning = config;
    }

    pub fn last_lens_telemetry(&self) -> LensTelemetry {
        let mut t = self.post.last_lens_telemetry;
        if let Some(stats) = self.last_profile_stats() {
            t.post_process_ms = stats.post_process_ms;
        }
        t
    }

    pub fn set_lens_params(&mut self, params: LensFrameParams) {
        self.active.active_lens_params = params;
        if let Some(last) = self.staging.passes.last_mut()
            && last.target == TargetKind::Main
            && matches!(last.kind, PassKind::Scene3D { .. })
        {
            last.lens_params = params;
        }
    }

    pub fn init_cloth_buffers(&mut self, verts: &[GpuVertex], indices: &[u32]) {
        use wgpu::util::DeviceExt;
        if verts.is_empty() || indices.is_empty() {
            self.cloth = None;
            return;
        }
        let vertex_buf = self.device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("banner-vb"),
            contents: bytemuck::cast_slice(verts),
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
        });
        let index_buf = self.device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("banner-ib"),
            contents: bytemuck::cast_slice(indices),
            usage: wgpu::BufferUsages::INDEX,
        });
        self.cloth = Some(BannerBuffers {
            vertex_buf,
            index_buf,
            pending_offset: None,
            pending_verts: Vec::new(),
        });
    }

    pub fn update_cloth_vertices(&mut self, vert_offset: u32, verts: &[GpuVertex]) {
        let Some(cloth) = &mut self.cloth else {
            return;
        };
        if verts.is_empty() {
            return;
        }
        match cloth.pending_offset {
            None => {
                cloth.pending_offset = Some(vert_offset);
                cloth.pending_verts.clear();
                cloth.pending_verts.extend_from_slice(verts);
            }
            Some(prev_off)
                if vert_offset >= prev_off
                    && (vert_offset - prev_off) as usize + verts.len()
                        <= cloth.pending_verts.len() =>
            {
                let rel = (vert_offset - prev_off) as usize;
                cloth.pending_verts[rel..rel + verts.len()].copy_from_slice(verts);
            }
            Some(prev_off) => {
                // Rare disjoint write before flush: push previous range first.
                let byte_offset = u64::from(prev_off) * std::mem::size_of::<GpuVertex>() as u64;
                self.queue.write_buffer(
                    &cloth.vertex_buf,
                    byte_offset,
                    bytemuck::cast_slice(&cloth.pending_verts),
                );
                cloth.pending_offset = Some(vert_offset);
                cloth.pending_verts.clear();
                cloth.pending_verts.extend_from_slice(verts);
            }
        }
    }

    pub fn clear_cloth_buffers(&mut self) {
        self.cloth = None;
    }

    pub fn particle_quality(&self) -> ParticleQuality {
        self.particle_quality
    }

    pub fn set_particle_quality(&mut self, quality: ParticleQuality) {
        self.particle_quality = quality;
        if let Some(sys) = &mut self.particles {
            sys.set_quality(&self.device, &self.queue, quality);
        }
    }

    pub fn submit_gpu_particles_frame(&mut self, frame: GpuParticleFrame) {
        self.ensure_3d_ready();
        if let Some(sys) = &mut self.particles {
            sys.queue_frame(frame);
        }
    }

    pub fn reset_gpu_particles(&mut self) {
        if let Some(sys) = &mut self.particles {
            sys.queue_reset();
        }
    }

}
