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

pub use profiler::GpuProfileStats;
use profiler::GpuProfiler;

pub(crate) use color::srgb_to_linear_f32;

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
pub(super) const ALPHA_FLAG_OPAQUE: u32 = 0;
pub(super) const ALPHA_FLAG_CUTOUT: u32 = 1 << 0;
pub(super) const ALPHA_FLAG_GLASS_BLEND: u32 = 1 << 1;
pub(super) const ALPHA_FLAG_ADDITIVE: u32 = 1 << 2;
pub(super) const ALPHA_FLAG_BROKEN_GLASS: u32 = 1 << 3;

pub(super) fn alpha_mode_to_flags(alpha_mode: f32) -> u32 {
    if alpha_mode > 3.5 {
        ALPHA_FLAG_BROKEN_GLASS
    } else if alpha_mode > 2.5 {
        ALPHA_FLAG_ADDITIVE
    } else if alpha_mode > 1.5 {
        ALPHA_FLAG_GLASS_BLEND
    } else if alpha_mode > 0.5 {
        ALPHA_FLAG_CUTOUT
    } else {
        ALPHA_FLAG_OPAQUE
    }
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct PassUniforms {
    view_proj: [[f32; 4]; 4],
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
struct DrawUniforms {
    model: [[f32; 4]; 4],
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
enum TargetKind {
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
    },
}

struct RecordedPass {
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

struct OutputTarget {
    width: u32,
    height: u32,
    output_color: wgpu::Texture,
    output_color_view: wgpu::TextureView,
    output_blit_bg: wgpu::BindGroup,
}

struct Offscreen3dTargets {
    msaa_hdr_view: Option<wgpu::TextureView>,
    #[allow(dead_code)]
    resolved_hdr: wgpu::Texture,
    resolved_hdr_view: wgpu::TextureView,
    depth_view: wgpu::TextureView,
    depth_resolve_bg: wgpu::BindGroup,
    _resolved_depth: wgpu::Texture,
    resolved_depth_view: wgpu::TextureView,
    _exposure_tex: [wgpu::Texture; 2],
    exposure_views: [wgpu::TextureView; 2],
    eye_adapt_bgs: [wgpu::BindGroup; 2],
    adapt_mips: Vec<AdaptMip>,
    bloom_mips: Vec<BloomMip>,
    _lens_flare_tex: wgpu::Texture,
    lens_flare_view: wgpu::TextureView,
    lens_flare_bg: wgpu::BindGroup,
    _post_hdr_tex: wgpu::Texture,
    post_hdr_view: wgpu::TextureView,
    scene_post_bg: wgpu::BindGroup,
    hdr_tonemap_bgs: [wgpu::BindGroup; 2],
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

pub(crate) struct GpuState {
    adapter: wgpu::Adapter,
    device: wgpu::Device,
    queue: wgpu::Queue,
    surface: wgpu::Surface<'static>,
    surface_config: wgpu::SurfaceConfiguration,
    sdr_swapchain_format: wgpu::TextureFormat,
    hdr_msaa_samples: u32,
    uniform_stride: u32,

    hdr_supported: bool,
    display_hdr_enabled: bool,
    detected_peak_nits: f32,
    detected_sdr_white_nits: f32,
    display_hdr_config: HdrConfig,
    output_hdr_active: bool,
    output_format: wgpu::TextureFormat,
    effective_peak_nits: f32,
    effective_scene_paper_white_nits: f32,
    effective_ui_paper_white_nits: f32,
    scene_paper_white_scale: f32,
    ui_paper_white_scale: f32,
    peak_ratio: f32,
    tonemap_uniform_buf: wgpu::Buffer,
    depth_resolve_uniform_buf: wgpu::Buffer,
    eye_adapt_uniform_buf: wgpu::Buffer,
    lens_uniform_buf: wgpu::Buffer,
    scene_post_uniform_buf: wgpu::Buffer,

    texture_layout: wgpu::BindGroupLayout,
    scene_pass_layout: wgpu::BindGroupLayout,
    light_pass_layout: wgpu::BindGroupLayout,
    draw_uniform_layout: wgpu::BindGroupLayout,
    shadow_pass_layout: wgpu::BindGroupLayout,
    ui_uniform_layout: wgpu::BindGroupLayout,
    depth_resolve_layout: wgpu::BindGroupLayout,
    eye_adapt_layout: wgpu::BindGroupLayout,
    bloom_layout: wgpu::BindGroupLayout,
    lens_flare_layout: wgpu::BindGroupLayout,
    scene_post_layout: wgpu::BindGroupLayout,
    tonemap_layout: wgpu::BindGroupLayout,
    blit_layout: wgpu::BindGroupLayout,

    sampler_linear_clamp: wgpu::Sampler,
    sampler_nearest_clamp: wgpu::Sampler,
    sampler_linear_repeat: wgpu::Sampler,
    sampler_mip_af16_clamp: wgpu::Sampler,
    sampler_mip_af16_repeat: wgpu::Sampler,
    sampler_shadow: wgpu::Sampler,
    sampler_sky_lut: wgpu::Sampler,

    #[allow(dead_code)]
    shadow_texture: wgpu::Texture,
    shadow_array_view: wgpu::TextureView,
    shadow_layer_views: [wgpu::TextureView; SHADOW_CASCADES as usize],

    #[allow(dead_code)]
    sky_lut_texture: wgpu::Texture,
    sky_lut_view: wgpu::TextureView,
    trans_lut_texture: wgpu::Texture,
    ms_lut_texture: wgpu::Texture,
    sky_lut_uniform_buf: wgpu::Buffer,
    sky_lut_gen_bg: wgpu::BindGroup,
    sky_lut_dirty: bool,
    celestial_uniform_buf: wgpu::Buffer,

    gpu_3d: Option<Deferred3dGpu>,
    gpu_3d_rx: Option<std::sync::mpsc::Receiver<Deferred3dGpu>>,

    pipeline_ui2d_sdr: wgpu::RenderPipeline,
    pipeline_ui2d_hdr: wgpu::RenderPipeline,
    pipeline_blit_sdr: wgpu::RenderPipeline,
    pipeline_blit_hdr: wgpu::RenderPipeline,

    white_texture: Arc<GpuTexture>,
    pub debug_font: DebugFontAtlas,
    debug_font_texture: Arc<GpuTexture>,

    output_target: OutputTarget,
    targets_3d: Option<Offscreen3dTargets>,
    render_targets: Vec<Option<GpuRenderTarget>>,

    // Dynamic per-frame arenas (auto-grow as needed)
    dyn_vertex_buf: wgpu::Buffer,
    dyn_vertex_cap: usize,
    dyn_index_buf: wgpu::Buffer,
    dyn_index_cap: usize,
    dyn_uniform_buf: wgpu::Buffer,
    dyn_uniform_cap: usize,
    scene_pass_bg: wgpu::BindGroup,
    light_pass_bg: wgpu::BindGroup,
    draw_uniform_bg: wgpu::BindGroup,
    shadow_pass_bg: wgpu::BindGroup,
    ui_uniform_bg: wgpu::BindGroup,

    // CPU staging for the current frame
    cpu_vertices: Vec<GpuVertex>,
    cpu_indices: Vec<u32>,
    cpu_uniforms: Vec<u8>,
    last_pass_uniform: Option<(PassUniforms, u32)>,
    last_draw_uniform: Option<(DrawUniforms, u32)>,
    passes: Vec<RecordedPass>,
    main_color_initialized: bool,

    // Active state while recording
    active_target: TargetKind,
    active_camera_mvp: Option<glam::Mat4>,
    active_camera_eye: Vec3,
    active_camera_fovy: f32,
    active_camera_z_near: f32,
    active_camera_z_far: f32,
    active_viewport: Option<[f32; 4]>,
    active_scissor: Option<[u32; 4]>,
    active_material: Option<Material>,
    active_lighting: LightingParams,
    active_lens_params: LensFrameParams,
    active_shadow_pass: Option<(usize, u32)>,

    // Optical & cinema post-processing (Parts 1 & 2 + live tuning)
    lens_effects_enabled: bool,
    env_lens_override: Option<bool>,
    review_lens_override: Option<bool>,
    lens_tuning: LensTuningConfig,
    exposure_ping: usize,
    exposure_needs_reset: bool,
    prev_camera_vp: Option<glam::Mat4>,
    prev_camera_profile: Option<LensCameraProfile>,
    last_lens_telemetry: LensTelemetry,
    post_time_sec: f32,

    // Hardware ray tracing (Phase 4 — Reflections)
    rt_supported: bool,
    rt_reflections_enabled: bool,
    env_rt_override: Option<bool>,
    rt_scene: Option<GpuRtScene>,
    next_rt_scene_id: u64,

    // Opt-in GPU profiler (CMR2_PROFILE=1, non-demo only)
    profiler: Option<GpuProfiler>,

    // CPU-simulated sponsor banners (dynamic vertex upload)
    cloth: Option<BannerBuffers>,
}

struct BannerBuffers {
    vertex_buf: wgpu::Buffer,
    index_buf: wgpu::Buffer,
}


impl GpuState {
    pub fn rt_supported(&self) -> bool {
        self.rt_supported
    }

    pub fn rt_active(&self) -> bool {
        self.rt_reflections_active() && self.rt_scene.is_some()
    }

    pub fn rt_reflections_active(&self) -> bool {
        if !self.rt_supported {
            return false;
        }
        self.env_rt_override.unwrap_or(self.rt_reflections_enabled)
    }

    pub fn set_rt_reflections_enabled(&mut self, enabled: bool) {
        self.rt_reflections_enabled = enabled;
    }

    pub fn lens_effects_active(&self) -> bool {
        if let Some(ov) = self.review_lens_override.or(self.env_lens_override) {
            return ov;
        }
        self.lens_effects_enabled && self.lens_tuning.enabled
    }

    pub fn set_lens_effects_enabled(&mut self, enabled: bool) {
        self.lens_effects_enabled = enabled;
    }

    #[cfg(not(feature = "demo"))]
    pub fn set_lens_effects_review_override(&mut self, override_val: Option<bool>) {
        self.review_lens_override = override_val;
    }

    pub fn lens_tuning_config(&self) -> LensTuningConfig {
        self.lens_tuning
    }

    pub fn set_lens_tuning_config(&mut self, config: LensTuningConfig) {
        self.lens_tuning = config;
    }

    pub fn last_lens_telemetry(&self) -> LensTelemetry {
        let mut t = self.last_lens_telemetry;
        if let Some(stats) = self.last_profile_stats() {
            t.post_process_ms = stats.post_process_ms;
        }
        t
    }

    pub fn set_lens_params(&mut self, params: LensFrameParams) {
        self.active_lens_params = params;
        if let Some(last) = self.passes.last_mut()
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
        });
    }

    pub fn update_cloth_vertices(&mut self, vert_offset: u32, verts: &[GpuVertex]) {
        if let Some(cloth) = &self.cloth
            && !verts.is_empty()
        {
            let byte_offset = u64::from(vert_offset) * std::mem::size_of::<GpuVertex>() as u64;
            self.queue
                .write_buffer(&cloth.vertex_buf, byte_offset, bytemuck::cast_slice(verts));
        }
    }

    pub fn clear_cloth_buffers(&mut self) {
        self.cloth = None;
    }

}
