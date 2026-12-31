mod app;
pub mod color_space;
mod debug_font;
mod gpu;
mod input;
mod lens_types;
pub mod lens_ui;
mod material;
pub mod perf_ui;
pub mod rand;
pub mod rt;
mod types;

use std::cell::RefCell;
use std::future::Future;
use std::pin::Pin;
use std::sync::Arc;
use std::task::{Context, Poll};

use winit::dpi::LogicalSize;
use winit::window::{Fullscreen, Window};

pub use crate::color_u8;
pub use gpu::{
    GpuObstaclePrimitive, GpuParticleDrawMode, GpuParticleFrame, GpuProfileStats, GpuSpawnEmitter,
    GpuWakeNode, HEIGHT_RING_DIM, HEIGHT_RING_SPAN_M, HeightRingRect, MAX_GPU_OBSTACLES,
    MAX_GPU_WAKE_NODES, PARTICLE_KIND_GLASS_SHARD, PARTICLE_KIND_GRASS_LEAF, PARTICLE_KIND_GRAVEL,
    PARTICLE_KIND_MUD_CLUMP, PARTICLE_KIND_MUD_WATER_DROP, PARTICLE_KIND_PAINT_CHIP,
    PARTICLE_KIND_SNOW_CHUNK, PARTICLE_KIND_SNOW_POWDER, PARTICLE_KIND_SOIL, PARTICLE_KIND_SPARK,
    PARTICLE_KIND_WATER_DROP, PARTICLE_SIM_FLAG_ALLOW_LENS_SPLASH, ParticleQuality,
    ParticleSimUniforms, ProfileConsumer, SceneGpuScope, pack_particle_meta,
};
pub(crate) use gpu::GpuVertex;
pub use input::{KeyCode, MouseButton};
pub use lens_types::*;
pub use material::{AlphaMode, DrawFlags, Material};
pub use rt::{RtSceneBuilder, RtSceneHandle};
pub use types::*;

use gpu::GpuState;
use input::InputState;

pub(crate) struct GfxState {
    pub window: Arc<Window>,
    pub gpu: GpuState,
    pub input: InputState,
    pub phys_width: u32,
    pub phys_height: u32,
    pub scale_factor: f32,
    pub time: f64,
    pub frame_time: f32,
    pub prevent_quit: bool,
    pub quit_requested: bool,
    pub profiler_mirrors_enabled: bool,
}

impl GfxState {
    pub fn new(
        window: Arc<Window>,
        gpu: GpuState,
        phys_width: u32,
        phys_height: u32,
        scale_factor: f32,
    ) -> Self {
        Self {
            window,
            gpu,
            input: InputState::default(),
            phys_width,
            phys_height,
            scale_factor: scale_factor.max(0.01),
            time: 0.0,
            frame_time: 1.0 / 60.0,
            prevent_quit: false,
            quit_requested: false,
            profiler_mirrors_enabled: true,
        }
    }

    pub fn logical_width(&self) -> f32 {
        (self.phys_width.max(1) as f32) / self.scale_factor
    }

    pub fn logical_height(&self) -> f32 {
        (self.phys_height.max(1) as f32) / self.scale_factor
    }

    pub fn on_resized(&mut self, width: u32, height: u32) {
        self.phys_width = width;
        self.phys_height = height;
        if width > 0 && height > 0 {
            self.gpu.resize(width, height);
        }
    }
}

thread_local! {
    static GFX: RefCell<Option<GfxState>> = const { RefCell::new(None) };
}

pub(crate) fn init_state(state: GfxState) {
    GFX.with(|cell| {
        *cell.borrow_mut() = Some(state);
    });
}

pub(crate) fn clear_state() {
    GFX.with(|cell| {
        *cell.borrow_mut() = None;
    });
}

pub(crate) fn with_state<R>(f: impl FnOnce(&GfxState) -> R) -> R {
    GFX.with(|cell| {
        let borrow = cell.borrow();
        let state = borrow.as_ref().expect("Contexte graphique non initialisé");
        f(state)
    })
}

pub(crate) fn with_state_mut<R>(f: impl FnOnce(&mut GfxState) -> R) -> R {
    GFX.with(|cell| {
        let mut borrow = cell.borrow_mut();
        let state = borrow.as_mut().expect("Contexte graphique non initialisé");
        f(state)
    })
}

pub fn run_window(conf: Conf, task: Pin<Box<dyn Future<Output = ()>>>) -> crate::Result<()> {
    app::App::run(conf, task)
}

pub struct NextFrameFuture {
    yielded: bool,
}

impl Future for NextFrameFuture {
    type Output = ();

    fn poll(mut self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<()> {
        if self.yielded {
            Poll::Ready(())
        } else {
            self.yielded = true;
            Poll::Pending
        }
    }
}

pub fn next_frame() -> NextFrameFuture {
    NextFrameFuture { yielded: false }
}

pub fn prevent_quit() {
    with_state_mut(|s| s.prevent_quit = true);
}

pub fn is_quit_requested() -> bool {
    with_state(|s| s.quit_requested)
}

pub fn get_time() -> f64 {
    with_state(|s| s.time)
}

pub fn get_frame_time() -> f32 {
    with_state(|s| s.frame_time)
}

pub fn screen_width() -> f32 {
    GFX.with(|cell| {
        cell.borrow()
            .as_ref()
            .map_or(1280.0, GfxState::logical_width)
    })
}

pub fn screen_height() -> f32 {
    GFX.with(|cell| {
        cell.borrow()
            .as_ref()
            .map_or(720.0, GfxState::logical_height)
    })
}

pub fn screen_dpi_scale() -> f32 {
    GFX.with(|cell| cell.borrow().as_ref().map_or(1.0, |s| s.scale_factor))
}

pub fn screen_phys_size() -> (f32, f32) {
    GFX.with(|cell| {
        cell.borrow()
            .as_ref()
            .map_or((1280.0, 720.0), |s| (s.phys_width.max(1) as f32, s.phys_height.max(1) as f32))
    })
}

pub fn request_new_screen_size(width: f32, height: f32) {
    let window = with_state(|s| s.window.clone());
    let target = LogicalSize::new(width.max(1.0) as f64, height.max(1.0) as f64);
    if let Some(phys) = window.request_inner_size(target)
        && phys.width > 0
        && phys.height > 0
    {
        with_state_mut(|s| s.on_resized(phys.width, phys.height));
    }
}

pub fn set_fullscreen(fullscreen: bool) {
    let window = with_state(|s| s.window.clone());
    window.set_fullscreen(if fullscreen {
        Some(Fullscreen::Borderless(None))
    } else {
        None
    });
}

pub fn is_key_down(key: KeyCode) -> bool {
    with_state(|s| s.input.keys_down.contains(&key))
}

pub fn is_key_pressed(key: KeyCode) -> bool {
    with_state(|s| s.input.keys_pressed.contains(&key))
}

pub fn get_last_key_pressed() -> Option<KeyCode> {
    with_state(|s| s.input.last_key_pressed)
}

pub fn get_char_pressed() -> Option<char> {
    with_state_mut(|s| s.input.chars_pressed.pop_front())
}

pub fn is_mouse_button_down(button: MouseButton) -> bool {
    with_state(|s| s.input.mouse_down.contains(&button))
}

pub fn is_mouse_button_pressed(button: MouseButton) -> bool {
    with_state(|s| s.input.mouse_pressed.contains(&button))
}

pub fn mouse_position() -> (f32, f32) {
    with_state(|s| s.input.mouse_pos)
}

pub fn mouse_wheel() -> (f32, f32) {
    with_state(|s| s.input.mouse_wheel)
}

pub(crate) fn create_texture_rgba8(
    width: u16,
    height: u16,
    bytes: &[u8],
    repeat: bool,
    allow_mipmaps: bool,
    srgb: bool,
) -> Texture2D {
    with_state(|s| {
        s.gpu
            .create_texture_rgba8(width, height, bytes, repeat, allow_mipmaps, srgb)
    })
}

pub(crate) fn set_texture_filter(tex: &Texture2D, filter: FilterMode) {
    with_state(|s| s.gpu.set_texture_filter(tex, filter));
}

pub(crate) fn update_texture_bytes(tex: &Texture2D, width: u32, height: u32, bytes: &[u8]) {
    with_state(|s| s.gpu.update_texture_bytes(tex, width, height, bytes));
}

pub(crate) fn create_static_mesh(
    vertices: &[Vertex],
    indices: &[u32],
    texture: Option<Texture2D>,
) -> StaticMesh {
    with_state(|s| s.gpu.create_static_mesh(vertices, indices, texture))
}

pub fn render_target_ex(width: u32, height: u32, params: RenderTargetParams) -> RenderTarget {
    with_state_mut(|s| s.gpu.create_render_target(width, height, params))
}

pub(crate) fn destroy_render_target(id: usize) {
    GFX.with(|cell| {
        if let Ok(mut borrow) = cell.try_borrow_mut()
            && let Some(s) = borrow.as_mut()
        {
            s.gpu.destroy_render_target(id);
        }
    });
}

pub fn clear_background(color: Color) {
    with_state_mut(|s| s.gpu.clear_background(color));
}

pub fn set_camera(camera: &Camera3D) {
    let mvp = camera.matrix();
    with_state_mut(|s| s.gpu.set_camera(camera, mvp));
}

pub fn set_default_camera() {
    with_state_mut(|s| s.gpu.set_default_camera());
}

pub fn gl_use_material(material: &Material) {
    with_state_mut(|s| s.gpu.use_material(Some(material.clone())));
}

pub fn gl_use_default_material() {
    with_state_mut(|s| s.gpu.use_material(None));
}

pub fn set_lighting(params: LightingParams) {
    with_state_mut(|s| s.gpu.set_lighting(params));
}

pub fn upload_atmosphere_luts(trans_rgba16f: &[u8], ms_rgba16f: &[u8]) {
    with_state_mut(|s| s.gpu.upload_atmosphere_luts(trans_rgba16f, ms_rgba16f));
}

pub fn update_sky_lut_gpu(uniforms: SkyLutUniforms) {
    with_state_mut(|s| s.gpu.update_sky_lut_gpu(uniforms));
}

pub fn set_celestial_uniforms(uniforms: SkyCelestialUniforms) {
    with_state_mut(|s| s.gpu.set_celestial_uniforms(uniforms));
}

pub fn begin_shadow_pass(
    cascade: usize,
    light_vp: Mat4,
    billboard_right: Vec3,
    billboard_forward: Vec3,
) {
    with_state_mut(|s| {
        s.gpu
            .begin_shadow_pass(cascade, light_vp, billboard_right, billboard_forward)
    });
}

pub fn end_shadow_pass() {
    with_state_mut(|s| s.gpu.end_shadow_pass());
}

pub const SHADOW_MAP_SIZE: u32 = gpu::SHADOW_MAP_SIZE;

pub fn draw_mesh(mesh: &Mesh) {
    with_state_mut(|s| s.gpu.draw_mesh_with_model(mesh, Mat4::IDENTITY));
}

pub fn draw_mesh_with_model(mesh: &Mesh, model: Mat4) {
    with_state_mut(|s| s.gpu.draw_mesh_with_model(mesh, model));
}

pub fn draw_mesh_with_prev_model(mesh: &Mesh, model: Mat4, prev_model: Mat4) {
    with_state_mut(|s| s.gpu.draw_mesh_with_prev_model(mesh, model, prev_model));
}

pub fn draw_mesh_indexed_with_model(mesh: &Mesh, indices: &[u16], model: Mat4) {
    with_state_mut(|s| s.gpu.draw_mesh_indexed_with_model(mesh, indices, model));
}

pub fn draw_mesh_indexed_with_prev_model(
    mesh: &Mesh,
    indices: &[u16],
    model: Mat4,
    prev_model: Mat4,
) {
    with_state_mut(|s| {
        s.gpu
            .draw_mesh_indexed_with_prev_model(mesh, indices, model, prev_model)
    });
}

pub fn draw_static_mesh(mesh: &StaticMesh) {
    with_state_mut(|s| s.gpu.draw_static_mesh_with_model(mesh, Mat4::IDENTITY));
}

pub fn draw_static_mesh_with_model(mesh: &StaticMesh, model: Mat4) {
    with_state_mut(|s| s.gpu.draw_static_mesh_with_model(mesh, model));
}

pub fn draw_static_mesh_with_prev_model(mesh: &StaticMesh, model: Mat4, prev_model: Mat4) {
    with_state_mut(|s| s.gpu.draw_static_mesh_with_prev_model(mesh, model, prev_model));
}

pub(crate) fn init_cloth_buffers(verts: &[GpuVertex], indices: &[u32]) {
    with_state_mut(|s| s.gpu.init_cloth_buffers(verts, indices));
}

pub(crate) fn update_cloth_vertices(vert_offset: u32, verts: &[GpuVertex]) {
    with_state_mut(|s| s.gpu.update_cloth_vertices(vert_offset, verts));
}

pub(crate) fn clear_cloth_buffers() {
    with_state_mut(|s| s.gpu.clear_cloth_buffers());
}

pub(crate) fn draw_cloth_banner(index_start: u32, index_count: u32, texture: &Texture2D) {
    with_state_mut(|s| s.gpu.draw_cloth_banner(index_start, index_count, texture));
}

pub fn draw_plane(center: Vec3, size: Vec2, texture: Option<&Texture2D>, color: Color) {
    with_state_mut(|s| s.gpu.draw_plane(center, size, texture, color));
}

pub fn draw_rectangle(x: f32, y: f32, w: f32, h: f32, color: Color) {
    with_state_mut(|s| {
        let (sw, sh) = (s.logical_width(), s.logical_height());
        s.gpu.draw_rectangle(sw, sh, x, y, w, h, color);
    });
}

pub fn draw_rectangle_lines(x: f32, y: f32, w: f32, h: f32, thickness: f32, color: Color) {
    with_state_mut(|s| {
        let (sw, sh) = (s.logical_width(), s.logical_height());
        s.gpu
            .draw_rectangle_lines(sw, sh, x, y, w, h, thickness, color);
    });
}

pub fn draw_line(x1: f32, y1: f32, x2: f32, y2: f32, thickness: f32, color: Color) {
    with_state_mut(|s| {
        let (sw, sh) = (s.logical_width(), s.logical_height());
        s.gpu.draw_line(sw, sh, x1, y1, x2, y2, thickness, color);
    });
}

pub fn draw_circle(x: f32, y: f32, r: f32, color: Color) {
    with_state_mut(|s| {
        let (sw, sh) = (s.logical_width(), s.logical_height());
        s.gpu.draw_circle(sw, sh, x, y, r, color);
    });
}

pub fn push_2d_scissor(x: f32, y: f32, w: f32, h: f32) {
    with_state_mut(|s| {
        let dpi = s.scale_factor;
        s.gpu.push_2d_scissor(dpi, x, y, w, h);
    });
}

pub fn pop_2d_scissor() {
    with_state_mut(|s| {
        s.gpu.pop_2d_scissor();
    });
}

pub fn draw_rounded_rect(x: f32, y: f32, w: f32, h: f32, radius: f32, color: Color) {
    with_state_mut(|s| {
        let (sw, sh) = (s.logical_width(), s.logical_height());
        s.gpu.draw_rounded_rect(sw, sh, x, y, w, h, radius, color);
    });
}

#[allow(clippy::too_many_arguments)]
pub fn draw_rounded_rect_gradient(
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    radius: f32,
    c_tl: Color,
    c_tr: Color,
    c_br: Color,
    c_bl: Color,
) {
    with_state_mut(|s| {
        let (sw, sh) = (s.logical_width(), s.logical_height());
        s.gpu
            .draw_rounded_rect_gradient(sw, sh, x, y, w, h, radius, c_tl, c_tr, c_br, c_bl);
    });
}

pub fn draw_rounded_rect_lines(
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    radius: f32,
    thickness: f32,
    color: Color,
) {
    with_state_mut(|s| {
        let (sw, sh) = (s.logical_width(), s.logical_height());
        s.gpu
            .draw_rounded_rect_lines(sw, sh, x, y, w, h, radius, thickness, color);
    });
}

pub fn draw_rounded_shadow(
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    radius: f32,
    blur: f32,
    color: Color,
) {
    with_state_mut(|s| {
        let (sw, sh) = (s.logical_width(), s.logical_height());
        s.gpu
            .draw_rounded_shadow(sw, sh, x, y, w, h, radius, blur, color);
    });
}

#[allow(clippy::too_many_arguments)]
pub fn draw_carbon_panel(
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    radius: f32,
    top_color: Color,
    bottom_color: Color,
    weave_strength: f32,
) {
    with_state_mut(|s| {
        let (sw, sh) = (s.logical_width(), s.logical_height());
        s.gpu.draw_carbon_panel(
            sw,
            sh,
            x,
            y,
            w,
            h,
            radius,
            top_color,
            bottom_color,
            weave_strength,
        );
    });
}

#[allow(clippy::too_many_arguments)]
pub fn draw_quad_gradient(
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    c_tl: Color,
    c_tr: Color,
    c_br: Color,
    c_bl: Color,
) {
    with_state_mut(|s| {
        let (sw, sh) = (s.logical_width(), s.logical_height());
        s.gpu
            .draw_quad_gradient(sw, sh, x, y, w, h, c_tl, c_tr, c_br, c_bl);
    });
}

pub fn draw_aa_polyline(points: &[Vec2], thickness: f32, color: Color) {
    with_state_mut(|s| {
        let (sw, sh) = (s.logical_width(), s.logical_height());
        s.gpu.draw_aa_polyline(sw, sh, points, thickness, color);
    });
}

pub fn draw_curve_area(
    points: &[Vec2],
    baseline_y: f32,
    top_color: Color,
    bottom_color: Color,
) {
    with_state_mut(|s| {
        let (sw, sh) = (s.logical_width(), s.logical_height());
        s.gpu
            .draw_curve_area(sw, sh, points, baseline_y, top_color, bottom_color);
    });
}

pub fn draw_filled_polygon(points: &[Vec2], color: Color) {
    with_state_mut(|s| {
        let (sw, sh) = (s.logical_width(), s.logical_height());
        s.gpu.draw_filled_polygon(sw, sh, points, color);
    });
}

#[allow(clippy::too_many_arguments)]
pub fn draw_ring_arc(
    cx: f32,
    cy: f32,
    r_inner: f32,
    r_outer: f32,
    start_rad: f32,
    end_rad: f32,
    color: Color,
) {
    with_state_mut(|s| {
        let (sw, sh) = (s.logical_width(), s.logical_height());
        s.gpu
            .draw_ring_arc(sw, sh, cx, cy, r_inner, r_outer, start_rad, end_rad, color);
    });
}

pub fn draw_circle_outline(cx: f32, cy: f32, r: f32, thickness: f32, color: Color) {
    with_state_mut(|s| {
        let (sw, sh) = (s.logical_width(), s.logical_height());
        s.gpu
            .draw_circle_outline(sw, sh, cx, cy, r, thickness, color);
    });
}

pub fn draw_texture_ex(
    texture: &Texture2D,
    x: f32,
    y: f32,
    color: Color,
    params: DrawTextureParams,
) {
    with_state_mut(|s| {
        let (sw, sh) = (s.logical_width(), s.logical_height());
        s.gpu
            .draw_texture_ex(sw, sh, texture, x, y, color, params);
    });
}

pub fn draw_text(text: &str, x: f32, y: f32, font_size: f32, color: Color) {
    with_state_mut(|s| {
        let (sw, sh) = (s.logical_width(), s.logical_height());
        s.gpu.draw_text(sw, sh, text, x, y, font_size, color);
    });
}

pub fn measure_text(text: &str, _font: Option<&()>, font_size: u16, font_scale: f32) -> TextDimensions {
    debug_font::measure_debug_text(text, f32::from(font_size) * font_scale)
}

pub fn get_screen_data() -> Image {
    with_state_mut(|s| s.gpu.readback_screen())
}

pub fn set_hdr_config(config: HdrConfig) {
    with_state_mut(|s| s.gpu.set_hdr_config(config));
}

pub fn rt_supported() -> bool {
    GFX.with(|cell| cell.borrow().as_ref().is_some_and(|s| s.gpu.rt_supported()))
}

pub fn rt_active() -> bool {
    GFX.with(|cell| cell.borrow().as_ref().is_some_and(|s| s.gpu.rt_active()))
}

pub fn rt_supported_or_default() -> bool {
    GFX.with(|cell| cell.borrow().as_ref().map_or(true, |s| s.gpu.rt_supported()))
}

pub fn set_rt_reflections_enabled(enabled: bool) {
    GFX.with(|cell| {
        if let Some(s) = cell.borrow_mut().as_mut() {
            s.gpu.set_rt_reflections_enabled(enabled);
        }
    });
}

pub fn rt_reflections_enabled() -> bool {
    GFX.with(|cell| {
        cell.borrow()
            .as_ref()
            .is_some_and(|s| s.gpu.rt_reflections_enabled())
    })
}

pub fn set_lens_params(params: LensFrameParams) {
    GFX.with(|cell| {
        if let Some(s) = cell.borrow_mut().as_mut() {
            s.gpu.set_lens_params(params);
        }
    });
}

pub fn set_taa_enabled(enabled: bool) {
    GFX.with(|cell| {
        if let Some(s) = cell.borrow_mut().as_mut() {
            s.gpu.set_taa_enabled(enabled);
        }
    });
}

pub fn taa_enabled() -> bool {
    GFX.with(|cell| {
        cell.borrow()
            .as_ref()
            .is_some_and(|s| s.gpu.taa_enabled())
    })
}

pub fn set_lens_effects_enabled(enabled: bool) {
    GFX.with(|cell| {
        if let Some(s) = cell.borrow_mut().as_mut() {
            s.gpu.set_lens_effects_enabled(enabled);
        }
    });
}

pub fn lens_effects_enabled() -> bool {
    GFX.with(|cell| {
        cell.borrow()
            .as_ref()
            .is_some_and(|s| s.gpu.lens_effects_enabled())
    })
}

pub fn lens_effects_active() -> bool {
    GFX.with(|cell| {
        cell.borrow()
            .as_ref()
            .is_some_and(|s| s.gpu.lens_effects_active())
    })
}

pub fn set_rt_headlights_allowed(allowed: bool) {
    GFX.with(|cell| {
        if let Some(s) = cell.borrow_mut().as_mut() {
            s.gpu.set_rt_headlights_allowed(allowed);
        }
    });
}

pub fn profiler_mirrors_enabled() -> bool {
    GFX.with(|cell| {
        cell.borrow()
            .as_ref()
            .map_or(true, |s| s.profiler_mirrors_enabled)
    })
}

pub fn set_profiler_mirrors_enabled(enabled: bool) {
    GFX.with(|cell| {
        if let Some(s) = cell.borrow_mut().as_mut() {
            s.profiler_mirrors_enabled = enabled;
        }
    });
}

#[cfg(not(feature = "demo"))]
pub fn set_lens_effects_review_override(override_val: Option<bool>) {
    GFX.with(|cell| {
        if let Some(s) = cell.borrow_mut().as_mut() {
            s.gpu.set_lens_effects_review_override(override_val);
        }
    });
}

pub fn lens_tuning_config() -> LensTuningConfig {
    GFX.with(|cell| {
        cell.borrow()
            .as_ref()
            .map_or_else(LensTuningConfig::default, |s| s.gpu.lens_tuning_config())
    })
}

pub fn set_lens_tuning_config(config: LensTuningConfig) {
    GFX.with(|cell| {
        if let Some(s) = cell.borrow_mut().as_mut() {
            s.gpu.set_lens_tuning_config(config);
        }
    });
}

pub fn last_lens_telemetry() -> LensTelemetry {
    GFX.with(|cell| {
        cell.borrow()
            .as_ref()
            .map_or_else(LensTelemetry::default, |s| s.gpu.last_lens_telemetry())
    })
}

pub fn set_rt_scene(builder: RtSceneBuilder) -> Option<RtSceneHandle> {
    GFX.with(|cell| {
        cell.borrow_mut()
            .as_mut()
            .and_then(|s| s.gpu.set_rt_scene(builder))
    })
}

pub fn clear_rt_scene(id: u64) {
    GFX.with(|cell| {
        if let Some(s) = cell.borrow_mut().as_mut() {
            s.gpu.clear_rt_scene(id);
        }
    });
}

pub fn set_gpu_timestamp_readback(enabled: bool) {
    set_gpu_profile_consumer(ProfileConsumer::DevHud, enabled);
}

pub fn set_gpu_profile_consumer(consumer: ProfileConsumer, enabled: bool) {
    GFX.with(|cell| {
        if let Some(s) = cell.borrow_mut().as_mut() {
            s.gpu.set_gpu_profile_consumer(consumer, enabled);
        }
    });
}

pub fn set_gpu_profile_scope(scope: SceneGpuScope) {
    GFX.with(|cell| {
        if let Some(s) = cell.borrow_mut().as_mut() {
            s.gpu.set_gpu_profile_scope(scope);
        }
    });
}

pub fn gpu_adapter_info() -> (&'static str, String) {
    GFX.with(|cell| {
        cell.borrow()
            .as_ref()
            .map_or(("GPU", String::new()), |s| s.gpu.gpu_adapter_info())
    })
}

pub fn last_gpu_profile_stats() -> Option<GpuProfileStats> {
    GFX.with(|cell| {
        cell.borrow()
            .as_ref()
            .and_then(|s| s.gpu.last_profile_stats())
    })
}

pub fn particle_quality() -> ParticleQuality {
    GFX.with(|cell| {
        cell.borrow()
            .as_ref()
            .map_or_else(ParticleQuality::default, |s| s.gpu.particle_quality())
    })
}

pub fn set_particle_quality(quality: ParticleQuality) {
    GFX.with(|cell| {
        if let Some(s) = cell.borrow_mut().as_mut() {
            s.gpu.set_particle_quality(quality);
        }
    });
}

pub fn submit_gpu_particles_frame(frame: GpuParticleFrame) {
    GFX.with(|cell| {
        if let Some(s) = cell.borrow_mut().as_mut() {
            s.gpu.submit_gpu_particles_frame(frame);
        }
    });
}

pub fn reset_gpu_particles() {
    GFX.with(|cell| {
        if let Some(s) = cell.borrow_mut().as_mut() {
            s.gpu.reset_gpu_particles();
        }
    });
}

pub fn draw_gpu_particles_opaque() {
    GFX.with(|cell| {
        if let Some(s) = cell.borrow_mut().as_mut() {
            s.gpu.draw_gpu_particles(GpuParticleDrawMode::Opaque);
        }
    });
}

pub fn draw_gpu_particles_translucent() {
    GFX.with(|cell| {
        if let Some(s) = cell.borrow_mut().as_mut() {
            s.gpu.draw_gpu_particles(GpuParticleDrawMode::Translucent);
        }
    });
}

pub fn draw_gpu_particles_mirror() {
    GFX.with(|cell| {
        if let Some(s) = cell.borrow_mut().as_mut() {
            s.gpu.draw_gpu_particles(GpuParticleDrawMode::MirrorLod);
        }
    });
}
