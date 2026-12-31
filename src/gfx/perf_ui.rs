use std::cell::RefCell;
use std::collections::VecDeque;
use std::f32::consts::{PI, TAU};

use super::{
    Color, GpuProfileStats, KeyCode, MouseButton, ParticleQuality, ProfileConsumer,
    draw_aa_polyline, draw_curve_area, draw_line, draw_ring_arc,
    draw_rounded_rect, draw_rounded_rect_lines, draw_rounded_shadow, draw_text,
    get_frame_time, gpu_adapter_info, is_key_pressed, is_mouse_button_down, is_mouse_button_pressed,
    last_gpu_profile_stats, lens_effects_enabled, mouse_position, particle_quality,
    profiler_mirrors_enabled, rt_reflections_enabled, rt_supported, screen_height, screen_width,
    set_default_camera, set_gpu_profile_consumer, set_lens_effects_enabled,
    set_particle_quality, set_profiler_mirrors_enabled, set_rt_reflections_enabled,
    set_taa_enabled, taa_enabled,
};

const HISTORY_LEN: usize = 120;
const EMA_STAGE_TAU_S: f64 = 0.35;
const PEAK_DECAY_TAU_S: f64 = 0.55;
const HOVER_POP_TAU_S: f32 = 0.075;
const SORT_HYSTERESIS_RATIO: f64 = 1.15;
const SORT_HYSTERESIS_ABS_MS: f64 = 0.08;
const SORT_REORDER_COOLDOWN_S: f64 = 0.75;

#[derive(Clone, Copy, Debug, Default)]
pub struct CpuDriveSample {
    pub physics_ms: f64,
    pub particles_cpu_ms: f64,
    pub cloth_ms: f64,
    pub audio_ms: f64,
    pub render_shadows_ms: f64,
    pub render_mirrors_ms: f64,
    pub render_scene_ms: f64,
    pub render_ui_ms: f64,
    pub physics_steps: u32,
    pub particles_alive: usize,
}

#[derive(Clone, Copy, Debug, Default)]
struct FrameMetrics {
    frame_total_ms: f64,
    poll_ms: f64,
    flush_submit_ms: f64,
    present_wait_ms: f64,
    drive: CpuDriveSample,
    gpu: GpuProfileStats,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PerfTab {
    Gpu,
    Cpu,
    Global,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SmoothMode {
    Ema,
    Instant,
    Peak,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DrillNode {
    Root,
    GpuRayTracing,
    GpuWorldRaster,
    GpuShadows,
    GpuEffectsParticles,
    GpuPostFx,
    GpuUiBlit,
    CpuPhysics,
    CpuRenderPrep,
}

impl DrillNode {
    fn label(self) -> &'static str {
        match self {
            Self::Root => "",
            Self::GpuRayTracing => "Ray Tracing",
            Self::GpuWorldRaster => "Monde 3D (Raster)",
            Self::GpuShadows => "Ombres (CSM)",
            Self::GpuEffectsParticles => "Effets & Particules",
            Self::GpuPostFx => "Post-FX & HDR",
            Self::GpuUiBlit => "Interface & Blit",
            Self::CpuPhysics => "Physique & Simu",
            Self::CpuRenderPrep => "Préparation Rendu",
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct PerfSlice {
    id: &'static str,
    label: &'static str,
    ms: f64,
    color: Color,
    draws: Option<u32>,
    tris: Option<u32>,
    drill: Option<DrillNode>,
}

struct PerfUiState {
    open: bool,
    mini: bool,
    frozen: bool,
    sort_desc: bool,
    tab: PerfTab,
    smooth: SmoothMode,
    drill_stack: Vec<DrillNode>,
    hovered_idx: Option<usize>,
    panel_pos: Option<(f32, f32)>,
    panel_rect: (f32, f32, f32, f32),
    dragging: bool,
    drag_offset: (f32, f32),
    keyboard_blocked: bool,
    pending_drive: Option<CpuDriveSample>,
    latest: FrameMetrics,
    ema_fast: FrameMetrics,
    ema: FrameMetrics,
    ema_initialized: bool,
    peak_display: FrameMetrics,
    peak_display_initialized: bool,
    stable_order_key: Option<(PerfTab, DrillNode)>,
    stable_order: Vec<&'static str>,
    sort_cooldown_s: f64,
    hover_pops: Vec<(&'static str, f32)>,
    history: VecDeque<FrameMetrics>,
    spark_gpu_ms: VecDeque<f32>,
    spark_frame_ms: VecDeque<f32>,
    cached_adapter: Option<(&'static str, String)>,
    #[cfg(not(feature = "demo"))]
    review: Option<ReviewHook>,
    #[cfg(not(feature = "demo"))]
    skip_next_frame_sample: bool,
}

#[cfg(not(feature = "demo"))]
struct ReviewHook {
    dir: std::path::PathBuf,
    frame: u32,
    captured: u32,
}

impl Default for PerfUiState {
    fn default() -> Self {
        Self {
            open: false,
            mini: false,
            frozen: false,
            sort_desc: true,
            tab: PerfTab::Gpu,
            smooth: SmoothMode::Ema,
            drill_stack: Vec::new(),
            hovered_idx: None,
            panel_pos: None,
            panel_rect: (0.0, 0.0, 0.0, 0.0),
            dragging: false,
            drag_offset: (0.0, 0.0),
            keyboard_blocked: false,
            pending_drive: None,
            latest: FrameMetrics::default(),
            ema_fast: FrameMetrics::default(),
            ema: FrameMetrics::default(),
            ema_initialized: false,
            peak_display: FrameMetrics::default(),
            peak_display_initialized: false,
            stable_order_key: None,
            stable_order: Vec::new(),
            sort_cooldown_s: 0.0,
            hover_pops: Vec::new(),
            history: VecDeque::with_capacity(HISTORY_LEN),
            spark_gpu_ms: VecDeque::with_capacity(HISTORY_LEN),
            spark_frame_ms: VecDeque::with_capacity(HISTORY_LEN),
            cached_adapter: None,
            #[cfg(not(feature = "demo"))]
            review: std::env::var_os("CMR2_PERF_UI_REVIEW")
                .filter(|v| !v.is_empty())
                .map(|v| ReviewHook {
                    dir: std::path::PathBuf::from(v),
                    frame: 0,
                    captured: 0,
                }),
            #[cfg(not(feature = "demo"))]
            skip_next_frame_sample: false,
        }
    }
}

thread_local! {
    static PERF_UI: RefCell<PerfUiState> = RefCell::new(PerfUiState::default());
}

pub fn is_open() -> bool {
    PERF_UI.with(|s| {
        let st = s.borrow();
        #[cfg(not(feature = "demo"))]
        if st.review.is_some() {
            return true;
        }
        st.open
    })
}

pub fn is_mouse_over_panel() -> bool {
    if !is_open() {
        return false;
    }
    let (mx, my) = mouse_position();
    PERF_UI.with(|s| {
        let (x, y, w, h) = s.borrow().panel_rect;
        hit(mx, my, x, y, w, h)
    })
}

pub fn set_keyboard_blocked(blocked: bool) {
    PERF_UI.with(|s| s.borrow_mut().keyboard_blocked = blocked);
}

pub fn record_drive_cpu_sample(sample: CpuDriveSample) {
    PERF_UI.with(|s| {
        let mut st = s.borrow_mut();
        if st.open || cfg_review_active(&st) {
            st.pending_drive = Some(sample);
        }
    });
}

fn cfg_review_active(st: &PerfUiState) -> bool {
    #[cfg(not(feature = "demo"))]
    {
        st.review.is_some()
    }
    #[cfg(feature = "demo")]
    {
        let _ = st;
        false
    }
}

pub fn finish_frame(
    frame_total_ms: f64,
    poll_ms: f64,
    flush_submit_ms: f64,
    present_wait_ms: f64,
) {
    let active = is_open();
    if !active {
        return;
    }
    let gpu = last_gpu_profile_stats().unwrap_or_default();
    PERF_UI.with(|s| {
        let mut st = s.borrow_mut();
        if st.frozen {
            return;
        }
        #[cfg(not(feature = "demo"))]
        if st.skip_next_frame_sample {
            st.skip_next_frame_sample = false;
            return;
        }
        // Ignore initial loading spikes (e.g. stage load / first shader warm) so EMA
        // and sparkline reflect steady-state frame times instead of decaying for seconds.
        if !st.ema_initialized && frame_total_ms > 120.0 {
            return;
        }
        let drive = st.pending_drive.take().unwrap_or_default();
        let sample = FrameMetrics {
            frame_total_ms: frame_total_ms.max(0.0),
            poll_ms: poll_ms.max(0.0),
            flush_submit_ms: flush_submit_ms.max(0.0),
            present_wait_ms: present_wait_ms.max(0.0),
            drive,
            gpu,
        };
        let dt_s = (frame_total_ms / 1000.0).clamp(1.0 / 240.0, 0.1);
        st.latest = sample;
        if !st.ema_initialized {
            st.ema_fast = sample;
            st.ema = sample;
            st.ema_initialized = true;
        } else {
            if !st.ema_fast.gpu.has_gpu_timestamps && sample.gpu.has_gpu_timestamps {
                st.ema_fast.gpu = sample.gpu;
                st.ema.gpu = sample.gpu;
            }
            let alpha = exp_alpha(dt_s, EMA_STAGE_TAU_S);
            blend_metrics(&mut st.ema_fast, &sample, alpha);
            let fast = st.ema_fast;
            blend_metrics(&mut st.ema, &fast, alpha);
        }
        if st.history.len() >= HISTORY_LEN {
            st.history.pop_front();
        }
        st.history.push_back(sample);
        let raw_peak = peak_metrics(&st.history, &sample);
        if !st.peak_display_initialized {
            st.peak_display = raw_peak;
            st.peak_display_initialized = true;
        } else {
            let decay_alpha = exp_alpha(dt_s, PEAK_DECAY_TAU_S);
            blend_peak_metrics(&mut st.peak_display, &raw_peak, decay_alpha);
        }
        let g_ms = if sample.gpu.has_gpu_timestamps {
            sample.gpu.total_gpu_ms() as f32
        } else {
            0.0
        };
        if st.spark_gpu_ms.len() >= HISTORY_LEN {
            st.spark_gpu_ms.pop_front();
        }
        st.spark_gpu_ms.push_back(g_ms);
        if st.spark_frame_ms.len() >= HISTORY_LEN {
            st.spark_frame_ms.pop_front();
        }
        st.spark_frame_ms.push_back(sample.frame_total_ms as f32);
    });
}

fn exp_alpha(dt_s: f64, tau_s: f64) -> f64 {
    if tau_s <= 0.0 {
        return 1.0;
    }
    1.0 - (-dt_s.max(0.0) / tau_s).exp()
}

fn lerp_f64(dst: &mut f64, src: f64, a: f64) {
    if src.is_finite() {
        *dst += (src - *dst) * a;
    }
}

fn peak_step_f64(dst: &mut f64, src: f64, decay_alpha: f64) {
    if !src.is_finite() {
        return;
    }
    if src > *dst {
        *dst = src;
    } else {
        *dst += (src - *dst) * decay_alpha;
    }
}

fn blend_peak_metrics(dst: &mut FrameMetrics, src: &FrameMetrics, decay_alpha: f64) {
    peak_step_f64(&mut dst.frame_total_ms, src.frame_total_ms, decay_alpha);
    peak_step_f64(&mut dst.poll_ms, src.poll_ms, decay_alpha);
    peak_step_f64(&mut dst.flush_submit_ms, src.flush_submit_ms, decay_alpha);
    peak_step_f64(&mut dst.present_wait_ms, src.present_wait_ms, decay_alpha);
    peak_step_f64(&mut dst.drive.physics_ms, src.drive.physics_ms, decay_alpha);
    peak_step_f64(
        &mut dst.drive.particles_cpu_ms,
        src.drive.particles_cpu_ms,
        decay_alpha,
    );
    peak_step_f64(&mut dst.drive.cloth_ms, src.drive.cloth_ms, decay_alpha);
    peak_step_f64(&mut dst.drive.audio_ms, src.drive.audio_ms, decay_alpha);
    peak_step_f64(
        &mut dst.drive.render_shadows_ms,
        src.drive.render_shadows_ms,
        decay_alpha,
    );
    peak_step_f64(
        &mut dst.drive.render_mirrors_ms,
        src.drive.render_mirrors_ms,
        decay_alpha,
    );
    peak_step_f64(
        &mut dst.drive.render_scene_ms,
        src.drive.render_scene_ms,
        decay_alpha,
    );
    peak_step_f64(
        &mut dst.drive.render_ui_ms,
        src.drive.render_ui_ms,
        decay_alpha,
    );
    dst.drive.physics_steps = src.drive.physics_steps;
    dst.drive.particles_alive = src.drive.particles_alive;

    let dg = &mut dst.gpu;
    let sg = &src.gpu;
    dg.phys_width = sg.phys_width;
    dg.phys_height = sg.phys_height;
    dg.msaa_samples = sg.msaa_samples;
    dg.taa_active = sg.taa_active;
    dg.rt_active = sg.rt_active;
    dg.hdr_active = sg.hdr_active;
    dg.shadow_draws = sg.shadow_draws;
    dg.shadow_tris = sg.shadow_tris;
    dg.mirror_draws = sg.mirror_draws;
    dg.mirror_tris = sg.mirror_tris;
    dg.main_draws = sg.main_draws;
    dg.main_tris = sg.main_tris;
    dg.ui_draws = sg.ui_draws;
    dg.dyn_verts = sg.dyn_verts;
    dg.rt_draws = sg.rt_draws;
    dg.rt_tris = sg.rt_tris;
    dg.sky_draws = sg.sky_draws;
    dg.sky_tris = sg.sky_tris;
    dg.terrain_draws = sg.terrain_draws;
    dg.terrain_tris = sg.terrain_tris;
    dg.scenery_draws = sg.scenery_draws;
    dg.scenery_tris = sg.scenery_tris;
    dg.vehicle_draws = sg.vehicle_draws;
    dg.vehicle_tris = sg.vehicle_tris;
    dg.effects_draws = sg.effects_draws;
    dg.effects_tris = sg.effects_tris;
    dg.particles_draws = sg.particles_draws;
    dg.has_gpu_timestamps = sg.has_gpu_timestamps;
    dg.has_subpass_timestamps = sg.has_subpass_timestamps;
    peak_step_f64(&mut dg.sky_lut_ms, sg.sky_lut_ms, decay_alpha);
    peak_step_f64(&mut dg.shadow_c0_ms, sg.shadow_c0_ms, decay_alpha);
    peak_step_f64(&mut dg.shadow_c1_ms, sg.shadow_c1_ms, decay_alpha);
    peak_step_f64(
        &mut dg.shadow_headlight_ms,
        sg.shadow_headlight_ms,
        decay_alpha,
    );
    peak_step_f64(&mut dg.mirrors_ms, sg.mirrors_ms, decay_alpha);
    peak_step_f64(&mut dg.main_3d_ms, sg.main_3d_ms, decay_alpha);
    peak_step_f64(&mut dg.rt_vehicle_ms, sg.rt_vehicle_ms, decay_alpha);
    peak_step_f64(&mut dg.rt_terrain_ms, sg.rt_terrain_ms, decay_alpha);
    peak_step_f64(&mut dg.rt_scenery_ms, sg.rt_scenery_ms, decay_alpha);
    peak_step_f64(&mut dg.rt_other_ms, sg.rt_other_ms, decay_alpha);
    peak_step_f64(&mut dg.main_sky_ms, sg.main_sky_ms, decay_alpha);
    peak_step_f64(&mut dg.main_terrain_ms, sg.main_terrain_ms, decay_alpha);
    peak_step_f64(&mut dg.main_scenery_ms, sg.main_scenery_ms, decay_alpha);
    peak_step_f64(&mut dg.main_vehicle_ms, sg.main_vehicle_ms, decay_alpha);
    peak_step_f64(&mut dg.main_effects_ms, sg.main_effects_ms, decay_alpha);
    peak_step_f64(&mut dg.main_particles_ms, sg.main_particles_ms, decay_alpha);
    peak_step_f64(&mut dg.main_other_ms, sg.main_other_ms, decay_alpha);
    peak_step_f64(&mut dg.post_process_ms, sg.post_process_ms, decay_alpha);
    peak_step_f64(&mut dg.post_taa_ms, sg.post_taa_ms, decay_alpha);
    peak_step_f64(&mut dg.post_depth_ms, sg.post_depth_ms, decay_alpha);
    peak_step_f64(&mut dg.post_eye_adapt_ms, sg.post_eye_adapt_ms, decay_alpha);
    peak_step_f64(&mut dg.post_bloom_ms, sg.post_bloom_ms, decay_alpha);
    peak_step_f64(&mut dg.post_lens_flare_ms, sg.post_lens_flare_ms, decay_alpha);
    peak_step_f64(
        &mut dg.post_scene_spatial_ms,
        sg.post_scene_spatial_ms,
        decay_alpha,
    );
    peak_step_f64(&mut dg.tonemap_ms, sg.tonemap_ms, decay_alpha);
    peak_step_f64(&mut dg.ui2d_ms, sg.ui2d_ms, decay_alpha);
    peak_step_f64(&mut dg.blit_ms, sg.blit_ms, decay_alpha);
    peak_step_f64(
        &mut dg.particles_compute_ms,
        sg.particles_compute_ms,
        decay_alpha,
    );
}

fn stabilize_slice_order(
    slices: &mut Vec<PerfSlice>,
    stable_order: &mut Vec<&'static str>,
    allow_reorder: bool,
) -> bool {
    if stable_order.is_empty() {
        slices.sort_by(|a, b| b.ms.total_cmp(&a.ms));
        *stable_order = slices.iter().map(|s| s.id).collect();
        return false;
    }

    let mut ordered = Vec::with_capacity(slices.len());
    let mut extras = Vec::new();
    for &id in stable_order.iter() {
        if let Some(pos) = slices.iter().position(|s| s.id == id) {
            ordered.push(slices.remove(pos));
        }
    }
    extras.append(slices);
    extras.sort_by(|a, b| b.ms.total_cmp(&a.ms));
    for s in extras {
        stable_order.push(s.id);
        ordered.push(s);
    }
    *slices = ordered;

    if !allow_reorder {
        return false;
    }

    let mut swapped = false;
    loop {
        let mut pass_swapped = false;
        for i in 0..slices.len().saturating_sub(1) {
            let threshold = slices[i].ms * SORT_HYSTERESIS_RATIO + SORT_HYSTERESIS_ABS_MS;
            if slices[i + 1].ms > threshold {
                slices.swap(i, i + 1);
                pass_swapped = true;
                swapped = true;
            }
        }
        if !pass_swapped {
            break;
        }
    }

    if swapped {
        *stable_order = slices.iter().map(|s| s.id).collect();
    }
    swapped
}

fn update_hover_pops(
    hover_pops: &mut Vec<(&'static str, f32)>,
    slices: &[PerfSlice],
    hovered: Option<usize>,
    dt_s: f32,
) -> Vec<f32> {
    let alpha = (1.0 - (-dt_s.max(0.0) / HOVER_POP_TAU_S).exp()).clamp(0.0, 1.0);
    let mut out = Vec::with_capacity(slices.len());
    for (i, s) in slices.iter().enumerate() {
        let target = if hovered == Some(i) { 1.0 } else { 0.0 };
        let val = if let Some((_, v)) = hover_pops.iter_mut().find(|(id, _)| *id == s.id) {
            *v += (target - *v) * alpha;
            *v
        } else {
            let v = target * alpha;
            hover_pops.push((s.id, v));
            v
        };
        out.push(val);
    }
    hover_pops.retain_mut(|(id, v)| {
        if slices.iter().any(|s| s.id == *id) {
            return true;
        }
        *v *= 1.0 - alpha;
        *v >= 0.001
    });
    out
}

fn blend_metrics(dst: &mut FrameMetrics, src: &FrameMetrics, a: f64) {
    lerp_f64(&mut dst.frame_total_ms, src.frame_total_ms, a);
    lerp_f64(&mut dst.poll_ms, src.poll_ms, a);
    lerp_f64(&mut dst.flush_submit_ms, src.flush_submit_ms, a);
    lerp_f64(&mut dst.present_wait_ms, src.present_wait_ms, a);
    lerp_f64(&mut dst.drive.physics_ms, src.drive.physics_ms, a);
    lerp_f64(&mut dst.drive.particles_cpu_ms, src.drive.particles_cpu_ms, a);
    lerp_f64(&mut dst.drive.cloth_ms, src.drive.cloth_ms, a);
    lerp_f64(&mut dst.drive.audio_ms, src.drive.audio_ms, a);
    lerp_f64(&mut dst.drive.render_shadows_ms, src.drive.render_shadows_ms, a);
    lerp_f64(&mut dst.drive.render_mirrors_ms, src.drive.render_mirrors_ms, a);
    lerp_f64(&mut dst.drive.render_scene_ms, src.drive.render_scene_ms, a);
    lerp_f64(&mut dst.drive.render_ui_ms, src.drive.render_ui_ms, a);
    dst.drive.physics_steps = src.drive.physics_steps;
    dst.drive.particles_alive = src.drive.particles_alive;

    let dg = &mut dst.gpu;
    let sg = &src.gpu;
    dg.phys_width = sg.phys_width;
    dg.phys_height = sg.phys_height;
    dg.msaa_samples = sg.msaa_samples;
    dg.taa_active = sg.taa_active;
    dg.rt_active = sg.rt_active;
    dg.hdr_active = sg.hdr_active;
    dg.shadow_draws = sg.shadow_draws;
    dg.shadow_tris = sg.shadow_tris;
    dg.mirror_draws = sg.mirror_draws;
    dg.mirror_tris = sg.mirror_tris;
    dg.main_draws = sg.main_draws;
    dg.main_tris = sg.main_tris;
    dg.ui_draws = sg.ui_draws;
    dg.dyn_verts = sg.dyn_verts;
    dg.rt_draws = sg.rt_draws;
    dg.rt_tris = sg.rt_tris;
    dg.sky_draws = sg.sky_draws;
    dg.sky_tris = sg.sky_tris;
    dg.terrain_draws = sg.terrain_draws;
    dg.terrain_tris = sg.terrain_tris;
    dg.scenery_draws = sg.scenery_draws;
    dg.scenery_tris = sg.scenery_tris;
    dg.vehicle_draws = sg.vehicle_draws;
    dg.vehicle_tris = sg.vehicle_tris;
    dg.effects_draws = sg.effects_draws;
    dg.effects_tris = sg.effects_tris;
    dg.particles_draws = sg.particles_draws;
    dg.has_gpu_timestamps = sg.has_gpu_timestamps;
    dg.has_subpass_timestamps = sg.has_subpass_timestamps;
    lerp_f64(&mut dg.sky_lut_ms, sg.sky_lut_ms, a);
    lerp_f64(&mut dg.shadow_c0_ms, sg.shadow_c0_ms, a);
    lerp_f64(&mut dg.shadow_c1_ms, sg.shadow_c1_ms, a);
    lerp_f64(&mut dg.shadow_headlight_ms, sg.shadow_headlight_ms, a);
    lerp_f64(&mut dg.mirrors_ms, sg.mirrors_ms, a);
    lerp_f64(&mut dg.main_3d_ms, sg.main_3d_ms, a);
    lerp_f64(&mut dg.rt_vehicle_ms, sg.rt_vehicle_ms, a);
    lerp_f64(&mut dg.rt_terrain_ms, sg.rt_terrain_ms, a);
    lerp_f64(&mut dg.rt_scenery_ms, sg.rt_scenery_ms, a);
    lerp_f64(&mut dg.rt_other_ms, sg.rt_other_ms, a);
    lerp_f64(&mut dg.main_sky_ms, sg.main_sky_ms, a);
    lerp_f64(&mut dg.main_terrain_ms, sg.main_terrain_ms, a);
    lerp_f64(&mut dg.main_scenery_ms, sg.main_scenery_ms, a);
    lerp_f64(&mut dg.main_vehicle_ms, sg.main_vehicle_ms, a);
    lerp_f64(&mut dg.main_effects_ms, sg.main_effects_ms, a);
    lerp_f64(&mut dg.main_particles_ms, sg.main_particles_ms, a);
    lerp_f64(&mut dg.main_other_ms, sg.main_other_ms, a);
    lerp_f64(&mut dg.post_process_ms, sg.post_process_ms, a);
    lerp_f64(&mut dg.post_taa_ms, sg.post_taa_ms, a);
    lerp_f64(&mut dg.post_depth_ms, sg.post_depth_ms, a);
    lerp_f64(&mut dg.post_eye_adapt_ms, sg.post_eye_adapt_ms, a);
    lerp_f64(&mut dg.post_bloom_ms, sg.post_bloom_ms, a);
    lerp_f64(&mut dg.post_lens_flare_ms, sg.post_lens_flare_ms, a);
    lerp_f64(&mut dg.post_scene_spatial_ms, sg.post_scene_spatial_ms, a);
    lerp_f64(&mut dg.tonemap_ms, sg.tonemap_ms, a);
    lerp_f64(&mut dg.ui2d_ms, sg.ui2d_ms, a);
    lerp_f64(&mut dg.blit_ms, sg.blit_ms, a);
    lerp_f64(&mut dg.particles_compute_ms, sg.particles_compute_ms, a);
}

fn peak_metrics(history: &VecDeque<FrameMetrics>, fallback: &FrameMetrics) -> FrameMetrics {
    let Some(first) = history.back() else {
        return *fallback;
    };
    let mut out = *first;
    for s in history {
        out.frame_total_ms = out.frame_total_ms.max(s.frame_total_ms);
        out.poll_ms = out.poll_ms.max(s.poll_ms);
        out.flush_submit_ms = out.flush_submit_ms.max(s.flush_submit_ms);
        out.present_wait_ms = out.present_wait_ms.max(s.present_wait_ms);
        out.drive.physics_ms = out.drive.physics_ms.max(s.drive.physics_ms);
        out.drive.particles_cpu_ms = out.drive.particles_cpu_ms.max(s.drive.particles_cpu_ms);
        out.drive.cloth_ms = out.drive.cloth_ms.max(s.drive.cloth_ms);
        out.drive.audio_ms = out.drive.audio_ms.max(s.drive.audio_ms);
        out.drive.render_shadows_ms = out.drive.render_shadows_ms.max(s.drive.render_shadows_ms);
        out.drive.render_mirrors_ms = out.drive.render_mirrors_ms.max(s.drive.render_mirrors_ms);
        out.drive.render_scene_ms = out.drive.render_scene_ms.max(s.drive.render_scene_ms);
        out.drive.render_ui_ms = out.drive.render_ui_ms.max(s.drive.render_ui_ms);

        let og = &mut out.gpu;
        let sg = &s.gpu;
        og.sky_lut_ms = og.sky_lut_ms.max(sg.sky_lut_ms);
        og.shadow_c0_ms = og.shadow_c0_ms.max(sg.shadow_c0_ms);
        og.shadow_c1_ms = og.shadow_c1_ms.max(sg.shadow_c1_ms);
        og.shadow_headlight_ms = og.shadow_headlight_ms.max(sg.shadow_headlight_ms);
        og.mirrors_ms = og.mirrors_ms.max(sg.mirrors_ms);
        og.main_3d_ms = og.main_3d_ms.max(sg.main_3d_ms);
        og.rt_vehicle_ms = og.rt_vehicle_ms.max(sg.rt_vehicle_ms);
        og.rt_terrain_ms = og.rt_terrain_ms.max(sg.rt_terrain_ms);
        og.rt_scenery_ms = og.rt_scenery_ms.max(sg.rt_scenery_ms);
        og.rt_other_ms = og.rt_other_ms.max(sg.rt_other_ms);
        og.main_sky_ms = og.main_sky_ms.max(sg.main_sky_ms);
        og.main_terrain_ms = og.main_terrain_ms.max(sg.main_terrain_ms);
        og.main_scenery_ms = og.main_scenery_ms.max(sg.main_scenery_ms);
        og.main_vehicle_ms = og.main_vehicle_ms.max(sg.main_vehicle_ms);
        og.main_effects_ms = og.main_effects_ms.max(sg.main_effects_ms);
        og.main_particles_ms = og.main_particles_ms.max(sg.main_particles_ms);
        og.main_other_ms = og.main_other_ms.max(sg.main_other_ms);
        og.post_process_ms = og.post_process_ms.max(sg.post_process_ms);
        og.post_taa_ms = og.post_taa_ms.max(sg.post_taa_ms);
        og.post_depth_ms = og.post_depth_ms.max(sg.post_depth_ms);
        og.post_eye_adapt_ms = og.post_eye_adapt_ms.max(sg.post_eye_adapt_ms);
        og.post_bloom_ms = og.post_bloom_ms.max(sg.post_bloom_ms);
        og.post_lens_flare_ms = og.post_lens_flare_ms.max(sg.post_lens_flare_ms);
        og.post_scene_spatial_ms = og.post_scene_spatial_ms.max(sg.post_scene_spatial_ms);
        og.tonemap_ms = og.tonemap_ms.max(sg.tonemap_ms);
        og.ui2d_ms = og.ui2d_ms.max(sg.ui2d_ms);
        og.blit_ms = og.blit_ms.max(sg.blit_ms);
        og.particles_compute_ms = og.particles_compute_ms.max(sg.particles_compute_ms);
    }
    out
}

fn c_hex(r: u8, g: u8, b: u8) -> Color {
    Color::new(r as f32 / 255.0, g as f32 / 255.0, b as f32 / 255.0, 1.0)
}

fn push_nonzero(out: &mut Vec<PerfSlice>, slice: PerfSlice) {
    if slice.ms > 0.0005 || slice.draws.is_some_and(|d| d > 0) {
        out.push(slice);
    }
}

fn build_slices(m: &FrameMetrics, tab: PerfTab, node: DrillNode, sort_desc: bool) -> Vec<PerfSlice> {
    let g = &m.gpu;
    let d = &m.drive;
    let mut out = Vec::with_capacity(10);
    match (tab, node) {
        (PerfTab::Gpu, DrillNode::Root) => {
            if g.has_subpass_timestamps {
                let rt_ms = g.rt_total_ms();
                let world_sub =
                    g.main_sky_ms + g.main_terrain_ms + g.main_scenery_ms + g.main_vehicle_ms + g.main_other_ms;
                let fx_sub = g.main_effects_ms + g.main_particles_ms;
                let known_main = rt_ms + world_sub + fx_sub;
                let residual_main = (g.main_3d_ms - known_main).max(0.0);
                let world_ms = g.sky_lut_ms + world_sub + residual_main;
                let fx_ms = g.particles_compute_ms + fx_sub;
                let shadow_ms = g.shadow_c0_ms + g.shadow_c1_ms + g.shadow_headlight_ms;
                let post_ms = g.post_process_ms + g.tonemap_ms;
                let ui_ms = g.ui2d_ms + g.blit_ms;

                push_nonzero(
                    &mut out,
                    PerfSlice {
                        id: "rt",
                        label: "Ray Tracing",
                        ms: rt_ms,
                        color: c_hex(224, 75, 245),
                        draws: Some(g.rt_draws),
                        tris: Some(g.rt_tris),
                        drill: Some(DrillNode::GpuRayTracing),
                    },
                );
                push_nonzero(
                    &mut out,
                    PerfSlice {
                        id: "world",
                        label: "Monde 3D (Raster)",
                        ms: world_ms,
                        color: c_hex(62, 166, 255),
                        draws: Some(g.sky_draws + g.terrain_draws + g.scenery_draws + g.vehicle_draws),
                        tris: Some(g.sky_tris + g.terrain_tris + g.scenery_tris + g.vehicle_tris),
                        drill: Some(DrillNode::GpuWorldRaster),
                    },
                );
                push_nonzero(
                    &mut out,
                    PerfSlice {
                        id: "shadows",
                        label: "Ombres (CSM)",
                        ms: shadow_ms,
                        color: c_hex(245, 176, 65),
                        draws: Some(g.shadow_draws),
                        tris: Some(g.shadow_tris),
                        drill: Some(DrillNode::GpuShadows),
                    },
                );
                push_nonzero(
                    &mut out,
                    PerfSlice {
                        id: "mirrors",
                        label: "Rétroviseurs",
                        ms: g.mirrors_ms,
                        color: c_hex(44, 224, 208),
                        draws: Some(g.mirror_draws),
                        tris: Some(g.mirror_tris),
                        drill: None,
                    },
                );
                push_nonzero(
                    &mut out,
                    PerfSlice {
                        id: "fx",
                        label: "Effets & Particules",
                        ms: fx_ms,
                        color: c_hex(255, 120, 73),
                        draws: Some(g.effects_draws + g.particles_draws),
                        tris: Some(g.effects_tris),
                        drill: Some(DrillNode::GpuEffectsParticles),
                    },
                );
                push_nonzero(
                    &mut out,
                    PerfSlice {
                        id: "postfx",
                        label: "Post-FX & HDR",
                        ms: post_ms,
                        color: c_hex(52, 211, 153),
                        draws: None,
                        tris: None,
                        drill: Some(DrillNode::GpuPostFx),
                    },
                );
                push_nonzero(
                    &mut out,
                    PerfSlice {
                        id: "ui_blit",
                        label: "Interface & Blit",
                        ms: ui_ms,
                        color: c_hex(139, 156, 244),
                        draws: Some(g.ui_draws + 1),
                        tris: None,
                        drill: Some(DrillNode::GpuUiBlit),
                    },
                );
            } else {
                // Fallback: pass-level timestamps only
                let shadow_ms = g.shadow_c0_ms + g.shadow_c1_ms + g.shadow_headlight_ms;
                let post_ms = g.post_process_ms + g.tonemap_ms;
                let ui_ms = g.ui2d_ms + g.blit_ms;
                push_nonzero(
                    &mut out,
                    PerfSlice {
                        id: "main3d",
                        label: "Scène 3D (global)",
                        ms: g.main_3d_ms,
                        color: c_hex(62, 166, 255),
                        draws: Some(g.main_draws),
                        tris: Some(g.main_tris),
                        drill: None,
                    },
                );
                push_nonzero(
                    &mut out,
                    PerfSlice {
                        id: "shadows",
                        label: "Ombres (CSM)",
                        ms: shadow_ms,
                        color: c_hex(245, 176, 65),
                        draws: Some(g.shadow_draws),
                        tris: Some(g.shadow_tris),
                        drill: Some(DrillNode::GpuShadows),
                    },
                );
                push_nonzero(
                    &mut out,
                    PerfSlice {
                        id: "mirrors",
                        label: "Rétroviseurs",
                        ms: g.mirrors_ms,
                        color: c_hex(44, 224, 208),
                        draws: Some(g.mirror_draws),
                        tris: Some(g.mirror_tris),
                        drill: None,
                    },
                );
                push_nonzero(
                    &mut out,
                    PerfSlice {
                        id: "part_comp",
                        label: "Compute particules",
                        ms: g.particles_compute_ms,
                        color: c_hex(255, 120, 73),
                        draws: None,
                        tris: None,
                        drill: None,
                    },
                );
                push_nonzero(
                    &mut out,
                    PerfSlice {
                        id: "postfx",
                        label: "Post-FX & HDR",
                        ms: post_ms,
                        color: c_hex(52, 211, 153),
                        draws: None,
                        tris: None,
                        drill: Some(DrillNode::GpuPostFx),
                    },
                );
                push_nonzero(
                    &mut out,
                    PerfSlice {
                        id: "ui_blit",
                        label: "Interface & Blit",
                        ms: ui_ms,
                        color: c_hex(139, 156, 244),
                        draws: Some(g.ui_draws + 1),
                        tris: None,
                        drill: Some(DrillNode::GpuUiBlit),
                    },
                );
            }
        }
        (PerfTab::Gpu, DrillNode::GpuRayTracing) => {
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "rt_veh",
                    label: "Voiture & Vitres RT",
                    ms: g.rt_vehicle_ms,
                    color: c_hex(232, 93, 245),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "rt_ter",
                    label: "Terrain RT (phares)",
                    ms: g.rt_terrain_ms,
                    color: c_hex(176, 86, 240),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "rt_sce",
                    label: "Décors RT (phares)",
                    ms: g.rt_scenery_ms,
                    color: c_hex(244, 114, 182),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "rt_oth",
                    label: "Autres RT",
                    ms: g.rt_other_ms,
                    color: c_hex(192, 132, 252),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
        }
        (PerfTab::Gpu, DrillNode::GpuWorldRaster) => {
            let residual = (g.main_3d_ms - g.main_subpass_sum_ms()).max(0.0);
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "sky",
                    label: "Ciel & Atmosphère",
                    ms: g.sky_lut_ms + g.main_sky_ms,
                    color: c_hex(56, 189, 248),
                    draws: Some(g.sky_draws),
                    tris: Some(g.sky_tris),
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "terrain",
                    label: "Terrain & Traces",
                    ms: g.main_terrain_ms,
                    color: c_hex(74, 222, 128),
                    draws: Some(g.terrain_draws),
                    tris: Some(g.terrain_tris),
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "scenery",
                    label: "Décors & Bannières",
                    ms: g.main_scenery_ms,
                    color: c_hex(250, 204, 21),
                    draws: Some(g.scenery_draws),
                    tris: Some(g.scenery_tris),
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "vehicle",
                    label: "Voiture & Cockpit",
                    ms: g.main_vehicle_ms,
                    color: c_hex(251, 146, 60),
                    draws: Some(g.vehicle_draws),
                    tris: Some(g.vehicle_tris),
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "other",
                    label: "Autres 3D",
                    ms: g.main_other_ms,
                    color: c_hex(148, 163, 184),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            if residual > 0.02 {
                push_nonzero(
                    &mut out,
                    PerfSlice {
                        id: "msaa_res",
                        label: "MSAA Resolve / Passe",
                        ms: residual,
                        color: c_hex(129, 140, 248),
                        draws: None,
                        tris: None,
                        drill: None,
                    },
                );
            }
        }
        (PerfTab::Gpu, DrillNode::GpuShadows) => {
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "c0",
                    label: "Cascade proche (C0)",
                    ms: g.shadow_c0_ms,
                    color: c_hex(245, 176, 65),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "c1",
                    label: "Cascade loin (C1)",
                    ms: g.shadow_c1_ms,
                    color: c_hex(234, 128, 36),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "hl",
                    label: "Ombre phares (C2)",
                    ms: g.shadow_headlight_ms,
                    color: c_hex(253, 224, 71),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
        }
        (PerfTab::Gpu, DrillNode::GpuEffectsParticles) => {
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "p_comp",
                    label: "Compute particules",
                    ms: g.particles_compute_ms,
                    color: c_hex(255, 120, 73),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "p_draw",
                    label: "Rendu particules GPU",
                    ms: g.main_particles_ms,
                    color: c_hex(251, 191, 36),
                    draws: Some(g.particles_draws),
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "fx_draw",
                    label: "Fumée, pluie & FX",
                    ms: g.main_effects_ms,
                    color: c_hex(248, 113, 113),
                    draws: Some(g.effects_draws),
                    tris: Some(g.effects_tris),
                    drill: None,
                },
            );
        }
        (PerfTab::Gpu, DrillNode::GpuPostFx) => {
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "taa",
                    label: "TAA (Anti-aliasing)",
                    ms: g.post_taa_ms,
                    color: c_hex(14, 165, 233),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "depth",
                    label: "Résolution profondeur",
                    ms: g.post_depth_ms,
                    color: c_hex(56, 189, 248),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "eye",
                    label: "Auto-exposition",
                    ms: g.post_eye_adapt_ms,
                    color: c_hex(163, 230, 53),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "bloom",
                    label: "Bloom (6 mips)",
                    ms: g.post_bloom_ms,
                    color: c_hex(52, 211, 153),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "flare",
                    label: "Flare & Volumétrique",
                    ms: g.post_lens_flare_ms,
                    color: c_hex(251, 191, 36),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "spatial",
                    label: "Cinéma (DoF/Flou)",
                    ms: g.post_scene_spatial_ms,
                    color: c_hex(192, 132, 252),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "tonemap",
                    label: "Tonemap & HDR",
                    ms: g.tonemap_ms,
                    color: c_hex(45, 212, 191),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
        }
        (PerfTab::Gpu, DrillNode::GpuUiBlit) => {
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "ui2d",
                    label: "Interface 2D (HUD)",
                    ms: g.ui2d_ms,
                    color: c_hex(139, 156, 244),
                    draws: Some(g.ui_draws),
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "blit",
                    label: "Blit Swapchain",
                    ms: g.blit_ms,
                    color: c_hex(148, 163, 184),
                    draws: Some(1),
                    tris: None,
                    drill: None,
                },
            );
        }
        (PerfTab::Cpu, DrillNode::Root) => {
            let phys_ms = d.physics_ms + d.particles_cpu_ms + d.cloth_ms;
            let ren_prep_ms = d.render_shadows_ms + d.render_mirrors_ms + d.render_scene_ms + d.render_ui_ms;
            let known_poll = phys_ms + d.audio_ms + ren_prep_ms;
            let other_ms = (m.poll_ms - known_poll).max(0.0);
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "phys",
                    label: "Physique & Simu",
                    ms: phys_ms,
                    color: c_hex(74, 222, 128),
                    draws: None,
                    tris: None,
                    drill: Some(DrillNode::CpuPhysics),
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "audio",
                    label: "Audio & Acoustique",
                    ms: d.audio_ms,
                    color: c_hex(167, 139, 250),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "prep",
                    label: "Préparation Rendu",
                    ms: ren_prep_ms,
                    color: c_hex(96, 165, 250),
                    draws: None,
                    tris: None,
                    drill: Some(DrillNode::CpuRenderPrep),
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "submit",
                    label: "Soumission GPU",
                    ms: m.flush_submit_ms,
                    color: c_hex(251, 146, 60),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "present",
                    label: "Attente Present",
                    ms: m.present_wait_ms,
                    color: c_hex(56, 189, 248),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "other",
                    label: "Autre / Boucle",
                    ms: other_ms,
                    color: c_hex(148, 163, 184),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
        }
        (PerfTab::Cpu, DrillNode::CpuPhysics) => {
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "phys_car",
                    label: "Physique véhicule",
                    ms: d.physics_ms,
                    color: c_hex(74, 222, 128),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "part_cpu",
                    label: "Particules CPU",
                    ms: d.particles_cpu_ms,
                    color: c_hex(251, 191, 36),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "cloth",
                    label: "Tissu / Bannières",
                    ms: d.cloth_ms,
                    color: c_hex(45, 212, 191),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
        }
        (PerfTab::Cpu, DrillNode::CpuRenderPrep) => {
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "p_shad",
                    label: "Ombres CPU",
                    ms: d.render_shadows_ms,
                    color: c_hex(245, 176, 65),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "p_mir",
                    label: "Rétros CPU",
                    ms: d.render_mirrors_ms,
                    color: c_hex(44, 224, 208),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "p_scene",
                    label: "Scène 3D CPU",
                    ms: d.render_scene_ms,
                    color: c_hex(96, 165, 250),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "p_ui",
                    label: "HUD & UI CPU",
                    ms: d.render_ui_ms,
                    color: c_hex(139, 156, 244),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
        }
        (PerfTab::Global, _) => {
            let gpu_ms = if g.has_gpu_timestamps {
                g.total_gpu_ms()
            } else {
                0.0
            };
            let cpu_work_ms = m.poll_ms + m.flush_submit_ms;
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "g_gpu",
                    label: "GPU Actif",
                    ms: gpu_ms,
                    color: c_hex(224, 75, 245),
                    draws: Some(g.main_draws + g.shadow_draws + g.mirror_draws),
                    tris: Some(g.main_tris + g.shadow_tris + g.mirror_tris),
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "g_cpu",
                    label: "CPU Actif (Simu+Sub)",
                    ms: cpu_work_ms,
                    color: c_hex(74, 222, 128),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
            push_nonzero(
                &mut out,
                PerfSlice {
                    id: "g_wait",
                    label: "Attente VSync/Present",
                    ms: m.present_wait_ms,
                    color: c_hex(56, 189, 248),
                    draws: None,
                    tris: None,
                    drill: None,
                },
            );
        }
        _ => {}
    }
    if sort_desc {
        out.sort_by(|a, b| b.ms.total_cmp(&a.ms));
    }
    out
}

fn bottleneck_tag(m: &FrameMetrics) -> (&'static str, Color) {
    let gpu_ms = if m.gpu.has_gpu_timestamps {
        m.gpu.total_gpu_ms()
    } else {
        0.0
    };
    let cpu_ms = m.poll_ms + m.flush_submit_ms;
    let wait_ms = m.present_wait_ms;
    if wait_ms > cpu_ms * 1.15 && wait_ms > gpu_ms * 0.9 && wait_ms > 2.5 {
        ("VSync", c_hex(56, 189, 248))
    } else if gpu_ms >= cpu_ms && gpu_ms > 0.5 {
        ("GPU", c_hex(224, 75, 245))
    } else {
        ("CPU", c_hex(74, 222, 128))
    }
}

fn hit(mx: f32, my: f32, x: f32, y: f32, w: f32, h: f32) -> bool {
    mx >= x && mx <= x + w && my >= y && my <= y + h
}

/// Hit-tests `(mx, my)` against a donut pie chart starting at `-PI/2` clockwise.
fn hit_slice_index(
    mx: f32,
    my: f32,
    cx: f32,
    cy: f32,
    r_inner: f32,
    r_outer: f32,
    slices: &[PerfSlice],
) -> Option<usize> {
    if slices.is_empty() {
        return None;
    }
    let dx = mx - cx;
    let dy = my - cy;
    let dist = (dx * dx + dy * dy).sqrt();
    if dist < r_inner - 4.0 || dist > r_outer + 10.0 {
        return None;
    }
    let total: f64 = slices.iter().map(|s| s.ms.max(0.0)).sum();
    if total <= 1e-6 {
        return None;
    }
    let mut ang = dy.atan2(dx) + PI * 0.5;
    if ang < 0.0 {
        ang += TAU;
    }
    let mut acc = 0.0_f32;
    for (i, s) in slices.iter().enumerate() {
        let span = ((s.ms.max(0.0) / total) as f32) * TAU;
        if ang >= acc && ang <= acc + span {
            return Some(i);
        }
        acc += span;
    }
    Some(slices.len() - 1)
}

fn draw_btn(
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    label: &str,
    active: bool,
    accent: Color,
    font_size: f32,
    mx: f32,
    my: f32,
    clicked: bool,
) -> bool {
    let hov = hit(mx, my, x, y, w, h);
    let bg = if active {
        Color::new(accent.r * 0.30, accent.g * 0.30, accent.b * 0.30, 0.96)
    } else if hov {
        Color::new(0.18, 0.23, 0.31, 0.95)
    } else {
        Color::new(0.09, 0.12, 0.17, 0.90)
    };
    let border = if active {
        accent
    } else if hov {
        Color::new(0.50, 0.62, 0.78, 0.92)
    } else {
        Color::new(0.24, 0.30, 0.39, 0.80)
    };
    draw_rounded_rect(x, y, w, h, 4.0, bg);
    draw_rounded_rect_lines(x, y, w, h, 4.0, 1.0, border);
    let txt_w = super::measure_text(label, None, font_size as u16, 1.0).width;
    let tx = x + ((w - txt_w) * 0.5).max(4.0);
    let ty = y + (h + font_size * 0.52) * 0.5;
    let col = if active {
        c_hex(250, 252, 255)
    } else {
        c_hex(208, 218, 232)
    };
    draw_text(label, tx, ty, font_size, col);
    hov && clicked
}

fn format_tris(tris: u32) -> String {
    if tris >= 1000 {
        format!("{:.1}k", tris as f32 / 1000.0)
    } else {
        format!("{tris}")
    }
}

fn toggle_open(st: &mut PerfUiState, open: bool) {
    st.open = open;
    st.dragging = false;
    set_gpu_profile_consumer(ProfileConsumer::PerfOverlay, open);
    if open {
        st.ema_initialized = false;
        st.peak_display_initialized = false;
        st.stable_order.clear();
        st.stable_order_key = None;
        st.sort_cooldown_s = 0.0;
        st.hover_pops.clear();
        if st.cached_adapter.is_none() {
            st.cached_adapter = Some(gpu_adapter_info());
        }
    }
}

fn clamp_label(label: &str, max_chars: usize) -> String {
    if label.chars().count() <= max_chars {
        return label.to_owned();
    }
    let mut s: String = label.chars().take(max_chars.saturating_sub(1)).collect();
    s.push('.');
    s
}

/// Handles `F3` toggle, interaction, and draws the real-time interactive performance pie chart.
/// Always resets to 2D UI camera before drawing.
pub fn tick_and_draw() -> bool {
    if is_key_pressed(KeyCode::F3) {
        PERF_UI.with(|s| {
            let mut st = s.borrow_mut();
            let next = !st.open;
            toggle_open(&mut st, next);
        });
    }

    #[cfg(not(feature = "demo"))]
    {
        let need_enable = PERF_UI.with(|s| {
            let mut st = s.borrow_mut();
            if let Some(rev) = &mut st.review {
                rev.frame = rev.frame.saturating_add(1);
                if !st.open {
                    toggle_open(&mut st, true);
                }
                true
            } else {
                false
            }
        });
        let _ = need_enable;
    }

    if !is_open() {
        return false;
    }

    set_default_camera();

    let sw = screen_width().max(360.0);
    let sh = screen_height().max(320.0);
    let (mx, my) = mouse_position();
    let clicked = is_mouse_button_pressed(MouseButton::Left);
    let right_clicked = is_mouse_button_pressed(MouseButton::Right);
    let mouse_down = is_mouse_button_down(MouseButton::Left);

    let dt_s = (get_frame_time() as f64).clamp(1.0 / 240.0, 0.1);
    let (
        mini,
        frozen,
        sort_desc,
        tab,
        smooth,
        node,
        metrics,
        spark_gpu,
        spark_frame,
        adapter_info,
        kb_blocked,
        prev_pos,
        prev_drag,
    ) = PERF_UI.with(|s| {
        let mut st = s.borrow_mut();
        if st.cached_adapter.is_none() {
            st.cached_adapter = Some(gpu_adapter_info());
        }
        let m = match st.smooth {
            SmoothMode::Ema => st.ema,
            SmoothMode::Instant => st.latest,
            SmoothMode::Peak => {
                if st.peak_display_initialized {
                    st.peak_display
                } else {
                    st.latest
                }
            }
        };
        let node = st.drill_stack.last().copied().unwrap_or(DrillNode::Root);
        (
            st.mini,
            st.frozen,
            st.sort_desc,
            st.tab,
            st.smooth,
            node,
            m,
            st.spark_gpu_ms.clone(),
            st.spark_frame_ms.clone(),
            st.cached_adapter.clone().unwrap_or(("GPU", String::new())),
            st.keyboard_blocked,
            st.panel_pos,
            (st.dragging, st.drag_offset),
        )
    });

    let panel_w = if mini {
        312.0_f32.min(sw - 16.0)
    } else {
        584.0_f32.min((sw - 20.0).max(420.0))
    };
    let panel_h = if mini {
        214.0_f32.min(sh - 16.0)
    } else {
        456.0_f32.min((sh - 20.0).max(340.0))
    };

    let (mut px, mut py) = prev_pos.unwrap_or((sw - panel_w - 16.0, sh - panel_h - 16.0));
    let (mut dragging, mut drag_offset) = prev_drag;
    if !mouse_down {
        dragging = false;
    }
    if clicked && hit(mx, my, px, py, panel_w - 120.0, 28.0) {
        dragging = true;
        drag_offset = (mx - px, my - py);
    }
    if dragging && mouse_down {
        px = mx - drag_offset.0;
        py = my - drag_offset.1;
    }
    px = px.clamp(8.0, (sw - panel_w - 8.0).max(8.0));
    py = py.clamp(8.0, (sh - panel_h - 8.0).max(8.0));

    PERF_UI.with(|s| {
        let mut st = s.borrow_mut();
        st.panel_pos = Some((px, py));
        st.panel_rect = (px, py, panel_w, panel_h);
        st.dragging = dragging;
        st.drag_offset = drag_offset;
    });

    let mut next_open = true;
    let mut next_mini = mini;
    let mut next_frozen = frozen;
    let mut next_sort = sort_desc;
    let mut next_tab = tab;
    let mut next_smooth = smooth;
    let mut drill_push: Option<DrillNode> = None;
    let mut drill_pop = false;

    // Backdrop & shadow
    draw_rounded_shadow(
        px + 2.0,
        py + 4.0,
        panel_w,
        panel_h,
        10.0,
        14.0,
        Color::new(0.0, 0.0, 0.0, 0.52),
    );
    draw_rounded_rect(
        px,
        py,
        panel_w,
        panel_h,
        10.0,
        Color::new(0.045, 0.06, 0.09, 0.91),
    );
    draw_rounded_rect(
        px + 1.0,
        py + 1.0,
        panel_w - 2.0,
        28.0,
        8.0,
        Color::new(0.08, 0.115, 0.17, 0.96),
    );
    draw_rounded_rect_lines(
        px,
        py,
        panel_w,
        panel_h,
        10.0,
        1.2,
        Color::new(0.24, 0.44, 0.62, 0.85),
    );

    let cyan = c_hex(56, 189, 248);
    let magenta = c_hex(224, 75, 245);
    let green = c_hex(74, 222, 128);
    let amber = c_hex(245, 176, 65);
    let orange = c_hex(255, 120, 73);
    let red = c_hex(239, 68, 68);
    let ink = c_hex(241, 245, 249);
    let muted = c_hex(156, 173, 194);

    // Header
    draw_text("PROFILER · F3", px + 11.0, py + 19.0, 13.0, ink);
    let fps = if metrics.frame_total_ms > 0.05 {
        1000.0 / metrics.frame_total_ms
    } else {
        0.0
    };
    let fps_col = if fps >= 90.0 {
        green
    } else if fps >= 55.0 {
        amber
    } else {
        red
    };
    draw_text(&format!("{fps:.0} FPS"), px + 118.0, py + 19.0, 13.0, fps_col);
    if !mini {
        let (bn_lbl, bn_col) = bottleneck_tag(&metrics);
        draw_rounded_rect(
            px + 186.0,
            py + 6.0,
            46.0,
            17.0,
            4.0,
            Color::new(bn_col.r * 0.25, bn_col.g * 0.25, bn_col.b * 0.25, 0.95),
        );
        draw_rounded_rect_lines(px + 186.0, py + 6.0, 46.0, 17.0, 4.0, 1.0, bn_col);
        draw_text(bn_lbl, px + 194.0, py + 18.0, 10.5, bn_col);
    }

    // Header buttons
    let close_x = px + panel_w - 28.0;
    if draw_btn(close_x, py + 5.0, 22.0, 19.0, "×", false, red, 12.0, mx, my, clicked) {
        next_open = false;
    }
    let mini_x = close_x - 42.0;
    if draw_btn(
        mini_x,
        py + 5.0,
        38.0,
        19.0,
        if mini { "Max" } else { "Mini" },
        mini,
        cyan,
        10.5,
        mx,
        my,
        clicked,
    ) {
        next_mini = !mini;
    }
    let freeze_x = mini_x - 58.0;
    if draw_btn(
        freeze_x,
        py + 5.0,
        54.0,
        19.0,
        if frozen { "Live" } else { "Figer" },
        frozen,
        amber,
        10.5,
        mx,
        my,
        clicked,
    ) {
        next_frozen = !frozen;
    }

    let mut slices = build_slices(&metrics, tab, node, false);
    PERF_UI.with(|s| {
        let mut st = s.borrow_mut();
        if st.stable_order_key != Some((tab, node)) {
            st.stable_order_key = Some((tab, node));
            st.stable_order.clear();
            st.hover_pops.clear();
            st.sort_cooldown_s = 0.0;
        }
        if !sort_desc {
            st.stable_order.clear();
            st.sort_cooldown_s = 0.0;
        } else {
            if !frozen {
                st.sort_cooldown_s = (st.sort_cooldown_s - dt_s).max(0.0);
            }
            let allow_reorder = !frozen && st.sort_cooldown_s <= 0.0;
            if stabilize_slice_order(&mut slices, &mut st.stable_order, allow_reorder) {
                st.sort_cooldown_s = SORT_REORDER_COOLDOWN_S;
            }
        }
    });
    let total_ms: f64 = slices.iter().map(|s| s.ms.max(0.0)).sum();

    if mini {
        let cx = px + 88.0;
        let cy = py + 114.0;
        let r_in = 36.0;
        let r_out = 72.0;
        let hovered = hit_slice_index(mx, my, cx, cy, r_in, r_out, &slices);
        let slice_pops = PERF_UI.with(|s| {
            let mut st = s.borrow_mut();
            update_hover_pops(&mut st.hover_pops, &slices, hovered, dt_s as f32)
        });
        draw_donut(cx, cy, r_in, r_out, &slices, total_ms, &slice_pops);
        draw_donut_center(cx, cy, &slices, hovered, total_ms, node, ink, muted, true);

        let lx = px + 174.0;
        let mut ly = py + 44.0;
        for (i, s) in slices.iter().take(7).enumerate() {
            let pct = if total_ms > 1e-6 {
                100.0 * s.ms / total_ms
            } else {
                0.0
            };
            let hl = hovered == Some(i);
            draw_rounded_rect(lx, ly, 8.0, 8.0, 2.0, s.color);
            draw_text(
                &format!("{} {:.0}%", clamp_label(s.label, 11), pct),
                lx + 12.0,
                ly + 8.0,
                10.5,
                if hl { ink } else { muted },
            );
            ly += 19.0;
        }
        draw_text(
            &format!("{:.2} ms/fr", metrics.frame_total_ms),
            lx,
            py + panel_h - 14.0,
            11.0,
            ink,
        );
    } else {
        // Control strip
        let ix = px + 10.0;
        let iw = panel_w - 20.0;
        let cy_bar = py + 34.0;
        if draw_btn(ix, cy_bar, 48.0, 21.0, "GPU", tab == PerfTab::Gpu, magenta, 11.0, mx, my, clicked) {
            next_tab = PerfTab::Gpu;
        }
        if draw_btn(ix + 52.0, cy_bar, 48.0, 21.0, "CPU", tab == PerfTab::Cpu, green, 11.0, mx, my, clicked) {
            next_tab = PerfTab::Cpu;
        }
        if draw_btn(ix + 104.0, cy_bar, 64.0, 21.0, "Global", tab == PerfTab::Global, cyan, 11.0, mx, my, clicked) {
            next_tab = PerfTab::Global;
        }

        let sm_x = ix + 206.0;
        if draw_btn(sm_x, cy_bar, 46.0, 21.0, "Moy", smooth == SmoothMode::Ema, cyan, 10.5, mx, my, clicked) {
            next_smooth = SmoothMode::Ema;
        }
        if draw_btn(sm_x + 50.0, cy_bar, 46.0, 21.0, "Inst", smooth == SmoothMode::Instant, cyan, 10.5, mx, my, clicked) {
            next_smooth = SmoothMode::Instant;
        }
        if draw_btn(sm_x + 100.0, cy_bar, 42.0, 21.0, "Pic", smooth == SmoothMode::Peak, amber, 10.5, mx, my, clicked) {
            next_smooth = SmoothMode::Peak;
        }

        let sort_x = px + panel_w - 86.0;
        if draw_btn(
            sort_x,
            cy_bar,
            76.0,
            21.0,
            if sort_desc { "Tri: %" } else { "Tri: Fixe" },
            sort_desc,
            amber,
            10.5,
            mx,
            my,
            clicked,
        ) {
            next_sort = !sort_desc;
        }

        // Breadcrumb row
        let bc_y = py + 60.0;
        let tab_name = match tab {
            PerfTab::Gpu => "GPU",
            PerfTab::Cpu => "CPU",
            PerfTab::Global => "Global",
        };
        if node != DrillNode::Root {
            if draw_btn(ix, bc_y, 76.0, 18.0, "← Retour", false, cyan, 10.5, mx, my, clicked) {
                drill_pop = true;
            }
            draw_text(
                &format!("{tab_name} → {}", node.label()),
                ix + 86.0,
                bc_y + 13.0,
                11.5,
                ink,
            );
        } else {
            let sub = if tab == PerfTab::Gpu && !metrics.gpu.has_gpu_timestamps {
                "En attente des timestamps GPU..."
            } else if tab == PerfTab::Gpu && !metrics.gpu.has_subpass_timestamps {
                "Mode passe (sub-pass indispo)"
            } else {
                "Clic / [1-9] détailler · [0] / clic-droit retour"
            };
            draw_text(&format!("{tab_name} · {sub}"), ix, bc_y + 13.0, 10.5, muted);
        }

        // Main body: donut on left + interactive legend on right
        let body_y = py + 82.0;
        let donut_cx = px + 114.0;
        let donut_cy = body_y + 104.0;
        let r_in = 46.0;
        let r_out = 90.0;

        let donut_hov = hit_slice_index(mx, my, donut_cx, donut_cy, r_in, r_out, &slices);
        let legend_x = px + 226.0;
        let legend_w = panel_w - 236.0;
        let row_h = 22.0_f32;
        let mut legend_hov = None;
        for i in 0..slices.len().min(9) {
            let ry = body_y + i as f32 * row_h;
            if hit(mx, my, legend_x, ry, legend_w, row_h - 1.0) {
                legend_hov = Some(i);
            }
        }
        let hovered = donut_hov.or(legend_hov);

        // Click on center donut goes up one level
        let dist_center = ((mx - donut_cx).powi(2) + (my - donut_cy).powi(2)).sqrt();
        if (clicked && dist_center < r_in - 5.0 && node != DrillNode::Root)
            || (right_clicked && hit(mx, my, px, py, panel_w, panel_h) && node != DrillNode::Root)
        {
            drill_pop = true;
        }
        if clicked && let Some(idx) = hovered && let Some(s) = slices.get(idx) {
            if let Some(target) = s.drill {
                drill_push = Some(target);
            }
        }

        // Keyboard shortcuts 0..=9 (when open & not editing text in F6)
        if !kb_blocked {
            if is_key_pressed(KeyCode::Key0) || is_key_pressed(KeyCode::Kp0) {
                drill_pop = true;
            }
            const NUM_KEYS: [(KeyCode, KeyCode); 9] = [
                (KeyCode::Key1, KeyCode::Kp1),
                (KeyCode::Key2, KeyCode::Kp2),
                (KeyCode::Key3, KeyCode::Kp3),
                (KeyCode::Key4, KeyCode::Kp4),
                (KeyCode::Key5, KeyCode::Kp5),
                (KeyCode::Key6, KeyCode::Kp6),
                (KeyCode::Key7, KeyCode::Kp7),
                (KeyCode::Key8, KeyCode::Kp8),
                (KeyCode::Key9, KeyCode::Kp9),
            ];
            for (i, (k1, k2)) in NUM_KEYS.into_iter().enumerate() {
                if (is_key_pressed(k1) || is_key_pressed(k2))
                    && let Some(s) = slices.get(i)
                    && let Some(target) = s.drill
                {
                    drill_push = Some(target);
                }
            }
        }

        let slice_pops = PERF_UI.with(|s| {
            let mut st = s.borrow_mut();
            update_hover_pops(&mut st.hover_pops, &slices, hovered, dt_s as f32)
        });
        draw_donut(donut_cx, donut_cy, r_in, r_out, &slices, total_ms, &slice_pops);
        draw_donut_center(donut_cx, donut_cy, &slices, hovered, total_ms, node, ink, muted, false);

        // Legend rows
        if slices.is_empty() {
            draw_text("Aucune donnée active", legend_x + 8.0, body_y + 30.0, 12.0, muted);
        } else {
            for (i, s) in slices.iter().take(9).enumerate() {
                let ry = body_y + i as f32 * row_h;
                let is_hov = hovered == Some(i);
                if is_hov {
                    draw_rounded_rect(
                        legend_x,
                        ry,
                        legend_w,
                        row_h - 2.0,
                        4.0,
                        Color::new(s.color.r * 0.25, s.color.g * 0.25, s.color.b * 0.25, 0.90),
                    );
                    draw_rounded_rect_lines(legend_x, ry, legend_w, row_h - 2.0, 4.0, 1.0, s.color);
                } else if i % 2 == 1 {
                    draw_rounded_rect(
                        legend_x,
                        ry,
                        legend_w,
                        row_h - 2.0,
                        3.0,
                        Color::new(1.0, 1.0, 1.0, 0.03),
                    );
                }
                draw_text(&format!("{}", i + 1), legend_x + 5.0, ry + 14.0, 10.5, muted);
                draw_rounded_rect(legend_x + 17.0, ry + 5.0, 10.0, 10.0, 2.0, s.color);
                let suffix = if s.drill.is_some() { " →" } else { "" };
                let name = format!("{}{}", clamp_label(s.label, 21), suffix);
                draw_text(&name, legend_x + 32.0, ry + 14.0, 11.5, if is_hov { ink } else { c_hex(216, 224, 236) });

                let pct = if total_ms > 1e-6 {
                    100.0 * s.ms / total_ms
                } else {
                    0.0
                };
                draw_text(
                    &format!("{:>5.2}ms", s.ms),
                    legend_x + legend_w - 102.0,
                    ry + 14.0,
                    11.0,
                    if is_hov { ink } else { c_hex(202, 214, 228) },
                );
                draw_text(
                    &format!("{:>4.1}%", pct),
                    legend_x + legend_w - 43.0,
                    ry + 14.0,
                    11.0,
                    s.color,
                );
            }
        }

        // Hovered slice detail strip
        if let Some(idx) = hovered && let Some(s) = slices.get(idx) {
            let mut detail = format!("{}", s.label);
            if let Some(dr) = s.draws {
                detail.push_str(&format!(" · {dr}d"));
            }
            if let Some(tr) = s.tris && tr > 0 {
                detail.push_str(&format!(" · {} tris", format_tris(tr)));
            }
            if s.drill.is_some() {
                detail.push_str(" · clic = détailler");
            }
            draw_text(&detail, legend_x + 4.0, body_y + 206.0, 10.5, s.color);
        } else if node == DrillNode::Root && tab == PerfTab::Global {
            let (bn_lbl, bn_col) = bottleneck_tag(&metrics);
            let msg = format!("Facteur limitant principal : {bn_lbl}");
            draw_text(&msg, legend_x + 4.0, body_y + 206.0, 10.5, bn_col);
        }

        // Live A/B Toggles bar
        let tb_y = py + 298.0;
        let tb_gap = 6.0;
        let tb_w = (iw - tb_gap * 4.0) / 5.0;

        let rt_sup = rt_supported();
        let rt_on = rt_sup && rt_reflections_enabled();
        let rt_lbl = if !rt_sup {
            "RT: N/A"
        } else if rt_on {
            "RT: ON"
        } else {
            "RT: OFF"
        };
        if draw_btn(ix, tb_y, tb_w, 22.0, rt_lbl, rt_on, magenta, 10.0, mx, my, clicked) && rt_sup {
            set_rt_reflections_enabled(!rt_on);
        }

        let taa_on = taa_enabled();
        if draw_btn(
            ix + (tb_w + tb_gap),
            tb_y,
            tb_w,
            22.0,
            if taa_on { "TAA: ON" } else { "TAA: OFF" },
            taa_on,
            cyan,
            10.0,
            mx,
            my,
            clicked,
        ) {
            set_taa_enabled(!taa_on);
        }

        let fx_on = lens_effects_enabled();
        if draw_btn(
            ix + (tb_w + tb_gap) * 2.0,
            tb_y,
            tb_w,
            22.0,
            if fx_on { "PostFX: ON" } else { "PostFX: OFF" },
            fx_on,
            c_hex(52, 211, 153),
            10.0,
            mx,
            my,
            clicked,
        ) {
            set_lens_effects_enabled(!fx_on);
        }

        let mir_on = profiler_mirrors_enabled();
        if draw_btn(
            ix + (tb_w + tb_gap) * 3.0,
            tb_y,
            tb_w,
            22.0,
            if mir_on { "Rétros: ON" } else { "Rétros: OFF" },
            mir_on,
            c_hex(44, 224, 208),
            10.0,
            mx,
            my,
            clicked,
        ) {
            set_profiler_mirrors_enabled(!mir_on);
        }

        let pq = particle_quality();
        let pq_lbl = match pq {
            ParticleQuality::Medium => "Part: Moyen",
            ParticleQuality::High => "Part: Haut",
            ParticleQuality::Ultra => "Part: Ultra",
        };
        if draw_btn(
            ix + (tb_w + tb_gap) * 4.0,
            tb_y,
            tb_w,
            22.0,
            pq_lbl,
            true,
            orange,
            10.0,
            mx,
            my,
            clicked,
        ) {
            let next_pq = ParticleQuality::from_index((pq.to_index() + 1) % 3);
            set_particle_quality(next_pq);
        }

        // Scrolling Frametime Sparkline
        let sp_x = ix;
        let sp_y = py + 328.0;
        let sp_w = iw;
        let sp_h = 94.0;
        if clicked && hit(mx, my, sp_x, sp_y, sp_w, sp_h) {
            next_frozen = !frozen;
        }
        draw_rounded_rect(sp_x, sp_y, sp_w, sp_h, 6.0, Color::new(0.025, 0.035, 0.055, 0.96));
        draw_rounded_rect_lines(sp_x, sp_y, sp_w, sp_h, 6.0, 1.0, Color::new(0.18, 0.25, 0.34, 0.85));

        let mut sorted_fr: Vec<f32> = spark_frame.iter().copied().collect();
        sorted_fr.sort_by(f32::total_cmp);
        let p95 = if sorted_fr.is_empty() {
            0.0
        } else {
            sorted_fr[((sorted_fr.len() - 1) * 95) / 100]
        };
        let gpu_now = spark_gpu.back().copied().unwrap_or(0.0);
        let max_ms = sorted_fr
            .last()
            .copied()
            .unwrap_or(16.7)
            .max(20.0)
            .min(50.0);

        draw_text(
            &format!(
                "Frame {:.1}ms  GPU {:.1}ms  p95 {:.1}ms{}",
                metrics.frame_total_ms,
                gpu_now,
                p95,
                if frozen { "  [FIGÉ]" } else { "" }
            ),
            sp_x + 8.0,
            sp_y + 14.0,
            10.5,
            if frozen { amber } else { muted },
        );

        let gx = sp_x + 6.0;
        let gy = sp_y + 20.0;
        let gw = sp_w - 12.0;
        let gh = sp_h - 26.0;
        for (ref_ms, lbl, col) in [
            (8.33_f32, "120", Color::new(0.29, 0.87, 0.50, 0.42)),
            (16.67_f32, "60", Color::new(0.96, 0.69, 0.25, 0.48)),
        ] {
            if ref_ms <= max_ms {
                let ry = gy + gh * (1.0 - (ref_ms / max_ms).clamp(0.0, 1.0));
                draw_line(gx, ry, gx + gw, ry, 1.0, col);
                draw_text(lbl, gx + gw - 24.0, ry - 2.0, 9.5, col);
            }
        }
        if spark_gpu.len() >= 2 {
            let step = gw / (HISTORY_LEN.saturating_sub(1)) as f32;
            let offset = HISTORY_LEN.saturating_sub(spark_gpu.len());
            let pts_gpu: Vec<_> = spark_gpu
                .iter()
                .enumerate()
                .map(|(i, &v)| {
                    super::vec2(
                        gx + (offset + i) as f32 * step,
                        gy + gh * (1.0 - (v / max_ms).clamp(0.0, 1.0)),
                    )
                })
                .collect();
            draw_curve_area(
                &pts_gpu,
                gy + gh,
                Color::new(0.22, 0.74, 0.97, 0.36),
                Color::new(0.22, 0.74, 0.97, 0.04),
            );
            draw_aa_polyline(&pts_gpu, 1.3, Color::new(0.22, 0.74, 0.97, 0.85));
        }
        if spark_frame.len() >= 2 {
            let step = gw / (HISTORY_LEN.saturating_sub(1)) as f32;
            let offset = HISTORY_LEN.saturating_sub(spark_frame.len());
            let pts_fr: Vec<_> = spark_frame
                .iter()
                .enumerate()
                .map(|(i, &v)| {
                    super::vec2(
                        gx + (offset + i) as f32 * step,
                        gy + gh * (1.0 - (v / max_ms).clamp(0.0, 1.0)),
                    )
                })
                .collect();
            draw_aa_polyline(&pts_fr, 1.5, amber);
        }

        // Hardware Footer
        let g = &metrics.gpu;
        let short_gpu = clamp_label(&adapter_info.1, 28);
        let aa_tag = if g.taa_active {
            "TAA".to_owned()
        } else if g.msaa_samples > 1 {
            format!("MSAA {}×", g.msaa_samples)
        } else {
            "AA: OFF".to_owned()
        };
        let hdr_tag = if g.hdr_active { "HDR" } else { "SDR" };
        let footer = format!(
            "{} · {} · {}×{} · {} · {} · {}d {} tris (RT {}d)",
            adapter_info.0,
            short_gpu,
            g.phys_width,
            g.phys_height,
            aa_tag,
            hdr_tag,
            g.main_draws + g.shadow_draws + g.mirror_draws,
            format_tris(g.main_tris + g.shadow_tris + g.mirror_tris),
            g.rt_draws,
        );
        draw_text(&footer, ix, py + panel_h - 11.0, 10.0, muted);
    }

    PERF_UI.with(|s| {
        let mut st = s.borrow_mut();
        if !next_open {
            toggle_open(&mut st, false);
        }
        st.mini = next_mini;
        st.frozen = next_frozen;
        st.sort_desc = next_sort;
        if next_tab != st.tab {
            st.tab = next_tab;
            st.drill_stack.clear();
        }
        st.smooth = next_smooth;
        if drill_pop {
            st.drill_stack.pop();
        }
        if let Some(target) = drill_push {
            st.drill_stack.push(target);
        }
        st.hovered_idx = None;
    });

    is_mouse_over_panel()
}

fn draw_donut(
    cx: f32,
    cy: f32,
    r_inner: f32,
    r_outer: f32,
    slices: &[PerfSlice],
    total_ms: f64,
    slice_pops: &[f32],
) {
    // Empty dark ring track
    draw_ring_arc(
        cx,
        cy,
        r_inner,
        r_outer,
        0.0,
        TAU,
        Color::new(0.11, 0.14, 0.19, 0.90),
    );
    if total_ms <= 1e-6 || slices.is_empty() {
        return;
    }
    let mut angle = -PI * 0.5;
    let sep_col = Color::new(0.04, 0.055, 0.08, 0.95);
    for (i, s) in slices.iter().enumerate() {
        let span = ((s.ms.max(0.0) / total_ms) as f32) * TAU;
        if span <= 0.002 {
            angle += span;
            continue;
        }
        let mid = angle + span * 0.5;
        let pop_t = slice_pops.get(i).copied().unwrap_or(0.0);
        let pop = 7.0 * pop_t;
        let ox = cx + mid.cos() * pop;
        let oy = cy + mid.sin() * pop;
        let ro = r_outer + 2.0 * pop_t;
        draw_ring_arc(ox, oy, r_inner, ro, angle, angle + span, s.color);
        if pop_t > 0.02 {
            draw_ring_arc(
                ox,
                oy,
                ro - 2.0,
                ro + 1.5,
                angle,
                angle + span,
                Color::new(1.0, 1.0, 1.0, 0.92 * pop_t),
            );
        }
        // Thin radial separator at slice start
        let (sin_a, cos_a) = angle.sin_cos();
        draw_line(
            ox + cos_a * r_inner,
            oy + sin_a * r_inner,
            ox + cos_a * ro,
            oy + sin_a * ro,
            1.2,
            sep_col,
        );
        angle += span;
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_donut_center(
    cx: f32,
    cy: f32,
    slices: &[PerfSlice],
    hovered: Option<usize>,
    total_ms: f64,
    node: DrillNode,
    ink: Color,
    muted: Color,
    mini: bool,
) {
    let f_big = if mini { 13.0 } else { 15.0 };
    let f_sm = if mini { 9.5 } else { 10.5 };
    let draw_centered = |txt: &str, y: f32, fsz: f32, col: Color| {
        let w = super::measure_text(txt, None, fsz as u16, 1.0).width;
        draw_text(txt, cx - w * 0.5, y, fsz, col);
    };
    if let Some(idx) = hovered && let Some(s) = slices.get(idx) {
        let pct = if total_ms > 1e-6 {
            100.0 * s.ms / total_ms
        } else {
            0.0
        };
        draw_centered(&format!("{:.2}ms", s.ms), cy - 2.0, f_big, ink);
        draw_centered(&format!("{pct:.1}%"), cy + 12.0, f_sm, s.color);
        if !mini && s.drill.is_some() {
            draw_centered("clic = +", cy + 25.0, 9.5, muted);
        }
    } else {
        draw_centered(&format!("{total_ms:.2}ms"), cy - 2.0, f_big, ink);
        let owned_sub;
        let sub = if node == DrillNode::Root {
            "total"
        } else {
            owned_sub = clamp_label(node.label(), 11);
            owned_sub.as_str()
        };
        draw_centered(sub, cy + 12.0, f_sm, muted);
    }
}

/// Captures automated verification screenshots when `CMR2_PERF_UI_REVIEW=<dir>` is set.
/// Returns `true` when all shots are complete and the app should exit cleanly.
#[cfg(not(feature = "demo"))]
pub(crate) fn maybe_capture_review(readback: impl FnOnce() -> super::Image) -> bool {
    let action = PERF_UI.with(|s| {
        let mut st = s.borrow_mut();
        let Some(rev) = &mut st.review else {
            return None;
        };
        let (target_frame, filename, next_action) = match rev.captured {
            0 => (30, "01_gpu_root.png", Some(1)),
            1 => (36, "02_gpu_drilldown_rt.png", Some(2)),
            2 => (42, "03_gpu_drilldown_postfx.png", Some(3)),
            3 => (48, "04_cpu_root.png", Some(4)),
            4 => (54, "05_global.png", Some(5)),
            _ => return Some((None, true)),
        };
        if rev.frame >= target_frame {
            let path = rev.dir.join(filename);
            let _ = std::fs::create_dir_all(&rev.dir);
            let frame_num = rev.frame;
            let captured_next = next_action.unwrap_or(5);
            rev.captured = captured_next;
            let done = captured_next >= 5;
            let gpu_rt = st.ema.gpu.rt_total_ms();
            let gpu_tot = st.ema.gpu.total_gpu_ms();
            let has_ts = st.ema.gpu.has_gpu_timestamps;
            let has_sub = st.ema.gpu.has_subpass_timestamps;
            eprintln!(
                "[PERF_UI_REVIEW] captured {filename} (frame={frame_num} has_ts={has_ts} has_sub={has_sub} gpu_total={gpu_tot:.3}ms rt_total={gpu_rt:.3}ms)"
            );
            // Prepare next view for subsequent shot
            match captured_next {
                1 => {
                    st.tab = PerfTab::Gpu;
                    st.drill_stack = vec![DrillNode::GpuRayTracing];
                }
                2 => {
                    st.tab = PerfTab::Gpu;
                    st.drill_stack = vec![DrillNode::GpuPostFx];
                }
                3 => {
                    st.tab = PerfTab::Cpu;
                    st.drill_stack.clear();
                }
                4 => {
                    st.tab = PerfTab::Global;
                    st.drill_stack.clear();
                }
                _ => {}
            }
            st.skip_next_frame_sample = true;
            return Some((Some(path), done));
        }
        None
    });
    if let Some((maybe_path, done)) = action {
        if let Some(path) = maybe_path {
            let img = readback();
            img.export_png(&path.to_string_lossy());
        }
        return done;
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_metrics() -> FrameMetrics {
        FrameMetrics {
            frame_total_ms: 8.0,
            poll_ms: 2.0,
            flush_submit_ms: 0.6,
            present_wait_ms: 5.4,
            drive: CpuDriveSample {
                physics_ms: 0.5,
                particles_cpu_ms: 0.2,
                cloth_ms: 0.1,
                audio_ms: 0.3,
                render_shadows_ms: 0.2,
                render_mirrors_ms: 0.2,
                render_scene_ms: 0.3,
                render_ui_ms: 0.1,
                physics_steps: 1,
                particles_alive: 120,
            },
            gpu: GpuProfileStats {
                has_gpu_timestamps: true,
                has_subpass_timestamps: true,
                sky_lut_ms: 0.1,
                shadow_c0_ms: 0.4,
                shadow_c1_ms: 0.2,
                shadow_headlight_ms: 0.0,
                mirrors_ms: 0.3,
                main_3d_ms: 2.5,
                rt_vehicle_ms: 0.7,
                rt_terrain_ms: 0.2,
                rt_scenery_ms: 0.1,
                rt_other_ms: 0.0,
                main_sky_ms: 0.2,
                main_terrain_ms: 0.5,
                main_scenery_ms: 0.4,
                main_vehicle_ms: 0.2,
                main_effects_ms: 0.1,
                main_particles_ms: 0.1,
                main_other_ms: 0.0,
                post_process_ms: 0.95,
                post_taa_ms: 0.15,
                post_depth_ms: 0.1,
                post_eye_adapt_ms: 0.1,
                post_bloom_ms: 0.2,
                post_lens_flare_ms: 0.2,
                post_scene_spatial_ms: 0.2,
                tonemap_ms: 0.2,
                ui2d_ms: 0.1,
                blit_ms: 0.1,
                particles_compute_ms: 0.15,
                ..Default::default()
            },
        }
    }

    #[test]
    fn gpu_root_slices_sum_matches_total_gpu_ms() {
        let m = sample_metrics();
        let slices = build_slices(&m, PerfTab::Gpu, DrillNode::Root, true);
        let sum: f64 = slices.iter().map(|s| s.ms).sum();
        assert!((sum - m.gpu.total_gpu_ms()).abs() < 1e-6);
        assert!(slices.iter().any(|s| s.id == "rt" && s.drill == Some(DrillNode::GpuRayTracing)));
    }

    #[test]
    fn gpu_drilldowns_match_parent_slice_totals() {
        let m = sample_metrics();
        let rt = build_slices(&m, PerfTab::Gpu, DrillNode::GpuRayTracing, true);
        let rt_sum: f64 = rt.iter().map(|s| s.ms).sum();
        assert!((rt_sum - m.gpu.rt_total_ms()).abs() < 1e-6);

        let post = build_slices(&m, PerfTab::Gpu, DrillNode::GpuPostFx, false);
        let post_sum: f64 = post.iter().map(|s| s.ms).sum();
        assert!((post_sum - (m.gpu.post_process_ms + m.gpu.tonemap_ms)).abs() < 1e-6);
    }

    #[test]
    fn gpu_fallback_without_subpass_timestamps_emits_main3d_global() {
        let mut m = sample_metrics();
        m.gpu.has_subpass_timestamps = false;
        let slices = build_slices(&m, PerfTab::Gpu, DrillNode::Root, true);
        assert!(slices.iter().any(|s| s.id == "main3d"));
        assert!(!slices.iter().any(|s| s.id == "rt"));
    }

    #[test]
    fn cpu_root_and_drilldowns_sum_cleanly() {
        let m = sample_metrics();
        let slices = build_slices(&m, PerfTab::Cpu, DrillNode::Root, false);
        let sum: f64 = slices.iter().map(|s| s.ms).sum();
        assert!((sum - (m.poll_ms + m.flush_submit_ms + m.present_wait_ms)).abs() < 1e-6);
    }

    #[test]
    fn hit_slice_index_handles_angles_and_radii() {
        let slices = [
            PerfSlice {
                id: "a",
                label: "A",
                ms: 1.0,
                color: c_hex(255, 0, 0),
                draws: None,
                tris: None,
                drill: None,
            },
            PerfSlice {
                id: "b",
                label: "B",
                ms: 3.0,
                color: c_hex(0, 255, 0),
                draws: None,
                tris: None,
                drill: None,
            },
        ];
        // Slice A occupies 0..PI/2 from 12 o'clock (top-right quadrant)
        assert_eq!(hit_slice_index(120.0, 60.0, 100.0, 100.0, 30.0, 70.0, &slices), Some(0));
        // Slice B occupies the rest (e.g. bottom-left quadrant)
        assert_eq!(hit_slice_index(60.0, 120.0, 100.0, 100.0, 30.0, 70.0, &slices), Some(1));
        // Center hole -> None
        assert_eq!(hit_slice_index(100.0, 100.0, 100.0, 100.0, 30.0, 70.0, &slices), None);
        // Outside ring -> None
        assert_eq!(hit_slice_index(200.0, 100.0, 100.0, 100.0, 30.0, 70.0, &slices), None);
    }

    #[test]
    fn peak_metrics_takes_max_over_history() {
        let mut h = VecDeque::new();
        let mut a = sample_metrics();
        a.gpu.rt_vehicle_ms = 0.5;
        let mut b = sample_metrics();
        b.gpu.rt_vehicle_ms = 1.9;
        h.push_back(a);
        h.push_back(b);
        let p = peak_metrics(&h, &a);
        assert!((p.gpu.rt_vehicle_ms - 1.9).abs() < 1e-9);
    }

    #[test]
    fn double_ema_is_framerate_independent_and_attenuates_spikes() {
        let mut base = sample_metrics();
        base.gpu.main_terrain_ms = 1.0;
        let mut target = base;
        target.gpu.main_terrain_ms = 5.0;

        let mut fast_60 = base;
        let mut slow_60 = base;
        let a60 = exp_alpha(1.0 / 60.0, EMA_STAGE_TAU_S);
        for _ in 0..2 {
            blend_metrics(&mut fast_60, &target, a60);
            blend_metrics(&mut slow_60, &fast_60, a60);
        }

        let mut fast_120 = base;
        let mut slow_120 = base;
        let a120 = exp_alpha(1.0 / 120.0, EMA_STAGE_TAU_S);
        for _ in 0..4 {
            blend_metrics(&mut fast_120, &target, a120);
            blend_metrics(&mut slow_120, &fast_120, a120);
        }

        assert!(
            (slow_60.gpu.main_terrain_ms - slow_120.gpu.main_terrain_ms).abs() < 0.005,
            "60Hz={:.5} vs 120Hz={:.5}",
            slow_60.gpu.main_terrain_ms,
            slow_120.gpu.main_terrain_ms
        );

        let mut spike = base;
        spike.gpu.main_terrain_ms = 11.0; // +10ms 1-frame spike
        let mut f_sp = base;
        let mut s_sp = base;
        blend_metrics(&mut f_sp, &spike, a120);
        blend_metrics(&mut s_sp, &f_sp, a120);
        let delta = s_sp.gpu.main_terrain_ms - base.gpu.main_terrain_ms;
        assert!(delta >= 0.0 && delta < 0.3, "spike delta too large: {delta}");
    }

    #[test]
    fn sort_hysteresis_prevents_close_swaps_and_allows_clear_overtakes() {
        let mk = |id: &'static str, ms: f64| PerfSlice {
            id,
            label: id,
            ms,
            color: c_hex(100, 100, 255),
            draws: None,
            tris: None,
            drill: None,
        };
        let mut stable = Vec::new();
        let mut initial = vec![mk("a", 1.00), mk("b", 0.90), mk("c", 0.02)];
        assert!(!stabilize_slice_order(&mut initial, &mut stable, true));
        assert_eq!(stable, vec!["a", "b", "c"]);

        // Close jitter (1.08 vs 1.00 and 0.07 vs 0.90 -> b vs c no; simulate 0.02 vs 0.07)
        let mut close = vec![mk("a", 1.00), mk("b", 1.08)];
        assert!(!stabilize_slice_order(&mut close, &mut stable, true));
        assert_eq!(close.iter().map(|s| s.id).collect::<Vec<_>>(), vec!["a", "b"]);

        let mut stable_small = vec!["x", "y"];
        let mut close_small = vec![mk("x", 0.02), mk("y", 0.07)];
        assert!(!stabilize_slice_order(&mut close_small, &mut stable_small, true));
        assert_eq!(close_small.iter().map(|s| s.id).collect::<Vec<_>>(), vec!["x", "y"]);

        // Clear overtake blocked when allow_reorder == false
        let mut overtake_blocked = vec![mk("a", 1.00), mk("b", 1.30)];
        assert!(!stabilize_slice_order(&mut overtake_blocked, &mut stable, false));
        assert_eq!(
            overtake_blocked.iter().map(|s| s.id).collect::<Vec<_>>(),
            vec!["a", "b"]
        );

        // Clear overtake succeeds when allow_reorder == true
        let mut overtake = vec![mk("a", 1.00), mk("b", 1.30)];
        assert!(stabilize_slice_order(&mut overtake, &mut stable, true));
        assert_eq!(overtake.iter().map(|s| s.id).collect::<Vec<_>>(), vec!["b", "a"]);
    }

    #[test]
    fn peak_decay_rises_immediately_and_eases_downward() {
        let mut disp = sample_metrics();
        disp.gpu.rt_vehicle_ms = 1.0;

        let mut high = disp;
        high.gpu.rt_vehicle_ms = 4.0;
        let decay = exp_alpha(1.0 / 60.0, PEAK_DECAY_TAU_S);
        blend_peak_metrics(&mut disp, &high, decay);
        assert!((disp.gpu.rt_vehicle_ms - 4.0).abs() < 1e-9);

        let mut low = disp;
        low.gpu.rt_vehicle_ms = 1.0;
        blend_peak_metrics(&mut disp, &low, decay);
        assert!(disp.gpu.rt_vehicle_ms < 4.0 && disp.gpu.rt_vehicle_ms > 3.5);
    }
}
