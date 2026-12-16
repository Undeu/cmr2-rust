use super::super::types::{HdrConfig, HdrMode, HdrStatus};
use super::GpuState;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum EnvHdrModeOverride {
    Auto,
    ForceOn,
    ForceOff,
}

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct EnvHdrOverrides {
    mode: Option<EnvHdrModeOverride>,
    peak_nits: Option<f32>,
    paper_white_nits: Option<f32>,
    ui_nits: Option<f32>,
}

pub(super) fn read_env_hdr_overrides() -> EnvHdrOverrides {
    let mode = std::env::var("CMR2_HDR")
        .ok()
        .and_then(|raw| match raw.trim().to_ascii_lowercase().as_str() {
            "0" | "off" | "false" => Some(EnvHdrModeOverride::ForceOff),
            "1" | "on" | "true" => Some(EnvHdrModeOverride::ForceOn),
            "auto" => Some(EnvHdrModeOverride::Auto),
            _ => None,
        });
    let parse_nits = |name: &str, lo: f32, hi: f32| -> Option<f32> {
        std::env::var(name)
            .ok()
            .and_then(|s| s.trim().parse::<f32>().ok())
            .filter(|v| v.is_finite() && *v > 0.0)
            .map(|v| v.clamp(lo, hi))
    };
    EnvHdrOverrides {
        mode,
        peak_nits: parse_nits("CMR2_HDR_PEAK", 250.0, 2000.0),
        paper_white_nits: parse_nits("CMR2_HDR_PAPER_WHITE", 80.0, 480.0),
        ui_nits: parse_nits("CMR2_HDR_UI_NITS", 80.0, 480.0),
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct DisplayHdrProbe {
    pub(super) hdr_supported: bool,
    pub(super) display_hdr_enabled: bool,
    pub(super) detected_peak_nits: f32,
    pub(super) detected_sdr_white_nits: f32,
}

pub(super) fn probe_display_hdr(surface: &wgpu::Surface<'_>, adapter: &wgpu::Adapter) -> DisplayHdrProbe {
    let caps = surface.get_capabilities(adapter);
    let hdr_supported = caps
        .color_spaces(wgpu::TextureFormat::Rgba16Float)
        .contains(wgpu::SurfaceColorSpaces::EXTENDED_SRGB_LINEAR);
    let info = surface.display_hdr_info(adapter);
    let display_hdr_enabled = info.coarse.and_then(|c| c.high_dynamic_range) == Some(true);
    let detected_peak_nits = info
        .luminance
        .and_then(|l| l.max_nits)
        .filter(|v| v.is_finite() && *v > 0.0)
        .map(|v| v.clamp(250.0, 2000.0))
        .unwrap_or(400.0);
    let detected_sdr_white_nits = info
        .luminance
        .and_then(|l| l.sdr_white_nits)
        .filter(|v| v.is_finite() && *v > 0.0)
        .map(|v| v.clamp(80.0, 480.0))
        .unwrap_or(200.0);
    DisplayHdrProbe {
        hdr_supported,
        display_hdr_enabled,
        detected_peak_nits,
        detected_sdr_white_nits,
    }
}

pub(super) fn resolve_hdr_state(
    config: HdrConfig,
    probe: DisplayHdrProbe,
    env: EnvHdrOverrides,
) -> (bool, f32, f32, f32) {
    let want_hdr = match env.mode {
        Some(EnvHdrModeOverride::ForceOff) => false,
        Some(EnvHdrModeOverride::ForceOn) => {
            if !probe.hdr_supported {
                eprintln!("CMR2_HDR=1 demandé mais scRGB Rgba16Float non supporté, repli SDR");
            }
            probe.hdr_supported
        }
        Some(EnvHdrModeOverride::Auto) => probe.hdr_supported && probe.display_hdr_enabled,
        None => match config.mode {
            HdrMode::Off => false,
            HdrMode::Auto => probe.hdr_supported && probe.display_hdr_enabled,
        },
    };
    let peak_nits = env
        .peak_nits
        .or(config.peak_nits)
        .unwrap_or(probe.detected_peak_nits)
        .clamp(250.0, 2000.0);
    let scene_white_nits = env
        .paper_white_nits
        .or(config.scene_paper_white_nits)
        .unwrap_or(probe.detected_sdr_white_nits)
        .clamp(80.0, 480.0);
    let ui_white_nits = env
        .ui_nits
        .or(config.ui_paper_white_nits)
        .unwrap_or(scene_white_nits)
        .clamp(80.0, 480.0);
    (want_hdr, peak_nits, scene_white_nits, ui_white_nits)
}

pub(super) fn select_present_mode(available: &[wgpu::PresentMode]) -> wgpu::PresentMode {
    let requested = std::env::var("CMR2_PRESENT_MODE")
        .ok()
        .map(|s| s.trim().to_ascii_lowercase());
    let desired = match requested.as_deref() {
        Some("mailbox") => wgpu::PresentMode::Mailbox,
        Some("immediate") => wgpu::PresentMode::Immediate,
        Some("fifo") | None => wgpu::PresentMode::Fifo,
        Some(other) => {
            eprintln!("CMR2_PRESENT_MODE inconnu ({other}), repli sur Fifo");
            wgpu::PresentMode::Fifo
        }
    };
    if available.contains(&desired) {
        return desired;
    }
    if available.contains(&wgpu::PresentMode::Fifo) {
        return wgpu::PresentMode::Fifo;
    }
    available
        .first()
        .copied()
        .unwrap_or(wgpu::PresentMode::Fifo)
}


impl GpuState {
    pub(super) fn reconfigure_output(&mut self, hdr_active: bool) {
        if self.surface_config.width == 0 || self.surface_config.height == 0 {
            return;
        }
        self.output_hdr_active = hdr_active;
        self.output_format = if hdr_active {
            wgpu::TextureFormat::Rgba16Float
        } else {
            wgpu::TextureFormat::Rgba8Unorm
        };
        self.surface_config.format = if hdr_active {
            wgpu::TextureFormat::Rgba16Float
        } else {
            self.sdr_swapchain_format
        };
        self.surface_config.color_space = if hdr_active {
            wgpu::SurfaceColorSpace::ExtendedSrgbLinear
        } else {
            wgpu::SurfaceColorSpace::Srgb
        };
        self.surface.configure(&self.device, &self.surface_config);
        self.targets = Self::create_offscreen_targets(
            &self.device,
            &self.queue,
            &self.depth_resolve_layout,
            &self.depth_resolve_uniform_buf,
            &self.eye_adapt_layout,
            &self.eye_adapt_uniform_buf,
            &self.bloom_layout,
            &self.lens_flare_layout,
            &self.lens_uniform_buf,
            &self.lens_dirt_view,
            &self.scene_post_layout,
            &self.scene_post_uniform_buf,
            &self.tonemap_layout,
            &self.tonemap_uniform_buf,
            &self.blit_layout,
            &self.sampler_linear_clamp,
            &self.sampler_nearest_clamp,
            self.surface_config.width,
            self.surface_config.height,
            self.hdr_msaa_samples,
            self.output_format,
        );
        self.prev_camera_vp = None;
        self.exposure_needs_reset = true;
        self.main_color_initialized = false;
    }

    pub fn set_hdr_config(&mut self, config: HdrConfig) {
        if !self.passes.is_empty() {
            self.flush_passes();
        }
        self.display_hdr_config = config;
        let probe = probe_display_hdr(&self.surface, &self.adapter);
        self.hdr_supported = probe.hdr_supported;
        self.display_hdr_enabled = probe.display_hdr_enabled;
        self.detected_peak_nits = probe.detected_peak_nits;
        self.detected_sdr_white_nits = probe.detected_sdr_white_nits;

        let env_hdr = read_env_hdr_overrides();
        let (want_hdr, peak_nits, scene_white_nits, ui_white_nits) =
            resolve_hdr_state(config, probe, env_hdr);
        self.effective_peak_nits = peak_nits;
        self.effective_scene_paper_white_nits = scene_white_nits;
        self.effective_ui_paper_white_nits = ui_white_nits;
        self.scene_paper_white_scale = scene_white_nits / 80.0;
        self.ui_paper_white_scale = ui_white_nits / 80.0;
        self.peak_ratio = (peak_nits / scene_white_nits).max(1.0);

        if want_hdr != self.output_hdr_active {
            self.reconfigure_output(want_hdr);
        }
        self.upload_tonemap_uniforms([0.0; 4], [0.0; 4]);
    }

    #[allow(dead_code)]
    pub fn hdr_status(&self) -> HdrStatus {
        HdrStatus {
            supported: self.hdr_supported,
            display_hdr_enabled: self.display_hdr_enabled,
            active: self.output_hdr_active,
            detected_peak_nits: self.detected_peak_nits,
            detected_sdr_white_nits: self.detected_sdr_white_nits,
            effective_peak_nits: self.effective_peak_nits,
            effective_scene_paper_white_nits: self.effective_scene_paper_white_nits,
            effective_ui_paper_white_nits: self.effective_ui_paper_white_nits,
        }
    }
}
