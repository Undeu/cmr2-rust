use std::sync::Arc;

pub use glam::*;

#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Color {
    pub r: f32,
    pub g: f32,
    pub b: f32,
    pub a: f32,
}

impl Color {
    pub const fn new(r: f32, g: f32, b: f32, a: f32) -> Self {
        Self { r, g, b, a }
    }

    pub const fn from_rgba(r: u8, g: u8, b: u8, a: u8) -> Self {
        Self {
            r: r as f32 / 255.0,
            g: g as f32 / 255.0,
            b: b as f32 / 255.0,
            a: a as f32 / 255.0,
        }
    }

    pub fn to_u8_array(self) -> [u8; 4] {
        [
            (self.r.clamp(0.0, 1.0) * 255.0).round() as u8,
            (self.g.clamp(0.0, 1.0) * 255.0).round() as u8,
            (self.b.clamp(0.0, 1.0) * 255.0).round() as u8,
            (self.a.clamp(0.0, 1.0) * 255.0).round() as u8,
        ]
    }
}

#[macro_export]
macro_rules! color_u8 {
    ($r:expr, $g:expr, $b:expr, $a:expr) => {
        $crate::gfx::Color::new(
            $r as f32 / 255.0,
            $g as f32 / 255.0,
            $b as f32 / 255.0,
            $a as f32 / 255.0,
        )
    };
}

pub const WHITE: Color = Color::new(1.0, 1.0, 1.0, 1.0);
pub const BLACK: Color = Color::new(0.0, 0.0, 0.0, 1.0);
pub const RED: Color = Color::new(0.90, 0.16, 0.22, 1.0);
pub const GREEN: Color = Color::new(0.0, 0.89, 0.19, 1.0);
pub const BLUE: Color = Color::new(0.0, 0.47, 0.95, 1.0);
pub const YELLOW: Color = Color::new(0.99, 0.98, 0.0, 1.0);
pub const MAGENTA: Color = Color::new(1.0, 0.0, 1.0, 1.0);
pub const GRAY: Color = Color::new(0.51, 0.51, 0.51, 1.0);
pub const ORANGE: Color = Color::new(1.0, 0.63, 0.0, 1.0);
pub const SKYBLUE: Color = Color::new(0.40, 0.75, 1.0, 1.0);
pub const PINK: Color = Color::new(1.0, 0.43, 0.76, 1.0);
pub const GOLD: Color = Color::new(1.0, 0.80, 0.0, 1.0);
pub const BLANK: Color = Color::new(0.0, 0.0, 0.0, 0.0);

#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Rect {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
}

impl Rect {
    pub const fn new(x: f32, y: f32, w: f32, h: f32) -> Self {
        Self { x, y, w, h }
    }

    pub fn right(&self) -> f32 {
        self.x + self.w
    }

    pub fn bottom(&self) -> f32 {
        self.y + self.h
    }

    pub fn center(&self) -> Vec2 {
        vec2(self.x + self.w * 0.5, self.y + self.h * 0.5)
    }

    pub fn size(&self) -> Vec2 {
        vec2(self.w, self.h)
    }

    pub fn contains(&self, point: Vec2) -> bool {
        point.x >= self.x && point.x < self.x + self.w && point.y >= self.y && point.y < self.y + self.h
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, bytemuck::Pod, bytemuck::Zeroable)]
pub struct SkyLutUniforms {
    /// xyz = sun_dir_true, w = solar_scale (0.0 if inactive)
    pub sun_dir_scale: [f32; 4],
    /// xyz = moon_dir_true, w = lunar_scale (0.0 if inactive)
    pub moon_dir_scale: [f32; 4],
    /// xyz = rayleigh_s, w = r_cam
    pub rayleigh_r_cam: [f32; 4],
    /// xyz = mie_s, w = mie_g
    pub mie_s_g: [f32; 4],
    /// xyz = mie_e, w = overcast
    pub mie_e_overcast: [f32; 4],
    /// xyz = ozone_a, w = day_factor
    pub ozone_day_factor: [f32; 4],
    pub airglow_horizon: [f32; 4],
    pub airglow_zenith: [f32; 4],
    pub overcast_horizon: [f32; 4],
    pub overcast_zenith: [f32; 4],
    pub ground_nadir: [f32; 4],
    pub lunar_tint: [f32; 4],
}

#[derive(Clone, Debug)]
pub struct Image {
    pub bytes: Vec<u8>,
    pub width: u16,
    pub height: u16,
}

impl Image {
    pub fn gen_image_color(width: u16, height: u16, color: Color) -> Self {
        let rgba = color.to_u8_array();
        let count = usize::from(width) * usize::from(height);
        let mut bytes = Vec::with_capacity(count * 4);
        for _ in 0..count {
            bytes.extend_from_slice(&rgba);
        }
        Self {
            bytes,
            width,
            height,
        }
    }

    pub fn from_file_with_format(bytes: &[u8], _format: Option<()>) -> Result<Self, String> {
        let img = image::load_from_memory(bytes)
            .map_err(|e| format!("Décodage image impossible : {e}"))?
            .to_rgba8();
        let width = u16::try_from(img.width()).map_err(|_| "Largeur image > 65535".to_owned())?;
        let height = u16::try_from(img.height()).map_err(|_| "Hauteur image > 65535".to_owned())?;
        Ok(Self {
            bytes: img.into_raw(),
            width,
            height,
        })
    }

    pub fn get_pixel(&self, x: u32, y: u32) -> Color {
        let idx = ((y as usize) * usize::from(self.width) + (x as usize)) * 4;
        if let Some(px) = self.bytes.get(idx..idx + 4) {
            Color::from_rgba(px[0], px[1], px[2], px[3])
        } else {
            BLANK
        }
    }

    pub fn set_pixel(&mut self, x: u32, y: u32, color: Color) {
        let idx = ((y as usize) * usize::from(self.width) + (x as usize)) * 4;
        if let Some(px) = self.bytes.get_mut(idx..idx + 4) {
            px.copy_from_slice(&color.to_u8_array());
        }
    }

    pub fn export_png(&self, path: &str) {
        let Some(img) = image::RgbaImage::from_raw(
            u32::from(self.width),
            u32::from(self.height),
            self.bytes.clone(),
        ) else {
            eprintln!("Export PNG impossible ({path}) : tampon invalide");
            return;
        };
        if let Err(err) = img.save(path) {
            eprintln!("Export PNG impossible ({path}) : {err}");
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Vertex {
    pub position: Vec3,
    pub uv: Vec2,
    pub color: [u8; 4],
    pub aux: Vec4,
    pub normal: Vec3,
}

impl Vertex {
    pub fn new2(position: Vec3, uv: Vec2, color: Color) -> Self {
        Self {
            position,
            uv,
            color: color.to_u8_array(),
            aux: Vec4::ZERO,
            normal: Vec3::ZERO,
        }
    }

    pub fn lit(position: Vec3, uv: Vec2, color: Color, normal: Vec3) -> Self {
        Self {
            position,
            uv,
            color: color.to_u8_array(),
            aux: Vec4::ZERO,
            normal,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, bytemuck::Pod, bytemuck::Zeroable)]
pub struct SkyCelestialUniforms {
    /// xyz = true unit sun dir, w = sin(sun_angular_radius_rad)
    pub sun_dir_sin_rad: [f32; 4],
    /// xyz = true unit moon dir, w = sin(moon_angular_radius_rad)
    pub moon_dir_sin_rad: [f32; 4],
    /// xyz = selenographic right axis, w = moon_illumination_factor (opposition curve)
    pub moon_right: [f32; 4],
    /// xyz = selenographic north axis, w = moon_phase_fraction (0..1)
    pub moon_up: [f32; 4],
    /// rgb = linear sunlit moon surface radiance, w = earthshine_strength
    pub moon_radiance: [f32; 4],
    /// x = milky_way_clarity, y = extinction_zenith_k, z = star_radiance_scale, w = twinkle_time
    pub celestial_params: [f32; 4],
    pub j2000_row0: [f32; 4],
    pub j2000_row1: [f32; 4],
    pub j2000_row2: [f32; 4],
    pub gal_row0: [f32; 4],
    pub gal_row1: [f32; 4],
    pub gal_row2: [f32; 4],
    /// xy = physical viewport px, zw = reserved
    pub viewport_and_flags: [f32; 4],
}

#[derive(Clone, Copy, Debug)]
pub struct LightingParams {
    pub sun_dir: Vec3,
    pub sun_intensity: f32,
    pub sun_color: Vec3,
    pub shadow_strength: f32,
    pub sky_ambient: Vec3,
    pub ground_ambient: Vec3,
    pub fog_color: Vec3,
    pub sky_zenith: Vec3,
    pub sky_horizon: Vec3,
    pub sun_disc_alpha: f32,
    pub light_vp: [Mat4; 2],
    pub csm_texel_size: [f32; 2],
    pub terrain_wetness: f32,
    pub atmosphere_enabled: bool,
    pub overcast: f32,
    pub aerial_rayleigh: Vec3,
    pub base_altitude_y: f32,
    pub aerial_mie: f32,
    pub aerosol_falloff: f32,
    pub mie_g: f32,
    pub mie_sun_boost: f32,
    pub sun_disc_radiance: Vec3,
    pub cloud_coverage: f32,
    pub cloud_time: f32,
    pub volumetric_strength: f32,
    pub aerial_mie_high: f32,
    pub aerosol_falloff_high: f32,
    pub car_headlight_l_pos: Vec3,
    pub car_headlight_l_intensity: f32,
    pub car_headlight_l_dir: Vec3,
    pub car_headlight_range: f32,
    pub car_headlight_r_pos: Vec3,
    pub car_headlight_r_intensity: f32,
    pub car_headlight_r_dir: Vec3,
    pub car_high_beam: f32,
    pub car_light_right: Vec3,
    pub car_light_aux: f32,
    pub car_light_up: Vec3,
    pub car_light_scatter: f32,
    pub car_taillight_l_pos: Vec3,
    pub car_taillight_l_intensity: f32,
    pub car_taillight_r_pos: Vec3,
    pub car_taillight_r_intensity: f32,
    pub car_reverse_pos: Vec3,
    pub car_reverse_intensity: f32,
    pub headlight_shadow_vp: Mat4,
    pub headlight_shadow_active: bool,
    pub car_bounce_pos: Vec3,
    pub car_bounce_radius: f32,
    pub car_bounce_color: Vec3,
    pub car_bounce_strength: f32,
    pub car_flame_light_pos: Vec3,
    pub car_flame_light_radius: f32,
    pub car_flame_light_color: Vec3,
    pub car_flame_light_intensity: f32,
    pub car_spark_light_pos: Vec3,
    pub car_spark_light_radius: f32,
    pub car_spark_light_color: Vec3,
    pub car_spark_light_intensity: f32,
}

impl Default for LightingParams {
    fn default() -> Self {
        Self {
            sun_dir: vec3(-0.38, 0.84, 0.36).normalize(),
            sun_intensity: 0.72,
            sun_color: vec3(1.00, 0.96, 0.88),
            shadow_strength: 0.0,
            sky_ambient: vec3(0.36, 0.41, 0.47),
            ground_ambient: vec3(0.24, 0.23, 0.20),
            fog_color: vec3(0.42, 0.52, 0.55),
            sky_zenith: vec3(0.016, 0.238, 1.0),
            sky_horizon: vec3(0.546, 0.831, 1.0),
            sun_disc_alpha: 1.0,
            light_vp: [Mat4::IDENTITY; 2],
            csm_texel_size: [0.0; 2],
            terrain_wetness: 0.0,
            atmosphere_enabled: false,
            overcast: 0.0,
            aerial_rayleigh: Vec3::ZERO,
            base_altitude_y: 0.0,
            aerial_mie: 0.0,
            aerosol_falloff: 0.01,
            mie_g: 0.78,
            mie_sun_boost: 0.0,
            sun_disc_radiance: Vec3::ZERO,
            cloud_coverage: 0.0,
            cloud_time: 0.0,
            volumetric_strength: 0.0,
            aerial_mie_high: 0.0,
            aerosol_falloff_high: 1.0 / 1400.0,
            car_headlight_l_pos: Vec3::ZERO,
            car_headlight_l_intensity: 0.0,
            car_headlight_l_dir: Vec3::Z,
            car_headlight_range: 85.0,
            car_headlight_r_pos: Vec3::ZERO,
            car_headlight_r_intensity: 0.0,
            car_headlight_r_dir: Vec3::Z,
            car_high_beam: 0.0,
            car_light_right: Vec3::NEG_X,
            car_light_aux: 0.0,
            car_light_up: Vec3::Y,
            car_light_scatter: 0.0,
            car_taillight_l_pos: Vec3::ZERO,
            car_taillight_l_intensity: 0.0,
            car_taillight_r_pos: Vec3::ZERO,
            car_taillight_r_intensity: 0.0,
            car_reverse_pos: Vec3::ZERO,
            car_reverse_intensity: 0.0,
            headlight_shadow_vp: Mat4::IDENTITY,
            headlight_shadow_active: false,
            car_bounce_pos: Vec3::ZERO,
            car_bounce_radius: 16.0,
            car_bounce_color: Vec3::ZERO,
            car_bounce_strength: 0.0,
            car_flame_light_pos: Vec3::ZERO,
            car_flame_light_radius: 6.5,
            car_flame_light_color: Vec3::ZERO,
            car_flame_light_intensity: 0.0,
            car_spark_light_pos: Vec3::ZERO,
            car_spark_light_radius: 4.2,
            car_spark_light_color: Vec3::ZERO,
            car_spark_light_intensity: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FilterMode {
    #[allow(dead_code)]
    Nearest,
    Linear,
}

#[derive(Clone)]
pub struct Texture2D {
    pub(crate) inner: Arc<super::gpu::GpuTexture>,
}

impl std::fmt::Debug for Texture2D {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Texture2D")
            .field("width", &self.inner.width)
            .field("height", &self.inner.height)
            .finish()
    }
}

impl Texture2D {
    pub fn from_rgba8(width: u16, height: u16, bytes: &[u8]) -> Self {
        super::create_texture_rgba8(width, height, bytes, false, false, false)
    }

    pub fn from_image(image: &Image) -> Self {
        super::create_texture_rgba8(image.width, image.height, &image.bytes, false, false, false)
    }

    pub fn from_rgba8_srgb(width: u16, height: u16, bytes: &[u8]) -> Self {
        super::create_texture_rgba8(width, height, bytes, false, false, true)
    }

    pub fn from_image_srgb(image: &Image) -> Self {
        super::create_texture_rgba8(image.width, image.height, &image.bytes, false, false, true)
    }

    pub fn from_image_3d(image: &Image, repeat: bool) -> Self {
        super::create_texture_rgba8(image.width, image.height, &image.bytes, repeat, true, true)
    }

    pub fn width(&self) -> f32 {
        self.inner.width as f32
    }

    pub fn height(&self) -> f32 {
        self.inner.height as f32
    }

    pub fn set_filter(&self, filter: FilterMode) {
        super::set_texture_filter(self, filter);
    }

    pub fn update_from_bytes(&self, width: u32, height: u32, bytes: &[u8]) {
        super::update_texture_bytes(self, width, height, bytes);
    }
}

pub(crate) struct RenderTargetGuard {
    id: usize,
}

impl RenderTargetGuard {
    pub(crate) fn new(id: usize) -> Self {
        Self { id }
    }
}

impl Drop for RenderTargetGuard {
    fn drop(&mut self) {
        super::destroy_render_target(self.id);
    }
}

#[derive(Clone)]
pub struct RenderTarget {
    pub texture: Texture2D,
    pub(crate) id: usize,
    pub(crate) _guard: Arc<RenderTargetGuard>,
}

#[derive(Clone, Copy, Debug)]
pub struct RenderTargetParams {
    #[allow(dead_code)]
    pub sample_count: i32,
    #[allow(dead_code)]
    pub depth: bool,
}

impl Default for RenderTargetParams {
    fn default() -> Self {
        Self {
            sample_count: 1,
            depth: true,
        }
    }
}

pub struct Mesh {
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u16>,
    pub texture: Option<Texture2D>,
}

#[derive(Clone)]
pub struct StaticMesh {
    pub(crate) inner: Arc<super::gpu::GpuStaticMesh>,
}

impl StaticMesh {
    pub fn new(vertices: &[Vertex], indices: &[u32], texture: Option<Texture2D>) -> Self {
        super::create_static_mesh(vertices, indices, texture)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Projection {
    #[default]
    Perspective,
    Orthographics,
}

#[derive(Clone)]
pub struct Camera3D {
    pub position: Vec3,
    pub target: Vec3,
    pub up: Vec3,
    pub fovy: f32,
    pub aspect: Option<f32>,
    pub projection: Projection,
    pub render_target: Option<RenderTarget>,
    pub viewport: Option<(i32, i32, i32, i32)>,
    pub z_near: f32,
    pub z_far: f32,
}

impl Default for Camera3D {
    fn default() -> Self {
        Self {
            position: vec3(0.0, 0.0, 0.0),
            target: vec3(0.0, 0.0, -1.0),
            up: Vec3::Y,
            fovy: 45.0_f32.to_radians(),
            aspect: None,
            projection: Projection::Perspective,
            render_target: None,
            viewport: None,
            z_near: 0.01,
            z_far: 10000.0,
        }
    }
}

impl Camera3D {
    pub fn matrix(&self) -> Mat4 {
        let aspect = self.aspect.unwrap_or_else(|| {
            if let Some((_, _, w, h)) = self.viewport {
                (w.max(1) as f32) / (h.max(1) as f32)
            } else {
                super::screen_width() / super::screen_height().max(1.0)
            }
        });
        let view = Mat4::look_at_rh(self.position, self.target, self.up);
        let proj = match self.projection {
            Projection::Perspective => {
                Mat4::perspective_rh(self.fovy, aspect, self.z_near, self.z_far)
            }
            Projection::Orthographics => {
                let half_h = self.fovy * 0.5;
                let half_w = half_h * aspect;
                Mat4::orthographic_rh(-half_w, half_w, -half_h, half_h, self.z_near, self.z_far)
            }
        };
        proj * view
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct DrawTextureParams {
    pub dest_size: Option<Vec2>,
    pub source: Option<Rect>,
    #[allow(dead_code)]
    pub rotation: f32,
    pub flip_x: bool,
    pub flip_y: bool,
    #[allow(dead_code)]
    pub pivot: Option<Vec2>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum HdrMode {
    #[default]
    Auto,
    Off,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HdrConfig {
    pub mode: HdrMode,
    pub peak_nits: Option<f32>,
    pub scene_paper_white_nits: Option<f32>,
    pub ui_paper_white_nits: Option<f32>,
}

impl Default for HdrConfig {
    fn default() -> Self {
        Self {
            mode: HdrMode::Auto,
            peak_nits: None,
            scene_paper_white_nits: None,
            ui_paper_white_nits: None,
        }
    }
}

#[allow(dead_code)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HdrStatus {
    pub supported: bool,
    pub display_hdr_enabled: bool,
    pub active: bool,
    pub detected_peak_nits: f32,
    pub detected_sdr_white_nits: f32,
    pub effective_peak_nits: f32,
    pub effective_scene_paper_white_nits: f32,
    pub effective_ui_paper_white_nits: f32,
}

#[derive(Clone, Debug)]
pub struct Conf {
    pub window_title: String,
    pub window_width: i32,
    pub window_height: i32,
    #[allow(dead_code)]
    pub high_dpi: bool,
    pub fullscreen: bool,
    pub sample_count: i32,
    pub window_resizable: bool,
    pub hdr: HdrConfig,
}

impl Default for Conf {
    fn default() -> Self {
        Self {
            window_title: String::new(),
            window_width: 1280,
            window_height: 720,
            high_dpi: true,
            fullscreen: false,
            sample_count: 1,
            window_resizable: true,
            hdr: HdrConfig::default(),
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct TextDimensions {
    pub width: f32,
    pub height: f32,
    pub offset_y: f32,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rect_contains_half_open_bounds() {
        let r = Rect::new(10.0, 20.0, 30.0, 40.0);
        assert!(r.contains(vec2(10.0, 20.0)));
        assert!(r.contains(vec2(39.9, 59.9)));
        assert!(!r.contains(vec2(40.0, 20.0)));
        assert!(!r.contains(vec2(10.0, 60.0)));
    }

    #[test]
    fn color_to_u8_array_clamps_and_rounds() {
        assert_eq!(Color::new(-0.5, 0.5, 1.5, 1.0).to_u8_array(), [0, 128, 255, 255]);
    }
}
