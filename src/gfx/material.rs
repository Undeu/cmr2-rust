use std::cell::RefCell;
use std::rc::Rc;

use glam::Vec3;

use super::types::Texture2D;

/// Typed alpha-blending/cutout mode for 3D scene materials (converted to shader bitflags on upload).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum AlphaMode {
    #[default]
    Opaque = 0,
    Mask = 1,
    Glass = 2,
    Emissive = 3,
    BrokenGlass = 4,
}

impl AlphaMode {
    /// Bitflags packed into `DrawUniforms.flags.x` (must match `common_draw_uniforms.wgsl`).
    pub const FLAG_OPAQUE: u32 = 0;
    pub const FLAG_CUTOUT: u32 = 1 << 0;
    pub const FLAG_GLASS_BLEND: u32 = 1 << 1;
    pub const FLAG_ADDITIVE: u32 = 1 << 2;
    pub const FLAG_BROKEN_GLASS: u32 = 1 << 3;

    pub const fn to_shader_flags(self) -> u32 {
        match self {
            Self::Opaque => Self::FLAG_OPAQUE,
            Self::Mask => Self::FLAG_CUTOUT,
            Self::Glass => Self::FLAG_GLASS_BLEND,
            Self::Emissive => Self::FLAG_ADDITIVE,
            Self::BrokenGlass => Self::FLAG_BROKEN_GLASS,
        }
    }

    pub const fn is_alpha_tested(self) -> bool {
        !matches!(self, Self::Opaque)
    }
}

/// Typed per-draw flags stored on `Material` and encoded into `DrawUniforms.params.w`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct DrawFlags(u32);

impl DrawFlags {
    pub const NONE: Self = Self(0);
    pub const HORIZON: Self = Self(1 << 0);

    pub const fn bits(self) -> u32 {
        self.0
    }

    pub const fn contains(self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }

    pub const fn is_horizon(self) -> bool {
        self.contains(Self::HORIZON)
    }

    pub const fn to_uniform_f32(self) -> f32 {
        if self.is_horizon() { 1.0 } else { 0.0 }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum PipelineKind {
    SceneSolid,
    SceneFrontFaces,
    SceneTransparent,
    SceneTransparentNoDepthWrite,
    SceneAdditive,
    Sky,
    Stars,
    Effects,
    Smoke,
    SkidMarks,
    MirrorMask,
}

#[derive(Clone)]
pub(crate) struct MaterialState {
    pub kind: PipelineKind,
    pub alpha_mode: AlphaMode,
    pub terrain_wetness: f32,
    pub spec_strength: f32,
    pub emissive_boost: f32,
    pub draw_flags: DrawFlags,
    pub fog_range: [f32; 2],
    pub billboard_right: Vec3,
    pub billboard_forward: Vec3,
    pub mask_texture: Option<Texture2D>,
}

#[derive(Clone)]
pub struct Material {
    pub(crate) state: Rc<RefCell<MaterialState>>,
}

impl Material {
    fn new(kind: PipelineKind) -> Self {
        Self {
            state: Rc::new(RefCell::new(MaterialState {
                kind,
                alpha_mode: AlphaMode::Opaque,
                terrain_wetness: 0.0,
                spec_strength: 0.0,
                emissive_boost: 1.0,
                draw_flags: DrawFlags::NONE,
                fog_range: [0.0, 0.0],
                billboard_right: Vec3::ZERO,
                billboard_forward: Vec3::ZERO,
                mask_texture: None,
            })),
        }
    }

    pub fn sky() -> Self {
        Self::new(PipelineKind::Sky)
    }

    pub fn stars() -> Self {
        Self::new(PipelineKind::Stars)
    }

    pub fn scene_solid(cull_back: bool) -> Self {
        Self::new(if cull_back {
            PipelineKind::SceneFrontFaces
        } else {
            PipelineKind::SceneSolid
        })
    }

    pub fn scene_transparent(depth_write: bool) -> Self {
        Self::new(if depth_write {
            PipelineKind::SceneTransparent
        } else {
            PipelineKind::SceneTransparentNoDepthWrite
        })
    }

    pub fn scene_additive() -> Self {
        Self::new(PipelineKind::SceneAdditive)
    }

    pub fn effects() -> Self {
        Self::new(PipelineKind::Effects)
    }

    pub fn smoke() -> Self {
        Self::new(PipelineKind::Smoke)
    }

    pub fn skidmarks() -> Self {
        Self::new(PipelineKind::SkidMarks)
    }

    pub fn mirror_mask() -> Self {
        Self::new(PipelineKind::MirrorMask)
    }

    pub fn set_alpha_mode(&self, mode: AlphaMode) {
        self.state.borrow_mut().alpha_mode = mode;
    }

    pub fn set_terrain_wetness(&self, wetness: f32) {
        self.state.borrow_mut().terrain_wetness = wetness;
    }

    pub fn set_spec_strength(&self, strength: f32) {
        self.state.borrow_mut().spec_strength = strength;
    }

    pub fn set_emissive_boost(&self, boost: f32) {
        self.state.borrow_mut().emissive_boost = boost;
    }

    pub fn set_draw_flags(&self, flags: DrawFlags) {
        self.state.borrow_mut().draw_flags = flags;
    }

    pub fn set_fog_range(&self, range: impl Into<[f32; 2]>) {
        self.state.borrow_mut().fog_range = range.into();
    }

    pub fn set_billboard_right(&self, right: Vec3) {
        self.state.borrow_mut().billboard_right = right;
    }

    pub fn set_billboard_forward(&self, forward: Vec3) {
        self.state.borrow_mut().billboard_forward = forward;
    }

    pub fn set_mask_texture(&self, texture: Texture2D) {
        self.state.borrow_mut().mask_texture = Some(texture);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::vec2;

    #[test]
    fn typed_setters_update_material_state() {
        let mat = Material::scene_solid(false);
        mat.set_alpha_mode(AlphaMode::Glass);
        mat.set_terrain_wetness(0.75);
        mat.set_spec_strength(0.35);
        mat.set_draw_flags(DrawFlags::HORIZON);
        mat.set_fog_range(vec2(10.0, 250.0));
        mat.set_billboard_right(Vec3::X);
        mat.set_billboard_forward(Vec3::Z);

        let s = mat.state.borrow();
        assert_eq!(s.kind, PipelineKind::SceneSolid);
        assert_eq!(s.alpha_mode, AlphaMode::Glass);
        assert_eq!(s.alpha_mode.to_shader_flags(), AlphaMode::FLAG_GLASS_BLEND);
        assert_eq!(s.terrain_wetness, 0.75);
        assert_eq!(s.spec_strength, 0.35);
        assert_eq!(s.draw_flags, DrawFlags::HORIZON);
        assert!(s.draw_flags.is_horizon());
        assert_eq!(s.draw_flags.to_uniform_f32(), 1.0);
        assert_eq!(s.fog_range, [10.0, 250.0]);
        assert_eq!(s.billboard_right, Vec3::X);
        assert_eq!(s.billboard_forward, Vec3::Z);
    }

    #[test]
    fn alpha_mode_shader_flags_match_wgsl_constants() {
        assert_eq!(AlphaMode::Opaque.to_shader_flags(), 0);
        assert_eq!(AlphaMode::Mask.to_shader_flags(), 1);
        assert_eq!(AlphaMode::Glass.to_shader_flags(), 2);
        assert_eq!(AlphaMode::Emissive.to_shader_flags(), 4);
        assert_eq!(AlphaMode::BrokenGlass.to_shader_flags(), 8);
        assert!(!AlphaMode::Opaque.is_alpha_tested());
        assert!(AlphaMode::Mask.is_alpha_tested());
        assert!(AlphaMode::Glass.is_alpha_tested());
        assert!(AlphaMode::Emissive.is_alpha_tested());
        assert!(AlphaMode::BrokenGlass.is_alpha_tested());
    }
}
