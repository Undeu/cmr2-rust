use std::cell::RefCell;
use std::rc::Rc;

use glam::Vec3;

use super::types::Texture2D;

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
    pub alpha_mode: f32,
    pub terrain_wetness: f32,
    pub spec_strength: f32,
    pub emissive_boost: f32,
    pub draw_flags: f32,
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
                alpha_mode: 0.0,
                terrain_wetness: 0.0,
                spec_strength: 0.0,
                emissive_boost: 1.0,
                draw_flags: 0.0,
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

    pub fn set_alpha_mode(&self, mode: f32) {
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

    pub fn set_draw_flags(&self, flags: f32) {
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
        mat.set_alpha_mode(2.0);
        mat.set_terrain_wetness(0.75);
        mat.set_spec_strength(0.35);
        mat.set_draw_flags(1.0);
        mat.set_fog_range(vec2(10.0, 250.0));
        mat.set_billboard_right(Vec3::X);
        mat.set_billboard_forward(Vec3::Z);

        let s = mat.state.borrow();
        assert_eq!(s.kind, PipelineKind::SceneSolid);
        assert_eq!(s.alpha_mode, 2.0);
        assert_eq!(s.terrain_wetness, 0.75);
        assert_eq!(s.spec_strength, 0.35);
        assert_eq!(s.draw_flags, 1.0);
        assert_eq!(s.fog_range, [10.0, 250.0]);
        assert_eq!(s.billboard_right, Vec3::X);
        assert_eq!(s.billboard_forward, Vec3::Z);
    }
}
