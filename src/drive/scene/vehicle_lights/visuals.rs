use std::collections::HashMap;

use super::super::car_mesh::Part;
use super::LampFlickerState;
use super::optics::{
    HeadlightOpticMesh, build_headlight_optics, generate_lens_corona_texture, smoothstep_f32,
};
use super::{CarLightRig, LightKind, LightSide, VehicleLightFrameState};
use crate::drive::{damage::ShellDeformation, obstacles::CarPose};
use crate::gfx::*;

pub(in crate::drive::scene) struct CarLightsVisuals {
    pub rig: CarLightRig,
    corona: Texture2D,
    additive: Material,
    quad: Mesh,
    optics: Vec<HeadlightOpticMesh>,
    emitter_has_optic: Vec<bool>,
    pub last_state: VehicleLightFrameState,
    pub left_beam_flicker: LampFlickerState,
    pub right_beam_flicker: LampFlickerState,
    pub left_tail_flicker: LampFlickerState,
    pub right_tail_flicker: LampFlickerState,
    emitter_flicker: Vec<LampFlickerState>,
    emitter_scale: Vec<f32>,
}

impl CarLightsVisuals {
    pub(in crate::drive::scene) fn new(
        rig: CarLightRig,
        parts: &[Part],
        texture_images: &HashMap<String, Image>,
    ) -> Self {
        let corona = generate_lens_corona_texture();
        let additive = Material::scene_additive();
        additive.set_alpha_mode(crate::drive::scene::Alpha::Emissive);
        let quad = Mesh {
            vertices: vec![Vertex::new2(Vec3::ZERO, Vec2::ZERO, WHITE); 4],
            indices: vec![0, 1, 2, 0, 2, 3],
            texture: Some(corona.clone()),
        };
        let (optics, emitter_has_optic) =
            build_headlight_optics(&rig.emitters, parts, texture_images);
        let n = rig.emitters.len();
        Self {
            rig,
            corona,
            additive,
            quad,
            optics,
            emitter_has_optic,
            last_state: VehicleLightFrameState::default(),
            left_beam_flicker: LampFlickerState::default(),
            right_beam_flicker: LampFlickerState::default(),
            left_tail_flicker: LampFlickerState::default(),
            right_tail_flicker: LampFlickerState::default(),
            emitter_flicker: vec![LampFlickerState::default(); n],
            emitter_scale: vec![1.0; n],
        }
    }

    pub(in crate::drive::scene) fn reset_flicker(&mut self) {
        self.left_beam_flicker.reset();
        self.right_beam_flicker.reset();
        self.left_tail_flicker.reset();
        self.right_tail_flicker.reset();
        for f in &mut self.emitter_flicker {
            f.reset();
        }
        self.emitter_scale.fill(1.0);
    }

    pub(in crate::drive::scene) fn step_emitter_flickers(
        &mut self,
        shell: &ShellDeformation,
        electrical_damage: f32,
        jolt_g: f32,
        dt: f32,
    ) {
        for (idx, emitter) in self.rig.emitters.iter().enumerate() {
            let seed = match emitter.kind {
                LightKind::Headlight => match emitter.side {
                    LightSide::Left => 0x11,
                    LightSide::Right => 0x22,
                },
                LightKind::RallyPod => 0x300 + idx as u32,
                LightKind::Taillight => match emitter.side {
                    LightSide::Left => 0x33,
                    LightSide::Right => 0x44,
                },
                LightKind::Reverse => 0x900 + idx as u32,
                LightKind::CenterBrake => 0x500 + idx as u32,
                LightKind::RearFog => 0x600 + idx as u32,
                LightKind::TurnSignal => continue,
            };
            self.emitter_scale[idx] = self.emitter_flicker[idx]
                .step(shell, emitter.local_pos, electrical_damage, jolt_g, dt, seed)
                .scale;
        }
    }

    pub(in crate::drive::scene) fn draw(&mut self, pose: CarPose, eye: Vec3, shell: &ShellDeformation) {
        let state = self.last_state;
        if state.headlight_level <= 0.005
            && state.brake <= 0.01
            && !state.reversing
            && state.rear_fog_level <= 0.01
            && state.taillight_intensity_l <= 0.005
            && state.taillight_intensity_r <= 0.005
        {
            return;
        }
        gl_use_material(&self.additive);
        self.additive
            .set_alpha_mode(crate::drive::scene::Alpha::Emissive);

        for (idx, emitter) in self.rig.emitters.iter().enumerate() {
            let world_dir = (pose.rotation * emitter.local_dir).normalize_or_zero();
            let world_pos = pose.position + pose.rotation * emitter.local_pos + world_dir * 0.018;
            let to_cam = (eye - world_pos).normalize_or_zero();
            let facing_raw = to_cam.dot(world_dir);
            let facing = facing_raw.max(0.0);
            let has_optic = self.emitter_has_optic.get(idx).copied().unwrap_or(false);
            if has_optic {
                if facing_raw <= -0.75 {
                    continue;
                }
            } else if facing <= 0.02 {
                continue;
            }

            let (color, boost, size_scale) = match emitter.kind {
                LightKind::Headlight => {
                    let h = match emitter.side {
                        LightSide::Left => state.left_health.scale,
                        LightSide::Right => state.right_health.scale,
                    };
                    let power = state.headlight_level * h;
                    if power <= 0.01 {
                        continue;
                    }
                    let c = Color::new(1.0, 0.91, 0.72, 1.0);
                    let b = power * (3.2 + state.high_beam_level * 1.6);
                    (c, b, 0.95 + state.high_beam_level * 0.12)
                }
                LightKind::RallyPod => {
                    let h = self.emitter_scale.get(idx).copied().unwrap_or(1.0);
                    let power = state.headlight_level * (0.28 + state.high_beam_level * 0.72) * h;
                    if power <= 0.01 {
                        continue;
                    }
                    let c = Color::new(1.0, 0.95, 0.86, 1.0);
                    let b = power * (3.6 + state.high_beam_level * 1.8);
                    (c, b, 0.82 + state.high_beam_level * 0.12)
                }
                LightKind::Taillight => {
                    let h = match emitter.side {
                        LightSide::Left => state.left_tail_health.scale,
                        LightSide::Right => state.right_tail_health.scale,
                    };
                    let base = state.headlight_level * 1.05;
                    let brake_boost = state.brake.clamp(0.0, 1.0) * 3.1;
                    let b = (base + brake_boost) * h;
                    if b <= 0.02 {
                        continue;
                    }
                    let c = Color::new(1.0, 0.08, 0.03, 1.0);
                    (c, b, 0.82 + state.brake * 0.18)
                }
                LightKind::Reverse => {
                    if !state.reversing {
                        continue;
                    }
                    let h = self.emitter_scale.get(idx).copied().unwrap_or(1.0);
                    let b = 2.6 * h;
                    if b <= 0.02 {
                        continue;
                    }
                    (Color::new(0.95, 0.97, 1.0, 1.0), b, 0.75)
                }
                LightKind::CenterBrake => {
                    if state.brake <= 0.01 {
                        continue;
                    }
                    let h = self.emitter_scale.get(idx).copied().unwrap_or(1.0);
                    let b = state.brake.clamp(0.0, 1.0) * 3.4 * h;
                    if b <= 0.02 {
                        continue;
                    }
                    (Color::new(1.0, 0.06, 0.02, 1.0), b, 0.90)
                }
                LightKind::RearFog => {
                    if state.rear_fog_level <= 0.01 {
                        continue;
                    }
                    let h = self.emitter_scale.get(idx).copied().unwrap_or(1.0);
                    let b = state.rear_fog_level.clamp(0.0, 1.0) * 2.4 * h;
                    if b <= 0.02 {
                        continue;
                    }
                    (Color::new(1.0, 0.05, 0.02, 1.0), b, 0.85)
                }
                LightKind::TurnSignal => continue,
            };

            let disc_size = emitter.size * 0.36 * size_scale;
            let corona_size = emitter.size * 0.92 * size_scale;

            if has_optic {
                if let Some(optic) = self.optics.iter_mut().find(|o| o.emitter_index == idx) {
                    let optic_opacity = ((0.42 + 0.58 * facing.powf(0.45))
                        * smoothstep_f32(-0.75, -0.35, facing_raw))
                    .clamp(0.0, 1.0);
                    let optic_color = Color::new(color.r, color.g, color.b, optic_opacity).to_u8_array();
                    for i in 0..optic.mesh.vertices.len() {
                        let node = optic.shell_nodes[i];
                        let local = optic.local_positions[i]
                            + shell.offset(node)
                            + optic.local_normals[i] * 0.004;
                        optic.mesh.vertices[i].position = pose.position + pose.rotation * local;
                        optic.mesh.vertices[i].color = optic_color;
                    }
                    self.additive.set_emissive_boost(boost * 0.95);
                    draw_mesh(&optic.mesh);
                }

                // Subtle on-axis glare corona complementing the shaped optic (skip for slim CenterBrake bar).
                if emitter.kind != LightKind::CenterBrake && facing > 0.02 {
                    let (glare_mul, glare_boost, glare_pow) = if emitter.kind == LightKind::Taillight {
                        (0.32, 0.06, 2.8)
                    } else {
                        (0.58, 0.16, 2.6)
                    };
                    self.additive.set_emissive_boost(boost * glare_boost);
                    let glare_size = corona_size * glare_mul;
                    let cam_right = Vec3::Y.cross(to_cam).normalize_or_zero() * glare_size;
                    let cam_up = to_cam.cross(cam_right).normalize_or_zero() * glare_size;
                    let corona_opacity = facing.powf(glare_pow).clamp(0.0, 1.0);
                    draw_oriented_quad(
                        &mut self.quad,
                        &self.corona,
                        world_pos + to_cam * 0.025,
                        cam_right,
                        cam_up,
                        Color::new(color.r, color.g, color.b, corona_opacity),
                    );
                }
            } else if !matches!(emitter.kind, LightKind::CenterBrake | LightKind::RearFog) {
                // 1. Oriented lens disc anchored on the lamp housing.
                self.additive.set_emissive_boost(boost * 0.90);
                let lens_up_ref = if world_dir.y.abs() > 0.95 {
                    Vec3::Z
                } else {
                    Vec3::Y
                };
                let lens_right = lens_up_ref.cross(world_dir).normalize_or_zero() * disc_size;
                let lens_up = world_dir.cross(lens_right).normalize_or_zero() * disc_size;
                let lens_opacity = facing.powf(0.55).clamp(0.0, 1.0);
                draw_oriented_quad(
                    &mut self.quad,
                    &self.corona,
                    world_pos,
                    lens_right,
                    lens_up,
                    Color::new(color.r, color.g, color.b, lens_opacity),
                );

                // 2. Camera-facing HDR bloom corona, strongest directly on-axis.
                self.additive.set_emissive_boost(boost * 0.32);
                let cam_right = Vec3::Y.cross(to_cam).normalize_or_zero() * corona_size;
                let cam_up = to_cam.cross(cam_right).normalize_or_zero() * corona_size;
                let corona_opacity = facing.powf(1.6).clamp(0.0, 1.0);
                draw_oriented_quad(
                    &mut self.quad,
                    &self.corona,
                    world_pos + to_cam * 0.025,
                    cam_right,
                    cam_up,
                    Color::new(color.r, color.g, color.b, corona_opacity),
                );
            }
        }
        self.additive.set_emissive_boost(1.0);
        gl_use_default_material();
    }
}

fn draw_oriented_quad(
    quad: &mut Mesh,
    corona: &Texture2D,
    center: Vec3,
    right: Vec3,
    up: Vec3,
    color: Color,
) {
    for (vertex, (x, y)) in quad
        .vertices
        .iter_mut()
        .zip([(-1.0, 1.0), (1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)])
    {
        *vertex = Vertex::new2(
            center + right * x + up * y,
            vec2(0.5 + x * 0.5, 0.5 - y * 0.5),
            color,
        );
    }
    quad.texture = Some(corona.clone());
    draw_mesh(quad);
}

