use std::sync::Arc;

use bytemuck::Pod;

use super::super::lens_types::LensFrameParams;
use super::super::material::{AlphaMode, DrawFlags, Material, PipelineKind};
use super::super::types::{
    Camera3D, Color, DrawTextureParams, LightingParams, Mesh, SkyCelestialUniforms, StaticMesh,
    Texture2D, Vec2, Vec3, Vertex, vec2,
};
use super::color::compute_normal_matrix;
use super::{
    DrawCmd, DrawUniforms, GpuState, GpuTexture, GpuVertex, PassKind, PassUniforms, RecordedPass,
    SHADOW_CASCADES, SHADOW_MAP_SIZE, ShadowPassUniforms, TargetKind, UiUniforms,
};

pub(super) fn halton(mut index: u32, base: u32) -> f32 {
    let mut f = 1.0_f32;
    let mut r = 0.0_f32;
    let bf = base as f32;
    while index > 0 {
        f /= bf;
        r += f * (index % base) as f32;
        index /= base;
    }
    r
}

/// Returns pixel jitter `(jx_px, jy_px)` in `[-0.5, +0.5)` for a 16-sample Halton(2, 3) sequence.
pub(super) fn taa_jitter_px(frame_index: u32) -> [f32; 2] {
    let idx = (frame_index % 16) + 1;
    [halton(idx, 2) - 0.5, halton(idx, 3) - 0.5]
}

impl GpuState {
    fn target_dimensions(&self, target: TargetKind) -> (u32, u32) {
        match target {
            TargetKind::Main => (self.surface.output_target.width, self.surface.output_target.height),
            TargetKind::RenderTarget(id) => self
                .render_targets
                .get(id)
                .and_then(Option::as_ref)
                .map_or((self.surface.output_target.width, self.surface.output_target.height), |rt| {
                    (rt.color_tex.width, rt.color_tex.height)
                }),
        }
    }

    fn push_uniform<T: Pod>(&mut self, data: &T) -> u32 {
        let offset = self.staging.cpu_uniforms.len() as u32;
        let bytes = bytemuck::bytes_of(data);
        self.staging.cpu_uniforms.extend_from_slice(bytes);
        let stride = self.surface.uniform_stride as usize;
        let rem = bytes.len() % stride;
        if rem != 0 {
            self.staging.cpu_uniforms.resize(self.staging.cpu_uniforms.len() + (stride - rem), 0);
        }
        offset
    }

    fn push_pass_uniform(&mut self, data: PassUniforms) -> u32 {
        if let Some((prev, offset)) = self.staging.last_pass_uniform
            && bytemuck::bytes_of(&prev) == bytemuck::bytes_of(&data)
        {
            return offset;
        }
        let offset = self.push_uniform(&data);
        self.staging.last_pass_uniform = Some((data, offset));
        offset
    }

    fn push_draw_uniform(&mut self, data: DrawUniforms) -> u32 {
        if let Some((prev, offset)) = self.staging.last_draw_uniform
            && bytemuck::bytes_of(&prev) == bytemuck::bytes_of(&data)
        {
            return offset;
        }
        let offset = self.push_uniform(&data);
        self.staging.last_draw_uniform = Some((data, offset));
        offset
    }

    fn ensure_pass(&mut self, is_3d: bool) -> &mut RecordedPass {
        let target = self.active.active_target;
        let vp = if is_3d { self.active.active_viewport } else { None };
        let sc = if is_3d { self.active.active_scissor } else { None };
        let reuse = self.staging.passes.last().is_some_and(|p| {
            let kind_matches = if is_3d {
                matches!(p.kind, PassKind::Scene3D { .. })
            } else {
                p.kind == PassKind::Ui2D
            };
            p.target == target && kind_matches && p.viewport == vp && p.scissor == sc
        });
        if !reuse {
            self.staging.passes.push(RecordedPass {
                target,
                kind: if is_3d {
                    PassKind::Scene3D { overlay: true }
                } else {
                    PassKind::Ui2D
                },
                clear_color_srgb: None,
                clear_depth: is_3d,
                viewport: vp,
                scissor: sc,
                camera_vp: self.active.active_camera_unjittered_mvp.unwrap_or(glam::Mat4::IDENTITY),
                camera_pos: self.active.active_camera_eye,
                camera_fovy: self.active.active_camera_fovy,
                camera_z_near: self.active.active_camera_z_near,
                camera_z_far: self.active.active_camera_z_far,
                taa_eligible: self.active.active_taa_eligible,
                jitter_uv: self.active.active_jitter_uv,
                lens_params: self.active.active_lens_params,
                lighting: self.active.active_lighting.clone(),
                draws: Vec::new(),
            });
        }
        self.staging.passes
            .last_mut()
            .expect("render pass list is non-empty")
    }

    pub fn clear_background(&mut self, color: Color) {
        let target = self.active.active_target;
        let is_3d = self.active.active_camera_mvp.is_some();
        let vp = if is_3d { self.active.active_viewport } else { None };
        let sc = if is_3d { self.active.active_scissor } else { None };
        if let Some(last) = self.staging.passes.last_mut()
            && last.target == target
            && last.draws.is_empty()
        {
            last.clear_color_srgb = Some(color);
            last.clear_depth = true;
            last.kind = if is_3d {
                PassKind::Scene3D { overlay: false }
            } else {
                PassKind::Ui2D
            };
            last.viewport = vp;
            last.scissor = sc;
            return;
        }
        self.staging.passes.push(RecordedPass {
            target,
            kind: if is_3d {
                PassKind::Scene3D { overlay: false }
            } else {
                PassKind::Ui2D
            },
            clear_color_srgb: Some(color),
            clear_depth: true,
            viewport: vp,
            scissor: sc,
            camera_vp: self.active.active_camera_unjittered_mvp.unwrap_or(glam::Mat4::IDENTITY),
            camera_pos: self.active.active_camera_eye,
            camera_fovy: self.active.active_camera_fovy,
            camera_z_near: self.active.active_camera_z_near,
            camera_z_far: self.active.active_camera_z_far,
            taa_eligible: self.active.active_taa_eligible,
            jitter_uv: self.active.active_jitter_uv,
            lens_params: self.active.active_lens_params,
            lighting: self.active.active_lighting.clone(),
            draws: Vec::new(),
        });
    }

    pub fn set_camera(&mut self, cam: &Camera3D, mvp: glam::Mat4) {
        let target = match &cam.render_target {
            Some(rt) => TargetKind::RenderTarget(rt.id),
            None => TargetKind::Main,
        };
        self.active.active_target = target;
        self.active.active_camera_eye = cam.position;
        self.active.active_camera_fovy = cam.fovy;
        self.active.active_camera_z_near = cam.z_near.max(0.01);
        self.active.active_camera_z_far = cam.z_far.max(cam.z_near + 1.0);
        self.active.active_rt_headlights_allowed = true;
        if let Some((vx, vy, vw, vh)) = cam.viewport {
            let (tw, th) = self.target_dimensions(target);
            let x0 = vx.clamp(0, tw.saturating_sub(1) as i32) as u32;
            let y0 = vy.clamp(0, th.saturating_sub(1) as i32) as u32;
            let x1 = (vx + vw).clamp(x0 as i32 + 1, tw as i32) as u32;
            let y1 = (vy + vh).clamp(y0 as i32 + 1, th as i32) as u32;
            let w = (x1 - x0).max(1);
            let h = (y1 - y0).max(1);
            self.active.active_viewport = Some([x0 as f32, y0 as f32, w as f32, h as f32]);
            self.active.active_scissor = Some([x0, y0, w, h]);
        } else {
            self.active.active_viewport = None;
            self.active.active_scissor = None;
        }
        // Reuse an immediately preceding empty clear_background pass on the same target
        // (drive.rs calls clear_background(sky) right before set_camera(&cam)), otherwise start
        // a fresh overlay 3D pass that preserves output_color (SetupView::draw_pc).
        let can_upgrade_empty_clear = self
            .staging
            .passes
            .last()
            .is_some_and(|p| p.target == target && p.draws.is_empty() && p.clear_depth);
        let overlay = if can_upgrade_empty_clear {
            self.staging
                .passes
                .last()
                .is_some_and(|p| p.clear_color_srgb.is_none())
        } else {
            true
        };
        let taa_eligible =
            target == TargetKind::Main && cam.viewport.is_none() && !overlay && self.taa_active();
        let (jittered_mvp, jitter_uv) = if taa_eligible {
            let (tw, th) = self.target_dimensions(TargetKind::Main);
            let wf = tw.max(1) as f32;
            let hf = th.max(1) as f32;
            let [jx_px, jy_px] = taa_jitter_px(self.post.taa_frame_index);
            let jx_ndc = (2.0 * jx_px) / wf;
            let jy_ndc = (-2.0 * jy_px) / hf;
            let jmat = glam::Mat4::from_translation(glam::Vec3::new(jx_ndc, jy_ndc, 0.0));
            (jmat * mvp, [jx_px / wf, jy_px / hf])
        } else {
            (mvp, [0.0, 0.0])
        };
        self.active.active_camera_mvp = Some(jittered_mvp);
        self.active.active_camera_unjittered_mvp = Some(mvp);
        self.active.active_prev_camera_mvp = Some(self.post.prev_camera_vp.unwrap_or(mvp));
        self.active.active_taa_eligible = taa_eligible;
        self.active.active_jitter_uv = jitter_uv;

        if can_upgrade_empty_clear {
            if let Some(last) = self.staging.passes.last_mut() {
                last.kind = PassKind::Scene3D { overlay };
                last.viewport = self.active.active_viewport;
                last.scissor = self.active.active_scissor;
                last.camera_vp = mvp;
                last.camera_pos = self.active.active_camera_eye;
                last.camera_fovy = cam.fovy;
                last.camera_z_near = self.active.active_camera_z_near;
                last.camera_z_far = self.active.active_camera_z_far;
                last.taa_eligible = taa_eligible;
                last.jitter_uv = jitter_uv;
                last.lens_params = self.active.active_lens_params;
                last.lighting = self.active.active_lighting.clone();
            }
        } else {
            self.staging.passes.push(RecordedPass {
                target,
                kind: PassKind::Scene3D { overlay: true },
                clear_color_srgb: None,
                clear_depth: true,
                viewport: self.active.active_viewport,
                scissor: self.active.active_scissor,
                camera_vp: mvp,
                camera_pos: self.active.active_camera_eye,
                camera_fovy: cam.fovy,
                camera_z_near: self.active.active_camera_z_near,
                camera_z_far: self.active.active_camera_z_far,
                taa_eligible,
                jitter_uv,
                lens_params: self.active.active_lens_params,
                lighting: self.active.active_lighting.clone(),
                draws: Vec::new(),
            });
        }
    }

    pub fn set_default_camera(&mut self) {
        self.active.active_target = TargetKind::Main;
        self.active.active_camera_mvp = None;
        self.active.active_camera_unjittered_mvp = None;
        self.active.active_prev_camera_mvp = None;
        self.active.active_taa_eligible = false;
        self.active.active_jitter_uv = [0.0, 0.0];
        self.active.active_viewport = None;
        self.active.active_scissor = None;
        self.active.active_lens_params = LensFrameParams::default();
        self.active.active_profile_scope = super::SceneGpuScope::Other;
        self.active.active_rt_headlights_allowed = true;
    }

    pub fn set_rt_headlights_allowed(&mut self, allowed: bool) {
        self.active.active_rt_headlights_allowed = allowed;
    }

    pub fn set_lighting(&mut self, params: LightingParams) {
        self.active.active_lighting = params.clone();
        if let Some(last) = self.staging.passes.last_mut()
            && last.target == self.active.active_target
            && matches!(last.kind, PassKind::Scene3D { .. })
        {
            last.lighting = params;
        }
    }

    pub fn upload_atmosphere_luts(&mut self, trans_rgba16f: &[u8], ms_rgba16f: &[u8]) {
        if trans_rgba16f.len() == (128 * 32 * 8) {
            self.queue.write_texture(
                wgpu::TexelCopyTextureInfo {
                    texture: &self.sky.trans_lut_texture,
                    mip_level: 0,
                    origin: wgpu::Origin3d::ZERO,
                    aspect: wgpu::TextureAspect::All,
                },
                trans_rgba16f,
                wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(128 * 8),
                    rows_per_image: Some(32),
                },
                wgpu::Extent3d {
                    width: 128,
                    height: 32,
                    depth_or_array_layers: 1,
                },
            );
        }
        if ms_rgba16f.len() == (32 * 32 * 8) {
            self.queue.write_texture(
                wgpu::TexelCopyTextureInfo {
                    texture: &self.sky.ms_lut_texture,
                    mip_level: 0,
                    origin: wgpu::Origin3d::ZERO,
                    aspect: wgpu::TextureAspect::All,
                },
                ms_rgba16f,
                wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(32 * 8),
                    rows_per_image: Some(32),
                },
                wgpu::Extent3d {
                    width: 32,
                    height: 32,
                    depth_or_array_layers: 1,
                },
            );
        }
    }

    pub fn update_sky_lut_gpu(&mut self, uniforms: super::super::types::SkyLutUniforms) {
        self.sky.pending_sky_lut_uniforms = Some(uniforms);
        self.sky.sky_lut_dirty = true;
    }

    pub fn set_celestial_uniforms(&mut self, uniforms: SkyCelestialUniforms) {
        self.sky.pending_celestial_uniforms = Some(uniforms);
    }

    pub fn begin_shadow_pass(
        &mut self,
        cascade: usize,
        light_vp: glam::Mat4,
        billboard_right: Vec3,
        billboard_forward: Vec3,
    ) {
        let layer = cascade.min((SHADOW_CASCADES - 1) as usize);
        let u = ShadowPassUniforms {
            light_vp: light_vp.to_cols_array_2d(),
            billboard_right: [billboard_right.x, billboard_right.y, billboard_right.z, 0.0],
            billboard_forward: [
                billboard_forward.x,
                billboard_forward.y,
                billboard_forward.z,
                0.0,
            ],
            params: [0.0; 4],
        };
        let pass_offset = self.push_uniform(&u);
        self.active.active_shadow_pass = Some((layer, pass_offset));
        self.staging.passes.push(RecordedPass {
            target: TargetKind::Main,
            kind: PassKind::ShadowCascade(layer),
            clear_color_srgb: None,
            clear_depth: true,
            viewport: None,
            scissor: None,
            camera_vp: glam::Mat4::IDENTITY,
            camera_pos: Vec3::ZERO,
            camera_fovy: 60.0_f32.to_radians(),
            camera_z_near: 0.1,
            camera_z_far: 1000.0,
            taa_eligible: false,
            jitter_uv: [0.0, 0.0],
            lens_params: LensFrameParams::default(),
            lighting: self.active.active_lighting.clone(),
            draws: Vec::new(),
        });
    }

    pub fn end_shadow_pass(&mut self) {
        self.active.active_shadow_pass = None;
    }

    pub fn use_material(&mut self, mat: Option<Material>) {
        self.active.active_material = mat;
    }

    fn current_scene_uniforms(
        &self,
        model: glam::Mat4,
        prev_model: glam::Mat4,
    ) -> (PipelineKind, PassUniforms, DrawUniforms, Option<Arc<GpuTexture>>) {
        let vp = self.active.active_camera_mvp.unwrap_or(glam::Mat4::IDENTITY);
        let unjit_vp = self
            .active
            .active_camera_unjittered_mvp
            .unwrap_or(vp);
        let prev_vp = self.active.active_prev_camera_mvp.unwrap_or(unjit_vp);
        let l = self.active.active_lighting;
        let is_mirror = if matches!(self.active.active_target, TargetKind::RenderTarget(_)) {
            1.0
        } else {
            0.0
        };
        let (
            kind,
            alpha_mode,
            terrain_wetness,
            spec_strength,
            emissive_boost,
            draw_flags,
            fog_range,
            bb_right,
            bb_fwd,
            mask,
        ) = if let Some(mat) = &self.active.active_material {
            let s = mat.state.borrow();
            (
                s.kind,
                s.alpha_mode,
                s.terrain_wetness,
                s.spec_strength,
                s.emissive_boost,
                s.draw_flags,
                s.fog_range,
                s.billboard_right,
                s.billboard_forward,
                s.mask_texture.as_ref().map(|t| t.inner.clone()),
            )
        } else {
            (
                PipelineKind::SceneSolid,
                AlphaMode::Opaque,
                0.0,
                0.0,
                1.0,
                DrawFlags::NONE,
                [0.0, 0.0],
                Vec3::ZERO,
                Vec3::ZERO,
                None,
            )
        };
        let (pass_vp_w, pass_vp_h) = if let Some([_, _, w, h]) = self.active.active_viewport {
            (w as f32, h as f32)
        } else {
            match self.active.active_target {
                TargetKind::Main => (self.surface.output_target.width as f32, self.surface.output_target.height as f32),
                TargetKind::RenderTarget(id) => self
                    .render_targets
                    .get(id)
                    .and_then(Option::as_ref)
                    .map_or((self.surface.output_target.width as f32, self.surface.output_target.height as f32), |rt| {
                        (rt.color_tex.width as f32, rt.color_tex.height as f32)
                    }),
            }
        };
        let pass_u = PassUniforms {
            view_proj: vp.to_cols_array_2d(),
            unjittered_view_proj: unjit_vp.to_cols_array_2d(),
            prev_view_proj: prev_vp.to_cols_array_2d(),
            light_vp_0: l.light_vp[0].to_cols_array_2d(),
            light_vp_1: l.light_vp[1].to_cols_array_2d(),
            camera_pos: [
                self.active.active_camera_eye.x,
                self.active.active_camera_eye.y,
                self.active.active_camera_eye.z,
                is_mirror,
            ],
            sun_dir: [l.sun_dir.x, l.sun_dir.y, l.sun_dir.z, l.sun_intensity],
            sun_color: [l.sun_color.x, l.sun_color.y, l.sun_color.z, l.shadow_strength],
            sky_ambient: [
                l.sky_ambient.x,
                l.sky_ambient.y,
                l.sky_ambient.z,
                0.0,
            ],
            ground_ambient: [
                l.ground_ambient.x,
                l.ground_ambient.y,
                l.ground_ambient.z,
                l.terrain_wetness,
            ],
            fog_color: [
                l.fog_color.x,
                l.fog_color.y,
                l.fog_color.z,
                if l.atmosphere_enabled { 1.0 } else { 0.0 },
            ],
            fog_params: [
                fog_range[0],
                fog_range[1],
                l.csm_texel_size[0],
                l.csm_texel_size[1],
            ],
            billboard_right: [bb_right.x, bb_right.y, bb_right.z, 0.0],
            billboard_forward: [bb_fwd.x, bb_fwd.y, bb_fwd.z, 0.0],
            sky_zenith: [l.sky_zenith.x, l.sky_zenith.y, l.sky_zenith.z, l.sun_disc_alpha],
            sky_horizon: [l.sky_horizon.x, l.sky_horizon.y, l.sky_horizon.z, l.overcast],
            atmo_rayleigh: [
                l.aerial_rayleigh.x,
                l.aerial_rayleigh.y,
                l.aerial_rayleigh.z,
                l.base_altitude_y,
            ],
            atmo_mie: [
                l.aerial_mie,
                l.aerosol_falloff,
                l.mie_g,
                l.mie_sun_boost,
            ],
            atmo_sun_disc: [
                l.sun_disc_radiance.x,
                l.sun_disc_radiance.y,
                l.sun_disc_radiance.z,
                l.cloud_coverage,
            ],
            atmo_extra: [
                l.cloud_time,
                l.volumetric_strength,
                l.aerial_mie_high,
                l.aerosol_falloff_high,
            ],
            shadow_params: [
                SHADOW_MAP_SIZE as f32,
                1.0 / (SHADOW_MAP_SIZE as f32),
                pass_vp_w.max(1.0),
                pass_vp_h.max(1.0),
            ],
            car_headlight_l_pos: [
                l.car_headlight_l_pos.x,
                l.car_headlight_l_pos.y,
                l.car_headlight_l_pos.z,
                l.car_headlight_l_intensity,
            ],
            car_headlight_l_dir: [
                l.car_headlight_l_dir.x,
                l.car_headlight_l_dir.y,
                l.car_headlight_l_dir.z,
                l.car_headlight_range,
            ],
            car_headlight_r_pos: [
                l.car_headlight_r_pos.x,
                l.car_headlight_r_pos.y,
                l.car_headlight_r_pos.z,
                l.car_headlight_r_intensity,
            ],
            car_headlight_r_dir: [
                l.car_headlight_r_dir.x,
                l.car_headlight_r_dir.y,
                l.car_headlight_r_dir.z,
                l.car_high_beam,
            ],
            car_light_right: [
                l.car_light_right.x,
                l.car_light_right.y,
                l.car_light_right.z,
                if l.headlight_shadow_active { 1.0 } else { 0.0 },
            ],
            car_light_up: [
                l.car_light_up.x,
                l.car_light_up.y,
                l.car_light_up.z,
                l.car_light_scatter,
            ],
            car_taillight_l_pos: [
                l.car_taillight_l_pos.x,
                l.car_taillight_l_pos.y,
                l.car_taillight_l_pos.z,
                l.car_taillight_l_intensity,
            ],
            car_taillight_r_pos: [
                l.car_taillight_r_pos.x,
                l.car_taillight_r_pos.y,
                l.car_taillight_r_pos.z,
                l.car_taillight_r_intensity,
            ],
            car_reverse_pos: [
                l.car_reverse_pos.x,
                l.car_reverse_pos.y,
                l.car_reverse_pos.z,
                l.car_reverse_intensity,
            ],
            headlight_shadow_vp: l.headlight_shadow_vp.to_cols_array_2d(),
            car_bounce_pos: [
                l.car_bounce_pos.x,
                l.car_bounce_pos.y,
                l.car_bounce_pos.z,
                l.car_bounce_radius,
            ],
            car_bounce_color: [
                l.car_bounce_color.x,
                l.car_bounce_color.y,
                l.car_bounce_color.z,
                l.car_bounce_strength,
            ],
            car_flame_light_pos: [
                l.car_flame_light_pos.x,
                l.car_flame_light_pos.y,
                l.car_flame_light_pos.z,
                l.car_flame_light_radius,
            ],
            car_flame_light_color: [
                l.car_flame_light_color.x,
                l.car_flame_light_color.y,
                l.car_flame_light_color.z,
                l.car_flame_light_intensity,
            ],
            car_spark_light_pos: [
                l.car_spark_light_pos.x,
                l.car_spark_light_pos.y,
                l.car_spark_light_pos.z,
                l.car_spark_light_radius,
            ],
            car_spark_light_color: [
                l.car_spark_light_color.x,
                l.car_spark_light_color.y,
                l.car_spark_light_color.z,
                l.car_spark_light_intensity,
            ],
        };
        let nm = compute_normal_matrix(model);
        let draw_u = DrawUniforms {
            model: model.to_cols_array_2d(),
            prev_model: prev_model.to_cols_array_2d(),
            normal_mat_0: nm[0],
            normal_mat_1: nm[1],
            normal_mat_2: nm[2],
            params: [
                emissive_boost,
                terrain_wetness,
                spec_strength,
                draw_flags.to_uniform_f32(),
            ],
            flags: [alpha_mode.to_shader_flags(), 0, 0, 0],
        };
        (kind, pass_u, draw_u, mask)
    }

    pub fn draw_mesh_with_model(&mut self, mesh: &Mesh, model: glam::Mat4) {
        self.draw_mesh_indexed_with_prev_model(mesh, &mesh.indices, model, model);
    }

    pub fn draw_mesh_with_prev_model(
        &mut self,
        mesh: &Mesh,
        model: glam::Mat4,
        prev_model: glam::Mat4,
    ) {
        self.draw_mesh_indexed_with_prev_model(mesh, &mesh.indices, model, prev_model);
    }

    pub fn draw_mesh_indexed_with_model(
        &mut self,
        mesh: &Mesh,
        indices: &[u16],
        model: glam::Mat4,
    ) {
        self.draw_mesh_indexed_with_prev_model(mesh, indices, model, model);
    }

    pub fn draw_mesh_indexed_with_prev_model(
        &mut self,
        mesh: &Mesh,
        indices: &[u16],
        model: glam::Mat4,
        prev_model: glam::Mat4,
    ) {
        if indices.is_empty() || mesh.vertices.is_empty() {
            return;
        }
        if let Some((_layer, pass_offset)) = self.active.active_shadow_pass {
            let alpha_mode = self
                .active
                .active_material
                .as_ref()
                .map_or(AlphaMode::Opaque, |m| m.state.borrow().alpha_mode);
            let nm = compute_normal_matrix(model);
            let draw_u = DrawUniforms {
                model: model.to_cols_array_2d(),
                prev_model: prev_model.to_cols_array_2d(),
                normal_mat_0: nm[0],
                normal_mat_1: nm[1],
                normal_mat_2: nm[2],
                params: [0.0, 0.0, 0.0, 0.0],
                flags: [alpha_mode.to_shader_flags(), 0, 0, 0],
            };
            let draw_offset = self.push_draw_uniform(draw_u);
            let base_vertex = self.staging.cpu_vertices.len() as u32;
            self.staging.cpu_vertices
                .extend(mesh.vertices.iter().map(GpuVertex::from_vertex));
            let first_index = self.staging.cpu_indices.len() as u32;
            self.staging.cpu_indices
                .extend(indices.iter().map(|&i| base_vertex + u32::from(i)));
            let index_count = indices.len() as u32;
            let tex = mesh
                .texture
                .as_ref()
                .map(|t| t.inner.clone())
                .unwrap_or_else(|| self.ui.white_texture.clone());
            if let Some(pass) = self.staging.passes.last_mut() {
                pass.draws.push(DrawCmd::ShadowDynamic {
                    alpha_test: alpha_mode.is_alpha_tested(),
                    pass_offset,
                    draw_offset,
                    tex,
                    first_index,
                    index_count,
                });
            }
            return;
        }
        let (pipeline, pass_u, draw_u, mask_tex) = self.current_scene_uniforms(model, prev_model);
        let tex = mesh
            .texture
            .as_ref()
            .map(|t| t.inner.clone())
            .unwrap_or_else(|| self.ui.white_texture.clone());
        let has_headlights =
            self.active.active_lighting.car_headlight_l_intensity + self.active.active_lighting.car_headlight_r_intensity > 0.001;
        let rt_headlights = has_headlights && self.active.active_rt_headlights_allowed;
        let use_rt = matches!(self.active.active_target, TargetKind::Main)
            && draw_u.params[3] <= 0.5
            && (draw_u.params[2] >= 0.15 || rt_headlights)
            && matches!(
                pipeline,
                PipelineKind::SceneSolid
                    | PipelineKind::SceneFrontFaces
                    | PipelineKind::SceneTransparent
            );
        let pass_offset = self.push_pass_uniform(pass_u);
        let draw_offset = self.push_draw_uniform(draw_u);
        let base_vertex = self.staging.cpu_vertices.len() as u32;
        self.staging.cpu_vertices
            .extend(mesh.vertices.iter().map(GpuVertex::from_vertex));
        let first_index = self.staging.cpu_indices.len() as u32;
        self.staging.cpu_indices
            .extend(indices.iter().map(|&i| base_vertex + u32::from(i)));
        let index_count = indices.len() as u32;
        let scope = self.active.active_profile_scope;
        self.ensure_pass(true).draws.push(DrawCmd::Dynamic3D {
            pipeline,
            use_rt,
            scope,
            pass_offset,
            draw_offset,
            tex,
            mask_tex,
            first_index,
            index_count,
        });
    }

    pub fn draw_static_mesh_with_model(&mut self, mesh: &StaticMesh, model: glam::Mat4) {
        self.draw_static_mesh_with_prev_model(mesh, model, model);
    }

    pub fn draw_static_mesh_with_prev_model(
        &mut self,
        mesh: &StaticMesh,
        model: glam::Mat4,
        prev_model: glam::Mat4,
    ) {
        if mesh.inner.index_count == 0 {
            return;
        }
        if let Some((_layer, pass_offset)) = self.active.active_shadow_pass {
            let alpha_mode = self
                .active
                .active_material
                .as_ref()
                .map_or(AlphaMode::Opaque, |m| m.state.borrow().alpha_mode);
            let nm = compute_normal_matrix(model);
            let draw_u = DrawUniforms {
                model: model.to_cols_array_2d(),
                prev_model: prev_model.to_cols_array_2d(),
                normal_mat_0: nm[0],
                normal_mat_1: nm[1],
                normal_mat_2: nm[2],
                params: [0.0, 0.0, 0.0, 0.0],
                flags: [alpha_mode.to_shader_flags(), 0, 0, 0],
            };
            let draw_offset = self.push_draw_uniform(draw_u);
            if let Some(pass) = self.staging.passes.last_mut() {
                pass.draws.push(DrawCmd::ShadowStatic {
                    alpha_test: alpha_mode.is_alpha_tested(),
                    pass_offset,
                    draw_offset,
                    mesh: mesh.inner.clone(),
                });
            }
            return;
        }
        let (pipeline, pass_u, draw_u, mask_tex) = self.current_scene_uniforms(model, prev_model);
        let has_headlights =
            self.active.active_lighting.car_headlight_l_intensity + self.active.active_lighting.car_headlight_r_intensity > 0.001;
        let rt_headlights = has_headlights && self.active.active_rt_headlights_allowed;
        let use_rt = matches!(self.active.active_target, TargetKind::Main)
            && draw_u.params[3] <= 0.5
            && (draw_u.params[2] >= 0.15 || rt_headlights)
            && matches!(
                pipeline,
                PipelineKind::SceneSolid
                    | PipelineKind::SceneFrontFaces
                    | PipelineKind::SceneTransparent
            );
        let pass_offset = self.push_pass_uniform(pass_u);
        let draw_offset = self.push_draw_uniform(draw_u);
        let scope = self.active.active_profile_scope;
        self.ensure_pass(true).draws.push(DrawCmd::Static3D {
            pipeline,
            use_rt,
            scope,
            pass_offset,
            draw_offset,
            mesh: mesh.inner.clone(),
            mask_tex,
        });
    }

    pub fn draw_cloth_banner(&mut self, index_start: u32, index_count: u32, texture: &Texture2D) {
        if index_count == 0 || self.cloth.is_none() {
            return;
        }
        if self.active.active_shadow_pass.is_some() {
            return;
        }
        let (pipeline, pass_u, draw_u, _mask_tex) =
            self.current_scene_uniforms(glam::Mat4::IDENTITY, glam::Mat4::IDENTITY);
        let pass_offset = self.push_pass_uniform(pass_u);
        let draw_offset = self.push_draw_uniform(draw_u);
        self.ensure_pass(true).draws.push(DrawCmd::Cloth3D {
            pipeline,
            pass_offset,
            draw_offset,
            tex: texture.inner.clone(),
            first_index: index_start,
            index_count,
        });
    }

    pub fn draw_plane(&mut self, center: Vec3, size: Vec2, texture: Option<&Texture2D>, color: Color) {
        let hx = size.x * 0.5;
        let hz = size.y * 0.5;
        let rgba = color.to_u8_array();
        let verts = [
            Vertex {
                position: Vec3::new(center.x - hx, center.y, center.z - hz),
                uv: vec2(0.0, 0.0),
                color: rgba,
                aux: glam::Vec4::ZERO,
                normal: Vec3::Y,
            },
            Vertex {
                position: Vec3::new(center.x + hx, center.y, center.z - hz),
                uv: vec2(1.0, 0.0),
                color: rgba,
                aux: glam::Vec4::ZERO,
                normal: Vec3::Y,
            },
            Vertex {
                position: Vec3::new(center.x + hx, center.y, center.z + hz),
                uv: vec2(1.0, 1.0),
                color: rgba,
                aux: glam::Vec4::ZERO,
                normal: Vec3::Y,
            },
            Vertex {
                position: Vec3::new(center.x - hx, center.y, center.z + hz),
                uv: vec2(0.0, 1.0),
                color: rgba,
                aux: glam::Vec4::ZERO,
                normal: Vec3::Y,
            },
        ];
        let mesh = Mesh {
            vertices: verts.to_vec(),
            indices: vec![0, 1, 2, 0, 2, 3],
            texture: texture.cloned(),
        };
        self.draw_mesh_with_model(&mesh, glam::Mat4::IDENTITY);
    }

    fn push_2d_tris(
        &mut self,
        screen_w: f32,
        screen_h: f32,
        tex: Arc<GpuTexture>,
        verts: &[GpuVertex],
        indices: &[u32],
    ) {
        if indices.is_empty() || verts.is_empty() {
            return;
        }
        let base_vertex = self.staging.cpu_vertices.len() as u32;
        self.staging.cpu_vertices.extend_from_slice(verts);
        let first_index = self.staging.cpu_indices.len() as u32;
        self.staging.cpu_indices
            .extend(indices.iter().map(|&i| base_vertex + i));
        let index_count = indices.len() as u32;

        // Try to merge with previous 2D draw if same texture, same scissor & consecutive indices.
        let current_scissor = self.active.ui_scissor_stack.last().copied();
        let can_merge = self
            .staging
            .passes
            .last()
            .filter(|p| p.target == TargetKind::Main && p.kind == PassKind::Ui2D)
            .and_then(|p| p.draws.last())
            .is_some_and(|cmd| match cmd {
                DrawCmd::Dynamic2D {
                    tex: prev_tex,
                    first_index: prev_first,
                    index_count: prev_count,
                    scissor: prev_scissor,
                    ..
                } => {
                    Arc::ptr_eq(prev_tex, &tex)
                        && *prev_scissor == current_scissor
                        && prev_first + prev_count == first_index
                }
                _ => false,
            });
        if can_merge {
            if let Some(DrawCmd::Dynamic2D {
                index_count: prev_count,
                ..
            }) = self.staging.passes.last_mut().and_then(|p| p.draws.last_mut())
            {
                *prev_count += index_count;
                return;
            }
        }
        let ui_hdr_scale = if self.hdr.output_hdr_active {
            self.hdr.ui_paper_white_scale
        } else {
            0.0
        };
        let uniform_offset = self.push_uniform(&UiUniforms {
            screen_size: [screen_w, screen_h, ui_hdr_scale, 0.0],
        });
        self.active.active_target = TargetKind::Main;
        self.ensure_pass(false).draws.push(DrawCmd::Dynamic2D {
            uniform_offset,
            tex,
            first_index,
            index_count,
            scissor: current_scissor,
        });
    }

    pub fn push_2d_scissor(&mut self, dpi: f32, x: f32, y: f32, w: f32, h: f32) {
        let tw = self.surface.output_target.width.max(1);
        let th = self.surface.output_target.height.max(1);
        let x0 = ((x * dpi).floor().max(0.0) as u32).min(tw.saturating_sub(1));
        let y0 = ((y * dpi).floor().max(0.0) as u32).min(th.saturating_sub(1));
        let x1 = (((x + w) * dpi).ceil().max(0.0) as u32).clamp(x0 + 1, tw);
        let y1 = (((y + h) * dpi).ceil().max(0.0) as u32).clamp(y0 + 1, th);
        let rect = if let Some([px, py, pw, ph]) = self.active.ui_scissor_stack.last().copied() {
            let ix0 = x0.max(px);
            let iy0 = y0.max(py);
            let ix1 = x1.min(px + pw).max(ix0 + 1).min(tw);
            let iy1 = y1.min(py + ph).max(iy0 + 1).min(th);
            [ix0, iy0, (ix1 - ix0).max(1), (iy1 - iy0).max(1)]
        } else {
            [x0, y0, (x1 - x0).max(1), (y1 - y0).max(1)]
        };
        self.active.ui_scissor_stack.push(rect);
    }

    pub fn pop_2d_scissor(&mut self) {
        self.active.ui_scissor_stack.pop();
    }

    fn draw_sdf_rounded_quad(
        &mut self,
        sw: f32,
        sh: f32,
        x: f32,
        y: f32,
        w: f32,
        h: f32,
        pad: f32,
        radius: f32,
        mode: f32,
        c_tl: Color,
        c_tr: Color,
        c_br: Color,
        c_bl: Color,
    ) {
        if w <= 0.0 || h <= 0.0 {
            return;
        }
        let hw = w * 0.5;
        let hh = h * 0.5;
        let r = radius.max(0.25).min(hw.min(hh));
        let px0 = x - pad;
        let py0 = y - pad;
        let px1 = x + w + pad;
        let py1 = y + h + pad;
        let ux = hw + pad;
        let uy = hh + pad;
        let aux = [hw, hh, r, mode];
        let verts = [
            GpuVertex { position: [px0, py0, 0.0], uv: [-ux, -uy], color: c_tl.to_u8_array(), aux, normal: [0.0; 3] },
            GpuVertex { position: [px1, py0, 0.0], uv: [ux, -uy], color: c_tr.to_u8_array(), aux, normal: [0.0; 3] },
            GpuVertex { position: [px1, py1, 0.0], uv: [ux, uy], color: c_br.to_u8_array(), aux, normal: [0.0; 3] },
            GpuVertex { position: [px0, py1, 0.0], uv: [-ux, uy], color: c_bl.to_u8_array(), aux, normal: [0.0; 3] },
        ];
        self.push_2d_tris(sw, sh, self.ui.white_texture.clone(), &verts, &[0, 1, 2, 0, 2, 3]);
    }

    pub fn draw_rounded_rect(&mut self, sw: f32, sh: f32, x: f32, y: f32, w: f32, h: f32, radius: f32, color: Color) {
        self.draw_sdf_rounded_quad(sw, sh, x, y, w, h, 1.5, radius, 0.0, color, color, color, color);
    }

    #[allow(clippy::too_many_arguments)]
    pub fn draw_rounded_rect_gradient(
        &mut self,
        sw: f32,
        sh: f32,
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
        self.draw_sdf_rounded_quad(sw, sh, x, y, w, h, 1.5, radius, 0.0, c_tl, c_tr, c_br, c_bl);
    }

    #[allow(clippy::too_many_arguments)]
    pub fn draw_rounded_rect_lines(
        &mut self,
        sw: f32,
        sh: f32,
        x: f32,
        y: f32,
        w: f32,
        h: f32,
        radius: f32,
        thickness: f32,
        color: Color,
    ) {
        let t = thickness.clamp(0.5, 48.0);
        self.draw_sdf_rounded_quad(sw, sh, x, y, w, h, 1.5, radius, t, color, color, color, color);
    }

    #[allow(clippy::too_many_arguments)]
    pub fn draw_rounded_shadow(
        &mut self,
        sw: f32,
        sh: f32,
        x: f32,
        y: f32,
        w: f32,
        h: f32,
        radius: f32,
        blur: f32,
        color: Color,
    ) {
        let b = blur.clamp(2.0, 48.0);
        self.draw_sdf_rounded_quad(sw, sh, x, y, w, h, b, radius, -b, color, color, color, color);
    }

    #[allow(clippy::too_many_arguments)]
    pub fn draw_carbon_panel(
        &mut self,
        sw: f32,
        sh: f32,
        x: f32,
        y: f32,
        w: f32,
        h: f32,
        radius: f32,
        top_color: Color,
        bottom_color: Color,
        weave_strength: f32,
    ) {
        let mode = 100.0 + weave_strength.clamp(0.0, 1.0);
        self.draw_sdf_rounded_quad(
            sw,
            sh,
            x,
            y,
            w,
            h,
            1.5,
            radius,
            mode,
            top_color,
            top_color,
            bottom_color,
            bottom_color,
        );
    }

    #[allow(clippy::too_many_arguments)]
    pub fn draw_quad_gradient(
        &mut self,
        sw: f32,
        sh: f32,
        x: f32,
        y: f32,
        w: f32,
        h: f32,
        c_tl: Color,
        c_tr: Color,
        c_br: Color,
        c_bl: Color,
    ) {
        if w <= 0.0 || h <= 0.0 {
            return;
        }
        let verts = [
            GpuVertex { position: [x, y, 0.0], uv: [0.0, 0.0], color: c_tl.to_u8_array(), aux: [0.0; 4], normal: [0.0; 3] },
            GpuVertex { position: [x + w, y, 0.0], uv: [1.0, 0.0], color: c_tr.to_u8_array(), aux: [0.0; 4], normal: [0.0; 3] },
            GpuVertex { position: [x + w, y + h, 0.0], uv: [1.0, 1.0], color: c_br.to_u8_array(), aux: [0.0; 4], normal: [0.0; 3] },
            GpuVertex { position: [x, y + h, 0.0], uv: [0.0, 1.0], color: c_bl.to_u8_array(), aux: [0.0; 4], normal: [0.0; 3] },
        ];
        self.push_2d_tris(sw, sh, self.ui.white_texture.clone(), &verts, &[0, 1, 2, 0, 2, 3]);
    }

    pub fn draw_aa_polyline(
        &mut self,
        sw: f32,
        sh: f32,
        points: &[Vec2],
        thickness: f32,
        color: Color,
    ) {
        if points.len() < 2 {
            return;
        }
        let half = (thickness * 0.5).max(0.35);
        let feather = 0.85_f32;
        let core = color.to_u8_array();
        let edge = [core[0], core[1], core[2], 0];
        let mut verts = Vec::with_capacity(points.len() * 8);
        let mut indices = Vec::with_capacity(points.len() * 18);
        for seg in points.windows(2) {
            let (p0, p1) = (seg[0], seg[1]);
            let d = p1 - p0;
            let len = d.length();
            if len < 1e-4 {
                continue;
            }
            let n = vec2(-d.y / len, d.x / len);
            let outer = n * (half + feather);
            let inner = n * (half - 0.15).max(0.15);
            let b = verts.len() as u32;
            let v = |p: Vec2, c: [u8; 4]| GpuVertex {
                position: [p.x, p.y, 0.0],
                uv: [0.5, 0.5],
                color: c,
                aux: [0.0; 4],
                normal: [0.0; 3],
            };
            verts.push(v(p0 - outer, edge)); // 0
            verts.push(v(p0 - inner, core)); // 1
            verts.push(v(p0 + inner, core)); // 2
            verts.push(v(p0 + outer, edge)); // 3
            verts.push(v(p1 - outer, edge)); // 4
            verts.push(v(p1 - inner, core)); // 5
            verts.push(v(p1 + inner, core)); // 6
            verts.push(v(p1 + outer, edge)); // 7
            indices.extend_from_slice(&[
                b, b + 4, b + 5, b, b + 5, b + 1,
                b + 1, b + 5, b + 6, b + 1, b + 6, b + 2,
                b + 2, b + 6, b + 7, b + 2, b + 7, b + 3,
            ]);
        }
        if !indices.is_empty() {
            self.push_2d_tris(sw, sh, self.ui.white_texture.clone(), &verts, &indices);
        }
    }

    pub fn draw_curve_area(
        &mut self,
        sw: f32,
        sh: f32,
        points: &[Vec2],
        baseline_y: f32,
        top_color: Color,
        bottom_color: Color,
    ) {
        if points.len() < 2 {
            return;
        }
        let ct = top_color.to_u8_array();
        let cb = bottom_color.to_u8_array();
        let mut verts = Vec::with_capacity(points.len() * 2);
        let mut indices = Vec::with_capacity((points.len() - 1) * 6);
        for (i, p) in points.iter().enumerate() {
            verts.push(GpuVertex {
                position: [p.x, p.y, 0.0],
                uv: [0.5, 0.0],
                color: ct,
                aux: [0.0; 4],
                normal: [0.0; 3],
            });
            verts.push(GpuVertex {
                position: [p.x, baseline_y, 0.0],
                uv: [0.5, 1.0],
                color: cb,
                aux: [0.0; 4],
                normal: [0.0; 3],
            });
            if i + 1 < points.len() {
                let b = (i * 2) as u32;
                indices.extend_from_slice(&[b, b + 2, b + 3, b, b + 3, b + 1]);
            }
        }
        self.push_2d_tris(sw, sh, self.ui.white_texture.clone(), &verts, &indices);
    }

    pub fn draw_filled_polygon(&mut self, sw: f32, sh: f32, points: &[Vec2], color: Color) {
        if points.len() < 3 {
            return;
        }
        let c = color.to_u8_array();
        let verts: Vec<GpuVertex> = points
            .iter()
            .map(|p| GpuVertex {
                position: [p.x, p.y, 0.0],
                uv: [0.5, 0.5],
                color: c,
                aux: [0.0; 4],
                normal: [0.0; 3],
            })
            .collect();
        let mut indices = Vec::with_capacity((points.len() - 2) * 3);
        for i in 1..(points.len() - 1) {
            indices.extend_from_slice(&[0, i as u32, (i + 1) as u32]);
        }
        self.push_2d_tris(sw, sh, self.ui.white_texture.clone(), &verts, &indices);
    }

    #[allow(clippy::too_many_arguments)]
    pub fn draw_ring_arc(
        &mut self,
        sw: f32,
        sh: f32,
        cx: f32,
        cy: f32,
        r_inner: f32,
        r_outer: f32,
        start_rad: f32,
        end_rad: f32,
        color: Color,
    ) {
        let span = (end_rad - start_rad).abs();
        if span < 1e-4 || r_outer <= r_inner {
            return;
        }
        let segs = ((span / std::f32::consts::TAU) * 48.0).ceil().clamp(6.0, 64.0) as usize;
        let c = color.to_u8_array();
        let mut verts = Vec::with_capacity((segs + 1) * 2);
        let mut indices = Vec::with_capacity(segs * 6);
        for i in 0..=segs {
            let t = i as f32 / segs as f32;
            let a = start_rad + (end_rad - start_rad) * t;
            let (s, co) = a.sin_cos();
            verts.push(GpuVertex {
                position: [cx + co * r_inner, cy + s * r_inner, 0.0],
                uv: [0.5, 0.5],
                color: c,
                aux: [0.0; 4],
                normal: [0.0; 3],
            });
            verts.push(GpuVertex {
                position: [cx + co * r_outer, cy + s * r_outer, 0.0],
                uv: [0.5, 0.5],
                color: c,
                aux: [0.0; 4],
                normal: [0.0; 3],
            });
            if i < segs {
                let b = (i * 2) as u32;
                indices.extend_from_slice(&[b, b + 1, b + 3, b, b + 3, b + 2]);
            }
        }
        self.push_2d_tris(sw, sh, self.ui.white_texture.clone(), &verts, &indices);
    }

    pub fn draw_circle_outline(
        &mut self,
        sw: f32,
        sh: f32,
        cx: f32,
        cy: f32,
        r: f32,
        thickness: f32,
        color: Color,
    ) {
        let half = (thickness * 0.5).max(0.4);
        self.draw_ring_arc(
            sw,
            sh,
            cx,
            cy,
            (r - half).max(0.0),
            r + half,
            0.0,
            std::f32::consts::TAU,
            color,
        );
    }

    pub fn draw_rectangle(&mut self, sw: f32, sh: f32, x: f32, y: f32, w: f32, h: f32, color: Color) {
        let c = color.to_u8_array();
        let verts = [
            GpuVertex { position: [x, y, 0.0], uv: [0.0, 0.0], color: c, aux: [0.0; 4], normal: [0.0; 3] },
            GpuVertex { position: [x + w, y, 0.0], uv: [1.0, 0.0], color: c, aux: [0.0; 4], normal: [0.0; 3] },
            GpuVertex { position: [x + w, y + h, 0.0], uv: [1.0, 1.0], color: c, aux: [0.0; 4], normal: [0.0; 3] },
            GpuVertex { position: [x, y + h, 0.0], uv: [0.0, 1.0], color: c, aux: [0.0; 4], normal: [0.0; 3] },
        ];
        self.push_2d_tris(sw, sh, self.ui.white_texture.clone(), &verts, &[0, 1, 2, 0, 2, 3]);
    }

    pub fn draw_rectangle_lines(
        &mut self,
        sw: f32,
        sh: f32,
        x: f32,
        y: f32,
        w: f32,
        h: f32,
        thickness: f32,
        color: Color,
    ) {
        let t = thickness.max(0.5);
        self.draw_rectangle(sw, sh, x, y, w, t, color);
        self.draw_rectangle(sw, sh, x, y + h - t, w, t, color);
        self.draw_rectangle(sw, sh, x, y + t, t, (h - 2.0 * t).max(0.0), color);
        self.draw_rectangle(sw, sh, x + w - t, y + t, t, (h - 2.0 * t).max(0.0), color);
    }

    pub fn draw_line(
        &mut self,
        sw: f32,
        sh: f32,
        x1: f32,
        y1: f32,
        x2: f32,
        y2: f32,
        thickness: f32,
        color: Color,
    ) {
        let dx = x2 - x1;
        let dy = y2 - y1;
        let len = (dx * dx + dy * dy).sqrt();
        if len < 1e-4 {
            return;
        }
        let half = thickness * 0.5;
        let nx = -dy / len * half;
        let ny = dx / len * half;
        let c = color.to_u8_array();
        let verts = [
            GpuVertex { position: [x1 + nx, y1 + ny, 0.0], uv: [0.0, 0.0], color: c, aux: [0.0; 4], normal: [0.0; 3] },
            GpuVertex { position: [x2 + nx, y2 + ny, 0.0], uv: [1.0, 0.0], color: c, aux: [0.0; 4], normal: [0.0; 3] },
            GpuVertex { position: [x2 - nx, y2 - ny, 0.0], uv: [1.0, 1.0], color: c, aux: [0.0; 4], normal: [0.0; 3] },
            GpuVertex { position: [x1 - nx, y1 - ny, 0.0], uv: [0.0, 1.0], color: c, aux: [0.0; 4], normal: [0.0; 3] },
        ];
        self.push_2d_tris(sw, sh, self.ui.white_texture.clone(), &verts, &[0, 1, 2, 0, 2, 3]);
    }

    pub fn draw_circle(&mut self, sw: f32, sh: f32, cx: f32, cy: f32, r: f32, color: Color) {
        const SEGS: usize = 24;
        let c = color.to_u8_array();
        let mut verts = Vec::with_capacity(SEGS + 1);
        verts.push(GpuVertex {
            position: [cx, cy, 0.0],
            uv: [0.5, 0.5],
            color: c,
            aux: [0.0; 4],
            normal: [0.0; 3],
        });
        for i in 0..SEGS {
            let a = (i as f32) * std::f32::consts::TAU / (SEGS as f32);
            verts.push(GpuVertex {
                position: [cx + a.cos() * r, cy + a.sin() * r, 0.0],
                uv: [0.5, 0.5],
                color: c,
                aux: [0.0; 4],
                normal: [0.0; 3],
            });
        }
        let mut indices = Vec::with_capacity(SEGS * 3);
        for i in 0..SEGS {
            let next = if i + 1 == SEGS { 1 } else { (i + 2) as u32 };
            indices.extend_from_slice(&[0, (i + 1) as u32, next]);
        }
        self.push_2d_tris(sw, sh, self.ui.white_texture.clone(), &verts, &indices);
    }

    pub fn draw_texture_ex(
        &mut self,
        sw: f32,
        sh: f32,
        texture: &Texture2D,
        x: f32,
        y: f32,
        color: Color,
        params: DrawTextureParams,
    ) {
        let tw = texture.width().max(1.0);
        let th = texture.height().max(1.0);
        let (mut u0, mut v0, mut u1, mut v1, src_w, src_h) = if let Some(s) = params.source {
            (
                s.x / tw,
                s.y / th,
                (s.x + s.w) / tw,
                (s.y + s.h) / th,
                s.w,
                s.h,
            )
        } else {
            (0.0, 0.0, 1.0, 1.0, tw, th)
        };
        if params.flip_x {
            std::mem::swap(&mut u0, &mut u1);
        }
        if params.flip_y {
            std::mem::swap(&mut v0, &mut v1);
        }
        let dest = params.dest_size.unwrap_or(vec2(src_w, src_h));
        let c = color.to_u8_array();
        let verts = [
            GpuVertex { position: [x, y, 0.0], uv: [u0, v0], color: c, aux: [0.0; 4], normal: [0.0; 3] },
            GpuVertex { position: [x + dest.x, y, 0.0], uv: [u1, v0], color: c, aux: [0.0; 4], normal: [0.0; 3] },
            GpuVertex { position: [x + dest.x, y + dest.y, 0.0], uv: [u1, v1], color: c, aux: [0.0; 4], normal: [0.0; 3] },
            GpuVertex { position: [x, y + dest.y, 0.0], uv: [u0, v1], color: c, aux: [0.0; 4], normal: [0.0; 3] },
        ];
        self.push_2d_tris(sw, sh, texture.inner.clone(), &verts, &[0, 1, 2, 0, 2, 3]);
    }

    pub fn draw_text(&mut self, sw: f32, sh: f32, text: &str, x: f32, y: f32, font_size: f32, color: Color) {
        if text.is_empty() {
            return;
        }
        let char_h = font_size * 0.72;
        let char_w = char_h * 0.68;
        let top_y = y - char_h * 0.85;
        let aw = self.ui.debug_font.width as f32;
        let ah = self.ui.debug_font.height as f32;
        let c = color.to_u8_array();
        let mut verts = Vec::with_capacity(text.chars().count() * 4);
        let mut indices = Vec::with_capacity(text.chars().count() * 6);
        let mut pen_x = x;
        for ch in text.chars() {
            if ch != ' ' {
                let r = self.ui.debug_font.glyph_rect(ch);
                let u0 = r.x / aw;
                let v0 = r.y / ah;
                let u1 = (r.x + r.w) / aw;
                let v1 = (r.y + r.h) / ah;
                let base = verts.len() as u32;
                verts.push(GpuVertex { position: [pen_x, top_y, 0.0], uv: [u0, v0], color: c, aux: [0.0; 4], normal: [0.0; 3] });
                verts.push(GpuVertex { position: [pen_x + char_w, top_y, 0.0], uv: [u1, v0], color: c, aux: [0.0; 4], normal: [0.0; 3] });
                verts.push(GpuVertex { position: [pen_x + char_w, top_y + char_h, 0.0], uv: [u1, v1], color: c, aux: [0.0; 4], normal: [0.0; 3] });
                verts.push(GpuVertex { position: [pen_x, top_y + char_h, 0.0], uv: [u0, v1], color: c, aux: [0.0; 4], normal: [0.0; 3] });
                indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
            }
            pen_x += char_w;
        }
        let font_tex = self.ui.debug_font_texture.clone();
        self.push_2d_tris(sw, sh, font_tex, &verts, &indices);
    }

    pub fn draw_gpu_particles(&mut self, mode: super::GpuParticleDrawMode) {
        if self.active.active_shadow_pass.is_some() {
            return;
        }
        let (_, pass_u, _, _) =
            self.current_scene_uniforms(glam::Mat4::IDENTITY, glam::Mat4::IDENTITY);
        let pass_offset = self.push_pass_uniform(pass_u);
        self.ensure_pass(true).draws.push(DrawCmd::GpuParticles {
            pass_offset,
            mode,
        });
    }

}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn halton_and_taa_jitter_stay_within_half_pixel() {
        assert!((halton(1, 2) - 0.5).abs() < 1e-6);
        assert!((halton(2, 2) - 0.25).abs() < 1e-6);
        assert!((halton(3, 2) - 0.75).abs() < 1e-6);
        assert!((halton(1, 3) - (1.0 / 3.0)).abs() < 1e-6);
        assert!((halton(2, 3) - (2.0 / 3.0)).abs() < 1e-6);
        for i in 0..32 {
            let [jx, jy] = taa_jitter_px(i);
            assert!(jx >= -0.5 && jx < 0.5, "jx out of bounds: {jx}");
            assert!(jy >= -0.5 && jy < 0.5, "jy out of bounds: {jy}");
        }
        assert_eq!(taa_jitter_px(0), taa_jitter_px(16));
    }

    #[test]
    fn taa_jitter_matrix_shifts_ndc_xy_and_preserves_zw() {
        let proj = glam::Mat4::perspective_rh(60.0_f32.to_radians(), 16.0 / 9.0, 0.1, 500.0);
        let view = glam::Mat4::look_at_rh(glam::vec3(0.0, 2.0, 5.0), glam::Vec3::ZERO, glam::Vec3::Y);
        let mvp = proj * view;
        let w = 1920.0_f32;
        let h = 1080.0_f32;
        let [jx_px, jy_px] = taa_jitter_px(5);
        let jmat = glam::Mat4::from_translation(glam::vec3(
            (2.0 * jx_px) / w,
            (-2.0 * jy_px) / h,
            0.0,
        ));
        let p = glam::vec4(1.2, 0.5, -3.4, 1.0);
        let c_base = mvp * p;
        let c_jit = (jmat * mvp) * p;
        assert!((c_jit.w - c_base.w).abs() < 1e-5);
        assert!((c_jit.z - c_base.z).abs() < 1e-5);
        let ndc_base = c_base.truncate() / c_base.w;
        let ndc_jit = c_jit.truncate() / c_jit.w;
        assert!(((ndc_jit.x - ndc_base.x) - (2.0 * jx_px / w)).abs() < 1e-5);
        assert!(((ndc_jit.y - ndc_base.y) - (-2.0 * jy_px / h)).abs() < 1e-5);
    }
}
