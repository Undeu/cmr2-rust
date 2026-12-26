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
                camera_vp: self.active.active_camera_mvp.unwrap_or(glam::Mat4::IDENTITY),
                camera_pos: self.active.active_camera_eye,
                camera_fovy: self.active.active_camera_fovy,
                camera_z_near: self.active.active_camera_z_near,
                camera_z_far: self.active.active_camera_z_far,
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
            camera_vp: self.active.active_camera_mvp.unwrap_or(glam::Mat4::IDENTITY),
            camera_pos: self.active.active_camera_eye,
            camera_fovy: self.active.active_camera_fovy,
            camera_z_near: self.active.active_camera_z_near,
            camera_z_far: self.active.active_camera_z_far,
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
        self.active.active_camera_mvp = Some(mvp);
        self.active.active_camera_eye = cam.position;
        self.active.active_camera_fovy = cam.fovy;
        self.active.active_camera_z_near = cam.z_near.max(0.01);
        self.active.active_camera_z_far = cam.z_far.max(cam.z_near + 1.0);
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
        if can_upgrade_empty_clear {
            if let Some(last) = self.staging.passes.last_mut() {
                let overlay = last.clear_color_srgb.is_none();
                last.kind = PassKind::Scene3D { overlay };
                last.viewport = self.active.active_viewport;
                last.scissor = self.active.active_scissor;
                last.camera_vp = mvp;
                last.camera_pos = self.active.active_camera_eye;
                last.camera_fovy = cam.fovy;
                last.camera_z_near = self.active.active_camera_z_near;
                last.camera_z_far = self.active.active_camera_z_far;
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
                lens_params: self.active.active_lens_params,
                lighting: self.active.active_lighting.clone(),
                draws: Vec::new(),
            });
        }
    }

    pub fn set_default_camera(&mut self) {
        self.active.active_target = TargetKind::Main;
        self.active.active_camera_mvp = None;
        self.active.active_viewport = None;
        self.active.active_scissor = None;
        self.active.active_lens_params = LensFrameParams::default();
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
        self.queue.write_buffer(
            &self.sky.sky_lut_uniform_buf,
            0,
            bytemuck::bytes_of(&uniforms),
        );
        self.sky.sky_lut_dirty = true;
    }

    pub fn set_celestial_uniforms(&mut self, uniforms: SkyCelestialUniforms) {
        self.queue.write_buffer(
            &self.sky.celestial_uniform_buf,
            0,
            bytemuck::bytes_of(&uniforms),
        );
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
    ) -> (PipelineKind, PassUniforms, DrawUniforms, Option<Arc<GpuTexture>>) {
        let vp = self.active.active_camera_mvp.unwrap_or(glam::Mat4::IDENTITY);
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
        self.draw_mesh_indexed_with_model(mesh, &mesh.indices, model);
    }

    pub fn draw_mesh_indexed_with_model(
        &mut self,
        mesh: &Mesh,
        indices: &[u16],
        model: glam::Mat4,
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
        let (pipeline, pass_u, draw_u, mask_tex) = self.current_scene_uniforms(model);
        let tex = mesh
            .texture
            .as_ref()
            .map(|t| t.inner.clone())
            .unwrap_or_else(|| self.ui.white_texture.clone());
        let has_headlights =
            self.active.active_lighting.car_headlight_l_intensity + self.active.active_lighting.car_headlight_r_intensity > 0.001;
        let use_rt = matches!(self.active.active_target, TargetKind::Main)
            && draw_u.params[3] <= 0.5
            && (draw_u.params[2] >= 0.15 || has_headlights)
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
        self.ensure_pass(true).draws.push(DrawCmd::Dynamic3D {
            pipeline,
            use_rt,
            pass_offset,
            draw_offset,
            tex,
            mask_tex,
            first_index,
            index_count,
        });
    }

    pub fn draw_static_mesh_with_model(&mut self, mesh: &StaticMesh, model: glam::Mat4) {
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
        let (pipeline, pass_u, draw_u, mask_tex) = self.current_scene_uniforms(model);
        let has_headlights =
            self.active.active_lighting.car_headlight_l_intensity + self.active.active_lighting.car_headlight_r_intensity > 0.001;
        let use_rt = matches!(self.active.active_target, TargetKind::Main)
            && draw_u.params[3] <= 0.5
            && (draw_u.params[2] >= 0.15 || has_headlights)
            && matches!(
                pipeline,
                PipelineKind::SceneSolid
                    | PipelineKind::SceneFrontFaces
                    | PipelineKind::SceneTransparent
            );
        let pass_offset = self.push_pass_uniform(pass_u);
        let draw_offset = self.push_draw_uniform(draw_u);
        self.ensure_pass(true).draws.push(DrawCmd::Static3D {
            pipeline,
            use_rt,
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
        let (pipeline, pass_u, draw_u, _mask_tex) = self.current_scene_uniforms(glam::Mat4::IDENTITY);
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

        // Try to merge with previous 2D draw if same texture & consecutive indices.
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
                    ..
                } => Arc::ptr_eq(prev_tex, &tex) && prev_first + prev_count == first_index,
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
        });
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
        let (_, pass_u, _, _) = self.current_scene_uniforms(glam::Mat4::IDENTITY);
        let pass_offset = self.push_pass_uniform(pass_u);
        self.ensure_pass(true).draws.push(DrawCmd::GpuParticles {
            pass_offset,
            mode,
        });
    }

}
