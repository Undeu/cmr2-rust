use std::sync::Arc;

use super::super::material::PipelineKind;
use super::super::types::Image;
use super::color::{hdr_scrgb_pixel_to_sdr_rgba8, srgb_color_to_linear, srgb_to_linear_f32};
use super::profiler::ProfileSpanKind;
use super::{
    DrawCmd, DrawUniforms, GpuState, GpuStaticMesh, GpuTexture, GpuVertex, PassKind, PassUniforms,
    SceneGpuScope, ShadowPassUniforms, TargetKind, UiUniforms,
};

impl GpuState {
    fn ensure_dynamic_buffers(&mut self) {
        if self.staging.cpu_vertices.len() > self.staging.dyn_vertex_cap {
            self.staging.dyn_vertex_cap = self.staging.cpu_vertices.len().next_power_of_two();
            self.staging.dyn_vertex_buf = self.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("dyn-vb"),
                size: (self.staging.dyn_vertex_cap * std::mem::size_of::<GpuVertex>()) as u64,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
        }
        if self.staging.cpu_indices.len() > self.staging.dyn_index_cap {
            self.staging.dyn_index_cap = self.staging.cpu_indices.len().next_power_of_two();
            self.staging.dyn_index_buf = self.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("dyn-ib"),
                size: (self.staging.dyn_index_cap * std::mem::size_of::<u32>()) as u64,
                usage: wgpu::BufferUsages::INDEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
        }
        let max_slot = std::mem::size_of::<PassUniforms>()
            .max(std::mem::size_of::<DrawUniforms>())
            .max(std::mem::size_of::<ShadowPassUniforms>())
            .max(std::mem::size_of::<UiUniforms>())
            .next_multiple_of(self.surface.uniform_stride as usize);
        let needed_u = self.staging.cpu_uniforms.len() + max_slot;
        if needed_u > self.staging.dyn_uniform_cap {
            self.staging.dyn_uniform_cap = needed_u.next_power_of_two();
            self.staging.dyn_uniform_buf = self.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("dyn-ub"),
                size: self.staging.dyn_uniform_cap as u64,
                usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            let (spbg, lpbg, dubg, shbg, ubg) = Self::create_uniform_bind_groups(
                &self.device,
                &self.layouts.scene_pass_layout,
                &self.layouts.light_pass_layout,
                &self.layouts.draw_uniform_layout,
                &self.layouts.shadow_pass_layout,
                &self.layouts.ui_uniform_layout,
                &self.shadows.shadow_array_view,
                &self.samplers.sampler_shadow,
                &self.sky.sky_lut_view,
                &self.samplers.sampler_sky_lut,
                &self.staging.dyn_uniform_buf,
            );
            self.staging.scene_pass_bg = spbg;
            self.staging.light_pass_bg = lpbg;
            self.staging.draw_uniform_bg = dubg;
            self.staging.shadow_pass_bg = shbg;
            self.staging.ui_uniform_bg = ubg;
        }
    }

    pub fn flush_passes(&mut self) {
        if self.staging.passes.is_empty() {
            return;
        }
        if self.sky.sky_lut_dirty
            || self
                .staging
                .passes
                .iter()
                .any(|p| !matches!(p.kind, PassKind::Ui2D))
        {
            self.ensure_3d_ready();
        }
        self.ensure_dynamic_buffers();
        let _ = self.device.poll(wgpu::PollType::Poll);

        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("frame-encoder"),
            });

        if let Some(u) = self.sky.pending_sky_lut_uniforms.take() {
            super::stage_write_buffer(
                &mut self.staging.belt,
                &mut encoder,
                &self.sky.sky_lut_uniform_buf,
                0,
                bytemuck::bytes_of(&u),
            );
        }
        if let Some(u) = self.sky.pending_celestial_uniforms.take() {
            super::stage_write_buffer(
                &mut self.staging.belt,
                &mut encoder,
                &self.sky.celestial_uniform_buf,
                0,
                bytemuck::bytes_of(&u),
            );
        }
        if let Some(cloth) = &mut self.cloth
            && let Some(vert_offset) = cloth.pending_offset.take()
            && !cloth.pending_verts.is_empty()
        {
            let byte_offset = u64::from(vert_offset) * std::mem::size_of::<GpuVertex>() as u64;
            super::stage_write_buffer(
                &mut self.staging.belt,
                &mut encoder,
                &cloth.vertex_buf,
                byte_offset,
                bytemuck::cast_slice(&cloth.pending_verts),
            );
            cloth.pending_verts.clear();
        }
        if !self.staging.cpu_vertices.is_empty() {
            super::stage_write_buffer(
                &mut self.staging.belt,
                &mut encoder,
                &self.staging.dyn_vertex_buf,
                0,
                bytemuck::cast_slice(&self.staging.cpu_vertices),
            );
        }
        if !self.staging.cpu_indices.is_empty() {
            super::stage_write_buffer(
                &mut self.staging.belt,
                &mut encoder,
                &self.staging.dyn_index_buf,
                0,
                bytemuck::cast_slice(&self.staging.cpu_indices),
            );
        }
        if !self.staging.cpu_uniforms.is_empty() {
            super::stage_write_buffer(
                &mut self.staging.belt,
                &mut encoder,
                &self.staging.dyn_uniform_buf,
                0,
                &self.staging.cpu_uniforms,
            );
        }

        let mut profiler = self.profiler.take();
        if self.sky.sky_lut_dirty {
            let ts_writes = profiler
                .as_mut()
                .and_then(|p| p.alloc_span(ProfileSpanKind::SkyLut));
            let mut spass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("sky-lut-gen-pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &self.sky.sky_lut_view,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: None,
                timestamp_writes: ts_writes,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            spass.set_pipeline(&self.pipelines.gpu_3d.as_ref().expect("3D GPU ready").pipelines.pipeline_sky_lut);
            spass.set_bind_group(0, &self.sky.sky_lut_gen_bg, &[]);
            spass.draw(0..3, 0..1);
            self.sky.sky_lut_dirty = false;
        }

        #[derive(Clone, Copy, PartialEq, Eq)]
        enum LayoutGroup {
            Scene3D,
            Scene3DRt,
            Sky,
            Effects,
            Mirror,
        }

        #[derive(Clone, Copy, PartialEq, Eq)]
        enum VbState {
            Dynamic,
            Static(*const GpuStaticMesh),
            Cloth,
        }

        if let Some(p) = &mut profiler {
            p.current.dyn_verts = p.current.dyn_verts.saturating_add(self.staging.cpu_vertices.len() as u32);
        }

        // Dispatch GPU particle compute pass strictly BEFORE the first 3D render pass.
        if let Some(particles) = &mut self.particles {
            let vp_h = self.surface.output_target.height;
            let mirror_h = self
                .render_targets
                .iter()
                .find_map(|rt| rt.as_ref().map(|r| r.color_tex.height))
                .unwrap_or(256);
            let ts_writes = profiler
                .as_mut()
                .and_then(|p| p.alloc_compute_span(ProfileSpanKind::ParticlesCompute));
            particles.dispatch_compute(
                &self.queue,
                &mut self.staging.belt,
                &mut encoder,
                vp_h,
                mirror_h,
                ts_writes,
            );
        }

        let mut passes = std::mem::take(&mut self.staging.passes);
        for pass in &passes {
            match pass.kind {
                PassKind::ShadowCascade(layer) => {
                    let ts_writes = profiler.as_mut().and_then(|p| match layer {
                        0 => p.alloc_span(ProfileSpanKind::ShadowC0),
                        1 => p.alloc_span(ProfileSpanKind::ShadowC1),
                        2 => p.alloc_span(ProfileSpanKind::ShadowHeadlight),
                        _ => None,
                    });
                    let mut rpass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                        label: Some("csm-shadow-pass"),
                        color_attachments: &[],
                        depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                            view: &self.shadows.shadow_layer_views[layer],
                            depth_ops: Some(wgpu::Operations {
                                load: wgpu::LoadOp::Clear(1.0),
                                store: wgpu::StoreOp::Store,
                            }),
                            stencil_ops: None,
                        }),
                        timestamp_writes: ts_writes,
                        occlusion_query_set: None,
                        multiview_mask: None,
                    });

                    let mut last_alpha_test: Option<bool> = None;
                    let mut last_pass_offset: Option<u32> = None;
                    let mut last_draw_offset: Option<u32> = None;
                    let mut last_vb: Option<VbState> = None;
                    let mut last_tex_ptr: Option<*const GpuTexture> = None;

                    for cmd in &pass.draws {
                        let (alpha_test, pass_offset, draw_offset, tex, static_mesh, dyn_range) =
                            match cmd {
                                DrawCmd::ShadowDynamic {
                                    alpha_test,
                                    pass_offset,
                                    draw_offset,
                                    tex,
                                    first_index,
                                    index_count,
                                } => (
                                    *alpha_test,
                                    *pass_offset,
                                    *draw_offset,
                                    tex,
                                    None,
                                    Some((*first_index, *index_count)),
                                ),
                                DrawCmd::ShadowStatic {
                                    alpha_test,
                                    pass_offset,
                                    draw_offset,
                                    mesh,
                                } => {
                                    let tex = mesh
                                        .texture
                                        .as_ref()
                                        .map(|t| &t.inner)
                                        .unwrap_or(&self.ui.white_texture);
                                    (*alpha_test, *pass_offset, *draw_offset, tex, Some(mesh), None)
                                }
                                _ => continue,
                            };

                        if last_alpha_test != Some(alpha_test) {
                            rpass.set_pipeline(if alpha_test {
                                &self.pipelines.gpu_3d.as_ref().expect("3D GPU ready").pipelines.pipeline_shadow_alpha
                            } else {
                                &self.pipelines.gpu_3d.as_ref().expect("3D GPU ready").pipelines.pipeline_shadow_opaque
                            });
                            last_alpha_test = Some(alpha_test);
                            last_pass_offset = None;
                            last_draw_offset = None;
                            last_tex_ptr = None;
                        }
                        if last_pass_offset != Some(pass_offset) {
                            rpass.set_bind_group(0, &self.staging.shadow_pass_bg, &[pass_offset]);
                            last_pass_offset = Some(pass_offset);
                        }
                        if last_draw_offset != Some(draw_offset) {
                            rpass.set_bind_group(1, &self.staging.draw_uniform_bg, &[draw_offset]);
                            last_draw_offset = Some(draw_offset);
                        }
                        if alpha_test {
                            let tex_ptr = Arc::as_ptr(tex);
                            if last_tex_ptr != Some(tex_ptr) {
                                let tex_bg = tex.bind_group.lock().unwrap_or_else(|e| e.into_inner());
                                rpass.set_bind_group(2, &*tex_bg, &[]);
                                last_tex_ptr = Some(tex_ptr);
                            }
                        }
                        if let Some(mesh) = static_mesh {
                            let vb = VbState::Static(Arc::as_ptr(mesh));
                            if last_vb != Some(vb) {
                                rpass.set_vertex_buffer(0, mesh.vertex_buffer.slice(..));
                                rpass.set_index_buffer(
                                    mesh.index_buffer.slice(..),
                                    wgpu::IndexFormat::Uint32,
                                );
                                last_vb = Some(vb);
                            }
                            rpass.draw_indexed(0..mesh.index_count, 0, 0..1);
                            if let Some(p) = &mut profiler {
                                p.current.shadow_draws += 1;
                                p.current.shadow_tris += mesh.index_count / 3;
                            }
                        } else if let Some((first_index, index_count)) = dyn_range {
                            if last_vb != Some(VbState::Dynamic) {
                                rpass.set_vertex_buffer(0, self.staging.dyn_vertex_buf.slice(..));
                                rpass.set_index_buffer(
                                    self.staging.dyn_index_buf.slice(..),
                                    wgpu::IndexFormat::Uint32,
                                );
                                last_vb = Some(VbState::Dynamic);
                            }
                            rpass.draw_indexed(first_index..(first_index + index_count), 0, 0..1);
                            if let Some(p) = &mut profiler {
                                p.current.shadow_draws += 1;
                                p.current.shadow_tris += index_count / 3;
                            }
                        }
                    }
                }
                PassKind::Ui2D => {
                    let load_color = if let Some(clear) = pass.clear_color_srgb {
                        if self.hdr.output_hdr_active {
                            let scale = f64::from(self.hdr.ui_paper_white_scale);
                            wgpu::LoadOp::Clear(wgpu::Color {
                                r: f64::from(srgb_to_linear_f32(clear.r)) * scale,
                                g: f64::from(srgb_to_linear_f32(clear.g)) * scale,
                                b: f64::from(srgb_to_linear_f32(clear.b)) * scale,
                                a: f64::from(clear.a),
                            })
                        } else {
                            wgpu::LoadOp::Clear(wgpu::Color {
                                r: f64::from(clear.r),
                                g: f64::from(clear.g),
                                b: f64::from(clear.b),
                                a: f64::from(clear.a),
                            })
                        }
                    } else if !self.staging.main_color_initialized {
                        wgpu::LoadOp::Clear(wgpu::Color::BLACK)
                    } else {
                        wgpu::LoadOp::Load
                    };
                    self.staging.main_color_initialized = true;

                    let ts_writes = profiler.as_mut().and_then(|p| p.alloc_span(ProfileSpanKind::Ui2D));
                    let mut rpass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                        label: Some("ui2d-pass"),
                        color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                            view: &self.surface.output_target.output_color_view,
                            depth_slice: None,
                            resolve_target: None,
                            ops: wgpu::Operations {
                                load: load_color,
                                store: wgpu::StoreOp::Store,
                            },
                        })],
                        depth_stencil_attachment: None,
                        timestamp_writes: ts_writes,
                        occlusion_query_set: None,
                        multiview_mask: None,
                    });

                    let mut pipeline_bound = false;
                    let mut vb_bound = false;
                    let mut last_u_offset: Option<u32> = None;
                    let mut last_tex_ptr: Option<*const GpuTexture> = None;
                    let mut last_scissor: Option<[u32; 4]> = None;
                    let full_w = self.surface.output_target.width.max(1);
                    let full_h = self.surface.output_target.height.max(1);

                    for cmd in &pass.draws {
                        let DrawCmd::Dynamic2D {
                            uniform_offset,
                            tex,
                            first_index,
                            index_count,
                            scissor,
                        } = cmd
                        else {
                            continue;
                        };
                        if !pipeline_bound {
                            rpass.set_pipeline(if self.hdr.output_hdr_active {
                                &self.pipelines.pipeline_ui2d_hdr
                            } else {
                                &self.pipelines.pipeline_ui2d_sdr
                            });
                            pipeline_bound = true;
                        }
                        if last_scissor != *scissor {
                            if let Some([sx, sy, sw, sh]) = *scissor {
                                let x0 = sx.min(full_w.saturating_sub(1));
                                let y0 = sy.min(full_h.saturating_sub(1));
                                let w = sw.max(1).min(full_w - x0);
                                let h = sh.max(1).min(full_h - y0);
                                rpass.set_scissor_rect(x0, y0, w, h);
                            } else {
                                rpass.set_scissor_rect(0, 0, full_w, full_h);
                            }
                            last_scissor = *scissor;
                        }
                        if last_u_offset != Some(*uniform_offset) {
                            rpass.set_bind_group(0, &self.staging.ui_uniform_bg, &[*uniform_offset]);
                            last_u_offset = Some(*uniform_offset);
                        }
                        let tex_ptr = Arc::as_ptr(tex);
                        if last_tex_ptr != Some(tex_ptr) {
                            let tex_bg = tex.bind_group.lock().unwrap_or_else(|e| e.into_inner());
                            rpass.set_bind_group(1, &*tex_bg, &[]);
                            last_tex_ptr = Some(tex_ptr);
                        }
                        if !vb_bound {
                            rpass.set_vertex_buffer(0, self.staging.dyn_vertex_buf.slice(..));
                            rpass.set_index_buffer(
                                self.staging.dyn_index_buf.slice(..),
                                wgpu::IndexFormat::Uint32,
                            );
                            vb_bound = true;
                        }
                        rpass.draw_indexed(*first_index..(*first_index + *index_count), 0, 0..1);
                        if let Some(p) = &mut profiler {
                            p.current.ui_draws += 1;
                        }
                    }
                }
                PassKind::Scene3D { overlay } => {
                    if pass.target == TargetKind::Main && overlay {
                        self.ensure_overlay_hdr();
                    }
                    let (color_view, vel_view, depth_view, pipelines_3d, use_velocity_mrt) = {
                        let gpu_3d = self.pipelines.gpu_3d.as_ref().expect("3D GPU ready");
                        let targets_3d = self.post.targets_3d.as_ref().expect("3D targets ready");
                        match pass.target {
                            TargetKind::Main if overlay => {
                                let ov = self
                                    .post
                                    .overlay_hdr
                                    .as_ref()
                                    .expect("overlay hdr target created");
                                (
                                    &ov.view,
                                    None,
                                    &targets_3d.depth_view,
                                    &gpu_3d.pipelines.pipelines_rt,
                                    false,
                                )
                            }
                            TargetKind::Main if pass.taa_eligible => (
                                &targets_3d.scene_hdr_view,
                                Some(&targets_3d.velocity_view),
                                &targets_3d.depth_view,
                                &gpu_3d.pipelines.pipelines_main,
                                true,
                            ),
                            TargetKind::Main => (
                                &targets_3d.resolved_hdr_views[0],
                                None,
                                &targets_3d.depth_view,
                                &gpu_3d.pipelines.pipelines_main_nomrt,
                                false,
                            ),
                            TargetKind::RenderTarget(id) => {
                                let Some(rt) = self.render_targets.get(id).and_then(Option::as_ref)
                                else {
                                    continue;
                                };
                                (
                                    &rt.color_tex.view,
                                    None,
                                    &rt.depth_view,
                                    &gpu_3d.pipelines.pipelines_rt,
                                    false,
                                )
                            }
                        }
                    };

                    let load_color = if overlay {
                        wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT)
                    } else if let Some(clear) = pass.clear_color_srgb {
                        wgpu::LoadOp::Clear(srgb_color_to_linear(clear))
                    } else {
                        wgpu::LoadOp::Load
                    };
                    let load_depth = if pass.clear_depth {
                        wgpu::LoadOp::Clear(1.0)
                    } else {
                        wgpu::LoadOp::Load
                    };

                    {
                        let ts_writes = profiler.as_mut().and_then(|p| {
                            p.alloc_span(match pass.target {
                                TargetKind::Main => ProfileSpanKind::Main3D,
                                TargetKind::RenderTarget(_) => ProfileSpanKind::Mirror,
                            })
                        });
                        let mrt_attachments = [
                            Some(wgpu::RenderPassColorAttachment {
                                view: color_view,
                                depth_slice: None,
                                resolve_target: None,
                                ops: wgpu::Operations {
                                    load: load_color,
                                    store: wgpu::StoreOp::Store,
                                },
                            }),
                            vel_view.map(|vv| wgpu::RenderPassColorAttachment {
                                view: vv,
                                depth_slice: None,
                                resolve_target: None,
                                ops: wgpu::Operations {
                                    load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT),
                                    store: wgpu::StoreOp::Store,
                                },
                            }),
                        ];
                        let single_attachments = [Some(wgpu::RenderPassColorAttachment {
                            view: color_view,
                            depth_slice: None,
                            resolve_target: None,
                            ops: wgpu::Operations {
                                load: load_color,
                                store: wgpu::StoreOp::Store,
                            },
                        })];
                        let mut rpass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                            label: Some("scene3d-hdr-pass"),
                            color_attachments: if vel_view.is_some() {
                                &mrt_attachments
                            } else {
                                &single_attachments
                            },
                            depth_stencil_attachment: Some(
                                wgpu::RenderPassDepthStencilAttachment {
                                    view: depth_view,
                                    depth_ops: Some(wgpu::Operations {
                                        load: load_depth,
                                        store: wgpu::StoreOp::Store,
                                    }),
                                    stencil_ops: None,
                                },
                            ),
                            timestamp_writes: ts_writes,
                            occlusion_query_set: None,
                            multiview_mask: None,
                        });

                        if let Some([vx, vy, vw, vh]) = pass.viewport {
                            rpass.set_viewport(vx, vy, vw, vh, 0.0, 1.0);
                        }
                        if let Some([sx, sy, sw, sh]) = pass.scissor {
                            rpass.set_scissor_rect(sx, sy, sw, sh);
                        }

                        let gpu_3d = self.pipelines.gpu_3d.as_ref().expect("3D GPU ready");
                        let rt_pipes_opt = if use_velocity_mrt {
                            gpu_3d.pipelines.pipelines_main_rt.as_ref()
                        } else {
                            gpu_3d.pipelines.pipelines_main_rt_nomrt.as_ref()
                        };
                        let rt_active_for_pass = pass.target == TargetKind::Main
                            && !overlay
                            && self.rt_reflections_active()
                            && self.rt.rt_scene.is_some()
                            && rt_pipes_opt.is_some();

                        let mut last_pipeline: Option<(PipelineKind, bool)> = None;
                        let mut last_layout: Option<LayoutGroup> = None;
                        let mut last_pass_offset: Option<u32> = None;
                        let mut last_draw_offset: Option<u32> = None;
                        let mut last_vb: Option<VbState> = None;
                        let mut last_tex_ptr: Option<*const GpuTexture> = None;
                        let mut last_mask_ptr: Option<*const GpuTexture> = None;
                        let mut last_rt_bound = false;
                        let mut active_sub: Option<(ProfileSpanKind, u32)> = None;
                        let profile_subpass = pass.target == TargetKind::Main;

                        for cmd in &pass.draws {
                            let (
                                pipeline,
                                cmd_use_rt,
                                cmd_scope,
                                pass_offset,
                                draw_offset,
                                tex,
                                mask_tex,
                                static_mesh,
                                dyn_range,
                                cloth_range,
                            ) = match cmd {
                                DrawCmd::Dynamic3D {
                                    pipeline,
                                    use_rt,
                                    scope,
                                    pass_offset,
                                    draw_offset,
                                    tex,
                                    mask_tex,
                                    first_index,
                                    index_count,
                                } => (
                                    *pipeline,
                                    *use_rt,
                                    *scope,
                                    *pass_offset,
                                    *draw_offset,
                                    tex,
                                    mask_tex,
                                    None,
                                    Some((*first_index, *index_count)),
                                    None,
                                ),
                                DrawCmd::Static3D {
                                    pipeline,
                                    use_rt,
                                    scope,
                                    pass_offset,
                                    draw_offset,
                                    mesh,
                                    mask_tex,
                                } => {
                                    let tex = mesh
                                        .texture
                                        .as_ref()
                                        .map(|t| &t.inner)
                                        .unwrap_or(&self.ui.white_texture);
                                    (
                                        *pipeline,
                                        *use_rt,
                                        *scope,
                                        *pass_offset,
                                        *draw_offset,
                                        tex,
                                        mask_tex,
                                        Some(mesh),
                                        None,
                                        None,
                                    )
                                }
                                DrawCmd::Cloth3D {
                                    pipeline,
                                    pass_offset,
                                    draw_offset,
                                    tex,
                                    first_index,
                                    index_count,
                                } => (
                                    *pipeline,
                                    false,
                                    SceneGpuScope::Scenery,
                                    *pass_offset,
                                    *draw_offset,
                                    tex,
                                    &None,
                                    None,
                                    None,
                                    Some((*first_index, *index_count)),
                                ),
                                DrawCmd::GpuParticles { pass_offset, mode } => {
                                    if let Some(particles) = &self.particles {
                                        if profile_subpass && let Some(p) = &mut profiler {
                                            p.begin_subpass_scope(
                                                &mut rpass,
                                                &mut active_sub,
                                                ProfileSpanKind::MainParticles,
                                            );
                                            p.record_draw_counts(SceneGpuScope::Particles, false, 0);
                                        }
                                        particles.draw_into_pass(
                                            &mut rpass,
                                            &self.staging.scene_pass_bg,
                                            *pass_offset,
                                            *mode,
                                            use_velocity_mrt,
                                        );
                                        // Invalidate cached render state because particle pass binds its own pipeline/layout/IB.
                                        last_pipeline = None;
                                        last_layout = None;
                                        last_pass_offset = None;
                                        last_draw_offset = None;
                                        last_vb = None;
                                        last_tex_ptr = None;
                                        last_mask_ptr = None;
                                        last_rt_bound = false;
                                        if let Some(p) = &mut profiler {
                                            match pass.target {
                                                TargetKind::Main => p.current.main_draws += 1,
                                                TargetKind::RenderTarget(_) => {
                                                    p.current.mirror_draws += 1
                                                }
                                            }
                                        }
                                    }
                                    continue;
                                }
                                DrawCmd::Dynamic2D { .. }
                                | DrawCmd::ShadowDynamic { .. }
                                | DrawCmd::ShadowStatic { .. } => continue,
                            };

                            let use_rt = cmd_use_rt && rt_active_for_pass;
                            let eff_scope = match pipeline {
                                PipelineKind::Sky | PipelineKind::Stars => SceneGpuScope::Sky,
                                PipelineKind::Effects | PipelineKind::Smoke => {
                                    SceneGpuScope::Effects
                                }
                                PipelineKind::SkidMarks => SceneGpuScope::Terrain,
                                _ => cmd_scope,
                            };
                            if profile_subpass && let Some(p) = &mut profiler {
                                let sub_kind = ProfileSpanKind::from_scope(eff_scope, use_rt);
                                p.begin_subpass_scope(&mut rpass, &mut active_sub, sub_kind);
                            }
                            let layout_group = match pipeline {
                                PipelineKind::Sky | PipelineKind::Stars => LayoutGroup::Sky,
                                PipelineKind::Effects
                                | PipelineKind::Smoke
                                | PipelineKind::SkidMarks => LayoutGroup::Effects,
                                PipelineKind::MirrorMask => LayoutGroup::Mirror,
                                _ if use_rt => LayoutGroup::Scene3DRt,
                                _ => LayoutGroup::Scene3D,
                            };

                            if last_pipeline != Some((pipeline, use_rt)) {
                                if use_rt {
                                    let rt_pipes = rt_pipes_opt
                                        .expect("RT pipelines must exist when RT pass is active");
                                    rpass.set_pipeline(&rt_pipes[&pipeline]);
                                } else {
                                    rpass.set_pipeline(&pipelines_3d[&pipeline]);
                                }
                                last_pipeline = Some((pipeline, use_rt));
                                if last_layout != Some(layout_group) {
                                    last_layout = Some(layout_group);
                                    last_pass_offset = None;
                                    last_draw_offset = None;
                                    last_tex_ptr = None;
                                    last_mask_ptr = None;
                                    last_rt_bound = false;
                                }
                            }

                            match layout_group {
                                LayoutGroup::Scene3D | LayoutGroup::Scene3DRt => {
                                    if last_pass_offset != Some(pass_offset) {
                                        rpass.set_bind_group(0, &self.staging.scene_pass_bg, &[pass_offset]);
                                        last_pass_offset = Some(pass_offset);
                                    }
                                    if last_draw_offset != Some(draw_offset) {
                                        rpass.set_bind_group(
                                            1,
                                            &self.staging.draw_uniform_bg,
                                            &[draw_offset],
                                        );
                                        last_draw_offset = Some(draw_offset);
                                    }
                                    let tex_ptr = Arc::as_ptr(tex);
                                    if last_tex_ptr != Some(tex_ptr) {
                                        let tex_bg = tex.bind_group.lock().unwrap_or_else(|e| e.into_inner());
                                        rpass.set_bind_group(2, &*tex_bg, &[]);
                                        last_tex_ptr = Some(tex_ptr);
                                    }
                                    if layout_group == LayoutGroup::Scene3DRt && !last_rt_bound {
                                        if let Some(rt_scene) = &self.rt.rt_scene {
                                            rpass.set_bind_group(3, &rt_scene.bind_group, &[]);
                                            last_rt_bound = true;
                                        }
                                    }
                                }
                                LayoutGroup::Sky => {
                                    if last_pass_offset != Some(pass_offset) {
                                        rpass.set_bind_group(0, &self.staging.scene_pass_bg, &[pass_offset]);
                                        last_pass_offset = Some(pass_offset);
                                    }
                                    if last_draw_offset != Some(draw_offset) {
                                        rpass.set_bind_group(
                                            1,
                                            &self.staging.draw_uniform_bg,
                                            &[draw_offset],
                                        );
                                        last_draw_offset = Some(draw_offset);
                                    }
                                    rpass.set_bind_group(2, &gpu_3d.sky_celestial_bg, &[]);
                                }
                                LayoutGroup::Effects => {
                                    if last_pass_offset != Some(pass_offset) {
                                        rpass.set_bind_group(0, &self.staging.scene_pass_bg, &[pass_offset]);
                                        last_pass_offset = Some(pass_offset);
                                    }
                                    let tex_ptr = Arc::as_ptr(tex);
                                    if last_tex_ptr != Some(tex_ptr) {
                                        let tex_bg = tex.bind_group.lock().unwrap_or_else(|e| e.into_inner());
                                        rpass.set_bind_group(1, &*tex_bg, &[]);
                                        last_tex_ptr = Some(tex_ptr);
                                    }
                                }
                                LayoutGroup::Mirror => {
                                    if last_pass_offset != Some(pass_offset) {
                                        rpass.set_bind_group(0, &self.staging.light_pass_bg, &[pass_offset]);
                                        last_pass_offset = Some(pass_offset);
                                    }
                                    let tex_ptr = Arc::as_ptr(tex);
                                    if last_tex_ptr != Some(tex_ptr) {
                                        let tex_bg = tex.bind_group.lock().unwrap_or_else(|e| e.into_inner());
                                        rpass.set_bind_group(1, &*tex_bg, &[]);
                                        last_tex_ptr = Some(tex_ptr);
                                    }
                                    let mask = mask_tex.as_ref().unwrap_or(&self.ui.white_texture);
                                    let mask_ptr = Arc::as_ptr(mask);
                                    if last_mask_ptr != Some(mask_ptr) {
                                        let mask_bg = mask.bind_group.lock().unwrap_or_else(|e| e.into_inner());
                                        rpass.set_bind_group(2, &*mask_bg, &[]);
                                        last_mask_ptr = Some(mask_ptr);
                                    }
                                    if last_draw_offset != Some(draw_offset) {
                                        rpass.set_bind_group(
                                            3,
                                            &self.staging.draw_uniform_bg,
                                            &[draw_offset],
                                        );
                                        last_draw_offset = Some(draw_offset);
                                    }
                                }
                            }

                            if let Some(mesh) = static_mesh {
                                let vb = VbState::Static(Arc::as_ptr(mesh));
                                if last_vb != Some(vb) {
                                    rpass.set_vertex_buffer(0, mesh.vertex_buffer.slice(..));
                                    rpass.set_index_buffer(
                                        mesh.index_buffer.slice(..),
                                        wgpu::IndexFormat::Uint32,
                                    );
                                    last_vb = Some(vb);
                                }
                                rpass.draw_indexed(0..mesh.index_count, 0, 0..1);
                                if let Some(p) = &mut profiler {
                                    let tris = mesh.index_count / 3;
                                    match pass.target {
                                        TargetKind::Main => {
                                            p.current.main_draws += 1;
                                            p.current.main_tris += tris;
                                            p.record_draw_counts(eff_scope, use_rt, tris);
                                        }
                                        TargetKind::RenderTarget(_) => {
                                            p.current.mirror_draws += 1;
                                            p.current.mirror_tris += tris;
                                        }
                                    }
                                }
                            } else if let Some((first_index, index_count)) = cloth_range {
                                if let Some(cloth) = &self.cloth {
                                    if last_vb != Some(VbState::Cloth) {
                                        rpass.set_vertex_buffer(0, cloth.vertex_buf.slice(..));
                                        rpass.set_index_buffer(
                                            cloth.index_buf.slice(..),
                                            wgpu::IndexFormat::Uint32,
                                        );
                                        last_vb = Some(VbState::Cloth);
                                    }
                                    rpass.draw_indexed(
                                        first_index..(first_index + index_count),
                                        0,
                                        0..1,
                                    );
                                    if let Some(p) = &mut profiler {
                                        let tris = index_count / 3;
                                        match pass.target {
                                            TargetKind::Main => {
                                                p.current.main_draws += 1;
                                                p.current.main_tris += tris;
                                                p.record_draw_counts(eff_scope, use_rt, tris);
                                            }
                                            TargetKind::RenderTarget(_) => {
                                                p.current.mirror_draws += 1;
                                                p.current.mirror_tris += tris;
                                            }
                                        }
                                    }
                                }
                            } else if let Some((first_index, index_count)) = dyn_range {
                                if last_vb != Some(VbState::Dynamic) {
                                    rpass.set_vertex_buffer(0, self.staging.dyn_vertex_buf.slice(..));
                                    rpass.set_index_buffer(
                                        self.staging.dyn_index_buf.slice(..),
                                        wgpu::IndexFormat::Uint32,
                                    );
                                    last_vb = Some(VbState::Dynamic);
                                }
                                rpass.draw_indexed(first_index..(first_index + index_count), 0, 0..1);
                                if let Some(p) = &mut profiler {
                                    let tris = index_count / 3;
                                    match pass.target {
                                        TargetKind::Main => {
                                            p.current.main_draws += 1;
                                            p.current.main_tris += tris;
                                            p.record_draw_counts(eff_scope, use_rt, tris);
                                        }
                                        TargetKind::RenderTarget(_) => {
                                            p.current.mirror_draws += 1;
                                            p.current.mirror_tris += tris;
                                        }
                                    }
                                }
                            }
                        }
                        if profile_subpass && let Some(p) = &mut profiler {
                            p.end_subpass_scope(&mut rpass, &mut active_sub);
                        }
                    }

                    // Optical & Cinema post-processing + Tonemap resolved HDR scene onto output_color for Main target only.
                    if pass.target == TargetKind::Main {
                        self.run_scene_postprocess(
                            &mut encoder,
                            &mut profiler,
                            overlay,
                            pass,
                        );
                    }
                }
            }
        }

        self.profiler = profiler;
        self.staging.belt.finish_and_recall_on_submit(&encoder);
        self.queue.submit(std::iter::once(encoder.finish()));
        passes.clear();
        self.staging.passes = passes;
        self.staging.cpu_vertices.clear();
        self.staging.cpu_indices.clear();
        self.active.ui_scissor_stack.clear();
        self.staging.cpu_uniforms.clear();
        self.staging.last_pass_uniform = None;
        self.staging.last_draw_uniform = None;
    }

    pub fn readback_screen(&mut self) -> Image {
        self.flush_passes();
        let w = self.surface.output_target.width;
        let h = self.surface.output_target.height;
        let bytes_per_pixel: u32 = if self.hdr.output_hdr_active { 8 } else { 4 };
        let src_unpadded_row = w * bytes_per_pixel;
        let padded_row = src_unpadded_row.next_multiple_of(256);
        let buf_size = u64::from(padded_row) * u64::from(h);
        let staging = self.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("readback-staging"),
            size: buf_size,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("readback-encoder"),
            });
        encoder.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture: &self.surface.output_target.output_color,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: &staging,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(padded_row),
                    rows_per_image: Some(h),
                },
            },
            wgpu::Extent3d {
                width: w,
                height: h,
                depth_or_array_layers: 1,
            },
        );
        self.queue.submit(std::iter::once(encoder.finish()));
        let slice = staging.slice(..);
        let (tx, rx) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |res| {
            let _ = tx.send(res);
        });
        let _ = self.device.poll(wgpu::PollType::wait_indefinitely());
        let dst_row = (w * 4) as usize;
        let mut bytes = vec![0u8; dst_row * h as usize];
        if rx.recv().ok().and_then(Result::ok).is_some()
            && let Ok(mapped) = slice.get_mapped_range()
        {
            if self.hdr.output_hdr_active {
                let scale = self.hdr.scene_paper_white_scale;
                for row in 0..h as usize {
                    let src_start = row * padded_row as usize;
                    let dst_start = row * dst_row;
                    for x in 0..w as usize {
                        let s = src_start + x * 8;
                        let px_f16 = [
                            u16::from_le_bytes([mapped[s], mapped[s + 1]]),
                            u16::from_le_bytes([mapped[s + 2], mapped[s + 3]]),
                            u16::from_le_bytes([mapped[s + 4], mapped[s + 5]]),
                            u16::from_le_bytes([mapped[s + 6], mapped[s + 7]]),
                        ];
                        let rgba = hdr_scrgb_pixel_to_sdr_rgba8(px_f16, scale);
                        let d = dst_start + x * 4;
                        bytes[d..d + 4].copy_from_slice(&rgba);
                    }
                }
            } else {
                for row in 0..h as usize {
                    let src_start = row * padded_row as usize;
                    let dst_start = row * dst_row;
                    bytes[dst_start..dst_start + dst_row]
                        .copy_from_slice(&mapped[src_start..src_start + dst_row]);
                }
            }
            drop(mapped);
            staging.unmap();
        }
        Image {
            bytes,
            width: w as u16,
            height: h as u16,
        }
    }

    /// Presents the current frame and returns `(flush_submit_ms, present_wait_ms)`.
    pub fn present(&mut self) -> (f64, f64) {
        let t_flush_start = std::time::Instant::now();
        self.flush_passes();
        let t_after_flush = std::time::Instant::now();
        let frame = match self.surface.surface.get_current_texture() {
            wgpu::CurrentSurfaceTexture::Success(frame)
            | wgpu::CurrentSurfaceTexture::Suboptimal(frame) => frame,
            wgpu::CurrentSurfaceTexture::Outdated | wgpu::CurrentSurfaceTexture::Lost => {
                self.surface.surface.configure(&self.device, &self.surface.surface_config);
                let ms = (t_after_flush - t_flush_start).as_secs_f64() * 1000.0;
                return (ms, 0.0);
            }
            wgpu::CurrentSurfaceTexture::Timeout
            | wgpu::CurrentSurfaceTexture::Occluded
            | wgpu::CurrentSurfaceTexture::Validation => {
                let ms = (t_after_flush - t_flush_start).as_secs_f64() * 1000.0;
                return (ms, 0.0);
            }
        };
        let t_after_acquire = std::time::Instant::now();
        let view = frame.texture.create_view(&Default::default());
        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("blit-encoder"),
            });
        let mut profiler = self.profiler.take();
        {
            let ts_writes = profiler.as_mut().and_then(|p| p.alloc_span(ProfileSpanKind::Blit));
            let mut rpass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("blit-pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &view,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: None,
                timestamp_writes: ts_writes,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            rpass.set_pipeline(if self.hdr.output_hdr_active {
                &self.pipelines.pipeline_blit_hdr
            } else {
                &self.pipelines.pipeline_blit_sdr
            });
            rpass.set_bind_group(0, &self.surface.output_target.output_blit_bg, &[]);
            rpass.draw(0..3, 0..1);
        }
        let do_ts_readback = profiler
            .as_mut()
            .is_some_and(|p| p.resolve_into_encoder(&mut encoder));
        self.queue.submit(std::iter::once(encoder.finish()));
        let t_after_submit = std::time::Instant::now();
        self.queue.present(frame);
        let t_after_present = std::time::Instant::now();
        if let Some(p) = &mut profiler {
            p.current.phys_width = self.surface.output_target.width;
            p.current.phys_height = self.surface.output_target.height;
            p.current.msaa_samples = self.surface.hdr_msaa_samples;
            p.current.taa_active = self.taa_active();
            p.current.rt_active = self.rt_reflections_active() && self.rt.rt_scene.is_some();
            p.current.hdr_active = self.hdr.output_hdr_active;
            p.finish_frame(&self.device, do_ts_readback);
        }
        self.profiler = profiler;
        self.staging.main_color_initialized = false;
        self.poll_3d_ready();
        let flush_submit_ms =
            ((t_after_flush - t_flush_start) + (t_after_submit - t_after_acquire)).as_secs_f64()
                * 1000.0;
        let present_wait_ms =
            ((t_after_acquire - t_after_flush) + (t_after_present - t_after_submit)).as_secs_f64()
                * 1000.0;
        (flush_submit_ms, present_wait_ms)
    }
}
