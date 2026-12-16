use super::super::lens_types::{LensCameraProfile, LensTelemetry};
use super::super::types::Vec3;
use super::profiler::{GpuProfiler, ProfileSpanKind};
use super::{
    BloomUniforms, EyeAdaptUniforms, GpuState, LensUniforms, RecordedPass, ScenePostUniforms,
    TonemapUniforms,
};

impl GpuState {
    pub(super) fn upload_tonemap_uniforms(&self, post_params: [f32; 4], post_params2: [f32; 4]) {
        let u = TonemapUniforms {
            params: [
                self.scene_paper_white_scale,
                self.peak_ratio,
                if self.output_hdr_active { 1.0 } else { 0.0 },
                0.0,
            ],
            post_params,
            post_params2,
        };
        self.queue
            .write_buffer(&self.tonemap_uniform_buf, 0, bytemuck::bytes_of(&u));
    }




    pub(super) fn run_scene_postprocess(
        &mut self,
        encoder: &mut wgpu::CommandEncoder,
        profiler: &mut Option<GpuProfiler>,
        overlay: bool,
        pass: &RecordedPass,
    ) {
        let is_fullscreen_scene = !overlay && pass.viewport.is_none();
        let run_post = is_fullscreen_scene && self.lens_effects_active();
        let mut tonemap_use_post_hdr = false;
        let mut tonemap_exp_idx = self.exposure_ping;

        if run_post {
            let lp = pass.lens_params;
            let t = *self.lens_tuning.profile(lp.profile);
            let is_cockpit = if lp.profile == LensCameraProfile::Cockpit {
                1.0_f32
            } else {
                0.0_f32
            };
            let dirt_s =
                t.lens_dirt * (0.7 + 0.5 * lp.dirt_intensity.clamp(0.0, 1.0));
            let aspect = (self.targets.width.max(1) as f32)
                / (self.targets.height.max(1) as f32);

            // Update live bloom threshold & knee on mip 0
            let mip0_u = BloomUniforms {
                texel_and_thresh: [
                    1.0 / (self.targets.width.max(1) as f32),
                    1.0 / (self.targets.height.max(1) as f32),
                    t.bloom_threshold.clamp(0.0, 10.0),
                    t.bloom_knee.clamp(0.0, 5.0),
                ],
                filter_params: [0.0; 4],
            };
            self.queue.write_buffer(
                &self.targets.bloom_mips[0].down_ub,
                0,
                bytemuck::bytes_of(&mip0_u),
            );

            // Project infinite sun direction into screen UV
            let sun_d = lp.sun_dir.normalize_or_zero();
            let clip =
                pass.camera_vp * glam::Vec4::new(sun_d.x, sun_d.y, sun_d.z, 0.0);
            let sun_in_front = clip.w > 1e-4 && lp.sun_visibility > 0.005;
            let (sun_u, sun_v) = if sun_in_front {
                let ndc_x = clip.x / clip.w;
                let ndc_y = clip.y / clip.w;
                (ndc_x * 0.5 + 0.5, 0.5 - ndc_y * 0.5)
            } else {
                (-10.0, -10.0)
            };
            let half_tan = (pass.camera_fovy.max(0.1) * 0.5).tan().max(0.05);
            let sun_radius_uv =
                (lp.sun_angular_radius.max(0.002) / half_tan) * 0.5;

            let sun_max = lp
                .sun_radiance
                .x
                .max(lp.sun_radiance.y)
                .max(lp.sun_radiance.z);
            let sun_tint = if sun_max > 1e-4 {
                lp.sun_radiance / sun_max
            } else {
                Vec3::ONE
            };
            let expected_sun_luma =
                lp.sun_radiance.dot(Vec3::new(0.2126, 0.7152, 0.0722));
            // Smoothly attenuate flare under thick overcast clouds
            let t_cloud = ((lp.cloud_coverage - 0.35) / 0.57).clamp(0.0, 1.0);
            let cloud_atten = 1.0 - t_cloud * t_cloud * (3.0 - 2.0 * t_cloud);
            // God rays shine strongest at low sun (golden hour / dawn) and gentler at midday
            let elev_factor = 1.0 - sun_d.y.clamp(0.0, 0.85) * 0.65;
            let god_rays_eff = t.god_rays * elev_factor;

            let dt = lp.dt_sec.clamp(0.001, 0.1);
            self.post_time_sec = (self.post_time_sec + dt) % 3600.0;
            let lens_u = LensUniforms {
                sun_screen: [
                    sun_u,
                    sun_v,
                    if sun_in_front { 1.0 } else { 0.0 },
                    sun_radius_uv,
                ],
                sun_color_vis: [
                    sun_tint.x,
                    sun_tint.y,
                    sun_tint.z,
                    lp.sun_visibility.clamp(0.0, 1.0),
                ],
                params0: [aspect, t.veiling_glare, t.starburst, t.ghosts],
                params1: [dirt_s, is_cockpit, expected_sun_luma, cloud_atten],
                params2: [
                    self.targets.width as f32,
                    self.targets.height as f32,
                    self.post_time_sec,
                    god_rays_eff,
                ],
            };
            self.queue.write_buffer(
                &self.lens_uniform_buf,
                0,
                bytemuck::bytes_of(&lens_u),
            );

            let profile_changed = self.prev_camera_profile != Some(lp.profile);
            let cut = lp.camera_cut || profile_changed;
            let dst_ping = 1 - self.exposure_ping;
            let reset_exp = self.exposure_needs_reset || cut;
            let eye_u = EyeAdaptUniforms {
                params0: [
                    dt,
                    t.auto_exposure.clamp(0.0, 4.0),
                    t.auto_exposure_ev_range.clamp(0.0, 4.0),
                    is_cockpit,
                ],
                params1: [if reset_exp { 1.0 } else { 0.0 }, 0.24, 3.0, 1.1],
            };
            self.queue.write_buffer(
                &self.eye_adapt_uniform_buf,
                0,
                bytemuck::bytes_of(&eye_u),
            );

            // 1. Depth Resolve (MSAA/1x Depth32Float -> R32Float)
            {
                let ts_writes = profiler
                    .as_mut()
                    .and_then(|p| p.alloc_span(ProfileSpanKind::PostProcess));
                let mut dpass =
                    encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                        label: Some("depth-resolve-pass"),
                        color_attachments: &[Some(
                            wgpu::RenderPassColorAttachment {
                                view: &self.targets.resolved_depth_view,
                                depth_slice: None,
                                resolve_target: None,
                                ops: wgpu::Operations {
                                    load: wgpu::LoadOp::Clear(wgpu::Color::WHITE),
                                    store: wgpu::StoreOp::Store,
                                },
                            },
                        )],
                        depth_stencil_attachment: None,
                        timestamp_writes: ts_writes,
                        occlusion_query_set: None,
                        multiview_mask: None,
                    });
                dpass.set_pipeline(&self.pipeline_depth_resolve);
                dpass.set_bind_group(0, &self.targets.depth_resolve_bg, &[]);
                dpass.draw(0..3, 0..1);
            }

            // 2a. Unthresholded HDR Downsample Pyramid (5 levels -> 1/32) for anti-aliased eye adaptation
            for mip in &self.targets.adapt_mips {
                let ts_writes = profiler
                    .as_mut()
                    .and_then(|p| p.alloc_span(ProfileSpanKind::PostProcess));
                let mut apass =
                    encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                        label: Some("adapt-downsample-pass"),
                        color_attachments: &[Some(
                            wgpu::RenderPassColorAttachment {
                                view: &mip.view,
                                depth_slice: None,
                                resolve_target: None,
                                ops: wgpu::Operations {
                                    load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                                    store: wgpu::StoreOp::Store,
                                },
                            },
                        )],
                        depth_stencil_attachment: None,
                        timestamp_writes: ts_writes,
                        occlusion_query_set: None,
                        multiview_mask: None,
                    });
                apass.set_pipeline(&self.pipeline_bloom_down);
                apass.set_bind_group(0, &mip.down_bg, &[]);
                apass.draw(0..3, 0..1);
            }

            // 2. Temporal Eye Adaptation (1x1 R32Float ping-pong)
            {
                let ts_writes = profiler
                    .as_mut()
                    .and_then(|p| p.alloc_span(ProfileSpanKind::PostProcess));
                let mut epass =
                    encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                        label: Some("eye-adapt-pass"),
                        color_attachments: &[Some(
                            wgpu::RenderPassColorAttachment {
                                view: &self.targets.exposure_views[dst_ping],
                                depth_slice: None,
                                resolve_target: None,
                                ops: wgpu::Operations {
                                    load: wgpu::LoadOp::Clear(wgpu::Color::WHITE),
                                    store: wgpu::StoreOp::Store,
                                },
                            },
                        )],
                        depth_stencil_attachment: None,
                        timestamp_writes: ts_writes,
                        occlusion_query_set: None,
                        multiview_mask: None,
                    });
                epass.set_pipeline(&self.pipeline_eye_adapt);
                epass.set_bind_group(0, &self.targets.eye_adapt_bgs[dst_ping], &[]);
                epass.draw(0..3, 0..1);
            }
            self.exposure_ping = dst_ping;
            self.exposure_needs_reset = false;
            tonemap_exp_idx = dst_ping;

            // 3. Bloom Downsample Pyramid (6 levels)
            for (level, mip) in self.targets.bloom_mips.iter().enumerate() {
                let ts_writes = profiler
                    .as_mut()
                    .and_then(|p| p.alloc_span(ProfileSpanKind::PostProcess));
                let mut bpass =
                    encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                        label: Some("bloom-downsample-pass"),
                        color_attachments: &[Some(
                            wgpu::RenderPassColorAttachment {
                                view: &mip.view,
                                depth_slice: None,
                                resolve_target: None,
                                ops: wgpu::Operations {
                                    load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                                    store: wgpu::StoreOp::Store,
                                },
                            },
                        )],
                        depth_stencil_attachment: None,
                        timestamp_writes: ts_writes,
                        occlusion_query_set: None,
                        multiview_mask: None,
                    });
                bpass.set_pipeline(if level == 0 {
                    &self.pipeline_bloom_down_first
                } else {
                    &self.pipeline_bloom_down
                });
                bpass.set_bind_group(0, &mip.down_bg, &[]);
                bpass.draw(0..3, 0..1);
            }

            // 4. Bloom Upsample Pyramid (additive tent filter, mip[5] -> mip[0])
            for level in (1..self.targets.bloom_mips.len()).rev() {
                if let Some(up_bg) = &self.targets.bloom_mips[level].up_bg {
                    let dst_view = &self.targets.bloom_mips[level - 1].view;
                    let ts_writes = profiler
                        .as_mut()
                        .and_then(|p| p.alloc_span(ProfileSpanKind::PostProcess));
                    let mut bpass =
                        encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                            label: Some("bloom-upsample-pass"),
                            color_attachments: &[Some(
                                wgpu::RenderPassColorAttachment {
                                    view: dst_view,
                                    depth_slice: None,
                                    resolve_target: None,
                                    ops: wgpu::Operations {
                                        load: wgpu::LoadOp::Load,
                                        store: wgpu::StoreOp::Store,
                                    },
                                },
                            )],
                            depth_stencil_attachment: None,
                            timestamp_writes: ts_writes,
                            occlusion_query_set: None,
                            multiview_mask: None,
                        });
                    bpass.set_pipeline(&self.pipeline_bloom_up);
                    bpass.set_bind_group(0, up_bg, &[]);
                    bpass.draw(0..3, 0..1);
                }
            }

            // 5. Half-res Lens Flare + God Rays + Veiling Glare + Starburst + Dirt
            {
                let ts_writes = profiler
                    .as_mut()
                    .and_then(|p| p.alloc_span(ProfileSpanKind::PostProcess));
                let mut fpass =
                    encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                        label: Some("lens-flare-pass"),
                        color_attachments: &[Some(
                            wgpu::RenderPassColorAttachment {
                                view: &self.targets.lens_flare_view,
                                depth_slice: None,
                                resolve_target: None,
                                ops: wgpu::Operations {
                                    load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                                    store: wgpu::StoreOp::Store,
                                },
                            },
                        )],
                        depth_stencil_attachment: None,
                        timestamp_writes: ts_writes,
                        occlusion_query_set: None,
                        multiview_mask: None,
                    });
                fpass.set_pipeline(&self.pipeline_lens_flare);
                fpass.set_bind_group(0, &self.targets.lens_flare_bg, &[]);
                fpass.draw(0..3, 0..1);
            }

            // 6. Optional Full-Res Spatial Cinema & Weather Pass (DoF, Motion Blur, Droplets, Heat Haze)
            let has_prev_vp = !cut && self.prev_camera_vp.is_some();
            let rain_eff = lp.rain_intensity.clamp(0.0, 1.0);
            let heat_eff = (t.heat_haze * lp.exhaust_heat.clamp(0.0, 1.0))
                * if lp.exhaust_world_pos.is_some() { 1.0 } else { 0.0 };
            let run_spatial = t.dof_strength > 0.001
                || (t.motion_blur > 0.001 && has_prev_vp)
                || (t.droplets > 0.001 && rain_eff > 0.01)
                || heat_eff > 0.001;

            if run_spatial {
                let curr_to_prev = if has_prev_vp {
                    let det = pass.camera_vp.determinant();
                    if det.is_finite() && det.abs() > 1e-8 {
                        self.prev_camera_vp
                .expect("prev_camera_vp checked via is_some")
                * pass.camera_vp.inverse()
                    } else {
                        glam::Mat4::IDENTITY
                    }
                } else {
                    glam::Mat4::IDENTITY
                };
                let (ex_u, ex_v, ex_d) = if let Some(ex_w) = lp.exhaust_world_pos {
                    let c = pass.camera_vp * ex_w.extend(1.0);
                    if c.w > 0.05 {
                        let ndc = c.truncate() / c.w;
                        (ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5, ndc.z)
                    } else {
                        (-10.0, -10.0, 0.0)
                    }
                } else {
                    (-10.0, -10.0, 0.0)
                };
                let car_mask_near = match lp.profile {
                    LensCameraProfile::Exterior | LensCameraProfile::Cockpit => 5.5,
                    LensCameraProfile::ReplayTv | LensCameraProfile::Studio => 0.0,
                };
                let sp_u = ScenePostUniforms {
                    curr_to_prev: curr_to_prev.to_cols_array_2d(),
                    cam_params: [
                        pass.camera_z_near,
                        pass.camera_z_far,
                        aspect,
                        self.post_time_sec,
                    ],
                    dof_params: [
                        t.dof_strength,
                        lp.focus_distance_m.max(0.5),
                        t.dof_aperture,
                        car_mask_near,
                    ],
                    motion_drop: [
                        t.motion_blur,
                        if has_prev_vp { 1.0 } else { 0.0 },
                        t.droplets,
                        rain_eff,
                    ],
                    exhaust_params: [ex_u, ex_v, ex_d, heat_eff],
                };
                self.queue.write_buffer(
                    &self.scene_post_uniform_buf,
                    0,
                    bytemuck::bytes_of(&sp_u),
                );
                let ts_writes = profiler
                    .as_mut()
                    .and_then(|p| p.alloc_span(ProfileSpanKind::PostProcess));
                let mut spass =
                    encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                        label: Some("scene-post-pass"),
                        color_attachments: &[Some(
                            wgpu::RenderPassColorAttachment {
                                view: &self.targets.post_hdr_view,
                                depth_slice: None,
                                resolve_target: None,
                                ops: wgpu::Operations {
                                    load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                                    store: wgpu::StoreOp::Store,
                                },
                            },
                        )],
                        depth_stencil_attachment: None,
                        timestamp_writes: ts_writes,
                        occlusion_query_set: None,
                        multiview_mask: None,
                    });
                spass.set_pipeline(&self.pipeline_scene_post);
                spass.set_bind_group(0, &self.targets.scene_post_bg, &[]);
                spass.draw(0..3, 0..1);
                tonemap_use_post_hdr = true;
            }

            self.upload_tonemap_uniforms(
                [
                    t.bloom,
                    1.0,
                    t.vignette,
                    if t.dithering { 1.0 } else { 0.0 },
                ],
                [t.auto_exposure.clamp(0.0, 4.0), 0.0, 0.0, 0.0],
            );
            self.prev_camera_vp = Some(pass.camera_vp);
            self.prev_camera_profile = Some(lp.profile);
            self.last_lens_telemetry = LensTelemetry {
                active_profile: lp.profile,
                focus_distance_m: lp.focus_distance_m,
                rain_intensity: rain_eff,
                sun_visibility: lp.sun_visibility,
                post_process_ms: self.last_lens_telemetry.post_process_ms,
            };
        } else if is_fullscreen_scene {
            // Full-screen scene with lens effects disabled: pure baseline tonemap
            self.upload_tonemap_uniforms([0.0; 4], [0.0; 4]);
            self.prev_camera_vp = None;
        }

        let out_load = if overlay || pass.viewport.is_some() {
            if self.main_color_initialized {
                wgpu::LoadOp::Load
            } else {
                wgpu::LoadOp::Clear(wgpu::Color::BLACK)
            }
        } else {
            wgpu::LoadOp::Clear(wgpu::Color::BLACK)
        };
        self.main_color_initialized = true;
        let ts_writes = profiler.as_mut().and_then(|p| p.alloc_span(ProfileSpanKind::Tonemap));
        let mut tpass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some(if overlay {
                "tonemap-overlay-pass"
            } else {
                "tonemap-pass"
            }),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: &self.targets.output_color_view,
                depth_slice: None,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: out_load,
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: None,
            timestamp_writes: ts_writes,
            occlusion_query_set: None,
            multiview_mask: None,
        });
        if let Some([sx, sy, sw, sh]) = pass.scissor {
            tpass.set_scissor_rect(sx, sy, sw, sh);
        }
        tpass.set_pipeline(match (self.output_hdr_active, overlay) {
            (false, false) => &self.pipeline_tonemap_sdr,
            (false, true) => &self.pipeline_tonemap_overlay_sdr,
            (true, false) => &self.pipeline_tonemap_hdr,
            (true, true) => &self.pipeline_tonemap_overlay_hdr,
        });
        let tm_bg = if tonemap_use_post_hdr {
            &self.targets.post_tonemap_bgs[tonemap_exp_idx]
        } else {
            &self.targets.hdr_tonemap_bgs[tonemap_exp_idx]
        };
        tpass.set_bind_group(0, tm_bg, &[]);
        tpass.draw(0..3, 0..1);
    }
}
