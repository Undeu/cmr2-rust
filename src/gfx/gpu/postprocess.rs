use super::super::lens_types::{LensCameraProfile, LensTelemetry};
use super::super::types::Vec3;
use super::profiler::{GpuProfiler, ProfileSpanKind};
use super::{
    BloomUniforms, EyeAdaptUniforms, GpuState, LensUniforms, RecordedPass, ScenePostUniforms,
    TaaUniforms, TonemapUniforms,
};

impl GpuState {
    fn build_tonemap_uniforms(&self, post_params: [f32; 4], post_params2: [f32; 4]) -> TonemapUniforms {
        TonemapUniforms {
            params: [
                self.hdr.scene_paper_white_scale,
                self.hdr.peak_ratio,
                if self.hdr.output_hdr_active { 1.0 } else { 0.0 },
                0.0,
            ],
            post_params,
            post_params2,
        }
    }

    pub(super) fn upload_tonemap_uniforms(&self, post_params: [f32; 4], post_params2: [f32; 4]) {
        let u = self.build_tonemap_uniforms(post_params, post_params2);
        self.queue
            .write_buffer(&self.post.tonemap_uniform_buf, 0, bytemuck::bytes_of(&u));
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
        let mut tonemap_exp_idx = self.post.exposure_ping;
        let out_w = self.surface.output_target.width;
        let out_h = self.surface.output_target.height;
        let gpu_3d = self.pipelines.gpu_3d.as_ref().expect("3D GPU ready");
        let targets_3d = self.post.targets_3d.as_ref().expect("3D targets ready");

        // 0. Temporal Anti-Aliasing resolve (scene_hdr + taa_history + velocity + depth -> resolved_hdr)
        let mut rcas_strength = 0.0_f32;
        if pass.taa_eligible {
            let cut_taa = pass.lens_params.camera_cut
                || self.post.prev_camera_profile != Some(pass.lens_params.profile);
            let taa_reset = !self.post.taa_history_valid
                || cut_taa
                || self.post.prev_camera_vp.is_none();
            let taa_u = TaaUniforms {
                params0: [
                    1.0 / (out_w.max(1) as f32),
                    1.0 / (out_h.max(1) as f32),
                    if taa_reset { 1.0 } else { 0.0 },
                    0.92,
                ],
                params1: [
                    pass.jitter_uv[0],
                    pass.jitter_uv[1],
                    1.0,
                    self.post.taa_frame_index as f32,
                ],
            };
            super::stage_write_buffer(
                &mut self.staging.belt,
                encoder,
                &self.post.taa_uniform_buf,
                0,
                bytemuck::bytes_of(&taa_u),
            );
            let ts_writes = profiler
                .as_mut()
                .and_then(|p| p.alloc_span(ProfileSpanKind::PostTaa));
            let mut taapass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("taa-resolve-pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &targets_3d.resolved_hdr_view,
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
            taapass.set_pipeline(&gpu_3d.pipelines.pipeline_taa);
            taapass.set_bind_group(0, &targets_3d.taa_bg, &[]);
            taapass.draw(0..3, 0..1);
            drop(taapass);

            encoder.copy_texture_to_texture(
                wgpu::TexelCopyTextureInfo {
                    texture: &targets_3d.resolved_hdr,
                    mip_level: 0,
                    origin: wgpu::Origin3d::ZERO,
                    aspect: wgpu::TextureAspect::All,
                },
                wgpu::TexelCopyTextureInfo {
                    texture: &targets_3d.taa_history,
                    mip_level: 0,
                    origin: wgpu::Origin3d::ZERO,
                    aspect: wgpu::TextureAspect::All,
                },
                wgpu::Extent3d {
                    width: out_w,
                    height: out_h,
                    depth_or_array_layers: 1,
                },
            );
            self.post.taa_history_valid = true;
            self.post.taa_frame_index = self.post.taa_frame_index.wrapping_add(1);
            rcas_strength = 0.30;
        } else if is_fullscreen_scene {
            self.post.taa_history_valid = false;
        }

        if run_post {
            let lp = pass.lens_params;
            let t = *self.post.lens_tuning.profile(lp.profile);
            let is_cockpit = if lp.profile == LensCameraProfile::Cockpit {
                1.0_f32
            } else {
                0.0_f32
            };
            let dirt_s =
                t.lens_dirt * (0.7 + 0.5 * lp.dirt_intensity.clamp(0.0, 1.0));
            let aspect = (out_w.max(1) as f32) / (out_h.max(1) as f32);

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
            self.post.post_time_sec = (self.post.post_time_sec + dt) % 3600.0;

            let l = &pass.lighting;
            let vol_strength = match lp.profile {
                LensCameraProfile::Exterior | LensCameraProfile::ReplayTv => 1.0_f32,
                LensCameraProfile::Cockpit => 0.78_f32,
                LensCameraProfile::Studio => 0.0_f32,
            };
            let project_headlight = |pos: Vec3, dir: Vec3, intensity: f32| -> [f32; 4] {
                if intensity <= 0.01 {
                    return [-10.0, -10.0, 0.0, 0.0];
                }
                let c = pass.camera_vp * pos.extend(1.0);
                if c.w <= 0.1 {
                    return [-10.0, -10.0, 0.0, 0.0];
                }
                let ndc = c.truncate() / c.w;
                let u = ndc.x * 0.5 + 0.5;
                let v = 0.5 - ndc.y * 0.5;
                let to_cam = pass.camera_pos - pos;
                let dist = to_cam.length();
                if dist <= 0.1 {
                    return [-10.0, -10.0, 0.0, 0.0];
                }
                let facing_cos = dir.normalize_or_zero().dot(to_cam / dist);
                let ft = ((facing_cos - 0.15) / (0.85 - 0.15)).clamp(0.0, 1.0);
                let facing = ft * ft * (3.0 - 2.0 * ft);
                let dist_atten = 1.0 / (1.0 + 0.015 * dist * dist);
                let strength = facing * dist_atten * (intensity / 18.0).clamp(0.0, 2.0);
                [u, v, strength, ndc.z]
            };
            let head_l_screen = project_headlight(
                l.car_headlight_l_pos,
                l.car_headlight_l_dir,
                l.car_headlight_l_intensity,
            );
            let head_r_screen = project_headlight(
                l.car_headlight_r_pos,
                l.car_headlight_r_dir,
                l.car_headlight_r_intensity,
            );

            let profile_changed = self.post.prev_camera_profile != Some(lp.profile);
            let cut = lp.camera_cut || profile_changed;
            let has_prev_vp = !cut && self.post.prev_camera_vp.is_some();
            let rain_eff = lp.rain_intensity.clamp(0.0, 1.0);
            let heat_eff = (t.heat_haze * lp.exhaust_heat.clamp(0.0, 1.0))
                * if lp.exhaust_world_pos.is_some() { 1.0 } else { 0.0 };
            let (ex_u, ex_v, ex_d) = if heat_eff > 0.001
                && let Some(ex_w) = lp.exhaust_world_pos
            {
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
            let heat_visible = heat_eff > 0.001
                && ex_d > 0.0
                && ex_d < 0.999
                && ex_u > -0.20
                && ex_u < 1.20
                && ex_v > -0.25
                && ex_v < 1.25;
            let allow_lens_splashes = !matches!(
                lp.profile,
                LensCameraProfile::Cockpit | LensCameraProfile::Studio
            ) && self
                .particles
                .as_ref()
                .is_some_and(|p| p.has_active_lens_splashes());

            // Exact per-pass activation gates so disabled or invisible effects skip GPU work cleanly.
            let run_eye_adapt = t.auto_exposure > 0.001;
            let sun_off_edge = (-sun_u).max(sun_u - 1.0).max((-sun_v).max(sun_v - 1.0));
            let sun_flare_needed = sun_in_front
                && sun_off_edge < 0.42
                && (t.veiling_glare > 0.001
                    || t.starburst > 0.001
                    || t.ghosts > 0.001
                    || god_rays_eff > 0.001);
            let head_sum = l.car_headlight_l_intensity + l.car_headlight_r_intensity;
            let vol_headlights_needed =
                head_sum > 0.01 && l.car_light_aux > 0.003 && vol_strength > 0.01;
            let hl_flare_needed = (head_l_screen[2] > 0.005 || head_r_screen[2] > 0.005)
                && (t.veiling_glare > 0.001 || t.starburst > 0.001);
            let run_bloom = t.bloom > 0.001 || dirt_s > 0.001;
            let run_lens_flare =
                sun_flare_needed || vol_headlights_needed || hl_flare_needed || dirt_s > 0.001;
            let run_dof = t.dof_strength > 0.001;
            let run_motion = t.motion_blur > 0.001 && has_prev_vp;
            let run_droplets = t.droplets > 0.001 && rain_eff > 0.01;
            let run_spatial =
                run_dof || run_motion || run_droplets || heat_visible || allow_lens_splashes;
            let flare_needs_depth = run_lens_flare
                && ((sun_in_front && sun_off_edge < 0.42)
                    || vol_headlights_needed
                    || head_l_screen[2] > 0.005
                    || head_r_screen[2] > 0.005);
            let spatial_needs_depth = run_dof || run_motion || heat_visible;
            let run_depth_resolve = flare_needs_depth || spatial_needs_depth;

            // 1. Depth Resolve (MSAA/1x Depth32Float -> R32Float)
            if run_depth_resolve {
                let ts_writes = profiler
                    .as_mut()
                    .and_then(|p| p.alloc_span(ProfileSpanKind::PostDepthResolve));
                let mut dpass =
                    encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                        label: Some("depth-resolve-pass"),
                        color_attachments: &[Some(
                            wgpu::RenderPassColorAttachment {
                                view: &targets_3d.resolved_depth_view,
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
                dpass.set_pipeline(&gpu_3d.pipelines.pipeline_depth_resolve);
                dpass.set_bind_group(0, &targets_3d.depth_resolve_bg, &[]);
                dpass.draw(0..3, 0..1);
            }

            // 2. Unthresholded HDR Downsample Pyramid + Temporal Eye Adaptation
            if run_eye_adapt {
                let dst_ping = 1 - self.post.exposure_ping;
                let reset_exp = self.post.exposure_needs_reset || cut;
                let sky_luma = l.sky_ambient.dot(Vec3::new(0.2126, 0.7152, 0.0722));
                let night_t = ((sky_luma + l.sun_intensity * 0.5 - 0.06) / (0.28 - 0.06)).clamp(0.0, 1.0);
                let night_factor = 1.0 - night_t * night_t * (3.0 - 2.0 * night_t);
                let eye_u = EyeAdaptUniforms {
                    params0: [
                        dt,
                        t.auto_exposure.clamp(0.0, 4.0),
                        t.auto_exposure_ev_range.clamp(0.0, 4.0),
                        is_cockpit,
                    ],
                    params1: [if reset_exp { 1.0 } else { 0.0 }, 0.24, 3.0, 1.1],
                    params2: [night_factor, 0.0, 0.0, 0.0],
                };
                super::stage_write_buffer(
                    &mut self.staging.belt,
                    encoder,
                    &self.post.eye_adapt_uniform_buf,
                    0,
                    bytemuck::bytes_of(&eye_u),
                );

                for mip in &targets_3d.adapt_mips {
                    let ts_writes = profiler
                        .as_mut()
                        .and_then(|p| p.alloc_span(ProfileSpanKind::PostEyeAdapt));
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
                    apass.set_pipeline(&gpu_3d.pipelines.pipeline_bloom_down);
                    apass.set_bind_group(0, &mip.down_bg, &[]);
                    apass.draw(0..3, 0..1);
                }

                let ts_writes = profiler
                    .as_mut()
                    .and_then(|p| p.alloc_span(ProfileSpanKind::PostEyeAdapt));
                let mut epass =
                    encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                        label: Some("eye-adapt-pass"),
                        color_attachments: &[Some(
                            wgpu::RenderPassColorAttachment {
                                view: &targets_3d.exposure_views[dst_ping],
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
                epass.set_pipeline(&gpu_3d.pipelines.pipeline_eye_adapt);
                epass.set_bind_group(0, &targets_3d.eye_adapt_bgs[dst_ping], &[]);
                epass.draw(0..3, 0..1);
                self.post.exposure_ping = dst_ping;
                self.post.exposure_needs_reset = false;
                tonemap_exp_idx = dst_ping;
            } else {
                self.post.exposure_needs_reset = true;
            }

            // 3 & 4. Bloom Downsample + Upsample Pyramid (6 levels)
            if run_bloom {
                let mip0_u = BloomUniforms {
                    texel_and_thresh: [
                        1.0 / (out_w.max(1) as f32),
                        1.0 / (out_h.max(1) as f32),
                        t.bloom_threshold.clamp(0.0, 10.0),
                        t.bloom_knee.clamp(0.0, 5.0),
                    ],
                    filter_params: [0.0; 4],
                };
                super::stage_write_buffer(
                    &mut self.staging.belt,
                    encoder,
                    &targets_3d.bloom_mips[0].down_ub,
                    0,
                    bytemuck::bytes_of(&mip0_u),
                );

                for (level, mip) in targets_3d.bloom_mips.iter().enumerate() {
                    let ts_writes = profiler
                        .as_mut()
                        .and_then(|p| p.alloc_span(ProfileSpanKind::PostBloom));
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
                        &gpu_3d.pipelines.pipeline_bloom_down_first
                    } else {
                        &gpu_3d.pipelines.pipeline_bloom_down
                    });
                    bpass.set_bind_group(0, &mip.down_bg, &[]);
                    bpass.draw(0..3, 0..1);
                }

                for level in (1..targets_3d.bloom_mips.len()).rev() {
                    if let Some(up_bg) = &targets_3d.bloom_mips[level].up_bg {
                        let dst_view = &targets_3d.bloom_mips[level - 1].view;
                        let ts_writes = profiler
                            .as_mut()
                            .and_then(|p| p.alloc_span(ProfileSpanKind::PostBloom));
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
                        bpass.set_pipeline(&gpu_3d.pipelines.pipeline_bloom_up);
                        bpass.set_bind_group(0, up_bg, &[]);
                        bpass.draw(0..3, 0..1);
                    }
                }
            }

            // 5. Half-res Lens Flare + God Rays + Veiling Glare + Starburst + Dirt
            if run_lens_flare {
                let det = pass.camera_vp.determinant();
                let inv_vp = if det.is_finite() && det.abs() > 1e-8 {
                    pass.camera_vp.inverse()
                } else {
                    glam::Mat4::IDENTITY
                };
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
                        out_w as f32,
                        out_h as f32,
                        self.post.post_time_sec,
                        god_rays_eff,
                    ],
                    inv_vp: inv_vp.to_cols_array_2d(),
                    headlight_shadow_vp: l.headlight_shadow_vp.to_cols_array_2d(),
                    cam_pos_scatter: [
                        pass.camera_pos.x,
                        pass.camera_pos.y,
                        pass.camera_pos.z,
                        l.car_light_aux,
                    ],
                    head_l_pos: [
                        l.car_headlight_l_pos.x,
                        l.car_headlight_l_pos.y,
                        l.car_headlight_l_pos.z,
                        l.car_headlight_l_intensity,
                    ],
                    head_l_dir: [
                        l.car_headlight_l_dir.x,
                        l.car_headlight_l_dir.y,
                        l.car_headlight_l_dir.z,
                        l.car_headlight_range,
                    ],
                    head_r_pos: [
                        l.car_headlight_r_pos.x,
                        l.car_headlight_r_pos.y,
                        l.car_headlight_r_pos.z,
                        l.car_headlight_r_intensity,
                    ],
                    head_r_dir: [
                        l.car_headlight_r_dir.x,
                        l.car_headlight_r_dir.y,
                        l.car_headlight_r_dir.z,
                        l.car_high_beam,
                    ],
                    light_right: [
                        l.car_light_right.x,
                        l.car_light_right.y,
                        l.car_light_right.z,
                        if l.headlight_shadow_active { 1.0 } else { 0.0 },
                    ],
                    light_up: [
                        l.car_light_up.x,
                        l.car_light_up.y,
                        l.car_light_up.z,
                        vol_strength,
                    ],
                    head_l_screen,
                    head_r_screen,
                };
                super::stage_write_buffer(
                    &mut self.staging.belt,
                    encoder,
                    &self.post.lens_uniform_buf,
                    0,
                    bytemuck::bytes_of(&lens_u),
                );

                let ts_writes = profiler
                    .as_mut()
                    .and_then(|p| p.alloc_span(ProfileSpanKind::PostLensFlare));
                let mut fpass =
                    encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                        label: Some("lens-flare-pass"),
                        color_attachments: &[Some(
                            wgpu::RenderPassColorAttachment {
                                view: &targets_3d.lens_flare_view,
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
                fpass.set_pipeline(&gpu_3d.pipelines.pipeline_lens_flare);
                fpass.set_bind_group(0, &targets_3d.lens_flare_bg, &[]);
                fpass.draw(0..3, 0..1);
            }

            // 6. Optional Full-Res Spatial Cinema & Weather Pass (DoF, Motion Blur, Droplets, Heat Haze, Splashes)
            if run_spatial {
                let curr_to_prev = if has_prev_vp {
                    let det = pass.camera_vp.determinant();
                    if det.is_finite() && det.abs() > 1e-8 {
                        self.post.prev_camera_vp
                            .expect("prev_camera_vp checked via is_some")
                            * pass.camera_vp.inverse()
                    } else {
                        glam::Mat4::IDENTITY
                    }
                } else {
                    glam::Mat4::IDENTITY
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
                        self.post.post_time_sec,
                    ],
                    dof_params: [
                        t.dof_strength,
                        lp.focus_distance_m.max(0.5),
                        t.dof_aperture,
                        car_mask_near,
                    ],
                    motion_drop: [
                        t.motion_blur,
                        if has_prev_vp { 1.0 } else { 0.0 }
                            + if allow_lens_splashes { 2.0 } else { 0.0 },
                        t.droplets,
                        rain_eff,
                    ],
                    exhaust_params: [ex_u, ex_v, ex_d, if heat_visible { heat_eff } else { 0.0 }],
                };
                super::stage_write_buffer(
                    &mut self.staging.belt,
                    encoder,
                    &self.post.scene_post_uniform_buf,
                    0,
                    bytemuck::bytes_of(&sp_u),
                );
                let ts_writes = profiler
                    .as_mut()
                    .and_then(|p| p.alloc_span(ProfileSpanKind::PostSceneSpatial));
                let mut spass =
                    encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                        label: Some("scene-post-pass"),
                        color_attachments: &[Some(
                            wgpu::RenderPassColorAttachment {
                                view: &targets_3d.post_hdr_view,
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
                spass.set_pipeline(&gpu_3d.pipelines.pipeline_scene_post);
                spass.set_bind_group(0, &targets_3d.scene_post_bg, &[]);
                spass.draw(0..3, 0..1);
                tonemap_use_post_hdr = true;
            }

            let tm_rcas = if pass.taa_eligible {
                if run_dof { 0.10 } else { rcas_strength }
            } else {
                0.0
            };
            let tm_u = TonemapUniforms {
                params: [
                    self.hdr.scene_paper_white_scale,
                    self.hdr.peak_ratio,
                    if self.hdr.output_hdr_active { 1.0 } else { 0.0 },
                    0.0,
                ],
                post_params: [
                    if run_bloom { t.bloom } else { 0.0 },
                    if run_lens_flare { 1.0 } else { 0.0 },
                    t.vignette,
                    if t.dithering { 1.0 } else { 0.0 },
                ],
                post_params2: [
                    if run_eye_adapt {
                        t.auto_exposure.clamp(0.0, 4.0)
                    } else {
                        0.0
                    },
                    tm_rcas,
                    0.0,
                    0.0,
                ],
            };
            super::stage_write_buffer(
                &mut self.staging.belt,
                encoder,
                &self.post.tonemap_uniform_buf,
                0,
                bytemuck::bytes_of(&tm_u),
            );
            self.post.prev_camera_vp = Some(pass.camera_vp);
            self.post.prev_camera_profile = Some(lp.profile);
            self.post.last_lens_telemetry = LensTelemetry {
                active_profile: lp.profile,
                focus_distance_m: lp.focus_distance_m,
                rain_intensity: rain_eff,
                sun_visibility: lp.sun_visibility,
                post_process_ms: self.post.last_lens_telemetry.post_process_ms,
            };
        } else if !overlay {
            // Non-post-processed scene pass (lens effects disabled or reduced viewport):
            // reset tonemap post_params so previous fullscreen settings cannot leak,
            // while preserving RCAS & prev_camera_vp for TAA.
            let tm_u = TonemapUniforms {
                params: [
                    self.hdr.scene_paper_white_scale,
                    self.hdr.peak_ratio,
                    if self.hdr.output_hdr_active { 1.0 } else { 0.0 },
                    0.0,
                ],
                post_params: [0.0; 4],
                post_params2: [0.0, rcas_strength, 0.0, 0.0],
            };
            super::stage_write_buffer(
                &mut self.staging.belt,
                encoder,
                &self.post.tonemap_uniform_buf,
                0,
                bytemuck::bytes_of(&tm_u),
            );
            if is_fullscreen_scene {
                self.post.prev_camera_vp = Some(pass.camera_vp);
                self.post.prev_camera_profile = Some(pass.lens_params.profile);
            }
        }

        let out_load = if overlay || pass.viewport.is_some() {
            if self.staging.main_color_initialized {
                wgpu::LoadOp::Load
            } else {
                wgpu::LoadOp::Clear(wgpu::Color::BLACK)
            }
        } else {
            wgpu::LoadOp::Clear(wgpu::Color::BLACK)
        };
        self.staging.main_color_initialized = true;
        let ts_writes = profiler.as_mut().and_then(|p| p.alloc_span(ProfileSpanKind::Tonemap));
        let mut tpass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some(if overlay {
                "tonemap-overlay-pass"
            } else {
                "tonemap-pass"
            }),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: &self.surface.output_target.output_color_view,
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
        tpass.set_pipeline(match (self.hdr.output_hdr_active, overlay) {
            (false, false) => &gpu_3d.pipelines.pipeline_tonemap_sdr,
            (false, true) => &gpu_3d.pipelines.pipeline_tonemap_overlay_sdr,
            (true, false) => &gpu_3d.pipelines.pipeline_tonemap_hdr,
            (true, true) => &gpu_3d.pipelines.pipeline_tonemap_overlay_hdr,
        });
        let tm_bg = if tonemap_use_post_hdr {
            &targets_3d.post_tonemap_bgs[tonemap_exp_idx]
        } else {
            &targets_3d.hdr_tonemap_bgs[tonemap_exp_idx]
        };
        tpass.set_bind_group(0, tm_bg, &[]);
        tpass.draw(0..3, 0..1);
    }
}
