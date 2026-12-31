use crate::gfx::*;

use crate::frontend::ViewDistance;

use super::obstacles::CarPose;
use super::panels::{PanelId, PanelSystem, PanelTransform};

const MAX_VIBRATION_RAD: f32 = 2.8_f32.to_radians();

#[derive(Clone, Debug)]
pub(super) struct MirrorGlassGeometry {
    pub positions: Vec<Vec3>,
    pub indices: Vec<u16>,
    pub mask_uvs: Vec<Vec2>,
    pub mask_texture: Option<Texture2D>,
}

/// Extracts a 1:1 anti-aliased alpha mask of the fake mirror drawn inside a dark housing bezel
/// on a car texture, returning the cropped mask `Image` and normalized UVs in `[0, 1]^2`.
pub(super) fn build_mirror_mask_image(
    source: &Image,
    uvs: &[Vec2],
) -> Option<(Image, Vec<Vec2>)> {
    if uvs.is_empty() || source.width == 0 || source.height == 0 {
        return None;
    }
    let w = source.width as f32;
    let h = source.height as f32;
    let mut u_min = f32::INFINITY;
    let mut u_max = f32::NEG_INFINITY;
    let mut v_min = f32::INFINITY;
    let mut v_max = f32::NEG_INFINITY;
    for &uv in uvs {
        u_min = u_min.min(uv.x);
        u_max = u_max.max(uv.x);
        v_min = v_min.min(uv.y);
        v_max = v_max.max(uv.y);
    }
    let x0 = ((u_min * w).floor() as i32 - 1).clamp(0, source.width as i32 - 1) as u32;
    let y0 = ((v_min * h).floor() as i32 - 1).clamp(0, source.height as i32 - 1) as u32;
    let x1 = ((u_max * w).ceil() as i32 + 1).clamp(x0 as i32 + 1, source.width as i32) as u32;
    let y1 = ((v_max * h).ceil() as i32 + 1).clamp(y0 as i32 + 1, source.height as i32) as u32;
    let cw = (x1 - x0) as usize;
    let ch = (y1 - y0) as usize;
    if cw < 3 || ch < 3 {
        return None;
    }

    let mut lumas = vec![0.0_f32; cw * ch];
    let mut min_luma = 1.0_f32;
    let mut max_luma = 0.0_f32;
    for y in 0..ch {
        for x in 0..cw {
            let c = source.get_pixel(x0 + x as u32, y0 + y as u32);
            let luma = 0.299 * c.r + 0.587 * c.g + 0.114 * c.b;
            lumas[y * cw + x] = luma;
            min_luma = min_luma.min(luma);
            max_luma = max_luma.max(luma);
        }
    }
    // Only build a texture-derived mask when there is a real dark bezel vs brighter mirror interior.
    if max_luma - min_luma < 0.12 {
        return None;
    }
    let lo = (min_luma + (max_luma - min_luma) * 0.10).clamp(0.04, 0.14);
    let hi = (lo + 0.10).min(max_luma.max(lo + 0.02));

    // Compute an adaptive upper luma bound from the patch border: if exterior body paint
    // appears bright (> 0.72) on the outer rim, cap just below it to prevent leakage;
    // otherwise allow bright mirror glass (up to 0.95) inside a dark bezel.
    let mut bright_border_sum = 0.0_f32;
    let mut bright_border_count = 0_usize;
    for y in 0..ch {
        for x in 0..cw {
            if x == 0 || x + 1 == cw || y == 0 || y + 1 == ch {
                let luma = lumas[y * cw + x];
                if luma > 0.72 {
                    bright_border_sum += luma;
                    bright_border_count += 1;
                }
            }
        }
    }
    let upper_luma = if bright_border_count > 0 {
        let border_avg = bright_border_sum / bright_border_count as f32;
        (border_avg - 0.08).clamp(0.55, 0.92)
    } else {
        0.95
    };

    // Locate the bright fake-mirror seed nearest the center of the UV quad, then flood-fill
    // strictly inside the dark bezel so exterior body paint corners can never leak into the mask.
    let cx = cw / 2;
    let cy = ch / 2;
    let mut seed: Option<(usize, usize)> = None;
    let mut best_d2 = usize::MAX;
    for y in 0..ch {
        for x in 0..cw {
            let luma = lumas[y * cw + x];
            if luma >= hi && luma <= upper_luma {
                let dx = x.abs_diff(cx);
                let dy = y.abs_diff(cy);
                let d2 = dx * dx + dy * dy;
                if d2 < best_d2 {
                    best_d2 = d2;
                    seed = Some((x, y));
                }
            }
        }
    }
    let seed = seed?;

    let mut visited = vec![false; cw * ch];
    let mut stack = vec![seed];
    visited[seed.1 * cw + seed.0] = true;
    while let Some((x, y)) = stack.pop() {
        for (nx, ny) in [
            (x.wrapping_sub(1), y),
            (x + 1, y),
            (x, y.wrapping_sub(1)),
            (x, y + 1),
        ] {
            if nx < cw && ny < ch && !visited[ny * cw + nx] {
                let luma = lumas[ny * cw + nx];
                if luma >= lo && luma <= upper_luma {
                    visited[ny * cw + nx] = true;
                    stack.push((nx, ny));
                }
            }
        }
    }

    let mut mask = Image::gen_image_color(cw as u16, ch as u16, Color::new(1.0, 1.0, 1.0, 0.0));
    for y in 0..ch {
        for x in 0..cw {
            if !visited[y * cw + x] {
                continue;
            }
            let luma = lumas[y * cw + x];
            let t = ((luma - lo) / (hi - lo)).clamp(0.0, 1.0);
            let alpha = t * t * (3.0 - 2.0 * t);
            mask.set_pixel(x as u32, y as u32, Color::new(1.0, 1.0, 1.0, alpha));
        }
    }

    let norm_uvs = uvs
        .iter()
        .map(|&uv| {
            let mu = ((uv.x * w - x0 as f32) / cw as f32).clamp(0.0, 1.0);
            let mv = ((uv.y * h - y0 as f32) / ch as f32).clamp(0.0, 1.0);
            vec2(mu, mv)
        })
        .collect();
    Some((mask, norm_uvs))
}

#[derive(Clone, Copy, Debug)]
pub(super) struct MirrorOscillator {
    pitch: f32,
    pitch_vel: f32,
    yaw: f32,
    yaw_vel: f32,
    omega: f32,
    zeta: f32,
    phase: f32,
}

impl MirrorOscillator {
    pub(super) fn new(freq_hz: f32, zeta: f32, phase: f32) -> Self {
        Self {
            pitch: 0.0,
            pitch_vel: 0.0,
            yaw: 0.0,
            yaw_vel: 0.0,
            omega: std::f32::consts::TAU * freq_hz,
            zeta,
            phase,
        }
    }

    pub(super) fn reset(&mut self) {
        self.pitch = 0.0;
        self.pitch_vel = 0.0;
        self.yaw = 0.0;
        self.yaw_vel = 0.0;
    }

    pub(super) fn impulse(&mut self, pitch_kick: f32, yaw_kick: f32) {
        self.pitch_vel += pitch_kick;
        self.yaw_vel += yaw_kick;
    }

    pub(super) fn step(&mut self, dt: f32, local_accel: Vec3, speed_mps: f32) {
        let dt = dt.clamp(1e-4, 0.04);
        self.phase += dt * 47.0;
        let buzz = (speed_mps / 45.0).clamp(0.0, 1.0) * 0.00055;
        let drive_pitch = (-local_accel.y * 0.0014 + local_accel.z * 0.0008).clamp(-0.04, 0.04)
            + self.phase.sin() * buzz;
        let drive_yaw = (-local_accel.x * 0.0012).clamp(-0.04, 0.04)
            + (self.phase * 1.37).cos() * buzz * 0.7;

        let substeps = 2;
        let h = dt / substeps as f32;
        let k = self.omega * self.omega;
        let c = 2.0 * self.zeta * self.omega;
        for _ in 0..substeps {
            let ap = k * (drive_pitch - self.pitch) - c * self.pitch_vel;
            let ay = k * (drive_yaw - self.yaw) - c * self.yaw_vel;
            self.pitch_vel += ap * h;
            self.yaw_vel += ay * h;
            self.pitch =
                (self.pitch + self.pitch_vel * h).clamp(-MAX_VIBRATION_RAD, MAX_VIBRATION_RAD);
            self.yaw = (self.yaw + self.yaw_vel * h).clamp(-MAX_VIBRATION_RAD, MAX_VIBRATION_RAD);
        }
    }

    pub(super) fn angles(&self) -> (f32, f32) {
        (self.pitch, self.yaw)
    }
}

/// Computes the exact optical mirror normal that reflects the driver's center sightline
/// `(eye_local -> center_local)` along `desired_rear_dir` (law of reflection bisector).
pub(super) fn aimed_mirror_normal(
    eye_local: Vec3,
    center_local: Vec3,
    desired_rear_dir: Vec3,
) -> Vec3 {
    let to_driver = (eye_local - center_local).normalize_or_zero();
    let rear = desired_rear_dir.normalize_or_zero();
    let bisector = to_driver + rear;
    if bisector.length_squared() > 1e-6 {
        bisector.normalize()
    } else {
        -Vec3::Z
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct MirrorRenderPlan {
    pub eye: Vec3,
    pub target: Vec3,
    pub up: Vec3,
    pub fovy: f32,
    pub aspect: f32,
    pub z_near: f32,
    pub z_far: f32,
    pub viewport_w: u32,
    pub viewport_h: u32,
    pub res_scale: f32,
}

/// Computes the adaptive render-target viewport dimensions for a mirror based on its projected
/// pixel footprint on the main camera screen (keeping a 1.25× supersampling margin so texel
/// density stays crisp at every camera distance).
pub(super) fn compute_mirror_viewport_size(
    vertices_world: &[Vec3],
    main_vp: Mat4,
    phys_w: f32,
    phys_h: f32,
    rt_w: u32,
    rt_h: u32,
) -> Option<(u32, u32, f32)> {
    if vertices_world.is_empty() || rt_w == 0 || rt_h == 0 {
        return None;
    }
    let mut min_x = f32::INFINITY;
    let mut max_x = f32::NEG_INFINITY;
    let mut min_y = f32::INFINITY;
    let mut max_y = f32::NEG_INFINITY;
    let mut any_in_front = false;
    let mut any_behind = false;
    for &p in vertices_world {
        let clip = main_vp * p.extend(1.0);
        if clip.w <= 0.01 {
            any_behind = true;
            continue;
        }
        any_in_front = true;
        let ndc_x = clip.x / clip.w;
        let ndc_y = clip.y / clip.w;
        min_x = min_x.min(ndc_x);
        max_x = max_x.max(ndc_x);
        min_y = min_y.min(ndc_y);
        max_y = max_y.max(ndc_y);
    }
    if !any_in_front {
        return None;
    }
    if any_behind {
        // Straddles the near plane (very close cockpit mirror): render at full native resolution.
        return Some((rt_w, rt_h, 1.0));
    }
    if max_x < -1.02 || min_x > 1.02 || max_y < -1.02 || min_y > 1.02 {
        return None;
    }
    let proj_w_px = ((max_x - min_x) * 0.5 * phys_w).max(0.0);
    let proj_h_px = ((max_y - min_y) * 0.5 * phys_h).max(0.0);
    if proj_w_px < 4.0 && proj_h_px < 4.0 {
        return None;
    }
    let needed_scale = (proj_w_px * 1.25 / rt_w as f32).max(proj_h_px * 1.25 / rt_h as f32);
    let scale = needed_scale.clamp(0.15, 1.0);
    let active_w = (((rt_w as f32 * scale) / 8.0).ceil() as u32 * 8).clamp(32, rt_w);
    let eff_scale = active_w as f32 / rt_w as f32;
    let active_h = ((rt_h as f32 * eff_scale).round() as u32).clamp(20, rt_h);
    Some((active_w, active_h, eff_scale))
}

/// Computes the reflected virtual camera and exact projective UVs for an arbitrary planar mirror mesh,
/// writing UVs into the caller-provided `out_uvs` buffer to avoid per-frame allocations.
#[allow(clippy::too_many_arguments)]
pub(super) fn mirror_camera_and_uvs(
    viewer_eye: Vec3,
    center: Vec3,
    up_hint: Vec3,
    normal: Vec3,
    vertices_world: &[Vec3],
    aspect: f32,
    view_distance: ViewDistance,
    out_uvs: &mut Vec<Vec2>,
) -> Option<MirrorRenderPlan> {
    if vertices_world.len() < 3 {
        return None;
    }
    let n = normal.normalize_or_zero();
    let d = (viewer_eye - center).dot(n);
    if d <= 0.02 {
        return None;
    }

    let reflected_eye = viewer_eye - 2.0 * d * n;
    let forward = (center - reflected_eye).normalize_or_zero();
    if forward.length_squared() < 1e-6 {
        return None;
    }
    let cam_right = forward.cross(up_hint).normalize_or_zero();
    if cam_right.length_squared() < 1e-6 {
        return None;
    }
    let cam_up = cam_right.cross(forward).normalize_or_zero();

    let mut max_tan_y = 0.10_f32;
    let mut max_tan_x = 0.10_f32;
    for &p in vertices_world {
        let rel = p - reflected_eye;
        let depth = rel.dot(forward).max(0.05);
        max_tan_y = max_tan_y.max(rel.dot(cam_up).abs() / depth);
        max_tan_x = max_tan_x.max(rel.dot(cam_right).abs() / depth);
    }
    let required_tan_y = max_tan_y.max(max_tan_x / aspect.max(0.1)) * 1.10;
    let fovy = (2.0 * required_tan_y.atan()).clamp(14.0_f32.to_radians(), 74.0_f32.to_radians());
    let z_near = (d * 0.72).max(0.08);
    let z_far = view_distance.mirror_z_far();

    let vp = Mat4::perspective_rh(fovy, aspect, z_near, z_far)
        * Mat4::look_at_rh(reflected_eye, center, cam_up);

    out_uvs.clear();
    out_uvs.reserve(vertices_world.len().saturating_sub(out_uvs.capacity()));
    for &p in vertices_world {
        let clip = vp * p.extend(1.0);
        if clip.w.abs() < 1e-5 {
            return None;
        }
        let ndc = clip.truncate() / clip.w;
        out_uvs.push(vec2(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5));
    }

    Some(MirrorRenderPlan {
        eye: reflected_eye,
        target: center,
        up: cam_up,
        fovy,
        aspect,
        z_near,
        z_far,
        viewport_w: 0,
        viewport_h: 0,
        res_scale: 1.0,
    })
}

pub(super) struct MirrorSurface {
    panel_id: Option<PanelId>,
    center_local: Vec3,
    up_local: Vec3,
    normal_local: Vec3,
    local_vertices: Vec<Vec3>,
    mask_uvs: Vec<Vec2>,
    mask_texture: Option<Texture2D>,
    world_scratch: Vec<Vec3>,
    uv_scratch: Vec<Vec2>,
    oscillator: MirrorOscillator,
    pub(super) render_target: RenderTarget,
    pub(super) rt_width: u32,
    pub(super) rt_height: u32,
    glass_mesh: Mesh,
    housing_mesh: Option<Mesh>,
    housing_local: Vec<Vec3>,
    active: bool,
}

pub(super) struct MirrorRig {
    pub(super) mirrors: Vec<MirrorSurface>,
    last_velocity: Option<Vec3>,
    masked_material: Option<Material>,
}

impl MirrorRig {
    pub(super) fn new(
        mirror_l: Option<MirrorGlassGeometry>,
        mirror_r: Option<MirrorGlassGeometry>,
        eye_local: Vec3,
        center_mirror_offset: Option<Vec3>,
    ) -> Self {
        let mut mirrors = Vec::with_capacity(3);

        if let Some(geom) = mirror_l {
            let desired_rear = vec3(0.16, -0.02, -1.0).normalize();
            mirrors.push(Self::wing_mirror(
                PanelId::MirrorL,
                geom,
                eye_local,
                desired_rear,
                21.0,
                0.0,
            ));
        }
        if let Some(geom) = mirror_r {
            let desired_rear = vec3(-0.16, -0.02, -1.0).normalize();
            mirrors.push(Self::wing_mirror(
                PanelId::MirrorR,
                geom,
                eye_local,
                desired_rear,
                22.5,
                1.7,
            ));
        }

        // Interior center rearview mirror mounted inside the cabin just below the sunstrip,
        // strictly behind (closer to the driver than) the sloped windshield glass.
        let offset = center_mirror_offset.unwrap_or(vec3(0.0, 0.13, 0.36));
        let center_pos = vec3(offset.x, eye_local.y + offset.y, eye_local.z + offset.z);
        mirrors.push(Self::center_mirror(center_pos, eye_local));

        let masked_material = Some(Material::mirror_mask());

        Self {
            mirrors,
            last_velocity: None,
            masked_material,
        }
    }

    fn make_rt(width: u32, height: u32) -> RenderTarget {
        let rt = render_target_ex(
            width,
            height,
            RenderTargetParams {
                sample_count: 1,
                depth: true,
            },
        );
        rt.texture.set_filter(FilterMode::Linear);
        rt
    }

    fn wing_mirror(
        panel_id: PanelId,
        geom: MirrorGlassGeometry,
        eye_local: Vec3,
        desired_rear_dir: Vec3,
        freq_hz: f32,
        phase: f32,
    ) -> MirrorSurface {
        let mut mn = Vec3::splat(f32::INFINITY);
        let mut mx = Vec3::splat(f32::NEG_INFINITY);
        for &p in &geom.positions {
            mn = mn.min(p);
            mx = mx.max(p);
        }
        let center_local = (mn + mx) * 0.5;
        let normal_local = aimed_mirror_normal(eye_local, center_local, desired_rear_dir);
        let up_local = Vec3::Y;
        let rt = Self::make_rt(256, 160);
        let vcount = geom.positions.len();
        let glass_mesh = Mesh {
            vertices: vec![Vertex::new2(Vec3::ZERO, Vec2::ZERO, WHITE); vcount],
            indices: geom.indices,
            texture: Some(rt.texture.clone()),
        };
        MirrorSurface {
            panel_id: Some(panel_id),
            center_local,
            up_local,
            normal_local,
            local_vertices: geom.positions,
            mask_uvs: geom.mask_uvs,
            mask_texture: geom.mask_texture,
            world_scratch: vec![Vec3::ZERO; vcount],
            uv_scratch: Vec::with_capacity(vcount),
            oscillator: MirrorOscillator::new(freq_hz, 0.14, phase),
            render_target: rt,
            rt_width: 256,
            rt_height: 160,
            glass_mesh,
            housing_mesh: None,
            housing_local: Vec::new(),
            active: false,
        }
    }

    fn center_mirror(center_local: Vec3, eye_local: Vec3) -> MirrorSurface {
        let half_w = 0.105_f32;
        let half_h = 0.031_f32;
        let desired_rear = vec3(0.0, -0.03, -1.0).normalize();
        let normal_local = aimed_mirror_normal(eye_local, center_local, desired_rear);
        let right_local = Vec3::Y.cross(normal_local).normalize();
        let up_local = normal_local.cross(right_local).normalize();
        let local_vertices = vec![
            center_local - right_local * half_w - up_local * half_h,
            center_local + right_local * half_w - up_local * half_h,
            center_local + right_local * half_w + up_local * half_h,
            center_local - right_local * half_w + up_local * half_h,
        ];
        let rt = Self::make_rt(320, 112);
        let glass_mesh = Mesh {
            vertices: vec![Vertex::new2(Vec3::ZERO, Vec2::ZERO, WHITE); 4],
            indices: vec![0, 1, 2, 0, 2, 3],
            texture: Some(rt.texture.clone()),
        };

        let bw = half_w + 0.008;
        let bh = half_h + 0.007;
        let back = center_local - normal_local * 0.004;
        let housing_local = vec![
            back - right_local * bw - up_local * bh,
            back + right_local * bw - up_local * bh,
            back + right_local * bw + up_local * bh,
            back - right_local * bw + up_local * bh,
        ];
        let dark = color_u8!(26, 28, 32, 255);
        let housing_mesh = Mesh {
            vertices: housing_local
                .iter()
                .map(|&p| Vertex::new2(p, Vec2::ZERO, dark))
                .collect(),
            indices: vec![0, 1, 2, 0, 2, 3],
            texture: None,
        };

        MirrorSurface {
            panel_id: None,
            center_local,
            up_local,
            normal_local,
            local_vertices,
            mask_uvs: Vec::new(),
            mask_texture: None,
            world_scratch: vec![Vec3::ZERO; 4],
            uv_scratch: Vec::with_capacity(4),
            oscillator: MirrorOscillator::new(26.0, 0.16, 3.1),
            render_target: rt,
            rt_width: 320,
            rt_height: 112,
            glass_mesh,
            housing_mesh: Some(housing_mesh),
            housing_local,
            active: false,
        }
    }

    pub(super) fn reset(&mut self) {
        self.last_velocity = None;
        for m in &mut self.mirrors {
            m.oscillator.reset();
        }
    }

    pub(super) fn update_vibration(
        &mut self,
        dt: f32,
        pose: CarPose,
        world_velocity: Vec3,
        impact_energy_j: f32,
    ) {
        let local_accel = if let Some(prev) = self.last_velocity {
            let world_accel = (world_velocity - prev) / dt.max(1e-4);
            pose.rotation.inverse() * world_accel
        } else {
            Vec3::ZERO
        };
        self.last_velocity = Some(world_velocity);
        let speed = world_velocity.length();

        let shock = (impact_energy_j / 12_000.0).clamp(0.0, 1.0);
        for (idx, m) in self.mirrors.iter_mut().enumerate() {
            if shock > 0.01 {
                let sign = if idx % 2 == 0 { 1.0 } else { -1.0 };
                m.oscillator.impulse(shock * 0.85, shock * 0.55 * sign);
            }
            m.oscillator.step(dt, local_accel, speed);
        }
    }

    pub(super) fn prepare_plans(
        &mut self,
        viewer_eye: Vec3,
        pose: CarPose,
        panels: &PanelSystem,
        view_distance: ViewDistance,
        include_center: bool,
        main_vp: Mat4,
        phys_size: (f32, f32),
    ) -> Vec<(usize, MirrorRenderPlan)> {
        let mut plans = Vec::with_capacity(self.mirrors.len());
        let tint = Color::new(0.90, 0.94, 0.96, 1.0);

        for (idx, m) in self.mirrors.iter_mut().enumerate() {
            m.active = false;
            if m.panel_id.is_none() && !include_center {
                continue;
            }
            let (world_center, world_rot, local_mat) = if let Some(pid) = m.panel_id {
                match panels.panel_transform(pid, pose) {
                    Some(PanelTransform::World { .. }) => {
                        continue;
                    }
                    Some(PanelTransform::Local(mat)) => {
                        let (_, rot, _) = mat.to_scale_rotation_translation();
                        (
                            pose.position + pose.rotation * mat.transform_point3(m.center_local),
                            pose.rotation * rot,
                            Some(mat),
                        )
                    }
                    None => (
                        pose.position + pose.rotation * m.center_local,
                        pose.rotation,
                        None,
                    ),
                }
            } else {
                (
                    pose.position + pose.rotation * m.center_local,
                    pose.rotation,
                    None,
                )
            };

            for (dst, &src) in m.world_scratch.iter_mut().zip(&m.local_vertices) {
                let p = local_mat.map_or(src, |mat| mat.transform_point3(src));
                *dst = pose.position + pose.rotation * p;
            }

            let Some((active_w, active_h, res_scale)) = compute_mirror_viewport_size(
                &m.world_scratch,
                main_vp,
                phys_size.0,
                phys_size.1,
                m.rt_width,
                m.rt_height,
            ) else {
                continue;
            };
            let active_aspect = (active_w as f32) / (active_h.max(1) as f32);

            let (vib_pitch, vib_yaw) = m.oscillator.angles();
            let vib_rot = Quat::from_rotation_y(vib_yaw) * Quat::from_rotation_x(vib_pitch);
            let up_w = (world_rot * m.up_local).normalize();
            let normal_w = (world_rot * (vib_rot * m.normal_local)).normalize();

            if let Some(mut plan) = mirror_camera_and_uvs(
                viewer_eye,
                world_center,
                up_w,
                normal_w,
                &m.world_scratch,
                active_aspect,
                view_distance,
                &mut m.uv_scratch,
            ) {
                let sub_vp = active_w < m.rt_width || active_h < m.rt_height;
                let u_min = 0.5 / (m.rt_width as f32);
                let u_max = (active_w as f32 - 0.5) / (m.rt_width as f32);
                let v_min = 0.5 / (m.rt_height as f32);
                let v_max = (active_h as f32 - 0.5) / (m.rt_height as f32);
                for (i, ((v, &pos), &uv_raw)) in m
                    .glass_mesh
                    .vertices
                    .iter_mut()
                    .zip(&m.world_scratch)
                    .zip(&m.uv_scratch)
                    .enumerate()
                {
                    let uv = if sub_vp {
                        vec2(
                            u_min + uv_raw.x.clamp(0.0, 1.0) * (u_max - u_min),
                            v_min + uv_raw.y.clamp(0.0, 1.0) * (v_max - v_min),
                        )
                    } else {
                        uv_raw
                    };
                    let mut vert = Vertex::new2(pos, uv, tint);
                    if let Some(&muv) = m.mask_uvs.get(i) {
                        vert.aux = vec4(muv.x, muv.y, 0.0, 0.0);
                    }
                    *v = vert;
                }
                if let Some(housing) = &mut m.housing_mesh {
                    for (v, &local) in housing.vertices.iter_mut().zip(&m.housing_local) {
                        v.position = pose.position + pose.rotation * local;
                    }
                }
                plan.viewport_w = active_w;
                plan.viewport_h = active_h;
                plan.res_scale = res_scale;
                m.active = true;
                plans.push((idx, plan));
            }
        }
        plans
    }

    pub(super) fn draw_wing_mirrors(&self, solid: &Material, car_world_to_prev: Mat4) {
        for m in &self.mirrors {
            if !m.active || m.panel_id.is_none() {
                continue;
            }
            if let (Some(mat), Some(mask_tex)) = (&self.masked_material, &m.mask_texture) {
                gl_use_material(mat);
                mat.set_mask_texture(mask_tex.clone());
                draw_mesh_with_prev_model(&m.glass_mesh, Mat4::IDENTITY, car_world_to_prev);
            } else {
                gl_use_material(solid);
                solid.set_alpha_mode(crate::gfx::AlphaMode::Opaque);
                solid.set_spec_strength(0.0);
                draw_mesh_with_prev_model(&m.glass_mesh, Mat4::IDENTITY, car_world_to_prev);
            }
        }
        gl_use_default_material();
    }

    pub(super) fn draw_center_mirror(&self, solid: &Material, car_world_to_prev: Mat4) {
        gl_use_material(solid);
        solid.set_alpha_mode(crate::gfx::AlphaMode::Opaque);
        solid.set_spec_strength(0.0);
        for m in &self.mirrors {
            if !m.active || m.panel_id.is_some() {
                continue;
            }
            if let Some(housing) = &m.housing_mesh {
                draw_mesh_with_prev_model(housing, Mat4::IDENTITY, car_world_to_prev);
            }
            draw_mesh_with_prev_model(&m.glass_mesh, Mat4::IDENTITY, car_world_to_prev);
        }
        gl_use_default_material();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mirror_reflection_law_and_parallax() {
        let center = vec3(0.0, 0.64, 0.34);
        let eye_a = vec3(0.38, 0.48, -0.14);
        let desired_rear = vec3(0.0, -0.03, -1.0).normalize();
        let normal = aimed_mirror_normal(eye_a, center, desired_rear);

        // Law of reflection: ray from reflected_eye through center must align with desired_rear!
        let right = Vec3::Y.cross(normal).normalize();
        let up = normal.cross(right).normalize();
        let quad = [
            center - right * 0.1 - up * 0.03,
            center + right * 0.1 - up * 0.03,
            center + right * 0.1 + up * 0.03,
            center - right * 0.1 + up * 0.03,
        ];
        let mut uvs = Vec::new();
        let plan_a = mirror_camera_and_uvs(
            eye_a,
            center,
            up,
            normal,
            &quad,
            2.8,
            ViewDistance::Meters(180.0),
            &mut uvs,
        )
        .unwrap();
        assert_eq!(uvs.len(), 4);
        let reflected_dir = (center - plan_a.eye).normalize();
        assert!(
            reflected_dir.dot(desired_rear) > 0.999,
            "aimed mirror must reflect driver sightline along desired_rear: got {reflected_dir:?} vs {desired_rear:?}"
        );

        // Moving driver eye laterally must shift the reflected eye (true parallax).
        let eye_b = eye_a + vec3(0.15, 0.0, 0.0);
        let plan_b = mirror_camera_and_uvs(
            eye_b,
            center,
            up,
            normal,
            &quad,
            2.8,
            ViewDistance::Meters(180.0),
            &mut uvs,
        )
        .unwrap();
        assert!(plan_b.eye.distance(plan_a.eye) > 0.10);

        // Vibrating the mirror normal by 1° tilts the reflected sightline by ~2°.
        let tilted_n = (Quat::from_rotation_x(1.0_f32.to_radians()) * normal).normalize();
        let plan_vib = mirror_camera_and_uvs(
            eye_a,
            center,
            up,
            tilted_n,
            &quad,
            2.8,
            ViewDistance::Meters(180.0),
            &mut uvs,
        )
        .unwrap();
        let dir_a = (center - plan_a.eye).normalize();
        let dir_vib = (center - plan_vib.eye).normalize();
        let angle_deg = dir_a.dot(dir_vib).clamp(-1.0, 1.0).acos().to_degrees();
        assert!(
            (angle_deg - 2.0).abs() < 0.35,
            "expected ~2° optical deflection for 1° mirror tilt, got {angle_deg:.2}°"
        );
    }

    #[test]
    fn mirror_oscillator_excites_on_shock_and_damps_out() {
        let mut osc = MirrorOscillator::new(21.0, 0.14, 0.0);
        osc.impulse(0.6, -0.4);
        let mut peak = 0.0_f32;
        for _ in 0..40 {
            osc.step(1.0 / 120.0, Vec3::ZERO, 0.0);
            let (p, y) = osc.angles();
            peak = peak.max(p.abs()).max(y.abs());
        }
        assert!(peak > 0.002, "oscillator should visibly deflect on shock");
        for _ in 0..360 {
            osc.step(1.0 / 120.0, Vec3::ZERO, 0.0);
        }
        let (p, y) = osc.angles();
        assert!(
            p.abs() < 0.001 && y.abs() < 0.001,
            "oscillator should damp back toward rest, got ({p}, {y})"
        );
    }

    #[test]
    fn mirror_mask_extracts_fake_mirror_and_preserves_bezel() {
        // 32x32 dark black bezel with a lighter grey fake mirror rectangle in the interior.
        let mut img = Image::gen_image_color(32, 32, Color::new(0.03, 0.03, 0.03, 1.0));
        for y in 8..24 {
            for x in 6..26 {
                img.set_pixel(x, y, Color::new(0.45, 0.48, 0.50, 1.0));
            }
        }
        let uvs = [
            vec2(0.05, 0.05),
            vec2(0.95, 0.05),
            vec2(0.95, 0.95),
            vec2(0.05, 0.95),
        ];
        let (mask, norm_uvs) =
            build_mirror_mask_image(&img, &uvs).expect("should detect mirror inside dark bezel");
        assert_eq!(norm_uvs.len(), 4);
        // Dark bezel corner must have alpha ~0.
        assert!(mask.get_pixel(1, 1).a < 0.05);
        // Bright grey mirror interior must have alpha ~1.
        assert!(mask.get_pixel(mask.width as u32 / 2, mask.height as u32 / 2).a > 0.95);
    }

    #[test]
    fn mirror_mask_adaptive_threshold_handles_bright_glass_and_white_paint_corners() {
        // Case A: bright mirror glass (0.82) inside a dark bezel with no white paint on border.
        let mut bright_img = Image::gen_image_color(32, 32, Color::new(0.03, 0.03, 0.03, 1.0));
        for y in 8..24 {
            for x in 6..26 {
                bright_img.set_pixel(x, y, Color::new(0.82, 0.82, 0.82, 1.0));
            }
        }
        let uvs = [
            vec2(0.05, 0.05),
            vec2(0.95, 0.05),
            vec2(0.95, 0.95),
            vec2(0.05, 0.95),
        ];
        let (mask_a, _) = build_mirror_mask_image(&bright_img, &uvs)
            .expect("adaptive threshold should accept bright mirror inside dark bezel");
        assert!(mask_a.get_pixel(1, 1).a < 0.05);
        assert!(mask_a.get_pixel(mask_a.width as u32 / 2, mask_a.height as u32 / 2).a > 0.95);

        // Case B: grey mirror (0.50) inside dark bezel surrounded by white body paint (0.95) on border.
        let mut paint_img = Image::gen_image_color(32, 32, Color::new(0.95, 0.95, 0.95, 1.0));
        for y in 4..28 {
            for x in 4..28 {
                paint_img.set_pixel(x, y, Color::new(0.04, 0.04, 0.04, 1.0));
            }
        }
        for y in 9..23 {
            for x in 8..24 {
                paint_img.set_pixel(x, y, Color::new(0.50, 0.50, 0.50, 1.0));
            }
        }
        let (mask_b, _) = build_mirror_mask_image(&paint_img, &uvs)
            .expect("should isolate mirror without leaking into white body paint border");
        assert!(mask_b.get_pixel(0, 0).a < 0.05);
        assert!(mask_b.get_pixel(mask_b.width as u32 / 2, mask_b.height as u32 / 2).a > 0.95);
    }

    #[test]
    fn adaptive_mirror_viewport_scales_with_projected_footprint() {
        let vp = Mat4::perspective_rh(60.0_f32.to_radians(), 3440.0 / 1440.0, 0.1, 500.0)
            * Mat4::look_at_rh(Vec3::ZERO, vec3(0.0, 0.0, 1.0), Vec3::Y);
        // Very close mirror (~0.6m away, 0.16m wide): full native resolution.
        let near_quad = [
            vec3(-0.08, -0.05, 0.6),
            vec3(0.08, -0.05, 0.6),
            vec3(0.08, 0.05, 0.6),
            vec3(-0.08, 0.05, 0.6),
        ];
        let (nw, nh, ns) =
            compute_mirror_viewport_size(&near_quad, vp, 3440.0, 1440.0, 256, 160).unwrap();
        assert_eq!((nw, nh), (256, 160));
        assert!((ns - 1.0).abs() < 1e-4);

        // Far chase mirror (~5.5m away, 0.16m wide): scaled down substantially.
        let far_quad = [
            vec3(-0.08, -0.05, 5.5),
            vec3(0.08, -0.05, 5.5),
            vec3(0.08, 0.05, 5.5),
            vec3(-0.08, 0.05, 5.5),
        ];
        let (fw, fh, fs) =
            compute_mirror_viewport_size(&far_quad, vp, 3440.0, 1440.0, 256, 160).unwrap();
        assert!(fw <= 64 && fh <= 48, "expected downscaled chase mirror, got {fw}x{fh}");
        assert!(fs < 0.30);

        // Behind camera -> culled.
        let behind = [
            vec3(-0.08, -0.05, -2.0),
            vec3(0.08, -0.05, -2.0),
            vec3(0.08, 0.05, -2.0),
        ];
        assert!(compute_mirror_viewport_size(&behind, vp, 3440.0, 1440.0, 256, 160).is_none());
    }
}
