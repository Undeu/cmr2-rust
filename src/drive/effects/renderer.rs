#[allow(unused_imports)]
use super::*;

pub(in crate::drive) struct EffectsRenderer {
    pub(super) material: Material,
    pub(super) mesh: Mesh,
    pub(super) uv: Vec<Rect>,
    pub(super) order: Vec<(usize, f32)>,
    pub(super) smoke_material: Material,
    pub(super) smoke_mesh: Mesh,
    pub(super) smoke_order: Vec<(usize, f32)>,
    pub(super) marks_material: Material,
    pub(super) marks_mesh: Mesh,
}

pub(super) fn stamps(entries: &BTreeMap<&str, &[u8]>) -> Result<(Vec<u8>, Vec<Rect>)> {
    let width = COLUMNS * CELL;
    let height = FILES.len().div_ceil(COLUMNS) * CELL;
    let mut atlas = vec![0; width * height * 4];
    let mut uv = Vec::with_capacity(FILES.len());
    for (i, name) in FILES.iter().enumerate() {
        let filename = format!("{name}.dds");
        let bytes = entries
            .get(filename.as_str())
            .ok_or_else(|| format!("{filename} absent de common.bfl"))?;
        let mut stamp = image_from_dds(&Dds::read(Cursor::new(bytes))?, 0)?;
        let x = (i % COLUMNS) * CELL + PADDING;
        let y = (i / COLUMNS) * CELL + PADDING;
        let w = stamp.width() as usize;
        let h = stamp.height() as usize;
        if w + 2 * PADDING > CELL || h + 2 * PADDING > CELL {
            return Err(format!("{filename} dépasse la capacité de son emplacement").into());
        }
        if (SPRAY..=DROP).contains(&i) {
            for pixel in stamp.pixels_mut() {
                let [r, g, b, _] = pixel.0;
                let brightness = r.max(g).max(b);
                let coverage = if i == DROP {
                    brightness.saturating_mul(3)
                } else {
                    brightness
                };
                pixel.0 = [255, 255, 255, coverage];
            }
        } else if (SKID..=SKID + 1).contains(&i) {
            for (x, _, pixel) in stamp.enumerate_pixels_mut() {
                let edge = x.min(w as u32 - 1 - x) as f32;
                pixel.0[3] = (f32::from(pixel.0[3]) * (edge / 4.0).min(1.0)) as u8;
            }
        }
        for row in 0..h {
            let start = ((y + row) * width + x) * 4;
            atlas[start..start + w * 4]
                .copy_from_slice(&stamp.as_raw()[row * w * 4..(row + 1) * w * 4]);
        }
        uv.push(Rect::new(
            x as f32 / width as f32,
            y as f32 / height as f32,
            w as f32 / width as f32,
            h as f32 / height as f32,
        ));
    }
    Ok((atlas, uv))
}

impl EffectsRenderer {
    pub fn new(entries: &BTreeMap<&str, &[u8]>) -> Result<Self> {
        let (pixels, uv) = stamps(entries)?;
        let texture = Texture2D::from_rgba8_srgb(
            (COLUMNS * CELL) as u16,
            (FILES.len().div_ceil(COLUMNS) * CELL) as u16,
            &pixels,
        );
        texture.set_filter(FilterMode::Linear);
        let smoke_tex = smoke_atlas::build_texture();
        Ok(Self {
            material: Material::effects(),
            mesh: Mesh {
                vertices: Vec::with_capacity(MAX_PARTICLES * 4),
                indices: Vec::with_capacity(MAX_PARTICLES * 6),
                texture: Some(texture),
            },
            uv,
            order: Vec::with_capacity(MAX_PARTICLES),
            smoke_material: Material::smoke(),
            smoke_mesh: Mesh {
                vertices: Vec::with_capacity(MAX_SMOKE * 4),
                indices: Vec::with_capacity(MAX_SMOKE * 6),
                texture: Some(smoke_tex),
            },
            smoke_order: Vec::with_capacity(MAX_SMOKE),
            marks_material: Material::skidmarks(),
            marks_mesh: Mesh {
                vertices: Vec::with_capacity(QUADS_PER_BATCH * 4),
                indices: Vec::with_capacity(QUADS_PER_BATCH * 6),
                texture: None,
            },
        })
    }

    pub fn draw_marks(&mut self, effects: &Effects, eye: Vec3, max_distance: f32) {
        let max_sq = max_distance * max_distance;
        let total_marks = effects.marks.len();
        for (i, mark) in effects.marks.iter().enumerate() {
            if mark.end.left.distance_squared(eye) > max_sq
                && mark.start.left.distance_squared(eye) > max_sq
            {
                continue;
            }
            if self.marks_mesh.vertices.len() == QUADS_PER_BATCH * 4 {
                self.submit_marks();
            }
            let decay = mark_fade_decay(i, total_marks, MAX_MARKS);
            let start_c = Color {
                a: mark.start.opacity * decay,
                ..mark.start.color
            };
            let end_c = Color {
                a: mark.end.opacity * decay,
                ..mark.end.color
            };
            let start_aux = vec4(
                mark.start.style.as_f32(),
                mark.start.smear,
                mark.start.wetness_gloss,
                mark.start.lateral_bias,
            );
            let end_aux = vec4(
                mark.end.style.as_f32(),
                mark.end.smear,
                mark.end.wetness_gloss,
                mark.end.lateral_bias,
            );
            let base = self.marks_mesh.vertices.len() as u16;
            let verts = [
                (mark.start.left, vec2(0.0, mark.start.v), start_c, start_aux, mark.start.normal),
                (mark.start.right, vec2(1.0, mark.start.v), start_c, start_aux, mark.start.normal),
                (mark.end.right, vec2(1.0, mark.end.v), end_c, end_aux, mark.end.normal),
                (mark.end.left, vec2(0.0, mark.end.v), end_c, end_aux, mark.end.normal),
            ];
            for (pos, uv, color, aux, normal) in verts {
                let mut vertex = Vertex::new2(pos, uv, color);
                vertex.aux = aux;
                vertex.normal = normal;
                self.marks_mesh.vertices.push(vertex);
            }
            self.marks_mesh
                .indices
                .extend([base, base + 1, base + 2, base, base + 2, base + 3]);
        }
        self.submit_marks();
    }

    pub fn draw(
        &mut self,
        effects: &Effects,
        pose: CarPose,
        eye: Vec3,
        forward: Vec3,
        fraction: f32,
        max_distance: f32,
    ) -> usize {
        let mut total = 0;
        // 1. Solid & ground particles (chips, bounce grains, drops, splats, glass, paint).
        total += self.draw_particle_subset(
            effects,
            pose,
            eye,
            forward,
            fraction,
            max_distance,
            |m| !matches!(m, Motion::Streak | Motion::Flake | Motion::Light | Motion::Spark),
        );
        // 2. Volumetric 3D-lit smoke plumes (sorted back-to-front).
        total += self.draw_smoke_pass(effects, eye, forward, fraction, max_distance, false);
        // 3. Weather precipitation (rain, snow) + emissive sparks & fireworks.
        total += self.draw_particle_subset(
            effects,
            pose,
            eye,
            forward,
            fraction,
            max_distance,
            |m| matches!(m, Motion::Streak | Motion::Flake | Motion::Light | Motion::Spark),
        );
        total
    }

    /// Pre-sorts volumetric smoke once for all planar mirrors looking rearward from the car.
    pub fn prepare_mirror_smoke(
        &mut self,
        effects: &Effects,
        ref_eye: Vec3,
        rear_dir: Vec3,
        fraction: f32,
        max_distance: f32,
    ) {
        self.smoke_order.clear();
        let max_sq = max_distance * max_distance;
        self.smoke_order.extend(
            effects.smoke.iter().enumerate().filter_map(|(i, puff)| {
                let pos = puff.previous.lerp(puff.position, fraction);
                let delta = pos - ref_eye;
                let depth = delta.dot(rear_dir);
                (delta.length_squared() < max_sq && depth > -2.0).then_some((i, depth))
            }),
        );
        self.smoke_order
            .sort_unstable_by(|a, b| b.1.total_cmp(&a.1).then_with(|| a.0.cmp(&b.0)));
    }

    /// Optimized mirror pass: renders pre-sorted volumetric smoke plumes with automatic LOD stride.
    pub fn draw_mirror_prepared(
        &mut self,
        effects: &Effects,
        eye: Vec3,
        forward: Vec3,
        fraction: f32,
    ) -> usize {
        self.emit_sorted_smoke(effects, eye, forward, fraction, true)
    }

    /// Optimized mirror pass: renders only volumetric smoke plumes with automatic LOD stride.
    #[allow(dead_code)]
    pub fn draw_mirror(
        &mut self,
        effects: &Effects,
        eye: Vec3,
        forward: Vec3,
        fraction: f32,
        max_distance: f32,
    ) -> usize {
        self.draw_smoke_pass(effects, eye, forward, fraction, max_distance, true)
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn draw_particle_subset(
        &mut self,
        effects: &Effects,
        pose: CarPose,
        eye: Vec3,
        forward: Vec3,
        fraction: f32,
        max_distance: f32,
        filter: impl Fn(Motion) -> bool,
    ) -> usize {
        self.order.clear();
        let max_sq = max_distance * max_distance;
        let position = |p: &Particle| {
            let local = p.previous.lerp(p.position, fraction);
            if p.motion == Motion::BodySplash {
                pose.position + pose.rotation * local
            } else {
                local
            }
        };
        self.order.extend(
            effects
                .particles
                .iter()
                .enumerate()
                .filter(|(_, p)| filter(p.motion))
                .filter_map(|(i, p)| {
                    let delta = position(p) - eye;
                    (delta.length_squared() < max_sq && delta.dot(forward) > 0.07)
                        .then_some((i, delta.dot(forward)))
                }),
        );
        self.order
            .sort_unstable_by(|a, b| b.1.total_cmp(&a.1).then_with(|| a.0.cmp(&b.0)));
        for i in 0..self.order.len() {
            let particle = &effects.particles[self.order[i].0];
            let position = position(particle);
            let facing = (eye - position).normalize_or_zero();
            let life = (1.0 - particle.age / particle.life.max(1e-3)).clamp(0.0, 1.0);
            let spark_core = particle.motion == Motion::Spark;
            let size = if spark_core {
                let dist = (position - eye).length();
                particle
                    .rendered_size()
                    .max(dist * 0.0014 * life.sqrt())
            } else {
                particle.rendered_size()
            };
            let (right, up, normal) = if particle.motion == Motion::BodySplash {
                (
                    pose.rotation * Vec3::X * size,
                    pose.rotation * Vec3::Z * size,
                    pose.rotation * Vec3::Y,
                )
            } else if particle.motion == Motion::Ground {
                (Vec3::X * size, Vec3::Z * size, Vec3::Y)
            } else {
                let right = Vec3::Y.cross(facing).try_normalize().unwrap_or(Vec3::X);
                let up = facing.cross(right);
                if particle.motion == Motion::Streak {
                    (right * size * 0.34, (up - right * 0.1) * size * 2.1, Vec3::ZERO)
                } else {
                    let (sin, cos) = (particle.spin * particle.age).sin_cos();
                    (
                        (right * cos + up * sin) * size,
                        (up * cos - right * sin) * size,
                        Vec3::ZERO,
                    )
                }
            };
            let color = Color {
                a: particle.opacity(),
                ..particle.color
            };
            let glow_boost = if particle.motion == Motion::Spark {
                10.0 + 22.0 * life * life
            } else if particle.motion == Motion::Light {
                if particle.texture == SPARK {
                    2.4 + 3.4 * life
                } else {
                    3.2
                }
            } else {
                0.0
            };
            self.quad(
                [
                    position - right + up,
                    position + right + up,
                    position + right - up,
                    position - right - up,
                ],
                [color; 4],
                particle.texture,
                glow_boost,
                particle.ground_tint,
                spark_core,
                normal,
            );
        }
        self.submit();
        self.order.len()
    }

    pub(super) fn draw_smoke_pass(
        &mut self,
        effects: &Effects,
        eye: Vec3,
        forward: Vec3,
        fraction: f32,
        max_distance: f32,
        mirror_lod: bool,
    ) -> usize {
        self.smoke_order.clear();
        let max_sq = max_distance * max_distance;
        self.smoke_order.extend(
            effects.smoke.iter().enumerate().filter_map(|(i, puff)| {
                let pos = puff.previous.lerp(puff.position, fraction);
                let delta = pos - eye;
                let depth = delta.dot(forward);
                (delta.length_squared() < max_sq && depth > 0.12).then_some((i, depth))
            }),
        );
        if self.smoke_order.is_empty() {
            return 0;
        }
        self.smoke_order
            .sort_unstable_by(|a, b| b.1.total_cmp(&a.1).then_with(|| a.0.cmp(&b.0)));
        self.emit_sorted_smoke(effects, eye, forward, fraction, mirror_lod)
    }

    pub(super) fn emit_sorted_smoke(
        &mut self,
        effects: &Effects,
        eye: Vec3,
        forward: Vec3,
        fraction: f32,
        mirror_lod: bool,
    ) -> usize {
        if self.smoke_order.is_empty() {
            return 0;
        }

        let (stride, radius_boost, alpha_boost) = if mirror_lod {
            if self.smoke_order.len() > 500 {
                (3_usize, 1.24_f32, 1.24_f32)
            } else if self.smoke_order.len() > 220 {
                (2_usize, 1.15_f32, 1.18_f32)
            } else {
                (1_usize, 1.0_f32, 1.0_f32)
            }
        } else {
            (1_usize, 1.0_f32, 1.0_f32)
        };

        let mut drawn = 0;
        for idx in (0..self.smoke_order.len()).step_by(stride) {
            let puff = &effects.smoke[self.smoke_order[idx].0];
            let opacity = (puff.opacity() * alpha_boost).clamp(0.0, 0.96);
            if opacity < 0.005 {
                continue;
            }
            let position = puff.previous.lerp(puff.position, fraction);
            if mirror_lod && (position - eye).dot(forward) <= 0.12 {
                continue;
            }
            let facing = (eye - position).normalize_or_zero();
            let base_right = Vec3::Y.cross(facing).try_normalize().unwrap_or(Vec3::X);
            let base_up = facing.cross(base_right);
            let (sin, cos) = puff.angle.sin_cos();
            let rot_right_unit = (base_right * cos + base_up * sin).normalize_or_zero();
            let rot_up_unit = (base_up * cos - base_right * sin).normalize_or_zero();

            let radius = puff.radius() * radius_boost;
            let right = rot_right_unit * radius;
            let up = rot_up_unit * radius;
            let color = Color {
                a: opacity,
                ..puff.color
            };
            let aux = vec4(
                puff.dissolve(),
                puff.ground_y,
                puff.kind.profile().scatter_g,
                radius,
            );
            self.smoke_quad(
                [
                    position - right + up,
                    position + right + up,
                    position + right - up,
                    position - right - up,
                ],
                color,
                puff.tile,
                aux,
                rot_right_unit,
            );
            drawn += 1;
        }
        self.submit_smoke();
        drawn
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn quad(
        &mut self,
        points: [Vec3; 4],
        colors: [Color; 4],
        texture: usize,
        glow_boost: f32,
        ground_tint: bool,
        spark_core: bool,
        normal: Vec3,
    ) {
        if self.mesh.vertices.len() == QUADS_PER_BATCH * 4 {
            self.submit();
        }
        let base = self.mesh.vertices.len() as u16;
        let uv = self.uv[texture];
        for (i, (x, y)) in [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
            .into_iter()
            .enumerate()
        {
            let mut vertex =
                Vertex::new2(points[i], vec2(uv.x + uv.w * x, uv.y + uv.h * y), colors[i]);
            vertex.aux.x = glow_boost;
            vertex.aux.y = f32::from(ground_tint);
            vertex.aux.z = f32::from(spark_core);
            vertex.normal = normal;
            self.mesh.vertices.push(vertex);
        }
        self.mesh
            .indices
            .extend([base, base + 1, base + 2, base, base + 2, base + 3]);
    }

    pub(super) fn smoke_quad(
        &mut self,
        points: [Vec3; 4],
        color: Color,
        tile: usize,
        aux: Vec4,
        billboard_right: Vec3,
    ) {
        if self.smoke_mesh.vertices.len() == QUADS_PER_BATCH * 4 {
            self.submit_smoke();
        }
        let base = self.smoke_mesh.vertices.len() as u16;
        let uv = smoke_atlas::tile_uv(tile);
        for (i, (x, y)) in [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
            .into_iter()
            .enumerate()
        {
            let mut vertex =
                Vertex::new2(points[i], vec2(uv.x + uv.w * x, uv.y + uv.h * y), color);
            vertex.aux = aux;
            vertex.normal = billboard_right;
            self.smoke_mesh.vertices.push(vertex);
        }
        self.smoke_mesh
            .indices
            .extend([base, base + 1, base + 2, base, base + 2, base + 3]);
    }

    pub(super) fn submit(&mut self) {
        if !self.mesh.indices.is_empty() {
            gl_use_material(&self.material);
            draw_mesh(&self.mesh);
            gl_use_default_material();
            self.mesh.vertices.clear();
            self.mesh.indices.clear();
        }
    }

    pub(super) fn submit_smoke(&mut self) {
        if !self.smoke_mesh.indices.is_empty() {
            gl_use_material(&self.smoke_material);
            draw_mesh(&self.smoke_mesh);
            gl_use_default_material();
            self.smoke_mesh.vertices.clear();
            self.smoke_mesh.indices.clear();
        }
    }

    pub(super) fn submit_marks(&mut self) {
        if !self.marks_mesh.indices.is_empty() {
            gl_use_material(&self.marks_material);
            draw_mesh(&self.marks_mesh);
            gl_use_default_material();
            self.marks_mesh.vertices.clear();
            self.marks_mesh.indices.clear();
        }
    }
}

const MARK_FADE_WINDOW: usize = 250;

pub(super) fn mark_fade_decay(index: usize, total_marks: usize, max_marks: usize) -> f32 {
    let fade_len = total_marks.saturating_sub(max_marks.saturating_sub(MARK_FADE_WINDOW));
    if fade_len == 0 || index >= fade_len {
        1.0
    } else {
        ((index + 1) as f32 / fade_len as f32).clamp(0.0, 1.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mark_fade_decay_keeps_early_stage_marks_solid_and_fades_near_cap() {
        for i in 0..10 {
            assert_eq!(
                mark_fade_decay(i, 10, MAX_MARKS),
                1.0,
                "early mark {i} should be fully opaque"
            );
        }
        assert_eq!(mark_fade_decay(0, MAX_MARKS - MARK_FADE_WINDOW, MAX_MARKS), 1.0);
        assert!(mark_fade_decay(0, MAX_MARKS, MAX_MARKS) < 0.01);
        assert!((mark_fade_decay(MARK_FADE_WINDOW - 1, MAX_MARKS, MAX_MARKS) - 1.0).abs() < 1e-6);
        assert_eq!(mark_fade_decay(MARK_FADE_WINDOW, MAX_MARKS, MAX_MARKS), 1.0);
        assert_eq!(mark_fade_decay(MAX_MARKS - 1, MAX_MARKS, MAX_MARKS), 1.0);
    }
}

