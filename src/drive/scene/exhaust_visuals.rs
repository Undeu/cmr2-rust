#[allow(unused_imports)]
use super::*;
pub(super) struct ExhaustVisuals {
    pub(super) position: Vec3,
    pub(super) direction: Vec3,
    pub(super) glow_size: f32,
    pub(super) flame: [Texture2D; 4],
    pub(super) halo: Texture2D,
    pub(super) additive: Material,
    pub(super) quad: Mesh,
    pub(super) particles: Vec<ExhaustParticle>,
    pub(super) burst: u8,
    pub(super) glow: f32,
}

pub(super) struct ExhaustParticle {
    pub(super) position: Vec3,
    pub(super) step: Vec3,
    pub(super) size: f32,
    pub(super) age: u16,
}

pub(super) fn exhaust_direction_and_size(cin: &[u8]) -> Result<(Vec3, f32)> {
    let lights = usize::from(u16_at(cin, 0)?);
    let count = u32_at(cin, lights)? as usize;
    let points = cin
        .get(lights + 4..)
        .ok_or("Section de feux CIN tronquée")?;
    if count > points.len() / 40 {
        return Err("Points de feux CIN tronqués".into());
    }
    let point = points
        .chunks_exact(40)
        .take(count)
        .find(|point| point[32] == 9)
        .ok_or("Émetteur d’échappement absent du fichier CIN")?;
    let fixed = |offset| -> Result<f32> { Ok(u32_at(point, offset)? as i32 as f32 / 65_536.0) };
    Ok((vec3(-fixed(20)?, fixed(16)?, fixed(12)?), fixed(24)?))
}

impl ExhaustVisuals {
    pub(super) fn load(
        game: &Path,
        entries: &std::collections::BTreeMap<&str, &[u8]>,
        position: Vec3,
        installed: Option<&str>,
    ) -> Result<Self> {
        let (direction, glow_size) = match installed {
            Some(stem) => {
                exhaust_direction_and_size(&decode(&game.join(format!("Game/Cars/{stem}.cin")))?)?
            }
            None => (Vec3::NEG_Z, 0.12),
        };
        let texture = |name: &str| {
            dds_texture(
                entries
                    .get(name)
                    .ok_or_else(|| format!("{name} absent de common.bfl"))?,
            )
        };
        Ok(Self {
            position,
            direction,
            glow_size,
            flame: [
                texture("de_001.dds")?,
                texture("de_002.dds")?,
                texture("de_003.dds")?,
                texture("de_004.dds")?,
            ],
            halo: texture("hazdlite.dds")?,
            additive: Material::scene_additive(),
            quad: Mesh {
                vertices: vec![Vertex::new2(Vec3::ZERO, Vec2::ZERO, WHITE); 4],
                indices: vec![0, 1, 2, 0, 2, 3],
                texture: None,
            },
            particles: Vec::with_capacity(16),
            burst: 0,
            glow: 0.0,
        })
    }

    pub(super) fn tick(&mut self, car: &Car) {
        for particle in &mut self.particles {
            particle.age += 1;
            particle.position += particle.step;
        }
        self.particles.retain(|p| p.age < 4);
        let pose = car.pose();
        let position = pose.position + pose.rotation * (self.position + self.direction * 0.02);
        let rpm = car.powertrain.engine.rpm();
        let jet =
            pose.rotation * self.direction * (0.01 * 9.543 * rpm / crate::drive::engine::REDLINE_RPM);
        let spread = || {
            vec3(
                rand::gen_range(-0.01, 0.01),
                rand::gen_range(-0.01, 0.01),
                rand::gen_range(-0.01, 0.01),
            )
        };
        self.glow = 0.0;
        if self.burst > 0 {
            self.burst -= 1;
            self.glow = rand::gen_range(0.0, 1.0);
            self.particles.push(ExhaustParticle {
                position,
                step: jet + spread(),
                size: rand::gen_range(0.1, 0.2),
                age: 0,
            });
        }
    }

    pub(super) fn draw(
        &mut self,
        pose: crate::drive::obstacles::CarPose,
        eye: Vec3,
        fraction: f32,
        _alpha: &Material,
    ) {
        self.additive
            .set_alpha_mode(Alpha::Emissive as i32 as f32);
        gl_use_material(&self.additive);
        for p in self.particles.iter() {
            let texture = &self.flame[p.age as usize];
            let position = p.position + p.step * fraction;
            draw_exhaust_sprite(&mut self.quad, texture, position, eye, p.size, 254.0 / 255.0);
        }
        if self.glow > 0.0 {
            let position = pose.position + pose.rotation * (self.position + self.direction * 0.012);
            let facing = (eye - position)
                .normalize_or_zero()
                .dot(pose.rotation * self.direction)
                .max(0.0);
            draw_exhaust_sprite(
                &mut self.quad,
                &self.halo,
                position,
                eye,
                self.glow_size,
                self.glow * facing,
            );
        }
        gl_use_default_material();
    }
}

pub(super) fn draw_exhaust_sprite(
    quad: &mut Mesh,
    texture: &Texture2D,
    position: Vec3,
    eye: Vec3,
    size: f32,
    opacity: f32,
) {
    let facing = (eye - position).normalize_or_zero();
    let right = Vec3::Y.cross(facing).normalize_or_zero() * size;
    let up = facing.cross(right);
    let color = Color::new(1.0, 1.0, 1.0, opacity);
    for (vertex, (x, y)) in
        quad.vertices
            .iter_mut()
            .zip([(-1.0, 1.0), (1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)])
    {
        *vertex = Vertex::new2(
            position + right * x + up * y,
            vec2(0.5 + x * 0.5, 0.5 - y * 0.5),
            color,
        );
    }
    quad.texture = Some(texture.clone());
    draw_mesh(quad);
}
