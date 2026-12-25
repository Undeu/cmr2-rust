#[allow(unused_imports)]
use super::*;
use crate::gfx::rand;

const PIPE_OUTLET_OFFSET_M: f32 = 0.025;

pub(super) struct ExhaustVisuals {
    pub(super) position: Vec3,
    pub(super) direction: Vec3,
    pub(super) glow_size: f32,
    pub(super) flame: [Texture2D; 4],
    pub(super) halo: Texture2D,
    pub(super) additive: Material,
    pub(super) quad: Mesh,
    pub(super) particles: Vec<ExhaustParticle>,
    pub(super) pulse_remaining_s: f32,
    pub(super) pulse_total_s: f32,
    pub(super) pulse_emit_timer: f32,
    pub(super) pulse_intensity: f32,
    pub(super) last_car_velocity: Vec3,
    pub(super) glow: f32,
    pub(super) glow_ttl: f32,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct ExhaustParticle {
    pub(super) prev_position: Vec3,
    pub(super) position: Vec3,
    pub(super) velocity: Vec3,
    pub(super) base_size: f32,
    pub(super) intensity: f32,
    pub(super) age_s: f32,
    pub(super) lifetime_s: f32,
    pub(super) roll: f32,
    pub(super) seed: f32,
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

#[inline]
fn flare_overdrive(intensity: f32) -> f32 {
    ((intensity - 0.75) / 0.25).clamp(0.0, 1.0).powf(1.4)
}

#[inline]
fn particle_max_reach(intensity: f32) -> f32 {
    0.22 + 0.58 * intensity + 0.22 * flare_overdrive(intensity)
}

/// Advances flame particles one fixed physics step using rear-bumper wake
/// entrainment, aerodynamic drag, hot-gas buoyancy/turbulence, and mixing
/// quench so flames bend naturally with airflow and never float detached.
pub(super) fn step_flame_particles(
    particles: &mut Vec<ExhaustParticle>,
    outlet: Vec3,
    car_vel: Vec3,
    dt: f32,
) {
    let car_speed = car_vel.length();
    let drag_k = (11.5 + 0.14 * car_speed).min(24.0);
    let drag_factor = (drag_k * dt).min(0.85);

    for p in particles.iter_mut() {
        p.prev_position = p.position;
        let rel = p.position - outlet;
        let dist = rel.length();

        let wake_entrainment = 0.72 * (-dist / 0.85).exp();
        let v_air = car_vel * wake_entrainment;
        p.velocity += (v_air - p.velocity) * drag_factor;

        let turb_phase = p.seed * std::f32::consts::TAU + p.age_s * 55.0;
        let turb_amp = (1.8 + 0.35 * car_speed) * (0.25 + dist).min(1.2);
        p.velocity += Vec3::new(
            turb_phase.sin() * turb_amp,
            2.4 + 0.08 * car_speed + (turb_phase * 1.37).cos() * turb_amp * 0.6,
            (turb_phase * 0.83).cos() * turb_amp,
        ) * dt;

        p.position += p.velocity * dt;

        let max_reach = particle_max_reach(p.intensity);
        let quench = if dist > max_reach * 0.70 {
            1.0 + 3.5 * ((dist - max_reach * 0.70) / max_reach)
        } else {
            1.0
        };
        p.age_s += dt * quench;
    }
    particles.retain(|p| {
        p.age_s < p.lifetime_s && (p.position - outlet).length() < particle_max_reach(p.intensity) * 1.35
    });
}

fn make_flame_particle(
    outlet: Vec3,
    world_dir: Vec3,
    car_vel: Vec3,
    rpm: f32,
    intensity: f32,
    dt: f32,
) -> ExhaustParticle {
    let rpm_norm = (rpm / crate::drive::engine::REDLINE_RPM).clamp(0.25, 1.15);
    let od = flare_overdrive(intensity);
    let jet_speed =
        (7.5 + 12.5 * intensity + 6.0 * od) * (0.65 + 0.40 * rpm_norm) * rand::gen_range(0.70, 1.32);
    let ref_up = if world_dir.y.abs() > 0.9 {
        Vec3::X
    } else {
        Vec3::Y
    };
    let tangent = world_dir.cross(ref_up).normalize_or_zero();
    let bitangent = world_dir.cross(tangent).normalize_or_zero();
    let spread_amp = 0.9 + 1.0 * intensity;
    let spread = tangent * rand::gen_range(-spread_amp, spread_amp)
        + bitangent * rand::gen_range(-spread_amp, spread_amp);
    let velocity = car_vel + world_dir * jet_speed + spread;
    let base_size = (0.042 + 0.105 * intensity + 0.055 * od) * rand::gen_range(0.65, 1.35);
    let lifetime_s = (0.036 + 0.065 * intensity + 0.032 * od) * rand::gen_range(0.70, 1.32);
    ExhaustParticle {
        prev_position: outlet - car_vel * dt,
        position: outlet,
        velocity,
        base_size,
        intensity,
        age_s: 0.0,
        lifetime_s,
        roll: rand::gen_range(0.0, std::f32::consts::TAU),
        seed: rand::gen_range(0.0, 1.0),
    }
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
            particles: Vec::with_capacity(24),
            pulse_remaining_s: 0.0,
            pulse_total_s: 0.0,
            pulse_emit_timer: 0.0,
            pulse_intensity: 0.0,
            last_car_velocity: Vec3::ZERO,
            glow: 0.0,
            glow_ttl: 0.0,
        })
    }

    pub(super) fn reset(&mut self) {
        self.particles.clear();
        self.pulse_remaining_s = 0.0;
        self.pulse_total_s = 0.0;
        self.pulse_emit_timer = 0.0;
        self.pulse_intensity = 0.0;
        self.last_car_velocity = Vec3::ZERO;
        self.glow = 0.0;
        self.glow_ttl = 0.0;
    }

    fn spawn_particle(&mut self, car: &Car, intensity: f32) {
        let pose = car.pose();
        let world_dir = (pose.rotation * self.direction).normalize_or_zero();
        let outlet = pose.position + pose.rotation * (self.position + self.direction * PIPE_OUTLET_OFFSET_M);
        let rpm = car.powertrain.engine.rpm();
        self.particles.push(make_flame_particle(
            outlet,
            world_dir,
            car.velocity,
            rpm,
            intensity,
            STEP,
        ));
        let target_glow = (0.16 + 0.58 * intensity + 0.26 * flare_overdrive(intensity)).min(1.0);
        self.glow = self.glow.max(target_glow);
        self.glow_ttl = 0.035 + 0.045 * intensity;
    }

    pub(super) fn trigger(&mut self, car: &Car, flash: u8) {
        if flash == 0 {
            return;
        }
        let intensity = (f32::from(flash) / 255.0).clamp(0.06, 1.0);
        self.last_car_velocity = car.velocity;
        let od = flare_overdrive(intensity);
        let pulse_duration = (0.018 + 0.048 * intensity + 0.026 * od) * rand::gen_range(0.70, 1.32);
        self.pulse_remaining_s = self.pulse_remaining_s.max(pulse_duration);
        self.pulse_total_s = self.pulse_total_s.max(pulse_duration);
        self.pulse_intensity = self.pulse_intensity.max(intensity);
        self.pulse_emit_timer = rand::gen_range(0.008, 0.014);
        self.spawn_particle(car, intensity);
    }

    pub(super) fn tick(&mut self, car: &Car) {
        let pose = car.pose();
        let outlet = pose.position + pose.rotation * (self.position + self.direction * PIPE_OUTLET_OFFSET_M);
        let car_vel = car.velocity;
        self.last_car_velocity = car_vel;

        step_flame_particles(&mut self.particles, outlet, car_vel, STEP);

        if self.glow_ttl > 0.0 {
            let next_ttl = (self.glow_ttl - STEP).max(0.0);
            self.glow *= next_ttl / self.glow_ttl;
            self.glow_ttl = next_ttl;
        } else {
            self.glow = 0.0;
        }

        if self.pulse_remaining_s > 0.0 {
            self.pulse_remaining_s = (self.pulse_remaining_s - STEP).max(0.0);
            self.pulse_emit_timer -= STEP;
            if self.pulse_emit_timer <= 0.0 && self.pulse_remaining_s > 0.0 {
                self.pulse_emit_timer = rand::gen_range(0.008, 0.014);
                let pulse_frac = (self.pulse_remaining_s / self.pulse_total_s.max(0.001)).clamp(0.0, 1.0);
                let puff_intensity = (self.pulse_intensity * (0.35 + 0.65 * pulse_frac)).clamp(0.06, 1.0);
                self.spawn_particle(car, puff_intensity);
            }
            if self.pulse_remaining_s <= 0.0 {
                self.pulse_intensity = 0.0;
                self.pulse_total_s = 0.0;
            }
        }
    }

    pub(super) fn dynamic_light(&self, pose: crate::drive::obstacles::CarPose) -> (Vec3, f32, Vec3, f32) {
        let outlet = pose.position + pose.rotation * (self.position + self.direction * 0.24);
        compute_exhaust_flame_light(outlet, &self.particles, self.glow)
    }

    pub(super) fn draw(
        &mut self,
        pose: crate::drive::obstacles::CarPose,
        eye: Vec3,
        fraction: f32,
        _alpha: &Material,
    ) {
        let world_dir = (pose.rotation * self.direction).normalize_or_zero();
        let outlet = pose.position + pose.rotation * (self.position + self.direction * PIPE_OUTLET_OFFSET_M);
        self.additive
            .set_alpha_mode(Alpha::Emissive);
        gl_use_material(&self.additive);
        for p in self.particles.iter() {
            let age_frac = (p.age_s / p.lifetime_s.max(1e-4)).clamp(0.0, 1.0);
            let frame = ((age_frac * 4.0) as usize).min(3);
            let position = p.prev_position.lerp(p.position, fraction);
            let max_reach = particle_max_reach(p.intensity);
            let dist_fade = (1.0 - ((position - outlet).length() / (max_reach * 1.30)).powf(2.0))
                .clamp(0.0, 1.0);
            let od = flare_overdrive(p.intensity);
            let fade_in = (age_frac / 0.12).min(1.0);
            let fade_out = (1.0 - age_frac).powf(1.5);
            let alpha =
                (fade_in * fade_out * dist_fade * (0.30 + 0.46 * p.intensity + 0.22 * od))
                    .clamp(0.0, 0.98);
            if alpha <= 0.01 {
                continue;
            }
            let size_env = if age_frac < 0.28 {
                0.65 + 0.35 * (age_frac / 0.28)
            } else {
                1.0 - 0.62 * ((age_frac - 0.28) / 0.72)
            };
            let width = p.base_size * size_env;
            let rel_vel = p.velocity - self.last_car_velocity;
            let rel_speed = rel_vel.length();
            let stretch = 1.0
                + (rel_speed / 15.0).clamp(0.0, 1.45) * (0.35 + 0.65 * (1.0 - age_frac));
            let boost = (0.95 + 3.1 * p.intensity + 2.4 * od) * (1.10 - 0.65 * age_frac);
            let tint = Color::new(
                1.0,
                (0.96 - 0.52 * age_frac + 0.10 * p.intensity).clamp(0.35, 1.0),
                (0.78 - 0.68 * age_frac + 0.14 * p.intensity).clamp(0.10, 0.95),
                alpha,
            );
            self.additive.set_emissive_boost(boost);
            draw_oriented_exhaust_sprite(
                &mut self.quad,
                &self.flame[frame],
                position,
                eye,
                rel_vel,
                width,
                stretch,
                p.roll,
                tint,
            );
        }
        if self.glow > 0.08 {
            let glow_od = flare_overdrive(self.glow);
            let core_pos = outlet + world_dir * (0.03 + 0.04 * self.glow);
            let core_size = 0.034 + 0.046 * self.glow + 0.020 * glow_od;
            let core_tint = Color::new(
                1.0,
                (0.88 + 0.10 * self.glow).clamp(0.0, 1.0),
                (0.62 + 0.28 * self.glow).clamp(0.0, 1.0),
                (0.36 + 0.42 * self.glow + 0.20 * glow_od).clamp(0.0, 0.96),
            );
            self.additive.set_emissive_boost(1.4 + 2.2 * self.glow + 2.0 * glow_od);
            draw_oriented_exhaust_sprite(
                &mut self.quad,
                &self.flame[0],
                core_pos,
                eye,
                world_dir,
                core_size,
                1.35 + 0.55 * self.glow,
                0.0,
                core_tint,
            );
        }
        if self.glow > 0.0 {
            let position = pose.position + pose.rotation * (self.position + self.direction * 0.012);
            let facing = (eye - position)
                .normalize_or_zero()
                .dot(world_dir)
                .max(0.0);
            self.additive.set_emissive_boost(1.1 + 1.9 * self.glow);
            draw_exhaust_sprite(
                &mut self.quad,
                &self.halo,
                position,
                eye,
                self.glow_size,
                self.glow * facing,
            );
        }
        self.additive.set_emissive_boost(1.0);
        gl_use_default_material();
    }
}

pub(super) fn compute_exhaust_flame_light(
    outlet: Vec3,
    particles: &[ExhaustParticle],
    glow: f32,
) -> (Vec3, f32, Vec3, f32) {
    if particles.is_empty() && glow <= 0.001 {
        return (Vec3::ZERO, 6.0, Vec3::ZERO, 0.0);
    }
    let mut energy = glow.clamp(0.0, 1.0) * 0.85;
    let mut weighted_pos = outlet * energy;
    let mut w_sum = energy;
    for p in particles {
        let life_left = (1.0 - p.age_s / p.lifetime_s.max(1e-4)).clamp(0.0, 1.0);
        let w = (p.intensity + 0.45 * flare_overdrive(p.intensity)) * life_left * 0.65;
        energy += w;
        weighted_pos += p.position * w;
        w_sum += w;
    }
    let pos = if w_sum > 1e-4 {
        weighted_pos / w_sum
    } else {
        outlet
    };
    let intensity = (energy * 0.90).clamp(0.0, 2.7);
    (pos, 6.5, vec3(1.0, 0.38, 0.08), intensity)
}

pub(super) fn draw_oriented_exhaust_sprite(
    quad: &mut Mesh,
    texture: &Texture2D,
    position: Vec3,
    eye: Vec3,
    dir: Vec3,
    width: f32,
    stretch: f32,
    roll: f32,
    color: Color,
) {
    let facing = (eye - position).normalize_or_zero();
    let base_up_ref = if facing.y.abs() > 0.92 {
        Vec3::X
    } else {
        Vec3::Y
    };
    let base_right = base_up_ref.cross(facing).normalize_or_zero();
    let base_up = facing.cross(base_right).normalize_or_zero();

    let (sr, cr) = roll.sin_cos();
    let roll_right = base_right * cr + base_up * sr;
    let roll_up = base_up * cr - base_right * sr;

    let proj = dir - facing * dir.dot(facing);
    let proj_len = proj.length();
    let dir_len = dir.length();
    let align = if dir_len > 1e-4 {
        (proj_len / dir_len).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let (right_dir, up_dir, effective_stretch) = if proj_len > 1e-4 && align > 0.15 {
        let blend = ((align - 0.15) / 0.35).clamp(0.0, 1.0);
        let flow_up = proj / proj_len;
        let flow_right = flow_up.cross(facing).normalize_or_zero();
        let blended_up = roll_up.lerp(flow_up, blend).normalize_or_zero();
        let blended_right = blended_up.cross(facing).normalize_or_zero();
        let r = if blended_right.length_squared() > 1e-5 {
            blended_right
        } else {
            flow_right
        };
        let u = if blended_up.length_squared() > 1e-5 {
            blended_up
        } else {
            flow_up
        };
        (r, u, 1.0 + (stretch - 1.0) * blend)
    } else {
        (roll_right, roll_up, 1.0)
    };

    let right = right_dir * width;
    let up = up_dir * (width * effective_stretch);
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn high_speed_particles_stay_rooted_within_reach_of_moving_outlet() {
        let car_vel = vec3(0.0, 0.0, 35.0);
        let mut outlet = Vec3::ZERO;
        let world_dir = Vec3::NEG_Z;
        let intensity = 0.85;
        let max_allowed = particle_max_reach(intensity) * 1.35;

        let mut particles = vec![make_flame_particle(
            outlet,
            world_dir,
            car_vel,
            6_500.0,
            intensity,
            STEP,
        )];
        let mut peak_dist = 0.0_f32;
        for _ in 0..30 {
            outlet += car_vel * STEP;
            step_flame_particles(&mut particles, outlet, car_vel, STEP);
            for p in &particles {
                let d = (p.position - outlet).length();
                peak_dist = peak_dist.max(d);
                assert!(
                    d <= max_allowed,
                    "particle detached at high speed: dist={d:.3}m > max={max_allowed:.3}m"
                );
            }
        }
        assert!(peak_dist > 0.05, "flame should extend behind the pipe");
    }

    #[test]
    fn lateral_drift_bends_flame_into_relative_airflow() {
        // Car faces +Z (exhaust points -Z), sliding hard toward +X -> relative wind blows toward -X.
        let car_vel = vec3(16.0, 0.0, 12.0);
        let mut outlet = Vec3::ZERO;
        let mut p = ExhaustParticle {
            prev_position: outlet,
            position: outlet,
            velocity: car_vel + Vec3::NEG_Z * 12.0,
            base_size: 0.14,
            intensity: 0.80,
            age_s: 0.0,
            lifetime_s: 0.25,
            roll: 0.0,
            seed: 0.0,
        };
        let mut particles = vec![p];
        for _ in 0..6 {
            outlet += car_vel * STEP;
            step_flame_particles(&mut particles, outlet, car_vel, STEP);
        }
        p = particles[0];
        let rel = p.position - outlet;
        assert!(
            rel.x < -0.02,
            "expected flame to bend sideways into relative airflow (-X), got rel={rel:?}"
        );
    }

    #[test]
    fn higher_intensity_gives_longer_lifetime_reach_and_brighter_light() {
        let outlet = vec3(0.0, 0.3, -2.0);
        let low = make_flame_particle(outlet, Vec3::NEG_Z, Vec3::ZERO, 5_500.0, 0.20, STEP);
        let high = make_flame_particle(outlet, Vec3::NEG_Z, Vec3::ZERO, 5_500.0, 0.95, STEP);
        assert!(high.lifetime_s > low.lifetime_s);
        assert!(particle_max_reach(high.intensity) > particle_max_reach(low.intensity));

        let low_light = compute_exhaust_flame_light(outlet, &[low], 0.20).3;
        let high_light = compute_exhaust_flame_light(outlet, &[high], 0.95).3;
        assert!(
            high_light > low_light * 2.5,
            "expected high_light ({high_light:.3}) >> low_light ({low_light:.3})"
        );
    }
}
