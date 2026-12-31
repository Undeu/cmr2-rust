use std::{
    collections::{BTreeMap, VecDeque},
    io::Cursor,
};

use image_dds::{ddsfile::Dds, image_from_dds};

use crate::Result;
use crate::gfx::*;

use crate::drive::{
    STEP, Stage,
    obstacles::{CarCollider, CarPose, NearbyObstacles, ParticleHit},
    physics::{Car, Impact},
    props::Prop,
    smoke_atlas,
    suspension::GRAVITY,
    terrain::{
        ASPHALT, DEEP_WATER, GRAINY_SNOW, ICE, MUD, PACKED_SNOW, SHALLOW_WATER, SNOW_BANK,
        SNOW_FIELD, SNOW_SCRUB, SurfaceKind, Terrain,
    },
};

const MAX_PARTICLES: usize = 2000;
const MAX_SMOKE: usize = 2600;
const MAX_WAKE_NODES: usize = 64;
const FINLAND_GRAVEL_SIZE_SCALE: f32 = 0.50;
const GPU_FINLAND_GRAVEL_SIZE_SCALE: f32 = 0.90;
// The shared draw buffer allows 12,000 indices in one submission.
const QUADS_PER_BATCH: usize = 2000;
const MAX_MARKS: usize = 4096;
const PADDING: usize = 1;
const CELL: usize = 66;
const COLUMNS: usize = 8;
const FILES: &[&str] = &[
    "d_000",
    "d_001",
    "d_002",
    "d_003",
    "d_004",
    "d_005",
    "d_006",
    "d_007",
    "snow_004",
    "snow_spray",
    "grav_000",
    "grav_001",
    "grav_002",
    "grav_003",
    "grav_004",
    "leaf_000",
    "leaf_001",
    "leaf_002",
    "leaf_003",
    "leaf_004",
    "gr_001",
    "gr_002",
    "gr_003",
    "gr_004",
    "spray2",
    "spray2f",
    "drop",
    "rain",
    "splat",
    "splat2",
    "snow1",
    "snow2",
    "snow3",
    "spark4",
    "paint",
    "glass",
    "skids_mark",
    "skids_1",
];

#[cfg(test)]
const DUST: usize = 0;
#[cfg(test)]
const SNOW_CLOUD: usize = 8;
const SNOW_SPRAY: usize = 9;
const GRAVEL: usize = 10;
const LEAF: usize = 15;
const GRASS: usize = 20;
const SPRAY: usize = 24;
const SPLASH: usize = 25;
const DROP: usize = 26;
const RAIN: usize = 27;
const SPLAT: usize = 28;
const FLAKE: usize = 30;
const SPARK: usize = 33;
#[cfg(test)]
const PAINT: usize = 34;
#[cfg(test)]
const GLASS: usize = 35;
const SKID: usize = 36;
const GRASS_TINT: Color = Color::new(0.43, 0.69, 0.23, 1.0);
const LEAF_TINT: Color = Color::new(0.48, 0.63, 0.27, 1.0);
const MUD_TINT: Color = Color::new(0.60, 0.39, 0.22, 1.0);
const AMBIENT_WIND_XZ: Vec2 = vec2(0.75, 0.22);

#[inline]
pub(in crate::drive) fn smootherstep(edge0: f32, edge1: f32, x: f32) -> f32 {
    let t = ((x - edge0) / (edge1 - edge0)).clamp(0.0, 1.0);
    t * t * t * (t * (t * 6.0 - 15.0) + 10.0)
}


mod emitter;
mod fireworks;
mod height_ring;
mod impacts;
mod renderer;
mod smoke;
mod smoke_sim;
mod wake;
mod weather;
mod wheels;

pub(in crate::drive) use renderer::EffectsRenderer;
pub(in crate::drive) use smoke::SmokeKind;
pub(in crate::drive) use weather::{Preview, Weather};

use emitter::EmitterRing;
use height_ring::TerrainHeightRing;
use smoke::*;
use wake::*;
use weather::*;
#[derive(Clone, Copy, Debug, PartialEq)]
enum Motion {
    Drift,
    Bounce,
    Chip,
    Drop,
    Flake,
    Streak,
    Ground,
    BodySplash,
    Light,
    Spark,
}

struct Particle {
    position: Vec3,
    previous: Vec3,
    velocity: Vec3,
    size: f32,
    growth: f32,
    life: f32,
    age: f32,
    texture: usize,
    color: Color,
    ground_tint: bool,
    motion: Motion,
    spin: f32,
}

impl Particle {
    fn opacity(&self) -> f32 {
        let remaining = (1.0 - self.age / self.life).clamp(0.0, 1.0);
        self.color.a * remaining.sqrt()
    }

    fn rendered_size(&self) -> f32 {
        (self.size + self.growth * self.age).max(0.0)
    }

    fn bounce(&mut self, hit: ParticleHit) {
        let relative = self.velocity - hit.surface_velocity;
        let normal_speed = relative.dot(hit.normal);
        let (friction, restitution, threshold) = if self.motion == Motion::Chip {
            (0.55, 0.30, 1.3)
        } else {
            (0.42, 0.42, 0.65)
        };
        if normal_speed >= -threshold {
            self.age = self.life;
            return;
        }
        let tangent = relative - hit.normal * normal_speed;
        self.velocity =
            hit.surface_velocity + tangent * friction - hit.normal * normal_speed * restitution;
        let shift = hit.surface_velocity.dot(hit.normal) * (1.0 - hit.time) * STEP;
        self.position = hit.point + hit.normal * (self.size + shift.max(0.0));
    }

    fn splat(&mut self, position: Vec3, texture: usize) {
        self.texture = texture;
        self.motion = Motion::Ground;
        self.velocity = Vec3::ZERO;
        self.position = position;
        self.previous = position;
        self.age = 0.0;
        self.life = 0.28;
        self.size = 0.08;
        self.growth = 0.43;
    }
}

pub(in crate::drive) struct ParticleScene<'a> {
    pub previous_car: CarPose,
    pub collider: &'a CarCollider,
    pub scenery: NearbyObstacles<'a>,
    pub props: &'a [Prop],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum MarkStyle {
    Asphalt,
    Gravel,
    Soil,
    Mud,
    Snow,
    Grass,
    Ice,
}

impl MarkStyle {
    pub(super) fn as_f32(self) -> f32 {
        match self {
            Self::Asphalt => 0.0,
            Self::Gravel => 1.0,
            Self::Soil => 2.0,
            Self::Mud => 3.0,
            Self::Snow => 4.0,
            Self::Grass => 5.0,
            Self::Ice => 6.0,
        }
    }
}

#[derive(Clone, Copy)]
struct Mark {
    left: Vec3,
    right: Vec3,
    normal: Vec3,
    v: f32,
    style: MarkStyle,
    color: Color,
    opacity: f32,
    smear: f32,
    wetness_gloss: f32,
    lateral_bias: f32,
}

#[derive(Clone, Copy)]
struct MarkSegment {
    start: Mark,
    end: Mark,
}

#[derive(Default)]
struct WheelEmitter {
    emission: f32,
    smoke_distance: f32,
    chip_emission: f32,
    sidewall_emission: f32,
    gpu_jet_emission: f32,
    gpu_sidewall_emission: f32,
    gpu_water_emission: f32,
    mark: Option<Mark>,
}

#[cfg(test)]
#[derive(Clone, Copy)]
enum WheelProjection {
    Wake(usize),
    Sidewall(Vec3),
}

#[derive(Clone, Copy)]
struct Rocket {
    position: Vec3,
    velocity: Vec3,
    age: f32,
    color: Color,
}

#[derive(Clone, Copy)]
pub(in crate::drive) enum FireworkSound {
    Launch,
    Burst,
    Falling,
}



pub(in crate::drive) struct Effects {
    particles: Vec<Particle>,
    smoke: Vec<SmokePuff>,
    wake_trail: WakeTrail,
    sim_time: f32,
    wheels: [WheelEmitter; 4],
    marks: VecDeque<MarkSegment>,
    weather: Weather,
    gravel_wake: bool,
    france: bool,
    precipitation: f32,
    scrape_cooldown: f32,
    radiator_steam_accum: f32,
    turbo_smoke_accum: f32,
    electrical_smoke_accum: f32,
    exhaust_smoke_accum: f32,
    broken: [bool; 4],
    preview: Option<Preview>,
    preview_time: f32,
    fireworks: bool,
    launch_cooldown: f32,
    rockets: Vec<Rocket>,
    sounds: Vec<FireworkSound>,
    rain_surfaces: Vec<Vec3>,
    exhaust_local: Vec3,
    exhaust_direction: Vec3,
    recent_splash: f32,
    // GPU solid granular particle engine state (Phase 2).
    gpu_ring: EmitterRing,
    pending_gpu_emitters: Vec<GpuSpawnEmitter>,
    pending_gpu_reset: bool,
    height_ring: TerrainHeightRing,
    was_airborne: [bool; 4],
    spark_lights: Vec<(Vec3, f32, f32)>,
    underbody_intensity: f32,
    underbody_wetness: f32,
    underbody_accum: f32,
    underbody_wet_accum: f32,
}

impl Effects {
    pub fn new(
        weather: Weather,
        preview: Option<Preview>,
        finale: bool,
        stage: Option<Stage>,
    ) -> Self {
        let weather = match preview {
            Some(Preview::Rain) => Weather::Rain(0.85),
            Some(Preview::Snow) => Weather::Snow(0.85),
            _ => weather,
        };
        Self {
            particles: Vec::with_capacity(MAX_PARTICLES),
            smoke: Vec::with_capacity(MAX_SMOKE),
            wake_trail: WakeTrail::default(),
            sim_time: 0.0,
            wheels: std::array::from_fn(|_| WheelEmitter::default()),
            marks: VecDeque::with_capacity(MAX_MARKS),
            weather,
            gravel_wake: stage.is_some_and(Stage::uses_gravel_dust_wake),
            france: stage == Some(Stage::FRANCE),
            precipitation: 0.0,
            scrape_cooldown: 0.0,
            radiator_steam_accum: 0.0,
            turbo_smoke_accum: 0.0,
            electrical_smoke_accum: 0.0,
            exhaust_smoke_accum: 0.0,
            broken: [false; 4],
            preview,
            preview_time: 0.0,
            fireworks: finale || preview == Some(Preview::Fireworks),
            launch_cooldown: 0.0,
            rockets: Vec::with_capacity(5),
            sounds: Vec::with_capacity(8),
            rain_surfaces: Vec::new(),
            exhaust_local: vec3(-0.42, -0.22, -1.90),
            exhaust_direction: Vec3::NEG_Z,
            recent_splash: 0.0,
            gpu_ring: EmitterRing::new(ParticleQuality::default().capacity()),
            pending_gpu_emitters: Vec::with_capacity(64),
            pending_gpu_reset: true,
            height_ring: TerrainHeightRing::default(),
            was_airborne: [false; 4],
            spark_lights: Vec::with_capacity(32),
            underbody_intensity: 0.0,
            underbody_wetness: 0.0,
            underbody_accum: 0.0,
            underbody_wet_accum: 0.0,
        }
    }

    #[allow(dead_code)]
    pub fn set_gpu_quality(&mut self, quality: ParticleQuality) {
        self.gpu_ring.set_capacity(quality.capacity());
        self.pending_gpu_emitters.clear();
        self.pending_gpu_reset = true;
    }

    pub fn set_exhaust_pose(&mut self, pos: Vec3, direction: Vec3) {
        self.exhaust_local = pos;
        self.exhaust_direction = direction.try_normalize().unwrap_or(Vec3::NEG_Z);
    }

    pub fn reset(&mut self) {
        self.particles.clear();
        self.smoke.clear();
        self.wake_trail.clear();
        self.sim_time = 0.0;
        self.wheels = std::array::from_fn(|_| WheelEmitter::default());
        self.marks.clear();
        self.precipitation = 0.0;
        self.scrape_cooldown = 0.0;
        self.radiator_steam_accum = 0.0;
        self.turbo_smoke_accum = 0.0;
        self.electrical_smoke_accum = 0.0;
        self.exhaust_smoke_accum = 0.0;
        self.broken.fill(false);
        self.preview_time = 0.0;
        self.launch_cooldown = 0.0;
        self.rockets.clear();
        self.sounds.clear();
        self.recent_splash = 0.0;
        self.gpu_ring.reset();
        self.pending_gpu_emitters.clear();
        self.pending_gpu_reset = true;
        self.height_ring.reset();
        self.was_airborne = [false; 4];
        self.spark_lights.clear();
        self.underbody_intensity = 0.0;
        self.underbody_wetness = 0.0;
        self.underbody_accum = 0.0;
        self.underbody_wet_accum = 0.0;
    }

    pub fn underbody_spray(&self) -> (f32, f32) {
        (self.underbody_intensity, self.underbody_wetness)
    }

    #[cfg(test)]
    pub(super) fn gpu_pending_count(&self) -> usize {
        self.pending_gpu_emitters
            .iter()
            .map(|e| e.pos_count[3].to_bits() as usize)
            .sum()
    }

    #[cfg(test)]
    pub(super) fn gpu_cursor(&self) -> u32 {
        self.gpu_ring.cursor()
    }

    #[allow(clippy::too_many_arguments)]
    pub fn take_gpu_frame(
        &mut self,
        car: &Car,
        terrain: &Terrain,
        obstacles: &crate::drive::obstacles::Obstacles,
        axles: crate::drive::suspension::Axles,
        camera_eye: Vec3,
        camera_target: Vec3,
        camera_up: Vec3,
        fovy: f32,
        aspect: f32,
        is_cockpit: bool,
        dt: f32,
    ) -> GpuParticleFrame {
        let reset = std::mem::take(&mut self.pending_gpu_reset);
        self.gpu_ring
            .set_capacity(crate::gfx::particle_quality().capacity());
        let emitters = if dt > 0.0 {
            std::mem::take(&mut self.pending_gpu_emitters)
        } else {
            Vec::new()
        };
        let height_ring_rects = if dt > 0.0 || reset {
            self.height_ring.update(car.position, terrain)
        } else {
            Vec::new()
        };

        let pose = car.pose();
        let car_fwd = Mat4::from_rotation_translation(pose.rotation, pose.position);
        let car_inv = car_fwd.inverse();
        let mut wheels = [[0.0; 4]; 4];
        for (i, w) in axles.wheels.iter().enumerate() {
            let off = pose.wheels[i].offset;
            wheels[i] = [w.hub.x + off.x, w.hub.y + off.y, w.hub.z + off.z, w.free_radius];
        }

        let (wake_count, wake_nodes) = self.wake_trail.to_gpu_nodes();
        let mut wake_pos_speed = [[0.0; 4]; MAX_GPU_WAKE_NODES];
        let mut wake_fwd_age = [[0.0, 0.0, 1.0, 99.0]; MAX_GPU_WAKE_NODES];
        for i in 0..wake_count as usize {
            wake_pos_speed[i] = wake_nodes[i].pos_speed;
            wake_fwd_age[i] = wake_nodes[i].fwd_age;
        }

        let nearby_obs = obstacles.nearby_particle_primitives(car.position, 18.0, MAX_GPU_OBSTACLES);
        let mut obs_a = [[0.0; 4]; MAX_GPU_OBSTACLES];
        let mut obs_b = [[0.0; 4]; MAX_GPU_OBSTACLES];
        for (i, prim) in nearby_obs.iter().enumerate() {
            obs_a[i] = prim.obs_a;
            obs_b[i] = prim.obs_b;
        }

        let cam_fwd = (camera_target - camera_eye).normalize_or_zero();
        let cam_right = cam_fwd.cross(camera_up).normalize_or_zero();
        let cam_up_n = cam_right.cross(cam_fwd).normalize_or_zero();
        let flags = if !is_cockpit {
            PARTICLE_SIM_FLAG_ALLOW_LENS_SPLASH
        } else {
            0
        };
        let ring_center = self.height_ring.center_xz();
        let uniforms = ParticleSimUniforms {
            dt_time_flags: [
                dt.max(0.0),
                self.sim_time,
                self.weather.wetness(),
                f32::from_bits(flags),
            ],
            counts: [0, emitters.len() as u32, wake_count, nearby_obs.len() as u32],
            height_ring: [ring_center.x, ring_center.y, HEIGHT_RING_SPAN_M, self.height_ring.base_y()],
            wind_gravity: [AMBIENT_WIND_XZ.x, 0.0, AMBIENT_WIND_XZ.y, GRAVITY],
            camera_pos_rad: [camera_eye.x, camera_eye.y, camera_eye.z, 0.35],
            camera_right: [cam_right.x, cam_right.y, cam_right.z, aspect.max(0.5)],
            camera_up: [cam_up_n.x, cam_up_n.y, cam_up_n.z, (fovy * 0.5).tan().max(0.1)],
            camera_fwd: [cam_fwd.x, cam_fwd.y, cam_fwd.z, f32::from(is_cockpit)],
            car_inv_mat: car_inv.to_cols_array_2d(),
            car_fwd_mat: car_fwd.to_cols_array_2d(),
            car_vel_speed: [car.velocity.x, car.velocity.y, car.velocity.z, car.velocity.length()],
            car_box_center: [0.0, 0.62, 0.0, 0.14],
            car_box_half: [0.76, 0.40, 1.85, 1.0],
            wheels,
            wake_pos_speed,
            wake_fwd_age,
            obs_a,
            obs_b,
        };
        GpuParticleFrame {
            reset,
            uniforms,
            emitters,
            height_ring_rects,
        }
    }

    pub fn broken_windows(&self) -> [bool; 4] {
        self.broken
    }

    /// Aggregates active metallic sparks into a single dynamic point light `(pos, radius, color, intensity)`.
    pub fn spark_dynamic_light(&self) -> (Vec3, f32, Vec3, f32) {
        let mut weighted_pos = Vec3::ZERO;
        let mut w_sum = 0.0_f32;
        for &(pos, weight, _ttl) in &self.spark_lights {
            if weight > 0.001 {
                weighted_pos += pos * weight;
                w_sum += weight;
            }
        }
        if w_sum <= 0.01 {
            return (Vec3::ZERO, 2.2, Vec3::ZERO, 0.0);
        }
        let pos = weighted_pos / w_sum + Vec3::Y * 0.10;
        let radius = (2.2 + w_sum.sqrt() * 0.35).clamp(2.2, 3.8);
        let intensity = 0.75 * (1.0 - (-w_sum * 0.18).exp());
        (pos, radius, vec3(1.0, 0.60, 0.16), intensity)
    }

    pub fn set_broken_windows(&mut self, broken: [bool; 4]) {
        self.broken = broken;
    }

    /// Emits bright metallic/gravel sparks when a loose hanging panel scrapes the ground or an obstacle.
    pub fn emit_panel_sparks(
        &mut self,
        world_pos: Vec3,
        world_normal: Vec3,
        car_vel: Vec3,
        intensity: f32,
    ) {
        let count = (6.0 + intensity * 12.0).clamp(6.0, 28.0) as u32;
        let base_vel = car_vel * 0.45 + world_normal * 2.4;
        self.gpu_ring.push_sparks(
            &mut self.pending_gpu_emitters,
            world_pos + world_normal * 0.025,
            base_vel,
            3.2,
            world_normal,
            count,
        );
        self.spark_lights.push((world_pos, (count as f32) * 0.45, 0.32));
        if self.spark_lights.len() > 32 {
            self.spark_lights.remove(0);
        }
    }

    /// Emits grass-blade-matched straw chaff or subtle dust for soft/non-metallic prop impacts.
    /// Never emits metallic sparks.
    #[allow(clippy::too_many_arguments)]
    pub(in crate::drive) fn emit_soft_prop_burst(
        &mut self,
        position: Vec3,
        normal: Vec3,
        velocity: Vec3,
        intensity: f32,
        straw: bool,
        color_srgb: Option<Color>,
        terrain: &Terrain,
    ) {
        let intensity = intensity.clamp(0.1, 2.0);
        let ground_y = terrain
            .ground(position.xz(), position.y)
            .map_or(position.y - 0.3, |g| g.height);
        let n = normal.try_normalize().unwrap_or(Vec3::Y);
        if straw {
            let straw_srgb = color_srgb.unwrap_or(Color::new(0.54, 0.43, 0.21, 1.0));
            let blade_count = (18.0 + intensity * 30.0).round().clamp(18.0, 56.0) as u32;
            self.gpu_ring.push_surface_burst(
                &mut self.pending_gpu_emitters,
                SurfaceKind::Grass,
                0.0,
                position + n * 0.08,
                velocity * 0.30 + n * (1.2 + intensity * 0.7) + Vec3::Y * (1.3 + intensity * 0.6),
                2.4 + intensity * 1.4,
                n,
                0.24,
                straw_srgb,
                blade_count,
                0.016,
                1.0,
            );
            // Very subtle dry haze so crisp straw blades remain clearly visible.
            let haze_color = Color::new(
                straw_srgb.r,
                straw_srgb.g,
                straw_srgb.b,
                (0.05 + 0.03 * intensity).min(0.09),
            );
            let puff_count = if intensity > 0.9 { 2 } else { 1 };
            for _ in 0..puff_count {
                self.spawn_smoke(
                    position + jitter(0.20),
                    velocity * 0.20 + n * rand::gen_range(0.3, 0.8) + Vec3::Y * rand::gen_range(0.35, 0.85) + jitter(0.55),
                    SmokeKind::ImpactDust,
                    haze_color,
                    0.18,
                    0.75 + 0.25 * intensity,
                    rand::gen_range(0.7, 1.2),
                    0.70,
                    ground_y,
                );
            }
            return;
        }
        let dust_rgb = color_srgb
            .or_else(|| terrain.ground_colors.at(position))
            .unwrap_or(Color::new(0.68, 0.61, 0.54, 1.0));
        let smoke_color = Color {
            a: (0.12 + 0.08 * intensity).min(0.24),
            ..dust_rgb
        };
        let puff_count = (1.0 + intensity * 2.0).round().clamp(1.0, 4.0) as usize;
        for _ in 0..puff_count {
            self.spawn_smoke(
                position + jitter(0.28),
                velocity * 0.25 + n * rand::gen_range(0.4, 1.1) + Vec3::Y * rand::gen_range(0.5, 1.3) + jitter(0.85),
                SmokeKind::ImpactDust,
                smoke_color,
                0.22 + 0.08 * intensity,
                1.35 + 0.45 * intensity,
                rand::gen_range(1.1, 2.2),
                0.70,
                ground_y,
            );
        }
    }

    pub fn break_window(&mut self, zone: usize, car: &Car) {
        if zone >= self.broken.len() || self.broken[zone] {
            return;
        }
        self.broken[zone] = true;
        let pose = car.pose();
        let local = match zone {
            0 => vec3(0.68, 1.05, 0.0),
            1 => vec3(-0.68, 1.05, 0.0),
            2 => vec3(0.0, 1.08, 0.72),
            _ => vec3(0.0, 1.08, -0.78),
        };
        let position = pose.position + pose.rotation * local;
        let velocity = vec3(car.velocity.x, 0.0, car.velocity.z) * 0.25 + Vec3::Y * 1.8;
        self.gpu_ring
            .push_glass_shards(&mut self.pending_gpu_emitters, position, velocity, 32);
    }

    pub fn sounds(&mut self) -> impl Iterator<Item = FireworkSound> + '_ {
        self.sounds.drain(..)
    }

    pub fn fires_rockets(&self) -> bool {
        self.fireworks
    }

    pub fn set_rain_surfaces(&mut self, points: Vec<Vec3>) {
        self.rain_surfaces = points;
    }

    pub fn wetness(&self) -> f32 {
        self.weather.wetness()
    }

    pub fn lens_rain_intensity(&self) -> f32 {
        let rain = match self.weather {
            Weather::Rain(amount) => amount.clamp(0.0, 1.0),
            _ => 0.0,
        };
        rain.max(self.recent_splash).clamp(0.0, 1.0)
    }

    pub fn weather(&self) -> Weather {
        self.weather
    }

    #[cfg(not(feature = "demo"))]
    pub fn set_weather(&mut self, weather: Weather) {
        self.weather = weather;
    }

    pub fn particle_counts(&self) -> (usize, usize) {
        (
            self.particles.len() + self.smoke.len(),
            self.particles
                .iter()
                .filter(|p| p.motion == Motion::Chip)
                .count(),
        )
    }

    fn spawn(
        &mut self,
        position: Vec3,
        velocity: Vec3,
        texture: usize,
        motion: Motion,
        color: Color,
        size: f32,
        growth: f32,
        life: f32,
    ) {
        if self.particles.len() < MAX_PARTICLES {
            let size = if self.gravel_wake && (GRAVEL..LEAF).contains(&texture) {
                size * FINLAND_GRAVEL_SIZE_SCALE * rand::gen_range(0.50, 1.50)
            } else {
                size
            };
            self.particles.push(Particle {
                position,
                previous: position,
                velocity,
                size,
                growth,
                life,
                age: 0.0,
                texture,
                color,
                ground_tint: false,
                motion,
                spin: rand::gen_range(-4.0, 4.0),
            });
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn spawn_smoke(
        &mut self,
        position: Vec3,
        velocity: Vec3,
        kind: SmokeKind,
        color: Color,
        r0: f32,
        r_max: f32,
        life: f32,
        turbulence: f32,
        ground_y: f32,
    ) {
        let puff = SmokePuff {
            position,
            previous: position,
            velocity,
            r0,
            r_max: r_max.max(r0),
            life: life.max(0.1),
            age: 0.0,
            tile: rand::gen_range(0, smoke_atlas::TILE_COUNT),
            color,
            kind,
            angle: rand::gen_range(0.0, std::f32::consts::TAU),
            spin: rand::gen_range(-1.35, 1.35),
            turbulence: turbulence.clamp(0.15, 2.0),
            seed: rand::gen_range(0.0, 100.0),
            ground_y,
        };
        if self.smoke.len() < MAX_SMOKE {
            self.smoke.push(puff);
        } else if let Some((evict_idx, _)) = self
            .smoke
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| a.normalized_age().total_cmp(&b.normalized_age()))
        {
            self.smoke[evict_idx] = puff;
        }
    }

    pub fn tick(
        &mut self,
        car: &Car,
        terrain: &Terrain,
        camera: Vec3,
        driving: bool,
        scene: Option<ParticleScene<'_>>,
    ) {
        self.sim_time += STEP;
        self.recent_splash *= (-STEP * 0.65).exp();
        if self.recent_splash < 0.005 {
            self.recent_splash = 0.0;
        }
        for (_, w, ttl) in &mut self.spark_lights {
            *ttl -= STEP;
            *w *= (-STEP * 5.0).exp();
        }
        self.spark_lights.retain(|(_, w, ttl)| *ttl > 0.0 && *w > 0.02);
        self.underbody_accum = 0.0;
        self.underbody_wet_accum = 0.0;
        if driving {
            self.wake_trail.update(car);
        }
        self.tick_smoke(terrain);

        let colliders = scene
            .filter(|_| {
                self.particles
                    .iter()
                    .any(|p| matches!(p.motion, Motion::Chip | Motion::Bounce | Motion::Drop))
            })
            .map(|scene| {
                (
                    scene
                        .collider
                        .particle_motion(scene.previous_car, car.pose()),
                    scene.scenery.particle_motion(scene.props),
                )
            });
        for particle in &mut self.particles {
            particle.age += STEP;
            particle.previous = particle.position;
            match particle.motion {
                Motion::Drift => {
                    particle.velocity *= 1.0 - 1.8 * STEP;
                    particle.velocity += vec3(AMBIENT_WIND_XZ.x, 0.7, AMBIENT_WIND_XZ.y) * STEP;
                }
                Motion::Bounce | Motion::Drop => particle.velocity.y -= 12.0 * STEP,
                Motion::Chip => particle.velocity.y -= GRAVITY * STEP,
                Motion::Flake => {
                    particle.velocity.x += (particle.age * 8.0 + particle.spin).sin() * STEP;
                    particle.velocity.z += (particle.age * 6.0 + particle.spin).cos() * STEP;
                }
                Motion::Light => particle.velocity.y -= 4.5 * STEP,
                Motion::Spark => {
                    particle.velocity.y -= GRAVITY * STEP;
                    particle.velocity *= 1.0 - 1.4 * STEP;
                }
                Motion::Streak | Motion::Ground | Motion::BodySplash => {}
            }
            particle.position += particle.velocity * STEP;
            if matches!(
                particle.motion,
                Motion::Chip | Motion::Bounce | Motion::Drop
            ) {
                let from = particle.previous;
                let to = particle.position;
                let ground = terrain.cast_particle(from, to);
                let mut solid = None;
                if let Some((car, scenery)) = &colliders {
                    solid = scenery.cast(from, to);
                    ParticleHit::keep_first(&mut solid, car.cast(from, to));
                }
                if particle.motion == Motion::Drop {
                    if solid.as_ref().is_some_and(|hit| {
                        ground.as_ref().is_none_or(|floor| hit.time < floor.time)
                    }) {
                        particle.age = particle.life;
                    } else if let Some(hit) = ground {
                        particle.splat(hit.point + hit.normal * 0.026, DROP);
                    }
                    continue;
                }
                ParticleHit::keep_first(&mut solid, ground);
                if let Some(hit) = solid {
                    particle.bounce(hit);
                }
            } else if matches!(particle.motion, Motion::Flake | Motion::Streak)
                && particle.velocity.y < 0.0
                && let Some(ground) = terrain.ground(
                    particle.position.xz(),
                    particle.previous.y.max(particle.position.y),
                )
                && particle.position.y <= ground.height
                && particle.previous.y + 0.05 >= ground.height
            {
                if particle.motion == Motion::Streak {
                    particle.splat(particle.position.with_y(ground.height + 0.026), SPLAT);
                } else {
                    particle.age = particle.life;
                }
            }
        }
        self.particles
            .retain(|particle| particle.age < particle.life);
        self.precipitate(car, terrain, camera);
        if driving {
            self.wheel_effects(car, terrain);
            self.impact_effects(car, terrain);
            self.vehicle_smokes(car, terrain);
        }
        let target_i = self.underbody_accum.clamp(0.0, 1.0);
        let smooth_u = 1.0 - (-STEP * 18.0).exp();
        self.underbody_intensity += (target_i - self.underbody_intensity) * smooth_u;
        if self.underbody_intensity < 0.005 {
            self.underbody_intensity = 0.0;
        }
        if target_i > 0.01 {
            let target_w = (self.underbody_wet_accum / target_i.max(0.01)).clamp(0.0, 1.0);
            self.underbody_wetness += (target_w - self.underbody_wetness) * smooth_u;
        }
        if self.fireworks {
            self.fireworks(car, terrain);
        }
        let previous_time = self.preview_time;
        self.preview_time += STEP;
        if self.preview == Some(Preview::Damage) && previous_time < 1.0 && self.preview_time >= 1.0
        {
            let pose = car.pose();
            let point = pose.position + pose.rotation * vec3(0.68, 1.12, 0.3);
            self.impact(
                car,
                terrain,
                Impact {
                    position: point,
                    strength: 19.0,
                    energy_j: 0.5 * super::damage::REF_MASS_KG * 19.0 * 19.0,
                    pan: -0.8,
                    normal: Vec3::ZERO,
                },
                19.0,
                true,
            );
        }
    }

}

fn blend_rgb(a: Color, b: Color, t: f32) -> Color {
    Color::new(
        a.r + (b.r - a.r) * t,
        a.g + (b.g - a.g) * t,
        a.b + (b.b - a.b) * t,
        a.a,
    )
}

pub(in crate::drive) fn window_zone(point: Vec3) -> usize {
    if point.x.abs() > point.z.abs() * 0.9 {
        usize::from(point.x < 0.0)
    } else {
        2 + usize::from(point.z < 0.0)
    }
}

fn wheel_outlet(terrain: &Terrain, point: Vec3) -> Vec3 {
    terrain.ground(point.xz(), point.y).map_or(point, |floor| {
        point.with_y(point.y.max(floor.height + 0.075))
    })
}

fn sidewall_spray_rate(longitudinal: f32, lateral: f32, tread: f32, load: f32) -> f32 {
    let lateral = lateral.abs();
    let angle = lateral.atan2(longitudinal.abs()).to_degrees();
    let bite = ((angle - 12.0) / 24.0).clamp(0.0, 1.0);
    let bite = bite * bite * (3.0 - 2.0 * bite);
    let spin_excess = (tread.abs() - longitudinal.abs()).max(0.0);
    let spin_reference = (0.30 * lateral).max(1.7);
    ((lateral - 0.8).max(0.0) * load * 6.0).min(85.0) * bite
        / (1.0 + spin_excess / spin_reference).powi(2)
}

fn jitter(radius: f32) -> Vec3 {
    vec3(
        rand::gen_range(-radius, radius),
        rand::gen_range(-radius, radius),
        rand::gen_range(-radius, radius),
    )
}

fn variant(first: usize, count: usize) -> usize {
    first + rand::gen_range(0, count)
}


#[cfg(test)]
mod tests;
