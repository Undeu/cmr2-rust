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
        SNOW_FIELD, SNOW_SCRUB, Terrain,
    },
};

const MAX_PARTICLES: usize = 6000;
const MAX_SMOKE: usize = 2600;
const MAX_WAKE_NODES: usize = 64;
const FINLAND_GRAVEL_SIZE_SCALE: f32 = 0.35;
// The shared draw buffer allows 12,000 indices in one submission.
const QUADS_PER_BATCH: usize = 2000;
const MAX_MARKS: usize = 768;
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

const DUST: usize = 0;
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
const PAINT: usize = 34;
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


mod renderer;
mod smoke;
mod wake;
mod weather;

pub(in crate::drive) use renderer::EffectsRenderer;
pub(in crate::drive) use smoke::SmokeKind;
pub(in crate::drive) use weather::{Preview, Weather};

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
        self.size + self.growth * self.age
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

#[derive(Clone, Copy)]
struct Mark {
    left: Vec3,
    right: Vec3,
    surface: u16,
    opacity: f32,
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
    mark: Option<Mark>,
}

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
            france: stage == Some(Stage::France),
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
        }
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
    }

    pub fn broken_windows(&self) -> [bool; 4] {
        self.broken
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
        let count = (2.0 + intensity * 4.0).clamp(2.0, 8.0) as usize;
        let base_vel = car_vel * 0.45 + world_normal * rand::gen_range(1.2, 3.2);
        for _ in 0..count {
            let velocity = base_vel + jitter(2.4);
            let color = if rand::gen_range(0.0, 1.0) < 0.55 {
                GOLD
            } else {
                Color::new(1.0, 0.85, 0.45, 1.0)
            };
            self.spawn(
                world_pos + world_normal * 0.02 + jitter(0.04),
                velocity,
                SPARK,
                Motion::Light,
                color,
                rand::gen_range(0.08, 0.18),
                -0.18,
                rand::gen_range(0.18, 0.42),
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
        let velocity = vec3(car.velocity.x, 0.0, car.velocity.y) * 0.25;
        for _ in 0..18 {
            self.spawn(
                position,
                velocity + Vec3::Y * 1.8 + jitter(4.8),
                GLASS,
                Motion::Bounce,
                Color::new(0.80, 0.92, 1.0, 0.95),
                rand::gen_range(0.026, 0.088),
                0.0,
                1.35,
            );
        }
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

    fn tick_smoke(&mut self, terrain: &Terrain) {
        let time = self.sim_time;
        for puff in &mut self.smoke {
            puff.age += STEP;
            puff.previous = puff.position;
            let profile = puff.kind.profile();
            let t = puff.normalized_age();

            // 1. Aerodynamic car wake coupling (v² slipstream suction + twin trailing vortices).
            if profile.wake_coupling > 0.0 {
                let (wake_accel, boost, lat_sign) =
                    self.wake_trail.sample_force(puff.position, puff.ground_y);
                if boost > 0.0 {
                    puff.velocity += wake_accel * (profile.wake_coupling * STEP);
                    puff.turbulence = puff.turbulence.max(boost * profile.wake_coupling);
                    // Bias spin direction by side of the wake so twin vortices visibly curl.
                    if lat_sign != 0.0 {
                        let target_spin = lat_sign * (1.2 + boost * 1.4);
                        puff.spin += (target_spin - puff.spin) * (2.5 * STEP);
                    }
                }
            }

            // 2. Quasi-horizontal curl turbulence decaying with wake energy.
            let curl = curl_turbulence(puff.position, time, puff.seed);
            let turb_accel = 0.15 + puff.turbulence * 1.15;
            puff.velocity += curl * (turb_accel * STEP);
            puff.turbulence *= (1.0 - 0.55 * STEP).max(0.0);

            // 3. Horizontal aerodynamic drag toward gentle ambient wind + vertical buoyancy/settling.
            let target_vx = AMBIENT_WIND_XZ.x;
            let target_vz = AMBIENT_WIND_XZ.y;
            let mut target_vy = if profile.thermal_decay {
                profile.terminal_vy * (1.0 - t * 0.78)
            } else {
                profile.terminal_vy
            };
            // Keep road-surface dust/snow/mist hugging the road instead of ballooning into trees.
            if matches!(
                puff.kind,
                SmokeKind::GravelDust
                    | SmokeKind::SnowPlume
                    | SmokeKind::MudMist
                    | SmokeKind::WaterMist
                    | SmokeKind::ImpactDust
            ) {
                let excess_h = (puff.position.y - puff.ground_y - 1.45).max(0.0);
                target_vy -= 0.55 * excess_h;
            }
            let h_damp = (profile.drag * STEP).min(0.6);
            let v_damp = (profile.v_drag * STEP).min(0.6);
            puff.velocity.x += (target_vx - puff.velocity.x) * h_damp;
            puff.velocity.z += (target_vz - puff.velocity.z) * h_damp;
            puff.velocity.y += (target_vy - puff.velocity.y) * v_damp;

            puff.position += puff.velocity * STEP;
            puff.angle += puff.spin * STEP * (0.35 + 0.65 * puff.turbulence.min(1.5));

            // 4. Ground interaction & ground-effect roll-out.
            if let Some(ground) = terrain.ground(puff.position.xz(), puff.previous.y + 0.5) {
                puff.ground_y = ground.height;
                let rad = puff.radius();
                let clearance = rad * 0.36;
                let min_y = ground.height + clearance.min(0.32);
                if puff.position.y < min_y {
                    let push = (min_y - puff.position.y).min(0.45);
                    puff.position.y = min_y;
                    if puff.velocity.y < 0.0 {
                        // Deflect downward momentum into outward horizontal roll-out along terrain.
                        let down = -puff.velocity.y;
                        let spread_dir = vec2(curl.x, curl.z).normalize_or_zero();
                        let rollout = down * profile.ground_rollout;
                        puff.velocity.x += spread_dir.x * rollout;
                        puff.velocity.z += spread_dir.y * rollout;
                        puff.velocity.y = (puff.velocity.y * -0.15 + push * 0.4).max(0.0);
                    }
                }
            }
        }
        self.smoke.retain(|puff| puff.age < puff.life);
    }

    fn vehicle_smokes(&mut self, car: &Car, terrain: &Terrain) {
        let pose = car.pose();
        let car_vel = car.velocity;
        let car_speed = car.horizontal_speed();
        let base_ground_y = terrain
            .ground(pose.position.xz(), pose.position.y)
            .map_or(pose.position.y - 0.5, |g| g.height);

        // 1. Radiator steam: continuous ribbon of hot buoyant white vapor rising from hood/grille seam.
        let rad = car.damage.radiator_steam_intensity;
        if rad > 0.0 {
            let min_rate = 24.0 + 18.0 * rad;
            let dist_rate = car_speed / 0.15;
            self.radiator_steam_accum += min_rate.max(dist_rate) * STEP;
            let count = (self.radiator_steam_accum as usize).min(3);
            self.radiator_steam_accum = (self.radiator_steam_accum - count as f32).min(1.0);
            for k in 0..count {
                let sub_frac = if count > 1 {
                    k as f32 / count as f32
                } else {
                    0.0
                };
                let grille = pose.position - car_vel * (STEP * sub_frac)
                    + pose.rotation
                        * vec3(
                            rand::gen_range(-0.28, 0.28),
                            0.26,
                            rand::gen_range(1.30, 1.60),
                        );
                let airflow_carry = (0.50 - (car_speed / 50.0).min(0.28)).max(0.18);
                let vel = car_vel * airflow_carry
                    + Vec3::Y * (1.55 + rad * 0.90)
                    + vec3(
                        rand::gen_range(-0.22, 0.22),
                        rand::gen_range(-0.10, 0.18),
                        rand::gen_range(-0.22, 0.22),
                    );
                let alpha = (0.14 + 0.15 * rad).min(0.28);
                let life = (0.52 + 0.38 * rad) / (1.0 + car_speed * 0.016);
                self.spawn_smoke(
                    grille,
                    vel,
                    SmokeKind::RadiatorSteam,
                    Color::new(0.95, 0.97, 0.99, alpha),
                    0.09 + 0.04 * rad,
                    0.58 + 0.30 * rad,
                    life,
                    0.35 + car_speed * 0.025,
                    base_ground_y,
                );
            }
        } else {
            self.radiator_steam_accum = 0.0;
        }

        // 2. Turbo oil smoke: continuous heavy bluish-grey plume from real 3D tailpipe,
        //    hanging low and captured strongly by the rear tailgate wake.
        let turbo_smoke = car.damage.exhaust_smoke_intensity;
        if turbo_smoke > 0.0 {
            let load_factor = 0.55 + 0.45 * car.powertrain.engine.combustion.clamp(0.0, 1.0);
            let min_rate = (20.0 + 16.0 * turbo_smoke) * load_factor;
            let dist_rate = car_speed / 0.18;
            self.turbo_smoke_accum += min_rate.max(dist_rate) * STEP;
            let count = (self.turbo_smoke_accum as usize).min(3);
            self.turbo_smoke_accum = (self.turbo_smoke_accum - count as f32).min(1.0);
            let world_dir = pose.rotation * self.exhaust_direction;
            for k in 0..count {
                let sub_frac = if count > 1 {
                    k as f32 / count as f32
                } else {
                    0.0
                };
                let tip = pose.position - car_vel * (STEP * sub_frac)
                    + pose.rotation * self.exhaust_local;
                let jet = world_dir * (1.8 + 2.4 * load_factor);
                let shade = 0.54 - 0.20 * turbo_smoke;
                let alpha = ((0.18 + 0.16 * turbo_smoke) * load_factor).min(0.34);
                self.spawn_smoke(
                    tip,
                    car_vel * 0.48
                        + jet
                        + vec3(
                            rand::gen_range(-0.18, 0.18),
                            rand::gen_range(-0.08, 0.08),
                            rand::gen_range(-0.18, 0.18),
                        ),
                    SmokeKind::TurboOilSmoke,
                    Color::new(shade * 0.86, shade * 0.95, (shade * 1.16).min(1.0), alpha),
                    0.12 + 0.06 * turbo_smoke,
                    1.05 + 0.52 * turbo_smoke,
                    2.4 + 1.5 * turbo_smoke,
                    0.40 + car_speed * 0.03,
                    base_ground_y,
                );
            }
        } else {
            self.turbo_smoke_accum = 0.0;
        }

        // 3. Electrical smoke: thin, dark acrid charcoal-grey ribbon from the firewall/cowl seam.
        let elec_smoke = car.damage.electrical_smoke_intensity;
        if elec_smoke > 0.0 {
            let min_rate = 22.0 + 16.0 * elec_smoke;
            let dist_rate = car_speed / 0.13;
            self.electrical_smoke_accum += min_rate.max(dist_rate) * STEP;
            let count = (self.electrical_smoke_accum as usize).min(3);
            self.electrical_smoke_accum = (self.electrical_smoke_accum - count as f32).min(1.0);
            for k in 0..count {
                let sub_frac = if count > 1 {
                    k as f32 / count as f32
                } else {
                    0.0
                };
                let cowl = pose.position - car_vel * (STEP * sub_frac)
                    + pose.rotation
                        * vec3(
                            rand::gen_range(-0.24, 0.24),
                            0.34,
                            rand::gen_range(0.62, 0.92),
                        );
                let shade = 0.20 - 0.09 * elec_smoke;
                let alpha = (0.18 + 0.16 * elec_smoke).min(0.34);
                let airflow_carry = (0.56 - (car_speed / 55.0).min(0.28)).max(0.22);
                self.spawn_smoke(
                    cowl,
                    car_vel * airflow_carry
                        + Vec3::Y * (0.95 + elec_smoke * 0.55)
                        + vec3(
                            rand::gen_range(-0.18, 0.18),
                            rand::gen_range(-0.08, 0.12),
                            rand::gen_range(-0.18, 0.18),
                        ),
                    SmokeKind::ElectricalSmoke,
                    Color::new(shade, shade * 0.99, shade * 1.04, alpha),
                    0.08 + 0.04 * elec_smoke,
                    0.45 + 0.25 * elec_smoke,
                    0.85 + 0.55 * elec_smoke,
                    0.45 + car_speed * 0.025,
                    base_ground_y,
                );
            }
        } else {
            self.electrical_smoke_accum = 0.0;
        }

        // 4. Normal exhaust smoke (unified from ExhaustVisuals): subtle continuous ribbon
        //    at idle or full-boost turbo load, ejected along real .cin exhaust direction.
        let engine = &car.powertrain.engine;
        let rpm = engine.rpm();
        let dense =
            engine.spec.turbo && engine.combustion > 0.70 && rpm > engine.spec.redline_rpm * 0.57;
        let idle_puff = rpm > 650.0 && car_speed < 2.2;
        if dense || idle_puff {
            let min_rate: f32 = if dense { 24.0 } else { 12.0 };
            let dist_rate = if dense { car_speed / 0.18 } else { 0.0 };
            self.exhaust_smoke_accum += min_rate.max(dist_rate) * STEP;
            let count = (self.exhaust_smoke_accum as usize).min(3);
            self.exhaust_smoke_accum = (self.exhaust_smoke_accum - count as f32).min(1.0);
            let world_dir = pose.rotation * self.exhaust_direction;
            for k in 0..count {
                let sub_frac = if count > 1 {
                    k as f32 / count as f32
                } else {
                    0.0
                };
                let tip = pose.position - car_vel * (STEP * sub_frac)
                    + pose.rotation * self.exhaust_local;
                let jet_speed = 2.4 * (rpm / super::engine::REDLINE_RPM).clamp(0.15, 1.2);
                let (color, r0, r_max, life) = if dense {
                    (Color::new(0.46, 0.48, 0.52, 0.11), 0.065, 0.44, 0.85)
                } else {
                    (Color::new(0.76, 0.78, 0.82, 0.06), 0.045, 0.30, 0.55)
                };
                self.spawn_smoke(
                    tip + world_dir * 0.04,
                    car_vel * 0.35 + world_dir * jet_speed + jitter(0.14),
                    SmokeKind::ExhaustSmoke,
                    color,
                    r0,
                    r_max,
                    life,
                    0.30 + car_speed * 0.02,
                    base_ground_y,
                );
            }
        } else {
            self.exhaust_smoke_accum = 0.0;
        }
    }

    fn wheel_effects(&mut self, car: &Car, terrain: &Terrain) {
        let car_speed = car.velocity.length();
        for i in 0..4 {
            let contact = car.suspension_contacts[i];
            let Some(ground) = contact.ground.filter(|_| contact.tire_load > 30.0) else {
                self.wheels[i] = WheelEmitter::default();
                continue;
            };
            let slip = car.tire_contacts[i].slip_speed.abs();
            let id = match self.preview {
                Some(Preview::Water) if i < 2 => [SHALLOW_WATER, DEEP_WATER][i],
                Some(Preview::Mud) => MUD,
                Some(Preview::Terrain) => [13, 26, 21, SNOW_BANK][i],
                _ => ground.surface,
            };
            let normal = ground.normal;
            let position = contact.patch_position + normal * 0.045;
            let travel = contact.patch_velocity.reject_from_normalized(normal);
            let speed = travel.length();
            let forward = travel.try_normalize().unwrap_or(contact.patch_forward);
            let load = (contact.tire_load / 2400.0).clamp(0.0, 1.4);
            let wetness = self.weather.wetness();
            let dry_material = if self.france && matches!(id, 29 | 33 | 34) {
                Surface::Soil
            } else {
                surface(id)
            };
            let material = if wetness >= 0.54 && dry_material == Surface::Soil {
                Surface::Mud
            } else {
                dry_material
            };
            let mut intensity = ((speed * 0.43 + slip * 1.65 - 0.65) * load).clamp(0.0, 55.0);
            if let Surface::Water(depth) = material {
                intensity = ((speed * (1.15 + depth * 6.0) - 0.8) * load).clamp(0.0, 62.0);
            }
            if material == Surface::Hard {
                intensity = if wetness > 0.0 && id != ICE {
                    (speed * wetness * load * 1.65 - 2.0).clamp(0.0, 55.0)
                } else if id == ASPHALT {
                    // Friction-power driven tire smoke (smooth onset above ~1.8 m/s slip).
                    ((slip - 1.8) * load * 2.1).clamp(0.0, 32.0)
                } else {
                    0.0
                };
            }
            let tread_speed = contact.tire.tread_speed;
            let wheel_side = normal.cross(contact.patch_forward);
            let longitudinal_speed = travel.dot(contact.patch_forward);
            let lateral_speed = travel.dot(wheel_side);
            let longitudinal_slip = (tread_speed - longitudinal_speed).abs();
            let sidewall_rate =
                sidewall_spray_rate(longitudinal_speed, lateral_speed, tread_speed, load);
            let chip_rate = if !matches!(material, Surface::Hard | Surface::Water(_)) || id == ICE {
                let bite = (0.7 * longitudinal_slip + 0.13 * tread_speed.abs() - 0.8).max(0.0);
                let yield_scale = match id {
                    ICE => 0.45,
                    PACKED_SNOW => 0.80,
                    SNOW_BANK | SNOW_FIELD | SNOW_SCRUB => 1.20,
                    _ => 1.0,
                };
                2.0 * (bite * load * yield_scale * 8.0).min(115.0)
            } else {
                0.0
            };

            // v² + slip plume energy: strictly zero below ~20 km/h without wheelspin.
            let plume_energy = match material {
                Surface::Water(depth) => {
                    let v_plume = ((speed - 4.0).max(0.0) / 18.0).clamp(0.0, 1.5);
                    (v_plume * v_plume * (0.65 + depth * 3.0) * load.clamp(0.3, 1.25))
                        .clamp(0.0, 1.6)
                }
                Surface::Hard if wetness > 0.0 && id != ICE => {
                    let v_plume = ((speed - 4.0).max(0.0) / 18.0).clamp(0.0, 1.5);
                    (v_plume * v_plume * wetness * load.clamp(0.3, 1.25)).clamp(0.0, 1.6)
                }
                Surface::Hard if id == ASPHALT => {
                    (((slip - 2.0).max(0.0) / 8.0) * load.clamp(0.3, 1.3)).clamp(0.0, 1.5)
                }
                Surface::Hard => 0.0,
                Surface::Grass if wetness > 0.0 => 0.0,
                Surface::Gravel | Surface::Soil | Surface::Snow | Surface::Mud | Surface::Grass => {
                    let v_plume = ((speed - 5.5).max(0.0) / 17.5).clamp(0.0, 1.6);
                    let v2 = v_plume * v_plume;
                    let slip_plume = ((slip - 2.2).max(0.0) / 8.5).clamp(0.0, 1.3);
                    ((v2 + slip_plume * 0.65) * load.clamp(0.3, 1.25)).clamp(0.0, 1.6)
                }
            };
            let long_wake = self.gravel_wake || (self.france && matches!(id, 29 | 33 | 34));
            let spacing_m = if long_wake && matches!(material, Surface::Gravel | Surface::Soil) {
                0.28 + 0.12 * (speed / 30.0).clamp(0.0, 1.0)
            } else {
                0.22 + 0.10 * (speed / 30.0).clamp(0.0, 1.0)
            };

            let emitter = &mut self.wheels[i];
            emitter.emission += 2.0 * intensity * STEP;
            let count = emitter.emission as usize;
            emitter.emission -= count as f32;
            let smoke_count = if plume_energy < 0.015 {
                emitter.smoke_distance = 0.0;
                0
            } else {
                emitter.smoke_distance += (speed + slip * 0.35) * STEP;
                let c = ((emitter.smoke_distance / spacing_m) as usize).min(2);
                emitter.smoke_distance = (emitter.smoke_distance - c as f32 * spacing_m).min(spacing_m);
                c
            };
            emitter.chip_emission += 2.0 * chip_rate * STEP;
            let chip_count = emitter.chip_emission as usize;
            emitter.chip_emission -= chip_count as f32;
            emitter.sidewall_emission += 2.0 * sidewall_rate * STEP;
            let sidewall_count = emitter.sidewall_emission as usize;
            emitter.sidewall_emission -= sidewall_count as f32;

            let marking = speed > 1.0
                && slip > 3.0
                && slip / speed.max(2.0) > 0.18
                && !matches!(material, Surface::Water(_));
            if marking {
                let half_width = if contact.footprint.width_m > 0.0 {
                    0.5 * contact.footprint.width_m.clamp(0.08, 0.45)
                } else {
                    0.10
                };
                let side = normal.cross(forward) * half_width;
                let edge = |point: Vec3| {
                    terrain
                        .ground(point.xz(), point.y)
                        .map_or(point, |hit| point.with_y(hit.height + 0.025))
                };
                let mark = Mark {
                    left: edge(position - side),
                    right: edge(position + side),
                    surface: id,
                    opacity: (slip * 0.085 * load).clamp(0.10, 0.65) * (1.0 - wetness * 0.5),
                };
                let mut next = mark;
                if let Some(previous) = emitter.mark.filter(|old| old.surface == id) {
                    let distance = (mark.left - previous.left).length();
                    if (0.11..=1.8).contains(&distance) {
                        if self.marks.len() == MAX_MARKS {
                            self.marks.pop_front();
                        }
                        self.marks.push_back(MarkSegment {
                            start: previous,
                            end: mark,
                        });
                    } else if distance < 0.11 {
                        next = previous;
                    }
                }
                emitter.mark = Some(next);
            } else {
                emitter.mark = None;
            }

            let sampled_ground = if !matches!(material, Surface::Hard | Surface::Water(_))
                || id == ICE
            {
                terrain.ground_colors.at(contact.patch_position)
            } else {
                None
            };

            // Emit continuous distance-spaced volumetric wheel smoke veils.
            if smoke_count > 0 {
                let is_rear = i >= 2;
                let side_sign = if i % 2 == 0 { 1.0 } else { -1.0 };
                let wheel_out = normal.cross(forward) * side_sign;
                for k in 0..smoke_count {
                    let sub_frac = if smoke_count > 1 {
                        k as f32 / smoke_count as f32
                    } else {
                        0.0
                    };
                    let along_offset = -travel * (STEP * sub_frac)
                        + forward * rand::gen_range(-0.35 * spacing_m, 0.35 * spacing_m);
                    self.emit_wheel_smoke(
                        material,
                        id,
                        wetness,
                        position + along_offset,
                        normal,
                        travel,
                        forward,
                        contact.patch_forward,
                        wheel_out,
                        slip,
                        longitudinal_slip,
                        load,
                        car_speed,
                        plume_energy,
                        is_rear,
                        ground.height,
                        sampled_ground,
                    );
                }
            }

            // Solid wheel particles (kept intact for Phase 2).
            let first_particle = self.particles.len();
            for _ in 0..count {
                self.project(
                    material,
                    id,
                    wetness,
                    position,
                    normal,
                    travel,
                    forward,
                    slip,
                    WheelProjection::Wake(i),
                );
            }
            if sidewall_count > 0 {
                let direction = wheel_side * lateral_speed.signum();
                let outlet = wheel_outlet(terrain, position + direction * 0.24);
                for _ in 0..sidewall_count {
                    self.project(
                        material,
                        id,
                        wetness,
                        outlet,
                        normal,
                        travel,
                        forward,
                        slip,
                        WheelProjection::Sidewall(direction),
                    );
                }
            }
            if chip_count > 0 {
                let throw_direction =
                    -tread_speed + longitudinal_speed * (1.0 - tread_speed.abs() / 3.0).max(0.0);
                let direction =
                    contact.patch_forward * if throw_direction > 0.0 { 1.0 } else { -1.0 };
                let throw_speed =
                    (0.34 * tread_speed.abs() + 0.48 * longitudinal_slip).clamp(0.8, 29.0);
                let outlet = wheel_outlet(terrain, position + direction * 0.31);
                for _ in 0..chip_count {
                    self.throw_chip(material, id, outlet, normal, direction, throw_speed);
                }
            }
            if self.particles.len() > first_particle
                && let Some(color) = sampled_ground
            {
                for particle in &mut self.particles[first_particle..] {
                    if material == Surface::Grass && (DUST..SNOW_CLOUD).contains(&particle.texture)
                    {
                        particle.ground_tint = true;
                        continue;
                    }
                    particle.color = Color {
                        a: particle.color.a,
                        ..color
                    };
                    particle.ground_tint = true;
                }
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn emit_wheel_smoke(
        &mut self,
        material: Surface,
        id: u16,
        wetness: f32,
        position: Vec3,
        normal: Vec3,
        travel: Vec3,
        forward: Vec3,
        patch_forward: Vec3,
        wheel_out: Vec3,
        slip: f32,
        longitudinal_slip: f32,
        load: f32,
        car_speed: f32,
        plume_energy: f32,
        is_rear: bool,
        ground_y: f32,
        sampled_ground: Option<Color>,
    ) {
        let v2 = ((car_speed - 5.0).max(0.0) / 22.0).powi(2).clamp(0.0, 1.6);
        let slip_energy = ((slip - 1.5).max(0.0) / 9.0).clamp(0.0, 1.2);
        let rear_boost = if is_rear { 1.12 } else { 0.88 };
        let energy_sqrt = plume_energy.min(1.25).sqrt();

        // Spawn slightly behind the contact patch along the tire exit tangent, hugging the ground.
        let exit_dir = (-patch_forward * 0.7 - forward * 0.3).normalize_or_zero();
        let spawn_pos = position
            + exit_dir * rand::gen_range(0.10, 0.28)
            + wheel_out * rand::gen_range(-0.08, 0.14)
            + normal * rand::gen_range(0.04, 0.12);

        // Low, v²-scaled initial lift + mostly horizontal jitter so smoke stays glued to the road.
        let lift_y = (0.06 + 0.32 * v2.min(1.2) + 0.24 * slip_energy).min(0.75);
        let jitter_scale = 0.30 + 0.70 * plume_energy.min(1.0);
        let h_jitter = vec3(
            rand::gen_range(-0.26, 0.26),
            rand::gen_range(-0.04, 0.08),
            rand::gen_range(-0.26, 0.26),
        ) * jitter_scale;
        let base_vel = travel * 0.26
            + exit_dir * (0.9 + longitudinal_slip * 0.18).min(4.8)
            + wheel_out * rand::gen_range(0.10, 0.70) * jitter_scale
            + normal * lift_y
            + h_jitter;

        let turb = (0.12 + 0.60 * v2.min(1.3) + 0.24 * slip_energy).clamp(0.10, 1.20);

        match material {
            Surface::Water(depth) => {
                let alpha = (0.09 + (0.16 + depth * 0.22) * plume_energy.min(1.25)).clamp(0.08, 0.28);
                let extra_lift = (0.18 + v2.min(1.2) * (0.45 + depth * 2.2)).min(1.15);
                let r_max = ((1.05 + depth * 1.8) * (0.50 + 0.50 * energy_sqrt) * rear_boost)
                    .clamp(0.90, 1.85);
                self.spawn_smoke(
                    spawn_pos,
                    base_vel + normal * extra_lift,
                    SmokeKind::WaterMist,
                    Color::new(0.83, 0.90, 0.96, alpha),
                    0.20 + depth * 0.45,
                    r_max,
                    rand::gen_range(0.60, 1.15),
                    turb * 1.05,
                    ground_y,
                );
            }
            Surface::Hard if wetness > 0.0 && id != ICE => {
                let alpha = (0.07 + 0.18 * wetness * plume_energy.min(1.25)).clamp(0.07, 0.26);
                let r_max = (1.20 * (0.50 + 0.50 * energy_sqrt) * rear_boost).clamp(0.80, 1.55);
                self.spawn_smoke(
                    spawn_pos,
                    base_vel + normal * (0.18 * v2.min(1.0)),
                    SmokeKind::WaterMist,
                    Color::new(0.82, 0.88, 0.94, alpha),
                    0.18,
                    r_max,
                    rand::gen_range(0.55, 1.05),
                    turb,
                    ground_y,
                );
            }
            Surface::Hard if id == ASPHALT => {
                let heat = ((slip - 2.0) / 9.0).clamp(0.12, 1.0) * load.clamp(0.4, 1.3);
                let alpha = (0.11 + 0.19 * heat).clamp(0.10, 0.30);
                let r_max = ((1.00 + 0.52 * heat) * rear_boost).clamp(0.85, 1.65);
                self.spawn_smoke(
                    spawn_pos,
                    base_vel * 0.60 + normal * (0.25 + 0.30 * heat),
                    SmokeKind::TireSmoke,
                    Color::new(0.86, 0.88, 0.90, alpha),
                    0.16,
                    r_max,
                    rand::gen_range(1.6, 3.0),
                    turb * 0.85,
                    ground_y,
                );
            }
            Surface::Hard => {}
            Surface::Snow => {
                let snow_base = Color::new(0.94, 0.96, 1.0, 1.0);
                let rgb = sampled_ground.map_or(snow_base, |g| blend_rgb(g, snow_base, 0.28));
                let deep_snow = !matches!(id, PACKED_SNOW | GRAINY_SNOW);
                let alpha = ((if deep_snow { 0.11 } else { 0.09 })
                    + (if deep_snow { 0.21 } else { 0.19 }) * plume_energy.min(1.25))
                .clamp(0.08, 0.32);
                let r_max = (if deep_snow { 2.05 } else { 1.75 })
                    * (0.50 + 0.50 * energy_sqrt)
                    * rear_boost;
                self.spawn_smoke(
                    spawn_pos,
                    base_vel + normal * (0.14 + 0.24 * v2.min(1.2)),
                    SmokeKind::SnowPlume,
                    Color { a: alpha, ..rgb },
                    0.24,
                    r_max,
                    rand::gen_range(2.0, 3.4),
                    turb * 1.05,
                    ground_y,
                );
            }
            Surface::Mud => {
                let fallback = Color::new(0.42, 0.29, 0.18, 1.0);
                let rgb = sampled_ground.unwrap_or(fallback);
                let alpha = (0.10 + 0.18 * plume_energy.min(1.25)).clamp(0.09, 0.28);
                let r_max = (1.15 * (0.55 + 0.45 * energy_sqrt) * rear_boost).clamp(0.80, 1.35);
                self.spawn_smoke(
                    spawn_pos,
                    base_vel * 0.80,
                    SmokeKind::MudMist,
                    Color { a: alpha, ..rgb },
                    0.18,
                    r_max,
                    rand::gen_range(0.60, 1.10),
                    turb * 0.75,
                    ground_y,
                );
            }
            Surface::Grass => {
                let earth = Color::new(0.56, 0.45, 0.31, 1.0);
                let rgb = sampled_ground.map_or(earth, |g| blend_rgb(g, earth, 0.55));
                let alpha = (0.06 + 0.12 * plume_energy.min(1.1)).clamp(0.05, 0.18);
                let r_max = (1.10 * (0.50 + 0.50 * energy_sqrt) * rear_boost).clamp(0.70, 1.25);
                self.spawn_smoke(
                    spawn_pos,
                    base_vel * 0.72,
                    SmokeKind::GravelDust,
                    Color { a: alpha, ..rgb },
                    0.18,
                    r_max,
                    rand::gen_range(1.2, 2.2),
                    turb * 0.70,
                    ground_y,
                );
            }
            Surface::Gravel | Surface::Soil => {
                let fallback = Color::new(0.80, 0.68, 0.54, 1.0);
                let rgb = sampled_ground.unwrap_or(fallback);
                let rain_damp = (1.0 - wetness * 0.72).clamp(0.22, 1.0);
                let long_wake =
                    self.gravel_wake || (self.france && matches!(id, 29 | 33 | 34));
                let (life_min, life_max) = if wetness > 0.0 {
                    (0.8, 1.4)
                } else if long_wake {
                    (5.0, 8.0)
                } else {
                    (2.4, 4.0)
                };
                let alpha = ((0.09 + 0.22 * plume_energy.min(1.25)) * rain_damp).clamp(0.06, 0.31);
                let r_max = (if long_wake { 2.15 } else { 1.75 })
                    * (0.50 + 0.50 * energy_sqrt)
                    * rear_boost
                    * (0.55 + 0.45 * rain_damp);
                self.spawn_smoke(
                    spawn_pos,
                    base_vel,
                    SmokeKind::GravelDust,
                    Color { a: alpha, ..rgb },
                    0.24,
                    r_max,
                    rand::gen_range(life_min, life_max),
                    turb,
                    ground_y,
                );
            }
        }
    }

    fn throw_chip(
        &mut self,
        material: Surface,
        id: u16,
        position: Vec3,
        normal: Vec3,
        direction: Vec3,
        speed: f32,
    ) {
        let (texture, color) = match material {
            Surface::Hard => (variant(FLAKE, 3), Color::new(0.72, 0.86, 1.0, 1.0)),
            Surface::Snow if id == PACKED_SNOW => {
                (variant(FLAKE, 3), Color::new(0.84, 0.94, 1.0, 1.0))
            }
            Surface::Snow => (variant(FLAKE, 3), WHITE),
            Surface::Grass => (variant(GRASS, 4), GRASS_TINT),
            Surface::Mud => (variant(GRAVEL, 5), MUD_TINT),
            _ => (variant(GRAVEL, 5), WHITE),
        };
        let side = normal.cross(direction);
        let position = position
            + direction * rand::gen_range(-0.035, 0.05)
            + side * rand::gen_range(-0.13, 0.13)
            + normal * rand::gen_range(0.015, 0.08);
        let velocity = direction * speed * rand::gen_range(0.7, 1.18)
            + side * speed * rand::gen_range(-0.27, 0.27)
            + normal * (rand::gen_range(1.4, 2.9) + speed * rand::gen_range(0.05, 0.15));
        let size = if rand::gen_range(0, 4) == 0 {
            rand::gen_range(0.045, 0.073)
        } else {
            rand::gen_range(0.019, 0.048)
        };
        self.spawn(
            position,
            velocity,
            texture,
            Motion::Chip,
            color,
            size,
            0.0,
            1.85,
        );
    }

    fn project(
        &mut self,
        material: Surface,
        id: u16,
        wetness: f32,
        position: Vec3,
        normal: Vec3,
        travel: Vec3,
        forward: Vec3,
        slip: f32,
        projection: WheelProjection,
    ) {
        let (side, position, wake) = match projection {
            WheelProjection::Wake(wheel) => {
                let side = normal.cross(forward) * if wheel % 2 == 0 { 1.0 } else { -1.0 };
                let wake = travel * 0.20 + side * 0.5 - forward * (slip * 0.17).min(4.0);
                (side, position, wake)
            }
            WheelProjection::Sidewall(direction) => {
                let speed = (travel.dot(direction) * 0.72).clamp(3.0, 19.0);
                if id == ICE {
                    self.sidewall_fan(
                        position,
                        normal,
                        direction,
                        speed,
                        variant(FLAKE, 3),
                        Color::new(0.72, 0.86, 1.0, 1.0),
                    );
                    return;
                }
                (
                    direction,
                    position,
                    direction * speed
                        + normal.cross(direction) * speed * rand::gen_range(-0.25, 0.25),
                )
            }
        };
        let position = position + jitter(0.08) + normal * 0.08;
        let depth = match material {
            Surface::Water(depth) => depth,
            _ => 0.0,
        };
        if depth > 0.0 || (wetness > 0.0 && material == Surface::Hard) {
            let fast = (travel.length() / 22.0).clamp(0.2, 1.6);
            let lift = 0.55 + fast * (1.2 + depth * 11.0);
            let mist = Color::new(0.82, 0.91, 0.96, 0.43 + depth);
            if depth > 0.0 {
                if depth > 0.1 {
                    self.recent_splash = self.recent_splash.max((0.55 + depth * 1.4).min(1.0));
                }
                self.spawn(
                    position,
                    wake + side * fast + normal * lift,
                    if depth > 0.1 { SPLASH } else { SPRAY },
                    Motion::Drift,
                    mist,
                    0.12 + depth * 1.45,
                    1.30 + depth * 3.0,
                    0.45,
                );
            }
            self.spawn(
                position,
                wake + side * (1.0 + depth * 15.0) + normal * lift * 1.7 + jitter(0.8),
                RAIN,
                Motion::Drop,
                mist,
                0.07,
                0.0,
                1.0,
            );
            return;
        }
        if material == Surface::Hard {
            return;
        }
        let (texture, color) = match material {
            Surface::Grass if rand::gen_range(0, 4) == 0 => (variant(LEAF, 5), LEAF_TINT),
            Surface::Grass => (variant(GRASS, 4), GRASS_TINT),
            Surface::Snow => (SNOW_SPRAY, WHITE),
            Surface::Mud => (variant(GRAVEL, 5), MUD_TINT),
            _ => (variant(GRAVEL, 5), WHITE),
        };
        if let WheelProjection::Sidewall(direction) = projection {
            self.sidewall_fan(
                position,
                normal,
                direction,
                wake.dot(direction),
                texture,
                color,
            );
            return;
        }
        for _ in 0..4 {
            self.spawn(
                position + side * rand::gen_range(0.025, 0.14) + jitter(0.065),
                wake + normal * rand::gen_range(1.2, 3.8) + jitter(1.5),
                texture,
                Motion::Bounce,
                color,
                rand::gen_range(0.022, 0.061),
                0.0,
                1.2,
            );
        }
    }

    fn sidewall_fan(
        &mut self,
        outlet: Vec3,
        normal: Vec3,
        direction: Vec3,
        speed: f32,
        texture: usize,
        color: Color,
    ) {
        let across = normal.cross(direction);
        for sector in 0..4 {
            let angle = (-42.0 + (sector as f32 + rand::gen_range(0.1, 0.9)) * 21.0).to_radians();
            let (sin, cos) = angle.sin_cos();
            let heading = direction * cos + across * sin;
            let velocity = heading * speed * rand::gen_range(0.65, 1.22)
                + normal * (rand::gen_range(2.4, 4.3) + speed * 0.13);
            self.spawn(
                outlet + across * rand::gen_range(-0.07, 0.07),
                velocity,
                texture,
                Motion::Bounce,
                color,
                rand::gen_range(0.035, 0.078),
                0.0,
                1.4,
            );
        }
    }

    fn impact_effects(&mut self, car: &Car, terrain: &Terrain) {
        self.scrape_cooldown -= STEP;
        if self.scrape_cooldown <= 0.0 && car.impacts.scrape.strength > 0.15 {
            self.impact(
                car,
                terrain,
                car.impacts.scrape,
                car.impacts.scrape.strength,
                false,
            );
            self.scrape_cooldown = 0.055;
        }
        for hit in [car.impacts.scenery, car.impacts.ground, car.impacts.sign] {
            let severity = hit.equivalent_speed_mps();
            if severity > 0.65 {
                self.impact(car, terrain, hit, severity, severity > 4.5);
            }
        }
    }

    fn impact(&mut self, car: &Car, terrain: &Terrain, hit: Impact, severity: f32, shards: bool) {
        let velocity = vec3(car.velocity.x, 0.0, car.velocity.y) * 0.25;
        for _ in 0..(3.0 + severity * 1.6).clamp(3.0, 26.0) as usize {
            self.spawn(
                hit.position,
                velocity + Vec3::Y * 2.4 + jitter(5.0),
                SPARK,
                Motion::Light,
                Color::new(1.0, 0.60, 0.21, 0.91),
                0.09,
                -0.09,
                0.45,
            );
        }
        if !shards {
            return;
        }
        let ground_y = terrain
            .ground(hit.position.xz(), hit.position.y)
            .map_or(hit.position.y - 0.5, |g| g.height);
        let dust_rgb = terrain
            .ground_colors
            .at(hit.position)
            .unwrap_or(Color::new(0.68, 0.61, 0.54, 1.0));
        for _ in 0..5 {
            self.spawn_smoke(
                hit.position + jitter(0.20),
                velocity * 0.4 + Vec3::Y * rand::gen_range(0.4, 1.0) + jitter(0.9),
                SmokeKind::ImpactDust,
                Color { a: 0.18, ..dust_rgb },
                0.20,
                1.45,
                rand::gen_range(1.1, 2.0),
                0.65,
                ground_y,
            );
        }
        for _ in 0..9 {
            self.spawn(
                hit.position,
                velocity + Vec3::Y * 2.5 + jitter(4.5),
                PAINT,
                Motion::Bounce,
                WHITE,
                rand::gen_range(0.04, 0.14),
                0.0,
                1.1,
            );
        }
        let pose = car.pose();
        let local = pose.rotation.inverse() * (hit.position - pose.position);
        if severity < 5.5 || local.y < 0.45 {
            return;
        }
        let panel = window_zone(local);
        if self.broken[panel] {
            return;
        }
        self.broken[panel] = true;
        for _ in 0..22 {
            self.spawn(
                hit.position,
                velocity + Vec3::Y * 2.0 + jitter(5.5),
                GLASS,
                Motion::Bounce,
                Color::new(0.80, 0.92, 1.0, 0.95),
                rand::gen_range(0.026, 0.092),
                0.0,
                1.4,
            );
        }
    }

    fn precipitate(&mut self, car: &Car, terrain: &Terrain, camera: Vec3) {
        let (intensity, velocity, texture, motion, size, lifetime) = match self.weather {
            Weather::Clear | Weather::Cloudy | Weather::Mist => return,
            Weather::Rain(amount) => (
                amount,
                vec3(2.0, -23.0, 0.6),
                RAIN,
                Motion::Streak,
                0.24,
                1.0,
            ),
            Weather::Snow(amount) => (
                amount,
                vec3(0.5 + amount * 2.3, -2.2, 0.5),
                variant(FLAKE, 3),
                Motion::Flake,
                0.075,
                4.2,
            ),
        };
        let rate = if motion == Motion::Streak {
            440.0
        } else {
            265.0
        };
        self.precipitation += intensity * rate * STEP;
        let count = self.precipitation as usize;
        self.precipitation -= count as f32;
        for _ in 0..count {
            let center = camera.lerp(car.position, 0.24);
            let point = center
                + vec3(
                    rand::gen_range(-20.0, 20.0),
                    0.0,
                    rand::gen_range(-20.0, 20.0),
                );
            let floor = terrain
                .ground(point.xz(), center.y)
                .map_or(center.y - 1.0, |ground| ground.height);
            let position = point.with_y(
                floor + rand::gen_range(2.0, if motion == Motion::Streak { 15.0 } else { 9.0 }),
            );
            self.spawn(
                position,
                velocity + jitter(0.6),
                texture,
                motion,
                Color::new(
                    0.82,
                    0.90,
                    0.98,
                    if motion == Motion::Streak { 0.59 } else { 0.85 },
                ),
                size * rand::gen_range(0.65, 1.35),
                0.0,
                lifetime,
            );
        }
        if motion == Motion::Streak
            && count > 0
            && !self.rain_surfaces.is_empty()
            && rand::gen_range(0.0, 1.0) < intensity * 0.65
        {
            let point = self.rain_surfaces[rand::gen_range(0, self.rain_surfaces.len())];
            self.spawn(
                point,
                Vec3::ZERO,
                SPLAT + 1,
                Motion::BodySplash,
                Color::new(0.90, 0.96, 1.0, 0.52),
                0.035,
                0.26,
                0.16,
            );
        }
    }

    fn fireworks(&mut self, car: &Car, terrain: &Terrain) {
        self.launch_cooldown -= STEP;
        if self.launch_cooldown <= 0.0 {
            let fwd = car.forward();
            let forward = vec3(fwd.x, 0.0, fwd.y);
            let side = Vec3::Y.cross(forward);
            let position = car.position
                + forward * rand::gen_range(82.0, 96.0)
                + side * rand::gen_range(-3.0, 3.0);
            let position = terrain
                .ground(position.xz(), position.y)
                .map_or(position, |ground| position.with_y(ground.height));
            let color = [ORANGE, SKYBLUE, PINK, GOLD, GREEN][rand::gen_range(0, 5)];
            self.rockets.push(Rocket {
                position,
                velocity: Vec3::Y * 16.0 + jitter(2.4),
                age: 0.0,
                color,
            });
            self.sounds.push(FireworkSound::Launch);
            self.launch_cooldown = rand::gen_range(0.85, 1.65);
        }
        for i in (0..self.rockets.len()).rev() {
            let rocket = &mut self.rockets[i];
            rocket.age += STEP;
            rocket.velocity.y -= 5.0 * STEP;
            rocket.position += rocket.velocity * STEP;
            let rocket = *rocket;
            if rocket.age >= 1.4 {
                self.rockets.swap_remove(i);
                self.sounds.push(FireworkSound::Burst);
                self.sounds.push(FireworkSound::Falling);
                self.spawn(
                    rocket.position,
                    Vec3::ZERO,
                    SPARK,
                    Motion::Light,
                    WHITE,
                    3.6,
                    -7.0,
                    0.20,
                );
                for _ in 0..84 {
                    let velocity = jitter(1.0).normalize_or_zero() * rand::gen_range(3.0, 12.0);
                    self.spawn(
                        rocket.position,
                        velocity,
                        SPARK,
                        Motion::Light,
                        rocket.color,
                        rand::gen_range(0.26, 0.58),
                        0.0,
                        rand::gen_range(0.75, 1.70),
                    );
                }
            } else if (rocket.age / 0.025) as usize != ((rocket.age - STEP) / 0.025) as usize {
                self.spawn(
                    rocket.position,
                    Vec3::ZERO,
                    SPARK,
                    Motion::Light,
                    GOLD,
                    0.34,
                    -0.36,
                    0.55,
                );
            }
        }
    }
}

#[inline]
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
    let bite = ((angle - 38.0) / 30.0).clamp(0.0, 1.0);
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
mod tests {
    use super::*;
    use super::renderer::stamps;

    use crate::{
        archive, decode,
        drive::{
            obstacles::{BillboardBasis, CarCollider, Obstacles},
            physics::Controls,
            suspension::Axles,
        },
    };

    fn strip(left: u16, right: u16) -> (Terrain, Car, Axles) {
        let terrain = Terrain::from_geometry(
            vec![
                vec3(-35.0, 0.0, -50.0),
                vec3(0.0, 0.0, -50.0),
                vec3(35.0, 0.0, -50.0),
                vec3(-35.0, 0.0, 150.0),
                vec3(0.0, 0.0, 150.0),
                vec3(35.0, 0.0, 150.0),
            ],
            [
                (left, vec![[1, 4, 2], [2, 4, 5]]),
                (right, vec![[0, 3, 1], [1, 3, 4]]),
            ],
        );
        let axles = Axles::new(
            [
                vec3(0.76, -0.323, 1.16),
                vec3(-0.76, -0.323, 1.16),
                vec3(0.76, -0.323, -1.29),
                vec3(-0.76, -0.323, -1.29),
            ],
            [0.327; 4],
        );
        let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
        let car = Car::at_start(Vec3::ZERO, 0.0, ground, axles);
        (terrain, car, axles)
    }

    fn roll(left: u16, right: u16, weather: Weather) -> (Terrain, Car, Effects) {
        let (terrain, mut car, axles) = strip(left, right);
        car.set_rolling_velocity(vec2(0.0, 22.0), axles);
        let mut effects = Effects::new(weather, None, false, None);
        let obstacles = Obstacles::default();
        let collider = CarCollider::single(Vec::new());
        for _ in 0..60 {
            assert!(car.step(
                Controls::default(),
                &terrain,
                obstacles.at(BillboardBasis::new(Vec3::Z)),
                &collider,
                axles,
            ));
            effects.tick(&car, &terrain, car.position - Vec3::Z * 5.0, true, None);
        }
        (terrain, car, effects)
    }

    #[test]
    fn sprays_both_water_depths_using_independent_physical_contacts() {
        let (terrain, mut car, mut effects) = roll(SHALLOW_WATER, DEEP_WATER, Weather::Clear);
        assert_eq!(
            car.tire_contacts.map(|contact| contact.surface),
            [SHALLOW_WATER, DEEP_WATER, SHALLOW_WATER, DEEP_WATER]
        );
        let shallow = effects
            .particles
            .iter()
            .find(|p| p.texture == SPRAY)
            .unwrap();
        let deep = effects
            .particles
            .iter()
            .find(|p| p.texture == SPLASH)
            .unwrap();
        assert!(shallow.position.x > 0.0 && deep.position.x < 0.0);
        assert!(deep.size > shallow.size * 1.8);
        assert!(effects.particles.iter().any(|p| p.motion == Motion::Drop));
        assert!(effects.smoke.iter().any(|s| s.kind == SmokeKind::WaterMist));
        assert!(effects.marks.is_empty());
        effects.particles.clear();
        effects.smoke.clear();
        car.suspension_contacts
            .iter_mut()
            .for_each(|wheel| wheel.tire_load = 0.0);
        for _ in 0..12 {
            effects.tick(&car, &terrain, car.position, true, None);
        }
        assert!(effects.particles.is_empty());
        assert!(effects.smoke.is_empty());
    }

    #[test]
    fn distinguishes_dry_ground_mud_snow_and_rain() {
        let (_, _, effects) = roll(13, 21, Weather::Clear);
        assert!(
            effects
                .particles
                .iter()
                .any(|p| (GRAVEL..LEAF).contains(&p.texture))
        );
        assert!(
            effects
                .particles
                .iter()
                .any(|p| (LEAF..SPRAY).contains(&p.texture))
        );
        assert!(effects.smoke.iter().any(|s| s.kind == SmokeKind::GravelDust));
        let (_, _, effects) = roll(MUD, SNOW_BANK, Weather::Snow(0.8));
        assert!(effects.smoke.iter().any(|s| s.kind == SmokeKind::MudMist));
        assert!(effects.smoke.iter().any(|s| s.kind == SmokeKind::SnowPlume));
        assert!(effects.particles.iter().any(|p| p.motion == Motion::Flake));
        let (_, _, effects) = roll(ASPHALT, 26, Weather::Rain(0.8));
        assert!(effects.smoke.iter().any(|s| s.kind == SmokeKind::WaterMist));
        assert!(effects.particles.iter().any(|p| p.motion == Motion::Streak));
        assert!(effects.particles.iter().any(|p| p.motion == Motion::Ground));
        assert_eq!(Weather::from_menu(6, false), Weather::Rain(1.0));
        assert_eq!(Weather::from_menu(8, false), Weather::Snow(0.72));
    }

    #[test]
    fn wheel_particles_and_smoke_keep_the_uv_texture_color_of_their_contact() {
        use crate::drive::{
            ground_color::GroundColors,
            stage_model::{GroundMaterial, StageVertex},
        };
        use image_dds::{ImageFormat, Surface};

        let (mut terrain, mut car, mut effects) = roll(13, 13, Weather::Clear);
        let materials: Vec<_> = [
            (0.0, 35.0, [200, 80, 20, 255]),
            (-35.0, 0.0, [30, 140, 60, 255]),
        ]
        .into_iter()
        .map(|(left, right, pixel)| {
            let mut texture = Cursor::new(Vec::new());
            Surface {
                width: 1,
                height: 1,
                depth: 1,
                layers: 1,
                mipmaps: 1,
                image_format: ImageFormat::Rgba8Unorm,
                data: pixel,
            }
            .to_dds()
            .unwrap()
            .write(&mut texture)
            .unwrap();
            let points = [
                vec3(left, 0.0, -50.0),
                vec3(right, 0.0, -50.0),
                vec3(left, 0.0, 150.0),
                vec3(right, 0.0, 150.0),
            ];
            GroundMaterial {
                repeat: false,
                texture: texture.into_inner(),
                vertices: [0, 2, 1, 1, 2, 3]
                    .map(|i| StageVertex {
                        position: points[i],
                        normal: Vec3::Y,
                        uv: Vec2::ZERO,
                    })
                    .to_vec(),
            }
        })
        .collect();
        terrain.ground_colors = GroundColors::new(&materials).unwrap();
        effects.reset();
        for contact in &mut car.suspension_contacts {
            contact.patch_velocity = contact.patch_forward * 20.0 + Vec3::X * 10.0;
            contact.tire.tread_speed = 22.0;
        }
        for _ in 0..30 {
            effects.wheel_effects(&car, &terrain);
        }
        assert!(effects.particles.iter().any(|p| p.motion == Motion::Chip));
        assert!(effects.particles.iter().any(|p| p.motion == Motion::Bounce));
        assert!(effects.smoke.iter().any(|s| s.kind == SmokeKind::GravelDust));
        let mut sides = [0; 2];
        for puff in &effects.smoke {
            let expected = if puff.position.x > 0.0 {
                sides[0] += 1;
                [200, 80, 20]
            } else {
                sides[1] += 1;
                [30, 140, 60]
            };
            for (actual, expected) in [puff.color.r, puff.color.g, puff.color.b]
                .into_iter()
                .zip(expected)
            {
                assert!((actual - expected as f32 / 255.0).abs() < 0.002);
            }
        }
        assert!(sides.into_iter().all(|count| count > 0));
    }

    #[test]
    fn smoke_s_curve_fades_in_smoothly_and_dissolves_with_zero_end_slope() {
        let mut puff = SmokePuff {
            position: Vec3::Y * 0.3,
            previous: Vec3::Y * 0.3,
            velocity: Vec3::ZERO,
            r0: 0.22,
            r_max: 2.2,
            life: 4.0,
            age: 0.0,
            tile: 0,
            color: Color::new(0.8, 0.7, 0.6, 0.36),
            kind: SmokeKind::GravelDust,
            angle: 0.0,
            spin: 0.5,
            turbulence: 1.0,
            seed: 1.0,
            ground_y: 0.0,
        };
        assert_eq!(puff.opacity(), 0.0);
        puff.age = 0.07 * puff.life;
        let peak = puff.opacity();
        assert!(peak > 0.22);

        // S-curve mid descent is steeper than the gentle tail near death (opposite of sqrt cliff!).
        puff.age = 0.50 * puff.life;
        let op_50 = puff.opacity();
        puff.age = 0.60 * puff.life;
        let op_60 = puff.opacity();
        puff.age = 0.90 * puff.life;
        let op_90 = puff.opacity();
        puff.age = 0.99 * puff.life;
        let op_99 = puff.opacity();
        assert!(peak > op_50 && op_50 > op_60 && op_60 > op_90 && op_90 > op_99);
        assert!((op_50 - op_60) > (op_90 - op_99) * 2.0);
        assert!(op_99 < 0.002);
        assert!(puff.dissolve() > 0.99);
    }

    #[test]
    fn distinct_smoke_kinds_behave_physically_differently() {
        let (terrain, car, _) = strip(13, 13);
        let mut effects = Effects::new(Weather::Clear, None, false, Some(Stage::Finland));
        // Spawn radiator steam (hot buoyant, short life) vs turbo oil smoke (heavy, lingering).
        effects.spawn_smoke(
            Vec3::Y * 0.6,
            Vec3::Y * 1.5,
            SmokeKind::RadiatorSteam,
            Color::new(0.95, 0.97, 0.99, 0.35),
            0.10,
            0.70,
            0.75,
            0.5,
            0.0,
        );
        effects.spawn_smoke(
            Vec3::Y * 0.6,
            Vec3::ZERO,
            SmokeKind::TurboOilSmoke,
            Color::new(0.45, 0.48, 0.55, 0.35),
            0.10,
            1.20,
            3.2,
            0.5,
            0.0,
        );
        for _ in 0..60 {
            effects.tick(&car, &terrain, car.position, false, None);
        }
        // After 0.5s: radiator steam rose well above turbo oil smoke.
        assert!(effects.smoke[0].position.y > effects.smoke[1].position.y + 0.6);
        // After 1.0s total: radiator steam evaporated while turbo oil smoke still lingers!
        for _ in 0..60 {
            effects.tick(&car, &terrain, car.position, false, None);
        }
        assert_eq!(effects.smoke.len(), 1);
        assert_eq!(effects.smoke[0].kind, SmokeKind::TurboOilSmoke);
    }

    #[test]
    fn wake_trail_entrains_and_swirls_smoke_behind_moving_car() {
        let (terrain, mut car, axles) = strip(SNOW_BANK, SNOW_BANK);
        car.set_rolling_velocity(vec2(0.0, 26.0), axles);
        let mut effects = Effects::new(Weather::Clear, None, false, Some(Stage::Sweden));
        let obstacles = Obstacles::default();
        let collider = CarCollider::single(Vec::new());
        for _ in 0..40 {
            assert!(car.step(
                Controls::default(),
                &terrain,
                obstacles.at(BillboardBasis::new(Vec3::Z)),
                &collider,
                axles,
            ));
            effects.tick(&car, &terrain, car.position - Vec3::Z * 6.0, true, None);
        }
        assert!(!effects.wake_trail.nodes.is_empty());
        let last_node = *effects.wake_trail.nodes.back().unwrap();
        let (accel_center, boost, _) = effects.wake_trail.sample_force(last_node.position, 0.0);
        assert!(boost > 0.3);
        // Rear recirculation bubble pulls forward (+Z) and upward (+Y) at centerline.
        assert!(accel_center.z > 1.0 && accel_center.y > 0.5);
    }

    #[test]
    fn low_speed_driving_produces_no_floating_balloons_or_wake() {
        for surface_id in [13_u16, SNOW_BANK] {
            let (terrain, mut car, axles) = strip(surface_id, surface_id);
            car.set_rolling_velocity(vec2(0.0, 4.2), axles); // ~15 km/h
            let mut effects = Effects::new(Weather::Clear, None, false, None);
            let obstacles = Obstacles::default();
            let collider = CarCollider::single(Vec::new());
            for _ in 0..120 {
                assert!(car.step(
                    Controls::default(),
                    &terrain,
                    obstacles.at(BillboardBasis::new(Vec3::Z)),
                    &collider,
                    axles,
                ));
                effects.tick(&car, &terrain, car.position - Vec3::Z * 5.0, true, None);
            }
            let (accel, boost, _) = effects
                .wake_trail
                .sample_force(car.position + vec3(0.0, 0.5, -1.8), 0.0);
            assert_eq!(accel, Vec3::ZERO);
            assert_eq!(boost, 0.0);
            assert!(
                effects.smoke.is_empty(),
                "expected zero smoke at ~15 km/h without wheelspin on surface {surface_id}, got {}",
                effects.smoke.len()
            );
        }
    }

    #[test]
    fn high_speed_plumes_stay_low_continuous_and_translucent() {
        let (terrain, mut car, axles) = strip(13, 13);
        car.set_rolling_velocity(vec2(0.0, 28.0), axles); // ~100 km/h
        let mut effects = Effects::new(Weather::Clear, None, false, Some(Stage::Finland));
        let obstacles = Obstacles::default();
        let collider = CarCollider::single(Vec::new());
        for _ in 0..240 {
            assert!(car.step(
                Controls::default(),
                &terrain,
                obstacles.at(BillboardBasis::new(Vec3::Z)),
                &collider,
                axles,
            ));
            effects.tick(&car, &terrain, car.position - Vec3::Z * 6.0, true, None);
        }
        assert!(
            effects.smoke.len() > 40,
            "expected continuous high-speed gravel plume, got {} puffs",
            effects.smoke.len()
        );
        for puff in &effects.smoke {
            let h = puff.position.y - puff.ground_y;
            assert!(
                h < 2.4,
                "gravel dust puff rose too high ({h:.2} m above ground)"
            );
            assert!(
                puff.color.a <= 0.32,
                "expected soft translucent per-puff alpha, got {}",
                puff.color.a
            );
        }
    }

    #[test]
    fn finland_scales_both_wheel_gravel_emitters() {
        for (stage, min_scale, max_scale) in [
            (Some(Stage::Finland), 0.175, 0.525),
            (Some(Stage::Sweden), 1.0, 1.0),
            (None, 1.0, 1.0),
        ] {
            let mut effects = Effects::new(Weather::Clear, None, false, stage);
            let mut min_chip = f32::INFINITY;
            let mut max_chip = 0.0_f32;
            let mut min_grain = f32::INFINITY;
            let mut max_grain = 0.0_f32;
            for _ in 0..256 {
                effects.particles.clear();
                effects.throw_chip(Surface::Gravel, 13, Vec3::ZERO, Vec3::Y, Vec3::Z, 8.0);
                effects.project(
                    Surface::Gravel,
                    13,
                    0.0,
                    Vec3::ZERO,
                    Vec3::Y,
                    Vec3::Z * 20.0,
                    Vec3::Z,
                    2.0,
                    WheelProjection::Wake(0),
                );

                let [chip, grains @ ..] = effects.particles.as_slice() else {
                    panic!("Expected a chip and lifted gravel");
                };
                assert_eq!(chip.motion, Motion::Chip);
                assert!((0.019 * min_scale..=0.073 * max_scale).contains(&chip.size));
                assert_eq!(grains.len(), 4);
                assert!(grains.iter().all(|grain| {
                    grain.motion == Motion::Bounce
                        && (0.022 * min_scale..=0.061 * max_scale).contains(&grain.size)
                }));
                min_chip = min_chip.min(chip.size);
                max_chip = max_chip.max(chip.size);
                for grain in grains {
                    min_grain = min_grain.min(grain.size);
                    max_grain = max_grain.max(grain.size);
                }
            }
            if stage == Some(Stage::Finland) {
                assert!(min_chip < 0.019 * FINLAND_GRAVEL_SIZE_SCALE);
                assert!(max_chip > 0.073 * FINLAND_GRAVEL_SIZE_SCALE);
                assert!(min_grain < 0.022 * FINLAND_GRAVEL_SIZE_SCALE);
                assert!(max_grain > 0.061 * FINLAND_GRAVEL_SIZE_SCALE);
            }
        }
    }

    #[test]
    fn sidewall_gravel_forms_a_fan_during_a_diagonal_slide() {
        let lateral = 12.0;
        let longitudinal = 10.0;
        let blocked = sidewall_spray_rate(longitudinal, lateral, 0.0, 1.0);
        assert!(blocked > 20.0);
        assert!(sidewall_spray_rate(longitudinal, lateral, 18.0, 1.0) < blocked * 0.25);
        assert_eq!(sidewall_spray_rate(20.0, 4.0, 0.0, 1.0), 0.0);

        for direction in [Vec3::X, -Vec3::X] {
            let mut effects = Effects::new(Weather::Clear, None, false, Some(Stage::Finland));
            let outlet = direction * 0.24 + Vec3::Y * 0.12;
            effects.sidewall_fan(outlet, Vec3::Y, direction, 10.0, GRAVEL, WHITE);
            assert_eq!(effects.particles.len(), 4);
            let across = Vec3::Y.cross(direction);
            for (sector, grain) in effects.particles.iter().enumerate() {
                let outward = grain.velocity.dot(direction);
                let sideways = grain.velocity.dot(across);
                let angle = sideways.atan2(outward).to_degrees();
                let sector_start = -42.0 + sector as f32 * 21.0;
                assert!((sector_start..sector_start + 21.0).contains(&angle));
                assert!(grain.position.dot(direction) >= 0.24);
                assert!(outward > 4.0 && grain.velocity.y > 3.5);
            }
        }
    }

    #[test]
    fn a_thrown_chip_keeps_its_horizontal_velocity_until_it_hits_the_ground() {
        let (terrain, mut car, _) = strip(SNOW_BANK, SNOW_BANK);
        let mut effects = Effects::new(Weather::Clear, None, false, None);
        let velocity = vec3(-18.0, 3.0, 0.5);
        effects.spawn(
            Vec3::Y * 0.15,
            velocity,
            FLAKE,
            Motion::Chip,
            WHITE,
            0.04,
            0.0,
            1.85,
        );
        car.velocity = vec3(0.0, 0.0, 40.0);
        let mut bounced = false;
        for _ in 0..120 {
            effects.tick(&car, &terrain, car.position, false, None);
            let p = &effects.particles[0];
            if p.velocity.xz() != velocity.xz() {
                assert!(p.position.x < -10.0 && p.position.z < 0.5);
                assert!((p.position.y - p.size).abs() < 1e-6);
                assert!(p.velocity.y > 0.0 && p.velocity.x > velocity.x);
                bounced = true;
                break;
            }
        }
        assert!(bounced);
        for _ in 0..240 {
            effects.tick(&car, &terrain, car.position, false, None);
        }
        assert!(effects.particles.is_empty());
    }

    #[test]
    fn wheel_grains_rebound_from_the_first_polygon_along_their_step() {
        let (terrain, mut car, _) = strip(SNOW_BANK, SNOW_BANK);
        car.position = Vec3::ZERO;
        let wall = |z| [vec3(-2.0, 0.0, z), vec3(2.0, 0.0, z), vec3(0.0, 3.0, z)];
        let body = CarCollider::single(vec![wall(0.6)]);
        let empty_body = CarCollider::single(Vec::new());
        let mut obstacles = Obstacles::default();
        obstacles.insert(wall(1.1), None);
        let scenery = obstacles.at(BillboardBasis::new(Vec3::Z));

        for (motion, collider, face) in [
            (Motion::Chip, &body, 0.6),
            (Motion::Chip, &empty_body, 1.1),
            (Motion::Bounce, &empty_body, 1.1),
        ] {
            let mut effects = Effects::new(Weather::Clear, None, false, None);
            effects.spawn(
                Vec3::Y,
                Vec3::Z * 180.0,
                FLAKE,
                motion,
                WHITE,
                0.03,
                0.0,
                1.0,
            );
            effects.tick(
                &car,
                &terrain,
                car.position,
                false,
                Some(ParticleScene {
                    previous_car: car.pose(),
                    collider,
                    scenery,
                    props: &[],
                }),
            );
            let grain = &effects.particles[0];
            assert!((grain.position.z - (face - grain.size)).abs() < 1e-5);
            assert!(grain.velocity.z < 0.0);
        }
    }

    #[test]
    fn traces_stop_across_a_gap_and_survive_until_restart() {
        let (terrain, mut car, mut effects) = roll(ASPHALT, ASPHALT, Weather::Clear);
        car.tire_contacts
            .iter_mut()
            .for_each(|wheel| wheel.slip_speed = 9.0);
        effects.wheel_effects(&car, &terrain);
        for contact in &mut car.suspension_contacts {
            contact.patch_position.z += 0.23;
        }
        effects.wheel_effects(&car, &terrain);
        assert_eq!(effects.marks.len(), 4);
        for contact in &mut car.suspension_contacts {
            contact.patch_position.z += 3.5;
        }
        effects.wheel_effects(&car, &terrain);
        assert_eq!(effects.marks.len(), 4);
        effects.reset();
        assert!(effects.marks.is_empty());
    }

    #[test]
    fn breaks_a_window_once_and_initializes_future_finale() {
        let (terrain, car, _) = strip(ASPHALT, ASPHALT);
        let mut effects = Effects::new(Weather::Clear, None, true, None);
        let hit = Impact {
            position: car.position + vec3(0.75, 1.2, 0.3),
            strength: 18.0,
            energy_j: 0.5 * crate::drive::damage::REF_MASS_KG * 18.0 * 18.0,
            pan: -1.0,
            normal: Vec3::ZERO,
        };
        for _ in 0..2 {
            effects.impact(&car, &terrain, hit, 18.0, true);
        }
        assert_eq!(
            effects
                .particles
                .iter()
                .filter(|p| p.texture == GLASS)
                .count(),
            22
        );
        assert_eq!(effects.broken_windows(), [true, false, false, false]);
        assert!(!effects.smoke.is_empty());
        for _ in 0..192 {
            effects.tick(&car, &terrain, car.position, false, None);
        }
        let sounds = effects.sounds().collect::<Vec<_>>();
        assert!(
            sounds
                .iter()
                .any(|sound| matches!(sound, FireworkSound::Launch))
        );
        assert!(
            sounds
                .iter()
                .any(|sound| matches!(sound, FireworkSound::Burst))
        );
        assert!(
            sounds
                .iter()
                .any(|sound| matches!(sound, FireworkSound::Falling))
        );
        assert!(
            effects
                .particles
                .iter()
                .any(|p| p.motion == Motion::Light && p.size >= 0.12)
        );
        effects.reset();
        assert_eq!(effects.broken_windows(), [false; 4]);
        assert!(effects.particles.is_empty());
        assert!(effects.smoke.is_empty());
        assert!(effects.rockets.is_empty());
    }

    #[test]
    #[ignore = "requires the installed PC archives"]
    fn loads_installed_particle_and_firework_assets() -> Result<()> {
        let game = crate::frontend::default_game().ok_or("Installation PC introuvable")?;
        let data = decode(&game.join("Game/Bigfiles/common.bfl"))?;
        let entries = archive(&data)?;
        let (pixels, uv) = stamps(&entries)?;
        assert_eq!(uv.len(), FILES.len());
        assert!(pixels.iter().any(|byte| *byte == 255));
        let stride = COLUMNS * CELL;
        for i in SPRAY..=DROP {
            let x = (i % COLUMNS) * CELL + PADDING;
            let y = (i / COLUMNS) * CELL + PADDING;
            assert_eq!(pixels[(y * stride + x) * 4 + 3], 0);
            assert!(
                (y..y + 32).any(|row| {
                    (x..x + 32).any(|col| pixels[(row * stride + col) * 4 + 3] >= 100)
                })
            );
        }
        let data = decode(&game.join("Game/Bigfiles/FireWork.bfl"))?;
        let entries = archive(&data)?;
        for (sound, count) in [("launch", 3), ("bang", 3), ("loud_bang", 3), ("falling", 2)] {
            for i in 1..=count {
                let name = format!("{sound}_{i}.wav");
                let bytes = entries[name.as_str()];
                let decoder = rodio::Decoder::new(Cursor::new(bytes.to_vec()))?;
                assert!(decoder.count() > 1000);
            }
        }
        Ok(())
    }
}
