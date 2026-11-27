use std::{collections::BTreeMap, io::Cursor};

use image_dds::{ddsfile::Dds, image_from_dds};
use macroquad::{
    miniquad::{BlendFactor, BlendState, BlendValue, Comparison, Equation, PipelineParams},
    models::{Mesh, Vertex},
    prelude::*,
};

use crate::Result;

use super::{
    STEP, Stage,
    obstacles::{CarCollider, CarPose, NearbyObstacles, ParticleHit},
    physics::{Car, Impact},
    props::Prop,
    suspension::GRAVITY,
    terrain::{
        ASPHALT, DEEP_WATER, GRAINY_SNOW, ICE, MUD, PACKED_SNOW, SHALLOW_WATER, SNOW_BANK,
        SNOW_FIELD, SNOW_SCRUB, Terrain,
    },
};

const MAX_PARTICLES: usize = 8000;
const FINLAND_GRAVEL_SIZE_SCALE: f32 = 0.35;
const FINLAND_DUST_LIFE: f32 = 10.2;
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

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) enum Weather {
    #[default]
    Clear,
    Rain(f32),
    Snow(f32),
}

impl Weather {
    pub fn from_menu(choice: usize, snowy: bool) -> Self {
        match choice {
            0 if snowy => [Self::Clear, Self::Snow(0.45), Self::Snow(0.72)][rand::gen_range(0, 3)],
            0 => [Self::Clear, Self::Clear, Self::Clear, Self::Rain(0.32)][rand::gen_range(0, 4)],
            4 => Self::Rain(0.32),
            5 => Self::Rain(0.64),
            6 => Self::Rain(1.0),
            7 => Self::Snow(0.45),
            8 => Self::Snow(0.72),
            9 => Self::Snow(1.0),
            _ => Self::Clear,
        }
    }

    fn wetness(self) -> f32 {
        match self {
            Self::Rain(intensity) => intensity,
            _ => 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Surface {
    Hard,
    Gravel,
    Soil,
    Grass,
    Snow,
    Mud,
    Water(f32),
}

fn surface(id: u16) -> Surface {
    match id {
        SHALLOW_WATER => Surface::Water(0.06),
        DEEP_WATER => Surface::Water(0.22),
        MUD => Surface::Mud,
        PACKED_SNOW | GRAINY_SNOW | SNOW_BANK | SNOW_FIELD | SNOW_SCRUB => Surface::Snow,
        13 | 19 => Surface::Gravel,
        21 | 22 | 32 | 38 | 48 => Surface::Grass,
        26 | 46 | 47 | 50 => Surface::Soil,
        _ => Surface::Hard,
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Motion {
    Drift,
    DustWake,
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
        let fade = if self.motion == Motion::DustWake {
            remaining * remaining
        } else {
            remaining.sqrt()
        };
        self.color.a * fade
    }

    fn rendered_size(&self) -> f32 {
        let growth_time = if self.motion == Motion::DustWake {
            let remaining = (1.0 - self.age / self.life).clamp(0.0, 1.0);
            (self.life / 3.0) * (1.0 - remaining.powi(3))
        } else {
            self.age
        };
        self.size + self.growth * growth_time
    }

    fn dust_width_scale(&self) -> f32 {
        1.0 + 0.30 * (self.age / self.life).min(1.0)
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

pub(super) struct ParticleScene<'a> {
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
pub(super) enum FireworkSound {
    Launch,
    Burst,
    Falling,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Preview {
    Water,
    Mud,
    Rain,
    Snow,
    Damage,
    Fireworks,
    Terrain,
}

impl Preview {
    pub fn from_env() -> Option<Self> {
        if cfg!(feature = "demo") {
            return None;
        }
        match std::env::var("CMR2_EFFECTS_PREVIEW").ok()?.as_str() {
            "water" => Some(Self::Water),
            "mud" => Some(Self::Mud),
            "rain" => Some(Self::Rain),
            "snow" => Some(Self::Snow),
            "damage" => Some(Self::Damage),
            "fireworks" => Some(Self::Fireworks),
            "terrain" => Some(Self::Terrain),
            _ => None,
        }
    }
}

pub(super) struct Effects {
    particles: Vec<Particle>,
    wheels: [WheelEmitter; 4],
    marks: std::collections::VecDeque<MarkSegment>,
    weather: Weather,
    finland: bool,
    france: bool,
    precipitation: f32,
    scrape_cooldown: f32,
    broken: [bool; 4],
    preview: Option<Preview>,
    preview_time: f32,
    fireworks: bool,
    launch_cooldown: f32,
    rockets: Vec<Rocket>,
    sounds: Vec<FireworkSound>,
    rain_surfaces: Vec<Vec3>,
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
            wheels: std::array::from_fn(|_| WheelEmitter::default()),
            marks: std::collections::VecDeque::with_capacity(MAX_MARKS),
            weather,
            finland: stage == Some(Stage::Finland),
            france: stage == Some(Stage::France),
            precipitation: 0.0,
            scrape_cooldown: 0.0,
            broken: [false; 4],
            preview,
            preview_time: 0.0,
            fireworks: finale || preview == Some(Preview::Fireworks),
            launch_cooldown: 0.0,
            rockets: Vec::with_capacity(5),
            sounds: Vec::with_capacity(8),
            rain_surfaces: Vec::new(),
        }
    }

    pub fn reset(&mut self) {
        self.particles.clear();
        self.wheels = std::array::from_fn(|_| WheelEmitter::default());
        self.marks.clear();
        self.precipitation = 0.0;
        self.scrape_cooldown = 0.0;
        self.broken.fill(false);
        self.preview_time = 0.0;
        self.launch_cooldown = 0.0;
        self.rockets.clear();
        self.sounds.clear();
    }

    pub fn broken_windows(&self) -> [bool; 4] {
        self.broken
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

    pub fn particle_counts(&self) -> (usize, usize) {
        (
            self.particles.len(),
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
            let size = if self.finland && (GRAVEL..LEAF).contains(&texture) {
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

    pub fn tick(
        &mut self,
        car: &Car,
        terrain: &Terrain,
        camera: Vec3,
        driving: bool,
        scene: Option<ParticleScene<'_>>,
    ) {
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
                    particle.velocity += vec3(0.9, 0.7, 0.25) * STEP;
                }
                Motion::DustWake => {
                    let wind = vec2(0.9, 0.25) - particle.velocity.xz() * 1.8;
                    particle.velocity += vec3(wind.x, 0.0, wind.y) * STEP;
                    particle.velocity.y = (particle.velocity.y - 0.55 * STEP).max(-0.85);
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
            if particle.motion == Motion::DustWake
                && particle.velocity.y < 0.0
                && let Some(ground) = terrain.ground(particle.position.xz(), particle.previous.y)
            {
                particle.position.y = particle.position.y.max(ground.height + 0.10);
            } else if matches!(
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
            self.impact_effects(car);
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
                Impact {
                    position: point,
                    strength: 19.0,
                    pan: -0.8,
                },
                true,
            );
        }
    }

    fn wheel_effects(&mut self, car: &Car, terrain: &Terrain) {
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
                    ((slip - 3.5) * load * 1.6).clamp(0.0, 22.0)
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
            let emitter = &mut self.wheels[i];
            emitter.emission += 2.0 * intensity * STEP;
            let count = emitter.emission as usize;
            emitter.emission -= count as f32;
            emitter.chip_emission += 2.0 * chip_rate * STEP;
            let chip_count = emitter.chip_emission as usize;
            emitter.chip_emission -= chip_count as f32;
            emitter.sidewall_emission += 2.0 * sidewall_rate * STEP;
            let sidewall_count = emitter.sidewall_emission as usize;
            emitter.sidewall_emission -= sidewall_count as f32;

            let marking = speed > 1.0
                && slip > 1.4
                && slip / speed.max(2.0) > 0.10
                && !matches!(material, Surface::Water(_));
            if marking {
                let side = normal.cross(forward) * 0.10;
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
                        // Keep accumulating distance from the last emitted segment.
                        next = previous;
                    }
                }
                emitter.mark = Some(next);
            } else {
                emitter.mark = None;
            }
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
                // The tread at the ground moves opposite the wheel's signed rolling direction.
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
            // Sample the actual contact, before any outlet offset or emission jitter.
            // Existing airborne grains keep the colour of the wheel that emitted them.
            if self.particles.len() > first_particle
                && (!matches!(material, Surface::Hard | Surface::Water(_)) || id == ICE)
                && let Some(color) = terrain.ground_colors.at(contact.patch_position)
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
            self.spawn(
                position,
                wake + side * fast + normal * lift,
                if depth > 0.1 { SPLASH } else { SPRAY },
                Motion::Drift,
                mist,
                0.12 + depth * 1.45,
                1.30 + depth * 3.0,
                0.55,
            );
            if depth > 0.0 {
                self.spawn(
                    position,
                    wake + side * fast + normal * (lift * 0.6),
                    SNOW_SPRAY,
                    Motion::Drift,
                    Color::new(0.81, 0.89, 0.94, 0.34),
                    0.12 + depth,
                    0.82 + depth * 2.0,
                    0.74,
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
            self.spawn(
                position,
                wake + normal * 0.45,
                variant(DUST, 8),
                Motion::Drift,
                Color::new(0.85, 0.87, 0.89, 0.31),
                0.13,
                1.05,
                0.86,
            );
            return;
        }
        let (texture, tint, growth, duration) = match material {
            Surface::Grass => (
                variant(DUST, 8),
                Color::new(0.60, 0.46, 0.30, 0.14),
                1.05,
                0.86,
            ),
            Surface::Snow => (
                if matches!(id, PACKED_SNOW | GRAINY_SNOW) {
                    SNOW_SPRAY
                } else {
                    SNOW_CLOUD
                },
                Color::new(0.92, 0.96, 1.0, 0.62),
                1.75,
                1.20,
            ),
            Surface::Mud => (
                variant(DUST, 8),
                Color::new(0.44, 0.29, 0.18, 0.52),
                0.70,
                0.58,
            ),
            _ => (
                variant(DUST, 8),
                Color::new(0.86, 0.73, 0.58, 0.50 - wetness * 0.32),
                1.82,
                1.65,
            ),
        };
        let (motion, growth, duration) = if (self.finland
            || (self.france && matches!(id, 29 | 33 | 34)))
            && matches!(material, Surface::Gravel | Surface::Soil)
        {
            (Motion::DustWake, 0.70, FINLAND_DUST_LIFE)
        } else {
            (Motion::Drift, growth, duration)
        };
        // Rain reduces large ground clouds and suppresses the already light grass dust.
        // Keep the solid-grain emitters below independent of this change.
        if wetness == 0.0 || material != Surface::Grass {
            let rain = wetness > 0.0;
            self.spawn(
                position,
                wake * 0.65 + normal * 0.55,
                texture,
                if rain { Motion::Drift } else { motion },
                if rain {
                    Color {
                        a: tint.a.min(0.14),
                        ..tint
                    }
                } else {
                    tint
                },
                if rain || material == Surface::Grass {
                    0.13
                } else {
                    0.24
                },
                if rain { 1.05 } else { growth },
                if rain { duration.min(0.86) } else { duration },
            );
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

    fn impact_effects(&mut self, car: &Car) {
        self.scrape_cooldown -= STEP;
        if self.scrape_cooldown <= 0.0 && car.impacts.scrape.strength > 0.15 {
            self.impact(car, car.impacts.scrape, false);
            self.scrape_cooldown = 0.055;
        }
        for hit in [car.impacts.scenery, car.impacts.ground, car.impacts.sign] {
            if hit.strength > 0.65 {
                self.impact(car, hit, hit.strength > 4.5);
            }
        }
    }

    fn impact(&mut self, car: &Car, hit: Impact, shards: bool) {
        let velocity = vec3(car.velocity.x, 0.0, car.velocity.y) * 0.25;
        for _ in 0..(3.0 + hit.strength * 1.6).clamp(3.0, 26.0) as usize {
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
        self.spawn(
            hit.position,
            Vec3::Y,
            variant(DUST, 8),
            Motion::Drift,
            Color::new(0.68, 0.61, 0.54, 0.42),
            0.23,
            1.7,
            0.86,
        );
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
        if hit.strength < 12.0 || local.y < 0.85 {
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
            Weather::Clear => return,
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

pub(super) fn window_zone(point: Vec3) -> usize {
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

const VERTEX: &str = r#"#version 100
attribute vec3 position;
attribute vec2 texcoord;
attribute vec4 color0;
attribute vec4 normal;
uniform mat4 Model;
uniform mat4 Projection;
varying vec2 uv;
varying vec4 tint;
varying float glow;
varying float ground_tint;
void main() {
    gl_Position = Projection * Model * vec4(position, 1.0);
    uv = texcoord;
    tint = color0 / 255.0;
    glow = normal.x;
    ground_tint = normal.y;
}"#;

const FRAGMENT: &str = r#"#version 100
precision mediump float;
uniform sampler2D Texture;
varying vec2 uv;
varying vec4 tint;
varying float glow;
varying float ground_tint;
void main() {
    vec4 stamp = texture2D(Texture, uv);
    if (ground_tint > 0.5) {
        // Retain the stamp's relief without multiplying in its original brown hue.
        stamp.rgb = vec3(dot(stamp.rgb, vec3(0.2126, 0.7152, 0.0722)));
    }
    float alpha = tint.a * stamp.a;
    if (glow > 0.5) {
        vec3 light = stamp.rgb * tint.rgb * alpha;
        if (max(light.r, max(light.g, light.b)) < 0.004) discard;
        gl_FragColor = vec4(light, 0.0);
    } else {
        if (alpha < 0.006) discard;
        gl_FragColor = vec4(stamp.rgb * tint.rgb * alpha, alpha);
    }
}"#;

pub(super) struct EffectsRenderer {
    material: Material,
    mesh: Mesh,
    uv: Vec<Rect>,
    order: Vec<(usize, f32)>,
}

fn stamps(entries: &BTreeMap<&str, &[u8]>) -> Result<(Vec<u8>, Vec<Rect>)> {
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
            // These PC DDS files store coverage in RGB and have fully opaque alpha.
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
        let texture = Texture2D::from_rgba8(
            (COLUMNS * CELL) as u16,
            (FILES.len().div_ceil(COLUMNS) * CELL) as u16,
            &pixels,
        );
        texture.set_filter(FilterMode::Linear);
        let material = load_material(
            ShaderSource::Glsl {
                vertex: VERTEX,
                fragment: FRAGMENT,
            },
            MaterialParams {
                pipeline_params: PipelineParams {
                    depth_test: Comparison::LessOrEqual,
                    // Miniquad's OpenGL backend couples depth testing to depth_write.
                    // Submit translucent billboards back to front after opaque geometry.
                    depth_write: true,
                    color_blend: Some(BlendState::new(
                        Equation::Add,
                        BlendFactor::One,
                        BlendFactor::OneMinusValue(BlendValue::SourceAlpha),
                    )),
                    ..Default::default()
                },
                ..Default::default()
            },
        )?;
        Ok(Self {
            material,
            mesh: Mesh {
                vertices: Vec::with_capacity(MAX_PARTICLES * 4),
                indices: Vec::with_capacity(MAX_PARTICLES * 6),
                texture: Some(texture),
            },
            uv,
            order: Vec::with_capacity(MAX_PARTICLES),
        })
    }

    pub fn draw_marks(&mut self, effects: &Effects, eye: Vec3) {
        for (i, mark) in effects.marks.iter().enumerate() {
            if mark.end.left.distance_squared(eye) > 120.0_f32.powi(2) {
                continue;
            }
            let decay = ((i + 1) as f32 / 160.0).min(1.0);
            let snow = surface(mark.end.surface) == Surface::Snow;
            let color = |opacity| {
                let shade = if snow { 0.53 } else { 0.18 };
                Color::new(shade, shade, shade, opacity * decay)
            };
            let ends = [color(mark.start.opacity), color(mark.end.opacity)];
            self.quad(
                [
                    mark.start.left,
                    mark.start.right,
                    mark.end.right,
                    mark.end.left,
                ],
                [ends[0], ends[0], ends[1], ends[1]],
                SKID + usize::from(snow),
                false,
                false,
            );
        }
        self.submit();
    }

    pub fn draw(
        &mut self,
        effects: &Effects,
        pose: CarPose,
        eye: Vec3,
        forward: Vec3,
        fraction: f32,
    ) -> usize {
        self.order.clear();
        let position = |p: &Particle| {
            let local = p.previous.lerp(p.position, fraction);
            if p.motion == Motion::BodySplash {
                pose.position + pose.rotation * local
            } else {
                local
            }
        };
        self.order
            .extend(effects.particles.iter().enumerate().filter_map(|(i, p)| {
                let delta = position(p) - eye;
                (delta.length_squared() < 145.0_f32.powi(2) && delta.dot(forward) > 0.07)
                    .then_some((i, delta.dot(forward)))
            }));
        self.order
            .sort_unstable_by(|a, b| b.1.total_cmp(&a.1).then_with(|| a.0.cmp(&b.0)));
        for i in 0..self.order.len() {
            let particle = &effects.particles[self.order[i].0];
            let position = position(particle);
            let facing = (eye - position).normalize_or_zero();
            let size = particle.rendered_size();
            let (right, up) = if particle.motion == Motion::BodySplash {
                (
                    pose.rotation * Vec3::X * size,
                    pose.rotation * Vec3::Z * size,
                )
            } else if particle.motion == Motion::Ground {
                (Vec3::X * size, Vec3::Z * size)
            } else {
                let right = Vec3::Y.cross(facing).try_normalize().unwrap_or(Vec3::X);
                let up = facing.cross(right);
                if particle.motion == Motion::Streak {
                    (right * size * 0.34, (up - right * 0.1) * size * 2.1)
                } else if particle.motion == Motion::DustWake {
                    (right * size * particle.dust_width_scale(), up * size)
                } else {
                    let (sin, cos) = (particle.spin * particle.age).sin_cos();
                    (
                        (right * cos + up * sin) * size,
                        (up * cos - right * sin) * size,
                    )
                }
            };
            let color = Color {
                a: particle.opacity(),
                ..particle.color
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
                particle.motion == Motion::Light,
                particle.ground_tint,
            );
        }
        self.submit();
        self.order.len()
    }

    fn quad(
        &mut self,
        points: [Vec3; 4],
        colors: [Color; 4],
        texture: usize,
        light: bool,
        ground_tint: bool,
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
            vertex.normal.x = f32::from(light);
            vertex.normal.y = f32::from(ground_tint);
            self.mesh.vertices.push(vertex);
        }
        self.mesh
            .indices
            .extend([base, base + 1, base + 2, base, base + 2, base + 3]);
    }

    fn submit(&mut self) {
        if !self.mesh.indices.is_empty() {
            gl_use_material(&self.material);
            draw_mesh(&self.mesh);
            gl_use_default_material();
            self.mesh.vertices.clear();
            self.mesh.indices.clear();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
        assert!(effects.marks.is_empty());
        effects.particles.clear();
        car.suspension_contacts
            .iter_mut()
            .for_each(|wheel| wheel.tire_load = 0.0);
        for _ in 0..12 {
            effects.tick(&car, &terrain, car.position, true, None);
        }
        assert!(effects.particles.is_empty());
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
        let (_, _, effects) = roll(MUD, SNOW_BANK, Weather::Snow(0.8));
        assert!(
            effects
                .particles
                .iter()
                .any(|p| p.texture < SNOW_CLOUD && p.color.g < 0.35)
        );
        assert!(effects.particles.iter().any(|p| p.texture == SNOW_CLOUD));
        assert!(effects.particles.iter().any(|p| p.motion == Motion::Flake));
        let (_, _, effects) = roll(ASPHALT, 26, Weather::Rain(0.8));
        assert!(effects.particles.iter().any(|p| p.texture == SPRAY));
        assert!(effects.particles.iter().any(|p| p.motion == Motion::Streak));
        assert!(effects.particles.iter().any(|p| p.motion == Motion::Ground));
        assert_eq!(Weather::from_menu(6, false), Weather::Rain(1.0));
        assert_eq!(Weather::from_menu(8, false), Weather::Snow(0.72));
    }

    #[test]
    fn wheel_particles_keep_the_mean_texture_color_of_their_contact() {
        use super::super::{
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
        assert!(
            effects
                .particles
                .iter()
                .any(|p| p.motion == Motion::Drift && p.color.a < 1.0)
        );
        let mut sides = [0; 2];
        for particle in &effects.particles {
            assert!(particle.ground_tint);
            let expected = if particle.position.x > 0.0 {
                sides[0] += 1;
                [200, 80, 20]
            } else {
                sides[1] += 1;
                [30, 140, 60]
            };
            for (actual, expected) in [particle.color.r, particle.color.g, particle.color.b]
                .into_iter()
                .zip(expected)
            {
                assert!((actual - expected as f32 / 255.0).abs() < 0.00001);
            }
        }
        assert!(sides.into_iter().all(|count| count > 0));
        let retained: Vec<_> = effects.particles.iter().map(|p| p.color).collect();
        terrain.ground_colors = GroundColors::default();
        effects.wheel_effects(&car, &terrain);
        assert!(
            effects
                .particles
                .iter()
                .zip(retained)
                .all(|(p, color)| p.color == color)
        );
    }

    #[test]
    fn finland_scales_both_wheel_gravel_emitters() {
        for (stage, min_scale, max_scale, dust_motion) in [
            (Some(Stage::Finland), 0.175, 0.525, Motion::DustWake),
            (Some(Stage::Sweden), 1.0, 1.0, Motion::Drift),
            (None, 1.0, 1.0, Motion::Drift),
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

                let [chip, dust, grains @ ..] = effects.particles.as_slice() else {
                    panic!("Expected a chip, a dust cloud and lifted gravel");
                };
                assert_eq!(chip.motion, Motion::Chip);
                assert!((0.019 * min_scale..=0.073 * max_scale).contains(&chip.size));
                assert_eq!(dust.motion, dust_motion);
                assert_eq!(dust.size, 0.24);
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
    fn finland_dust_wake_settles_spreads_and_fades_to_zero() {
        let (terrain, car, _) = strip(13, 13);
        let mut effects = Effects::new(Weather::Clear, None, false, Some(Stage::Finland));
        effects.project(
            Surface::Gravel,
            13,
            0.0,
            Vec3::Y * 0.12,
            Vec3::Y,
            Vec3::Z * 20.0,
            Vec3::Z,
            0.0,
            WheelProjection::Wake(0),
        );
        assert_eq!(effects.particles[0].life, 10.2);
        let mut advance_to = |age: f32| {
            while effects.particles[0].age < age {
                effects.tick(&car, &terrain, car.position, false, None);
            }
            let dust = &effects.particles[0];
            (
                dust.position.y,
                dust.velocity.y,
                dust.dust_width_scale(),
                dust.opacity(),
            )
        };
        let (height_early, _, width_early, opacity_early) = advance_to(1.4);
        let (height_mid, vertical_speed_mid, width_mid, opacity_mid) = advance_to(1.9);
        let (height_late, vertical_speed_late, width_late, _) = advance_to(3.3);
        assert!(height_early > height_mid && height_mid > height_late);
        assert!(height_late >= 0.10);
        assert!(vertical_speed_mid < 0.0 && vertical_speed_late < vertical_speed_mid);
        assert!(width_early < width_mid && width_mid < width_late);
        assert!(opacity_early > opacity_mid);
        let (_, _, _, opacity_at_4s) = advance_to(4.0);
        let (_, _, _, opacity_at_6s) = advance_to(6.0);
        let (_, _, _, opacity_at_8s) = advance_to(8.0);
        let (_, _, _, opacity_at_10s) = advance_to(10.0);
        assert!(opacity_at_4s > 0.15);
        assert!(opacity_at_4s - opacity_at_6s > opacity_at_6s - opacity_at_8s);
        assert!(opacity_at_6s - opacity_at_8s > opacity_at_8s - opacity_at_10s);
        assert!(opacity_at_10s > 0.0 && opacity_at_10s < 0.001);
        assert!(effects.particles[0].rendered_size() < 2.63);
        for _ in 0..30 {
            effects.tick(&car, &terrain, car.position, false, None);
        }
        assert!(effects.particles.is_empty());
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
    fn sidewall_spray_follows_the_loaded_flank_and_decreases_with_wheelspin() {
        for (id, weather, texture) in [
            (13, Weather::Clear, GRAVEL..LEAF),
            (26, Weather::Clear, GRAVEL..LEAF),
            (21, Weather::Clear, LEAF..SPRAY),
            (MUD, Weather::Clear, GRAVEL..LEAF),
            (PACKED_SNOW, Weather::Clear, SNOW_SPRAY..SNOW_SPRAY + 1),
            (ICE, Weather::Clear, FLAKE..SPARK),
            (ASPHALT, Weather::Clear, DUST..SNOW_CLOUD),
            (ASPHALT, Weather::Rain(0.8), SPRAY..SPRAY + 1),
            (SHALLOW_WATER, Weather::Clear, SPRAY..SPRAY + 1),
            (DEEP_WATER, Weather::Clear, SPLASH..SPLASH + 1),
        ] {
            let (terrain, mut car, _) = strip(id, id);
            car.suspension_contacts[0].ground = terrain.ground(Vec2::ZERO, 0.0);
            car.suspension_contacts[0].patch_forward = Vec3::X;
            let mut emit = |lateral_speed: f32, tread_speed: f32, load: f32| {
                let contact = &mut car.suspension_contacts[0];
                contact.patch_velocity = Vec3::Z * lateral_speed;
                contact.tire_load = load;
                contact.tire.tread_speed = tread_speed;
                car.tire_contacts[0].slip_speed = tread_speed.hypot(lateral_speed);
                let mut effects = Effects::new(weather, None, false, None);
                for _ in 0..120 {
                    effects.wheel_effects(&car, &terrain);
                }
                effects
                    .particles
                    .into_iter()
                    .filter(|p| {
                        texture.contains(&p.texture)
                            && p.velocity.z * lateral_speed.signum() > 5.0
                            && p.velocity.z.abs() > p.velocity.x.abs()
                    })
                    .collect::<Vec<_>>()
            };
            let locked = emit(21.0, 0.0, 2400.0);
            let spinning = emit(21.0, 8.0, 2400.0);
            let fast_spin = emit(21.0, 30.0, 2400.0);
            assert!(
                locked.len() > spinning.len() && spinning.len() > fast_spin.len(),
                "surface {id}: locked {}, spinning {}, fast spin {}",
                locked.len(),
                spinning.len(),
                fast_spin.len(),
            );
            assert_eq!(locked.len(), emit(-21.0, 0.0, 2400.0).len(), "surface {id}");
            assert!(emit(21.0, 0.0, 0.0).is_empty());
            if id == 21 {
                assert!(
                    locked
                        .iter()
                        .all(|p| p.color.g > p.color.r && p.color.g > p.color.b)
                );
            }
        }
    }

    #[test]
    fn snow_wake_follows_travel_while_chips_follow_the_signed_tread() {
        let (terrain, mut car, _) = strip(SNOW_BANK, SNOW_BANK);
        let ground = terrain.ground(Vec2::ZERO, 0.0);
        car.suspension_contacts[0].ground = ground;
        car.suspension_contacts[0].patch_forward = Vec3::X;
        car.suspension_contacts[0].patch_velocity = Vec3::Z * 21.0;
        car.tire_contacts[0].slip_speed = 9.0;
        let emit = |car: &mut Car, load, tread_speed| {
            car.suspension_contacts[0].tire_load = load;
            car.suspension_contacts[0].tire.tread_speed = tread_speed;
            let mut effects = Effects::new(Weather::Clear, None, false, None);
            for _ in 0..24 {
                effects.wheel_effects(car, &terrain);
            }
            effects.particles
        };
        let forward = emit(&mut car, 2400.0, 24.0);
        let reverse = emit(&mut car, 2400.0, -24.0);
        let count_chips = |particles: &[Particle]| {
            particles
                .iter()
                .filter(|p| p.motion == Motion::Chip)
                .count()
        };
        assert_eq!(count_chips(&forward), count_chips(&reverse));
        assert!(count_chips(&forward) > count_chips(&emit(&mut car, 800.0, 24.0)));
        assert!(count_chips(&forward) > count_chips(&emit(&mut car, 2400.0, 4.0)));
        assert!(emit(&mut car, 0.0, 24.0).is_empty());
        for (particles, sign) in [(&forward, -1.0), (&reverse, 1.0)] {
            let clouds = particles
                .iter()
                .filter(|p| p.motion == Motion::Drift)
                .count();
            let fine = particles
                .iter()
                .filter(|p| p.motion == Motion::Bounce)
                .count();
            assert!(clouds > 0);
            assert_eq!(fine, 4 * clouds);
            for p in particles {
                match p.motion {
                    Motion::Drift | Motion::Bounce => assert!(p.velocity.z > 0.0),
                    Motion::Chip => assert!(p.velocity.x * sign > 2.0 * p.velocity.z.abs()),
                    _ => unreachable!(),
                }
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
        car.velocity = vec2(0.0, 40.0);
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
            pan: -1.0,
        };
        for _ in 0..2 {
            effects.impact(&car, hit, true);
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
