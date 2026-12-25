use std::{
    sync::{
        Arc, Condvar, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

use audionimbus as steam;
use glam::{Vec2, Vec3, vec2, vec3};

use super::super::{
    obstacles::{AcousticMaterial, Obstacles},
    terrain::{self, Terrain},
};
use crate::Result;

pub(in crate::drive) const SOURCES: usize = 6;
const DIFFUSE_SOURCES: usize = 2; // Engine and exhaust, ahead of the four tires.
const REFLECTION_RAYS: u32 = 2048;
const DIFFUSE_SAMPLES: u32 = 128;
const REFLECTION_BOUNCES: u32 = 12;
const REFLECTION_GAIN: f32 = 3.591_472; // +6 dB over the previous 1.8 gain.
const AMBISONICS_ORDER: u32 = 2;
const BLOCK: usize = 256;
const SPEED_OF_SOUND: f32 = 343.0;
const REFERENCE_DISTANCE: f32 = 25.0;
const MAX_DELAY: f32 = 4.0;
const IR_DURATION: f32 = 1.6;
const IR_CHANNELS: usize = ((AMBISONICS_ORDER + 1) * (AMBISONICS_ORDER + 1)) as usize;
const OUTDOOR_DECAY: f32 = 3.2; // Low-frequency RT60, in seconds.
const TICK: Duration = Duration::from_millis(33);

fn steam_decimation(rate: f32) -> (usize, u32) {
    let hz = rate.round().max(1.0) as u32;
    let factor = ((hz + 48_000 - 1) / 48_000).max(1) as usize;
    (factor, (hz / factor as u32).max(24_000))
}

pub(in crate::drive) fn binaural_enabled(setting: bool) -> bool {
    match std::env::var("CMR2_BINAURAL").ok().as_deref() {
        Some("1" | "true" | "TRUE" | "on" | "ON") => true,
        Some("0" | "false" | "FALSE" | "off" | "OFF") => false,
        _ => setting,
    }
}

#[derive(Clone)]
pub(in crate::drive) struct Geometry {
    vertices: Arc<[steam::Point]>,
    triangles: Arc<[steam::Triangle]>,
    materials: Arc<[usize]>,
}

const MATERIALS: [steam::Material; 10] = [
    // 0: Gravel
    steam::Material {
        scattering: 0.45,
        ..steam::Material::GRAVEL
    },
    // 1: Grass / mud / soft earth
    steam::Material {
        absorption: [0.45, 0.70, 0.86],
        scattering: 0.65,
        transmission: [0.10, 0.04, 0.02],
    },
    // 2: Asphalt
    steam::Material {
        absorption: [0.05, 0.08, 0.12],
        scattering: 0.15,
        transmission: [0.015, 0.002, 0.001],
    },
    // 3: Snow
    steam::Material {
        absorption: [0.45, 0.75, 0.90],
        scattering: 0.70,
        transmission: [0.08, 0.03, 0.01],
    },
    // 4: Ice / water
    steam::Material {
        absorption: [0.02, 0.03, 0.04],
        scattering: 0.05,
        transmission: [0.02, 0.01, 0.005],
    },
    // 5: Rock / cliff
    steam::Material {
        absorption: [0.04, 0.06, 0.09],
        scattering: 0.35,
        transmission: [0.01, 0.005, 0.002],
    },
    // 6: Wall / masonry / concrete obstacles
    steam::Material {
        scattering: 0.15,
        ..steam::Material::BRICK
    },
    // 7: Wood / tree trunks
    steam::Material {
        absorption: [0.12, 0.15, 0.18],
        scattering: 0.40,
        transmission: [0.08, 0.04, 0.02],
    },
    // 8: Foliage / hedges
    steam::Material {
        absorption: [0.25, 0.55, 0.75],
        scattering: 0.80,
        transmission: [0.65, 0.45, 0.25],
    },
    // 9: Generic fallback
    steam::Material {
        scattering: 0.45,
        ..steam::Material::GENERIC
    },
];

impl Geometry {
    pub fn new(terrain: &Terrain, obstacles: &Obstacles) -> Self {
        let (vertices, faces) = terrain.acoustic_mesh();
        let mut geom_vertices: Vec<steam::Point> = vertices.iter().copied().map(point).collect();
        let mut geom_triangles = Vec::new();
        let mut geom_materials = Vec::new();
        for (indices, surface) in faces {
            let [a, b, c] = indices.map(|i| vertices[i]);
            if (b - a).cross(c - a).length_squared() > 1e-8 {
                let material = match terrain::SurfaceKind::from_id(surface).acoustic_surface() {
                    terrain::AcousticSurface::Gravel => 0,
                    terrain::AcousticSurface::SoftEarth => 1,
                    terrain::AcousticSurface::Asphalt => 2,
                    terrain::AcousticSurface::Snow => 3,
                    terrain::AcousticSurface::IceWater => 4,
                    terrain::AcousticSurface::Rock => 5,
                    terrain::AcousticSurface::Generic => 9,
                };
                geom_triangles.push(steam::Triangle {
                    indices: indices.map(|i| i as i32),
                });
                geom_materials.push(material);
            }
        }
        for (face, kind) in obstacles.acoustic_faces() {
            let index = geom_vertices.len() as i32;
            geom_vertices.extend(face.map(point));
            geom_triangles.push(steam::Triangle::new(index, index + 1, index + 2));
            let material = match kind {
                AcousticMaterial::Wall => 6,
                AcousticMaterial::Wood => 7,
                AcousticMaterial::Foliage => 8,
            };
            geom_materials.push(material);
        }
        Self {
            vertices: Arc::from(geom_vertices),
            triangles: Arc::from(geom_triangles),
            materials: Arc::from(geom_materials),
        }
    }
}

#[derive(Clone, Copy)]
pub(in crate::drive) struct Pose {
    pub listener: Vec3,
    pub ahead: Vec3,
    pub up: Vec3,
    pub sources: [Vec3; SOURCES],
    pub exhaust_occlusion: f32,
    pub cut: u32,
    pub enabled: bool,
}

impl Pose {
    fn axes(self) -> (Vec3, Vec3, Vec3) {
        let ahead = self.ahead.try_normalize().unwrap_or(Vec3::NEG_Z);
        let right = ahead
            .cross(self.up)
            .try_normalize()
            .unwrap_or_else(|| ahead.any_orthonormal_vector());
        (right, right.cross(ahead), ahead)
    }

    fn listener_space(self) -> steam::CoordinateSystem {
        let (right, up, ahead) = self.axes();
        steam::CoordinateSystem {
            origin: point(self.listener),
            right: point(right),
            up: point(up),
            ahead: point(ahead),
        }
    }
}

fn point(v: Vec3) -> steam::Point {
    steam::Point::new(v.x, v.y, v.z)
}

type Reflections = steam::ReflectionEffectParams<steam::Convolution>;
type ReflectionPaths = [Reflections; SOURCES];

#[derive(Default)]
pub(super) struct Exchange {
    pub pose: Mutex<Option<Pose>>,
    paths: Mutex<Option<(u32, [[f32; 3]; SOURCES])>>,
    reflections: Mutex<Option<(u32, ReflectionPaths)>>,
}

impl Exchange {
    pub(super) fn clear_cached_outputs(&self) {
        *self.paths.lock().unwrap_or_else(|e| e.into_inner()) = None;
        *self.reflections.lock().unwrap_or_else(|e| e.into_inner()) = None;
    }
}

struct Simulation {
    simulator: steam::Simulator<
        steam::DefaultRayTracer,
        steam::Direct,
        steam::Reflections,
        (),
        steam::Convolution,
    >,
    sources: [steam::Source<steam::Direct, steam::Reflections, (), steam::Convolution>; SOURCES],
}

fn try_sources<T>(create: impl FnMut(usize) -> Result<T>) -> Result<[T; SOURCES]> {
    let items = (0..SOURCES).map(create).collect::<Result<Vec<_>>>()?;
    Ok(items
            .try_into()
            .ok()
            .expect("fixed-size array conversion must match SOURCE_COUNT"))
}

fn simulation_threads() -> u32 {
    thread::available_parallelism().map_or(2, |n| (n.get() / 2).clamp(2, 6)) as u32
}

impl Simulation {
    fn new(
        context: &steam::Context,
        geometry: Geometry,
        settings: &steam::AudioSettings,
    ) -> Result<Self> {
        let mut scene = steam::Scene::try_new(context)?;
        let mesh = steam::StaticMesh::try_new(
            &scene,
            &steam::StaticMeshSettings {
                vertices: &geometry.vertices,
                triangles: &geometry.triangles,
                material_indices: &geometry.materials,
                materials: &MATERIALS,
            },
        )?;
        scene.add_static_mesh(mesh);
        scene.commit();
        let mut simulator = steam::Simulator::try_new(
            context,
            &steam::SimulationSettings::new(settings)
                .with_direct(steam::DirectSimulationSettings::default())
                .with_reflections(steam::ConvolutionSettings {
                    max_num_rays: REFLECTION_RAYS,
                    num_diffuse_samples: DIFFUSE_SAMPLES,
                    max_duration: IR_DURATION,
                    max_num_sources: SOURCES as u32,
                    num_threads: simulation_threads(),
                    max_order: AMBISONICS_ORDER,
                }),
        )?;
        simulator.set_scene(&scene);
        let sources = try_sources(|_| Ok(steam::Source::try_new(&simulator)?))?;
        for source in &sources {
            simulator.add_source(source);
        }
        simulator.commit();
        Ok(Self { simulator, sources })
    }

    fn step(
        &self,
        pose: Pose,
        reflect: bool,
    ) -> Result<([[f32; 3]; SOURCES], Option<ReflectionPaths>)> {
        let shared = steam::SimulationSharedInputs::new(pose.listener_space())
            .with_direct()
            .with_reflections(steam::ReflectionsSharedInputs {
                num_rays: REFLECTION_RAYS,
                num_bounces: REFLECTION_BOUNCES,
                duration: IR_DURATION,
                order: AMBISONICS_ORDER,
                irradiance_min_distance: 1.0,
            });
        self.simulator.set_shared_inputs(&shared)?;
        let direct = steam::DirectSimulationParameters::new()
            .with_air_absorption(steam::AirAbsorptionModel::default())
            .with_occlusion(
                steam::Occlusion::new(steam::OcclusionAlgorithm::Volumetric {
                    radius: 0.65,
                    num_occlusion_samples: 16,
                })
                .with_transmission(steam::TransmissionParameters {
                    num_transmission_rays: 3,
                }),
            );
        for (emitter, position) in self.sources.iter().zip(pose.sources) {
            let source = steam::CoordinateSystem {
                origin: point(position),
                ahead: point(Vec3::NEG_Z),
                ..Default::default()
            };
            emitter.set_inputs(&steam::SimulationInputs {
                source,
                parameters: steam::SimulationParameters::new()
                    .with_direct(direct.clone())
                    .with_reflections(steam::ConvolutionParameters::default()),
            })?;
        }
        self.simulator.run_direct();
        let mut bands = [[1.0; 3]; SOURCES];
        for (index, gains) in bands.iter_mut().enumerate() {
            let output = self.sources[index].get_direct_outputs()?;
            *gains = direct_gains(output, pose.listener.distance(pose.sources[index]));
            if index == 1 && pose.exhaust_occlusion > 0.0 {
                *gains = apply_exhaust_occlusion(*gains, pose.exhaust_occlusion);
            }
        }
        let reflections = if reflect {
            self.simulator.run_reflections()?;
            Some(try_sources(|index| {
                Ok(self.sources[index].get_reflections_outputs()?)
            })?)
        } else {
            None
        };
        Ok((bands, reflections))
    }
}

fn distance_gain(distance: f32) -> f32 {
    // A smooth near-field transition with inverse-distance spreading in the far field.
    let spread = REFERENCE_DISTANCE / distance.hypot(REFERENCE_DISTANCE);
    let limit = (MAX_DELAY * SPEED_OF_SOUND - distance) / (0.15 * MAX_DELAY * SPEED_OF_SOUND);
    spread * limit.clamp(0.0, 1.0)
}

fn diffuse_gain(distance: f32) -> f32 {
    // Keep the close chase mix focused. At distance, the diffuse field takes
    // a larger share of the mix while still fading with propagation distance.
    let beyond_chase = (distance - 6.0).max(0.0);
    distance_gain(distance) * (0.18 + 0.85 * beyond_chase / (beyond_chase + 32.0))
}

fn direct_gains(output: steam::DirectEffectParams, distance: f32) -> [f32; 3] {
    let distance = distance_gain(distance);
    let visible = output.occlusion.unwrap_or(1.0);
    let air = output.air_absorption.map_or([1.0; 3], |v| v.0);
    let transmission = match output.transmission {
        Some(
            steam::Transmission::FrequencyDependent(v)
            | steam::Transmission::FrequencyIndependent(v),
        ) => v.0,
        None => [0.0; 3],
    };
    // Leave a small amount of low-frequency leakage around obstacles.
    let leakage = [0.28, 0.09, 0.025];
    std::array::from_fn(|i| {
        distance * air[i] * (visible + (1.0 - visible) * transmission[i].max(leakage[i]))
    })
}

fn apply_exhaust_occlusion(gains: [f32; 3], occlusion: f32) -> [f32; 3] {
    let occ = occlusion.clamp(0.0, 1.0);
    [
        gains[0] * (1.0 - occ * 0.35),
        gains[1] * (1.0 - occ * 0.72),
        gains[2] * (1.0 - occ * 0.90),
    ]
}

struct Worker {
    stop: Arc<AtomicBool>,
    task: Option<JoinHandle<()>>,
}

impl Worker {
    fn start(simulation: Simulation, exchange: Arc<Exchange>) -> Result<Self> {
        let stop = Arc::new(AtomicBool::new(false));
        let stopped = stop.clone();
        let task = thread::Builder::new()
            .name("cmr2-acoustics".into())
            .spawn(move || {
                let mut last_reflection = None;
                let mut logged = false;
                while !stopped.load(Ordering::Relaxed) {
                    let start = Instant::now();
                    let pose = *exchange.pose.lock().unwrap_or_else(|e| e.into_inner());
                    if let Some(pose) = pose.filter(|pose| pose.enabled) {
                        let reflect = last_reflection.is_none_or(|(cut, time): (u32, Instant)| {
                            cut != pose.cut || start.duration_since(time) >= 2 * TICK
                        });
                        match simulation.step(pose, reflect) {
                            Ok((bands, reflections)) => {
                                *exchange.paths.lock().unwrap_or_else(|e| e.into_inner()) = Some((pose.cut, bands));
                                if let Some(reflections) = reflections {
                                    *exchange.reflections.lock().unwrap_or_else(|e| e.into_inner()) =
                                        Some((pose.cut, reflections));
                                    last_reflection = Some((pose.cut, start));
                                }
                            }
                            Err(error) if !logged => {
                                eprintln!("Simulation Steam Audio : {error}");
                                logged = true;
                            }
                            Err(_) => {}
                        }
                    }
                    thread::park_timeout(TICK.saturating_sub(start.elapsed()));
                }
                exchange.clear_cached_outputs();
            })?;
        Ok(Self {
            stop,
            task: Some(task),
        })
    }
}

impl Drop for Worker {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(task) = self.task.take() {
            task.thread().unpark();
            let _ = task.join();
        }
    }
}

struct Voice {
    history: Vec<f32>,
    cursor: usize,
    valid: usize,
    delay: f32,
    target_delay: f32,
    bands: [f32; 3],
    filtered: [f32; 2],
    pan: [f32; 8],
    target_pan: [f32; 8],
}

impl Voice {
    fn new(rate: f32) -> Self {
        Self {
            history: vec![0.0; (MAX_DELAY * rate).ceil() as usize + 2],
            cursor: 0,
            valid: 0,
            delay: 0.0,
            target_delay: 0.0,
            bands: [1.0; 3],
            filtered: [0.0; 2],
            pan: [0.0; 8],
            target_pan: [0.0; 8],
        }
    }

    fn propagate(&mut self, input: f32, smooth: f32) -> f32 {
        self.delay += (self.target_delay - self.delay) * smooth;
        let whole = self.delay as usize;
        let fraction = self.delay - whole as f32;
        let len = self.history.len();
        self.history[self.cursor] = input;
        self.valid = (self.valid + 1).min(len);
        let tap = |lag| {
            if lag < self.valid {
                self.history[(self.cursor + len - lag) % len]
            } else {
                0.0
            }
        };
        let sample = tap(whole) * (1.0 - fraction) + tap(whole + 1) * fraction;
        self.cursor = (self.cursor + 1) % len;
        sample
    }

    fn filter(&mut self, sample: f32, gains: [f32; 3], smooth: f32, filters: [f32; 2]) -> f32 {
        for (filtered, coeff) in self.filtered.iter_mut().zip(filters) {
            *filtered += (sample - *filtered) * coeff;
        }
        for (gain, target) in self.bands.iter_mut().zip(gains) {
            *gain += (target - *gain) * smooth;
        }
        let [low, high] = self.filtered;
        self.bands[0] * low + self.bands[1] * (high - low) + self.bands[2] * (sample - high)
    }
}

struct Diffuse {
    early: EarlyReflections,
    gain: f32,
    target_gain: f32,
    late_send: f32,
}

impl Diffuse {
    fn new(rate: f32) -> Self {
        Self {
            early: EarlyReflections::new(rate, 1_200.0),
            gain: 0.0,
            target_gain: 0.0,
            late_send: 0.0,
        }
    }

    fn reset(&mut self) {
        self.early.reset();
        self.gain = 0.0;
    }

    fn sample(&mut self, arrived: f32, smooth: f32) -> [f32; 2] {
        self.gain += (self.target_gain - self.gain) * smooth;
        self.early.sample(arrived).map(|value| value * self.gain)
    }
}

struct EarlyReflections {
    history: Vec<f32>,
    cursor: usize,
    delays: [usize; 8],
    filtered: f32,
    filter: f32,
}

impl EarlyReflections {
    fn new(rate: f32, cutoff: f32) -> Self {
        let delays = [0.031, 0.043, 0.059, 0.079, 0.101, 0.127, 0.157, 0.191]
            .map(|seconds| (seconds * rate).round() as usize);
        Self {
            history: vec![0.0; delays[7] + 1],
            cursor: 0,
            delays,
            filtered: 0.0,
            filter: 1.0 - (-std::f32::consts::TAU * cutoff / rate).exp(),
        }
    }

    fn reset(&mut self) {
        self.history.fill(0.0);
        self.cursor = 0;
        self.filtered = 0.0;
    }

    fn sample(&mut self, arrived: f32) -> [f32; 2] {
        let arrived = if arrived.is_finite() { arrived } else { 0.0 };
        self.filtered += (arrived - self.filtered) * self.filter;
        self.history[self.cursor] = self.filtered;
        let len = self.history.len();
        let mut field = [0.0; 2];
        // Alternating taps decorrelate the sides, and later paths carry less energy.
        let weights = [0.56, 0.56, 0.42, 0.42, 0.27, 0.27, 0.16, 0.16];
        for (i, (delay, weight)) in self.delays.into_iter().zip(weights).enumerate() {
            let index = (self.cursor + len - delay) % len;
            field[i % 2] += self.history[index] * weight;
        }
        self.cursor = (self.cursor + 1) % len;
        field
    }
}

struct LateReflections {
    lines: [ReflectionDelay; 4],
    damping: f32,
}

struct ReflectionDelay {
    history: Vec<f32>,
    cursor: usize,
    filtered: f32,
    feedback: f32,
}

impl LateReflections {
    fn new(rate: f32) -> Self {
        Self {
            lines: [0.071, 0.103, 0.149, 0.193].map(|seconds| ReflectionDelay {
                history: vec![0.0; (seconds * rate).round() as usize],
                cursor: 0,
                filtered: 0.0,
                feedback: 10.0_f32.powf(-3.0 * seconds / OUTDOOR_DECAY),
            }),
            damping: 1.0 - (-std::f32::consts::TAU * 2_400.0 / rate).exp(),
        }
    }

    fn reset(&mut self) {
        for line in &mut self.lines {
            line.history.fill(0.0);
            line.cursor = 0;
            line.filtered = 0.0;
        }
    }

    fn sample(&mut self, [left, right]: [f32; 2]) -> [f32; 2] {
        let left = if left.is_finite() { left } else { 0.0 };
        let right = if right.is_finite() { right } else { 0.0 };
        let [a, b, c, d] = self.lines.each_mut().map(|line| {
            let returned = line.history[line.cursor];
            let returned = if returned.is_finite() { returned } else { 0.0 };
            line.filtered += (returned - line.filtered) * self.damping;
            if !line.filtered.is_finite() {
                line.filtered = 0.0;
            }
            line.filtered
        });
        // The orthogonal feedback matrix redistributes energy between paths.
        // The line gains control the decay, and the damping shortens it in the highs.
        let feedback = [a + b + c + d, a - b + c - d, a + b - c - d, a - b - c + d];
        let drive = [left, right, left, -right];
        for ((line, reflected), input) in self.lines.iter_mut().zip(feedback).zip(drive) {
            let next = input + 0.5 * reflected * line.feedback;
            line.history[line.cursor] = if next.is_finite() {
                next
            } else {
                line.filtered = 0.0;
                0.0
            };
            line.cursor += 1;
            if line.cursor == line.history.len() {
                line.cursor = 0;
            }
        }
        let out_l = 0.5 * (a + c);
        let out_r = 0.5 * (b - d);
        [
            if out_l.is_finite() { out_l } else { 0.0 },
            if out_r.is_finite() { out_r } else { 0.0 },
        ]
    }
}

struct DirectBinaural {
    effect: steam::BinauralEffect,
    hrtf: steam::Hrtf,
    direction: steam::Direction,
    input: Vec<f32>,
    output: Vec<f32>,
    phase_offset: usize,
    cursor: usize,
}

impl DirectBinaural {
    fn new(
        context: &steam::Context,
        settings: &steam::AudioSettings,
        hrtf: &steam::Hrtf,
        phase_offset: usize,
    ) -> Result<Self> {
        let phase_offset = phase_offset % BLOCK;
        Ok(Self {
            effect: steam::BinauralEffect::try_new(
                context,
                settings,
                &steam::BinauralEffectSettings { hrtf: hrtf.clone() },
            )?,
            hrtf: hrtf.clone(),
            direction: point(Vec3::NEG_Z),
            input: vec![0.0; BLOCK],
            output: vec![0.0; 2 * BLOCK],
            phase_offset,
            cursor: phase_offset,
        })
    }

    fn reset(&mut self) {
        self.effect.reset();
        self.input.fill(0.0);
        self.output.fill(0.0);
        self.cursor = self.phase_offset;
    }

    fn sample(&mut self, sample: f32, out: &mut [f32; 8]) {
        out[0] += self.output[self.cursor];
        out[1] += self.output[BLOCK + self.cursor];
        self.input[self.cursor] = sample;
        self.cursor += 1;
        if self.cursor == BLOCK {
            self.cursor = 0;
            if self.render_block().is_err() {
                self.output.fill(0.0);
            }
        }
    }

    fn render_block(&mut self) -> Result<()> {
        let input = steam::AudioBufferRef::try_new(&self.input, 1)?;
        self.effect.apply(
            &steam::BinauralEffectParams {
                direction: self.direction,
                interpolation: steam::HrtfInterpolation::Bilinear,
                spatial_blend: 1.0,
                hrtf: self.hrtf.clone(),
                peak_delays: None,
            },
            &input,
            &mut steam::AudioBufferMut::try_new(&mut self.output, 2)?,
        )?;
        Ok(())
    }
}

enum WetDecoder {
    Panning(steam::AmbisonicsPanningEffect),
    Binaural {
        effect: steam::AmbisonicsBinauralEffect,
        hrtf: steam::Hrtf,
    },
}

struct WetBus {
    reflections: [steam::ReflectionEffect<steam::Convolution>; SOURCES],
    mixer: steam::ReflectionMixer<steam::Convolution>,
    rotation: steam::AmbisonicsRotationEffect,
    decoder: WetDecoder,
    params: [Option<Reflections>; SOURCES],
    inputs: [Vec<f32>; SOURCES],
    scratch: Vec<f32>,
    field: Vec<f32>,
    rotated: Vec<f32>,
    speakers: Vec<f32>,
    channel_map: [Option<usize>; 8],
    count: usize,
    cursor: usize,
}

impl WetBus {
    fn new(
        context: &steam::Context,
        settings: &steam::AudioSettings,
        layout: &Layout,
        hrtf: Option<&steam::Hrtf>,
    ) -> Result<Self> {
        let (channel_map, count, decoder) = if let Some(hrtf) = hrtf {
            let mut channel_map = [None; 8];
            channel_map[0] = Some(0);
            channel_map[1] = Some(1);
            let effect = steam::AmbisonicsBinauralEffect::try_new(
                context,
                settings,
                &steam::AmbisonicsBinauralEffectSettings {
                    hrtf: hrtf.clone(),
                    max_order: AMBISONICS_ORDER,
                },
            )?;
            (
                channel_map,
                2,
                WetDecoder::Binaural {
                    effect,
                    hrtf: hrtf.clone(),
                },
            )
        } else {
            let mut channel_map = [None; 8];
            let mut speaker_directions = Vec::new();
            for (slot, direction) in channel_map.iter_mut().zip(layout.directions) {
                if let Some(direction) = direction {
                    *slot = Some(speaker_directions.len());
                    speaker_directions.push(point(vec3(direction.x, 0.0, -direction.y)));
                }
            }
            let count = speaker_directions.len();
            let speaker_layout = match count {
                1 => steam::SpeakerLayout::Mono,
                2 if layout.stereo => steam::SpeakerLayout::Stereo,
                _ => steam::SpeakerLayout::Custom { speaker_directions },
            };
            let panning = steam::AmbisonicsPanningEffect::try_new(
                context,
                settings,
                &steam::AmbisonicsPanningEffectSettings {
                    speaker_layout,
                    max_order: AMBISONICS_ORDER,
                },
            )?;
            (channel_map, count, WetDecoder::Panning(panning))
        };
        let reflection_settings = steam::ReflectionEffectSettings {
            impulse_response_size: (settings.sampling_rate as f32 * IR_DURATION).ceil() as u32,
            num_channels: IR_CHANNELS as u32,
        };
        let reflections =
            try_sources(|_| Ok(steam::ReflectionEffect::try_new(context, settings, &reflection_settings)?))?;
        let mixer = steam::ReflectionMixer::try_new(context, settings, &reflection_settings)?;
        Ok(Self {
            reflections,
            mixer,
            rotation: steam::AmbisonicsRotationEffect::try_new(
                context,
                settings,
                &steam::AmbisonicsRotationEffectSettings {
                    max_order: AMBISONICS_ORDER,
                },
            )?,
            decoder,
            params: std::array::from_fn(|_| None),
            inputs: std::array::from_fn(|_| vec![0.0; BLOCK]),
            scratch: vec![0.0; IR_CHANNELS * BLOCK],
            field: vec![0.0; IR_CHANNELS * BLOCK],
            rotated: vec![0.0; IR_CHANNELS * BLOCK],
            speakers: vec![0.0; 8 * BLOCK],
            channel_map,
            count,
            cursor: 0,
        })
    }

    fn reset(&mut self) {
        self.params = std::array::from_fn(|_| None);
        for reflection in &mut self.reflections {
            reflection.reset();
        }
        self.mixer.reset();
        self.rotation.reset();
        match &mut self.decoder {
            WetDecoder::Panning(panning) => panning.reset(),
            WetDecoder::Binaural { effect, .. } => effect.reset(),
        }
        for input in &mut self.inputs {
            input.fill(0.0);
        }
        self.speakers.fill(0.0);
        self.cursor = 0;
    }

    fn set_params(&mut self, paths: ReflectionPaths) {
        for (slot, params) in self.params.iter_mut().zip(paths) {
            *slot = Some(params);
        }
    }

    fn sample(
        &mut self,
        inputs: [f32; SOURCES],
        listener: steam::CoordinateSystem,
        output: &mut [f32; 8],
    ) {
        for (value, channel) in output.iter_mut().zip(self.channel_map) {
            if let Some(channel) = channel {
                *value += REFLECTION_GAIN * self.speakers[channel * BLOCK + self.cursor];
            }
        }
        for (buffer, value) in self.inputs.iter_mut().zip(inputs) {
            buffer[self.cursor] = value;
        }
        self.cursor += 1;
        if self.cursor == BLOCK {
            self.cursor = 0;
            if self.render_block(listener).is_err() {
                self.speakers.fill(0.0);
            }
        }
    }

    fn render_block(&mut self, orientation: steam::CoordinateSystem) -> Result<()> {
        let mut active_params = None;
        for i in 0..SOURCES {
            if let Some(params) = &self.params[i] {
                let input = steam::AudioBufferRef::try_new(&self.inputs[i], 1)?;
                let mut scratch =
                    steam::AudioBufferMut::try_new(&mut self.scratch, IR_CHANNELS)?;
                self.reflections[i].apply_into_mixer(params, &input, &mut scratch, &self.mixer)?;
                active_params.get_or_insert(params);
            }
        }
        let Some(params) = active_params else {
            self.speakers.fill(0.0);
            return Ok(());
        };
        self.mixer.apply(
            params,
            &mut steam::AudioBufferMut::try_new(&mut self.field, IR_CHANNELS)?,
        )?;
        let field = steam::AudioBufferRef::try_new(&self.field, IR_CHANNELS)?;
        self.rotation.apply(
            &steam::AmbisonicsRotationEffectParams {
                orientation,
                order: AMBISONICS_ORDER,
            },
            &field,
            &mut steam::AudioBufferMut::try_new(&mut self.rotated, IR_CHANNELS)?,
        )?;
        let rotated = steam::AudioBufferRef::try_new(&self.rotated, IR_CHANNELS)?;
        let mut speakers = steam::AudioBufferMut::try_new(
            &mut self.speakers[..self.count * BLOCK],
            self.count,
        )?;
        match &mut self.decoder {
            WetDecoder::Panning(panning) => {
                panning.apply(
                    &steam::AmbisonicsPanningEffectParams {
                        order: AMBISONICS_ORDER,
                    },
                    &rotated,
                    &mut speakers,
                )?;
            }
            WetDecoder::Binaural { effect, hrtf } => {
                effect.apply(
                    &steam::AmbisonicsBinauralEffectParams {
                        hrtf: hrtf.clone(),
                        order: AMBISONICS_ORDER,
                    },
                    &rotated,
                    &mut speakers,
                )?;
            }
        }
        Ok(())
    }
}

fn async_convolution_enabled(speaker_count: usize) -> bool {
    if speaker_count > 8 {
        return true;
    }
    matches!(
        std::env::var("CMR2_ASYNC_CONVOLUTION").ok().as_deref(),
        Some("1" | "true" | "TRUE" | "on" | "ON")
    )
}

struct AsyncWetJob {
    inputs: [[f32; BLOCK]; SOURCES],
    listener: steam::CoordinateSystem,
    epoch: u64,
}

struct AsyncWetState {
    pending_job: Option<AsyncWetJob>,
    pending_params: Option<(u64, ReflectionPaths)>,
    reset_epoch: u64,
    completed: Option<(u64, Vec<f32>)>,
    stop: bool,
}

struct AsyncWetBus {
    channel_map: [Option<usize>; 8],
    count: usize,
    inputs: [[f32; BLOCK]; SOURCES],
    output: Vec<f32>,
    cursor: usize,
    epoch: u64,
    shared: Arc<(Mutex<AsyncWetState>, Condvar)>,
    task: Option<JoinHandle<()>>,
}

impl AsyncWetBus {
    fn start(mut wet: WetBus) -> Result<Self> {
        let channel_map = wet.channel_map;
        let count = wet.count;
        let shared = Arc::new((
            Mutex::new(AsyncWetState {
                pending_job: None,
                pending_params: None,
                reset_epoch: 0,
                completed: None,
                stop: false,
            }),
            Condvar::new(),
        ));
        let worker_shared = shared.clone();
        let task = thread::Builder::new()
            .name("cmr2-wet-dsp".into())
            .spawn(move || {
                let (lock, cvar) = &*worker_shared;
                let mut applied_reset = 0_u64;
                loop {
                    let (job, params, reset_to) = {
                        let mut state = lock.lock().unwrap_or_else(|e| e.into_inner());
                        while !state.stop
                            && state.pending_job.is_none()
                            && state.reset_epoch == applied_reset
                        {
                            state = cvar.wait(state).unwrap_or_else(|e| e.into_inner());
                        }
                        if state.stop {
                            break;
                        }
                        let reset_to = if state.reset_epoch != applied_reset {
                            Some(state.reset_epoch)
                        } else {
                            None
                        };
                        let params = state.pending_params.take();
                        let job = state.pending_job.take();
                        (job, params, reset_to)
                    };
                    if let Some(epoch) = reset_to {
                        wet.reset();
                        applied_reset = epoch;
                    }
                    if let Some((epoch, paths)) = params
                        && epoch == applied_reset
                    {
                        wet.set_params(paths);
                    }
                    if let Some(job) = job
                        && job.epoch == applied_reset
                    {
                        for (dst, src) in wet.inputs.iter_mut().zip(job.inputs) {
                            dst.copy_from_slice(&src);
                        }
                        if wet.render_block(job.listener).is_err() {
                            wet.speakers.fill(0.0);
                        }
                        let mut state = lock.lock().unwrap_or_else(|e| e.into_inner());
                        if state.reset_epoch == job.epoch {
                            state.completed = Some((job.epoch, wet.speakers.clone()));
                        }
                    }
                }
            })?;
        Ok(Self {
            channel_map,
            count,
            inputs: [[0.0; BLOCK]; SOURCES],
            output: vec![0.0; 8 * BLOCK],
            cursor: 0,
            epoch: 0,
            shared,
            task: Some(task),
        })
    }

    fn reset(&mut self) {
        self.epoch = self.epoch.wrapping_add(1);
        for input in &mut self.inputs {
            input.fill(0.0);
        }
        self.output.fill(0.0);
        self.cursor = 0;
        let (lock, cvar) = &*self.shared;
        if let Ok(mut state) = lock.lock() {
            state.reset_epoch = self.epoch;
            state.pending_job = None;
            state.pending_params = None;
            state.completed = None;
            cvar.notify_one();
        }
    }

    fn set_params(&mut self, paths: ReflectionPaths) {
        let (lock, cvar) = &*self.shared;
        if let Ok(mut state) = lock.try_lock() {
            state.pending_params = Some((self.epoch, paths));
            cvar.notify_one();
        }
    }

    fn sample(
        &mut self,
        inputs: [f32; SOURCES],
        listener: steam::CoordinateSystem,
        output: &mut [f32; 8],
    ) {
        for (value, channel) in output.iter_mut().zip(self.channel_map) {
            if let Some(channel) = channel {
                *value += REFLECTION_GAIN * self.output[channel * BLOCK + self.cursor];
            }
        }
        for (buffer, value) in self.inputs.iter_mut().zip(inputs) {
            buffer[self.cursor] = value;
        }
        self.cursor += 1;
        if self.cursor == BLOCK {
            self.cursor = 0;
            let (lock, cvar) = &*self.shared;
            if let Ok(mut state) = lock.try_lock() {
                if let Some((epoch, block)) = state.completed.take() {
                    if epoch == self.epoch {
                        self.output.copy_from_slice(&block);
                    } else {
                        self.output.fill(0.0);
                    }
                }
                state.pending_job = Some(AsyncWetJob {
                    inputs: self.inputs,
                    listener,
                    epoch: self.epoch,
                });
                cvar.notify_one();
            }
        }
    }
}

impl Drop for AsyncWetBus {
    fn drop(&mut self) {
        let (lock, cvar) = &*self.shared;
        if let Ok(mut state) = lock.lock() {
            state.stop = true;
            cvar.notify_one();
        }
        if let Some(task) = self.task.take() {
            let _ = task.join();
        }
    }
}

enum WetProcessor {
    Sync(Box<WetBus>),
    Async(AsyncWetBus),
}

impl WetProcessor {
    fn count(&self) -> usize {
        match self {
            Self::Sync(wet) => wet.count,
            Self::Async(wet) => wet.count,
        }
    }

    fn reset(&mut self) {
        match self {
            Self::Sync(wet) => wet.reset(),
            Self::Async(wet) => wet.reset(),
        }
    }

    fn set_params(&mut self, paths: ReflectionPaths) {
        match self {
            Self::Sync(wet) => wet.set_params(paths),
            Self::Async(wet) => wet.set_params(paths),
        }
    }

    fn sample(
        &mut self,
        inputs: [f32; SOURCES],
        listener: steam::CoordinateSystem,
        output: &mut [f32; 8],
    ) {
        match self {
            Self::Sync(wet) => wet.sample(inputs, listener, output),
            Self::Async(wet) => wet.sample(inputs, listener, output),
        }
    }
}

struct Layout {
    directions: [Option<Vec2>; 8],
    stereo: bool,
}

impl Layout {
    fn new(speakers: &[u32]) -> Self {
        let mut directions = [None; 8];
        let both_surround_pairs = speakers.contains(&0x10) && speakers.contains(&0x200);
        for (slot, speaker) in directions.iter_mut().zip(speakers) {
            let angle: f32 = match speaker {
                0x01 => -30.0,
                0x02 => 30.0,
                0x04 => 0.0,
                0x10 if both_surround_pairs => -150.0,
                0x20 if both_surround_pairs => 150.0,
                0x10 | 0x200 => -105.0,
                0x20 | 0x400 => 105.0,
                0x40 => -15.0,
                0x80 => 15.0,
                0x100 => 180.0,
                _ => continue,
            };
            let (sin, cos) = angle.to_radians().sin_cos();
            *slot = Some(vec2(sin, cos));
        }
        let stereo = directions.iter().flatten().count() == 2 && speakers.starts_with(&[1, 2]);
        Self { directions, stereo }
    }

    fn diffuse_pan(&self) -> [[f32; 2]; 8] {
        let gains = self.directions.map(|speaker| match speaker {
            Some(direction) if direction.x < -0.01 => [1.0, 0.0],
            Some(direction) if direction.x > 0.01 => [0.0, 1.0],
            Some(_) => [0.5, 0.5],
            None => [0.0, 0.0],
        });
        let power: f32 = gains
            .iter()
            .map(|[left, right]| left * left + right * right)
            .sum();
        let scale = (2.0 / power.max(1.0)).sqrt();
        gains.map(|pair| pair.map(|gain| gain * scale))
    }

    fn pan(&self, relative: Vec2) -> [f32; 8] {
        if self.stereo {
            let right = relative.x.clamp(-1.0, 1.0);
            return [
                ((1.0 - right) * 0.5).sqrt(),
                ((1.0 + right) * 0.5).sqrt(),
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            ];
        }
        let direction = relative.try_normalize().unwrap_or(Vec2::Y);
        let gains = self
            .directions
            .map(|speaker| speaker.map_or(0.0, |dir| (0.5 + 0.5 * dir.dot(direction)).powi(8)));
        let power = gains.iter().map(|gain| gain * gain).sum::<f32>();
        if power > 0.0 {
            gains.map(|gain| gain / power.sqrt())
        } else {
            self.directions.map(|speaker| f32::from(speaker.is_some()))
        }
    }
}

pub(super) struct Renderer {
    voices: [Voice; SOURCES],
    direct_binaural: Option<[DirectBinaural; SOURCES]>,
    wet: WetProcessor,
    decimation: usize,
    sub_step: usize,
    direct_acc: [f32; SOURCES],
    wet_acc: [f32; SOURCES],
    prev_steam_out: [f32; 8],
    curr_steam_out: [f32; 8],
    diffuse: [Diffuse; DIFFUSE_SOURCES],
    impact_early: [EarlyReflections; 2],
    late_reflections: LateReflections,
    diffuse_pan: [[f32; 2]; 8],
    layout: Layout,
    rate: f32,
    smooth: f32,
    gain_smooth: f32,
    filters: [f32; 2],
    cut: Option<u32>,
    bands: [[f32; 3]; SOURCES],
    listener: steam::CoordinateSystem,
    pose: Option<Pose>,
    // Drop the effect and its borrowed native IR parameters before stopping the simulator.
    _worker: Worker,
}

impl Renderer {
    pub fn new(
        geometry: Geometry,
        exchange: Arc<Exchange>,
        speakers: &[u32],
        rate: f32,
        binaural: bool,
    ) -> Result<Self> {
        let context = steam::Context::try_new(&steam::ContextSettings::new())?;
        let (decimation, steam_rate) = steam_decimation(rate);
        let settings = steam::AudioSettings {
            sampling_rate: steam_rate,
            frame_size: BLOCK as u32,
        };
        let hrtf = if binaural {
            match steam::Hrtf::try_new(&context, &settings, &steam::HrtfSettings::default()) {
                Ok(hrtf) => Some(hrtf),
                Err(error) => {
                    eprintln!(
                        "HRTF Steam Audio indisponible à {steam_rate} Hz ({error}), repli enceintes"
                    );
                    None
                }
            }
        } else {
            None
        };
        let binaural_active = hrtf.is_some();
        let layout = if binaural_active {
            Layout::new(&[1, 2])
        } else {
            Layout::new(speakers)
        };
        let direct_binaural = match &hrtf {
            Some(hrtf) => Some(try_sources(|i| {
                DirectBinaural::new(&context, &settings, hrtf, i * BLOCK / SOURCES)
            })?),
            None => None,
        };
        let wet_bus = WetBus::new(&context, &settings, &layout, hrtf.as_ref())?;
        let wet = if async_convolution_enabled(speakers.len()) {
            WetProcessor::Async(AsyncWetBus::start(wet_bus)?)
        } else {
            WetProcessor::Sync(Box::new(wet_bus))
        };
        let simulation = Simulation::new(&context, geometry, &settings)?;
        let worker = Worker::start(simulation, exchange)?;
        eprintln!(
            "Steam Audio actif : sortie {} Hz -> DSP {} Hz (x{}), {} canaux, ordre {}, {} rayons ({} threads), Convolution+Mixer {:.1} s, {}",
            rate,
            steam_rate,
            decimation,
            wet.count(),
            AMBISONICS_ORDER,
            REFLECTION_RAYS,
            simulation_threads(),
            IR_DURATION,
            if binaural_active {
                "HRTF binaural"
            } else {
                "enceintes"
            }
        );
        Ok(Self {
            voices: std::array::from_fn(|_| Voice::new(rate)),
            direct_binaural,
            wet,
            decimation,
            sub_step: 0,
            direct_acc: [0.0; SOURCES],
            wet_acc: [0.0; SOURCES],
            prev_steam_out: [0.0; 8],
            curr_steam_out: [0.0; 8],
            diffuse: std::array::from_fn(|_| Diffuse::new(rate)),
            impact_early: std::array::from_fn(|_| EarlyReflections::new(rate, 2_600.0)),
            late_reflections: LateReflections::new(rate),
            diffuse_pan: layout.diffuse_pan(),
            layout,
            rate,
            smooth: 1.0 - (-35.0 / rate).exp(),
            gain_smooth: 1.0 - (-14.0 / rate).exp(),
            filters: [500.0, 3500.0].map(|hz| 1.0 - (-std::f32::consts::TAU * hz / rate).exp()),
            cut: None,
            bands: [[1.0; 3]; SOURCES],
            listener: Default::default(),
            pose: None,
            _worker: worker,
        })
    }

    pub fn update(&mut self, exchange: &Exchange, pose: Pose) {
        let cut = self.cut != Some(pose.cut);
        if cut {
            self.cut = Some(pose.cut);
            if let Some(direct_binaural) = &mut self.direct_binaural {
                for effect in direct_binaural {
                    effect.reset();
                }
            }
            self.wet.reset();
            self.sub_step = 0;
            self.direct_acc = [0.0; SOURCES];
            self.wet_acc = [0.0; SOURCES];
            self.prev_steam_out = [0.0; 8];
            self.curr_steam_out = [0.0; 8];
            for diffuse in &mut self.diffuse {
                diffuse.reset();
            }
            for early in &mut self.impact_early {
                early.reset();
            }
            self.late_reflections.reset();
            self.bands = pose
                .sources
                .map(|source| [distance_gain(source.distance(pose.listener)); 3]);
        }
        if let Ok(paths) = exchange.paths.try_lock()
            && let Some((epoch, bands)) = *paths
            && epoch == pose.cut
        {
            self.bands = bands;
        }
        if let Ok(mut reflected) = exchange.reflections.try_lock()
            && reflected
                .as_ref()
                .is_some_and(|(epoch, _)| *epoch == pose.cut)
            && let Some((_, paths)) = reflected.take()
        {
            self.wet.set_params(paths);
        }
        let (right, up, ahead) = pose.axes();
        self.pose = Some(pose);
        self.listener = pose.listener_space();
        for (index, (voice, source)) in self.voices.iter_mut().zip(pose.sources).enumerate() {
            let delta = source - pose.listener;
            let distance = delta.length();
            if let Some(diffuse) = self.diffuse.get_mut(index) {
                diffuse.target_gain = diffuse_gain(distance);
                diffuse.late_send = 0.12 + 0.88 * distance / (distance + 55.0);
            }
            // Propagation time changes continuously with the source/listener distance.
            // Reading the delay line at that moving point produces the Doppler shift.
            voice.target_delay = (distance / SPEED_OF_SOUND).min(MAX_DELAY) * self.rate;
            let direction = delta.normalize_or_zero();
            if let Some(direct_binaural) = &mut self.direct_binaural {
                let local = if direction.length_squared() > 0.0 {
                    vec3(direction.dot(right), direction.dot(up), -direction.dot(ahead))
                } else {
                    Vec3::NEG_Z
                };
                direct_binaural[index].direction = point(local);
            }
            voice.target_pan = self
                .layout
                .pan(vec2(direction.dot(right), direction.dot(ahead)));
            if cut {
                voice.delay = voice.target_delay;
                voice.valid = 0;
                voice.filtered = [0.0; 2];
                voice.bands = [0.0; 3];
                voice.pan = voice.target_pan;
            }
        }
    }

    pub fn frame(
        &mut self,
        signals: [f32; SOURCES],
        impacts: ImpactReflections,
        out: &mut [f32; 8],
    ) {
        let arrived: [f32; SOURCES] =
            std::array::from_fn(|i| self.voices[i].propagate(signals[i], self.smooth));
        let wet_inputs: [f32; SOURCES] =
            std::array::from_fn(|i| arrived[i] + impacts.scene[i]);
        if self.decimation == 1 {
            if let Some(direct_binaural) = &mut self.direct_binaural {
                for (((voice, binaural), sample), bands) in self
                    .voices
                    .iter_mut()
                    .zip(direct_binaural.iter_mut())
                    .zip(arrived)
                    .zip(self.bands)
                {
                    let sample = voice.filter(sample, bands, self.gain_smooth, self.filters);
                    binaural.sample(sample, out);
                }
            } else {
                for ((voice, sample), bands) in
                    self.voices.iter_mut().zip(arrived).zip(self.bands)
                {
                    let sample = voice.filter(sample, bands, self.gain_smooth, self.filters);
                    for ((value, gain), target) in
                        out.iter_mut().zip(&mut voice.pan).zip(voice.target_pan)
                    {
                        *gain += (target - *gain) * self.smooth;
                        *value += sample * *gain;
                    }
                }
            }
            // Steam Audio measures reflections relative to the direct arrival.
            self.wet.sample(wet_inputs, self.listener, out);
        } else {
            if self.direct_binaural.is_some() {
                for (((voice, acc), sample), bands) in self
                    .voices
                    .iter_mut()
                    .zip(&mut self.direct_acc)
                    .zip(arrived)
                    .zip(self.bands)
                {
                    *acc += voice.filter(sample, bands, self.gain_smooth, self.filters);
                }
            } else {
                for ((voice, sample), bands) in
                    self.voices.iter_mut().zip(arrived).zip(self.bands)
                {
                    let sample = voice.filter(sample, bands, self.gain_smooth, self.filters);
                    for ((value, gain), target) in
                        out.iter_mut().zip(&mut voice.pan).zip(voice.target_pan)
                    {
                        *gain += (target - *gain) * self.smooth;
                        *value += sample * *gain;
                    }
                }
            }
            for (acc, input) in self.wet_acc.iter_mut().zip(wet_inputs) {
                *acc += input;
            }
            self.sub_step += 1;
            if self.sub_step == self.decimation {
                self.sub_step = 0;
                let inv = 1.0 / self.decimation as f32;
                self.prev_steam_out = self.curr_steam_out;
                let mut next = [0.0; 8];
                if let Some(direct_binaural) = &mut self.direct_binaural {
                    for (binaural, acc) in direct_binaural.iter_mut().zip(&mut self.direct_acc) {
                        binaural.sample(*acc * inv, &mut next);
                        *acc = 0.0;
                    }
                }
                let averaged_wet = std::array::from_fn(|i| {
                    let v = self.wet_acc[i] * inv;
                    self.wet_acc[i] = 0.0;
                    v
                });
                self.wet.sample(averaged_wet, self.listener, &mut next);
                self.curr_steam_out = next;
            }
            let t = self.sub_step as f32 / self.decimation as f32;
            for ((dst, prev), curr) in out
                .iter_mut()
                .zip(self.prev_steam_out)
                .zip(self.curr_steam_out)
            {
                *dst += prev + (curr - prev) * t;
            }
        }
        // Feed the diffuse field from the same arrival, upstream of direct occlusion.
        let [left, right] = self.impact_early.each_mut();
        let [left_near, left_cross] = left.sample(impacts.diffuse[0]);
        let [right_near, right_cross] = right.sample(impacts.diffuse[1]);
        let mut diffuse_field = [
            left_near + 0.32 * right_cross,
            right_near + 0.32 * left_cross,
        ];
        let mut late_input = diffuse_field.map(|value| value * 0.9);
        for (diffuse, signal) in self.diffuse.iter_mut().zip(arrived) {
            let [left, right] = diffuse.sample(signal, self.gain_smooth);
            diffuse_field[0] += left;
            diffuse_field[1] += right;
            late_input[0] += left * diffuse.late_send;
            late_input[1] += right * diffuse.late_send;
        }
        let late = self.late_reflections.sample(late_input);
        for (value, [left, right]) in out.iter_mut().zip(self.diffuse_pan) {
            *value += left * (diffuse_field[0] + late[0]) + right * (diffuse_field[1] + late[1]);
        }
    }

    pub fn impact_time(&self, position: Vec3) -> f32 {
        self.pose.map_or(0.0, |pose| {
            (position.distance(pose.listener) / SPEED_OF_SOUND).min(MAX_DELAY)
        })
    }

    pub fn impact_route(&self, position: Vec3) -> ImpactRoute {
        let Some(pose) = self.pose else {
            return ImpactRoute::default();
        };
        let delta = position - pose.listener;
        let distance = delta.length();
        let (right, _, ahead) = pose.axes();
        let heading = delta.normalize_or_zero();
        let relative = vec2(heading.dot(right), heading.dot(ahead));
        let spread = distance_gain(distance);
        let direct = self.layout.pan(relative).map(|gain| gain * spread);
        // The transient arrives at the contact angle, then spreads into
        // the diffuse field even when the nearest wheel's IR is quiet.
        let send = spread * (0.52 + 0.60 * distance / (distance + 45.0));
        let side = relative.x.clamp(-1.0, 1.0);
        let diffuse =
            [((1.0 - side) * 0.5).sqrt(), ((1.0 + side) * 0.5).sqrt()].map(|pan| send * pan);
        let tire = (DIFFUSE_SOURCES..SOURCES)
            .min_by(|&a, &b| {
                pose.sources[a]
                    .distance_squared(position)
                    .total_cmp(&pose.sources[b].distance_squared(position))
            })
            .expect("steam audio source buffer must be initialized");
        // Reuse a nearby, already computed IR so even a close hit can
        // reflect immediately. The dry sound still uses the actual contact.
        let reflection_gain = if spread > 0.0 { 0.6 } else { 0.0 };
        ImpactRoute {
            direct,
            diffuse,
            tire,
            reflection_gain,
        }
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct ImpactRoute {
    pub direct: [f32; 8],
    pub diffuse: [f32; 2],
    pub tire: usize,
    pub reflection_gain: f32,
}

#[derive(Default)]
pub(super) struct ImpactReflections {
    pub scene: [f32; SOURCES],
    pub diffuse: [f32; 2],
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wall() -> Geometry {
        Geometry {
            vertices: Arc::from(
                [
                    vec3(0.0, -20.0, -20.0),
                    vec3(0.0, -20.0, 20.0),
                    vec3(0.0, 20.0, 20.0),
                    vec3(0.0, 20.0, -20.0),
                ]
                .map(point),
            ),
            triangles: Arc::from([steam::Triangle::new(0, 1, 2), steam::Triangle::new(0, 2, 3)]),
            materials: Arc::from([6; 2]),
        }
    }

    fn pose(listener: Vec3, source: Vec3) -> Pose {
        Pose {
            listener,
            ahead: Vec3::Z,
            up: Vec3::Y,
            sources: [source; SOURCES],
            exhaust_occlusion: 0.0,
            cut: 1,
            enabled: true,
        }
    }

    #[test]
    fn exhaust_occlusion_muffles_highs_more_than_lows() {
        let base = [1.0, 1.0, 1.0];
        assert_eq!(apply_exhaust_occlusion(base, 0.0), base);
        let muffled = apply_exhaust_occlusion(base, 1.0);
        assert!(muffled[0] > muffled[1] && muffled[1] > muffled[2]);
        assert!(muffled[2] < 0.15);
    }

    #[test]
    fn binaural_localizes_source_to_the_right_ear() -> Result<()> {
        const RATE: f32 = 48_000.0;
        let exchange = Arc::new(Exchange::default());
        let mut renderer = Renderer::new(wall(), exchange.clone(), &[1, 2], RATE, true)?;
        // Listener at origin facing +Z, up +Y => right is -X in this left-handed axis (ahead x up).
        let mut view = pose(vec3(-10.0, 0.0, 0.0), vec3(-12.0, 0.0, 0.0));
        view.cut = 1;
        renderer.update(&exchange, view);
        let mut left_energy = 0.0_f32;
        let mut right_energy = 0.0_f32;
        for frame in 0..(BLOCK * 6) {
            let phase = (frame as f32) * std::f32::consts::TAU * 880.0 / RATE;
            let mut out = [0.0; 8];
            renderer.frame(
                [phase.sin(), 0.0, 0.0, 0.0, 0.0, 0.0],
                ImpactReflections::default(),
                &mut out,
            );
            assert!(out.into_iter().all(f32::is_finite));
            if frame >= BLOCK * 2 {
                left_energy += out[0] * out[0];
                right_energy += out[1] * out[1];
            }
        }
        assert!(
            right_energy > left_energy * 1.5,
            "expected right ear louder: left={left_energy:.4}, right={right_energy:.4}"
        );
        Ok(())
    }

    #[test]
    fn binaural_with_reflections_works_at_88200_hz() -> Result<()> {
        const RATE: f32 = 88_200.0;
        let exchange = Arc::new(Exchange::default());
        let mut renderer = Renderer::new(wall(), exchange.clone(), &[1, 2, 4, 8, 16, 32], RATE, true)?;
        assert_eq!(renderer.decimation, 2);
        assert!(renderer.direct_binaural.is_some());
        let listener = vec3(-3.0, 0.0, -4.0);
        let mut view = pose(listener, vec3(-3.0, 0.0, 4.485281));
        view.cut = 1;
        *exchange.pose.lock().unwrap() = Some(view);
        let deadline = Instant::now() + Duration::from_secs(5);
        while exchange.reflections.lock().unwrap().is_none() {
            assert!(Instant::now() < deadline, "timed out waiting for reflections");
            thread::sleep(Duration::from_millis(10));
        }
        renderer.update(&exchange, view);
        let mut wet_peak = 0.0_f32;
        for frame in 0..(RATE as usize / 2) {
            let mut out = [0.0; 8];
            let impulse = if frame < 16 { 1.0 } else { 0.0 };
            renderer.frame(
                [impulse, 0.0, 0.0, 0.0, 0.0, 0.0],
                ImpactReflections::default(),
                &mut out,
            );
            assert!(out.into_iter().all(f32::is_finite));
            if frame > (RATE * 0.04) as usize {
                wet_peak = wet_peak.max(out[0].abs().max(out[1].abs()));
            }
        }
        assert!(
            wet_peak > 1e-4,
            "expected audible binaural reflections at 88200 Hz, got peak={wet_peak}"
        );
        Ok(())
    }

    #[test]
    fn wall_filters_direct_sound_and_returns_a_delayed_reflection() -> Result<()> {
        let context = steam::Context::try_new(&steam::ContextSettings::new())?;
        let settings = steam::AudioSettings {
            frame_size: BLOCK as u32,
            sampling_rate: 48_000,
        };
        let simulation = Simulation::new(&context, wall(), &settings)?;
        let listener = vec3(-3.0, 0.0, -4.0);
        let blocked = pose(listener, vec3(3.0, 0.0, 2.0));
        let clear = pose(listener, vec3(-3.0, 0.0, 4.485281));
        let (blocked, _) = simulation.step(blocked, false)?;
        let (gains, ir) = simulation.step(clear, true)?;
        for (blocked, clear) in blocked.into_iter().zip(gains) {
            assert!(blocked[0] < clear[0] * 0.32);
            assert!(blocked[2] < blocked[0]);
            assert!((clear[0] - distance_gain(8.485281)).abs() < 0.03);
        }

        let mut wet = WetBus::new(&context, &settings, &Layout::new(&[1, 2, 4, 8, 16, 32]), None)?;
        if let Some(paths) = ir {
            wet.set_params(paths);
        }
        let mut voice = Voice::new(settings.sampling_rate as f32);
        voice.target_delay =
            listener.distance(clear.sources[0]) * settings.sampling_rate as f32 / SPEED_OF_SOUND;
        voice.delay = voice.target_delay;
        let mut peak = (0.0_f32, 0);
        let mut onset = None;
        for frame in 0..(settings.sampling_rate as usize / 2) {
            let mut out = [0.0; 8];
            let arrived = voice.propagate(f32::from(frame == 0), 1.0);
            wet.sample([arrived, 0.0, 0.0, 0.0, 0.0, 0.0], clear.listener_space(), &mut out);
            assert!(out.into_iter().all(f32::is_finite));
            assert_eq!(out[3], 0.0);
            let level = out.into_iter().map(f32::abs).fold(0.0, f32::max);
            if level > 1e-5 {
                onset.get_or_insert(frame);
            }
            if level > peak.0 {
                peak = (level, frame);
            }
        }
        let direct = voice.target_delay as usize;
        assert!(peak.0 > 1e-4, "no reflected audio, peak {peak:?}");
        assert!(
            onset.is_some_and(|frame| frame >= direct + BLOCK - 1),
            "reflection onset {onset:?}"
        );
        assert!(
            ((direct + BLOCK + 8)..(direct + BLOCK + 960)).contains(&peak.1),
            "reflection peak {peak:?}, direct arrival at {direct}"
        );
        Ok(())
    }

    #[test]
    fn diffuse_sound_survives_a_wall_and_matters_more_at_distance() -> Result<()> {
        const RATE: f32 = 48_000.0;
        let context = steam::Context::try_new(&steam::ContextSettings::new())?;
        let settings = steam::AudioSettings {
            frame_size: BLOCK as u32,
            sampling_rate: RATE as u32,
        };
        let simulation = Simulation::new(&context, wall(), &settings)?;
        let exchange = Arc::new(Exchange::default());
        let mut renderer = Renderer::new(wall(), exchange.clone(), &[1, 2, 4, 8, 16, 32], RATE, false)?;
        let listener = vec3(-3.0, 0.0, 0.0);
        let mut view = pose(listener, listener);
        let mut measure = |distance, blocked, diffuse: bool| -> Result<f32> {
            view.listener = if blocked {
                listener
            } else {
                listener + Vec3::Z * 40.0
            };
            view.sources = [view.listener + Vec3::X * distance; SOURCES];
            view.cut += 1;
            renderer.update(&exchange, view);
            renderer.bands = simulation.step(view, false)?.0;
            if !diffuse {
                renderer.diffuse[0].target_gain = 0.0;
            }
            let mut power = 0.0;
            for frame in 0..RATE as usize {
                let phase = frame as f32 * std::f32::consts::TAU / RATE;
                let signal = 0.35 * ((600.0 * phase).sin() + (917.0 * phase).sin());
                let mut out = [0.0; 8];
                renderer.frame(
                    [signal, 0.0, 0.0, 0.0, 0.0, 0.0],
                    ImpactReflections::default(),
                    &mut out,
                );
                assert_eq!(out[3], 0.0);
                if frame >= RATE as usize * 3 / 4 {
                    power += out.into_iter().map(|sample| sample * sample).sum::<f32>();
                }
            }
            Ok((power / (RATE / 4.0)).sqrt())
        };
        let near_clear = measure(8.0, false, true)?;
        let near_blocked = measure(8.0, true, true)?;
        let far_clear = measure(120.0, false, true)?;
        let far_blocked = measure(120.0, true, true)?;
        let far_direct = measure(120.0, true, false)?;
        eprintln!(
            "RMS: near clear {near_clear:.3}, near blocked {near_blocked:.3}, \
             far clear {far_clear:.3}, far blocked {far_blocked:.3}, far direct {far_direct:.3}"
        );
        assert!(far_blocked > 2.0 * far_direct);
        assert!(near_blocked < near_clear && far_blocked < far_clear);
        assert!(far_blocked < near_blocked);
        assert!(far_blocked / far_clear > near_blocked / near_clear);
        assert_eq!(diffuse_gain(1_400.0), 0.0);

        // Fill the diffuse history, then cut before its late taps can finish.
        view.cut += 1;
        view.listener = listener;
        view.sources = [listener + Vec3::Z * 8.0; SOURCES];
        renderer.update(&exchange, view);
        for _ in 0..(RATE as usize / 10) {
            renderer.frame(
                [1.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                ImpactReflections::default(),
                &mut [0.0; 8],
            );
        }
        view.cut += 1;
        renderer.update(&exchange, view);
        for _ in 0..(RATE as usize / 4) {
            let mut out = [0.0; 8];
            renderer.frame([0.0; SOURCES], ImpactReflections::default(), &mut out);
            assert_eq!(out, [0.0; 8]);
        }
        Ok(())
    }

    #[test]
    fn each_wheel_convolves_its_own_signal_and_the_nearest_wheel_reflects_impacts() -> Result<()> {
        const RATE: f32 = 48_000.0;
        let context = steam::Context::try_new(&steam::ContextSettings::new())?;
        let settings = steam::AudioSettings {
            frame_size: BLOCK as u32,
            sampling_rate: RATE as u32,
        };
        let simulation = Simulation::new(&context, wall(), &settings)?;
        let exchange = Arc::new(Exchange::default());
        let mut renderer = Renderer::new(wall(), exchange.clone(), &[1, 2, 4, 8, 16, 32], RATE, false)?;
        let mut view = pose(vec3(-3.0, 0.0, -4.0), vec3(-3.0, 0.0, 4.5));
        for (wheel, position) in view.sources[DIFFUSE_SOURCES..].iter_mut().enumerate() {
            position.z += wheel as f32;
        }
        let (_, paths) = simulation.step(view, true)?;
        *exchange.reflections.lock().unwrap_or_else(|e| e.into_inner()) = Some((view.cut, paths.unwrap()));
        renderer.update(&exchange, view);
        renderer.bands.fill([0.0; 3]);

        for wheel in DIFFUSE_SOURCES..SOURCES {
            let route = renderer.impact_route(view.sources[wheel] + Vec3::Y * 0.3);
            assert_eq!(route.tire, wheel);
            let mut peak = 0.0_f32;
            for frame in 0..12_000 {
                let mut direct = [0.0; SOURCES];
                direct[wheel] = f32::from(frame == 0);
                let mut out = [0.0; 8];
                renderer.frame(direct, ImpactReflections::default(), &mut out);
                peak = peak.max(out.into_iter().map(f32::abs).fold(0.0, f32::max));
            }
            assert!(peak > 1e-4, "wheel {wheel}: {peak}");

            let mut peak = 0.0_f32;
            for frame in 0..12_000 {
                let mut impact = ImpactReflections::default();
                impact.scene[route.tire] = f32::from(frame == 0) * route.reflection_gain;
                let mut out = [0.0; 8];
                renderer.frame([0.0; SOURCES], impact, &mut out);
                peak = peak.max(out.into_iter().map(f32::abs).fold(0.0, f32::max));
            }
            assert!(peak > 1e-4, "impact at wheel {wheel}: {peak}");
        }
        Ok(())
    }

    #[cfg(windows)]
    #[test]
    #[ignore = "requiert les sons de collision de l’installation PC"]
    fn distant_collision_is_directional_and_leaves_a_tail_without_a_scene_response() -> Result<()> {
        use super::super::impact::{ImpactCommands, ImpactMixer};
        use crate::drive::physics::Impacts;

        const RATE: f32 = 48_000.0;
        let game = crate::frontend::default_game().ok_or("installation PC introuvable")?;
        let exchange = Arc::new(Exchange::default());
        let mut renderer = Renderer::new(wall(), exchange.clone(), &[1, 2], RATE, false)?;
        let mut mixer = ImpactMixer::load(&game)?;
        let commands = ImpactCommands::default();
        let contact = Vec3::NEG_X * 120.0;
        let mut view = pose(Vec3::ZERO, contact);
        renderer.update(&exchange, view);
        let mut hits = Impacts::default();
        hits.scenery.record(9.0, -0.8, contact);
        commands.send(hits);
        mixer.receive(&commands, |position| renderer.impact_time(position));
        let routes = mixer.routes(|position| renderer.impact_route(position));
        let flight = (120.0 / SPEED_OF_SOUND * RATE) as usize;
        let mut last_dry = flight;
        let mut dry_peak = 0.0_f32;
        let mut wet = Vec::new();
        for frame in 0..(2.0 * RATE) as usize {
            let mut direct = [0.0; 8];
            let reflections = mixer.mix_spatial(RATE, &routes, &mut direct);
            assert_eq!(direct[0], 0.0);
            if frame < flight - 8 {
                assert_eq!(
                    direct[1], 0.0,
                    "early arrival at frame {frame}, expected {flight}"
                );
            }
            if direct[1] != 0.0 {
                last_dry = frame;
                dry_peak = dry_peak.max(direct[1].abs());
            }

            let mut out = [0.0; 8];
            renderer.frame([0.0; SOURCES], reflections, &mut out);
            wet.push([out[0], out[1]]);
        }
        assert!(dry_peak > 0.01);
        let wet_peak = |start: usize, end: usize, side: usize| {
            wet[start..end]
                .iter()
                .map(|frame| frame[side].abs())
                .fold(0.0, f32::max)
        };
        let early_end = flight + (0.080 * RATE) as usize;
        let early_right = wet_peak(flight, early_end, 1);
        assert!(early_right > 3.0 * wet_peak(flight, early_end, 0));
        let late_start = last_dry + (0.28 * RATE) as usize;
        let late_end = last_dry + (0.55 * RATE) as usize;
        let late_left = wet_peak(late_start, late_end, 0);
        let late_right = wet_peak(late_start, late_end, 1);
        eprintln!(
            "Collision à 120 m, pics direct / premiers retours à droite / traîne G-D : +             {dry_peak:.4} / {early_right:.4} / {late_left:.4}-{late_right:.4}"
        );
        assert!(early_right > dry_peak * 0.25);
        assert!(late_left.min(late_right) > dry_peak * 0.025);

        view.cut += 1;
        renderer.update(&exchange, view);
        let mut out = [0.0; 8];
        renderer.frame([0.0; SOURCES], ImpactReflections::default(), &mut out);
        assert_eq!(out, [0.0; 8]);
        Ok(())
    }

    #[test]
    fn propagation_delay_shifts_pitch_in_both_directions() {
        const RATE: f32 = 48_000.0;
        for meters_per_second in [-45.0, 0.0, 45.0] {
            let mut voice = Voice::new(RATE);
            voice.delay = RATE * 0.15;
            let mut previous = 0.0;
            let mut cycles = 0;
            for index in 0..48_000 {
                voice.target_delay =
                    RATE * 0.15 + index as f32 * meters_per_second / SPEED_OF_SOUND;
                let input = (std::f32::consts::TAU * 1000.0 * index as f32 / RATE).sin();
                let sample = voice.propagate(input, 1.0 - (-35.0 / RATE).exp());
                if index >= 24_000 && previous <= 0.0 && sample > 0.0 {
                    cycles += 1;
                }
                previous = sample;
            }
            let frequency = 2.0 * cycles as f32;
            let expected = 1000.0 * (1.0 - meters_per_second / SPEED_OF_SOUND);
            assert!(
                (frequency - expected).abs() < 3.0,
                "{frequency} Hz, expected {expected} Hz"
            );
        }
    }

    #[test]
    fn listener_pans_a_source_on_the_correct_side_of_each_layout() {
        let view = pose(Vec3::ZERO, Vec3::NEG_X);
        let (right, _, ahead) = view.axes();
        let direction = view.sources[0];
        let relative = vec2(direction.dot(right), direction.dot(ahead));
        for mask in [0x03_u32, 0x3f, 0x60f, 0x63f] {
            let speakers = super::super::spatial::speaker_order(mask.count_ones() as usize, mask);
            let gains = Layout::new(&speakers).pan(relative);
            assert!(gains[1] > gains[0]);
            if speakers.len() > 2 {
                assert_eq!(gains[3], 0.0);
                assert!(gains[5] > gains[4]);
            }
        }
    }

    #[test]
    fn distance_curve_keeps_far_sources_audible() {
        let level = distance_gain;
        assert!(level(10.0) > 0.8);
        assert!(level(100.0) > 0.24);
        assert!(level(300.0) > 0.08);
        assert!(level(1_000.0) > 0.024);
        assert!(level(1_250.0) < level(1_100.0));
        assert_eq!(distance_gain(1_400.0), 0.0);
        let octave_db = 20.0 * (level(300.0) / level(150.0)).log10();
        assert!((-6.1..-5.9).contains(&octave_db));
    }

    #[cfg(windows)]
    #[test]
    #[ignore = "requiert les données de Finlande 1"]
    fn simulates_the_same_finland_pass_from_chase_and_trackside() -> Result<()> {
        let game = crate::frontend::default_game().ok_or("installation PC introuvable")?;
        let stage = super::super::super::DriveData::load(&game, false)?;
        let geometry = Geometry::new(&stage.terrain, &stage.obstacles);
        assert!(geometry.materials.contains(&3));
        let triangle_count = geometry.triangles.len();
        let context = steam::Context::try_new(&steam::ContextSettings::new())?;
        let settings = steam::AudioSettings {
            frame_size: BLOCK as u32,
            sampling_rate: 88_200,
        };
        let start = Instant::now();
        let simulation = Simulation::new(&context, geometry, &settings)?;
        let build = start.elapsed();
        let ahead = vec3(stage.heading.sin(), 0.0, stage.heading.cos());
        let right = ahead.cross(Vec3::Y);
        let roadside = stage.position + ahead * 12.0 + right * 8.0 + Vec3::Y * 1.7;
        let mut min_chase = 1.0_f32;
        let mut track_levels = Vec::new();
        let start = Instant::now();
        for traveled in (0..65).step_by(4) {
            let car = stage.position + ahead * traveled as f32;
            let height = stage
                .terrain
                .ground(vec2(car.x, car.z), car.y)
                .map_or(car.y, |g| g.height);
            let source = vec3(car.x, height + 0.6, car.z);
            let chase = source - ahead * 5.0 + Vec3::Y * 2.0;
            let (chase_gains, _) = simulation.step(pose(chase, source), true)?;
            let (track_gains, _) = simulation.step(pose(roadside, source), true)?;
            min_chase = min_chase.min(chase_gains[1][0]);
            track_levels.push(track_gains[1][0]);
        }
        let elapsed = start.elapsed();
        let loudest = track_levels.iter().copied().fold(0.0, f32::max);
        eprintln!(
            "{triangle_count} triangles, construction {build:?}, 34 simulations {elapsed:?}, point fixe {track_levels:?}"
        );
        assert!(min_chase > 0.0);
        assert!(loudest > track_levels[0]);
        assert!(loudest > 2.0 * track_levels.last().unwrap());
        let source = stage.position + Vec3::Y * 0.7;
        let mut view = pose(roadside, source);
        view.ahead = source - roadside;
        view.sources[1] -= ahead * 1.7;
        let (_, paths) = simulation.step(view, true)?;
        let mut engine = super::super::AudioSource::Installed("206").load(&game)?;
        engine.under_load = true;
        let mut energies = [0.0; DIFFUSE_SOURCES];
        for (i, path) in paths.unwrap().into_iter().take(DIFFUSE_SOURCES).enumerate() {
            let mut wet = WetBus::new(&context, &settings, &Layout::new(&[1, 2]), None)?;
            wet.params[0] = Some(path);
            let mut signal_power = 0.0_f32;
            let mut wet_power = 0.0_f32;
            let mut tail_power = 0.0_f32;
            for index in 0..44_100 {
                let mut frame = [0.0; 8];
                let sound = engine.sample(6100.0, 70.0, 0.5, 88_200.0, 0.002, false);
                let signal = if index < 17_640 {
                    [sound.engine, sound.exhaust][i]
                } else {
                    0.0
                };
                wet.sample([signal, 0.0, 0.0, 0.0, 0.0, 0.0], view.listener_space(), &mut frame);
                signal_power += signal * signal;
                let power = frame[0] * frame[0] + frame[1] * frame[1];
                wet_power += power;
                if index > 20_727 {
                    tail_power += power;
                }
            }
            energies[i] = 10.0 * (wet_power / signal_power).log10();
            assert!(
                tail_power / signal_power > 1e-7,
                "missing reflection tail for source {i}"
            );
        }
        eprintln!(
            "Retour réfléchi moteur / échappement au départ, relatif au signal émis : {energies:?} dB"
        );
        assert!(energies.into_iter().all(|db| (-4.0..2.0).contains(&db)));
        Ok(())
    }

    #[cfg(windows)]
    #[test]
    #[ignore = "requiert les données de Finlande 1 et les sons de la 206"]
    fn distant_206_has_a_gradual_late_tail_at_the_trackside_camera() -> Result<()> {
        const RATE: f32 = 48_000.0;
        let game = crate::frontend::default_game().ok_or("installation PC introuvable")?;
        let stage = super::super::super::DriveData::load(&game, false)?;
        let ahead = vec3(stage.heading.sin(), 0.0, stage.heading.cos());
        let roadside = stage.position + ahead * 12.0 + ahead.cross(Vec3::Y) * 8.0 + Vec3::Y * 1.7;
        let mut car = stage.position + ahead * 132.0;
        car.y = stage
            .terrain
            .ground(vec2(car.x, car.z), car.y)
            .map_or(car.y, |g| g.height)
            + 0.7;
        let mut view = pose(roadside, car);
        view.ahead = car - roadside;
        view.sources[1] -= ahead * 1.7;
        let settings = steam::AudioSettings {
            frame_size: BLOCK as u32,
            sampling_rate: RATE as u32,
        };
        let context = steam::Context::try_new(&steam::ContextSettings::new())?;
        let geometry = || Geometry::new(&stage.terrain, &stage.obstacles);
        let simulation = Simulation::new(&context, geometry(), &settings)?;
        let exchange = Arc::new(Exchange::default());
        let mut renderer = Renderer::new(geometry(), exchange.clone(), &[1, 2], RATE, false)?;
        let measure = |renderer: &mut Renderer, view: Pose, late: bool| -> Result<[f32; 5]> {
            let (bands, paths) = simulation.step(view, true)?;
            *exchange.reflections.lock().unwrap_or_else(|e| e.into_inner()) = Some((view.cut, paths.unwrap()));
            renderer.update(&exchange, view);
            renderer.bands = bands;
            if !late {
                for diffuse in &mut renderer.diffuse {
                    diffuse.late_send = 0.0;
                }
            }
            let mut engine = super::super::AudioSource::Installed("206").load(&game)?;
            engine.under_load = true;
            let stop = 1.0;
            let windows = [
                (-0.24, -0.04),
                (0.35, 0.55),
                (0.80, 1.0),
                (1.35, 1.55),
                (2.30, 2.50),
            ];
            let mut power = [0.0; 5];
            let last_arrival = stop + roadside.distance(car) / SPEED_OF_SOUND;
            for index in 0..(4.0 * RATE) as usize {
                let time = index as f32 / RATE;
                let mut signals = [0.0; SOURCES];
                if time < stop {
                    let sound = engine.sample(6100.0, 70.0, 0.5, RATE, 0.002, false);
                    signals[0] = sound.engine;
                    signals[1] = sound.exhaust;
                }
                let mut out = [0.0; 8];
                renderer.frame(signals, ImpactReflections::default(), &mut out);
                for (sum, (start, end)) in power.iter_mut().zip(windows) {
                    if (start..end).contains(&(time - last_arrival)) {
                        *sum += out[0] * out[0] + out[1] * out[1];
                    }
                }
            }
            let reference = power[0];
            Ok(power.map(|energy| 10.0 * (energy / reference).max(1e-12).log10()))
        };
        let before = measure(&mut renderer, view, false)?;
        view.cut += 1;
        let after = measure(&mut renderer, view, true)?;
        eprintln!("Traîne 206 à 120 m, dB relatifs avant/après : {before:.1?} / {after:.1?}");
        assert!(after[2] > before[2] + 12.0 && after[2] > -32.0);
        assert!(after[3] > -47.0);
        assert!(after[1..].windows(2).all(|pair| pair[0] > pair[1]));
        assert!(after[4] < after[3] - 10.0);
        Ok(())
    }

    #[test]
    fn late_reflections_sanitizes_nan_and_recovers() {
        let mut late = LateReflections::new(48_000.0);
        let out_nan = late.sample([f32::NAN, f32::INFINITY]);
        assert!(out_nan[0].is_finite() && out_nan[1].is_finite());
        let mut energy = 0.0_f32;
        for frame in 0..12_000 {
            let input = if frame == 0 { [1.0, -1.0] } else { [0.0, 0.0] };
            let out = late.sample(input);
            assert!(out[0].is_finite() && out[1].is_finite());
            energy += out[0] * out[0] + out[1] * out[1];
        }
        assert!(energy > 0.01, "FDN should recover and ring normally: {energy}");
    }

    #[test]
    fn direct_binaural_staggers_initial_cursors() -> Result<()> {
        let exchange = Arc::new(Exchange::default());
        let renderer = Renderer::new(wall(), exchange, &[1, 2], 48_000.0, true)?;
        let direct = renderer.direct_binaural.as_ref().expect("binaural active");
        for (i, effect) in direct.iter().enumerate() {
            assert_eq!(effect.cursor, i * BLOCK / SOURCES);
            assert_eq!(effect.phase_offset, i * BLOCK / SOURCES);
        }
        Ok(())
    }

    #[test]
    fn steam_decimation_handles_high_sample_rates() {
        assert_eq!(steam_decimation(44_100.0), (1, 44_100));
        assert_eq!(steam_decimation(48_000.0), (1, 48_000));
        assert_eq!(steam_decimation(88_200.0), (2, 44_100));
        assert_eq!(steam_decimation(96_000.0), (2, 48_000));
        assert_eq!(steam_decimation(192_000.0), (4, 48_000));
    }

    #[test]
    fn async_wet_bus_renders_reflections_and_clears_on_reset() -> Result<()> {
        let context = steam::Context::try_new(&steam::ContextSettings::new())?;
        let settings = steam::AudioSettings {
            frame_size: BLOCK as u32,
            sampling_rate: 48_000,
        };
        let simulation = Simulation::new(&context, wall(), &settings)?;
        let clear = pose(vec3(-3.0, 0.0, -4.0), vec3(-3.0, 0.0, 4.485281));
        let (_, paths) = simulation.step(clear, true)?;
        let wet_bus = WetBus::new(&context, &settings, &Layout::new(&[1, 2]), None)?;
        let mut async_wet = AsyncWetBus::start(wet_bus)?;
        async_wet.set_params(paths.unwrap());
        let mut peak = 0.0_f32;
        for block in 0..48 {
            for sample in 0..BLOCK {
                let impulse = if block == 0 && sample < 16 { 1.0 } else { 0.0 };
                let mut out = [0.0; 8];
                async_wet.sample([impulse, 0.0, 0.0, 0.0, 0.0, 0.0], clear.listener_space(), &mut out);
                assert!(out.into_iter().all(f32::is_finite));
                peak = peak.max(out[0].abs().max(out[1].abs()));
            }
            thread::sleep(Duration::from_millis(2));
        }
        assert!(peak > 1e-4, "expected async wet reflections, got peak={peak}");
        async_wet.reset();
        let mut out = [0.0; 8];
        async_wet.sample([0.0; SOURCES], clear.listener_space(), &mut out);
        assert_eq!(out, [0.0; 8]);
        Ok(())
    }

    #[test]
    #[ignore = "profilage budget CPU 96 kHz"]
    fn profile_96khz_cpu_budget() -> Result<()> {
        const RATE: f32 = 96_000.0;
        let total_frames = RATE as usize;
        for (label, speakers, binaural) in [
            ("5.1 enceintes", &[1_u32, 2, 4, 8, 16, 32][..], false),
            ("HRTF binaural", &[1_u32, 2][..], true),
        ] {
            let exchange = Arc::new(Exchange::default());
            let mut renderer = Renderer::new(wall(), exchange.clone(), speakers, RATE, binaural)?;
            assert_eq!(renderer.decimation, 2);
            let mut view = pose(vec3(-3.0, 0.0, -4.0), vec3(-3.0, 0.0, 4.5));
            view.cut = 1;
            renderer.update(&exchange, view);

            let start = Instant::now();
            let mut max_block = Duration::ZERO;
            let blocks = total_frames / BLOCK;
            for b in 0..blocks {
                let block_start = Instant::now();
                for i in 0..BLOCK {
                    let phase = ((b * BLOCK + i) as f32) * std::f32::consts::TAU * 440.0 / RATE;
                    let sig = 0.25 * phase.sin();
                    let mut out = [0.0; 8];
                    renderer.frame(
                        [sig, sig * 0.8, sig * 0.2, sig * 0.2, sig * 0.2, sig * 0.2],
                        ImpactReflections::default(),
                        &mut out,
                    );
                }
                max_block = max_block.max(block_start.elapsed());
            }
            let elapsed = start.elapsed();
            let cpu_pct = elapsed.as_secs_f64() * 100.0;
            eprintln!(
                "Profilage 96 kHz ({label}) : 1.0 s rendu en {:.2} ms ({cpu_pct:.2}% temps réel, pic bloc 256 frames = {:.3} ms)",
                elapsed.as_secs_f64() * 1000.0,
                max_block.as_secs_f64() * 1000.0,
            );
            assert!(cpu_pct < 50.0, "Budget CPU 96 kHz dépassé ({label}) : {cpu_pct:.2}%");
        }
        Ok(())
    }
}
