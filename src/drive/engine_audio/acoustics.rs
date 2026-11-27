use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

use audionimbus as steam;
use macroquad::prelude::{Vec2, Vec3, vec2, vec3};

use super::super::{obstacles::Obstacles, terrain::Terrain};
use crate::Result;

pub(in crate::drive) const SOURCES: usize = 6;
const DIFFUSE_SOURCES: usize = 2; // Engine and exhaust, ahead of the four tires.
const REFLECTION_RAYS: u32 = 768;
const REFLECTION_BOUNCES: u32 = 12;
const REFLECTION_GAIN: f32 = 3.591_472; // +6 dB over the previous 1.8 gain.
const BLOCK: usize = 256;
const SPEED_OF_SOUND: f32 = 343.0;
const REFERENCE_DISTANCE: f32 = 25.0;
const MAX_DELAY: f32 = 4.0;
const IR_DURATION: f32 = 1.1;
const IR_CHANNELS: usize = 4;
const OUTDOOR_DECAY: f32 = 3.2; // Low-frequency RT60, in seconds.
const TICK: Duration = Duration::from_millis(33);

pub(in crate::drive) struct Geometry {
    vertices: Vec<steam::Point>,
    triangles: Vec<steam::Triangle>,
    materials: Vec<usize>,
}

const MATERIALS: [steam::Material; 4] = [
    steam::Material {
        scattering: 0.45,
        ..steam::Material::GRAVEL
    },
    steam::Material {
        absorption: [0.45, 0.70, 0.86],
        scattering: 0.65,
        transmission: [0.10, 0.04, 0.02],
    },
    steam::Material {
        scattering: 0.45,
        ..steam::Material::GENERIC
    },
    steam::Material {
        scattering: 0.15,
        ..steam::Material::BRICK
    },
];

impl Geometry {
    pub fn new(terrain: &Terrain, obstacles: &Obstacles) -> Self {
        let (vertices, faces) = terrain.acoustic_mesh();
        let mut geometry = Self {
            vertices: vertices.iter().copied().map(point).collect(),
            triangles: Vec::new(),
            materials: Vec::new(),
        };
        for (indices, surface) in faces {
            let [a, b, c] = indices.map(|i| vertices[i]);
            if (b - a).cross(c - a).length_squared() > 1e-8 {
                let material = match surface {
                    13 | 19 => 0,
                    21 | 22 | 32 => 1,
                    _ => 2,
                };
                geometry.triangles.push(steam::Triangle {
                    indices: indices.map(|i| i as i32),
                });
                geometry.materials.push(material);
            }
        }
        for face in obstacles.fixed_faces() {
            let index = geometry.vertices.len() as i32;
            geometry.vertices.extend(face.map(point));
            geometry
                .triangles
                .push(steam::Triangle::new(index, index + 1, index + 2));
            geometry.materials.push(3);
        }
        geometry
    }
}

#[derive(Clone, Copy)]
pub(in crate::drive) struct Pose {
    pub listener: Vec3,
    pub ahead: Vec3,
    pub up: Vec3,
    pub sources: [Vec3; SOURCES],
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
    Ok(items.try_into().ok().unwrap())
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
                    num_diffuse_samples: 64,
                    max_duration: IR_DURATION,
                    max_num_sources: SOURCES as u32,
                    num_threads: 1,
                    max_order: 1,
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
                order: 1,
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
                    let pose = *exchange.pose.lock().unwrap();
                    if let Some(pose) = pose.filter(|pose| pose.enabled) {
                        let reflect = last_reflection.is_none_or(|(cut, time): (u32, Instant)| {
                            cut != pose.cut || start.duration_since(time) >= 4 * TICK
                        });
                        match simulation.step(pose, reflect) {
                            Ok((bands, reflections)) => {
                                *exchange.paths.lock().unwrap() = Some((pose.cut, bands));
                                if let Some(reflections) = reflections {
                                    *exchange.reflections.lock().unwrap() =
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
        let [a, b, c, d] = self.lines.each_mut().map(|line| {
            let returned = line.history[line.cursor];
            line.filtered += (returned - line.filtered) * self.damping;
            line.filtered
        });
        // The orthogonal feedback matrix redistributes energy between paths.
        // The line gains control the decay, and the damping shortens it in the highs.
        let feedback = [a + b + c + d, a - b + c - d, a + b - c - d, a - b - c + d];
        let drive = [left, right, left, -right];
        for ((line, reflected), input) in self.lines.iter_mut().zip(feedback).zip(drive) {
            line.history[line.cursor] = input + 0.5 * reflected * line.feedback;
            line.cursor += 1;
            if line.cursor == line.history.len() {
                line.cursor = 0;
            }
        }
        [0.5 * (a + c), 0.5 * (b - d)]
    }
}

struct Wet {
    reflection: steam::ReflectionEffect<steam::Convolution>,
    rotation: steam::AmbisonicsRotationEffect,
    panning: steam::AmbisonicsPanningEffect,
    params: Option<Reflections>,
    input: [f32; BLOCK],
    field: [f32; IR_CHANNELS * BLOCK],
    rotated: [f32; IR_CHANNELS * BLOCK],
    speakers: [f32; 8 * BLOCK],
    channel_map: [Option<usize>; 8],
    count: usize,
    cursor: usize,
}

impl Wet {
    fn new(
        context: &steam::Context,
        settings: &steam::AudioSettings,
        layout: &Layout,
    ) -> Result<Self> {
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
        Ok(Self {
            reflection: steam::ReflectionEffect::try_new(
                context,
                settings,
                &steam::ReflectionEffectSettings {
                    impulse_response_size: (settings.sampling_rate as f32 * IR_DURATION).ceil()
                        as u32,
                    num_channels: IR_CHANNELS as u32,
                },
            )?,
            rotation: steam::AmbisonicsRotationEffect::try_new(
                context,
                settings,
                &steam::AmbisonicsRotationEffectSettings { max_order: 1 },
            )?,
            panning: steam::AmbisonicsPanningEffect::try_new(
                context,
                settings,
                &steam::AmbisonicsPanningEffectSettings {
                    speaker_layout,
                    max_order: 1,
                },
            )?,
            params: None,
            input: [0.0; BLOCK],
            field: [0.0; IR_CHANNELS * BLOCK],
            rotated: [0.0; IR_CHANNELS * BLOCK],
            speakers: [0.0; 8 * BLOCK],
            channel_map,
            count,
            cursor: 0,
        })
    }

    fn reset(&mut self) {
        self.params = None;
        self.reflection.reset();
        self.rotation.reset();
        self.panning.reset();
        self.input.fill(0.0);
        self.speakers.fill(0.0);
        self.cursor = 0;
    }

    fn sample(&mut self, input: f32, listener: steam::CoordinateSystem, output: &mut [f32; 8]) {
        for (value, channel) in output.iter_mut().zip(self.channel_map) {
            if let Some(channel) = channel {
                *value += REFLECTION_GAIN * self.speakers[channel * BLOCK + self.cursor];
            }
        }
        self.input[self.cursor] = input;
        self.cursor += 1;
        if self.cursor == BLOCK {
            self.cursor = 0;
            if self.render_block(listener).is_err() {
                self.speakers.fill(0.0);
            }
        }
    }

    fn render_block(&mut self, orientation: steam::CoordinateSystem) -> Result<()> {
        let Some(params) = &self.params else {
            return Ok(());
        };
        let input = steam::AudioBufferRef::try_new(&self.input, 1)?;
        self.reflection.apply(
            params,
            &input,
            &mut steam::AudioBufferMut::try_new(&mut self.field, IR_CHANNELS)?,
        )?;
        let field = steam::AudioBufferRef::try_new(&self.field, IR_CHANNELS)?;
        self.rotation.apply(
            &steam::AmbisonicsRotationEffectParams {
                orientation,
                order: 1,
            },
            &field,
            &mut steam::AudioBufferMut::try_new(&mut self.rotated, IR_CHANNELS)?,
        )?;
        let rotated = steam::AudioBufferRef::try_new(&self.rotated, IR_CHANNELS)?;
        self.panning.apply(
            &steam::AmbisonicsPanningEffectParams { order: 1 },
            &rotated,
            &mut steam::AudioBufferMut::try_new(
                &mut self.speakers[..self.count * BLOCK],
                self.count,
            )?,
        )?;
        Ok(())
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
    wet: [Wet; SOURCES],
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
    ) -> Result<Self> {
        let context = steam::Context::try_new(&steam::ContextSettings::new())?;
        let settings = steam::AudioSettings {
            sampling_rate: rate as u32,
            frame_size: BLOCK as u32,
        };
        let layout = Layout::new(speakers);
        let wet = try_sources(|_| Wet::new(&context, &settings, &layout))?;
        let simulation = Simulation::new(&context, geometry, &settings)?;
        let worker = Worker::start(simulation, exchange)?;
        eprintln!(
            "Steam Audio actif à {} Hz ({} canaux principaux)",
            rate, wet[0].count
        );
        Ok(Self {
            voices: std::array::from_fn(|_| Voice::new(rate)),
            wet,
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
            for wet in &mut self.wet {
                wet.reset();
            }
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
            for (wet, params) in self.wet.iter_mut().zip(paths) {
                wet.params = Some(params);
            }
        }
        let (right, _, ahead) = pose.axes();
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
        for ((voice, sample), bands) in self.voices.iter_mut().zip(arrived).zip(self.bands) {
            let sample = voice.filter(sample, bands, self.gain_smooth, self.filters);
            for ((value, gain), target) in out.iter_mut().zip(&mut voice.pan).zip(voice.target_pan)
            {
                *gain += (target - *gain) * self.smooth;
                *value += sample * *gain;
            }
        }
        // Steam Audio measures reflections relative to the direct arrival.
        for ((wet, signal), impact) in self.wet.iter_mut().zip(arrived).zip(impacts.scene) {
            wet.sample(signal + impact, self.listener, out);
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
            .unwrap();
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
            vertices: [
                vec3(0.0, -20.0, -20.0),
                vec3(0.0, -20.0, 20.0),
                vec3(0.0, 20.0, 20.0),
                vec3(0.0, 20.0, -20.0),
            ]
            .map(point)
            .to_vec(),
            triangles: vec![steam::Triangle::new(0, 1, 2), steam::Triangle::new(0, 2, 3)],
            materials: vec![3; 2],
        }
    }

    fn pose(listener: Vec3, source: Vec3) -> Pose {
        Pose {
            listener,
            ahead: Vec3::Z,
            up: Vec3::Y,
            sources: [source; SOURCES],
            cut: 1,
            enabled: true,
        }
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

        let mut wet = Wet::new(&context, &settings, &Layout::new(&[1, 2, 4, 8, 16, 32]))?;
        wet.params = ir.map(|[engine, ..]| engine);
        let mut voice = Voice::new(settings.sampling_rate as f32);
        voice.target_delay =
            listener.distance(clear.sources[0]) * settings.sampling_rate as f32 / SPEED_OF_SOUND;
        voice.delay = voice.target_delay;
        let mut peak = (0.0_f32, 0);
        let mut onset = None;
        for frame in 0..(settings.sampling_rate as usize / 2) {
            let mut out = [0.0; 8];
            let arrived = voice.propagate(f32::from(frame == 0), 1.0);
            wet.sample(arrived, clear.listener_space(), &mut out);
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
        let mut renderer = Renderer::new(wall(), exchange.clone(), &[1, 2, 4, 8, 16, 32], RATE)?;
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
        let mut renderer = Renderer::new(wall(), exchange.clone(), &[1, 2, 4, 8, 16, 32], RATE)?;
        let mut view = pose(vec3(-3.0, 0.0, -4.0), vec3(-3.0, 0.0, 4.5));
        for (wheel, position) in view.sources[DIFFUSE_SOURCES..].iter_mut().enumerate() {
            position.z += wheel as f32;
        }
        let (_, paths) = simulation.step(view, true)?;
        *exchange.reflections.lock().unwrap() = Some((view.cut, paths.unwrap()));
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
        let mut renderer = Renderer::new(wall(), exchange.clone(), &[1, 2], RATE)?;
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
            let mut wet = Wet::new(&context, &settings, &Layout::new(&[1, 2]))?;
            wet.params = Some(path);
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
                wet.sample(signal, view.listener_space(), &mut frame);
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
        let mut renderer = Renderer::new(geometry(), exchange.clone(), &[1, 2], RATE)?;
        let measure = |renderer: &mut Renderer, view: Pose, late: bool| -> Result<[f32; 5]> {
            let (bands, paths) = simulation.step(view, true)?;
            *exchange.reflections.lock().unwrap() = Some((view.cut, paths.unwrap()));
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
}
