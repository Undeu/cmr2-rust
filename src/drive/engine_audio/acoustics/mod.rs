mod geometry;
mod reflections;
mod simulation;
#[cfg(test)]
mod tests;
mod wet_bus;

use std::sync::{Arc, Mutex};

use audionimbus as steam;
use glam::{Vec2, Vec3, vec2, vec3};

use crate::Result;

pub(in crate::drive) use geometry::Geometry;
use geometry::{diffuse_gain, distance_gain, point};
use reflections::{DirectBinaural, Diffuse, EarlyReflections, LateReflections, Voice};
use simulation::{Simulation, Worker, simulation_threads, try_sources};
use wet_bus::{AsyncWetBus, WetBus, WetProcessor, async_convolution_enabled};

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
const TICK: std::time::Duration = std::time::Duration::from_millis(33);

type Reflections = steam::ReflectionEffectParams<steam::Convolution>;
type ReflectionPaths = [Reflections; SOURCES];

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
