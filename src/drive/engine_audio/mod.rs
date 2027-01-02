pub(super) mod acoustics;
mod bank;
mod calibration;
mod camera_dsp;
mod impact;
mod spatial;
mod tires;
#[cfg(all(test, not(feature = "demo")))]
mod audit;
#[cfg(windows)]
mod wasapi;
mod wav;

use std::{
    path::Path,
    sync::{
        Arc, Mutex,
        atomic::{
            AtomicU32,
            Ordering::{AcqRel, Acquire, Relaxed, Release},
            fence,
        },
    },
};

use super::{
    engine::IDLE_RPM,
    exhaust::{Exhaust, ExhaustSound},
    physics::{Car, Impacts, TireContact},
    terrain::SurfaceKind,
};
use crate::Result;
pub(super) use bank::AudioSource;
pub(in crate::drive) use camera_dsp::AudioCameraProfile;
use bank::{EngineMixer, config::BankMode};
use impact::{ImpactCommands, ImpactMixer};
use spatial::CarSound;
use tires::{TireMixer, tire_surface_levels};

const BASE_FREQUENCY: f32 = 22_050.0;
const VOLUME_SMOOTHING_TC_S: f32 = 0.012;

struct AudioTarget {
    volume: AtomicU32,
    rpm: AtomicU32,
    boost: AtomicU32,
    speed: AtomicU32,
    exhaust_damage: AtomicU32,
    throttle: AtomicU32,
    load: AtomicU32,
    interior: AtomicU32,
    cone_angle_deg: AtomicU32,
    listener_distance_m: AtomicU32,
    camera_profile: AtomicU32,
    audio_cut: AtomicU32,
    underbody_spray: AtomicU32,
    transients: AtomicEngineTransients,
    tires: [AtomicU32; 4],
    impacts: ImpactCommands,
    pending_bank: Mutex<Option<Box<EngineMixer>>>,
    retired_bank: Mutex<Option<Box<EngineMixer>>>,
    acoustics: Arc<acoustics::Exchange>,
}

#[derive(Clone, Copy)]
pub(super) struct CarAudio {
    rpm: f32,
    boost: f32,
    speed_kmh: f32,
    exhaust_damage: f32,
    under_load: bool,
    load: f32,
    limiter: u32,
    tires: [TireContact; 4],
}

impl From<&Car> for CarAudio {
    fn from(car: &Car) -> Self {
        let engine = car.powertrain.engine;
        Self {
            rpm: engine.rpm(),
            boost: engine.boost,
            speed_kmh: car.velocity.length() * 3.6,
            exhaust_damage: car.damage.exhaust_damage,
            under_load: engine.combustion >= 0.05 || engine.limiter_cut,
            load: engine.audio_load(),
            limiter: engine.limiter_cuts << 1 | u32::from(engine.limiter_cut),
            tires: car.tire_contacts,
        }
    }
}

#[derive(Clone, Copy, Default)]
struct EngineTransients {
    limiter: u32,
    exhaust: ExhaustSound,
    reset: u32,
}

#[derive(Default)]
struct AtomicEngineTransients {
    seq: AtomicU32,
    limiter: AtomicU32,
    detonation: AtomicU32,
    chatter: AtomicU32,
    reset: AtomicU32,
}

impl AtomicEngineTransients {
    fn publish(&self, limiter: u32, exhaust: ExhaustSound) {
        let s = self.seq.load(Relaxed);
        self.seq.store(s.wrapping_add(1), Release);
        fence(AcqRel);
        self.limiter.store(limiter, Relaxed);
        self.detonation.store(exhaust.detonation, Relaxed);
        self.chatter.store(exhaust.chatter, Relaxed);
        self.seq.store(s.wrapping_add(2), Release);
    }

    fn reset(&self) {
        let s = self.seq.load(Relaxed);
        self.seq.store(s.wrapping_add(1), Release);
        fence(AcqRel);
        self.limiter.store(0, Relaxed);
        self.detonation.store(0, Relaxed);
        self.chatter.store(0, Relaxed);
        let next_reset = self.reset.load(Relaxed).wrapping_add(1);
        self.reset.store(next_reset, Relaxed);
        self.seq.store(s.wrapping_add(2), Release);
    }

    fn try_load(&self) -> Option<EngineTransients> {
        let s1 = self.seq.load(Acquire);
        if s1 & 1 != 0 {
            return None;
        }
        let limiter = self.limiter.load(Relaxed);
        let detonation = self.detonation.load(Relaxed);
        let chatter = self.chatter.load(Relaxed);
        let reset = self.reset.load(Relaxed);
        fence(Acquire);
        let s2 = self.seq.load(Acquire);
        if s1 == s2 {
            Some(EngineTransients {
                limiter,
                exhaust: ExhaustSound {
                    detonation,
                    chatter,
                },
                reset,
            })
        } else {
            None
        }
    }
}

pub(super) struct EngineAudio {
    #[cfg(windows)]
    _stream: Option<wasapi::Stream>,
    target: Arc<AudioTarget>,
}

impl Drop for EngineAudio {
    fn drop(&mut self) {
        #[cfg(windows)]
        drop(self._stream.take());
        self.target.acoustics.clear_cached_outputs();
    }
}

impl EngineAudio {
    pub(super) fn start_with_volume(
        game: &Path,
        sound: Option<AudioSource<'_>>,
        volume: f32,
        idle_rpm: f32,
        redline_rpm: f32,
        exhaust: &mut Exhaust,
        geometry: acoustics::Geometry,
        binaural: bool,
    ) -> Result<Self> {
        let mut engine = sound.and_then(|source| {
            source
                .load(game)
                .inspect_err(|error| eprintln!("Son moteur indisponible : {error}"))
                .ok()
        });
        if let Some(engine) = &mut engine {
            engine.engine_idle_rpm = idle_rpm;
            engine.engine_redline_rpm = redline_rpm;
            engine.rpm = idle_rpm;
            *exhaust = Exhaust::from_tracks_with_profile(
                engine.detonation_tracks(),
                engine.backfire_profile(),
            );
        }
        let path = game.join("Sounds/surface.bfl");
        let tires = match TireMixer::load(&path) {
            Ok(tires) => Some(tires),
            Err(error) => {
                eprintln!("Ripage indisponible dans {} : {error}", path.display());
                None
            }
        };
        let impacts = match ImpactMixer::load(game) {
            Ok(impacts) => Some(impacts),
            Err(error) => {
                eprintln!("Sons de collision indisponibles : {error}");
                None
            }
        };
        let mixer = DriveMixer {
            engine,
            tires,
            impacts,
            geometry,
            binaural,
        };
        let target = Arc::new(AudioTarget {
            volume: AtomicU32::new(volume.to_bits()),
            rpm: AtomicU32::new(idle_rpm.to_bits()),
            boost: AtomicU32::new(0),
            speed: AtomicU32::new(0.0_f32.to_bits()),
            exhaust_damage: AtomicU32::new(0.0_f32.to_bits()),
            throttle: AtomicU32::new(0),
            load: AtomicU32::new(0.0_f32.to_bits()),
            interior: AtomicU32::new(0),
            cone_angle_deg: AtomicU32::new(15.0_f32.to_bits()),
            listener_distance_m: AtomicU32::new(4.0_f32.to_bits()),
            camera_profile: AtomicU32::new(AudioCameraProfile::Exterior as u32),
            audio_cut: AtomicU32::new(0),
            underbody_spray: AtomicU32::new(0),
            transients: AtomicEngineTransients::default(),
            tires: Default::default(),
            impacts: Default::default(),
            pending_bank: Mutex::default(),
            retired_bank: Mutex::default(),
            acoustics: Default::default(),
        });
        #[cfg(windows)]
        let stream = wasapi::Stream::start(mixer, target.clone())?;
        #[cfg(not(windows))]
        let _ = mixer;
        Ok(Self {
            #[cfg(windows)]
            _stream: Some(stream),
            target,
        })
    }

    pub(super) fn volume(&self, gain: f32) {
        self.target.volume.store(gain.to_bits(), Relaxed);
    }

    pub(super) fn impacts(&self, impacts: Impacts) {
        self.target.impacts.send(impacts);
    }

    pub(super) fn reset_transients(&self) {
        self.target.impacts.reset();
        self.target.transients.reset();
    }

    pub(super) fn acoustic_pose(&self, pose: acoustics::Pose) {
        *self
            .target
            .acoustics
            .pose
            .lock()
            .unwrap_or_else(|e| e.into_inner()) = Some(pose);
    }

    pub(super) fn set_listener_context(&self, interior: bool, cone_angle_deg: f32, distance_m: f32) {
        self.target.interior.store(u32::from(interior), Relaxed);
        self.target
            .cone_angle_deg
            .store(cone_angle_deg.clamp(0.0, 180.0).to_bits(), Relaxed);
        self.target
            .listener_distance_m
            .store(distance_m.max(0.0).to_bits(), Relaxed);
    }

    pub(super) fn set_camera_profile(&self, profile: AudioCameraProfile, cut: u32) {
        self.target.camera_profile.store(profile as u32, Relaxed);
        self.target.audio_cut.store(cut, Relaxed);
    }

    /// Publishes underbody gravel/mud impact intensity and wetness (0.0..1.0) without GPU readback.
    pub(super) fn set_underbody_spray(&self, intensity: f32, wetness: f32) {
        let i_u16 = (intensity.clamp(0.0, 1.0) * 65535.0).round() as u32;
        let w_u16 = (wetness.clamp(0.0, 1.0) * 65535.0).round() as u32;
        self.target
            .underbody_spray
            .store(i_u16 | (w_u16 << 16), Relaxed);
    }

    pub(super) fn update(
        &self,
        car: CarAudio,
        exhaust: ExhaustSound,
        paused: bool,
        launching: bool,
    ) {
        self.target.rpm.store(car.rpm.to_bits(), Relaxed);
        self.target.boost.store(car.boost.to_bits(), Relaxed);
        self.target.speed.store(car.speed_kmh.to_bits(), Relaxed);
        self.target
            .exhaust_damage
            .store(car.exhaust_damage.clamp(0.0, 1.0).to_bits(), Relaxed);
        let throttle = u32::from(launching || car.under_load)
            | u32::from(paused) << 1
            | u32::from(launching) << 2;
        self.target.throttle.store(throttle, Relaxed);
        let load = if launching {
            1.0
        } else {
            car.load.clamp(0.0, 1.0)
        };
        self.target.load.store(load.to_bits(), Relaxed);
        self.target.transients.publish(car.limiter, exhaust);
        for (contact, target) in car.tires.into_iter().zip(&self.target.tires) {
            // Publish matching speeds and surface in one write, in quarter m/s.
            let slip = (contact.slip_speed * 4.0).round().clamp(0.0, 255.0) as u32;
            let rolling = (contact.rolling_speed * 4.0).round().clamp(0.0, 255.0) as u32;
            target.store(
                (u32::from(contact.surface) << 16) | rolling << 8 | slip,
                Relaxed,
            );
        }
    }
}

struct DriveMixer {
    engine: Option<EngineMixer>,
    tires: Option<TireMixer>,
    impacts: Option<ImpactMixer>,
    geometry: acoustics::Geometry,
    binaural: bool,
}

struct Renderer {
    engine: Option<EngineMixer>,
    tires: Option<TireMixer>,
    impacts: Option<ImpactMixer>,
    channels: usize,
    sample_rate: f32,
    engine_smoothing: f32,
    tire_smoothing: f32,
    volume_smoothing: f32,
    smoothed_volume: f32,
    geometry: acoustics::Geometry,
    binaural: bool,
    acoustics: Option<acoustics::Renderer>,
    acoustic_pose: Option<acoustics::Pose>,
    camera_dsp: camera_dsp::CameraDsp,
    underbody: UnderbodyCrackle,
    last_audio_cut: u32,
}

/// Allocation-free procedural gravel / wet mud underbody impact crackle.
struct UnderbodyCrackle {
    rng: u32,
    lp_l: f32,
    lp_r: f32,
    hp_l: f32,
    hp_r: f32,
    env_l: f32,
    env_r: f32,
    smoothed_intensity: f32,
}

impl Default for UnderbodyCrackle {
    fn default() -> Self {
        Self {
            rng: 0x5A3C_91F7,
            lp_l: 0.0,
            lp_r: 0.0,
            hp_l: 0.0,
            hp_r: 0.0,
            env_l: 0.0,
            env_r: 0.0,
            smoothed_intensity: 0.0,
        }
    }
}

impl UnderbodyCrackle {
    #[inline]
    fn rand01(&mut self) -> f32 {
        let mut x = self.rng;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.rng = x;
        (x as f32) * (1.0 / 4_294_967_296.0)
    }

    #[inline]
    fn sample_pair(
        &mut self,
        target_intensity: f32,
        wetness: f32,
        sample_rate: f32,
        paused: bool,
    ) -> (f32, f32) {
        let target = if paused { 0.0 } else { target_intensity.clamp(0.0, 1.0) };
        let smooth = 1.0 - (-24.0 / sample_rate.max(1.0)).exp();
        self.smoothed_intensity += (target - self.smoothed_intensity) * smooth;
        if self.smoothed_intensity < 1e-4 && self.env_l < 1e-4 && self.env_r < 1e-4 {
            return (0.0, 0.0);
        }
        let w = wetness.clamp(0.0, 1.0);
        let rate_hz = 12.0 + 78.0 * self.smoothed_intensity;
        let prob = (rate_hz / sample_rate.max(1.0)).clamp(0.0, 0.02);
        if self.rand01() < prob {
            self.env_l = (self.env_l + 0.35 + 0.65 * self.rand01()).min(1.0);
        }
        if self.rand01() < prob {
            self.env_r = (self.env_r + 0.35 + 0.65 * self.rand01()).min(1.0);
        }
        let decay = (-((1.0 - w * 0.55) * 420.0 + 180.0) / sample_rate.max(1.0)).exp();
        self.env_l *= decay;
        self.env_r *= decay;

        let n_l = self.rand01() * 2.0 - 1.0;
        let n_r = self.rand01() * 2.0 - 1.0;
        // Dry gravel: crisp 1.8-4.2 kHz rattle. Wet mud/water: duller 450-1100 Hz patter.
        let lp_hz = 4200.0 + (1100.0 - 4200.0) * w;
        let hp_hz = 1800.0 + (450.0 - 1800.0) * w;
        let alpha_lp = (lp_hz * std::f32::consts::TAU / sample_rate.max(1.0)).clamp(0.01, 0.95);
        let alpha_hp = (hp_hz * std::f32::consts::TAU / sample_rate.max(1.0)).clamp(0.005, 0.85);
        self.lp_l += (n_l - self.lp_l) * alpha_lp;
        self.lp_r += (n_r - self.lp_r) * alpha_lp;
        self.hp_l += (self.lp_l - self.hp_l) * alpha_hp;
        self.hp_r += (self.lp_r - self.hp_r) * alpha_hp;
        let max_gain = calibration::spl_to_linear(calibration::UNDERBODY_GRAVEL_MAX_SPL_DB)
            * self.smoothed_intensity;
        let out_l = (self.lp_l - self.hp_l) * self.env_l * max_gain;
        let out_r = (self.lp_r - self.hp_r) * self.env_r * max_gain;
        (out_l, out_r)
    }
}

impl Renderer {
    fn volume_smoothing_coeff(sample_rate: f32) -> f32 {
        1.0 - (-1.0 / (VOLUME_SMOOTHING_TC_S * sample_rate.max(1.0))).exp()
    }

    fn new(
        mixer: DriveMixer,
        speakers: &[u32],
        sample_rate: f32,
        target: &AudioTarget,
    ) -> Result<Self> {
        let geometry = mixer.geometry;
        let binaural = mixer.binaural;
        let acoustics = acoustics::Renderer::new(
            geometry.clone(),
            target.acoustics.clone(),
            speakers,
            sample_rate,
            acoustics::binaural_enabled(binaural),
        )
        .map_err(|error| format!("Steam Audio indisponible : {error}"))?;
        let initial_volume =
            finite_or(f32::from_bits(target.volume.load(Relaxed)), 0.0).clamp(0.0, 1.0);
        Ok(Self {
            engine: mixer.engine,
            tires: mixer.tires,
            impacts: mixer.impacts,
            channels: speakers.len(),
            sample_rate,
            engine_smoothing: 1.0 - (-65.0 / sample_rate).exp(),
            tire_smoothing: 1.0 - (-35.0 / sample_rate).exp(),
            volume_smoothing: Self::volume_smoothing_coeff(sample_rate),
            smoothed_volume: initial_volume,
            geometry,
            binaural,
            acoustics: Some(acoustics),
            acoustic_pose: None,
            camera_dsp: camera_dsp::CameraDsp::new(sample_rate),
            underbody: UnderbodyCrackle::default(),
            last_audio_cut: target.audio_cut.load(Relaxed),
        })
    }

    #[cfg(windows)]
    fn reopen(&mut self, speakers: &[u32], sample_rate: f32, target: &AudioTarget) {
        self.channels = speakers.len();
        self.sample_rate = sample_rate;
        self.engine_smoothing = 1.0 - (-65.0 / sample_rate).exp();
        self.tire_smoothing = 1.0 - (-35.0 / sample_rate).exp();
        self.volume_smoothing = Self::volume_smoothing_coeff(sample_rate);
        self.camera_dsp.set_sample_rate(sample_rate);
        target.acoustics.clear_cached_outputs();
        self.acoustics = None;
        self.acoustics = acoustics::Renderer::new(
            self.geometry.clone(),
            target.acoustics.clone(),
            speakers,
            sample_rate,
            acoustics::binaural_enabled(self.binaural),
        )
        .inspect_err(|error| eprintln!("Steam Audio indisponible après réouverture : {error}"))
        .ok();
    }

    fn write_output_frame(
        channels: usize,
        smoothed_volume: &mut f32,
        volume_smoothing: f32,
        frame: &[f32; 8],
        target_volume: f32,
        write: &mut impl FnMut(f32),
    ) {
        *smoothed_volume += (target_volume - *smoothed_volume) * volume_smoothing;
        if !smoothed_volume.is_finite() || (*smoothed_volume < 1e-6 && target_volume == 0.0) {
            *smoothed_volume = 0.0;
        }
        let out_volume = *smoothed_volume;
        for channel in 0..channels {
            let sample = limit_peak(frame.get(channel).copied().unwrap_or_default()) * out_volume;
            write(if sample.is_finite() { sample } else { 0.0 });
        }
    }

    fn render(&mut self, frames: usize, target: &AudioTarget, mut write: impl FnMut(f32)) {
        let rate = self.sample_rate;
        let volume = finite_or(f32::from_bits(target.volume.load(Relaxed)), 0.0).clamp(0.0, 1.0);
        let rpm = finite_or(f32::from_bits(target.rpm.load(Relaxed)), IDLE_RPM);
        let boost = finite_or(f32::from_bits(target.boost.load(Relaxed)), 0.0);
        let speed = finite_or(f32::from_bits(target.speed.load(Relaxed)), 0.0);
        let exhaust_damage =
            finite_or(f32::from_bits(target.exhaust_damage.load(Relaxed)), 0.0).clamp(0.0, 1.0);
        let throttle = target.throttle.load(Relaxed);
        let load = finite_or(f32::from_bits(target.load.load(Relaxed)), 0.0).clamp(0.0, 1.0);
        let interior = f32::from(target.interior.load(Relaxed) & 1 != 0);
        let cone_angle_deg =
            finite_or(f32::from_bits(target.cone_angle_deg.load(Relaxed)), 15.0).clamp(0.0, 180.0);
        let listener_distance_m =
            finite_or(f32::from_bits(target.listener_distance_m.load(Relaxed)), 4.0).max(0.0);
        let camera_profile = AudioCameraProfile::from_u32(target.camera_profile.load(Relaxed));
        let audio_cut = target.audio_cut.load(Relaxed);
        if audio_cut != self.last_audio_cut {
            self.last_audio_cut = audio_cut;
            self.camera_dsp.on_cut(camera_profile);
        } else {
            self.camera_dsp.set_profile(camera_profile);
        }
        let paused = throttle & 2 != 0;
        if let Ok(mut pending) = target.pending_bank.try_lock()
            && let Some(mut next) = pending.take()
        {
            if let Some(current) = &self.engine {
                next.rpm = current.rpm;
            }
            next.fade_in = 0.0;
            let previous = self.engine.replace(*next);
            if let Some(old) = previous
                && let Ok(mut retired) = target.retired_bank.try_lock()
            {
                *retired = Some(Box::new(old));
            }
        }
        let mut acoustic = {
            if let Ok(pose) = target.acoustics.pose.try_lock() {
                self.acoustic_pose = *pose;
            }
            self.acoustic_pose
                .filter(|pose| pose.enabled && !paused)
                .and_then(|pose| {
                    let renderer = self.acoustics.as_mut()?;
                    renderer.update(&target.acoustics, pose);
                    Some(renderer)
                })
        };
        if let Some(engine) = &mut self.engine {
            engine.under_load = throttle & 1 != 0;
            engine.target_load =
                if matches!(engine.config.mode, BankMode::RpmLayers | BankMode::Multitrack) {
                    load
                } else {
                    f32::from(engine.under_load)
                };
            engine.target_interior = interior;
            engine.target_cone_angle = cone_angle_deg;
            engine.target_listener_distance = listener_distance_m;
            engine.set_launch(throttle & 4 != 0);
            engine.target_exhaust_damage = exhaust_damage;
            if let Some(transients) = target.transients.try_load() {
                engine.set_transients(transients);
            }
            engine.prepare_control_block(frames);
        }
        if let Some(impacts) = &mut self.impacts {
            impacts.receive(&target.impacts, |position| {
                if let Some(renderer) = acoustic.as_ref() {
                    return renderer.impact_time(position);
                }
                0.0
            });
        }
        let impact_routes = acoustic
            .as_ref()
            .zip(self.impacts.as_ref())
            .map(|(renderer, impacts)| impacts.routes(|position| renderer.impact_route(position)));
        let tires = target.tires.each_ref().map(|contact| {
            let packed = contact.load(Relaxed);
            TireContact {
                slip_speed: f32::from(packed as u8) * 0.25,
                rolling_speed: f32::from((packed >> 8) as u8) * 0.25,
                surface: (packed >> 16) as u16,
            }
        });
        let tire_levels = tires.map(|contact| {
            tire_surface_levels(
                SurfaceKind::from_id(contact.surface),
                contact.slip_speed,
                contact.rolling_speed,
                speed,
            )
        });
        let tire_step = BASE_FREQUENCY * (0.78 + 0.40 * ramp(speed, 0.0, 110.0)) / rate;
        let ub_packed = target.underbody_spray.load(Relaxed);
        let ub_intensity = f32::from(ub_packed as u16) * (1.0 / 65535.0);
        let ub_wetness = f32::from((ub_packed >> 16) as u16) * (1.0 / 65535.0);
        for _ in 0..frames {
            let mut sound = self
                .engine
                .as_mut()
                .map_or_else(CarSound::default, |engine| {
                    engine.sample(rpm, speed, boost, rate, self.engine_smoothing, paused)
                });
            if let Some(tires) = &mut self.tires {
                sound.tires = tires.sample(tire_step, tire_levels, self.tire_smoothing);
            }
            let (ub_l, ub_r) = self.underbody.sample_pair(ub_intensity, ub_wetness, rate, paused);
            if let Some(acoustics) = acoustic.as_mut() {
                let [fl, fr, rl, rr] = sound.tires;
                let mut frame = [0.0; 8];
                let reflections = self
                    .impacts
                    .as_mut()
                    .zip(impact_routes.as_ref())
                    .map(|(impacts, routes)| impacts.mix_spatial(rate, routes, &mut frame))
                    .unwrap_or_default();
                acoustics.frame(
                    [sound.engine, sound.exhaust, fl, fr, rl + ub_l, rr + ub_r],
                    reflections,
                    &mut frame,
                );
                self.camera_dsp.process_frame(&mut frame, self.channels);
                Self::write_output_frame(
                    self.channels,
                    &mut self.smoothed_volume,
                    self.volume_smoothing,
                    &frame,
                    volume,
                    &mut write,
                );
                continue;
            }
            self.smoothed_volume += (volume - self.smoothed_volume) * self.volume_smoothing;
            if !self.smoothed_volume.is_finite() || (self.smoothed_volume < 1e-6 && volume == 0.0)
            {
                self.smoothed_volume = 0.0;
            }
            for _ in 0..self.channels {
                write(0.0);
            }
        }
    }
}

pub(super) fn ramp(value: f32, start: f32, end: f32) -> f32 {
    ((value - start) / (end - start)).clamp(0.0, 1.0)
}

pub(super) fn smoothstep(value: f32, start: f32, end: f32) -> f32 {
    let t = ramp(value, start, end);
    t * t * (3.0 - 2.0 * t)
}

fn finite_or(value: f32, fallback: f32) -> f32 {
    if value.is_finite() { value } else { fallback }
}

pub(super) fn limit_peak(sample: f32) -> f32 {
    if !sample.is_finite() {
        return 0.0;
    }
    let excess = (sample.abs() - 0.85).max(0.0);
    if excess == 0.0 {
        sample
    } else {
        sample.signum() * (0.85 + 0.15 * excess / (0.15 + excess))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bank::{config::BankConfig, tests::synthetic_bank};

    #[test]
    fn limit_peak_filters_non_finite_and_soft_clips() {
        assert_eq!(limit_peak(f32::NAN), 0.0);
        assert_eq!(limit_peak(f32::INFINITY), 0.0);
        assert_eq!(limit_peak(f32::NEG_INFINITY), 0.0);
        assert_eq!(limit_peak(0.5), 0.5);
        assert!(limit_peak(2.0) > 0.85 && limit_peak(2.0) < 1.0);
        assert!(limit_peak(-5.0) < -0.85 && limit_peak(-5.0) > -1.0);
    }

    #[test]
    fn atomic_transients_publishes_and_resets_consistently() {
        let transients = AtomicEngineTransients::default();
        let exhaust = ExhaustSound {
            detonation: (2 << 11) | (1 << 8) | 180,
            chatter: 5,
        };
        transients.publish(7, exhaust);
        let loaded = transients.try_load().expect("stable snapshot");
        assert_eq!(loaded.limiter, 7);
        assert_eq!(loaded.exhaust, exhaust);
        assert_eq!(loaded.reset, 0);

        transients.reset();
        let after_reset = transients.try_load().expect("stable after reset");
        assert_eq!(after_reset.limiter, 0);
        assert_eq!(after_reset.exhaust, ExhaustSound::default());
        assert_eq!(after_reset.reset, 1);
    }

    #[test]
    fn underbody_crackle_is_silent_when_idle_and_bounded_when_active() {
        let mut crackle = UnderbodyCrackle::default();
        for _ in 0..256 {
            let (l, r) = crackle.sample_pair(0.0, 0.0, 48_000.0, false);
            assert_eq!(l, 0.0);
            assert_eq!(r, 0.0);
        }
        let max_lin = calibration::spl_to_linear(calibration::UNDERBODY_GRAVEL_MAX_SPL_DB) * 1.1;
        let mut energy = 0.0_f32;
        for _ in 0..4096 {
            let (l, r) = crackle.sample_pair(1.0, 0.0, 48_000.0, false);
            assert!(l.is_finite() && r.is_finite());
            assert!(l.abs() <= max_lin && r.abs() <= max_lin);
            energy += l.abs() + r.abs();
        }
        assert!(energy > 0.01, "expected audible underbody crackle impulses");
    }

    #[test]
    fn hot_swap_bank_transitions_without_nan_and_retires_old_bank() {
        let initial = synthetic_bank(BankConfig::default());
        let mut alt_config = BankConfig::default();
        alt_config.stem = Some("alt".to_owned());
        let replacement = synthetic_bank(alt_config);
        let target = AudioTarget {
            volume: AtomicU32::new(1.0_f32.to_bits()),
            rpm: AtomicU32::new(4_000.0_f32.to_bits()),
            boost: AtomicU32::new(0.0_f32.to_bits()),
            speed: AtomicU32::new(50.0_f32.to_bits()),
            exhaust_damage: AtomicU32::new(0.0_f32.to_bits()),
            throttle: AtomicU32::new(1),
            load: AtomicU32::new(1.0_f32.to_bits()),
            interior: AtomicU32::new(0),
            cone_angle_deg: AtomicU32::new(15.0_f32.to_bits()),
            listener_distance_m: AtomicU32::new(4.0_f32.to_bits()),
            camera_profile: AtomicU32::new(AudioCameraProfile::Exterior as u32),
            audio_cut: AtomicU32::new(0),
            underbody_spray: AtomicU32::new(0),
            transients: AtomicEngineTransients::default(),
            tires: Default::default(),
            impacts: Default::default(),
            pending_bank: Mutex::new(None),
            retired_bank: Mutex::new(None),
            acoustics: Default::default(),
        };
        let mut renderer = Renderer {
            engine: Some(initial),
            tires: None,
            impacts: None,
            channels: 2,
            sample_rate: 48_000.0,
            engine_smoothing: 1.0 - (-65.0 / 48_000.0_f32).exp(),
            tire_smoothing: 1.0 - (-35.0 / 48_000.0_f32).exp(),
            volume_smoothing: Renderer::volume_smoothing_coeff(48_000.0),
            smoothed_volume: 1.0,
            geometry: acoustics::Geometry::new(
                &crate::drive::Terrain::from_geometry(Vec::new(), std::iter::empty()),
                &crate::drive::Obstacles::default(),
            ),
            binaural: false,
            acoustics: None,
            acoustic_pose: None,
            camera_dsp: camera_dsp::CameraDsp::new(48_000.0),
            underbody: UnderbodyCrackle::default(),
            last_audio_cut: 0,
        };
        let mut out = Vec::new();
        renderer.render(128, &target, |s| out.push(s));
        assert!(out.iter().all(|s| s.is_finite()));

        *target.pending_bank.lock().unwrap() = Some(Box::new(replacement));
        out.clear();
        renderer.render(128, &target, |s| out.push(s));
        assert!(out.iter().all(|s| s.is_finite()));
        assert!(target.pending_bank.lock().unwrap().is_none());
        assert!(target.retired_bank.lock().unwrap().is_some());
    }

    #[test]
    fn volume_is_purely_linear_after_limit_peak() {
        let make_renderer = |initial_vol: f32| Renderer {
            engine: None,
            tires: None,
            impacts: None,
            channels: 2,
            sample_rate: 48_000.0,
            engine_smoothing: 1.0 - (-65.0 / 48_000.0_f32).exp(),
            tire_smoothing: 1.0 - (-35.0 / 48_000.0_f32).exp(),
            volume_smoothing: Renderer::volume_smoothing_coeff(48_000.0),
            smoothed_volume: initial_vol,
            geometry: acoustics::Geometry::new(
                &crate::drive::Terrain::from_geometry(Vec::new(), std::iter::empty()),
                &crate::drive::Obstacles::default(),
            ),
            binaural: false,
            acoustics: None,
            acoustic_pose: None,
            camera_dsp: camera_dsp::CameraDsp::new(48_000.0),
            underbody: UnderbodyCrackle::default(),
            last_audio_cut: 0,
        };
        let mut high = make_renderer(1.0);
        let mut low = make_renderer(0.1);

        // Stabilize volume smoothing (already initialized, run warm-up frames as well).
        let warmup = [0.0_f32; 8];
        let mut sink = |_s: f32| {};
        for _ in 0..4096 {
            Renderer::write_output_frame(
                high.channels,
                &mut high.smoothed_volume,
                high.volume_smoothing,
                &warmup,
                1.0,
                &mut sink,
            );
            Renderer::write_output_frame(
                low.channels,
                &mut low.smoothed_volume,
                low.volume_smoothing,
                &warmup,
                0.1,
                &mut sink,
            );
        }

        let mut out_high = Vec::with_capacity(512);
        let mut out_low = Vec::with_capacity(512);
        for i in 0..256 {
            // Signal deliberately exceeds limit_peak knee (0.85) to guarantee saturation.
            let phase = i as f32 * 0.17;
            let frame = [
                3.5 * phase.sin(),
                -4.2 * (phase * 1.3).cos(),
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            ];
            let mut push_high = |s: f32| out_high.push(s);
            let mut push_low = |s: f32| out_low.push(s);
            Renderer::write_output_frame(
                high.channels,
                &mut high.smoothed_volume,
                high.volume_smoothing,
                &frame,
                1.0,
                &mut push_high,
            );
            Renderer::write_output_frame(
                low.channels,
                &mut low.smoothed_volume,
                low.volume_smoothing,
                &frame,
                0.1,
                &mut push_low,
            );
        }

        assert_eq!(out_high.len(), out_low.len());
        let max_err = out_low
            .iter()
            .zip(&out_high)
            .map(|(l, h)| (l - 0.1 * h).abs())
            .fold(0.0_f32, f32::max);
        assert!(
            max_err < 1e-4,
            "volume invariance violated: max_err={max_err}"
        );
        // Confirm the signal actually saturated limit_peak (> 0.85 at volume 1.0).
        let max_high = out_high.iter().map(|s| s.abs()).fold(0.0_f32, f32::max);
        assert!(max_high > 0.85, "test signal did not hit limit_peak: {max_high}");
    }

    #[test]
    fn volume_invariance_holds_for_all_camera_profiles() {
        let sr = 48_000.0;
        let coeff = Renderer::volume_smoothing_coeff(sr);
        for profile in [
            AudioCameraProfile::Exterior,
            AudioCameraProfile::Cockpit,
            AudioCameraProfile::Onboard,
            AudioCameraProfile::ReplayTv,
        ] {
            let mut dsp_high = camera_dsp::CameraDsp::new(sr);
            let mut dsp_low = camera_dsp::CameraDsp::new(sr);
            dsp_high.on_cut(profile);
            dsp_low.on_cut(profile);
            let mut vol_high = 1.0_f32;
            let mut vol_low = 0.1_f32;
            let mut max_err = 0.0_f32;

            for i in 0..2_048 {
                let phase = i as f32 * 0.11;
                let base = [
                    1.8 * phase.sin(),
                    -1.4 * (phase * 1.7).cos(),
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                ];
                let mut f_high = base;
                let mut f_low = base;
                dsp_high.process_frame(&mut f_high, 2);
                dsp_low.process_frame(&mut f_low, 2);

                let mut out_h = [0.0_f32; 2];
                let mut idx_h = 0usize;
                Renderer::write_output_frame(2, &mut vol_high, coeff, &f_high, 1.0, &mut |s| {
                    out_h[idx_h] = s;
                    idx_h += 1;
                });
                let mut out_l = [0.0_f32; 2];
                let mut idx_l = 0usize;
                Renderer::write_output_frame(2, &mut vol_low, coeff, &f_low, 0.1, &mut |s| {
                    out_l[idx_l] = s;
                    idx_l += 1;
                });

                for ch in 0..2 {
                    max_err = max_err.max((out_l[ch] - 0.1 * out_h[ch]).abs());
                }
            }
            assert!(
                max_err < 1e-5,
                "volume invariance failed for {profile:?}: max_err={max_err}"
            );
        }
    }
}
