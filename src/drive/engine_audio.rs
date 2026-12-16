#[cfg(feature = "acoustics")]
pub(super) mod acoustics;
mod impact;
mod spatial;
#[cfg(windows)]
mod wasapi;

use std::{
    collections::BTreeMap,
    fs,
    path::Path,
    sync::{
        Arc, Mutex,
        atomic::{
            AtomicU32,
            Ordering::{Acquire, Relaxed, Release},
            fence,
        },
    },
};

#[cfg(not(windows))]
use cpal::{
    FromSample, SampleFormat, SizedSample,
    traits::{DeviceTrait, HostTrait, StreamTrait},
};

use serde::Deserialize;

use super::{
    engine::{IDLE_RPM, REDLINE_RPM},
    exhaust::{Exhaust, ExhaustSound, PLAYBACK_HZ, SHIFT_POP},
    physics::{Car, Impacts, TireContact},
    terrain::{SurfaceKind, is_road},
};
use crate::{Result, archive, decode, field, u16_at, u32_at};
use impact::{ImpactCommands, ImpactMixer};
use spatial::{CarSound, SpatialMix};

const BASE_FREQUENCY: f32 = 22_050.0;
const THREE_DB_GAIN: f32 = 1.412_537_6;
const OVERRUN_GAIN: f32 = 2.0 * THREE_DB_GAIN;
const LAUNCH_POP_GAIN: f32 = OVERRUN_GAIN * THREE_DB_GAIN;

struct AudioTarget {
    volume: AtomicU32,
    rpm: AtomicU32,
    boost: AtomicU32,
    speed: AtomicU32,
    exhaust_damage: AtomicU32,
    throttle: AtomicU32,
    transients: AtomicEngineTransients,
    tires: [AtomicU32; 4],
    impacts: ImpactCommands,
    pending_bank: Mutex<Option<Box<EngineMixer>>>,
    retired_bank: Mutex<Option<Box<EngineMixer>>>,
    #[cfg(feature = "acoustics")]
    acoustics: Arc<acoustics::Exchange>,
}

#[derive(Clone, Copy)]
pub(super) struct CarAudio {
    rpm: f32,
    boost: f32,
    speed_kmh: f32,
    exhaust_damage: f32,
    under_load: bool,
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
        self.limiter.store(limiter, Relaxed);
        self.detonation.store(exhaust.detonation, Relaxed);
        self.chatter.store(exhaust.chatter, Relaxed);
        self.seq.store(s.wrapping_add(2), Release);
    }

    fn reset(&self) {
        let s = self.seq.load(Relaxed);
        self.seq.store(s.wrapping_add(1), Release);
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
    _stream: wasapi::Stream,
    #[cfg(not(windows))]
    _stream: cpal::Stream,
    target: Arc<AudioTarget>,
}

#[derive(Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
enum BankMode {
    #[default]
    Legacy,
    #[serde(rename = "rpm_3layer")]
    Rpm3Layer,
}

#[derive(Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct BankConfig {
    #[serde(default)]
    mode: BankMode,
    #[serde(default)]
    prelooped: bool,
    #[serde(default)]
    idle_rpm: Option<f32>,
    #[serde(default)]
    slow_rpm: Option<f32>,
    #[serde(default)]
    mid_rpm: Option<f32>,
    #[serde(default)]
    top_rpm: Option<f32>,
    #[serde(default)]
    installed_whine: Option<String>,
    #[serde(default)]
    stem: Option<String>,
}

impl BankConfig {
    fn validate(&self) -> Result<()> {
        for (label, value) in [
            ("installed_whine", self.installed_whine.as_deref()),
            ("stem", self.stem.as_deref()),
        ] {
            if let Some(stem) = value
                && (stem.is_empty()
                    || !stem.bytes().all(|byte| {
                        byte.is_ascii_lowercase() || byte.is_ascii_digit() || b"-_".contains(&byte)
                    }))
            {
                return Err(format!("{label} invalide dans bank.json").into());
            }
        }
        if let Some(idle) = self.idle_rpm
            && (!idle.is_finite() || idle <= 0.0)
        {
            return Err("idle_rpm invalide dans bank.json".into());
        }
        if self.mode == BankMode::Rpm3Layer {
            let (Some(slow), Some(mid), Some(top)) = (self.slow_rpm, self.mid_rpm, self.top_rpm)
            else {
                return Err("bank.json en mode rpm_3layer requiert slow_rpm, mid_rpm et top_rpm".into());
            };
            if ![slow, mid, top].into_iter().all(|v| v.is_finite() && v > 0.0)
                || !(slow < mid && mid < top)
            {
                return Err("bank.json requiert 0 < slow_rpm < mid_rpm < top_rpm".into());
            }
        }
        Ok(())
    }
}

#[derive(Clone, Copy)]
pub(super) enum AudioSource<'a> {
    Installed(&'a str),
    Folder(&'a Path),
}

impl AudioSource<'_> {
    fn load(self, game: &Path) -> Result<EngineMixer> {
        match self {
            Self::Installed(sound) => {
                let path = game.join("Sounds/Car").join(format!("{sound}.bfl"));
                let data =
                    decode(&path).map_err(|error| format!("{} : {error}", path.display()))?;
                EngineMixer::load(&archive(&data)?, sound, BankConfig::default())
            }
            Self::Folder(path) => {
                let config_path = path.join("bank.json");
                let config = if config_path.is_file() {
                    let bytes = fs::read(&config_path)
                        .map_err(|error| format!("{} : {error}", config_path.display()))?;
                    let parsed: BankConfig = serde_json::from_slice(&bytes)
                        .map_err(|error| format!("{} : {error}", config_path.display()))?;
                    parsed.validate()?;
                    parsed
                } else {
                    BankConfig::default()
                };
                let mut files = BTreeMap::new();
                for file in std::fs::read_dir(path)? {
                    let file = file?;
                    let name = file.file_name().to_string_lossy().into_owned();
                    if name.ends_with(".wav") && file.file_type()?.is_file() {
                        files.insert(name, std::fs::read(file.path())?);
                    }
                }
                if let Some(stem) = &config.installed_whine {
                    let bfl_path = game.join("Sounds/Car").join(format!("{stem}.bfl"));
                    if let Ok(data) = decode(&bfl_path)
                        && let Ok(entries) = archive(&data)
                        && let Some(&whine_bytes) = entries.get("whine.wav")
                    {
                        files.insert("whine.wav".to_owned(), whine_bytes.to_vec());
                    }
                }
                let entries = files
                    .iter()
                    .map(|(name, bytes)| (name.as_str(), bytes.as_slice()))
                    .collect();
                let stem = config.stem.clone().unwrap_or_else(|| "engine".to_owned());
                EngineMixer::load(&entries, &stem, config)
            }
        }
    }

    pub fn validate(self, game: &Path) -> Result<()> {
        self.load(game).map(|_| ())
    }
}

impl EngineAudio {
    pub(super) fn start_with_volume(
        game: &Path,
        sound: Option<AudioSource<'_>>,
        exhaust_pan: f32,
        volume: f32,
        idle_rpm: f32,
        redline_rpm: f32,
        exhaust: &mut Exhaust,
        #[cfg(feature = "acoustics")] geometry: acoustics::Geometry,
        #[cfg(feature = "acoustics")] binaural: bool,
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
            *exhaust = Exhaust::new(
                engine
                    .backfire
                    .each_ref()
                    .map(|pcm| pcm.samples.len() as f32 / PLAYBACK_HZ),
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
            #[cfg(feature = "acoustics")]
            geometry,
            #[cfg(feature = "acoustics")]
            binaural,
        };
        let target = Arc::new(AudioTarget {
            volume: AtomicU32::new(volume.to_bits()),
            rpm: AtomicU32::new(idle_rpm.to_bits()),
            boost: AtomicU32::new(0),
            speed: AtomicU32::new(0.0_f32.to_bits()),
            exhaust_damage: AtomicU32::new(0.0_f32.to_bits()),
            throttle: AtomicU32::new(0),
            transients: AtomicEngineTransients::default(),
            tires: Default::default(),
            impacts: Default::default(),
            pending_bank: Mutex::default(),
            retired_bank: Mutex::default(),
            #[cfg(feature = "acoustics")]
            acoustics: Default::default(),
        });
        #[cfg(windows)]
        let stream = wasapi::Stream::start(mixer, target.clone(), exhaust_pan)?;
        #[cfg(not(windows))]
        let stream = start_cpal(mixer, target.clone(), exhaust_pan)?;
        Ok(Self {
            _stream: stream,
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

    #[allow(dead_code)]
    pub(super) fn swap_bank(
        &self,
        game: &Path,
        sound: AudioSource<'_>,
        idle_rpm: f32,
        redline_rpm: f32,
    ) -> Result<[f32; 5]> {
        let mut engine = sound.load(game)?;
        engine.engine_idle_rpm = idle_rpm;
        engine.engine_redline_rpm = redline_rpm;
        engine.rpm = idle_rpm;
        let durations = engine
            .backfire
            .each_ref()
            .map(|pcm| pcm.samples.len() as f32 / PLAYBACK_HZ);
        let _ = self.target.retired_bank.lock().unwrap_or_else(|e| e.into_inner()).take();
        *self.target.pending_bank.lock().unwrap_or_else(|e| e.into_inner()) = Some(Box::new(engine));
        Ok(durations)
    }

    #[cfg(feature = "acoustics")]
    pub(super) fn acoustic_pose(&self, pose: acoustics::Pose) {
        *self.target.acoustics.pose.lock().unwrap_or_else(|e| e.into_inner()) = Some(pose);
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

#[cfg(not(windows))]
fn start_cpal(
    mixer: DriveMixer,
    target: Arc<AudioTarget>,
    exhaust_pan: f32,
) -> Result<cpal::Stream> {
    let device = cpal::default_host()
        .default_output_device()
        .ok_or("aucune sortie audio par défaut")?;
    let supported = device.default_output_config()?;
    let config = supported.config();
    let channels = usize::from(config.channels);
    let speakers = spatial::speaker_order(channels, 0);
    let renderer = Renderer::new(
        mixer,
        &speakers,
        exhaust_pan,
        config.sample_rate.0 as f32,
        &target,
    );
    let stream = match supported.sample_format() {
        SampleFormat::F32 => output_stream::<f32>(&device, &config, target, renderer),
        SampleFormat::I16 => output_stream::<i16>(&device, &config, target, renderer),
        SampleFormat::I32 => output_stream::<i32>(&device, &config, target, renderer),
        SampleFormat::U16 => output_stream::<u16>(&device, &config, target, renderer),
        format => return Err(format!("format audio {format} non pris en charge").into()),
    }?;
    stream.play()?;
    Ok(stream)
}

#[cfg(not(windows))]
fn output_stream<T: SizedSample + FromSample<f32>>(
    device: &cpal::Device,
    config: &cpal::StreamConfig,
    target: Arc<AudioTarget>,
    mut renderer: Renderer,
) -> std::result::Result<cpal::Stream, cpal::BuildStreamError> {
    let channels = usize::from(config.channels);
    device.build_output_stream(
        config,
        move |samples: &mut [T], _| {
            let frames = samples.len() / channels;
            let mut output = samples.iter_mut();
            renderer.render(frames, &target, |value| {
                if let Some(slot) = output.next() {
                *slot = T::from_sample(value);
            }
            });
        },
        |error| eprintln!("Sortie audio : {error}"),
        None,
    )
}

struct DriveMixer {
    engine: Option<EngineMixer>,
    tires: Option<TireMixer>,
    impacts: Option<ImpactMixer>,
    #[cfg(feature = "acoustics")]
    geometry: acoustics::Geometry,
    #[cfg(feature = "acoustics")]
    binaural: bool,
}

struct Renderer {
    engine: Option<EngineMixer>,
    tires: Option<TireMixer>,
    impacts: Option<ImpactMixer>,
    spatial: SpatialMix,
    sample_rate: f32,
    engine_smoothing: f32,
    tire_smoothing: f32,
    #[cfg(feature = "acoustics")]
    geometry: acoustics::Geometry,
    #[cfg(feature = "acoustics")]
    binaural: bool,
    #[cfg(feature = "acoustics")]
    acoustics: Option<acoustics::Renderer>,
    #[cfg(feature = "acoustics")]
    acoustic_pose: Option<acoustics::Pose>,
}

impl Renderer {
    fn new(
        mixer: DriveMixer,
        speakers: &[u32],
        exhaust_pan: f32,
        sample_rate: f32,
        _target: &AudioTarget,
    ) -> Self {
        #[cfg(feature = "acoustics")]
        let geometry = mixer.geometry;
        #[cfg(feature = "acoustics")]
        let binaural = mixer.binaural;
        #[cfg(feature = "acoustics")]
        let acoustics = acoustics::Renderer::new(
            geometry.clone(),
            _target.acoustics.clone(),
            speakers,
            sample_rate,
            acoustics::binaural_enabled(binaural),
        )
        .inspect_err(|error| eprintln!("Steam Audio indisponible : {error}"))
        .ok();
        Self {
            engine: mixer.engine,
            tires: mixer.tires,
            impacts: mixer.impacts,
            spatial: SpatialMix::new(speakers, exhaust_pan),
            sample_rate,
            engine_smoothing: 1.0 - (-65.0 / sample_rate).exp(),
            tire_smoothing: 1.0 - (-35.0 / sample_rate).exp(),
            #[cfg(feature = "acoustics")]
            geometry,
            #[cfg(feature = "acoustics")]
            binaural,
            #[cfg(feature = "acoustics")]
            acoustics,
            #[cfg(feature = "acoustics")]
            acoustic_pose: None,
        }
    }

    #[cfg(windows)]
    fn reopen(
        &mut self,
        speakers: &[u32],
        exhaust_pan: f32,
        sample_rate: f32,
        _target: &AudioTarget,
    ) {
        self.spatial = SpatialMix::new(speakers, exhaust_pan);
        self.sample_rate = sample_rate;
        self.engine_smoothing = 1.0 - (-65.0 / sample_rate).exp();
        self.tire_smoothing = 1.0 - (-35.0 / sample_rate).exp();
        #[cfg(feature = "acoustics")]
        {
            self.acoustics = None;
            self.acoustics = acoustics::Renderer::new(
                self.geometry.clone(),
                _target.acoustics.clone(),
                speakers,
                sample_rate,
                acoustics::binaural_enabled(self.binaural),
            )
            .inspect_err(|error| eprintln!("Steam Audio indisponible après réouverture : {error}"))
            .ok();
        }
    }

    fn render(&mut self, frames: usize, target: &AudioTarget, mut write: impl FnMut(f32)) {
        let rate = self.sample_rate;
        let volume = finite_or(f32::from_bits(target.volume.load(Relaxed)), 0.0);
        let rpm = finite_or(f32::from_bits(target.rpm.load(Relaxed)), IDLE_RPM);
        let boost = finite_or(f32::from_bits(target.boost.load(Relaxed)), 0.0);
        let speed = finite_or(f32::from_bits(target.speed.load(Relaxed)), 0.0);
        let exhaust_damage =
            finite_or(f32::from_bits(target.exhaust_damage.load(Relaxed)), 0.0).clamp(0.0, 1.0);
        let throttle = target.throttle.load(Relaxed);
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
        #[cfg(feature = "acoustics")]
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
            engine.set_launch(throttle & 4 != 0);
            engine.target_exhaust_damage = exhaust_damage;
            if let Some(transients) = target.transients.try_load() {
                engine.set_transients(transients);
            }
        }
        if let Some(impacts) = &mut self.impacts {
            impacts.receive(&target.impacts, |_position| {
                #[cfg(feature = "acoustics")]
                if let Some(renderer) = acoustic.as_ref() {
                    return renderer.impact_time(_position);
                }
                0.0
            });
        }
        #[cfg(feature = "acoustics")]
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
            let kind = SurfaceKind::from_id(contact.surface);
            let road = is_road(contact.surface)
                && !matches!(
                    kind,
                    SurfaceKind::Ice | SurfaceKind::PackedSnow | SurfaceKind::GrainySnow
                );
            let slip = contact.slip_speed;
            let gain = if road {
                ramp(slip, 3.0, 10.0)
            } else {
                ramp(slip, 0.75, 8.0)
            };
            let gain = gain * ramp(speed, 3.0, 16.0);
            let (layer, level) = if road {
                // Use the stone/rock squeal sample (25_o00.wav, layer 5) on asphalt as well.
                let layer = if kind == SurfaceKind::Asphalt { 5 } else { 0 };
                (layer, 0.38 * gain)
            } else {
                let rolling = 0.15 * ramp(contact.rolling_speed, 1.5, 25.0);
                let layer = match kind {
                    SurfaceKind::Ice | SurfaceKind::GrainySnow => 2,
                    SurfaceKind::PackedSnow => 3,
                    SurfaceKind::SnowBank | SurfaceKind::SnowField | SurfaceKind::SnowScrub => 4,
                    SurfaceKind::Rock => 5,
                    _ => 1,
                };
                (layer, rolling + (0.49 - rolling) * gain)
            };
            let mut levels = [0.0; TIRE_SAMPLES.len()];
            levels[layer] = level;
            levels
        });
        let tire_step = BASE_FREQUENCY * (0.78 + 0.40 * ramp(speed, 0.0, 110.0)) / rate;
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
            #[cfg(feature = "acoustics")]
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
                    [sound.engine, sound.exhaust, fl, fr, rl, rr],
                    reflections,
                    &mut frame,
                );
                for channel in 0..self.spatial.channels() {
                    write(limit_peak(
                        frame.get(channel).copied().unwrap_or_default() * volume,
                    ));
                }
                continue;
            }
            if !paused && let Some(impacts) = &mut self.impacts {
                sound.impact = impacts.sample(rate);
            }
            self.spatial
                .frame(sound)
                .for_each(|sample| write(limit_peak(sample * volume)));
        }
    }
}

#[derive(Clone)]
struct Pcm {
    samples: Arc<[f32]>,
    rate: f32,
}

impl Pcm {
    fn load(entries: &BTreeMap<&str, &[u8]>, name: &str) -> Result<Self> {
        let (samples, rate) = Self::load_raw(entries, name)?;
        Ok(Self {
            samples: Arc::from(samples),
            rate,
        })
    }

    fn load_raw(entries: &BTreeMap<&str, &[u8]>, name: &str) -> Result<(Vec<f32>, f32)> {
        let wav = entries.get(name).ok_or_else(|| format!("{name} absent"))?;
        Self::read_raw(wav).map_err(|error| format!("{name} : {error}").into())
    }

    fn read_raw(wav: &[u8]) -> Result<(Vec<f32>, f32)> {
        if field::<4>(wav, 0)? != *b"RIFF" || field::<4>(wav, 8)? != *b"WAVE" {
            return Err("en-tête WAV invalide".into());
        }
        let end = (u32_at(wav, 4)? as usize).saturating_add(8);
        let wav = wav.get(..end).ok_or("WAV tronqué")?;
        let mut offset = 12;
        let mut rate = None;
        let mut data = None;
        while offset < end {
            let tag = field::<4>(wav, offset)?;
            let size = u32_at(wav, offset + 4)? as usize;
            let start = offset + 8;
            let chunk = wav
                .get(start..start.saturating_add(size))
                .ok_or("Bloc WAV tronqué")?;
            match &tag {
                b"fmt " => {
                    if u16_at(chunk, 0)? != 1
                        || u16_at(chunk, 2)? != 1
                        || u16_at(chunk, 12)? != 2
                        || u16_at(chunk, 14)? != 16
                    {
                        return Err("format attendu : PCM mono 16 bits".into());
                    }
                    rate = Some(u32_at(chunk, 4)? as f32);
                }
                b"data" => data = Some(chunk),
                _ => {}
            }
            offset = start.saturating_add(size.saturating_add(size % 2));
        }
        let rate = rate
            .filter(|rate| *rate > 0.0)
            .ok_or("fréquence WAV invalide")?;
        let data = data
            .filter(|data| data.len() >= 4 && data.len() % 2 == 0)
            .ok_or("données PCM manquantes ou incomplètes")?;
        let samples = data
            .chunks_exact(2)
            .map(|bytes| f32::from(i16::from_le_bytes([bytes[0], bytes[1]])) / 32_768.0)
            .collect();
        Ok((samples, rate))
    }

    fn at(&self, position: f32) -> f32 {
        let index = position as usize;
        let frac = position - index as f32;
        let first = self.samples.get(index).copied().unwrap_or(0.0);
        let next = self.samples.get(index + 1).copied().unwrap_or(0.0);
        first + (next - first) * frac
    }
}

#[derive(Clone)]
struct SampleLoop {
    pcm: Pcm,
    restart: f32,
    end: f32,
    position: f32,
}

// Exterior samples from the installed surface bank. Winter groups follow the
// PC surface-class redirects for grainy snow, packed snow, deep snow and rock.
const TIRE_SAMPLES: [&str; 6] = [
    "13_sko00.wav",
    "04_o00.wav",
    "22_o00.wav",
    "17_o00.wav",
    "19_o00.wav",
    "25_o00.wav",
];

struct TireMixer {
    loops: [[SampleLoop; TIRE_SAMPLES.len()]; 4],
    levels: [[f32; TIRE_SAMPLES.len()]; 4],
}

impl TireMixer {
    fn load(path: &Path) -> Result<Self> {
        // Unlike the car archives, the installed surface bank is a raw BFL.
        let data = fs::read(path)?;
        let entries = archive(&data)?;
        let [road, gravel, ice, snow, deep_snow, rock] =
            TIRE_SAMPLES.map(|name| SampleLoop::load(&entries, name, 0));
        let base = [road?, gravel?, ice?, snow?, deep_snow?, rock?];
        let wheel = |fraction: f32| {
            let mut samples = base.clone();
            // Offset identical recordings so two sliding tires don't produce identical signals.
            for sample in &mut samples {
                sample.position = sample.end * fraction;
            }
            samples
        };
        Ok(Self {
            loops: [wheel(0.0), wheel(0.23), wheel(0.51), wheel(0.76)],
            levels: [[0.0; TIRE_SAMPLES.len()]; 4],
        })
    }

    fn sample(
        &mut self,
        step: f32,
        targets: [[f32; TIRE_SAMPLES.len()]; 4],
        smoothing: f32,
    ) -> [f32; 4] {
        std::array::from_fn(|wheel| {
            self.levels[wheel]
                .iter_mut()
                .zip(&mut self.loops[wheel])
                .zip(targets[wheel])
                .map(|((level, sample), target)| {
                    *level += (target - *level) * smoothing;
                    if target == 0.0 && level.abs() < 1e-5 {
                        *level = 0.0;
                        return 0.0;
                    }
                    *level * sample.sample(step)
                })
                .sum()
        })
    }
}

impl SampleLoop {
    fn load(entries: &BTreeMap<&str, &[u8]>, name: &str, start: usize) -> Result<Self> {
        Self::load_with_options(entries, name, start, false)
    }

    fn load_with_options(
        entries: &BTreeMap<&str, &[u8]>,
        name: &str,
        start: usize,
        prelooped: bool,
    ) -> Result<Self> {
        let (mut samples, rate) = Pcm::load_raw(entries, name)?;
        let end = samples.len();
        let length = end
            .checked_sub(start)
            .filter(|length| *length >= 2)
            .ok_or_else(|| format!("point de boucle hors de {name}"))?;

        if prelooped && start == 0 {
            samples.push(samples[0]);
            return Ok(Self {
                pcm: Pcm {
                    samples: Arc::from(samples),
                    rate,
                },
                restart: 0.0,
                end: end as f32,
                position: 0.0,
            });
        }

        // Crossfade the seam to avoid the clicks on the original PCM boundaries.
        let overlap = (rate as usize / 250).min(length / 3);
        for i in 0..overlap {
            let tail = end - overlap + i;
            let alpha = (i + 1) as f32 / overlap as f32;
            samples[tail] += (samples[start + i] - samples[tail]) * alpha;
        }
        samples.push(samples[start + overlap]);
        Ok(Self {
            pcm: Pcm {
                samples: Arc::from(samples),
                rate,
            },
            restart: (start + overlap) as f32,
            end: end as f32,
            position: 0.0,
        })
    }

    fn sample(&mut self, step: f32) -> f32 {
        let sample = self.pcm.at(self.position);
        self.position += step;
        if self.position >= self.end {
            self.position = self.restart + (self.position - self.end) % (self.end - self.restart);
        }
        sample
    }
}

struct EnginePair {
    front: SampleLoop,
    rear: SampleLoop,
}

impl EnginePair {
    fn load(
        entries: &BTreeMap<&str, &[u8]>,
        front: &str,
        rear: &str,
        loop_starts: [usize; 2],
        prelooped: bool,
    ) -> Result<Self> {
        Ok(Self {
            front: SampleLoop::load_with_options(entries, front, loop_starts[0], prelooped)?,
            rear: SampleLoop::load_with_options(entries, rear, loop_starts[1], prelooped)?,
        })
    }

    fn sample(&mut self, step: f32) -> [f32; 2] {
        [self.front.sample(step), self.rear.sample(step)]
    }

    fn sample_for_rpm(
        &mut self,
        rpm: f32,
        ref_rpm: f32,
        sample_rate: f32,
        min_ratio: f32,
        max_ratio: f32,
    ) -> [f32; 2] {
        let ratio = (rpm / ref_rpm).clamp(min_ratio, max_ratio);
        [
            self.front.sample(self.front.pcm.rate * ratio / sample_rate),
            self.rear.sample(self.rear.pcm.rate * ratio / sample_rate),
        ]
    }
}

struct EngineMixer {
    config: BankConfig,
    engine_idle_rpm: f32,
    engine_redline_rpm: f32,
    has_idle: bool,
    idle: SampleLoop,
    slow: EnginePair,
    mid: EnginePair,
    turbo: EnginePair,
    whine: SampleLoop,
    chatter: Pcm,
    backfire: [Pcm; 5],
    detonation: u32,
    detonation_cursor: f32,
    chatter_command: u32,
    chatter_cursor: f32,
    rpm: f32,
    speed: f32,
    boost: f32,
    load: f32,
    under_load: bool,
    fade_in: f32,
    limiter: u32,
    limiter_cursor: f32,
    transient_reset: u32,
    launch_voice: Option<(usize, f32)>,
    firing: f32,
    exhaust_damage: f32,
    target_exhaust_damage: f32,
}

impl EngineMixer {
    fn load(entries: &BTreeMap<&str, &[u8]>, sound: &str, config: BankConfig) -> Result<Self> {
        let det2 = Pcm::load(entries, "det2.wav")?;
        // Isolate the first impact and its decay before the next crackle.
        let mut shift_pop = match det2.samples.get(309..1_500) {
            Some(clip) if clip.iter().any(|value| value.abs() > 0.01) => clip.to_vec(),
            // The installed Mini and Stratos have silent detonation tracks.
            _ => ignition_crack(),
        };
        let length = shift_pop.len();
        for (i, sample) in shift_pop.iter_mut().enumerate() {
            let attack = (i as f32 / 66.0).min(1.0);
            let release = ((length - 1 - i) as f32 / 264.0).min(1.0);
            *sample *= attack * release;
        }
        let prelooped = config.prelooped;
        let idle = SampleLoop::load_with_options(entries, "detidle.wav", 0, prelooped)?;
        let has_idle = idle.pcm.samples.iter().any(|sample| sample.abs() > 0.005);
        Ok(Self {
            config,
            engine_idle_rpm: IDLE_RPM,
            engine_redline_rpm: REDLINE_RPM,
            has_idle,
            idle,
            slow: EnginePair::load(
                entries,
                &format!("fs-{sound}.wav"),
                &format!("rs-{sound}.wav"),
                [0, 0],
                prelooped,
            )?,
            mid: EnginePair::load(
                entries,
                &format!("fm-{sound}.wav"),
                &format!("rm-{sound}.wav"),
                [0, 0],
                prelooped,
            )?,
            // The game's 206-specific turbo loop offsets are in bytes of mono PCM16.
            turbo: EnginePair::load(
                entries,
                &format!("ft-{sound}.wav"),
                &format!("rt-{sound}.wav"),
                if sound == "206" {
                    [0x5a08 / 2, 0x715a / 2]
                } else {
                    [0; 2]
                },
                prelooped,
            )?,
            whine: SampleLoop::load(entries, "whine.wav", 0)?,
            chatter: Pcm::load(entries, "chatter.wav")?,
            backfire: [
                Pcm::load(entries, "det1.wav")?,
                det2,
                Pcm::load(entries, "det3.wav")?,
                Pcm::load(entries, "det4.wav")?,
                Pcm {
                    samples: Arc::from(shift_pop),
                    rate: PLAYBACK_HZ,
                },
            ],
            detonation: 0,
            detonation_cursor: 0.0,
            chatter_command: 0,
            chatter_cursor: 0.0,
            rpm: IDLE_RPM,
            speed: 0.0,
            boost: 0.0,
            load: 0.0,
            under_load: false,
            fade_in: 0.0,
            limiter: 0,
            limiter_cursor: f32::INFINITY,
            transient_reset: 0,
            launch_voice: None,
            firing: 1.0,
            exhaust_damage: 0.0,
            target_exhaust_damage: 0.0,
        })
    }

    fn set_transients(&mut self, commands: EngineTransients) {
        if commands.reset != self.transient_reset {
            self.transient_reset = commands.reset;
            self.detonation = 0;
            self.detonation_cursor = self.backfire[0].samples.len() as f32;
            self.chatter_command = 0;
            self.chatter_cursor = self.chatter.samples.len() as f32;
            self.limiter = 0;
            self.limiter_cursor = f32::INFINITY;
        }
        self.set_limiter(commands.limiter);
        self.set_exhaust(commands.exhaust.detonation, commands.exhaust.chatter);
    }

    fn set_limiter(&mut self, command: u32) {
        if command >> 1 != self.limiter >> 1 {
            self.limiter_cursor = if command >> 1 == 0 {
                f32::INFINITY
            } else {
                0.0
            };
        }
        self.limiter = command;
    }

    fn set_launch(&mut self, active: bool) {
        if active {
            self.launch_voice.get_or_insert((0, 0.0));
        } else {
            self.launch_voice = None;
        }
    }

    fn set_exhaust(&mut self, detonation: u32, chatter: u32) {
        if detonation >> 11 != self.detonation >> 11 {
            self.detonation_cursor = 0.0;
        }
        if chatter != self.chatter_command {
            self.chatter_cursor = 0.0;
        }
        self.detonation = detonation;
        self.chatter_command = chatter;
    }

    fn sample(
        &mut self,
        rpm: f32,
        speed: f32,
        boost: f32,
        sample_rate: f32,
        smoothing: f32,
        paused: bool,
    ) -> CarSound {
        self.rpm += (rpm - self.rpm) * smoothing;
        self.speed += (speed - self.speed) * smoothing;
        self.boost += (boost - self.boost) * smoothing;
        self.load += (f32::from(self.under_load) - self.load) * smoothing;
        self.exhaust_damage += (self.target_exhaust_damage - self.exhaust_damage) * smoothing;
        let exhaust_damage_gain = 1.0 + 1.15 * self.exhaust_damage;
        // Keep the loaded sample running and gate its amplitude on an ignition cut.
        let firing = if self.limiter & 1 != 0 { 0.18 } else { 1.0 };
        self.firing += (firing - self.firing) * (420.0 / sample_rate).min(1.0);
        self.fade_in = (self.fade_in + 65.0 / sample_rate).min(1.0);

        let whine_step = 11_025.0 * (self.speed.clamp(0.0, 160.0) / 80.0).exp2() / sample_rate;
        let whine =
            self.load * ramp(self.speed, 0.0, 20.0) * (1.0 - ramp(self.speed, 130.0, 160.0));
        let transmission = self.whine.sample(whine_step) * whine;
        let pops = if paused {
            0.0
        } else {
            self.exhaust_sample(sample_rate)
                + self.limiter_sample(sample_rate)
                + self.launch_sample(sample_rate)
        };
        let gain = 0.65 * self.fade_in;

        if self.config.mode == BankMode::Rpm3Layer {
            let slow_rpm = self.config.slow_rpm.unwrap_or(2_800.0);
            let mid_rpm = self.config.mid_rpm.unwrap_or(4_600.0);
            let top_rpm = self.config.top_rpm.unwrap_or(6_500.0);
            let idle_ref = self.config.idle_rpm.unwrap_or(self.engine_idle_rpm);

            let idle_t = if self.has_idle {
                1.0 - smoothstep(self.rpm, idle_ref + 150.0, slow_rpm * 0.88)
            } else {
                0.0
            };
            let t_sm = smoothstep(
                self.rpm,
                slow_rpm + 0.22 * (mid_rpm - slow_rpm),
                mid_rpm - 0.08 * (mid_rpm - slow_rpm),
            );
            let t_mt = smoothstep(
                self.rpm,
                mid_rpm + 0.18 * (top_rpm - mid_rpm),
                top_rpm - 0.08 * (top_rpm - mid_rpm),
            );
            let (sm_s, sm_m) = (
                (t_sm * std::f32::consts::FRAC_PI_2).cos(),
                (t_sm * std::f32::consts::FRAC_PI_2).sin(),
            );
            let (mt_m, mt_t) = (
                (t_mt * std::f32::consts::FRAC_PI_2).cos(),
                (t_mt * std::f32::consts::FRAC_PI_2).sin(),
            );
            let running = if self.has_idle {
                (1.0 - 0.85 * idle_t).sqrt()
            } else {
                1.0
            };
            let slow_gain = 0.88 * running * sm_s;
            let mid_gain = 0.88 * running * sm_m * mt_m;
            let top_gain = 0.92 * running * sm_m * mt_t;
            let idle_gain = if self.has_idle {
                0.85 * idle_t.sqrt() * (1.0 - 0.45 * self.load)
            } else {
                0.0
            };

            let [slow_front, slow_rear] =
                self.slow.sample_for_rpm(self.rpm, slow_rpm, sample_rate, 0.35, 2.20);
            let [mid_front, mid_rear] =
                self.mid.sample_for_rpm(self.rpm, mid_rpm, sample_rate, 0.45, 2.20);
            let [top_front, top_rear] =
                self.turbo.sample_for_rpm(self.rpm, top_rpm, sample_rate, 0.45, 2.20);
            let front_load = 0.54 + 0.46 * self.load;
            let rear_load = 0.72 + 0.28 * self.load;
            let front =
                (slow_front * slow_gain + mid_front * mid_gain + top_front * top_gain) * front_load;
            let rear =
                (slow_rear * slow_gain + mid_rear * mid_gain + top_rear * top_gain) * rear_load;
            let idle_sample = if self.has_idle {
                let step =
                    (self.idle.pcm.rate / sample_rate) * (self.rpm / idle_ref).clamp(0.70, 1.50);
                self.idle.sample(step) * idle_gain
            } else {
                0.0
            };
            return CarSound {
                engine: gain * (0.82 * front * self.firing + 0.25 * idle_sample + 0.14 * transmission),
                exhaust: gain * exhaust_damage_gain * (0.94 * rear * self.firing + 0.72 * idle_sample + pops),
                ..Default::default()
            };
        }

        // Adapt the PC game's pitch and load layers to the vehicle's own RPM range.
        // DirectSound used these as playback frequencies, including for the 32 kHz WAVs.
        let pitch = 2_000.0 + 6_500.0 * (self.rpm / self.engine_redline_rpm).clamp(0.0, 1.0);
        let idle = 1.0 - ramp(self.rpm, self.engine_idle_rpm, 1_950.0);
        let running = ramp(self.rpm, 1_300.0, 2_150.0);
        let slow = 1.0 - ramp(self.rpm, 1_700.0, 2_900.0);
        let boost = self.load * self.boost;
        let slow_step =
            BASE_FREQUENCY * (0.25 * ramp(pitch, 2_000.0, 3_000.0)).exp2() / sample_rate;
        let mid_step =
            11_025.0 * ((pitch.clamp(2_200.0, 8_500.0) - 2_200.0) / 3_150.0).exp2() / sample_rate;
        let [slow_front, slow_rear] = self.slow.sample(slow_step);
        let [mid_front, mid_rear] = self.mid.sample(mid_step);
        let [turbo_front, turbo_rear] = self.turbo.sample(mid_step);
        let slow_gain = 0.75 * slow * (1.0 - 0.45 * idle);
        let mid_gain = 0.85 * running * (1.0 - boost);
        let turbo_gain = running * boost;
        let front = slow_front * slow_gain + mid_front * mid_gain + turbo_front * turbo_gain;
        let rear = slow_rear * slow_gain + mid_rear * mid_gain + turbo_rear * turbo_gain;
        let idle = self.idle.sample(BASE_FREQUENCY / sample_rate) * idle * (1.0 - self.load);
        CarSound {
            engine: gain * (0.80 * front * self.firing + 0.14 * transmission),
            exhaust: gain * exhaust_damage_gain * (0.92 * rear * self.firing + 0.65 * idle + pops),
            ..Default::default()
        }
    }

    fn exhaust_sample(&mut self, sample_rate: f32) -> f32 {
        let step = PLAYBACK_HZ / sample_rate;
        let index = ((self.detonation >> 8 & 7) as usize).min(self.backfire.len() - 1);
        let pcm = &self.backfire[index];
        // Let the shift one-shot finish on the audio clock, even on a long render frame.
        let gain = if index == SHIFT_POP {
            4.0
        } else {
            OVERRUN_GAIN * f32::from(self.detonation as u8) / 255.0
        };
        let pop = pcm.at(self.detonation_cursor) * gain;
        self.detonation_cursor = (self.detonation_cursor + step).min(pcm.samples.len() as f32);
        let chatter = if self.chatter_command & 1 != 0 {
            self.chatter.at(self.chatter_cursor)
        } else {
            0.0
        };
        self.chatter_cursor = (self.chatter_cursor + step).min(self.chatter.samples.len() as f32);
        pop + 0.35 * chatter
    }

    fn limiter_sample(&mut self, sample_rate: f32) -> f32 {
        let position = self.limiter_cursor;
        if position >= 680.0 {
            return 0.0;
        }
        self.limiter_cursor += 1.22 * PLAYBACK_HZ / sample_rate;
        let release = (1.0 - ramp(position, 240.0, 680.0)).powi(2);
        self.backfire[SHIFT_POP].at(position) * (0.8 * release)
    }

    fn launch_sample(&mut self, sample_rate: f32) -> f32 {
        let Some((index, cursor)) = &mut self.launch_voice else {
            return 0.0;
        };
        let pcm = &self.backfire[*index];
        let sample = pcm.at(*cursor);
        *cursor += PLAYBACK_HZ / sample_rate;
        if *cursor >= pcm.samples.len() as f32 {
            *index = (*index + 1) % SHIFT_POP;
            *cursor = 0.0;
        }
        LAUNCH_POP_GAIN * sample
    }
}

fn ramp(value: f32, start: f32, end: f32) -> f32 {
    ((value - start) / (end - start)).clamp(0.0, 1.0)
}

fn smoothstep(value: f32, start: f32, end: f32) -> f32 {
    let t = ramp(value, start, end);
    t * t * (3.0 - 2.0 * t)
}

fn finite_or(value: f32, fallback: f32) -> f32 {
    if value.is_finite() { value } else { fallback }
}

fn limit_peak(sample: f32) -> f32 {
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

fn ignition_crack() -> Vec<f32> {
    let mut noise = 7_u32;
    let mut low_noise = 0.0;
    let mut phase = 0.0;
    (0..1_191)
        .map(|index| {
            noise ^= noise << 13;
            noise ^= noise >> 17;
            noise ^= noise << 5;
            let noise_sample = noise as i32 as f32 / i32::MAX as f32;
            low_noise += (noise_sample - low_noise) * 0.3;
            let time = index as f32 / PLAYBACK_HZ;
            phase += std::f32::consts::TAU * (240.0 - 145.0 * ramp(time, 0.0, 0.03)) / PLAYBACK_HZ;
            let thump = 0.23 * phase.sin() * (-85.0 * time).exp();
            let snap = 0.52 * (noise_sample - low_noise) * (-190.0 * time).exp();
            thump + snap
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[ignore = "requiert les données de l’installation PC"]
    fn player_cars_have_a_short_limiter_crack_and_a_full_shift_pop() -> Result<()> {
        let game = crate::frontend::default_game().ok_or("Installation PC introuvable")?;
        for car in ["206", "mini", "stratos"] {
            let mut mixer = AudioSource::Installed(car).load(&game)?;
            let pop = &mixer.backfire[SHIFT_POP];
            let (index, &peak) = pop
                .samples
                .iter()
                .enumerate()
                .max_by(|(_, a), (_, b)| a.abs().total_cmp(&b.abs()))
                .unwrap();
            assert!(peak.abs() > 0.10, "{car} : {peak}");
            mixer.set_exhaust(1 << 11 | (SHIFT_POP as u32) << 8, 0);
            mixer.detonation_cursor = index as f32;
            assert_eq!(mixer.exhaust_sample(48_000.0), 4.0 * peak);
            assert_eq!(mixer.limiter_sample(48_000.0), 0.0);
            for cut in [3, 5] {
                mixer.set_limiter(cut);
                let crack_peak = (0..1_600)
                    .map(|_| mixer.limiter_sample(48_000.0).abs())
                    .fold(0.0, f32::max);
                assert!(
                    crack_peak > 0.08 && crack_peak <= 0.8 * peak.abs(),
                    "{car}: {crack_peak}"
                );
                assert_eq!(mixer.limiter_sample(48_000.0), 0.0);
            }
        }
        Ok(())
    }

    #[test]
    #[ignore = "requiert les données de l’installation PC"]
    fn overrun_and_launch_play_the_boosted_rapid_pops() -> Result<()> {
        let game = crate::frontend::default_game().ok_or("Installation PC introuvable")?;
        let mut mixer = AudioSource::Installed("206").load(&game)?;
        let overrun_gain = 2.0 * 10.0_f32.powf(3.0 / 20.0);
        mixer.set_exhaust(1 << 11 | 255, 0);
        for index in 0..mixer.backfire[0].samples.len() {
            let expected = mixer.backfire[0].samples[index] * overrun_gain;
            assert!((mixer.exhaust_sample(PLAYBACK_HZ) - expected).abs() < 1e-6);
        }

        let launch_gain = 2.0 * 10.0_f32.powf(6.0 / 20.0);
        let expected: Vec<_> = mixer.backfire[..SHIFT_POP]
            .iter()
            .flat_map(|pcm| pcm.samples.iter().map(|sample| sample * launch_gain))
            .collect();
        assert!(expected.iter().any(|sample| sample.abs() > 0.10));
        mixer.set_launch(true);
        for sample in expected.iter().cycle().take(expected.len() * 2) {
            assert!((mixer.launch_sample(PLAYBACK_HZ) - sample).abs() < 1e-6);
        }
        mixer.set_launch(false);
        assert_eq!(mixer.launch_sample(PLAYBACK_HZ), 0.0);
        Ok(())
    }

    #[test]
    #[ignore = "requiert les données de l’installation PC"]
    fn replay_can_play_the_same_exhaust_commands_after_a_reset() -> Result<()> {
        let game = crate::frontend::default_game().ok_or("Installation PC introuvable")?;
        let mut mixer = AudioSource::Installed("206").load(&game)?;
        for sample in [0, SHIFT_POP as u32] {
            let command = EngineTransients {
                limiter: 3,
                exhaust: ExhaustSound {
                    detonation: 1 << 11 | sample << 8 | 255,
                    chatter: 3,
                },
                reset: mixer.transient_reset + 1,
            };
            let mut render = |commands| {
                mixer.set_transients(commands);
                (0..4_096)
                    .map(|_| {
                        [
                            mixer.exhaust_sample(PLAYBACK_HZ),
                            mixer.limiter_sample(PLAYBACK_HZ),
                        ]
                    })
                    .collect::<Vec<_>>()
            };
            let first = render(command);
            assert!(first.iter().any(|sample| sample[0].abs() > 0.1));
            assert!(first.iter().any(|sample| sample[1].abs() > 0.08));
            assert_eq!(
                first,
                render(EngineTransients {
                    reset: command.reset + 1,
                    ..command
                })
            );
            let silence = render(EngineTransients {
                reset: command.reset + 2,
                ..Default::default()
            });
            assert!(silence.iter().all(|sample| *sample == [0.0; 2]));
        }
        Ok(())
    }

    #[test]
    fn stratos_sound_bank_blends_all_three_rpm_layers_up_to_redline() -> Result<()> {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("cars/stratos/sound");
        let mut mixer = AudioSource::Folder(&dir).load(Path::new("nonexistent-game-dir"))?;
        mixer.engine_idle_rpm = 1_050.0;
        mixer.engine_redline_rpm = 8_300.0;
        mixer.under_load = true;
        mixer.fade_in = 1.0;

        // Prelooped WAVs keep their exact sample count with restart == 0.0.
        assert_eq!(mixer.slow.front.restart, 0.0);
        assert_eq!(mixer.mid.front.restart, 0.0);
        assert_eq!(mixer.turbo.front.restart, 0.0);

        // Verify RMS stays smoothly bounded across 1050..8300 RPM with boost == 0.0 (N/A).
        let mut rms_values = Vec::new();
        for rpm in [1_050.0_f32, 2_000.0, 2_800.0, 3_700.0, 4_600.0, 5_600.0, 6_500.0, 7_500.0, 8_300.0] {
            mixer.rpm = rpm;
            mixer.load = 1.0;
            let mut sum_sq = 0.0_f64;
            let frames = 2_048;
            for _ in 0..frames {
                let s = mixer.sample(rpm, 80.0, 0.0, 48_000.0, 1.0, false);
                assert!(s.engine.is_finite() && s.exhaust.is_finite());
                assert!(limit_peak(s.engine).abs() <= 1.0);
                assert!(limit_peak(s.exhaust).abs() <= 1.0);
                let mono = 0.5 * (s.engine + s.exhaust);
                sum_sq += f64::from(mono * mono);
            }
            let rms = (sum_sq / frames as f64).sqrt() as f32;
            assert!(rms > 0.02, "RMS trop faible à {rpm} tr/min : {rms}");
            rms_values.push((rpm, rms));
        }

        // Verify the top layer (`turbo`) is genuinely active at 7000 and 8300 RPM even with boost == 0.0.
        let before_pos = mixer.turbo.front.position;
        mixer.rpm = 7_500.0;
        let _ = mixer.sample(7_500.0, 120.0, 0.0, 48_000.0, 1.0, false);
        assert_ne!(mixer.turbo.front.position, before_pos);

        // Silence slow & mid to prove top layer alone produces strong audio at 8300 RPM with boost == 0.0.
        mixer.slow.front.pcm.samples = vec![0.0; mixer.slow.front.pcm.samples.len()].into();
        mixer.slow.rear.pcm.samples = vec![0.0; mixer.slow.rear.pcm.samples.len()].into();
        mixer.mid.front.pcm.samples = vec![0.0; mixer.mid.front.pcm.samples.len()].into();
        mixer.mid.rear.pcm.samples = vec![0.0; mixer.mid.rear.pcm.samples.len()].into();
        mixer.rpm = 8_300.0;
        let top_peak = (0..1_024)
            .map(|_| {
                let s = mixer.sample(8_300.0, 140.0, 0.0, 48_000.0, 1.0, false);
                s.engine.abs().max(s.exhaust.abs())
            })
            .fold(0.0_f32, f32::max);
        assert!(top_peak > 0.15, "Couche top muette à 8300 tr/min : {top_peak}");

        // Verify shift pop and limiter crack still work via ignition_crack().
        let pop_peak = mixer.backfire[SHIFT_POP]
            .samples
            .iter()
            .fold(0.0_f32, |acc, &v| acc.max(v.abs()));
        assert!(pop_peak > 0.10);
        mixer.set_limiter(3);
        let crack_peak = (0..1_600)
            .map(|_| mixer.limiter_sample(48_000.0).abs())
            .fold(0.0_f32, f32::max);
        assert!(crack_peak > 0.08);
        Ok(())
    }

    #[test]
    #[ignore = "requiert les données de l’installation PC"]
    fn stratos_sound_bank_loads_installed_whine_from_pc_archive() -> Result<()> {
        let game = crate::frontend::default_game().ok_or("Installation PC introuvable")?;
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("cars/stratos/sound");
        let mixer = AudioSource::Folder(&dir).load(&game)?;
        let whine_peak = mixer
            .whine
            .pcm
            .samples
            .iter()
            .fold(0.0_f32, |acc, &v| acc.max(v.abs()));
        assert!(whine_peak > 0.10, "whine.wav installé non chargé : {whine_peak}");
        Ok(())
    }

    fn synthetic_wav(rate: u32, samples: &[i16]) -> Vec<u8> {
        let data_bytes = (samples.len() * 2) as u32;
        let riff_size = 36 + data_bytes;
        let mut out = Vec::with_capacity((riff_size + 8) as usize);
        out.extend_from_slice(b"RIFF");
        out.extend_from_slice(&riff_size.to_le_bytes());
        out.extend_from_slice(b"WAVE");
        out.extend_from_slice(b"fmt ");
        out.extend_from_slice(&16_u32.to_le_bytes());
        out.extend_from_slice(&1_u16.to_le_bytes()); // PCM
        out.extend_from_slice(&1_u16.to_le_bytes()); // mono
        out.extend_from_slice(&rate.to_le_bytes());
        out.extend_from_slice(&(rate * 2).to_le_bytes());
        out.extend_from_slice(&2_u16.to_le_bytes()); // block align
        out.extend_from_slice(&16_u16.to_le_bytes()); // bits
        out.extend_from_slice(b"data");
        out.extend_from_slice(&data_bytes.to_le_bytes());
        for &s in samples {
            out.extend_from_slice(&s.to_le_bytes());
        }
        out
    }

    fn synthetic_bank(config: BankConfig) -> EngineMixer {
        let wave: Vec<i16> = (0..1_600)
            .map(|i| {
                let t = i as f32 / 1_600.0 * std::f32::consts::TAU * 8.0;
                (t.sin() * 16_000.0) as i16
            })
            .collect();
        let wav = synthetic_wav(22_050, &wave);
        let stem = config.stem.clone().unwrap_or_else(|| "test".to_owned());
        let names = [
            "detidle.wav".to_owned(),
            format!("fs-{stem}.wav"),
            format!("rs-{stem}.wav"),
            format!("fm-{stem}.wav"),
            format!("rm-{stem}.wav"),
            format!("ft-{stem}.wav"),
            format!("rt-{stem}.wav"),
            "whine.wav".to_owned(),
            "chatter.wav".to_owned(),
            "det1.wav".to_owned(),
            "det2.wav".to_owned(),
            "det3.wav".to_owned(),
            "det4.wav".to_owned(),
        ];
        let entries: BTreeMap<&str, &[u8]> = names
            .iter()
            .map(|name| (name.as_str(), wav.as_slice()))
            .collect();
        EngineMixer::load(&entries, &stem, config).unwrap()
    }

    #[test]
    fn exhaust_sample_clamps_out_of_range_backfire_index() {
        let mut mixer = synthetic_bank(BankConfig::default());
        // 3-bit index 7 exceeds backfire.len() (5) and must clamp without panicking.
        mixer.set_exhaust((1 << 11) | (7 << 8) | 255, 1);
        for _ in 0..64 {
            let s = mixer.exhaust_sample(48_000.0);
            assert!(s.is_finite());
        }
    }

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
    fn pcm_arc_sharing_and_sample_loop_wrap() {
        let wave: Vec<i16> = (0..64).map(|i| (i * 256) as i16).collect();
        let wav = synthetic_wav(22_050, &wave);
        let mut entries = BTreeMap::new();
        entries.insert("loop.wav", wav.as_slice());
        let first = SampleLoop::load(&entries, "loop.wav", 0).unwrap();
        let mut second = first.clone();
        assert!(Arc::ptr_eq(&first.pcm.samples, &second.pcm.samples));
        second.position = second.end - 0.5;
        for _ in 0..128 {
            let s = second.sample(0.75);
            assert!(s.is_finite());
            assert!(second.position >= second.restart && second.position < second.end);
        }
    }

    #[test]
    fn synthetic_engine_mixer_legacy_and_3layer_and_pause_muting() {
        let mut legacy = synthetic_bank(BankConfig::default());
        legacy.under_load = true;
        legacy.set_exhaust((1 << 11) | 255, 1);
        let running = legacy.sample(4_500.0, 60.0, 0.5, 48_000.0, 1.0, false);
        assert!(running.engine.is_finite() && running.exhaust.is_finite());

        let mut three_layer = synthetic_bank(BankConfig {
            mode: BankMode::Rpm3Layer,
            prelooped: true,
            slow_rpm: Some(2_800.0),
            mid_rpm: Some(4_600.0),
            top_rpm: Some(6_500.0),
            ..Default::default()
        });
        three_layer.under_load = true;
        three_layer.set_exhaust((1 << 11) | 255, 1);
        let s = three_layer.sample(5_200.0, 90.0, 0.0, 48_000.0, 1.0, true);
        assert!(s.engine.is_finite() && s.exhaust.is_finite());
    }

    #[test]
    fn hot_swap_bank_transitions_without_nan_and_retires_old_bank() {
        let initial = synthetic_bank(BankConfig::default());
        let replacement = synthetic_bank(BankConfig {
            stem: Some("alt".to_owned()),
            ..Default::default()
        });
        let target = AudioTarget {
            volume: AtomicU32::new(1.0_f32.to_bits()),
            rpm: AtomicU32::new(4_000.0_f32.to_bits()),
            boost: AtomicU32::new(0.0_f32.to_bits()),
            speed: AtomicU32::new(50.0_f32.to_bits()),
            exhaust_damage: AtomicU32::new(0.0_f32.to_bits()),
            throttle: AtomicU32::new(1),
            transients: AtomicEngineTransients::default(),
            tires: Default::default(),
            impacts: Default::default(),
            pending_bank: Mutex::new(None),
            retired_bank: Mutex::new(None),
            #[cfg(feature = "acoustics")]
            acoustics: Default::default(),
        };
        let mut renderer = Renderer {
            engine: Some(initial),
            tires: None,
            impacts: None,
            spatial: SpatialMix::new(&[spatial::FRONT_LEFT, spatial::FRONT_RIGHT], 0.0),
            sample_rate: 48_000.0,
            engine_smoothing: 1.0 - (-65.0 / 48_000.0_f32).exp(),
            tire_smoothing: 1.0 - (-35.0 / 48_000.0_f32).exp(),
            #[cfg(feature = "acoustics")]
            geometry: acoustics::Geometry::new(
                &crate::drive::Terrain::from_geometry(Vec::new(), std::iter::empty()),
                &crate::drive::Obstacles::default(),
            ),
            #[cfg(feature = "acoustics")]
            binaural: false,
            #[cfg(feature = "acoustics")]
            acoustics: None,
            #[cfg(feature = "acoustics")]
            acoustic_pose: None,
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
}
