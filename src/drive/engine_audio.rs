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
        Arc,
        atomic::{AtomicU32, Ordering::Relaxed},
    },
};

#[cfg(not(windows))]
use cpal::{
    FromSample, SampleFormat, SizedSample,
    traits::{DeviceTrait, HostTrait, StreamTrait},
};

use super::{
    engine::{IDLE_RPM, REDLINE_RPM},
    exhaust::{Exhaust, PLAYBACK_HZ, SHIFT_POP},
    physics::{Impacts, TireContact},
    powertrain::Powertrain,
    terrain::{GRAINY_SNOW, ICE, PACKED_SNOW, ROCK, SNOW_BANK, SNOW_FIELD, SNOW_SCRUB, is_road},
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
    throttle: AtomicU32,
    limiter: AtomicU32,
    detonation: AtomicU32,
    chatter: AtomicU32,
    tires: [AtomicU32; 4],
    impacts: ImpactCommands,
    #[cfg(feature = "acoustics")]
    acoustics: Arc<acoustics::Exchange>,
}

pub(super) struct EngineAudio {
    #[cfg(windows)]
    _stream: wasapi::Stream,
    #[cfg(not(windows))]
    _stream: cpal::Stream,
    target: Arc<AudioTarget>,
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
                EngineMixer::load(&archive(&data)?, sound)
            }
            Self::Folder(path) => {
                let mut files = BTreeMap::new();
                for file in std::fs::read_dir(path)? {
                    let file = file?;
                    let name = file.file_name().to_string_lossy().into_owned();
                    if name.ends_with(".wav") && file.file_type()?.is_file() {
                        files.insert(name, std::fs::read(file.path())?);
                    }
                }
                let entries = files
                    .iter()
                    .map(|(name, bytes)| (name.as_str(), bytes.as_slice()))
                    .collect();
                EngineMixer::load(&entries, "engine")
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
        exhaust: &mut Exhaust,
        #[cfg(feature = "acoustics")] geometry: acoustics::Geometry,
    ) -> Result<Self> {
        let engine = sound.and_then(|source| {
            source
                .load(game)
                .inspect_err(|error| eprintln!("Son moteur indisponible : {error}"))
                .ok()
        });
        if let Some(engine) = &engine {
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
        };
        let target = Arc::new(AudioTarget {
            volume: AtomicU32::new(volume.to_bits()),
            rpm: AtomicU32::new(IDLE_RPM.to_bits()),
            boost: AtomicU32::new(0),
            speed: AtomicU32::new(0.0_f32.to_bits()),
            throttle: AtomicU32::new(0),
            limiter: AtomicU32::new(0),
            detonation: AtomicU32::new(0),
            chatter: AtomicU32::new(0),
            tires: Default::default(),
            impacts: Default::default(),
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

    pub(super) fn reset_impacts(&self) {
        self.target.impacts.reset();
    }

    #[cfg(feature = "acoustics")]
    pub(super) fn acoustic_pose(&self, pose: acoustics::Pose) {
        *self.target.acoustics.pose.lock().unwrap() = Some(pose);
    }

    pub(super) fn update(
        &self,
        powertrain: &Powertrain,
        speed_kmh: f32,
        tires: [TireContact; 4],
        exhaust: &Exhaust,
        paused: bool,
        launching: bool,
    ) {
        self.target
            .rpm
            .store(powertrain.engine.rpm().to_bits(), Relaxed);
        self.target
            .boost
            .store(powertrain.engine.boost.to_bits(), Relaxed);
        self.target.speed.store(speed_kmh.to_bits(), Relaxed);
        let engine = &powertrain.engine;
        let throttle = u32::from(launching || engine.combustion >= 0.05 || engine.limiter_cut)
            | u32::from(paused) << 1
            | u32::from(launching) << 2;
        self.target.throttle.store(throttle, Relaxed);
        self.target.limiter.store(
            engine.limiter_cuts << 1 | u32::from(engine.limiter_cut),
            Relaxed,
        );
        self.target
            .detonation
            .store(exhaust.audio_command(), Relaxed);
        self.target.chatter.store(exhaust.chatter, Relaxed);
        for (contact, target) in tires.into_iter().zip(&self.target.tires) {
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
                *output.next().unwrap() = T::from_sample(value);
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
        let acoustics = acoustics::Renderer::new(
            mixer.geometry,
            _target.acoustics.clone(),
            speakers,
            sample_rate,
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
            acoustics,
            #[cfg(feature = "acoustics")]
            acoustic_pose: None,
        }
    }

    fn render(&mut self, frames: usize, target: &AudioTarget, mut write: impl FnMut(f32)) {
        let rate = self.sample_rate;
        let volume = f32::from_bits(target.volume.load(Relaxed));
        let rpm = f32::from_bits(target.rpm.load(Relaxed));
        let boost = f32::from_bits(target.boost.load(Relaxed));
        let speed = f32::from_bits(target.speed.load(Relaxed));
        let throttle = target.throttle.load(Relaxed);
        let paused = throttle & 2 != 0;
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
            engine.set_limiter(target.limiter.load(Relaxed));
            engine.set_exhaust(
                target.detonation.load(Relaxed),
                target.chatter.load(Relaxed),
            );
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
            let road = is_road(contact.surface)
                && !matches!(contact.surface, ICE | PACKED_SNOW | GRAINY_SNOW);
            let slip = contact.slip_speed;
            let gain = if road {
                ramp(slip, 1.3, 8.0)
            } else {
                ramp(slip, 0.75, 8.0)
            };
            let gain = gain * ramp(speed, 3.0, 16.0);
            let (layer, level) = if road {
                (0, 0.38 * gain)
            } else {
                let rolling = 0.15 * ramp(contact.rolling_speed, 1.5, 25.0);
                let layer = match contact.surface {
                    ICE | GRAINY_SNOW => 2,
                    PACKED_SNOW => 3,
                    SNOW_BANK | SNOW_FIELD | SNOW_SCRUB => 4,
                    ROCK => 5,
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

struct Pcm {
    samples: Vec<f32>,
    rate: f32,
}

impl Pcm {
    fn load(entries: &BTreeMap<&str, &[u8]>, name: &str) -> Result<Self> {
        let wav = entries.get(name).ok_or_else(|| format!("{name} absent"))?;
        Self::read(wav).map_err(|error| format!("{name} : {error}").into())
    }

    fn read(wav: &[u8]) -> Result<Self> {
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
        Ok(Self { samples, rate })
    }

    fn at(&self, position: f32) -> f32 {
        let index = position as usize;
        let frac = position - index as f32;
        let first = self.samples.get(index).copied().unwrap_or(0.0);
        let next = self.samples.get(index + 1).copied().unwrap_or(0.0);
        first + (next - first) * frac
    }
}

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
        let wheel = |fraction| -> Result<_> {
            let [road, gravel, ice, snow, deep_snow, rock] =
                TIRE_SAMPLES.map(|name| SampleLoop::load(&entries, name, 0));
            let mut samples = [road?, gravel?, ice?, snow?, deep_snow?, rock?];
            // Offset identical recordings so two sliding tires don't produce identical signals.
            for sample in &mut samples {
                sample.position = sample.end * fraction;
            }
            Ok(samples)
        };
        Ok(Self {
            loops: [wheel(0.0)?, wheel(0.23)?, wheel(0.51)?, wheel(0.76)?],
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
        let mut pcm = Pcm::load(entries, name)?;
        let end = pcm.samples.len();
        let length = end
            .checked_sub(start)
            .filter(|length| *length >= 2)
            .ok_or_else(|| format!("point de boucle hors de {name}"))?;

        // Crossfade the seam to avoid the clicks on the original PCM boundaries.
        let overlap = (pcm.rate as usize / 250).min(length / 3);
        for i in 0..overlap {
            let tail = end - overlap + i;
            let alpha = (i + 1) as f32 / overlap as f32;
            pcm.samples[tail] += (pcm.samples[start + i] - pcm.samples[tail]) * alpha;
        }
        pcm.samples.push(pcm.samples[start + overlap]);
        Ok(Self {
            pcm,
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
    ) -> Result<Self> {
        Ok(Self {
            front: SampleLoop::load(entries, front, loop_starts[0])?,
            rear: SampleLoop::load(entries, rear, loop_starts[1])?,
        })
    }

    fn sample(&mut self, step: f32) -> [f32; 2] {
        [self.front.sample(step), self.rear.sample(step)]
    }
}

struct EngineMixer {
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
    launch_voice: Option<(usize, f32)>,
    firing: f32,
}

impl EngineMixer {
    fn load(entries: &BTreeMap<&str, &[u8]>, sound: &str) -> Result<Self> {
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
        Ok(Self {
            idle: SampleLoop::load(entries, "detidle.wav", 0)?,
            slow: EnginePair::load(
                entries,
                &format!("fs-{sound}.wav"),
                &format!("rs-{sound}.wav"),
                [0, 0],
            )?,
            mid: EnginePair::load(
                entries,
                &format!("fm-{sound}.wav"),
                &format!("rm-{sound}.wav"),
                [0, 0],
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
            )?,
            whine: SampleLoop::load(entries, "whine.wav", 0)?,
            chatter: Pcm::load(entries, "chatter.wav")?,
            backfire: [
                Pcm::load(entries, "det1.wav")?,
                det2,
                Pcm::load(entries, "det3.wav")?,
                Pcm::load(entries, "det4.wav")?,
                Pcm {
                    samples: shift_pop,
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
            launch_voice: None,
            firing: 1.0,
        })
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
        // Keep the loaded sample running and gate its amplitude on an ignition cut.
        let firing = if self.limiter & 1 != 0 { 0.18 } else { 1.0 };
        self.firing += (firing - self.firing) * (420.0 / sample_rate).min(1.0);
        self.fade_in = (self.fade_in + 65.0 / sample_rate).min(1.0);

        // Adapt the PC game's pitch and load layers to the prototype's own RPM range.
        // DirectSound used these as playback frequencies, including for the 32 kHz WAVs.
        let pitch = 2_000.0 + 6_500.0 * (self.rpm / REDLINE_RPM).clamp(0.0, 1.0);
        let idle = 1.0 - ramp(self.rpm, IDLE_RPM, 1_950.0);
        let running = ramp(self.rpm, 1_300.0, 2_150.0);
        let slow = 1.0 - ramp(self.rpm, 1_700.0, 2_900.0);
        let boost = self.load * self.boost;
        let slow_step =
            BASE_FREQUENCY * (0.25 * ramp(pitch, 2_000.0, 3_000.0)).exp2() / sample_rate;
        let mid_step =
            11_025.0 * ((pitch.clamp(2_200.0, 8_500.0) - 2_200.0) / 3_150.0).exp2() / sample_rate;
        let whine_step = 11_025.0 * (self.speed.clamp(0.0, 160.0) / 80.0).exp2() / sample_rate;
        let whine =
            self.load * ramp(self.speed, 0.0, 20.0) * (1.0 - ramp(self.speed, 130.0, 160.0));
        let [slow_front, slow_rear] = self.slow.sample(slow_step);
        let [mid_front, mid_rear] = self.mid.sample(mid_step);
        let [turbo_front, turbo_rear] = self.turbo.sample(mid_step);
        let slow_gain = 0.75 * slow * (1.0 - 0.45 * idle);
        let mid_gain = 0.85 * running * (1.0 - boost);
        let turbo_gain = running * boost;
        let front = slow_front * slow_gain + mid_front * mid_gain + turbo_front * turbo_gain;
        let rear = slow_rear * slow_gain + mid_rear * mid_gain + turbo_rear * turbo_gain;
        let idle = self.idle.sample(BASE_FREQUENCY / sample_rate) * idle * (1.0 - self.load);
        let transmission = self.whine.sample(whine_step) * whine;
        let pops = if paused {
            0.0
        } else {
            self.exhaust_sample(sample_rate)
                + self.limiter_sample(sample_rate)
                + self.launch_sample(sample_rate)
        };
        let gain = 0.65 * self.fade_in;
        CarSound {
            engine: gain * (0.80 * front * self.firing + 0.14 * transmission),
            exhaust: gain * (0.92 * rear * self.firing + 0.65 * idle + pops),
            ..Default::default()
        }
    }

    fn exhaust_sample(&mut self, sample_rate: f32) -> f32 {
        let step = PLAYBACK_HZ / sample_rate;
        let index = (self.detonation >> 8 & 7) as usize;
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

fn limit_peak(sample: f32) -> f32 {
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
}
