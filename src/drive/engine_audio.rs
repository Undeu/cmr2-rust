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
            Ordering::{AcqRel, Acquire, Relaxed, Release},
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
    exhaust::{DetonationTrack, Exhaust, ExhaustSound, PLAYBACK_HZ, SHIFT_POP, analyze_bank},
    physics::{Car, Impacts, TireContact},
    terrain::SurfaceKind,
};
use crate::{Result, archive, decode, field, u16_at, u32_at};
use impact::{ImpactCommands, ImpactMixer};
use spatial::CarSound;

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
    load: AtomicU32,
    interior: AtomicU32,
    cone_angle_deg: AtomicU32,
    listener_distance_m: AtomicU32,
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
        let load = if engine.limiter_cut {
            1.0
        } else {
            // Invert engine.rs airflow curve: combustion = throttle * (1.35 - 0.35 * throttle).
            let c = engine.combustion.clamp(0.0, 1.0);
            ((1.35 - (1.8225 - 1.40 * c).max(0.0).sqrt()) / 0.70).clamp(0.0, 1.0)
        };
        Self {
            rpm: engine.rpm(),
            boost: engine.boost,
            speed_kmh: car.velocity.length() * 3.6,
            exhaust_damage: car.damage.exhaust_damage,
            under_load: engine.combustion >= 0.05 || engine.limiter_cut,
            load,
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
    #[cfg(not(windows))]
    _stream: Option<cpal::Stream>,
    target: Arc<AudioTarget>,
}

impl Drop for EngineAudio {
    fn drop(&mut self) {
        drop(self._stream.take());
        self.target.acoustics.clear_cached_outputs();
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
enum BankMode {
    #[default]
    Legacy,
    #[serde(rename = "rpm_3layer")]
    Rpm3Layer,
    #[serde(rename = "rpm_layers")]
    RpmLayers,
    #[serde(rename = "multitrack")]
    Multitrack,
}

fn default_one() -> f32 {
    1.0
}

fn default_turbo_gain() -> f32 {
    0.25
}

fn default_turbo_min_pitch() -> f32 {
    0.72
}

fn default_turbo_max_pitch() -> f32 {
    1.38
}

fn default_fade_in_shape() -> f32 {
    -0.255
}

fn default_fade_out_shape() -> f32 {
    0.255
}

fn default_oneshot_threshold() -> f32 {
    0.30
}

fn default_oneshot_rearm() -> f32 {
    0.15
}

fn default_oneshot_cooldown() -> f32 {
    0.35
}

#[derive(Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
struct CurvePoint {
    x: f32,
    y: f32,
    #[serde(default)]
    shape: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
enum EmitterBus {
    Engine,
    Exhaust,
}

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct MultitrackClipSpec {
    file: String,
    start_rpm: f32,
    end_rpm: f32,
    ref_rpm: f32,
    #[serde(default)]
    gain_db: f32,
    #[serde(default)]
    fade_in: Option<[f32; 2]>,
    #[serde(default = "default_fade_in_shape")]
    fade_in_shape: f32,
    #[serde(default)]
    fade_out: Option<[f32; 2]>,
    #[serde(default = "default_fade_out_shape")]
    fade_out_shape: f32,
}

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct ThrottleOneshotSpec {
    file: String,
    #[serde(default = "default_oneshot_threshold")]
    threshold: f32,
    #[serde(default = "default_oneshot_rearm")]
    rearm: f32,
    #[serde(default)]
    gain_db: f32,
    #[serde(default = "default_oneshot_cooldown")]
    cooldown_s: f32,
}

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct MultitrackTrackSpec {
    bus: EmitterBus,
    #[serde(default)]
    gain_db: f32,
    #[serde(default)]
    rpm_db: Vec<CurvePoint>,
    #[serde(default)]
    throttle_db: Vec<CurvePoint>,
    #[serde(default)]
    cone_db: Vec<CurvePoint>,
    #[serde(default)]
    distance_db: Vec<CurvePoint>,
    #[serde(default)]
    clips: Vec<MultitrackClipSpec>,
    #[serde(default)]
    oneshots: Vec<ThrottleOneshotSpec>,
}

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct MultitrackMixSpec {
    #[serde(default)]
    master_db: f32,
    tracks: Vec<MultitrackTrackSpec>,
}

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct RpmLayerSpec {
    rpm: f32,
    front: String,
    rear: String,
    #[serde(default = "default_one")]
    gain: f32,
}

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct TurboSpoolSpec {
    file: String,
    #[serde(default = "default_turbo_gain")]
    gain: f32,
    #[serde(default = "default_turbo_min_pitch")]
    min_pitch: f32,
    #[serde(default = "default_turbo_max_pitch")]
    max_pitch: f32,
    #[serde(default)]
    gain_db: Option<f32>,
    #[serde(default)]
    volume_db_curve: Vec<CurvePoint>,
    #[serde(default)]
    pitch_octaves_curve: Vec<CurvePoint>,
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
    #[serde(default)]
    on_layers: Vec<RpmLayerSpec>,
    #[serde(default)]
    off_layers: Vec<RpmLayerSpec>,
    #[serde(default)]
    interior_mix: Option<MultitrackMixSpec>,
    #[serde(default)]
    exterior_mix: Option<MultitrackMixSpec>,
    #[serde(default)]
    turbo_spool: Option<TurboSpoolSpec>,
    #[serde(default)]
    load_exponent: Option<f32>,
    #[serde(default)]
    overdrive: Option<f32>,
    #[serde(default)]
    front_gain: Option<f32>,
    #[serde(default)]
    rear_gain: Option<f32>,
    #[serde(default)]
    exhaust_gain: Option<f32>,
}

fn validate_curve(label: &str, curve: &[CurvePoint]) -> Result<()> {
    for pt in curve {
        if !pt.x.is_finite() || !pt.y.is_finite() || !pt.shape.is_finite() {
            return Err(format!("{label}: point de courbe non fini").into());
        }
    }
    Ok(())
}

fn validate_turbo_spool(turbo: &TurboSpoolSpec) -> Result<()> {
    if turbo.file.is_empty()
        || !turbo.gain.is_finite()
        || turbo.gain < 0.0
        || !turbo.min_pitch.is_finite()
        || turbo.min_pitch <= 0.0
        || !turbo.max_pitch.is_finite()
        || turbo.max_pitch < turbo.min_pitch
        || turbo.gain_db.is_some_and(|v| !v.is_finite())
    {
        return Err("turbo_spool invalide dans bank.json".into());
    }
    validate_curve("turbo_spool.volume_db_curve", &turbo.volume_db_curve)?;
    validate_curve("turbo_spool.pitch_octaves_curve", &turbo.pitch_octaves_curve)?;
    Ok(())
}

fn validate_multitrack_mix(label: &str, mix: &MultitrackMixSpec) -> Result<()> {
    if !mix.master_db.is_finite() {
        return Err(format!("{label}: master_db invalide").into());
    }
    if mix.tracks.is_empty() {
        return Err(format!("{label}: au moins une piste requise").into());
    }
    for (ti, track) in mix.tracks.iter().enumerate() {
        if !track.gain_db.is_finite() {
            return Err(format!("{label}.tracks[{ti}]: gain_db invalide").into());
        }
        validate_curve(&format!("{label}.tracks[{ti}].rpm_db"), &track.rpm_db)?;
        validate_curve(&format!("{label}.tracks[{ti}].throttle_db"), &track.throttle_db)?;
        validate_curve(&format!("{label}.tracks[{ti}].cone_db"), &track.cone_db)?;
        validate_curve(&format!("{label}.tracks[{ti}].distance_db"), &track.distance_db)?;
        for (ci, clip) in track.clips.iter().enumerate() {
            if clip.file.is_empty()
                || !clip.start_rpm.is_finite()
                || !clip.end_rpm.is_finite()
                || clip.end_rpm <= clip.start_rpm
                || !clip.ref_rpm.is_finite()
                || clip.ref_rpm < 0.0
                || !clip.gain_db.is_finite()
                || !clip.fade_in_shape.is_finite()
                || !clip.fade_out_shape.is_finite()
            {
                return Err(format!("{label}.tracks[{ti}].clips[{ci}] invalide").into());
            }
            if let Some([a, b]) = clip.fade_in
                && (!a.is_finite() || !b.is_finite() || b <= a)
            {
                return Err(format!("{label}.tracks[{ti}].clips[{ci}].fade_in invalide").into());
            }
            if let Some([a, b]) = clip.fade_out
                && (!a.is_finite() || !b.is_finite() || b <= a)
            {
                return Err(format!("{label}.tracks[{ti}].clips[{ci}].fade_out invalide").into());
            }
        }
        for (oi, os) in track.oneshots.iter().enumerate() {
            if os.file.is_empty()
                || !os.threshold.is_finite()
                || !os.rearm.is_finite()
                || os.threshold <= os.rearm
                || !os.gain_db.is_finite()
                || !os.cooldown_s.is_finite()
                || os.cooldown_s < 0.0
            {
                return Err(format!("{label}.tracks[{ti}].oneshots[{oi}] invalide").into());
            }
        }
    }
    Ok(())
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
        if self.mode == BankMode::RpmLayers {
            if self.on_layers.len() < 2 {
                return Err("bank.json en mode rpm_layers requiert au moins 2 on_layers".into());
            }
            let validate_stack = |label: &str, stack: &[RpmLayerSpec]| -> Result<()> {
                let mut prev = 0.0_f32;
                for layer in stack {
                    if !layer.rpm.is_finite() || layer.rpm <= prev {
                        return Err(format!("{label}: rpm doivent être finis et strictement croissants").into());
                    }
                    if !layer.gain.is_finite() || layer.gain < 0.0 {
                        return Err(format!("{label}: gain invalide").into());
                    }
                    if layer.front.is_empty() || layer.rear.is_empty() {
                        return Err(format!("{label}: nom de fichier manquant").into());
                    }
                    prev = layer.rpm;
                }
                Ok(())
            };
            validate_stack("on_layers", &self.on_layers)?;
            if !self.off_layers.is_empty() {
                validate_stack("off_layers", &self.off_layers)?;
            }
            if let Some(turbo) = &self.turbo_spool {
                validate_turbo_spool(turbo)?;
            }
            if let Some(exp) = self.load_exponent
                && (!exp.is_finite() || exp <= 0.0)
            {
                return Err("load_exponent invalide dans bank.json".into());
            }
            if let Some(od) = self.overdrive
                && (!od.is_finite() || od < 0.0)
            {
                return Err("overdrive invalide dans bank.json".into());
            }
            for (label, g) in [("front_gain", self.front_gain), ("rear_gain", self.rear_gain)] {
                if let Some(val) = g
                    && (!val.is_finite() || val < 0.0)
                {
                    return Err(format!("{label} invalide dans bank.json").into());
                }
            }
        }
        if self.mode == BankMode::Multitrack {
            if self.exterior_mix.is_none() && self.interior_mix.is_none() {
                return Err("bank.json en mode multitrack requiert interior_mix ou exterior_mix".into());
            }
            if let Some(mix) = &self.interior_mix {
                validate_multitrack_mix("interior_mix", mix)?;
            }
            if let Some(mix) = &self.exterior_mix {
                validate_multitrack_mix("exterior_mix", mix)?;
            }
            if let Some(turbo) = &self.turbo_spool {
                validate_turbo_spool(turbo)?;
            }
            if let Some(g) = self.exhaust_gain
                && (!g.is_finite() || g < 0.0)
            {
                return Err("exhaust_gain invalide dans bank.json".into());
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
                let entries = archive(&data)?;
                let stem = entries
                    .keys()
                    .find_map(|name| name.strip_prefix("fs-")?.strip_suffix(".wav"))
                    .unwrap_or(sound);
                EngineMixer::load(&entries, stem, BankConfig::default())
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
            *exhaust = Exhaust::from_tracks(engine.detonation_tracks());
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
            transients: AtomicEngineTransients::default(),
            tires: Default::default(),
            impacts: Default::default(),
            pending_bank: Mutex::default(),
            retired_bank: Mutex::default(),
            acoustics: Default::default(),
        });
        #[cfg(windows)]
        let stream = wasapi::Stream::start(mixer, target.clone(), exhaust_pan)?;
        #[cfg(not(windows))]
        let stream = start_cpal(mixer, target.clone(), exhaust_pan)?;
        Ok(Self {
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

    #[allow(dead_code)]
    pub(super) fn swap_bank(
        &self,
        game: &Path,
        sound: AudioSource<'_>,
        idle_rpm: f32,
        redline_rpm: f32,
    ) -> Result<[DetonationTrack; 5]> {
        let mut engine = sound.load(game)?;
        engine.engine_idle_rpm = idle_rpm;
        engine.engine_redline_rpm = redline_rpm;
        engine.rpm = idle_rpm;
        let tracks = engine.detonation_tracks();
        let _ = self.target.retired_bank.lock().unwrap_or_else(|e| e.into_inner()).take();
        *self.target.pending_bank.lock().unwrap_or_else(|e| e.into_inner()) = Some(Box::new(engine));
        Ok(tracks)
    }

    pub(super) fn acoustic_pose(&self, pose: acoustics::Pose) {
        *self.target.acoustics.pose.lock().unwrap_or_else(|e| e.into_inner()) = Some(pose);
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
        let load = if launching { 1.0 } else { car.load.clamp(0.0, 1.0) };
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
    )?;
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
    geometry: acoustics::Geometry,
    binaural: bool,
    acoustics: Option<acoustics::Renderer>,
    acoustic_pose: Option<acoustics::Pose>,
}

impl Renderer {
    fn new(
        mixer: DriveMixer,
        speakers: &[u32],
        _exhaust_pan: f32,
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
        Ok(Self {
            engine: mixer.engine,
            tires: mixer.tires,
            impacts: mixer.impacts,
            channels: speakers.len(),
            sample_rate,
            engine_smoothing: 1.0 - (-65.0 / sample_rate).exp(),
            tire_smoothing: 1.0 - (-35.0 / sample_rate).exp(),
            geometry,
            binaural,
            acoustics: Some(acoustics),
            acoustic_pose: None,
        })
    }

    #[cfg(windows)]
    fn reopen(
        &mut self,
        speakers: &[u32],
        _exhaust_pan: f32,
        sample_rate: f32,
        target: &AudioTarget,
    ) {
        self.channels = speakers.len();
        self.sample_rate = sample_rate;
        self.engine_smoothing = 1.0 - (-65.0 / sample_rate).exp();
        self.tire_smoothing = 1.0 - (-35.0 / sample_rate).exp();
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

    fn render(&mut self, frames: usize, target: &AudioTarget, mut write: impl FnMut(f32)) {
        let rate = self.sample_rate;
        let volume = finite_or(f32::from_bits(target.volume.load(Relaxed)), 0.0);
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
            engine.target_load = if matches!(engine.config.mode, BankMode::RpmLayers | BankMode::Multitrack) {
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
                for channel in 0..self.channels {
                    write(limit_peak(
                        frame.get(channel).copied().unwrap_or_default() * volume,
                    ));
                }
                continue;
            }
            for _ in 0..self.channels {
                write(0.0);
            }
        }
    }
}

fn tire_surface_levels(
    kind: SurfaceKind,
    slip_speed: f32,
    rolling_speed: f32,
    speed: f32,
) -> [f32; TIRE_SAMPLES.len()] {
    let hard_road = matches!(kind, SurfaceKind::Asphalt | SurfaceKind::Road);
    let gain = if hard_road {
        ramp(slip_speed, 3.0, 10.0)
    } else {
        ramp(slip_speed, 0.75, 8.0)
    };
    let gain = gain * ramp(speed, 3.0, 16.0);
    let (layer, level) = match kind {
        SurfaceKind::Asphalt => (5, 0.38 * gain),
        SurfaceKind::Road => (0, 0.38 * gain),
        SurfaceKind::Ice | SurfaceKind::GrainySnow => {
            let rolling = 0.15 * ramp(rolling_speed, 1.5, 25.0);
            (2, rolling + (0.49 - rolling) * gain)
        }
        SurfaceKind::PackedSnow => {
            let rolling = 0.15 * ramp(rolling_speed, 1.5, 25.0);
            (3, rolling + (0.49 - rolling) * gain)
        }
        SurfaceKind::SnowBank | SurfaceKind::SnowField | SurfaceKind::SnowScrub => {
            let rolling = 0.15 * ramp(rolling_speed, 1.5, 25.0);
            (4, rolling + (0.49 - rolling) * gain)
        }
        SurfaceKind::Rock => {
            let rolling = 0.15 * ramp(rolling_speed, 1.5, 25.0);
            (5, rolling + (0.49 - rolling) * gain)
        }
        SurfaceKind::Gravel
        | SurfaceKind::Soil
        | SurfaceKind::SoilGrassEdge
        | SurfaceKind::Grass
        | SurfaceKind::Mud
        | SurfaceKind::ShallowWater
        | SurfaceKind::DeepWater
        | SurfaceKind::Default => {
            let rolling = 0.15 * ramp(rolling_speed, 1.5, 25.0);
            (1, rolling + (0.49 - rolling) * gain)
        }
    };
    let mut levels = [0.0; TIRE_SAMPLES.len()];
    levels[layer] = level;
    levels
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

    fn sample_cubic(&mut self, step: f32) -> f32 {
        let pos = self.position;
        let base = pos as isize;
        let t = pos - base as f32;
        let restart_i = self.restart as isize;
        let end_i = self.end as isize;
        let loop_len = (end_i - restart_i).max(1);
        let at_wrapped = |offset: isize| -> f32 {
            let mut idx = base + offset;
            if idx >= end_i {
                idx = restart_i + (idx - end_i).rem_euclid(loop_len);
            } else if idx < restart_i {
                idx = if base >= restart_i {
                    restart_i + (idx - restart_i).rem_euclid(loop_len)
                } else {
                    idx.max(0)
                };
            }
            self.pcm.samples.get(idx as usize).copied().unwrap_or(0.0)
        };
        let y0 = at_wrapped(-1);
        let y1 = at_wrapped(0);
        let y2 = at_wrapped(1);
        let y3 = at_wrapped(2);
        let c0 = y1;
        let c1 = 0.5 * (y2 - y0);
        let c2 = y0 - 2.5 * y1 + 2.0 * y2 - 0.5 * y3;
        let c3 = 0.5 * (y3 - y0) + 1.5 * (y1 - y2);
        let sample = ((c3 * t + c2) * t + c1) * t + c0;
        self.position += step;
        if self.position >= self.end {
            self.position = self.restart + (self.position - self.end) % (self.end - self.restart);
        }
        sample
    }
}

#[derive(Clone)]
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

struct RpmLayer {
    rpm: f32,
    gain: f32,
    pair: EnginePair,
}

struct TurboSpool {
    loop_sample: SampleLoop,
    gain: f32,
    min_pitch: f32,
    max_pitch: f32,
    gain_db: Option<f32>,
    volume_db_curve: Vec<CurvePoint>,
    pitch_octaves_curve: Vec<CurvePoint>,
}

impl TurboSpool {
    fn sample(&mut self, boost: f32, load: f32, rpm_norm: f32, sample_rate: f32, cubic: bool) -> f32 {
        let (pitch, t_gain) = if !self.volume_db_curve.is_empty() {
            let db = fmod_slider_to_db(eval_curve(&self.volume_db_curve, boost))
                + self.gain_db.unwrap_or(0.0);
            let gain = db_to_linear(db);
            let pitch = if !self.pitch_octaves_curve.is_empty() {
                (2.0 * eval_curve(&self.pitch_octaves_curve, boost))
                    .exp2()
                    .clamp(0.25, 2.2)
            } else {
                self.min_pitch + (self.max_pitch - self.min_pitch) * boost.clamp(0.0, 1.0)
            };
            (pitch, gain)
        } else {
            let pitch = self.min_pitch
                + (self.max_pitch - self.min_pitch) * (0.65 * boost + 0.35 * rpm_norm);
            let gain = self.gain * boost.max(0.0).powf(1.2) * (0.25 + 0.75 * load);
            (pitch, gain)
        };
        let step = self.loop_sample.pcm.rate * pitch / sample_rate;
        let s = if cubic {
            self.loop_sample.sample_cubic(step)
        } else {
            self.loop_sample.sample(step)
        };
        s * t_gain
    }
}

struct MultitrackClip {
    loop_sample: SampleLoop,
    start_rpm: f32,
    end_rpm: f32,
    ref_rpm: f32,
    gain_lin: f32,
    fade_in: Option<[CurvePoint; 2]>,
    fade_out: Option<[CurvePoint; 2]>,
}

struct ThrottleOneshot {
    pcm: Pcm,
    threshold: f32,
    rearm: f32,
    gain_lin: f32,
    cooldown_s: f32,
    cursor: f32,
    cooldown: f32,
    armed: bool,
}

impl ThrottleOneshot {
    fn reset(&mut self) {
        self.cursor = self.pcm.samples.len() as f32;
        self.cooldown = 0.0;
        self.armed = true;
    }
}

struct MultitrackTrack {
    bus: EmitterBus,
    gain_db: f32,
    rpm_db: Vec<CurvePoint>,
    throttle_db: Vec<CurvePoint>,
    cone_db: Vec<CurvePoint>,
    distance_db: Vec<CurvePoint>,
    clips: Vec<MultitrackClip>,
    oneshots: Vec<ThrottleOneshot>,
}

struct MultitrackMix {
    master_db: f32,
    tracks: Vec<MultitrackTrack>,
}

impl MultitrackMix {
    fn load(
        spec: &MultitrackMixSpec,
        entries: &BTreeMap<&str, &[u8]>,
        prelooped: bool,
        loop_cache: &mut BTreeMap<String, SampleLoop>,
        pcm_cache: &mut BTreeMap<String, Pcm>,
    ) -> Result<Self> {
        let mut tracks = Vec::with_capacity(spec.tracks.len());
        for t in &spec.tracks {
            let mut clips = Vec::with_capacity(t.clips.len());
            for c in &t.clips {
                let mut loop_sample = if let Some(cached) = loop_cache.get(&c.file) {
                    cached.clone()
                } else {
                    let loaded = SampleLoop::load_with_options(entries, &c.file, 0, prelooped)?;
                    loop_cache.insert(c.file.clone(), loaded.clone());
                    loaded
                };
                // Slight deterministic phase offset per clip instance so shared loops never comb-filter.
                let phase_seed = (tracks.len() * 17 + clips.len() * 31) % 100;
                loop_sample.position = loop_sample.restart
                    + (loop_sample.end - loop_sample.restart) * (phase_seed as f32 / 100.0);
                let fade_in = c.fade_in.map(|[a, b]| {
                    [
                        CurvePoint {
                            x: a,
                            y: 0.0,
                            shape: c.fade_in_shape,
                        },
                        CurvePoint {
                            x: b,
                            y: 1.0,
                            shape: 0.0,
                        },
                    ]
                });
                let fade_out = c.fade_out.map(|[a, b]| {
                    [
                        CurvePoint {
                            x: a,
                            y: 1.0,
                            shape: c.fade_out_shape,
                        },
                        CurvePoint {
                            x: b,
                            y: 0.0,
                            shape: 0.0,
                        },
                    ]
                });
                clips.push(MultitrackClip {
                    loop_sample,
                    start_rpm: c.start_rpm,
                    end_rpm: c.end_rpm,
                    ref_rpm: c.ref_rpm,
                    gain_lin: db_to_linear(c.gain_db),
                    fade_in,
                    fade_out,
                });
            }
            let mut oneshots = Vec::with_capacity(t.oneshots.len());
            for os in &t.oneshots {
                let pcm = if let Some(cached) = pcm_cache.get(&os.file) {
                    cached.clone()
                } else {
                    let loaded = Pcm::load(entries, &os.file)?;
                    pcm_cache.insert(os.file.clone(), loaded.clone());
                    loaded
                };
                let len = pcm.samples.len() as f32;
                oneshots.push(ThrottleOneshot {
                    pcm,
                    threshold: os.threshold,
                    rearm: os.rearm,
                    gain_lin: db_to_linear(os.gain_db),
                    cooldown_s: os.cooldown_s,
                    cursor: len,
                    cooldown: 0.0,
                    armed: true,
                });
            }
            tracks.push(MultitrackTrack {
                bus: t.bus,
                gain_db: t.gain_db,
                rpm_db: t.rpm_db.clone(),
                throttle_db: t.throttle_db.clone(),
                cone_db: t.cone_db.clone(),
                distance_db: t.distance_db.clone(),
                clips,
                oneshots,
            });
        }
        Ok(Self {
            master_db: spec.master_db,
            tracks,
        })
    }

    fn reset_oneshots(&mut self) {
        for track in &mut self.tracks {
            for os in &mut track.oneshots {
                os.reset();
            }
        }
    }
}

fn eval_curve(pts: &[CurvePoint], x: f32) -> f32 {
    if pts.is_empty() {
        return 0.0;
    }
    if x <= pts[0].x {
        return pts[0].y;
    }
    let last = pts.len() - 1;
    if x >= pts[last].x {
        return pts[last].y;
    }
    for pair in pts.windows(2) {
        let (p0, p1) = (pair[0], pair[1]);
        if x <= p1.x {
            let t = ((x - p0.x) / (p1.x - p0.x).max(1e-6)).clamp(0.0, 1.0);
            let u = if p0.shape.abs() < 1e-5 {
                t
            } else {
                let p = 1.0 + 3.03 * p0.shape.abs();
                if p0.shape > 0.0 {
                    t.powf(p)
                } else {
                    1.0 - (1.0 - t).powf(p)
                }
            };
            return p0.y + (p1.y - p0.y) * u;
        }
    }
    pts[last].y
}

// Exact FMOD volume slider mapping extracted from MPGS d65ba128 in gra_subaru_555.bank.
const FMOD_VOL_MAP: [(f32, f32); 9] = [
    (-42.0, -80.0),
    (-39.0, -60.0),
    (-36.0, -50.0),
    (-32.0, -40.0),
    (-27.0, -30.0),
    (-20.0, -20.0),
    (-10.0, -10.0),
    (0.0, 0.0),
    (10.0, 10.0),
];

fn fmod_slider_to_db(slider: f32) -> f32 {
    if slider <= FMOD_VOL_MAP[0].0 {
        return -80.0;
    }
    let last = FMOD_VOL_MAP[FMOD_VOL_MAP.len() - 1];
    if slider >= last.0 {
        return last.1 + (slider - last.0);
    }
    for pair in FMOD_VOL_MAP.windows(2) {
        let ((x0, y0), (x1, y1)) = (pair[0], pair[1]);
        if slider <= x1 {
            return y0 + (y1 - y0) * (slider - x0) / (x1 - x0);
        }
    }
    0.0
}

fn db_to_linear(db: f32) -> f32 {
    if db <= -79.5 {
        0.0
    } else {
        10.0_f32.powf(db / 20.0)
    }
}

#[allow(clippy::too_many_arguments)]
fn sample_multitrack_mix(
    mix: &mut MultitrackMix,
    rpm: f32,
    throttle: f32,
    cone_angle_deg: f32,
    distance_m: f32,
    prev_throttle: f32,
    sample_rate: f32,
    paused: bool,
) -> [f32; 2] {
    let dt = 1.0 / sample_rate;
    let mut out = [0.0_f32; 2];
    for track in &mut mix.tracks {
        let mut db = mix.master_db + track.gain_db;
        if !track.rpm_db.is_empty() {
            db += fmod_slider_to_db(eval_curve(&track.rpm_db, rpm));
        }
        if !track.throttle_db.is_empty() {
            db += fmod_slider_to_db(eval_curve(&track.throttle_db, throttle));
        }
        if !track.cone_db.is_empty() {
            db += fmod_slider_to_db(eval_curve(&track.cone_db, cone_angle_deg));
        }
        if !track.distance_db.is_empty() {
            db += fmod_slider_to_db(eval_curve(&track.distance_db, distance_m));
        }
        let track_gain = db_to_linear(db);
        if track_gain < 1e-4 {
            if !paused {
                for os in &mut track.oneshots {
                    os.cooldown = (os.cooldown - dt).max(0.0);
                    if throttle < os.rearm {
                        os.armed = true;
                    }
                    let len = os.pcm.samples.len() as f32;
                    if os.cursor < len {
                        os.cursor = (os.cursor + os.pcm.rate * dt).min(len);
                    }
                }
            }
            continue;
        }
        let bus_idx = usize::from(track.bus == EmitterBus::Exhaust);
        for clip in &mut track.clips {
            if rpm < clip.start_rpm || rpm > clip.end_rpm {
                continue;
            }
            let fade_in = clip.fade_in.as_ref().map_or(1.0, |c| eval_curve(c, rpm));
            let fade_out = clip.fade_out.as_ref().map_or(1.0, |c| eval_curve(c, rpm));
            let fade = fade_in * fade_out;
            if fade < 1e-4 {
                continue;
            }
            let ratio = if clip.ref_rpm > 0.0 {
                (rpm / clip.ref_rpm).clamp(0.25, 2.60)
            } else {
                1.0
            };
            let step = clip.loop_sample.pcm.rate * ratio / sample_rate;
            out[bus_idx] += clip.loop_sample.sample_cubic(step) * (fade * clip.gain_lin * track_gain);
        }
        if !paused {
            for os in &mut track.oneshots {
                os.cooldown = (os.cooldown - dt).max(0.0);
                if throttle < os.rearm {
                    os.armed = true;
                }
                if os.armed
                    && os.cooldown == 0.0
                    && prev_throttle < os.threshold
                    && throttle >= os.threshold
                {
                    os.cursor = 0.0;
                    os.armed = false;
                    os.cooldown = os.cooldown_s;
                }
                let len = os.pcm.samples.len() as f32;
                if os.cursor < len {
                    out[bus_idx] += os.pcm.at(os.cursor) * os.gain_lin * track_gain;
                    os.cursor = (os.cursor + os.pcm.rate * dt).min(len);
                }
            }
        }
    }
    out
}

fn sample_layer_stack(layers: &mut [RpmLayer], rpm: f32, sample_rate: f32) -> [f32; 2] {
    if layers.is_empty() {
        return [0.0, 0.0];
    }
    let mut active = 0usize;
    let mut cross_t = 0.0_f32;
    let last = layers.len() - 1;
    if rpm <= layers[0].rpm {
        active = 0;
        cross_t = 0.0;
    } else if rpm >= layers[last].rpm {
        active = last;
        cross_t = 0.0;
    } else {
        for i in 0..last {
            let low = layers[i].rpm;
            let high = layers[i + 1].rpm;
            if rpm <= high {
                let span = (high - low).max(1.0);
                active = i;
                cross_t = smoothstep(rpm, low + 0.08 * span, high - 0.08 * span);
                break;
            }
        }
    }
    let (w0, w1) = if active < last && cross_t > 0.0 {
        let angle = cross_t * std::f32::consts::FRAC_PI_2;
        (angle.cos(), angle.sin())
    } else {
        (1.0, 0.0)
    };
    let mut out = [0.0_f32; 2];
    for (i, layer) in layers.iter_mut().enumerate() {
        let [f, r] = layer
            .pair
            .sample_for_rpm(rpm, layer.rpm, sample_rate, 0.35, 2.25);
        let weight = if i == active {
            w0 * layer.gain
        } else if i == active + 1 {
            w1 * layer.gain
        } else {
            0.0
        };
        if weight > 0.0 {
            out[0] += f * weight;
            out[1] += r * weight;
        }
    }
    out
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
    on_layers: Vec<RpmLayer>,
    off_layers: Vec<RpmLayer>,
    interior_mix: Option<MultitrackMix>,
    exterior_mix: Option<MultitrackMix>,
    turbo_spool: Option<TurboSpool>,
    whine: SampleLoop,
    chatter: Pcm,
    backfire: [Pcm; 5],
    detonation: u32,
    detonation_cursor: f32,
    detonation_pitch: f32,
    detonation_env: f32,
    chatter_command: u32,
    chatter_cursor: f32,
    chatter_env: f32,
    front_lp: f32,
    rear_lp: f32,
    rpm: f32,
    speed: f32,
    boost: f32,
    load: f32,
    target_load: f32,
    interior_blend: f32,
    target_interior: f32,
    cone_angle_deg: f32,
    target_cone_angle: f32,
    listener_distance_m: f32,
    target_listener_distance: f32,
    prev_throttle_for_oneshot: f32,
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
        let load_turbo_spool = |spec: &Option<TurboSpoolSpec>| -> Result<Option<TurboSpool>> {
            match spec {
                Some(spec) => Ok(Some(TurboSpool {
                    loop_sample: SampleLoop::load_with_options(
                        entries, &spec.file, 0, prelooped,
                    )?,
                    gain: spec.gain,
                    min_pitch: spec.min_pitch,
                    max_pitch: spec.max_pitch,
                    gain_db: spec.gain_db,
                    volume_db_curve: spec.volume_db_curve.clone(),
                    pitch_octaves_curve: spec.pitch_octaves_curve.clone(),
                })),
                None => Ok(None),
            }
        };
        let (slow, mid, turbo, on_layers, off_layers, interior_mix, exterior_mix, turbo_spool) =
            if config.mode == BankMode::Multitrack {
                let mut loop_cache = BTreeMap::new();
                let mut pcm_cache = BTreeMap::new();
                let interior_mix = config
                    .interior_mix
                    .as_ref()
                    .map(|spec| {
                        MultitrackMix::load(spec, entries, prelooped, &mut loop_cache, &mut pcm_cache)
                    })
                    .transpose()?;
                let exterior_mix = config
                    .exterior_mix
                    .as_ref()
                    .map(|spec| {
                        MultitrackMix::load(spec, entries, prelooped, &mut loop_cache, &mut pcm_cache)
                    })
                    .transpose()?;
                let turbo_spool = load_turbo_spool(&config.turbo_spool)?;
                let dummy_pair = EnginePair {
                    front: idle.clone(),
                    rear: idle.clone(),
                };
                (
                    dummy_pair.clone(),
                    dummy_pair.clone(),
                    dummy_pair,
                    Vec::new(),
                    Vec::new(),
                    interior_mix,
                    exterior_mix,
                    turbo_spool,
                )
            } else if config.mode == BankMode::RpmLayers {
                let load_stack = |specs: &[RpmLayerSpec]| -> Result<Vec<RpmLayer>> {
                    specs
                        .iter()
                        .map(|spec| {
                            Ok(RpmLayer {
                                rpm: spec.rpm,
                                gain: spec.gain,
                                pair: EnginePair::load(
                                    entries,
                                    &spec.front,
                                    &spec.rear,
                                    [0, 0],
                                    prelooped,
                                )?,
                            })
                        })
                        .collect()
                };
                let on_layers = load_stack(&config.on_layers)?;
                let off_layers = load_stack(&config.off_layers)?;
                let turbo_spool = load_turbo_spool(&config.turbo_spool)?;
                let first = on_layers[0].pair.clone();
                (
                    first.clone(),
                    first.clone(),
                    first,
                    on_layers,
                    off_layers,
                    None,
                    None,
                    turbo_spool,
                )
            } else {
                let slow = EnginePair::load(
                    entries,
                    &format!("fs-{sound}.wav"),
                    &format!("rs-{sound}.wav"),
                    [0, 0],
                    prelooped,
                )?;
                let mid = EnginePair::load(
                    entries,
                    &format!("fm-{sound}.wav"),
                    &format!("rm-{sound}.wav"),
                    [0, 0],
                    prelooped,
                )?;
                // The game's 206 and Subaru turbo loop offsets are in bytes of mono PCM16
                // (CMR2.exe tables at 0x11f2a0 and 0x11f2d8).
                let turbo = EnginePair::load(
                    entries,
                    &format!("ft-{sound}.wav"),
                    &format!("rt-{sound}.wav"),
                    if matches!(sound, "206" | "sub") {
                        [0x5a08 / 2, 0x715a / 2]
                    } else {
                        [0; 2]
                    },
                    prelooped,
                )?;
                (slow, mid, turbo, Vec::new(), Vec::new(), None, None, None)
            };
        Ok(Self {
            config,
            engine_idle_rpm: IDLE_RPM,
            engine_redline_rpm: REDLINE_RPM,
            has_idle,
            idle,
            slow,
            mid,
            turbo,
            on_layers,
            off_layers,
            interior_mix,
            exterior_mix,
            turbo_spool,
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
            detonation_pitch: 1.0,
            detonation_env: 0.0,
            chatter_command: 0,
            chatter_cursor: 0.0,
            chatter_env: 0.0,
            front_lp: 0.0,
            rear_lp: 0.0,
            rpm: IDLE_RPM,
            speed: 0.0,
            boost: 0.0,
            load: 0.0,
            target_load: 0.0,
            interior_blend: 0.0,
            target_interior: 0.0,
            cone_angle_deg: 15.0,
            target_cone_angle: 15.0,
            listener_distance_m: 4.0,
            target_listener_distance: 4.0,
            prev_throttle_for_oneshot: 0.0,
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

    fn detonation_tracks(&self) -> [DetonationTrack; 5] {
        let slices = self.backfire.each_ref().map(|pcm| &*pcm.samples);
        analyze_bank(slices, PLAYBACK_HZ)
    }

    fn set_transients(&mut self, commands: EngineTransients) {
        if commands.reset != self.transient_reset {
            self.transient_reset = commands.reset;
            self.detonation = 0;
            self.detonation_cursor = self.backfire[0].samples.len() as f32;
            self.detonation_pitch = 1.0;
            self.detonation_env = 0.0;
            self.chatter_command = 0;
            self.chatter_cursor = self.chatter.samples.len() as f32;
            self.chatter_env = 0.0;
            self.front_lp = 0.0;
            self.rear_lp = 0.0;
            self.limiter = 0;
            self.limiter_cursor = f32::INFINITY;
            self.prev_throttle_for_oneshot = 0.0;
            if let Some(mix) = &mut self.interior_mix {
                mix.reset_oneshots();
            }
            if let Some(mix) = &mut self.exterior_mix {
                mix.reset_oneshots();
            }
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
            let seq = detonation >> 11;
            let hash = seq.wrapping_mul(2_654_435_761) >> 16;
            let unit = (hash & 0xFFFF) as f32 / 65_535.0;
            let idx = ((detonation >> 8) & 7) as usize;
            self.detonation_pitch = if idx == SHIFT_POP {
                1.0
            } else {
                0.78 + 0.50 * unit
            };
        }
        if chatter >> 1 != self.chatter_command >> 1 {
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
        let load_target = if matches!(self.config.mode, BankMode::RpmLayers | BankMode::Multitrack) {
            self.target_load
        } else {
            f32::from(self.under_load)
        };
        self.load += (load_target - self.load) * smoothing;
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

        if self.config.mode == BankMode::Multitrack {
            let interior_smooth = 1.0 - (-25.0 / sample_rate).exp();
            self.interior_blend += (self.target_interior - self.interior_blend) * interior_smooth;
            self.cone_angle_deg += (self.target_cone_angle - self.cone_angle_deg) * smoothing;
            self.listener_distance_m +=
                (self.target_listener_distance - self.listener_distance_m) * smoothing;
            let throttle = self.load.clamp(0.0, 1.0);
            let prev_thr = self.prev_throttle_for_oneshot;
            let (int_w, ext_w) = match (self.interior_mix.is_some(), self.exterior_mix.is_some()) {
                (true, true) => (self.interior_blend, 1.0 - self.interior_blend),
                (true, false) => (1.0, 0.0),
                (false, true) => (0.0, 1.0),
                (false, false) => (0.0, 0.0),
            };
            let mut front = 0.0_f32;
            let mut rear = 0.0_f32;
            if int_w > 1e-4
                && let Some(mix) = &mut self.interior_mix
            {
                let [e, x] = sample_multitrack_mix(
                    mix,
                    self.rpm,
                    throttle,
                    self.cone_angle_deg,
                    self.listener_distance_m,
                    prev_thr,
                    sample_rate,
                    paused,
                );
                front += e * int_w;
                rear += x * int_w;
            }
            if ext_w > 1e-4
                && let Some(mix) = &mut self.exterior_mix
            {
                let [e, x] = sample_multitrack_mix(
                    mix,
                    self.rpm,
                    throttle,
                    self.cone_angle_deg,
                    self.listener_distance_m,
                    prev_thr,
                    sample_rate,
                    paused,
                );
                front += e * ext_w;
                rear += x * ext_w;
            }
            self.prev_throttle_for_oneshot = throttle;
            let rpm_norm = ((self.rpm - self.engine_idle_rpm)
                / (self.engine_redline_rpm - self.engine_idle_rpm).max(1.0))
            .clamp(0.0, 1.0);
            let turbo_sample = self
                .turbo_spool
                .as_mut()
                .map_or(0.0, |turbo| turbo.sample(self.boost, throttle, rpm_norm, sample_rate, true));
            let exhaust_gain = self.config.exhaust_gain.unwrap_or(1.0);
            return CarSound {
                engine: gain
                    * (front * self.firing * (1.0 + 0.25 * self.exhaust_damage * int_w)
                        + turbo_sample
                        + 0.14 * transmission),
                exhaust: gain * exhaust_damage_gain * (rear * exhaust_gain * self.firing + pops),
                ..Default::default()
            };
        }

        if self.config.mode == BankMode::RpmLayers {
            let idle_ref = self.config.idle_rpm.unwrap_or(self.engine_idle_rpm);
            let first_anchor = self.on_layers.first().map_or(2_000.0, |l| l.rpm);
            let idle_t = if self.has_idle {
                1.0 - smoothstep(self.rpm, idle_ref + 120.0, (first_anchor * 0.90).max(idle_ref + 350.0))
            } else {
                0.0
            };
            let running = if self.has_idle {
                (1.0 - 0.85 * idle_t).sqrt()
            } else {
                1.0
            };
            let [on_front, on_rear] = sample_layer_stack(&mut self.on_layers, self.rpm, sample_rate);
            let load_exp = self.config.load_exponent.unwrap_or(0.75);
            let u = self.load.clamp(0.0, 1.0).powf(load_exp);
            let (mut front, mut rear) = if !self.off_layers.is_empty() {
                let [off_front, off_rear] =
                    sample_layer_stack(&mut self.off_layers, self.rpm, sample_rate);
                let angle = u * std::f32::consts::FRAC_PI_2;
                let (off_w, on_w) = (angle.cos(), angle.sin());
                let env = 0.62 + 0.48 * u;
                (
                    (off_front * off_w + on_front * on_w) * env * running,
                    (off_rear * off_w + on_rear * on_w) * env * running,
                )
            } else {
                let front_load = 0.48 + 0.62 * u;
                let rear_load = 0.54 + 0.56 * u;
                (on_front * front_load * running, on_rear * rear_load * running)
            };

            let rpm_norm = ((self.rpm - self.engine_idle_rpm)
                / (self.engine_redline_rpm - self.engine_idle_rpm).max(1.0))
            .clamp(0.0, 1.0);
            let overdrive = self.config.overdrive.unwrap_or(0.35);
            if overdrive > 0.0 && self.load > 0.40 {
                let blend = ((self.load - 0.40) / 0.60).clamp(0.0, 1.0);
                let drive = 1.0 + overdrive * (0.35 + 0.65 * rpm_norm) * blend;
                let norm = drive.tanh().max(1e-5);
                let front_sat = (front * drive).tanh() / norm;
                let rear_sat = (rear * drive).tanh() / norm;
                front += (front_sat - front) * blend;
                rear += (rear_sat - rear) * blend;
            }
            let front_gain = self.config.front_gain.unwrap_or(1.0);
            let rear_gain = self.config.rear_gain.unwrap_or(1.0);
            front *= front_gain;
            rear *= rear_gain;

            let idle_sample = if self.has_idle {
                let idle_gain = 0.85 * idle_t.sqrt() * (1.0 - 0.50 * u);
                let step =
                    (self.idle.pcm.rate / sample_rate) * (self.rpm / idle_ref).clamp(0.70, 1.50);
                self.idle.sample(step) * idle_gain
            } else {
                0.0
            };

            let turbo_sample = self
                .turbo_spool
                .as_mut()
                .map_or(0.0, |turbo| turbo.sample(self.boost, self.load, rpm_norm, sample_rate, false));

            return CarSound {
                engine: gain
                    * (0.86 * front * self.firing
                        + 0.25 * idle_sample
                        + turbo_sample
                        + 0.14 * transmission),
                exhaust: gain
                    * exhaust_damage_gain
                    * (0.94 * rear * self.firing
                        + 0.72 * idle_sample
                        + 0.15 * turbo_sample
                        + pops),
                ..Default::default()
            };
        }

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
            let rpm_norm = ((self.rpm - self.engine_idle_rpm)
                / (self.engine_redline_rpm - self.engine_idle_rpm).max(1.0))
            .clamp(0.0, 1.0);
            let front_load = 0.44 + 0.72 * self.load;
            let rear_load = 0.54 + 0.64 * self.load;
            let mut front =
                (slow_front * slow_gain + mid_front * mid_gain + top_front * top_gain) * front_load;
            let mut rear =
                (slow_rear * slow_gain + mid_rear * mid_gain + top_rear * top_gain) * rear_load;
            // Dynamic throttle-opening low-pass: warm & mellow at light cruise,
            // wide-open rally roar under full throttle.
            let fc = 1_650.0 + 14_000.0 * self.load.powf(0.75) + 2_500.0 * rpm_norm;
            let alpha = (std::f32::consts::TAU * fc / sample_rate).clamp(0.0, 1.0);
            self.front_lp += (front - self.front_lp) * alpha;
            self.rear_lp += (rear - self.rear_lp) * alpha;
            front = self.front_lp;
            rear = self.rear_lp;
            // Load + RPM dependent rally exhaust/intake overdrive.
            if self.load > 0.15 {
                let drive = 1.0 + 1.45 * self.load * (0.35 + 0.65 * rpm_norm);
                let norm = drive.tanh().max(1e-5);
                let blend = ((self.load - 0.15) / 0.85).clamp(0.0, 1.0);
                let front_sat = (front * drive).tanh() / norm;
                let rear_sat = (rear * drive).tanh() / norm;
                front += (front_sat - front) * blend;
                rear += (rear_sat - rear) * blend;
            }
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
        if index == SHIFT_POP || (self.detonation as u8) > 0 {
            self.detonation_env = 1.0;
        } else {
            self.detonation_env = (self.detonation_env - 1.0 / (0.018 * sample_rate)).max(0.0);
        }
        let pitch = if index == SHIFT_POP {
            1.0
        } else {
            self.detonation_pitch
        };
        let pop = if self.detonation_env > 0.0 {
            let s = pcm.at(self.detonation_cursor) * gain * self.detonation_env;
            self.detonation_cursor =
                (self.detonation_cursor + step * pitch).min(pcm.samples.len() as f32);
            s
        } else {
            0.0
        };
        if self.chatter_command & 1 != 0 {
            self.chatter_env = 1.0;
        } else {
            self.chatter_env = (self.chatter_env - 1.0 / (0.022 * sample_rate)).max(0.0);
        }
        let chatter = if self.chatter_env > 0.0 {
            let s = self.chatter.at(self.chatter_cursor) * self.chatter_env;
            self.chatter_cursor = (self.chatter_cursor + step).min(self.chatter.samples.len() as f32);
            s
        } else {
            0.0
        };
        pop + 0.50 * chatter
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
        for car in ["206", "mini", "stratos", "subaru"] {
            let mut mixer = AudioSource::Installed(car).load(&game)?;
            if matches!(car, "206" | "subaru") {
                assert!(
                    mixer.turbo.front.restart >= (0x5a08 / 2) as f32,
                    "{car} ft loop restart = {}",
                    mixer.turbo.front.restart
                );
                assert!(
                    mixer.turbo.rear.restart >= (0x715a / 2) as f32,
                    "{car} rt loop restart = {}",
                    mixer.turbo.rear.restart
                );
            }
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
    fn impreza_sound_bank_blends_on_off_layers_and_turbo_to_redline() -> Result<()> {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("cars/impreza/sound");
        let mut mixer = AudioSource::Folder(&dir).load(Path::new("nonexistent-game-dir"))?;
        mixer.engine_idle_rpm = 1_100.0;
        mixer.engine_redline_rpm = 7_500.0;
        mixer.fade_in = 1.0;

        assert_eq!(mixer.config.mode, BankMode::Multitrack);
        assert!(mixer.interior_mix.is_some());
        assert!(mixer.exterior_mix.is_some());
        assert!(mixer.turbo_spool.is_some());

        // Check continuity across 0%, 15%, 45%, 100% throttle from idle to redline
        // across Interior, Exterior Chase (15 deg), and Exterior Hood (165 deg).
        for (label, interior, cone, dist) in [
            ("interior", 1.0_f32, 0.0_f32, 0.0_f32),
            ("ext_chase", 0.0, 15.0, 4.5),
            ("ext_hood", 0.0, 165.0, 1.4),
        ] {
            mixer.target_interior = interior;
            mixer.interior_blend = interior;
            mixer.target_cone_angle = cone;
            mixer.cone_angle_deg = cone;
            mixer.target_listener_distance = dist;
            mixer.listener_distance_m = dist;
            for load in [0.0_f32, 0.15, 0.45, 1.0] {
                mixer.target_load = load;
                mixer.load = load;
                mixer.prev_throttle_for_oneshot = load;
                mixer.under_load = load >= 0.05;
                for rpm in [1_100.0_f32, 1_800.0, 2_500.0, 3_500.0, 4_800.0, 6_200.0, 7_500.0] {
                    mixer.rpm = rpm;
                    let boost = if load > 0.05 {
                        (load.sqrt() * ((rpm - 1_000.0) / 2_350.0).clamp(0.0, 1.0)).clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    mixer.boost = boost;
                    let mut sum_sq = 0.0_f64;
                    let frames = 2_048;
                    for _ in 0..frames {
                        let s = mixer.sample(rpm, 90.0, boost, 48_000.0, 1.0, false);
                        assert!(s.engine.is_finite() && s.exhaust.is_finite());
                        assert!(limit_peak(s.engine).abs() <= 1.0);
                        assert!(limit_peak(s.exhaust).abs() <= 1.0);
                        let mono = s.engine + s.exhaust;
                        sum_sq += f64::from(mono * mono);
                    }
                    let rms = (sum_sq / frames as f64).sqrt() as f32;
                    assert!(
                        (0.04..=0.55).contains(&rms),
                        "RMS hors plage ({label} load={load} rpm={rpm}) : {rms}"
                    );
                }
            }
        }

        // Verify throttle stab oneshots trigger and rearm/reset cleanly.
        mixer.target_interior = 1.0;
        mixer.interior_blend = 1.0;
        mixer.rpm = 2_200.0;
        mixer.target_load = 0.0;
        mixer.load = 0.0;
        mixer.prev_throttle_for_oneshot = 0.0;
        mixer.set_transients(EngineTransients {
            reset: 1,
            ..Default::default()
        });
        mixer.target_load = 0.85;
        mixer.load = 0.85;
        let _ = mixer.sample(2_200.0, 40.0, 0.3, 48_000.0, 1.0, false);
        let triggered = mixer
            .interior_mix
            .as_ref()
            .unwrap()
            .tracks
            .iter()
            .flat_map(|t| &t.oneshots)
            .any(|os| !os.armed && os.cursor < os.pcm.samples.len() as f32);
        assert!(triggered, "au moins un oneshot acc doit se déclencher sur un coup de gaz");
        mixer.set_transients(EngineTransients {
            reset: 2,
            ..Default::default()
        });
        let all_rearmed = mixer
            .interior_mix
            .as_ref()
            .unwrap()
            .tracks
            .iter()
            .flat_map(|t| &t.oneshots)
            .all(|os| os.armed && os.cooldown == 0.0);
        assert!(all_rearmed, "reset doit réarmer tous les oneshots");

        // Verify shift_pop and chatter work.
        let pop_peak = mixer.backfire[SHIFT_POP]
            .samples
            .iter()
            .fold(0.0_f32, |acc, &v| acc.max(v.abs()));
        assert!(pop_peak > 0.10, "shift_pop trop faible : {pop_peak}");

        // Optional: render 3 stereo 48 kHz audit sweeps when CMR2_AUDIT_SWEEP_DIR is set.
        if let Ok(out_dir) = std::env::var("CMR2_AUDIT_SWEEP_DIR") {
            let out_dir = Path::new(&out_dir);
            fs::create_dir_all(out_dir)?;
            let sr = 48_000_u32;
            let sr_f = sr as f32;
            let smoothing = 1.0 - (-65.0 / sr_f).exp();
            let boost_lag = 1.0 - (-1.0 / (0.18 * sr_f)).exp();
            let boost_decay = 1.0 - (-1.0 / (0.25 * sr_f)).exp();
            for (filename, interior, cone, dist, exhaust_delay_samples) in [
                ("audit_interior.wav", 1.0_f32, 0.0_f32, 0.0_f32, 0usize),
                ("audit_exterior_chase.wav", 0.0, 15.0, 4.5, 72usize), // ~1.5 ms Steam Audio offset
                ("audit_exterior_hood.wav", 0.0, 165.0, 1.4, 144usize), // ~3.0 ms engine-to-exhaust offset
            ] {
                let mut m = AudioSource::Folder(&dir).load(Path::new("nonexistent-game-dir"))?;
                m.engine_idle_rpm = 1_100.0;
                m.engine_redline_rpm = 7_500.0;
                m.rpm = 1_100.0;
                m.fade_in = 1.0;
                m.target_interior = interior;
                m.interior_blend = interior;
                m.target_cone_angle = cone;
                m.cone_angle_deg = cone;
                m.target_listener_distance = dist;
                m.listener_distance_m = dist;

                let mut exhaust = Exhaust::from_tracks(m.detonation_tracks());
                let mut stereo_i16 = Vec::<i16>::new();
                let mut delay_buf = vec![0.0_f32; exhaust_delay_samples.max(1)];
                let mut delay_pos = 0usize;
                let mut boost_state = 0.0_f32;

                let mut push_frame = |rpm: f32, speed: f32, throttle: f32, limiter_cut: bool, gear: i8, shifting: bool| {
                    let boost_tgt = if throttle > 0.02 {
                        (throttle.sqrt() * ((rpm - 1_000.0) / 2_350.0).clamp(0.0, 1.0)).clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    boost_state += (boost_tgt - boost_state)
                        * if boost_tgt > boost_state { boost_lag } else { boost_decay };
                    m.under_load = throttle >= 0.05 || limiter_cut;
                    m.target_load = if limiter_cut { 1.0 } else { throttle };
                    if stereo_i16.len() % 800 == 0 {
                        let rpm_scaled = rpm * REDLINE_RPM / 7_500.0;
                        let _ = exhaust.step(
                            rpm_scaled,
                            gear,
                            !limiter_cut && throttle >= 0.05,
                            shifting,
                            true,
                        );
                        let es = exhaust.sound();
                        let lim_cmd = u32::from(limiter_cut) | if limiter_cut { 2 } else { 0 };
                        m.set_limiter(lim_cmd);
                        m.set_exhaust(es.detonation, es.chatter);
                    }
                    let s = m.sample(rpm, speed, boost_state, sr_f, smoothing, false);
                    let ex = if exhaust_delay_samples > 0 {
                        let out = delay_buf[delay_pos];
                        delay_buf[delay_pos] = s.exhaust;
                        delay_pos = (delay_pos + 1) % exhaust_delay_samples;
                        out
                    } else {
                        s.exhaust
                    };
                    let l = limit_peak(0.707 * s.engine + 0.707 * ex);
                    let r = limit_peak(0.707 * s.engine + 0.707 * ex);
                    stereo_i16.push((l * 32_767.0).round().clamp(-32_768.0, 32_767.0) as i16);
                    stereo_i16.push((r * 32_767.0).round().clamp(-32_768.0, 32_767.0) as i16);
                };

                // 1) Idle 1.0s
                for _ in 0..(sr as usize) {
                    push_frame(1_100.0, 0.0, 0.0, false, 0, false);
                }
                // 2) Light throttle 15% sweep 1100 -> 5000 (2.8s)
                let n2 = (2.8 * sr_f) as usize;
                for i in 0..n2 {
                    let t = i as f32 / n2 as f32;
                    push_frame(1_100.0 + 3_900.0 * t, 20.0 + 65.0 * t, 0.15, false, 2, false);
                }
                // 3) Mid throttle 45% sweep 2000 -> 6000 (2.8s)
                let n3m = (2.8 * sr_f) as usize;
                for i in 0..n3m {
                    let t = i as f32 / n3m as f32;
                    push_frame(2_000.0 + 4_000.0 * t, 45.0 + 75.0 * t, 0.45, false, 3, false);
                }
                // 4) Full throttle WOT 1100 -> 7500 (4.2s)
                let n3 = (4.2 * sr_f) as usize;
                for i in 0..n3 {
                    let t = i as f32 / n3 as f32;
                    push_frame(1_100.0 + 6_400.0 * t, 20.0 + 130.0 * t, 1.0, false, 3, false);
                }
                // 5) Brief limiter 0.5s
                let n4 = (0.5 * sr_f) as usize;
                for i in 0..n4 {
                    let cut = (i / 2_400) % 2 == 0;
                    push_frame(7_500.0, 150.0, 1.0, cut, 3, false);
                }
                // 6) Fast upshift 3->4 (0.12s) then pull 5200 -> 7500 (1.8s)
                let n5a = (0.12 * sr_f) as usize;
                for _ in 0..n5a {
                    push_frame(6_200.0, 152.0, 0.0, false, 4, true);
                }
                let n5b = (1.8 * sr_f) as usize;
                for i in 0..n5b {
                    let t = i as f32 / n5b as f32;
                    push_frame(5_200.0 + 2_300.0 * t, 152.0 + 30.0 * t, 1.0, false, 4, false);
                }
                // 7) Hard lift-off 7500 -> 2200 (3.2s) with dump valve + anti-lag
                let n6 = (3.2 * sr_f) as usize;
                for i in 0..n6 {
                    let t = i as f32 / n6 as f32;
                    push_frame(7_500.0 - 5_300.0 * t, 180.0 - 110.0 * t, 0.0, false, 4, false);
                }
                // 8) Sudden throttle stab reopen WOT 2200 -> 6400 (2.0s)
                let n7 = (2.0 * sr_f) as usize;
                for i in 0..n7 {
                    let t = i as f32 / n7 as f32;
                    push_frame(2_200.0 + 4_200.0 * t, 70.0 + 70.0 * t, 1.0, false, 4, false);
                }

                let data_bytes = (stereo_i16.len() * 2) as u32;
                let mut wav = Vec::with_capacity((44 + data_bytes) as usize);
                wav.extend_from_slice(b"RIFF");
                wav.extend_from_slice(&(36 + data_bytes).to_le_bytes());
                wav.extend_from_slice(b"WAVE");
                wav.extend_from_slice(b"fmt ");
                wav.extend_from_slice(&16_u32.to_le_bytes());
                wav.extend_from_slice(&1_u16.to_le_bytes());
                wav.extend_from_slice(&2_u16.to_le_bytes());
                wav.extend_from_slice(&sr.to_le_bytes());
                wav.extend_from_slice(&(sr * 4).to_le_bytes());
                wav.extend_from_slice(&4_u16.to_le_bytes());
                wav.extend_from_slice(&16_u16.to_le_bytes());
                wav.extend_from_slice(b"data");
                wav.extend_from_slice(&data_bytes.to_le_bytes());
                for s in stereo_i16 {
                    wav.extend_from_slice(&s.to_le_bytes());
                }
                fs::write(out_dir.join(filename), wav)?;
            }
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
            load: AtomicU32::new(1.0_f32.to_bits()),
            interior: AtomicU32::new(0),
            cone_angle_deg: AtomicU32::new(15.0_f32.to_bits()),
            listener_distance_m: AtomicU32::new(4.0_f32.to_bits()),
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
            geometry: acoustics::Geometry::new(
                &crate::drive::Terrain::from_geometry(Vec::new(), std::iter::empty()),
                &crate::drive::Obstacles::default(),
            ),
            binaural: false,
            acoustics: None,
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

    #[test]
    fn tire_surface_levels_classifies_all_17_surface_kinds() {
        let cases = [
            (SurfaceKind::Asphalt, 5, false),
            (SurfaceKind::Road, 0, false),
            (SurfaceKind::Gravel, 1, true),
            (SurfaceKind::Soil, 1, true),
            (SurfaceKind::SoilGrassEdge, 1, true),
            (SurfaceKind::Grass, 1, true),
            (SurfaceKind::Rock, 5, true),
            (SurfaceKind::PackedSnow, 3, true),
            (SurfaceKind::GrainySnow, 2, true),
            (SurfaceKind::Ice, 2, true),
            (SurfaceKind::SnowBank, 4, true),
            (SurfaceKind::SnowField, 4, true),
            (SurfaceKind::SnowScrub, 4, true),
            (SurfaceKind::Mud, 1, true),
            (SurfaceKind::ShallowWater, 1, true),
            (SurfaceKind::DeepWater, 1, true),
            (SurfaceKind::Default, 1, true),
        ];
        assert_eq!(cases.len(), 17);
        for (kind, expected_layer, has_rolling) in cases {
            let rolling_only = tire_surface_levels(kind, 0.0, 20.0, 20.0);
            if has_rolling {
                assert!(
                    rolling_only[expected_layer] > 0.0,
                    "{kind:?} should emit rolling noise on layer {expected_layer}"
                );
            } else {
                assert_eq!(
                    rolling_only[expected_layer], 0.0,
                    "{kind:?} should stay silent without slip"
                );
            }
            for (layer, &level) in rolling_only.iter().enumerate() {
                if layer != expected_layer {
                    assert_eq!(level, 0.0, "{kind:?} leaked onto layer {layer}");
                }
            }
            let with_slip = tire_surface_levels(kind, 12.0, 20.0, 20.0);
            assert!(
                with_slip[expected_layer] > rolling_only[expected_layer],
                "{kind:?} should increase on slip"
            );
        }
    }
}
