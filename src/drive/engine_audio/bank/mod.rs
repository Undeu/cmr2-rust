pub(super) mod config;
mod multitrack;
mod overrun_bed;
#[cfg(test)]
pub(super) mod tests;

use std::{collections::BTreeMap, fs, path::Path, sync::Arc};

use crate::{Result, archive, decode};

use super::{
    BASE_FREQUENCY, EngineTransients,
    calibration::{
        DEFAULT_NOMINAL_RMS, ENGINE_FRONT_SPL_DB, EXHAUST_DAMAGE_MAX_BOOST_DB, EXHAUST_REAR_SPL_DB,
        FOCUS_WRC_OVERRUN_PEAK_SPL_DB, FOCUS_WRC_SHIFT_POP_MAX_SPL_DB,
        FOCUS_WRC_SHIFT_POP_MIN_SPL_DB,
        LANCER_EVO_OVERRUN_PEAK_SPL_DB, LANCER_EVO_SHIFT_POP_MAX_SPL_DB,
        LANCER_EVO_SHIFT_POP_MIN_SPL_DB, LIMITER_CRACK_PEAK_SPL_DB,
        PEUGEOT_206_OVERRUN_PEAK_SPL_DB,
        PEUGEOT_206_SHIFT_POP_MAX_SPL_DB, PEUGEOT_206_SHIFT_POP_MIN_SPL_DB,
        SIERRA_COSWORTH_OVERRUN_PEAK_SPL_DB, SIERRA_COSWORTH_SHIFT_POP_MAX_SPL_DB,
        SIERRA_COSWORTH_SHIFT_POP_MIN_SPL_DB,
        SUBARU_IMPREZA_OVERRUN_PEAK_SPL_DB, SUBARU_IMPREZA_SHIFT_POP_MAX_SPL_DB,
        SUBARU_IMPREZA_SHIFT_POP_MIN_SPL_DB, TRANSMISSION_WHINE_SPL_DB, TURBO_CHATTER_SPL_DB,
        TURBO_SPOOL_SPL_DB, db_to_linear, nominal_spl_scale, spl_to_linear,
    },
    ramp, smoothstep,
    spatial::CarSound,
    wav::{Pcm, SampleLoop},
};
use crate::drive::{
    engine::{IDLE_RPM, REDLINE_RPM},
    exhaust::{
        BackfireProfile, DetonationTrack, OVERRUN_GRAIN_COUNT, OverrunStyle, PLAYBACK_HZ,
        SHIFT_POP, analyze_bank, decode_overrun_grain,
    },
};

const OVERRUN_VOICES: usize = 4;

#[derive(Clone, Copy, Default)]
struct OverrunVoice {
    active: bool,
    grain: usize,
    cursor: f32,
    pitch: f32,
    gain: f32,
    lp_state: f32,
    lp_cutoff_hz: f32,
    env: f32,
    releasing: bool,
}
use config::{BankConfig, BankMode, RpmLayerSpec};
use multitrack::{CONTROL_BLOCK, MultitrackMix, RpmLayer, TurboSpool, sample_layer_stack};
use overrun_bed::{ContinuousBedBank, ContinuousBedState};

#[derive(Clone, Copy)]
pub(in crate::drive) enum AudioSource<'a> {
    Installed(&'a str),
    Folder(&'a Path),
}

impl AudioSource<'_> {
    pub(super) fn load(self, game: &Path) -> Result<EngineMixer> {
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

#[derive(Clone)]
pub(super) struct EnginePair {
    pub(super) front: SampleLoop,
    pub(super) rear: SampleLoop,
}

impl EnginePair {
    fn load(
        entries: &BTreeMap<&str, &[u8]>,
        front: &str,
        rear: &str,
        loop_starts: [usize; 2],
        prelooped: bool,
    ) -> Result<Self> {
        let mut front = SampleLoop::load_with_options(entries, front, loop_starts[0], prelooped)?;
        let mut rear = SampleLoop::load_with_options(entries, rear, loop_starts[1], prelooped)?;
        front.pcm.normalize_rms(DEFAULT_NOMINAL_RMS, 18.0);
        rear.pcm.normalize_rms(DEFAULT_NOMINAL_RMS, 18.0);
        Ok(Self { front, rear })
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

pub(super) struct EngineMixer {
    pub(super) config: BankConfig,
    pub(super) engine_idle_rpm: f32,
    pub(super) engine_redline_rpm: f32,
    has_idle: bool,
    idle: SampleLoop,
    slow: EnginePair,
    mid: EnginePair,
    turbo: EnginePair,
    on_layers: Vec<RpmLayer>,
    off_layers: Vec<RpmLayer>,
    interior_mix: Option<MultitrackMix>,
    exterior_mix: Option<MultitrackMix>,
    multitrack_norm: [f32; 2],
    turbo_spool: Option<TurboSpool>,
    whine: SampleLoop,
    chatter: Pcm,
    backfire: [Pcm; 5],
    overrun_grains: [Pcm; OVERRUN_GRAIN_COUNT],
    overrun_voices: [OverrunVoice; OVERRUN_VOICES],
    overrun_bed: ContinuousBedBank,
    overrun_bed_state: ContinuousBedState,
    pub(super) backfire_profile: BackfireProfile,
    detonation: u32,
    detonation_cursor: f32,
    detonation_pitch: f32,
    detonation_env: f32,
    shift_pop_gain: f32,
    chatter_command: u32,
    chatter_cursor: f32,
    chatter_env: f32,
    front_lp: f32,
    rear_lp: f32,
    pub(super) rpm: f32,
    speed: f32,
    boost: f32,
    load: f32,
    pub(super) target_load: f32,
    interior_blend: f32,
    pub(super) target_interior: f32,
    cone_angle_deg: f32,
    pub(super) target_cone_angle: f32,
    listener_distance_m: f32,
    pub(super) target_listener_distance: f32,
    prev_throttle_for_oneshot: f32,
    pub(super) under_load: bool,
    pub(super) fade_in: f32,
    limiter: u32,
    limiter_cursor: f32,
    transient_reset: u32,
    firing: f32,
    exhaust_damage: f32,
    pub(super) target_exhaust_damage: f32,
    control_remaining: usize,
}

impl EngineMixer {
    pub(super) fn load(
        entries: &BTreeMap<&str, &[u8]>,
        sound: &str,
        config: BankConfig,
    ) -> Result<Self> {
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
        let mut idle = SampleLoop::load_with_options(entries, "detidle.wav", 0, prelooped)?;
        let has_idle = idle.pcm.samples.iter().any(|sample| sample.abs() > 0.005);
        if has_idle {
            idle.pcm.normalize_rms(DEFAULT_NOMINAL_RMS, 18.0);
        }
        let load_turbo_spool =
            |spec: &Option<config::TurboSpoolSpec>| -> Result<Option<TurboSpool>> {
                match spec {
                    Some(spec) => Ok(Some(TurboSpool::from_spec(spec, entries, prelooped)?)),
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
                        MultitrackMix::load(
                            spec,
                            entries,
                            prelooped,
                            &mut loop_cache,
                            &mut pcm_cache,
                        )
                    })
                    .transpose()?;
                let exterior_mix = config
                    .exterior_mix
                    .as_ref()
                    .map(|spec| {
                        MultitrackMix::load(
                            spec,
                            entries,
                            prelooped,
                            &mut loop_cache,
                            &mut pcm_cache,
                        )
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
                // The game's 206, Subaru, Lancer, Cosworth, Metro and Focus turbo loop offsets are in bytes of mono PCM16
                // (CMR2.exe tables at 0x11f2a0 and 0x11f2d8; Lancer at 0x11f2a4 / 0x11f2dc;
                // Cosworth at 0x11f2bc / 0x11f2f4; Metro index 9 at 0x21c0 / 0xb42 — unused for the NA 6R4;
                // Focus at 0x11f2a0 / 0x11f2d8 (active for the turbo Focus WRC; unused for NA Escort/Puma).
                let turbo = EnginePair::load(
                    entries,
                    &format!("ft-{sound}.wav"),
                    &format!("rt-{sound}.wav"),
                    match sound {
                        "206" | "sub" => [0x5a08 / 2, 0x715a / 2],
                        "lancer" => [0x42d6 / 2, 0x4ec0 / 2],
                        "cos" => [0x880 / 2, 0x5126 / 2],
                        "met" => [0x21c0 / 2, 0xb42 / 2],
                        "focus" => [0x32a8 / 2, 0x486a / 2],
                        _ => [0; 2],
                    },
                    prelooped,
                )?;
                (slow, mid, turbo, Vec::new(), Vec::new(), None, None, None)
            };
        let mut whine = SampleLoop::load(entries, "whine.wav", 0)?;
        whine.pcm.normalize_rms(DEFAULT_NOMINAL_RMS, 18.0);
        let mut chatter = Pcm::load(entries, "chatter.wav")?;
        chatter.normalize_active_rms(DEFAULT_NOMINAL_RMS, 24.0);
        let mut backfire = [
            Pcm::load(entries, "det1.wav")?,
            det2,
            Pcm::load(entries, "det3.wav")?,
            Pcm::load(entries, "det4.wav")?,
            Pcm {
                samples: Arc::from(shift_pop),
                rate: PLAYBACK_HZ,
            },
        ];
        let overrun_bed = ContinuousBedBank::build(&backfire);
        for pcm in &mut backfire {
            pcm.normalize_peak(1.0, 24.0);
        }
        let overrun_grains = extract_overrun_grains(&backfire);
        let mut backfire_profile = if sound == "206" {
            BackfireProfile {
                shift_min_spl_db: PEUGEOT_206_SHIFT_POP_MIN_SPL_DB,
                shift_max_spl_db: PEUGEOT_206_SHIFT_POP_MAX_SPL_DB,
                overrun_peak_spl_db: PEUGEOT_206_OVERRUN_PEAK_SPL_DB,
                shift_pitch_jitter: true,
                overrun_style: OverrunStyle::LegacyLoop,
                overrun_flame_scale: 1.0,
            }
        } else if sound == "sub" || config.installed_whine.as_deref() == Some("subaru") {
            BackfireProfile {
                shift_min_spl_db: SUBARU_IMPREZA_SHIFT_POP_MIN_SPL_DB,
                shift_max_spl_db: SUBARU_IMPREZA_SHIFT_POP_MAX_SPL_DB,
                overrun_peak_spl_db: SUBARU_IMPREZA_OVERRUN_PEAK_SPL_DB,
                shift_pitch_jitter: true,
                overrun_style: OverrunStyle::OrganicSubtleBursts,
                overrun_flame_scale: 0.28,
            }
        } else if sound == "lancer" {
            BackfireProfile {
                shift_min_spl_db: LANCER_EVO_SHIFT_POP_MIN_SPL_DB,
                shift_max_spl_db: LANCER_EVO_SHIFT_POP_MAX_SPL_DB,
                overrun_peak_spl_db: LANCER_EVO_OVERRUN_PEAK_SPL_DB,
                shift_pitch_jitter: true,
                overrun_style: OverrunStyle::ContinuousBed,
                overrun_flame_scale: 1.0,
            }
        } else if sound == "cos" {
            BackfireProfile {
                shift_min_spl_db: SIERRA_COSWORTH_SHIFT_POP_MIN_SPL_DB,
                shift_max_spl_db: SIERRA_COSWORTH_SHIFT_POP_MAX_SPL_DB,
                overrun_peak_spl_db: SIERRA_COSWORTH_OVERRUN_PEAK_SPL_DB,
                shift_pitch_jitter: true,
                overrun_style: OverrunStyle::OrganicSubtleBursts,
                overrun_flame_scale: 0.65,
            }
        } else if sound == "focus" {
            BackfireProfile {
                shift_min_spl_db: FOCUS_WRC_SHIFT_POP_MIN_SPL_DB,
                shift_max_spl_db: FOCUS_WRC_SHIFT_POP_MAX_SPL_DB,
                overrun_peak_spl_db: FOCUS_WRC_OVERRUN_PEAK_SPL_DB,
                shift_pitch_jitter: true,
                overrun_style: OverrunStyle::ContinuousBed,
                overrun_flame_scale: 0.90,
            }
        } else {
            BackfireProfile::default()
        };
        if let Some(bf) = config.backfire {
            if let Some(style) = bf.overrun_style {
                backfire_profile.overrun_style = style;
            }
            if let Some(v) = bf.overrun_peak_spl_db {
                backfire_profile.overrun_peak_spl_db = v;
            }
            if let Some(v) = bf.shift_min_spl_db {
                backfire_profile.shift_min_spl_db = v;
            }
            if let Some(v) = bf.shift_max_spl_db {
                backfire_profile.shift_max_spl_db = v;
            }
            if backfire_profile.shift_min_spl_db > backfire_profile.shift_max_spl_db {
                backfire_profile.shift_min_spl_db = backfire_profile.shift_max_spl_db;
            }
            if let Some(v) = bf.shift_pitch_jitter {
                backfire_profile.shift_pitch_jitter = v;
            }
            if let Some(v) = bf.overrun_flame_scale {
                backfire_profile.overrun_flame_scale = v;
            }
        }
        let multitrack_norm = if config.mode == BankMode::Multitrack {
            let ref_mix = exterior_mix.as_ref().or(interior_mix.as_ref());
            if let Some(mix) = ref_mix {
                let ref_rms = mix.measure_reference_rms(5_000.0);
                let max_gain = db_to_linear(24.0);
                [
                    if ref_rms[0] > 1e-4 {
                        (DEFAULT_NOMINAL_RMS / ref_rms[0]).clamp(0.0, max_gain)
                    } else {
                        1.0
                    },
                    if ref_rms[1] > 1e-4 {
                        (DEFAULT_NOMINAL_RMS / ref_rms[1]).clamp(0.0, max_gain)
                    } else {
                        1.0
                    },
                ]
            } else {
                [1.0, 1.0]
            }
        } else {
            [1.0, 1.0]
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
            multitrack_norm,
            turbo_spool,
            whine,
            chatter,
            backfire,
            overrun_grains,
            overrun_voices: [OverrunVoice::default(); OVERRUN_VOICES],
            overrun_bed,
            overrun_bed_state: ContinuousBedState::default(),
            backfire_profile,
            detonation: 0,
            detonation_cursor: 0.0,
            detonation_pitch: 1.0,
            detonation_env: 0.0,
            shift_pop_gain: 1.0,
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
            firing: 1.0,
            exhaust_damage: 0.0,
            target_exhaust_damage: 0.0,
            control_remaining: 0,
        })
    }

    pub(super) fn detonation_tracks(&self) -> [DetonationTrack; 5] {
        let slices = self.backfire.each_ref().map(|pcm| &*pcm.samples);
        analyze_bank(slices, PLAYBACK_HZ)
    }

    pub(super) fn backfire_profile(&self) -> BackfireProfile {
        self.backfire_profile
    }

    pub(super) fn set_transients(&mut self, commands: EngineTransients) {
        if commands.reset != self.transient_reset {
            self.transient_reset = commands.reset;
            self.detonation = 0;
            self.detonation_cursor = self.backfire[0].samples.len() as f32;
            self.detonation_pitch = 1.0;
            self.detonation_env = 0.0;
            self.overrun_voices = [OverrunVoice::default(); OVERRUN_VOICES];
            self.overrun_bed_state.reset();
            self.shift_pop_gain = 0.0;
            self.chatter_command = 0;
            self.chatter_cursor = self.chatter.samples.len() as f32;
            self.chatter_env = 0.0;
            self.front_lp = 0.0;
            self.rear_lp = 0.0;
            self.limiter = 0;
            self.limiter_cursor = f32::INFINITY;
            self.prev_throttle_for_oneshot = 0.0;
            self.control_remaining = 0;
            if let Some(mix) = &mut self.interior_mix {
                mix.reset_oneshots();
            }
            if let Some(mix) = &mut self.exterior_mix {
                mix.reset_oneshots();
            }
            if let Some(turbo) = &mut self.turbo_spool {
                turbo.reset_control();
            }
        }
        self.set_limiter(commands.limiter);
        self.set_exhaust(commands.exhaust.detonation, commands.exhaust.chatter);
    }

    pub(super) fn set_limiter(&mut self, command: u32) {
        if command >> 1 != self.limiter >> 1 {
            self.limiter_cursor = if command >> 1 == 0 {
                f32::INFINITY
            } else {
                0.0
            };
        }
        self.limiter = command;
    }

    pub(super) fn set_exhaust(&mut self, detonation: u32, chatter: u32) {
        match self.backfire_profile.overrun_style {
            OverrunStyle::OrganicSubtleBursts => {
                let seq = detonation >> 11;
                let idx = ((detonation >> 8) & 7) as usize;
                let gain_byte = detonation as u8;
                if seq != self.detonation >> 11 {
                    if idx == SHIFT_POP {
                        self.detonation_cursor = 0.0;
                        self.detonation_env = 1.0;
                        self.shift_pop_gain = if gain_byte > 0 {
                            f32::from(gain_byte) / 255.0
                        } else {
                            1.0
                        };
                        let hash = seq.wrapping_mul(2_654_435_761) >> 16;
                        let unit = (hash & 0xFFFF) as f32 / 65_535.0;
                        self.detonation_pitch = if self.backfire_profile.shift_pitch_jitter {
                            (1.06 - 0.16 * self.shift_pop_gain + (unit - 0.5) * 0.16)
                                .clamp(0.84, 1.16)
                        } else {
                            1.0
                        };
                        for voice in &mut self.overrun_voices {
                            if voice.active {
                                voice.releasing = true;
                            }
                        }
                    } else if gain_byte > 0 {
                        let h1 = seq.wrapping_mul(2_654_435_761) ^ (seq >> 16);
                        let h2 = h1.wrapping_mul(2_246_822_519) ^ (h1 >> 13);
                        let u_pitch = (h1 & 0xFFFF) as f32 / 65_535.0;
                        let u_tone = (h2 & 0xFFFF) as f32 / 65_535.0;
                        let gain_norm = f32::from(gain_byte) / 255.0;
                        let pitch = (0.86 + 0.08 * gain_norm + 0.20 * u_pitch).clamp(0.84, 1.18);
                        let min_hz = 1_800.0 + 1_600.0 * gain_norm;
                        let max_hz = 4_200.0 + 5_300.0 * gain_norm;
                        let lp_cutoff_hz = min_hz + (max_hz - min_hz) * u_tone;
                        let grain = decode_overrun_grain(idx);
                        // Trim det2 slightly since it already carries 75% of its energy > 800 Hz.
                        let grain_trim = if grain == 1 { 0.72 } else { 1.0 };
                        let gain = spl_to_linear(self.backfire_profile.overrun_peak_spl_db)
                            * gain_norm
                            * grain_trim;

                        let slot = self
                            .overrun_voices
                            .iter()
                            .position(|v| !v.active)
                            .unwrap_or_else(|| {
                                self.overrun_voices
                                    .iter()
                                    .enumerate()
                                    .max_by(|(_, a), (_, b)| {
                                        let pa = a.cursor
                                            / (self.overrun_grains[a.grain].samples.len() as f32)
                                                .max(1.0);
                                        let pb = b.cursor
                                            / (self.overrun_grains[b.grain].samples.len() as f32)
                                                .max(1.0);
                                        pa.total_cmp(&pb)
                                    })
                                    .map_or(0, |(i, _)| i)
                            });
                        self.overrun_voices[slot] = OverrunVoice {
                            active: true,
                            grain,
                            cursor: 0.0,
                            pitch,
                            gain,
                            lp_state: 0.0,
                            lp_cutoff_hz,
                            env: 1.0,
                            releasing: false,
                        };
                    }
                }
                if idx != SHIFT_POP && gain_byte == 0 {
                    for voice in &mut self.overrun_voices {
                        if voice.active {
                            voice.releasing = true;
                        }
                    }
                }
            }
            OverrunStyle::ContinuousBed => {
                let seq = detonation >> 11;
                let idx = ((detonation >> 8) & 7) as usize;
                let gain_byte = detonation as u8;
                if idx == SHIFT_POP {
                    if seq != self.detonation >> 11 {
                        self.detonation_cursor = 0.0;
                        self.detonation_env = 1.0;
                        self.shift_pop_gain = if gain_byte > 0 {
                            f32::from(gain_byte) / 255.0
                        } else {
                            1.0
                        };
                        let hash = seq.wrapping_mul(2_654_435_761) >> 16;
                        let unit = (hash & 0xFFFF) as f32 / 65_535.0;
                        self.detonation_pitch = if self.backfire_profile.shift_pitch_jitter {
                            (1.06 - 0.16 * self.shift_pop_gain + (unit - 0.5) * 0.16)
                                .clamp(0.84, 1.16)
                        } else {
                            1.0
                        };
                    }
                    self.overrun_bed_state.release();
                } else if gain_byte > 0 {
                    self.overrun_bed_state.update_command(
                        &self.overrun_bed,
                        seq,
                        gain_byte,
                        self.backfire_profile.overrun_peak_spl_db,
                    );
                } else {
                    self.overrun_bed_state.release();
                }
            }
            OverrunStyle::LegacyLoop => {
                if detonation >> 11 != self.detonation >> 11 {
                    self.detonation_cursor = 0.0;
                    let seq = detonation >> 11;
                    let hash = seq.wrapping_mul(2_654_435_761) >> 16;
                    let unit = (hash & 0xFFFF) as f32 / 65_535.0;
                    let idx = ((detonation >> 8) & 7) as usize;
                    let gain_byte = detonation as u8;
                    if idx == SHIFT_POP {
                        self.shift_pop_gain = if gain_byte > 0 {
                            f32::from(gain_byte) / 255.0
                        } else {
                            1.0
                        };
                        self.detonation_pitch = if self.backfire_profile.shift_pitch_jitter {
                            (1.06 - 0.16 * self.shift_pop_gain + (unit - 0.5) * 0.16)
                                .clamp(0.84, 1.16)
                        } else {
                            1.0
                        };
                    } else {
                        self.detonation_pitch = 0.78 + 0.50 * unit;
                    }
                }
            }
        }
        if chatter >> 1 != self.chatter_command >> 1 {
            self.chatter_cursor = 0.0;
        }
        self.detonation = detonation;
        self.chatter_command = chatter;
    }

    /// Evaluates expensive multitrack/turbo curves once per render block.
    pub(super) fn prepare_control_block(&mut self, block_len: usize) {
        let block_len = block_len.max(1);
        self.control_remaining = block_len;
        let throttle = self.load.clamp(0.0, 1.0);
        let rpm_norm = ((self.rpm - self.engine_idle_rpm)
            / (self.engine_redline_rpm - self.engine_idle_rpm).max(1.0))
        .clamp(0.0, 1.0);
        if self.config.mode == BankMode::Multitrack {
            if let Some(mix) = &mut self.interior_mix {
                mix.update_control(
                    self.rpm,
                    throttle,
                    self.cone_angle_deg,
                    self.listener_distance_m,
                    block_len,
                );
            }
            if let Some(mix) = &mut self.exterior_mix {
                mix.update_control(
                    self.rpm,
                    throttle,
                    self.cone_angle_deg,
                    self.listener_distance_m,
                    block_len,
                );
            }
        }
        if let Some(turbo) = &mut self.turbo_spool {
            turbo.update_control(self.boost, throttle, rpm_norm, block_len);
        }
    }

    pub(super) fn sample(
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
        let load_target = if matches!(self.config.mode, BankMode::RpmLayers | BankMode::Multitrack)
        {
            self.target_load
        } else {
            f32::from(self.under_load)
        };
        self.load += (load_target - self.load) * smoothing;
        self.exhaust_damage += (self.target_exhaust_damage - self.exhaust_damage) * smoothing;
        let exhaust_damage_gain =
            db_to_linear(EXHAUST_DAMAGE_MAX_BOOST_DB * self.exhaust_damage.clamp(0.0, 1.0));
        // Keep the loaded sample running and gate its amplitude on an ignition cut.
        let firing = if self.limiter & 1 != 0 { 0.18 } else { 1.0 };
        self.firing += (firing - self.firing) * (420.0 / sample_rate).min(1.0);
        self.fade_in = (self.fade_in + 65.0 / sample_rate).min(1.0);

        if self.control_remaining == 0
            && (self.config.mode == BankMode::Multitrack || self.turbo_spool.is_some())
        {
            self.prepare_control_block(CONTROL_BLOCK);
        }
        self.control_remaining = self.control_remaining.saturating_sub(1);

        let spl_trim = db_to_linear(self.config.spl_trim_db.unwrap_or(0.0));
        let front_scale = nominal_spl_scale(ENGINE_FRONT_SPL_DB) * spl_trim;
        let rear_scale = nominal_spl_scale(EXHAUST_REAR_SPL_DB) * spl_trim;
        let whine_scale = nominal_spl_scale(TRANSMISSION_WHINE_SPL_DB);
        let turbo_scale = nominal_spl_scale(TURBO_SPOOL_SPL_DB);

        let whine_step = 11_025.0 * (self.speed.clamp(0.0, 160.0) / 80.0).exp2() / sample_rate;
        let whine =
            self.load * ramp(self.speed, 0.0, 20.0) * (1.0 - ramp(self.speed, 130.0, 160.0));
        let transmission = self.whine.sample(whine_step) * whine * whine_scale;
        let pops = if paused {
            0.0
        } else {
            self.exhaust_sample(sample_rate) + self.limiter_sample(sample_rate)
        };
        let chatter = if paused {
            0.0
        } else {
            self.chatter_sample(sample_rate)
        };
        let gain = self.fade_in;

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
                let [e, x] = mix.sample(self.rpm, throttle, prev_thr, sample_rate, paused);
                front += e * int_w;
                rear += x * int_w;
            }
            if ext_w > 1e-4
                && let Some(mix) = &mut self.exterior_mix
            {
                let [e, x] = mix.sample(self.rpm, throttle, prev_thr, sample_rate, paused);
                front += e * ext_w;
                rear += x * ext_w;
            }
            self.prev_throttle_for_oneshot = throttle;
            let turbo_sample = self
                .turbo_spool
                .as_mut()
                .map_or(0.0, |turbo| turbo.sample(sample_rate, true) * turbo_scale);
            let exhaust_gain = self.config.exhaust_gain.unwrap_or(1.0);
            let [norm_e, norm_x] = self.multitrack_norm;
            return CarSound {
                engine: gain
                    * (front
                        * norm_e
                        * front_scale
                        * self.firing
                        * (1.0 + 0.25 * self.exhaust_damage * int_w)
                        + turbo_sample
                        + chatter
                        + transmission),
                exhaust: gain
                    * exhaust_damage_gain
                    * (rear * norm_x * rear_scale * exhaust_gain * self.firing + pops),
                ..Default::default()
            };
        }

        if self.config.mode == BankMode::RpmLayers {
            return self.sample_rpm_layers(
                sample_rate,
                gain,
                front_scale,
                rear_scale,
                turbo_scale,
                exhaust_damage_gain,
                transmission,
                chatter,
                pops,
            );
        }

        if self.config.mode == BankMode::Rpm3Layer {
            return self.sample_rpm_3layer(
                sample_rate,
                gain,
                front_scale,
                rear_scale,
                exhaust_damage_gain,
                transmission,
                chatter,
                pops,
            );
        }

        self.sample_legacy(
            sample_rate,
            gain,
            front_scale,
            rear_scale,
            exhaust_damage_gain,
            transmission,
            chatter,
            pops,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn sample_rpm_layers(
        &mut self,
        sample_rate: f32,
        gain: f32,
        front_scale: f32,
        rear_scale: f32,
        turbo_scale: f32,
        exhaust_damage_gain: f32,
        transmission: f32,
        chatter: f32,
        pops: f32,
    ) -> CarSound {
        let idle_ref = self.config.idle_rpm.unwrap_or(self.engine_idle_rpm);
        let first_anchor = self.on_layers.first().map_or(2_000.0, |l| l.rpm);
        let idle_t = if self.has_idle {
            1.0 - smoothstep(
                self.rpm,
                idle_ref + 120.0,
                (first_anchor * 0.90).max(idle_ref + 350.0),
            )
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
            let front_sat = (front * drive).tanh() / drive;
            let rear_sat = (rear * drive).tanh() / drive;
            front += (front_sat - front) * blend;
            rear += (rear_sat - rear) * blend;
        }
        let front_gain = self.config.front_gain.unwrap_or(1.0);
        let rear_gain = self.config.rear_gain.unwrap_or(1.0);
        front *= front_gain;
        rear *= rear_gain;

        let idle_sample = if self.has_idle {
            let idle_gain = idle_t.sqrt() * (1.0 - 0.50 * u);
            let step = (self.idle.pcm.rate / sample_rate) * (self.rpm / idle_ref).clamp(0.70, 1.50);
            self.idle.sample(step) * idle_gain
        } else {
            0.0
        };
        let idle_front_scale = nominal_spl_scale(89.0);
        let idle_rear_scale = nominal_spl_scale(94.0);

        let turbo_sample = self
            .turbo_spool
            .as_mut()
            .map_or(0.0, |turbo| turbo.sample(sample_rate, false) * turbo_scale);

        CarSound {
            engine: gain
                * (front * front_scale * self.firing
                    + idle_sample * idle_front_scale
                    + turbo_sample
                    + chatter
                    + transmission),
            exhaust: gain
                * exhaust_damage_gain
                * (rear * rear_scale * self.firing
                    + idle_sample * idle_rear_scale
                    + 0.15 * turbo_sample
                    + pops),
            ..Default::default()
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn sample_rpm_3layer(
        &mut self,
        sample_rate: f32,
        gain: f32,
        front_scale: f32,
        rear_scale: f32,
        exhaust_damage_gain: f32,
        transmission: f32,
        chatter: f32,
        pops: f32,
    ) -> CarSound {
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
            self.slow
                .sample_for_rpm(self.rpm, slow_rpm, sample_rate, 0.35, 2.20);
        let [mid_front, mid_rear] =
            self.mid
                .sample_for_rpm(self.rpm, mid_rpm, sample_rate, 0.45, 2.20);
        let [top_front, top_rear] =
            self.turbo
                .sample_for_rpm(self.rpm, top_rpm, sample_rate, 0.45, 2.20);
        let rpm_norm = ((self.rpm - self.engine_idle_rpm)
            / (self.engine_redline_rpm - self.engine_idle_rpm).max(1.0))
        .clamp(0.0, 1.0);
        let front_load = 0.38 + 0.62 * self.load;
        let rear_load = 0.46 + 0.54 * self.load;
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
        // Load + RPM dependent rally exhaust/intake overdrive (unity small-signal gain).
        if self.load > 0.15 {
            let drive = 1.0 + 1.45 * self.load * (0.35 + 0.65 * rpm_norm);
            let blend = ((self.load - 0.15) / 0.85).clamp(0.0, 1.0);
            let front_sat = (front * drive).tanh() / drive;
            let rear_sat = (rear * drive).tanh() / drive;
            front += (front_sat - front) * blend;
            rear += (rear_sat - rear) * blend;
        }
        let idle_sample = if self.has_idle {
            let step = (self.idle.pcm.rate / sample_rate) * (self.rpm / idle_ref).clamp(0.70, 1.50);
            self.idle.sample(step) * idle_gain
        } else {
            0.0
        };
        let idle_front_scale = nominal_spl_scale(89.0);
        let idle_rear_scale = nominal_spl_scale(94.0);
        CarSound {
            engine: gain
                * (front * front_scale * self.firing
                    + idle_sample * idle_front_scale
                    + chatter
                    + transmission),
            exhaust: gain
                * exhaust_damage_gain
                * (rear * rear_scale * self.firing + idle_sample * idle_rear_scale + pops),
            ..Default::default()
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn sample_legacy(
        &mut self,
        sample_rate: f32,
        gain: f32,
        front_scale: f32,
        rear_scale: f32,
        exhaust_damage_gain: f32,
        transmission: f32,
        chatter: f32,
        pops: f32,
    ) -> CarSound {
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
        let idle_sample = self.idle.sample(BASE_FREQUENCY / sample_rate) * idle * (1.0 - self.load);
        let idle_front_scale = nominal_spl_scale(89.0);
        let idle_rear_scale = nominal_spl_scale(94.0);
        CarSound {
            engine: gain
                * (front * front_scale * self.firing
                    + idle_sample * idle_front_scale
                    + chatter
                    + transmission),
            exhaust: gain
                * exhaust_damage_gain
                * (rear * rear_scale * self.firing + idle_sample * idle_rear_scale + pops),
            ..Default::default()
        }
    }

    pub(super) fn exhaust_sample(&mut self, sample_rate: f32) -> f32 {
        match self.backfire_profile.overrun_style {
            OverrunStyle::OrganicSubtleBursts => {
                let sr = sample_rate.max(1.0);
                let rel_step = 1.0 / (0.022 * sr);
                let mut overrun_sum = 0.0_f32;
                for voice in &mut self.overrun_voices {
                    if !voice.active {
                        continue;
                    }
                    let pcm = &self.overrun_grains[voice.grain];
                    let raw = pcm.at(voice.cursor);
                    let alpha = (std::f32::consts::TAU * voice.lp_cutoff_hz / sr).clamp(0.01, 1.0);
                    voice.lp_state += (raw - voice.lp_state) * alpha;
                    overrun_sum += voice.lp_state * voice.gain * voice.env;
                    voice.cursor += (pcm.rate / sr) * voice.pitch;
                    if voice.releasing {
                        voice.env = (voice.env - rel_step).max(0.0);
                    }
                    if voice.cursor >= pcm.samples.len() as f32 || voice.env <= 0.0 {
                        voice.active = false;
                    }
                }
                let mut shift_sum = 0.0_f32;
                let index = ((self.detonation >> 8) & 7) as usize;
                let shift_pcm = &self.backfire[SHIFT_POP];
                if index == SHIFT_POP && self.detonation_cursor < shift_pcm.samples.len() as f32 {
                    let gain = spl_to_linear(self.backfire_profile.shift_max_spl_db)
                        * self.shift_pop_gain;
                    let step = PLAYBACK_HZ / sr;
                    shift_sum = shift_pcm.at(self.detonation_cursor) * gain;
                    self.detonation_cursor = (self.detonation_cursor + step * self.detonation_pitch)
                        .min(shift_pcm.samples.len() as f32);
                }
                return overrun_sum + shift_sum;
            }
            OverrunStyle::ContinuousBed => {
                let sr = sample_rate.max(1.0);
                let rpm_frac = ((self.rpm - 2_300.0)
                    / (self.engine_redline_rpm - 2_300.0).max(1_000.0))
                .clamp(0.0, 1.0);
                let bed_sum = self
                    .overrun_bed_state
                    .sample(&self.overrun_bed, sr, rpm_frac);
                let mut shift_sum = 0.0_f32;
                let index = ((self.detonation >> 8) & 7) as usize;
                let shift_pcm = &self.backfire[SHIFT_POP];
                if index == SHIFT_POP && self.detonation_cursor < shift_pcm.samples.len() as f32 {
                    let gain = spl_to_linear(self.backfire_profile.shift_max_spl_db)
                        * self.shift_pop_gain;
                    let step = PLAYBACK_HZ / sr;
                    shift_sum = shift_pcm.at(self.detonation_cursor) * gain;
                    self.detonation_cursor = (self.detonation_cursor + step * self.detonation_pitch)
                        .min(shift_pcm.samples.len() as f32);
                }
                return bed_sum + shift_sum;
            }
            OverrunStyle::LegacyLoop => {}
        }
        let step = PLAYBACK_HZ / sample_rate;
        let index = ((self.detonation >> 8 & 7) as usize).min(self.backfire.len() - 1);
        let pcm = &self.backfire[index];
        // Peak-normalized backfire samples scale directly to physical HDR SPL peaks.
        let gain = if index == SHIFT_POP {
            spl_to_linear(self.backfire_profile.shift_max_spl_db) * self.shift_pop_gain
        } else {
            spl_to_linear(self.backfire_profile.overrun_peak_spl_db)
                * f32::from(self.detonation as u8)
                / 255.0
        };
        if index == SHIFT_POP || (self.detonation as u8) > 0 {
            self.detonation_env = 1.0;
        } else {
            self.detonation_env = (self.detonation_env - 1.0 / (0.018 * sample_rate)).max(0.0);
        }
        let pitch = self.detonation_pitch;
        if self.detonation_env > 0.0 {
            let s = pcm.at(self.detonation_cursor) * gain * self.detonation_env;
            self.detonation_cursor =
                (self.detonation_cursor + step * pitch).min(pcm.samples.len() as f32);
            s
        } else {
            0.0
        }
    }

    pub(super) fn chatter_sample(&mut self, sample_rate: f32) -> f32 {
        if self.chatter_command & 1 != 0 {
            self.chatter_env = 1.0;
        } else {
            self.chatter_env = (self.chatter_env - 1.0 / (0.080 * sample_rate)).max(0.0);
        }
        if self.chatter_env > 0.0 {
            let step = self.chatter.rate / sample_rate;
            let s = self.chatter.at(self.chatter_cursor) * self.chatter_env;
            self.chatter_cursor =
                (self.chatter_cursor + step).min(self.chatter.samples.len() as f32);
            nominal_spl_scale(TURBO_CHATTER_SPL_DB) * s
        } else {
            0.0
        }
    }

    pub(super) fn limiter_sample(&mut self, sample_rate: f32) -> f32 {
        let position = self.limiter_cursor;
        if position >= 680.0 {
            return 0.0;
        }
        self.limiter_cursor += 1.22 * PLAYBACK_HZ / sample_rate;
        let release = (1.0 - ramp(position, 240.0, 680.0)).powi(2);
        self.backfire[SHIFT_POP].at(position) * spl_to_linear(LIMITER_CRACK_PEAK_SPL_DB) * release
    }
}

fn slice_grain(
    pcm: &Pcm,
    start_s: f32,
    end_s: f32,
    attack_s: f32,
    release_s: f32,
    hp_hz: f32,
    hi_boost: f32,
) -> Pcm {
    let rate = pcm.rate.max(1.0);
    let len = pcm.samples.len();
    let fallback_end = len.min((0.14 * rate).round() as usize).max(1);
    let start = (start_s * rate).round() as usize;
    let end = (end_s * rate).round().min(len as f32) as usize;
    let mut buf = if start < len && end.saturating_sub(start) >= 256 {
        pcm.samples[start..end].to_vec()
    } else {
        pcm.samples[..fallback_end].to_vec()
    };
    let peak = buf.iter().fold(0.0_f32, |acc, &v| acc.max(v.abs()));
    if peak < 0.01 {
        buf = pcm.samples[..fallback_end].to_vec();
    }
    if hp_hz > 0.0 {
        let alpha = (std::f32::consts::TAU * hp_hz / rate).clamp(0.0, 1.0);
        let mut lp = 0.0_f32;
        for sample in &mut buf {
            lp += (*sample - lp) * alpha;
            *sample -= lp;
        }
    }
    if hi_boost > 0.0 {
        let alpha = (std::f32::consts::TAU * 950.0 / rate).clamp(0.0, 1.0);
        let mut lp = 0.0_f32;
        for sample in &mut buf {
            lp += (*sample - lp) * alpha;
            *sample += hi_boost * (*sample - lp);
        }
    }
    let atk = ((attack_s * rate).round() as usize).min(buf.len());
    for (i, sample) in buf.iter_mut().take(atk).enumerate() {
        let t = (i + 1) as f32 / atk.max(1) as f32;
        *sample *= 0.5 - 0.5 * (t * std::f32::consts::PI).cos();
    }
    let rel = ((release_s * rate).round() as usize).min(buf.len());
    let buf_len = buf.len();
    for (i, sample) in buf.iter_mut().skip(buf_len - rel).enumerate() {
        let t = i as f32 / rel.max(1) as f32;
        *sample *= 0.5 + 0.5 * (t * std::f32::consts::PI).cos();
    }
    let mut grain = Pcm {
        samples: Arc::from(buf),
        rate,
    };
    grain.normalize_peak(1.0, 24.0);
    grain
}

fn extract_overrun_grains(backfire: &[Pcm; 5]) -> [Pcm; OVERRUN_GRAIN_COUNT] {
    [
        // Grain 0: warm low boxer thump (det1), HPF + presence shelf to clear rumble
        slice_grain(&backfire[0], 0.000, 0.172, 0.004, 0.025, 280.0, 2.5),
        // Grain 1: crisp dry snap (det2, already 75% > 800 Hz, trailing silence stripped)
        slice_grain(&backfire[1], 0.010, 0.084, 0.002, 0.018, 0.0, 0.0),
        // Grain 2: punchy mid-low thump (det3 transient 1)
        slice_grain(&backfire[2], 0.000, 0.104, 0.003, 0.022, 260.0, 2.5),
        // Grain 3: soft hollow tail pop (det3 transient 2)
        slice_grain(&backfire[2], 0.186, 0.322, 0.004, 0.028, 280.0, 2.5),
        // Grain 4: crisp mid crack (det4 main crack)
        slice_grain(&backfire[3], 0.054, 0.186, 0.003, 0.025, 240.0, 2.0),
        // Grain 5: tiny muted burble puff (det4 initial puff)
        slice_grain(&backfire[3], 0.000, 0.057, 0.003, 0.016, 260.0, 2.5),
    ]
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
