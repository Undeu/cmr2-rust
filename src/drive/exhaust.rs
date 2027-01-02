use std::f32::consts::PI;

use super::{engine::ResolvedAntiLag, physics::STEP, powertrain::Powertrain};

const DEFAULT_RNG_SEED: u64 = 0x517c_c1b7_2722_0a95;

fn next_rand(rng: &mut u64) -> u32 {
    let mut x = if *rng == 0 { DEFAULT_RNG_SEED } else { *rng };
    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    *rng = x;
    (x >> 32) as u32
}

pub(super) const PLAYBACK_HZ: f32 = 22_050.0;
pub(super) const EXHAUST_TICK: f32 = 1.0 / 25.0;
pub(super) const SHIFT_POP: usize = 4;
pub(super) const OVERRUN_GRAIN_COUNT: usize = 6;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum OverrunStyle {
    #[default]
    LegacyLoop,
    OrganicSubtleBursts,
    ContinuousBed,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum BurstPhase {
    #[default]
    Idle,
    LiftDelay,
    InBurst,
    InterBurstPause,
}

#[inline]
pub(super) fn encode_overrun_grain(grain: usize) -> u32 {
    if grain < SHIFT_POP {
        grain as u32
    } else {
        (grain + 1) as u32
    }
}

#[inline]
pub(super) fn decode_overrun_grain(sample_idx: usize) -> usize {
    if sample_idx < SHIFT_POP {
        sample_idx
    } else {
        sample_idx.saturating_sub(1)
    }
    .min(OVERRUN_GRAIN_COUNT - 1)
}

#[inline]
fn rand_unit(rng: &mut u64) -> f32 {
    (next_rand(rng) % 10_000) as f32 / 10_000.0
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct BackfireProfile {
    pub shift_min_spl_db: f32,
    pub shift_max_spl_db: f32,
    pub overrun_peak_spl_db: f32,
    pub shift_pitch_jitter: bool,
    pub overrun_style: OverrunStyle,
    pub overrun_flame_scale: f32,
}

impl Default for BackfireProfile {
    fn default() -> Self {
        Self {
            shift_min_spl_db: 131.0,
            shift_max_spl_db: 131.0,
            overrun_peak_spl_db: 128.0,
            shift_pitch_jitter: false,
            overrun_style: OverrunStyle::LegacyLoop,
            overrun_flame_scale: 1.0,
        }
    }
}

impl BackfireProfile {
    #[cfg(test)]
    pub(super) fn subaru_impreza() -> Self {
        Self {
            shift_min_spl_db: 117.0,
            shift_max_spl_db: 125.5,
            overrun_peak_spl_db: 128.5,
            shift_pitch_jitter: true,
            overrun_style: OverrunStyle::OrganicSubtleBursts,
            overrun_flame_scale: 0.28,
        }
    }

    #[cfg(test)]
    pub(super) fn peugeot_206() -> Self {
        Self {
            shift_min_spl_db: 121.0,
            shift_max_spl_db: 141.0,
            overrun_peak_spl_db: 121.0,
            shift_pitch_jitter: true,
            overrun_style: OverrunStyle::LegacyLoop,
            overrun_flame_scale: 1.0,
        }
    }

    #[cfg(test)]
    pub(super) fn lancer_evo() -> Self {
        Self {
            shift_min_spl_db: 134.0,
            shift_max_spl_db: 143.0,
            overrun_peak_spl_db: 138.0,
            shift_pitch_jitter: true,
            overrun_style: OverrunStyle::ContinuousBed,
            overrun_flame_scale: 1.0,
        }
    }
}

const FFT_SIZE: usize = 256;
const FFT_HALF: usize = FFT_SIZE / 2;
const HOP_SAMPLES: usize = 44; // ~2.0 ms at 22 050 Hz
const MIN_PEAK_DIST_FRAMES: usize = 18; // ~36 ms
const PEAK_ENERGY_WINDOW_FRAMES: usize = 12; // ~24 ms
const ATTACK_BACKTRACK_FRAMES: usize = 6; // ~12 ms

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct DetonationEvent {
    pub time_s: f32,
    pub intensity: f32,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub(super) struct DetonationTrack {
    pub duration_s: f32,
    pub events: Vec<DetonationEvent>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) struct ExhaustSound {
    pub detonation: u32,
    pub chatter: u32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct ExhaustStep {
    pub flash: u8,
    pub als_impulse: f32,
}

/// Pure-Rust in-place radix-2 Cooley-Tukey FFT on `FFT_SIZE` complex samples.
fn fft_256(re: &mut [f32; FFT_SIZE], im: &mut [f32; FFT_SIZE]) {
    let mut j = 0usize;
    for i in 1..FFT_SIZE {
        let mut bit = FFT_SIZE >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
    }

    let mut len = 2usize;
    while len <= FFT_SIZE {
        let half = len >> 1;
        let angle = -2.0 * PI / len as f32;
        let wlen_re = angle.cos();
        let wlen_im = angle.sin();
        let mut i = 0usize;
        while i < FFT_SIZE {
            let mut w_re = 1.0_f32;
            let mut w_im = 0.0_f32;
            for k in 0..half {
                let u_idx = i + k;
                let v_idx = u_idx + half;
                let v_re = re[v_idx] * w_re - im[v_idx] * w_im;
                let v_im = re[v_idx] * w_im + im[v_idx] * w_re;
                re[v_idx] = re[u_idx] - v_re;
                im[v_idx] = im[u_idx] - v_im;
                re[u_idx] += v_re;
                im[u_idx] += v_im;
                let next_w_re = w_re * wlen_re - w_im * wlen_im;
                let next_w_im = w_re * wlen_im + w_im * wlen_re;
                w_re = next_w_re;
                w_im = next_w_im;
            }
            i += len;
        }
        len <<= 1;
    }
}

struct RawEvent {
    time_s: f32,
    strength: f32,
}

fn detect_raw_events(samples: &[f32], sample_rate: f32, single_peak: bool) -> Vec<RawEvent> {
    if samples.len() < 64 || !sample_rate.is_finite() || sample_rate <= 0.0 {
        return Vec::new();
    }
    let max_abs = samples.iter().fold(0.0_f32, |acc, &v| acc.max(v.abs()));
    if max_abs < 0.01 {
        return Vec::new();
    }

    let padded_len = samples.len() + FFT_SIZE;
    let n_frames = if padded_len >= FFT_SIZE {
        (padded_len - FFT_SIZE) / HOP_SAMPLES + 1
    } else {
        1
    };

    let window: [f32; FFT_SIZE] = std::array::from_fn(|i| {
        0.5 * (1.0 - (2.0 * PI * i as f32 / (FFT_SIZE - 1) as f32).cos())
    });

    let bin_hz = sample_rate / FFT_SIZE as f32;
    let flux_lo = ((430.0 / bin_hz).ceil() as usize).clamp(1, FFT_HALF);
    let flux_hi = ((8_000.0 / bin_hz).floor() as usize).clamp(flux_lo, FFT_HALF);
    let hf_lo = ((600.0 / bin_hz).ceil() as usize).clamp(1, FFT_HALF);
    let hf_hi = ((8_000.0 / bin_hz).floor() as usize).clamp(hf_lo, FFT_HALF);
    let hf_count = (hf_hi - hf_lo + 1) as f32;

    let mut prev_log = vec![0.0_f32; flux_hi - flux_lo + 1];
    let mut odf = Vec::with_capacity(n_frames);
    let mut hf_rms = Vec::with_capacity(n_frames);
    let mut tot_rms = Vec::with_capacity(n_frames);

    let mut re = [0.0_f32; FFT_SIZE];
    let mut im = [0.0_f32; FFT_SIZE];

    for frame in 0..n_frames {
        let start = frame * HOP_SAMPLES;
        let mut sum_sq = 0.0_f32;
        for i in 0..FFT_SIZE {
            let src_idx = start + i;
            let s = if src_idx >= FFT_HALF && src_idx < FFT_HALF + samples.len() {
                samples[src_idx - FFT_HALF]
            } else {
                0.0
            };
            sum_sq += s * s;
            re[i] = s * window[i];
            im[i] = 0.0;
        }
        tot_rms.push((sum_sq / FFT_SIZE as f32).sqrt());

        fft_256(&mut re, &mut im);

        let mut flux = 0.0_f32;
        for (idx, bin) in (flux_lo..=flux_hi).enumerate() {
            let mag = (re[bin] * re[bin] + im[bin] * im[bin]).sqrt();
            let log_m = (1.0 + 10.0 * mag).ln();
            let diff = (log_m - prev_log[idx]).max(0.0);
            flux += diff;
            prev_log[idx] = log_m;
        }

        let mut hf_sq = 0.0_f32;
        for bin in hf_lo..=hf_hi {
            hf_sq += re[bin] * re[bin] + im[bin] * im[bin];
        }
        let hf = (hf_sq / hf_count).sqrt();
        hf_rms.push(hf);
        odf.push(flux * (hf + 1e-9).sqrt());
    }

    let max_odf = odf.iter().copied().fold(0.0_f32, f32::max);
    if max_odf < 1e-6 {
        return Vec::new();
    }

    let mut picked: Vec<usize> = Vec::new();
    if single_peak {
        if let Some((idx, _)) = odf
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| a.total_cmp(b))
        {
            picked.push(idx);
        }
    } else {
        let threshold = 0.14 * max_odf;
        for i in 0..n_frames {
            let val = odf[i];
            if val < threshold {
                continue;
            }
            let lo = i.saturating_sub(MIN_PEAK_DIST_FRAMES);
            let hi = (i + MIN_PEAK_DIST_FRAMES + 1).min(n_frames);
            let is_local_max = odf[lo..hi].iter().all(|&v| val >= v);
            if is_local_max
                && picked
                    .last()
                    .is_none_or(|&prev| i - prev >= MIN_PEAK_DIST_FRAMES)
            {
                picked.push(i);
            }
        }
    }

    picked
        .into_iter()
        .map(|i| {
            let e_hi = (i + PEAK_ENERGY_WINDOW_FRAMES).min(n_frames);
            let peak_hf = hf_rms[i..e_hi].iter().copied().fold(0.0_f32, f32::max);
            let peak_rms = tot_rms[i..e_hi].iter().copied().fold(0.0_f32, f32::max);
            let bt_lo = i.saturating_sub(ATTACK_BACKTRACK_FRAMES);
            let mut atk = i;
            for (j, &hf) in hf_rms.iter().enumerate().take(i + 1).skip(bt_lo) {
                if hf >= 0.30 * peak_hf {
                    atk = j;
                    break;
                }
            }
            let time_s = (atk * HOP_SAMPLES) as f32 / sample_rate;
            let strength = peak_hf * (peak_rms + 1e-9).sqrt();
            RawEvent { time_s, strength }
        })
        .collect()
}

/// Analyzes the 5 backfire tracks (`det1..det4`, `shift_pop`) using spectral
/// flux + HF crack energy to extract exact attack timecodes and normalized
/// intensities. Overrun tracks `0..SHIFT_POP` share a bank-wide maximum so
/// quieter crackles stay proportionally weaker than the loudest bangs.
pub(super) fn analyze_bank(tracks: [&[f32]; 5], sample_rate: f32) -> [DetonationTrack; 5] {
    let raw: [Vec<RawEvent>; 5] = std::array::from_fn(|i| {
        detect_raw_events(tracks[i], sample_rate, i == SHIFT_POP)
    });

    let bank_max = raw[..SHIFT_POP]
        .iter()
        .flat_map(|events| events.iter())
        .map(|e| e.strength)
        .fold(0.0_f32, f32::max);

    std::array::from_fn(|i| {
        let duration_s = if sample_rate > 0.0 {
            tracks[i].len() as f32 / sample_rate
        } else {
            0.0
        };
        let norm = if i == SHIFT_POP {
            raw[i].iter().map(|e| e.strength).fold(0.0_f32, f32::max)
        } else {
            bank_max
        };
        let events = if norm > 1e-6 {
            raw[i]
                .iter()
                .map(|e| DetonationEvent {
                    time_s: e.time_s,
                    intensity: (e.strength / norm).clamp(0.0, 1.0),
                })
                .collect()
        } else {
            Vec::new()
        };
        DetonationTrack { duration_s, events }
    })
}

pub(super) fn flame_probability(intensity: f32, is_shift: bool) -> f32 {
    let intensity = intensity.clamp(0.0, 1.0);
    if is_shift {
        (0.80 + 0.12 * intensity).clamp(0.0, 0.94)
    } else if intensity < 0.15 {
        0.0
    } else {
        (intensity.powf(1.6) * 0.88).clamp(0.05, 0.92)
    }
}

pub(super) fn sample_flame_intensity(
    sound_intensity: f32,
    is_shift: bool,
    rng: &mut u64,
) -> f32 {
    let s = sound_intensity.clamp(0.0, 1.0);
    let flare_prob = if s < 0.30 {
        0.0
    } else {
        ((s - 0.30) / 0.70).powf(1.5) * 0.14 + if is_shift { 0.04 } else { 0.0 }
    };
    let flare_roll = (next_rand(rng) % 10_000) as f32 / 10_000.0;
    if flare_roll < flare_prob {
        let u3 = (next_rand(rng) % 10_000) as f32 / 10_000.0;
        return (0.82 + 0.18 * u3).clamp(0.82, 1.0);
    }

    let mut base = (0.08 + 0.54 * s.powf(1.25)).clamp(0.06, 0.68);
    if is_shift {
        base = (base + 0.04).min(0.72);
    }
    let u1 = (next_rand(rng) % 10_000) as f32 / 10_000.0;
    let u2 = (next_rand(rng) % 10_000) as f32 / 10_000.0;
    let noise = (u1 - 0.5) * 1.7 + (u2 - 0.5) * 0.3;
    let spread = 0.22 + 0.38 * s;
    (base + noise * spread).clamp(0.06, 0.78)
}

fn encode_flash(intensity: f32) -> u8 {
    ((intensity.clamp(0.0, 1.0) * 255.0).round() as u8).max(1)
}

fn roll_flame(intensity: f32, is_shift: bool, rng: &mut u64) -> u8 {
    let prob = flame_probability(intensity, is_shift);
    if prob > 0.0 && (next_rand(rng) % 10_000) as f32 / 10_000.0 < prob {
        encode_flash(sample_flame_intensity(intensity, is_shift, rng))
    } else {
        0
    }
}

pub(super) struct Exhaust {
    tracks: [DetonationTrack; 5],
    profile: BackfireProfile,
    bank_norm: f32,
    overrun_gap_scale: f32,
    rng: u64,
    gear: i8,
    overrun: bool,
    quiet: bool,
    timer: f32,
    overrun_gap: f32,
    last_overrun_sample: u32,
    overrun_gain: u8,
    shift_gain: u8,
    shift_flame_intensity: f32,
    overrun_first_pop: bool,
    remaining: f32,
    sample: u32,
    voice_elapsed_s: f32,
    next_event: usize,
    sequence: u32,
    gain: u8,
    high_revs: bool,
    higher_gear: bool,
    chatter_played: bool,
    load_level: f32,
    chatter: u32,
    launch_active: bool,
    burst_phase: BurstPhase,
    burst_timer_s: f32,
    burst_pops_left: u8,
    burst_pop_index: u8,
    grain_history: [u8; 2],
    bed_bang_timer_s: f32,
}

impl Exhaust {
    pub fn new(durations: [f32; 5]) -> Self {
        let tracks = durations.map(|duration_s| DetonationTrack {
            duration_s,
            events: if duration_s > 0.0 {
                vec![DetonationEvent {
                    time_s: 0.0,
                    intensity: 1.0,
                }]
            } else {
                Vec::new()
            },
        });
        Self::from_tracks(tracks)
    }

    pub fn from_tracks(tracks: [DetonationTrack; 5]) -> Self {
        Self::from_tracks_with_profile(tracks, BackfireProfile::default())
    }

    pub fn from_tracks_with_profile(
        tracks: [DetonationTrack; 5],
        profile: BackfireProfile,
    ) -> Self {
        let mut dur_sum = 0.0_f32;
        let mut dur_count = 0usize;
        for track in &tracks[..SHIFT_POP] {
            if track.duration_s > 0.0 {
                dur_sum += track.duration_s;
                dur_count += 1;
            }
        }
        let overrun_gap_scale = if dur_count > 0 {
            ((dur_sum / dur_count as f32) / 0.50).clamp(0.50, 1.0)
        } else {
            1.0
        };
        let mean_gap = 0.134 * overrun_gap_scale;
        let mut tot_int = 0.0_f32;
        let mut tot_time = 0.0_f32;
        for track in &tracks[..SHIFT_POP] {
            if track.duration_s > 0.0 {
                tot_time += track.duration_s + mean_gap;
                tot_int += track.events.iter().map(|e| e.intensity).sum::<f32>();
            }
        }
        let bank_norm = if tot_int > 1e-4 && tot_time > 1e-4 {
            let bank_rate = tot_int / tot_time;
            (4.0 / bank_rate.max(0.25)).clamp(0.50, 2.40)
        } else {
            1.0
        };
        Self {
            tracks,
            profile,
            bank_norm,
            overrun_gap_scale,
            rng: DEFAULT_RNG_SEED,
            gear: 0,
            overrun: false,
            quiet: false,
            timer: 0.0,
            overrun_gap: 0.0,
            last_overrun_sample: u32::MAX,
            overrun_gain: 255,
            shift_gain: 255,
            shift_flame_intensity: 1.0,
            overrun_first_pop: false,
            remaining: 0.0,
            sample: 0,
            voice_elapsed_s: 0.0,
            next_event: 0,
            sequence: 0,
            gain: 0,
            high_revs: false,
            higher_gear: false,
            chatter_played: false,
            load_level: 0.0,
            chatter: 0,
            launch_active: false,
            burst_phase: BurstPhase::Idle,
            burst_timer_s: 0.0,
            burst_pops_left: 0,
            burst_pop_index: 0,
            grain_history: [u8::MAX; 2],
            bed_bang_timer_s: 0.0,
        }
    }

    pub fn reset(&mut self) {
        let sequence = self.sequence.wrapping_add(1);
        let chatter = self.chatter.wrapping_add(2) & !1;
        let profile = self.profile;
        let tracks = std::mem::take(&mut self.tracks);
        *self = Self::from_tracks_with_profile(tracks, profile);
        self.sequence = sequence;
        self.chatter = chatter;
    }

    fn audio_command(&self) -> u32 {
        self.sequence << 11 | self.sample << 8 | u32::from(self.gain)
    }

    pub fn sound(&self) -> ExhaustSound {
        ExhaustSound {
            detonation: self.audio_command(),
            chatter: self.chatter,
        }
    }

    pub fn update(&mut self, powertrain: &Powertrain) -> ExhaustStep {
        let engine = &powertrain.engine;
        let als = engine.spec.resolved_anti_lag();
        self.step_als(
            engine.rpm(),
            engine.spec.redline_rpm,
            powertrain.selected_gear,
            engine.combustion >= 0.05 || engine.limiter_cut,
            powertrain.is_shifting(),
            engine.spec.turbo,
            engine.boost,
            als,
        )
    }

    /// Routes start-line launch-control holding through the exact same ALS
    /// overrun system used while driving (no separate looping launch engine).
    pub fn update_launch(&mut self, launching: bool, powertrain: &Powertrain) -> ExhaustStep {
        let engine = &powertrain.engine;
        let als = engine.spec.resolved_anti_lag();
        self.step_launch_als(
            launching,
            engine.rpm(),
            engine.spec.redline_rpm,
            engine.spec.turbo,
            engine.boost,
            als,
        )
    }

    pub(super) fn step_launch_als(
        &mut self,
        launching: bool,
        rpm: f32,
        redline_rpm: f32,
        turbo: bool,
        boost: f32,
        als: ResolvedAntiLag,
    ) -> ExhaustStep {
        if !launching {
            if self.launch_active {
                self.launch_active = false;
                self.overrun = false;
                self.remaining = 0.0;
                self.gain = 0;
                self.burst_phase = BurstPhase::Idle;
                self.burst_pops_left = 0;
                self.burst_pop_index = 0;
                self.bed_bang_timer_s = 0.0;
            }
            return ExhaustStep::default();
        }
        if !turbo || !als.enabled {
            self.launch_active = false;
            self.gain = 0;
            return ExhaustStep::default();
        }
        if !self.launch_active {
            self.launch_active = true;
            self.load_level = 1.0;
        }
        let low_rpm = als.cutoff_rpm.min((rpm - 100.0).max(1_000.0));
        let high_rpm = low_rpm;
        match self.profile.overrun_style {
            OverrunStyle::OrganicSubtleBursts => self.step_organic_subtle_overrun(
                rpm,
                redline_rpm,
                high_rpm,
                low_rpm,
                false,
                false,
                boost.max(0.55),
                als,
            ),
            OverrunStyle::ContinuousBed => self.step_continuous_bed_overrun(
                rpm,
                redline_rpm,
                high_rpm,
                low_rpm,
                false,
                false,
                boost.max(0.55),
                als,
            ),
            OverrunStyle::LegacyLoop => {
                self.remaining = (self.remaining - STEP).max(0.0);
                self.step_legacy_overrun(
                    rpm,
                    high_rpm,
                    low_rpm,
                    false,
                    boost.max(0.55),
                    als,
                    als.shift_pop_gain,
                )
            }
        }
    }

    fn roll_shift_pop(&mut self, rpm: f32, redline_rpm: f32, boost: f32) -> (u8, f32) {
        let span = self.profile.shift_max_spl_db - self.profile.shift_min_spl_db;
        if span < 0.05 {
            return (255, 1.0);
        }
        let r = (next_rand(&mut self.rng) % 10_000) as f32 / 10_000.0;
        let u = if r < 0.18 {
            (r / 0.18) * 0.40
        } else if r < 0.65 {
            0.40 + ((r - 0.18) / 0.47) * 0.425
        } else {
            0.825 + ((r - 0.65) / 0.35) * 0.175
        };
        let rpm_frac =
            ((rpm - 0.45 * redline_rpm) / (0.45 * redline_rpm).max(1.0)).clamp(0.0, 1.0);
        let drive_energy = (0.55 * boost.clamp(0.0, 1.0) + 0.45 * rpm_frac).clamp(0.0, 1.0);
        let load_offset_db = -4.0 * (1.0 - drive_energy);
        let target_db = (self.profile.shift_min_spl_db + u * span + load_offset_db)
            .clamp(self.profile.shift_min_spl_db - 2.0, self.profile.shift_max_spl_db);
        let linear_rel = 10.0_f32
            .powf((target_db - self.profile.shift_max_spl_db) * 0.05)
            .clamp(0.08, 1.0);
        let gain_byte = (linear_rel * 255.0).round().clamp(20.0, 255.0) as u8;
        let norm = ((target_db - self.profile.shift_min_spl_db) / span.max(1.0)).clamp(0.0, 1.0);
        let flame_intensity = 0.22 + 0.78 * norm;
        (gain_byte, flame_intensity)
    }

    fn consume_voice_events(&mut self, shift_pop_gain: f32) -> ExhaustStep {
        let idx = (self.sample as usize).min(self.tracks.len() - 1);
        let is_shift = idx == SHIFT_POP;
        let audible = is_shift || self.gain > 0;
        let gain_norm = f32::from(self.gain) / 255.0;
        let bank_norm = self.bank_norm;
        let shift_flame_intensity = self.shift_flame_intensity;
        let events = &self.tracks[idx].events;
        let mut max_flash = 0u8;
        let mut als_impulse = 0.0_f32;
        while self.next_event < events.len() && events[self.next_event].time_s < self.voice_elapsed_s
        {
            let event = events[self.next_event];
            self.next_event += 1;
            if audible {
                let flame_input = if is_shift {
                    event.intensity * shift_flame_intensity
                } else {
                    event.intensity
                };
                max_flash = max_flash.max(roll_flame(flame_input, is_shift, &mut self.rng));
                if is_shift {
                    als_impulse += event.intensity * shift_pop_gain;
                } else {
                    als_impulse += event.intensity * gain_norm * bank_norm;
                }
            }
        }
        ExhaustStep {
            flash: max_flash,
            als_impulse,
        }
    }

    #[cfg(test)]
    pub(super) fn step(
        &mut self,
        rpm: f32,
        gear: i8,
        throttle_open: bool,
        shifting: bool,
        turbo: bool,
    ) -> ExhaustStep {
        use super::engine::{AntiLagMode, REDLINE_RPM};
        let als = if turbo {
            AntiLagMode::ThrottleKick.defaults()
        } else {
            AntiLagMode::Off.defaults()
        };
        self.step_als(rpm, REDLINE_RPM, gear, throttle_open, shifting, turbo, 0.5, als)
    }

    // Diegetic exhaust backfire scheduler driven by FFT-extracted detonation
    // tracks and the vehicle's resolved Anti-Lag architecture.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn step_als(
        &mut self,
        rpm: f32,
        redline_rpm: f32,
        gear: i8,
        throttle_open: bool,
        shifting: bool,
        turbo: bool,
        boost: f32,
        als: ResolvedAntiLag,
    ) -> ExhaustStep {
        let revs = (6_500.0 * rpm / redline_rpm.max(1_000.0)).clamp(2_000.0, 8_500.0);
        self.remaining = (self.remaining - STEP).max(0.0);
        let prev_gear = self.gear;
        let upshift = shifting && prev_gear > 0 && gear > prev_gear;
        let downshift = gear > 0 && prev_gear > 0 && gear < prev_gear;
        self.gear = gear;
        let shift_pop_gain = if als.enabled { als.shift_pop_gain } else { 0.0 };
        if upshift {
            self.overrun = false;
            self.overrun_first_pop = false;
            self.burst_phase = BurstPhase::Idle;
            self.burst_pops_left = 0;
            self.burst_pop_index = 0;
            self.bed_bang_timer_s = 0.0;
            if turbo {
                self.start_voice(SHIFT_POP);
                let (shift_gain, shift_flame) = self.roll_shift_pop(rpm, redline_rpm, boost);
                self.shift_gain = shift_gain;
                self.shift_flame_intensity = shift_flame;
                self.gain = shift_gain;
                if (self.chatter & 1 == 0) && (self.load_level > 0.05 || self.high_revs) {
                    self.chatter = (self.chatter & !1).wrapping_add(2) | 1;
                    self.chatter_played = true;
                    self.load_level = 0.0;
                    self.high_revs = false;
                }
                self.voice_elapsed_s += STEP;
                return self.consume_voice_events(shift_pop_gain);
            }
            self.gain = 0;
            return ExhaustStep::default();
        }
        if throttle_open && !shifting {
            self.chatter &= !1;
            self.chatter_played = false;
            if self.sample != SHIFT_POP as u32 {
                self.overrun = false;
                self.remaining = 0.0;
                self.gain = 0;
            }
            if self.profile.overrun_style == OverrunStyle::OrganicSubtleBursts {
                self.burst_phase = BurstPhase::Idle;
                self.burst_pops_left = 0;
                self.burst_pop_index = 0;
            }
            if self.profile.overrun_style == OverrunStyle::ContinuousBed {
                self.bed_bang_timer_s = 0.0;
            }
        }
        // The ignition cut used by the Rust gearbox is not a lift of the pedal.
        if shifting || (self.sample == SHIFT_POP as u32 && self.remaining > 0.0) {
            if self.sample != SHIFT_POP as u32 {
                self.remaining = 0.0;
            }
            self.gain = if self.remaining > 0.0 {
                self.shift_gain
            } else {
                0
            };
            if throttle_open && !shifting {
                self.load_level = (self.load_level + 0.35 * STEP / EXHAUST_TICK).min(1.0);
                self.higher_gear |= gear >= 1;
                self.high_revs |= revs > 3_400.0;
            }
            if self.remaining > 0.0 {
                self.voice_elapsed_s += STEP;
                return self.consume_voice_events(shift_pop_gain);
            }
            return ExhaustStep::default();
        }
        if !turbo {
            self.gain = 0;
            return ExhaustStep::default();
        }
        let (high_rpm, low_rpm) = if gear == 0 {
            (
                (als.cutoff_rpm + 200.0).min(3_000.0),
                (als.cutoff_rpm - 200.0).max(2_000.0),
            )
        } else {
            (als.trigger_rpm, als.cutoff_rpm)
        };
        let step = match self.profile.overrun_style {
            OverrunStyle::OrganicSubtleBursts => self.step_organic_subtle_overrun(
                rpm,
                redline_rpm,
                high_rpm,
                low_rpm,
                throttle_open,
                downshift,
                boost,
                als,
            ),
            OverrunStyle::ContinuousBed => self.step_continuous_bed_overrun(
                rpm,
                redline_rpm,
                high_rpm,
                low_rpm,
                throttle_open,
                downshift,
                boost,
                als,
            ),
            OverrunStyle::LegacyLoop => self.step_legacy_overrun(
                rpm,
                high_rpm,
                low_rpm,
                throttle_open,
                boost,
                als,
                shift_pop_gain,
            ),
        };

        // Trigger the dump valve / turbo flutter immediately on lift-off with
        // no 400 ms decay lag, and cut it cleanly as soon as throttle reopens.
        if throttle_open {
            self.higher_gear |= gear >= 1;
            self.high_revs |= revs > 3_400.0;
            self.load_level = (self.load_level + 0.35 * STEP / EXHAUST_TICK).min(1.0);
            self.chatter_played = false;
            self.chatter &= !1;
        } else if self.higher_gear && self.high_revs && self.load_level > 0.05 && !self.chatter_played
        {
            self.chatter = (self.chatter & !1).wrapping_add(2) | 1;
            self.chatter_played = true;
            self.load_level = 0.0;
            self.higher_gear = false;
            self.high_revs = false;
        }
        step
    }

    #[allow(clippy::too_many_arguments)]
    fn step_legacy_overrun(
        &mut self,
        rpm: f32,
        high_rpm: f32,
        low_rpm: f32,
        throttle_open: bool,
        boost: f32,
        als: ResolvedAntiLag,
        shift_pop_gain: f32,
    ) -> ExhaustStep {
        let quiet_rpm = low_rpm + 700.0;
        self.timer -= STEP;
        if self.timer <= 0.0 {
            self.quiet = !self.quiet && rpm < quiet_rpm;
            self.timer = if self.quiet {
                0.10
            } else {
                (5 + next_rand(&mut self.rng) % 10) as f32 * 0.01
            };
        }

        if self.overrun {
            self.overrun = rpm >= low_rpm && !throttle_open;
        } else if !throttle_open
            && rpm > high_rpm
            && (self.load_level > 0.05 || boost > 0.15 || rpm > high_rpm + 1_300.0)
        {
            self.overrun = true;
            self.overrun_first_pop = true;
            self.quiet = false;
            self.overrun_gap = 0.0;
            self.overrun_gain = 255;
            self.timer = (10 + next_rand(&mut self.rng) % 10) as f32 * 0.01;
        }
        if self.overrun && !self.quiet && self.remaining == 0.0 {
            self.overrun_gap = (self.overrun_gap - STEP).max(0.0);
            if self.overrun_gap <= 0.0 {
                let mut idx = (next_rand(&mut self.rng) % SHIFT_POP as u32) as usize;
                if SHIFT_POP > 1 && idx as u32 == self.last_overrun_sample {
                    idx = (idx
                        + 1
                        + (next_rand(&mut self.rng) % (SHIFT_POP as u32 - 1)) as usize)
                        % SHIFT_POP;
                }
                self.last_overrun_sample = idx as u32;
                let first_pop = self.overrun_first_pop;
                self.overrun_first_pop = false;
                self.overrun_gain = if first_pop {
                    255
                } else {
                    (105 + (next_rand(&mut self.rng) % 151)) as u8
                };
                self.start_voice(idx);
                // Bimodal irregular timing: tight staccato cluster or organic pause,
                // adapted smoothly for shorter dry-bang banks (e.g. Impreza).
                let raw_gap = if next_rand(&mut self.rng) % 100 < 45 {
                    (25 + next_rand(&mut self.rng) % 70) as f32 * 0.001
                } else {
                    (110 + next_rand(&mut self.rng) % 170) as f32 * 0.001
                };
                self.overrun_gap = raw_gap * self.overrun_gap_scale;
            }
        }
        if !self.overrun && !throttle_open {
            self.remaining = 0.0;
        }
        self.gain = if self.remaining > 0.0 && (!self.overrun || !self.quiet) {
            self.overrun_gain
        } else {
            0
        };
        let mut step = if self.remaining > 0.0 {
            self.voice_elapsed_s += STEP;
            self.consume_voice_events(shift_pop_gain)
        } else {
            ExhaustStep::default()
        };
        if !als.enabled {
            step.als_impulse = 0.0;
        }
        step
    }

    #[allow(clippy::too_many_arguments)]
    fn step_continuous_bed_overrun(
        &mut self,
        rpm: f32,
        redline_rpm: f32,
        high_rpm: f32,
        low_rpm: f32,
        throttle_open: bool,
        downshift: bool,
        boost: f32,
        als: ResolvedAntiLag,
    ) -> ExhaustStep {
        if throttle_open {
            return ExhaustStep::default();
        }
        if downshift && self.overrun {
            self.bed_bang_timer_s = self.bed_bang_timer_s.min(0.015);
        }
        if self.overrun {
            if rpm < low_rpm {
                self.overrun = false;
                self.gain = 0;
                self.bed_bang_timer_s = 0.0;
                return ExhaustStep::default();
            }
        } else if rpm > high_rpm
            && (self.load_level > 0.05 || boost > 0.15 || rpm > high_rpm + 1_300.0)
        {
            self.overrun = true;
            self.sample = 0;
            self.sequence = self.sequence.wrapping_add(1);
            self.bed_bang_timer_s = 0.0;
        } else {
            self.gain = 0;
            return ExhaustStep::default();
        }

        let rpm_frac = ((rpm - low_rpm) / (redline_rpm - low_rpm).max(1_000.0)).clamp(0.0, 1.0);
        let target_norm = 0.78 + 0.22 * rpm_frac.sqrt();
        self.gain = (target_norm * 255.0).round().clamp(180.0, 255.0) as u8;

        self.bed_bang_timer_s -= STEP;
        let mut step = ExhaustStep::default();
        while self.bed_bang_timer_s <= 0.0 {
            let base_gap =
                (0.050 + 0.032 * rand_unit(&mut self.rng)) * (1.12 - 0.24 * rpm_frac);
            self.bed_bang_timer_s += base_gap.max(STEP);
            let raw_int = (0.48 + 0.52 * rand_unit(&mut self.rng)) * (0.76 + 0.24 * rpm_frac);
            let flame_in = (raw_int * self.profile.overrun_flame_scale).clamp(0.0, 1.0);
            step.flash = step.flash.max(roll_flame(flame_in, false, &mut self.rng));
            if als.enabled {
                step.als_impulse += 0.25 * raw_int;
            }
        }
        step
    }

    #[allow(clippy::too_many_arguments)]
    fn step_organic_subtle_overrun(
        &mut self,
        rpm: f32,
        redline_rpm: f32,
        high_rpm: f32,
        low_rpm: f32,
        throttle_open: bool,
        downshift: bool,
        boost: f32,
        als: ResolvedAntiLag,
    ) -> ExhaustStep {
        if throttle_open {
            return ExhaustStep::default();
        }
        let rpm_frac = ((rpm - low_rpm) / (redline_rpm - low_rpm).max(1_000.0)).clamp(0.0, 1.0);

        // Downshifting wakes a fresh micro-burst almost immediately.
        if downshift
            && self.overrun
            && rpm > low_rpm + 250.0
            && self.burst_phase == BurstPhase::InterBurstPause
        {
            let reexcite = 0.025 + 0.045 * rand_unit(&mut self.rng);
            self.burst_timer_s = self.burst_timer_s.min(reexcite);
        }

        if self.overrun {
            if rpm < low_rpm {
                self.overrun = false;
                self.burst_phase = BurstPhase::Idle;
                self.burst_pops_left = 0;
                self.burst_pop_index = 0;
                self.gain = 0;
                return ExhaustStep::default();
            }
        } else if rpm > high_rpm
            && (self.load_level > 0.02 || boost > 0.08 || rpm > high_rpm + 600.0)
        {
            self.overrun = true;
            self.burst_phase = BurstPhase::LiftDelay;
            self.burst_timer_s = 0.020 + 0.040 * rand_unit(&mut self.rng);
            self.burst_pops_left = 0;
            self.burst_pop_index = 0;
            self.gain = 0;
        } else {
            self.gain = 0;
            return ExhaustStep::default();
        }

        self.burst_timer_s = (self.burst_timer_s - STEP).max(0.0);
        let mut step = ExhaustStep::default();

        match self.burst_phase {
            BurstPhase::Idle => {}
            BurstPhase::LiftDelay | BurstPhase::InterBurstPause => {
                if self.burst_timer_s <= 0.0 {
                    self.start_subtle_burst(rpm_frac);
                    step = self.fire_subtle_pop(rpm_frac, als);
                }
            }
            BurstPhase::InBurst => {
                if self.burst_timer_s <= 0.0 {
                    step = self.fire_subtle_pop(rpm_frac, als);
                }
            }
        }
        if als.enabled {
            // Quiet continuous Prodrive combustor/bypass sustain between audible micro-bursts.
            let sustain_rate = 1.2 + 1.0 * rpm_frac;
            step.als_impulse += sustain_rate * STEP;
        }
        step
    }

    fn start_subtle_burst(&mut self, rpm_frac: f32) {
        let r = rand_unit(&mut self.rng);
        let count = if rpm_frac < 0.20 {
            if r < 0.25 {
                1
            } else if r < 0.70 {
                2
            } else {
                3
            }
        } else if r < 0.22 {
            2
        } else if r < 0.60 {
            3
        } else if r < 0.88 {
            4
        } else {
            5
        };
        self.burst_pops_left = count;
        self.burst_pop_index = 0;
        self.burst_phase = BurstPhase::InBurst;
    }

    fn fire_subtle_pop(&mut self, rpm_frac: f32, als: ResolvedAntiLag) -> ExhaustStep {
        let rpm_fac = 0.74 + 0.26 * rpm_frac;
        let intra_contour = if self.burst_pop_index == 0 {
            0.88 + 0.12 * rand_unit(&mut self.rng)
        } else {
            0.82 + 0.18 * rand_unit(&mut self.rng)
        };
        let u1 = rand_unit(&mut self.rng);
        let u2 = rand_unit(&mut self.rng);
        let dyn_roll = 0.56 + 0.46 * (u1 * 0.55 + u2 * 0.45);
        let raw_gain = (rpm_fac * intra_contour * dyn_roll).clamp(0.45, 1.0);
        let gain_byte = (raw_gain * 255.0).round().clamp(115.0, 255.0) as u8;

        let chosen = self.pick_subtle_grain(gain_byte >= 180);
        self.grain_history = [chosen as u8, self.grain_history[0]];
        self.sample = encode_overrun_grain(chosen);
        self.sequence = self.sequence.wrapping_add(1);
        self.gain = gain_byte;

        let mut step = ExhaustStep::default();
        if als.enabled {
            step.als_impulse += 0.55 + 0.45 * raw_gain;
        }
        let flame_in = (raw_gain * self.profile.overrun_flame_scale).clamp(0.0, 1.0);
        step.flash = step.flash.max(roll_flame(flame_in, false, &mut self.rng));

        self.burst_pop_index = self.burst_pop_index.saturating_add(1);
        self.burst_pops_left = self.burst_pops_left.saturating_sub(1);
        if self.burst_pops_left > 0 {
            let gap_roll = rand_unit(&mut self.rng);
            let raw_gap = if gap_roll < 0.45 {
                0.045 + 0.040 * rand_unit(&mut self.rng)
            } else {
                let g1 = rand_unit(&mut self.rng);
                let g2 = rand_unit(&mut self.rng);
                0.090 + 0.075 * (0.5 * (g1 + g2))
            };
            let gap = raw_gap * (1.0 + 0.25 * (1.0 - rpm_frac));
            self.burst_timer_s = gap.clamp(0.040, 0.210);
            self.burst_phase = BurstPhase::InBurst;
        } else {
            self.burst_phase = BurstPhase::InterBurstPause;
            let p1 = rand_unit(&mut self.rng);
            let p2 = rand_unit(&mut self.rng);
            let base_pause = 0.18 + 0.24 * (0.60 * p1 + 0.40 * p2);
            self.burst_timer_s = (base_pause * (1.0 + 0.35 * (1.0 - rpm_frac))).clamp(0.16, 0.55);
        }
        step
    }

    fn pick_subtle_grain(&mut self, prefer_crisp: bool) -> usize {
        const CRISP: [usize; 3] = [1, 2, 4];
        let mut weights = [0u32; OVERRUN_GRAIN_COUNT];
        let mut total = 0u32;
        let crisp_w = if prefer_crisp { 65u32 } else { 30u32 };
        let soft_w = if prefer_crisp { 35u32 } else { 70u32 };
        for (g, slot) in weights.iter_mut().enumerate() {
            if u8::try_from(g).ok() == Some(self.grain_history[0])
                || u8::try_from(g).ok() == Some(self.grain_history[1])
            {
                continue;
            }
            let w = if CRISP.contains(&g) { crisp_w } else { soft_w };
            *slot = w;
            total += w;
        }
        if total == 0 {
            return (next_rand(&mut self.rng) as usize) % OVERRUN_GRAIN_COUNT;
        }
        let mut pick = next_rand(&mut self.rng) % total;
        for (g, &w) in weights.iter().enumerate() {
            if w == 0 {
                continue;
            }
            if pick < w {
                return g;
            }
            pick -= w;
        }
        0
    }

    fn start_voice(&mut self, sample: usize) {
        self.sample = sample as u32;
        self.sequence = self.sequence.wrapping_add(1);
        self.remaining = self.tracks[sample].duration_s;
        self.voice_elapsed_s = 0.0;
        self.next_event = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn synthetic_burst(len: usize, impulses: &[(f32, f32)], sample_rate: f32) -> Vec<f32> {
        let mut out = vec![0.0_f32; len];
        let mut rng = 0x1234_5678_u32;
        for &(time_s, amp) in impulses {
            let start = (time_s * sample_rate).round() as usize;
            let decay_len = (0.018 * sample_rate) as usize;
            for k in 0..decay_len {
                let idx = start + k;
                if idx >= len {
                    break;
                }
                rng ^= rng << 13;
                rng ^= rng >> 17;
                rng ^= rng << 5;
                let noise = (rng as i32 as f32 / i32::MAX as f32).clamp(-1.0, 1.0);
                let t = k as f32 / sample_rate;
                out[idx] += amp * noise * (-160.0 * t).exp();
            }
        }
        out
    }

    #[test]
    fn analyze_bank_detects_multi_pop_timecodes_and_normalizes_intensity() {
        let sr = PLAYBACK_HZ;
        let det1 = synthetic_burst(22_050, &[(0.10, 0.35), (0.35, 0.85), (0.65, 0.55)], sr);
        let det2 = synthetic_burst(11_025, &[(0.20, 0.25)], sr);
        let silent = vec![0.0_f32; 8_000];
        let det4 = synthetic_burst(15_000, &[(0.05, 0.60), (0.40, 0.95)], sr);
        let shift = synthetic_burst(1_200, &[(0.01, 0.80), (0.04, 0.40)], sr);

        let tracks = analyze_bank([&det1, &det2, &silent, &det4, &shift], sr);
        assert_eq!(tracks[0].events.len(), 3, "det1 events: {:?}", tracks[0].events);
        assert_eq!(tracks[1].events.len(), 1, "det2 events: {:?}", tracks[1].events);
        assert!(tracks[2].events.is_empty(), "silent track should have 0 events");
        assert_eq!(tracks[3].events.len(), 2, "det4 events: {:?}", tracks[3].events);
        assert_eq!(tracks[4].events.len(), 1, "shift_pop keeps single strongest peak");
        assert!((tracks[4].events[0].intensity - 1.0).abs() < 1e-5);

        // Verify attack timecodes are within ±12 ms of the injected impulses.
        for (ev, &expected_s) in tracks[0].events.iter().zip(&[0.10_f32, 0.35, 0.65]) {
            assert!(
                (ev.time_s - expected_s).abs() < 0.012,
                "expected {expected_s:.3}s, got {:.3}s",
                ev.time_s
            );
        }
        // Stronger impulse in det1 (0.85) must score higher than weaker (0.35).
        assert!(tracks[0].events[1].intensity > tracks[0].events[0].intensity * 1.8);
        // Bank-wide max is ~1.0 in det4 (0.95).
        assert!(tracks[3].events[1].intensity > 0.95);
        assert!(tracks[1].events[0].intensity < 0.40);
    }

    #[test]
    fn flame_probability_increases_monotonically_with_intensity() {
        use super::super::engine::{AntiLagMode, REDLINE_RPM};
        let als = AntiLagMode::ThrottleKick.defaults();
        let mut exhaust_low = Exhaust::from_tracks(std::array::from_fn(|_| DetonationTrack {
            duration_s: 0.1,
            events: vec![DetonationEvent {
                time_s: 0.0,
                intensity: 0.25,
            }],
        }));
        let mut exhaust_high = Exhaust::from_tracks(std::array::from_fn(|_| DetonationTrack {
            duration_s: 0.1,
            events: vec![DetonationEvent {
                time_s: 0.0,
                intensity: 0.95,
            }],
        }));
        let mut low_hits = 0usize;
        let mut high_hits = 0usize;
        for _ in 0..400 {
            if exhaust_low
                .step_launch_als(true, 4_200.0, REDLINE_RPM, true, 0.7, als)
                .flash
                > 0
            {
                low_hits += 1;
            }
            let _ = exhaust_low.step_launch_als(false, 4_200.0, REDLINE_RPM, true, 0.7, als);
            if exhaust_high
                .step_launch_als(true, 4_200.0, REDLINE_RPM, true, 0.7, als)
                .flash
                > 0
            {
                high_hits += 1;
            }
            let _ = exhaust_high.step_launch_als(false, 4_200.0, REDLINE_RPM, true, 0.7, als);
        }
        assert!(
            high_hits > low_hits * 3,
            "expected high intensity ({high_hits}) >> low intensity ({low_hits})"
        );
    }

    #[test]
    fn flame_intensity_correlates_with_sound_and_varies_stochastically() {
        const N: usize = 600;
        let sample_stats = |s: f32| {
            let mut rng = DEFAULT_RNG_SEED;
            let mut sum = 0.0_f32;
            let mut min = f32::INFINITY;
            let mut max = f32::NEG_INFINITY;
            let mut flares = 0usize;
            for _ in 0..N {
                let v = sample_flame_intensity(s, false, &mut rng);
                sum += v;
                min = min.min(v);
                max = max.max(v);
                if v >= 0.82 {
                    flares += 1;
                }
            }
            (sum / N as f32, min, max, flares)
        };
        let (mean_low, _, _, low_flares) = sample_stats(0.25);
        let (mean_mid, min_mid, max_mid, _) = sample_stats(0.60);
        let (mean_high, _, _, high_flares) = sample_stats(0.95);
        assert!(
            mean_mid > mean_low + 0.12,
            "expected mean_mid ({mean_mid:.3}) > mean_low ({mean_low:.3}) + 0.12"
        );
        assert!(
            mean_high > mean_mid + 0.12,
            "expected mean_high ({mean_high:.3}) > mean_mid ({mean_mid:.3}) + 0.12"
        );
        assert!(
            max_mid - min_mid > 0.45,
            "expected stochastic spread > 0.45 for mid intensity, got {min_mid:.3}..{max_mid:.3}"
        );
        assert_eq!(low_flares, 0, "quiet pops should never trigger rare powerful flares");
        assert!(
            (20..=160).contains(&high_flares),
            "expected rare powerful flares at s=0.95 to be in 20..=160 out of {N}, got {high_flares}"
        );
    }

    #[test]
    fn repeats_detonations_on_overrun_and_clears_them_on_reset() {
        let mut exhaust = Exhaust::new([0.25; 5]);
        exhaust.gear = 3;
        exhaust.step(7_000.0, 3, true, false, true);
        assert_eq!(exhaust.audio_command() as u8, 0);
        let _ = exhaust.step(7_000.0, 3, false, false, true);
        assert_eq!(exhaust.audio_command() as u8, 255);
        for _ in 0..120 {
            let _ = exhaust.step(5_200.0, 3, false, false, true);
        }
        assert!(exhaust.sequence >= 3);
        assert_eq!(exhaust.chatter & 1, 1);
        // Inside the rally ALS band (4100 -> 2700 RPM), overrun remains armed at 3000 RPM.
        exhaust.step(3_000.0, 3, false, false, true);
        assert!(exhaust.overrun);
        // Below the cutoff RPM, overrun disarms and cuts audio gain cleanly.
        exhaust.step(2_400.0, 3, false, false, true);
        assert!(!exhaust.overrun);
        assert_eq!(exhaust.audio_command() as u8, 0);
        exhaust.reset();
        assert_eq!(exhaust.chatter & 1, 0);
        assert_eq!(exhaust.audio_command() as u8, 0);
        assert!(!exhaust.launch_active);
    }

    #[test]
    fn muted_overrun_voice_never_triggers_flames() {
        let mut exhaust = Exhaust::from_tracks(std::array::from_fn(|_| DetonationTrack {
            duration_s: 0.25,
            events: vec![DetonationEvent {
                time_s: 0.05,
                intensity: 1.0,
            }],
        }));
        exhaust.gear = 3;
        exhaust.overrun = true;
        exhaust.quiet = true;
        exhaust.timer = 1.0;
        exhaust.sample = 0;
        exhaust.remaining = 0.25;
        exhaust.voice_elapsed_s = 0.0;
        exhaust.next_event = 0;
        let mut hits = 0usize;
        for _ in 0..20 {
            let s = exhaust.step(3_500.0, 3, false, false, true);
            if s.flash > 0 {
                hits += 1;
            }
            assert_eq!(s.als_impulse, 0.0, "muted voice must not emit ALS impulse");
        }
        assert_eq!(hits, 0);
    }

    #[test]
    fn upshift_plays_only_one_pop_through_the_ignition_cut() {
        let mut exhaust = Exhaust::new([0.05; 5]);
        exhaust.step(7_000.0, 1, true, false, true);
        let _ = exhaust.step(7_000.0, 2, false, true, true);
        assert_eq!(exhaust.sample, SHIFT_POP as u32);
        assert_eq!(exhaust.gain, 255);
        for _ in 0..14 {
            assert_eq!(exhaust.step(6_500.0, 2, false, true, true).flash, 0);
        }
        exhaust.step(6_500.0, 2, true, false, true);
        assert_eq!(exhaust.sequence, 1);
        assert_eq!(exhaust.chatter & 1, 0);
        assert!(exhaust.chatter >= 2);
        assert_eq!(exhaust.gain, 0);
    }

    #[test]
    fn turbo_chatter_triggers_immediately_on_liftoff_and_cuts_on_throttle() {
        let mut exhaust = Exhaust::new([0.25; 5]);
        // Brief throttle in 2nd above 3400 RPM arms turbo dump valve.
        for _ in 0..4 {
            exhaust.step(5_500.0, 2, true, false, true);
        }
        assert_eq!(exhaust.chatter & 1, 0);
        // Immediate lift-off triggers chatter on the very first physics step (0 ms lag).
        exhaust.step(5_400.0, 2, false, false, true);
        assert_eq!(exhaust.chatter & 1, 1);
        let seq = exhaust.chatter >> 1;
        // Reopening throttle clears bit 0 without losing the counter so audio fades out smoothly.
        exhaust.step(5_200.0, 2, true, false, true);
        assert_eq!(exhaust.chatter & 1, 0);
        assert_eq!(exhaust.chatter >> 1, seq);
        // Quick upshift under load fires the opening dump-valve bip during the cut.
        for _ in 0..4 {
            exhaust.step(6_500.0, 2, true, false, true);
        }
        exhaust.step(6_500.0, 3, false, true, true);
        assert_eq!(exhaust.chatter & 1, 1);
        assert_eq!(exhaust.sample, SHIFT_POP as u32);
    }

    #[test]
    fn overrun_pops_cut_immediately_when_throttle_reopens() {
        let mut exhaust = Exhaust::new([0.25; 5]);
        exhaust.step(6_500.0, 3, true, false, true);
        exhaust.step(6_500.0, 3, false, false, true);
        assert!(exhaust.overrun);
        assert!(exhaust.audio_command() as u8 > 0);
        // Reapplying throttle cancels any ongoing overrun detonation immediately.
        exhaust.step(6_400.0, 3, true, false, true);
        assert!(!exhaust.overrun);
        assert_eq!(exhaust.remaining, 0.0);
        assert_eq!(exhaust.audio_command() as u8, 0);
    }

    #[test]
    fn naturally_aspirated_upshift_produces_no_shift_pop_or_flame() {
        let mut exhaust = Exhaust::new([0.25; 5]);
        for _ in 0..4 {
            assert_eq!(exhaust.step(6_500.0, 2, true, false, false), ExhaustStep::default());
        }
        let step = exhaust.step(6_500.0, 3, false, true, false);
        assert_eq!(step, ExhaustStep::default());
        assert_eq!(exhaust.gain, 0);
        assert_eq!(exhaust.sequence, 0);
        assert_eq!(exhaust.chatter & 1, 0);
    }

    #[test]
    fn als_impulse_is_deterministic_and_scales_with_detonation_intensity() {
        let tracks: [DetonationTrack; 5] = [
            DetonationTrack {
                duration_s: 0.25,
                events: vec![DetonationEvent {
                    time_s: 0.0,
                    intensity: 0.25,
                }],
            },
            DetonationTrack {
                duration_s: 0.25,
                events: vec![DetonationEvent {
                    time_s: 0.0,
                    intensity: 0.95,
                }],
            },
            DetonationTrack::default(),
            DetonationTrack::default(),
            DetonationTrack::default(),
        ];
        let mut ex = Exhaust::from_tracks(tracks);
        ex.start_voice(0);
        ex.gain = 255;
        ex.voice_elapsed_s = 0.01;
        let s_low = ex.consume_voice_events(0.55);

        ex.start_voice(1);
        ex.gain = 255;
        ex.voice_elapsed_s = 0.01;
        let s_high = ex.consume_voice_events(0.55);

        assert!(s_low.als_impulse > 0.0, "even quiet pop must emit deterministic ALS impulse");
        assert!(
            s_high.als_impulse > s_low.als_impulse * 3.0,
            "high ({:.3}) should exceed 3x low ({:.3})",
            s_high.als_impulse,
            s_low.als_impulse
        );
    }

    #[test]
    fn diegetic_als_balances_206_and_impreza_style_banks() {
        use super::super::engine::{Engine, EngineSpec, RPM_PER_RADIAN};
        // Representative 206 bank: longer multi-pop tracks (0.62..0.99 s, 8..12 pops).
        let p206_tracks: [DetonationTrack; 5] = [
            DetonationTrack {
                duration_s: 0.69,
                events: vec![
                    DetonationEvent { time_s: 0.00, intensity: 0.30 },
                    DetonationEvent { time_s: 0.07, intensity: 0.26 },
                    DetonationEvent { time_s: 0.12, intensity: 0.70 },
                    DetonationEvent { time_s: 0.22, intensity: 0.49 },
                    DetonationEvent { time_s: 0.30, intensity: 0.40 },
                    DetonationEvent { time_s: 0.38, intensity: 0.66 },
                    DetonationEvent { time_s: 0.46, intensity: 0.71 },
                    DetonationEvent { time_s: 0.54, intensity: 0.40 },
                    DetonationEvent { time_s: 0.58, intensity: 0.48 },
                    DetonationEvent { time_s: 0.63, intensity: 0.45 },
                ],
            },
            DetonationTrack {
                duration_s: 0.99,
                events: vec![
                    DetonationEvent { time_s: 0.02, intensity: 0.93 },
                    DetonationEvent { time_s: 0.15, intensity: 0.82 },
                    DetonationEvent { time_s: 0.19, intensity: 0.77 },
                    DetonationEvent { time_s: 0.26, intensity: 0.33 },
                    DetonationEvent { time_s: 0.35, intensity: 1.00 },
                    DetonationEvent { time_s: 0.43, intensity: 0.51 },
                    DetonationEvent { time_s: 0.51, intensity: 0.83 },
                    DetonationEvent { time_s: 0.63, intensity: 0.71 },
                    DetonationEvent { time_s: 0.74, intensity: 0.77 },
                    DetonationEvent { time_s: 0.79, intensity: 0.29 },
                    DetonationEvent { time_s: 0.84, intensity: 0.40 },
                    DetonationEvent { time_s: 0.88, intensity: 0.33 },
                ],
            },
            DetonationTrack {
                duration_s: 0.62,
                events: vec![
                    DetonationEvent { time_s: 0.02, intensity: 0.78 },
                    DetonationEvent { time_s: 0.12, intensity: 0.70 },
                    DetonationEvent { time_s: 0.16, intensity: 0.63 },
                    DetonationEvent { time_s: 0.22, intensity: 0.38 },
                    DetonationEvent { time_s: 0.29, intensity: 0.45 },
                    DetonationEvent { time_s: 0.33, intensity: 0.33 },
                    DetonationEvent { time_s: 0.46, intensity: 0.93 },
                    DetonationEvent { time_s: 0.55, intensity: 0.55 },
                ],
            },
            DetonationTrack {
                duration_s: 0.87,
                events: vec![
                    DetonationEvent { time_s: 0.01, intensity: 0.67 },
                    DetonationEvent { time_s: 0.15, intensity: 0.70 },
                    DetonationEvent { time_s: 0.22, intensity: 0.26 },
                    DetonationEvent { time_s: 0.26, intensity: 0.17 },
                    DetonationEvent { time_s: 0.31, intensity: 0.22 },
                    DetonationEvent { time_s: 0.35, intensity: 0.30 },
                    DetonationEvent { time_s: 0.39, intensity: 0.25 },
                    DetonationEvent { time_s: 0.43, intensity: 0.33 },
                    DetonationEvent { time_s: 0.51, intensity: 0.69 },
                    DetonationEvent { time_s: 0.63, intensity: 0.30 },
                    DetonationEvent { time_s: 0.68, intensity: 0.74 },
                ],
            },
            DetonationTrack {
                duration_s: 0.054,
                events: vec![DetonationEvent { time_s: 0.002, intensity: 1.0 }],
            },
        ];
        // Representative Impreza bank: shorter dry bangs (0.18..0.39 s, 1..3 bangs).
        let imp_tracks: [DetonationTrack; 5] = [
            DetonationTrack {
                duration_s: 0.184,
                events: vec![
                    DetonationEvent { time_s: 0.000, intensity: 0.08 },
                    DetonationEvent { time_s: 0.038, intensity: 0.35 },
                ],
            },
            DetonationTrack {
                duration_s: 0.220,
                events: vec![DetonationEvent { time_s: 0.024, intensity: 1.00 }],
            },
            DetonationTrack {
                duration_s: 0.392,
                events: vec![
                    DetonationEvent { time_s: 0.000, intensity: 0.36 },
                    DetonationEvent { time_s: 0.194, intensity: 0.14 },
                ],
            },
            DetonationTrack {
                duration_s: 0.236,
                events: vec![
                    DetonationEvent { time_s: 0.000, intensity: 0.26 },
                    DetonationEvent { time_s: 0.066, intensity: 0.95 },
                    DetonationEvent { time_s: 0.116, intensity: 0.25 },
                ],
            },
            DetonationTrack {
                duration_s: 0.054,
                events: vec![DetonationEvent { time_s: 0.010, intensity: 1.0 }],
            },
        ];

        let sim_avg_boost = |tracks: [DetonationTrack; 5]| {
            let mut ex = Exhaust::from_tracks(tracks);
            let mut eng = Engine::new(EngineSpec::default());
            eng.spin = 6_000.0 / RPM_PER_RADIAN;
            eng.boost = 0.95;
            // Arm load_level before lifting off.
            for _ in 0..4 {
                let _ = ex.step_als(6_000.0, 7_650.0, 3, true, false, true, eng.boost, eng.spec.resolved_anti_lag());
            }
            let mut sum = 0.0_f32;
            let mut count = 0usize;
            for tick in 0..216 {
                let t = tick as f32 / 216.0;
                let rpm = 6_000.0 - 2_200.0 * t;
                eng.spin = rpm / RPM_PER_RADIAN;
                eng.step(0.0, false, None);
                let step = ex.step_als(rpm, 7_650.0, 3, false, false, true, eng.boost, eng.spec.resolved_anti_lag());
                eng.inject_als_impulse(step.als_impulse);
                if tick >= 48 {
                    sum += eng.boost;
                    count += 1;
                }
            }
            sum / count as f32
        };

        let avg_206 = sim_avg_boost(p206_tracks);
        let avg_imp = sim_avg_boost(imp_tracks);
        assert!(avg_206 > 0.35, "206 avg boost too low: {avg_206:.3}");
        assert!(avg_imp > 0.30, "Impreza avg boost too low: {avg_imp:.3}");
        assert!(
            (avg_206 - avg_imp).abs() < 0.25,
            "206 ({avg_206:.3}) and Impreza ({avg_imp:.3}) should be balanced"
        );
    }

    #[test]
    #[ignore = "requiert les données de l’installation PC"]
    fn pc_206_backfire_tracks_detect_multi_pop_timecodes() -> crate::Result<()> {
        let game = crate::frontend::default_game().ok_or("Installation PC introuvable")?;
        let data = crate::decode(&game.join("Sounds/Car/206.bfl"))?;
        let entries = crate::archive(&data)?;
        let load_pcm = |name: &str| -> crate::Result<Vec<f32>> {
            let wav = entries.get(name).ok_or_else(|| format!("{name} absent"))?;
            let data_pos = wav
                .windows(4)
                .position(|w| w == b"data")
                .ok_or("bloc data WAV absent")?;
            let size = u32::from_le_bytes(wav[data_pos + 4..data_pos + 8].try_into().unwrap()) as usize;
            let bytes = &wav[data_pos + 8..data_pos + 8 + size];
            Ok(bytes
                .chunks_exact(2)
                .map(|b| f32::from(i16::from_le_bytes([b[0], b[1]])) / 32_768.0)
                .collect())
        };
        let det1 = load_pcm("det1.wav")?;
        let det2 = load_pcm("det2.wav")?;
        let det3 = load_pcm("det3.wav")?;
        let det4 = load_pcm("det4.wav")?;
        let mut shift = det2[309..1_500].to_vec();
        let len = shift.len();
        for (i, s) in shift.iter_mut().enumerate() {
            let attack = (i as f32 / 66.0).min(1.0);
            let release = ((len - 1 - i) as f32 / 264.0).min(1.0);
            *s *= attack * release;
        }
        let tracks = analyze_bank([&det1, &det2, &det3, &det4, &shift], PLAYBACK_HZ);
        let names = ["det1.wav", "det2.wav", "det3.wav", "det4.wav", "shift_pop"];
        for (i, (name, track)) in names.iter().zip(&tracks).enumerate() {
            println!(
                "{name} ({:.1} ms): {} explosions",
                track.duration_s * 1000.0,
                track.events.len()
            );
            for ev in &track.events {
                let p = flame_probability(ev.intensity, i == SHIFT_POP);
                println!(
                    "  t={:6.1} ms | intensite={:.2} | P(flamme)={:4.0}%",
                    ev.time_s * 1000.0,
                    ev.intensity,
                    p * 100.0
                );
            }
        }
        for i in 0..SHIFT_POP {
            assert!(
                tracks[i].events.len() >= 3,
                "{} : trop peu de detonations ({})",
                names[i],
                tracks[i].events.len()
            );
        }
        assert_eq!(tracks[SHIFT_POP].events.len(), 1);
        assert!(tracks[SHIFT_POP].events[0].time_s <= 0.020);
        Ok(())
    }

    #[test]
    fn peugeot_206_shift_pops_have_wide_power_spread_and_higher_mean() {
        use super::super::engine::EngineSpec;
        let profile = BackfireProfile::peugeot_206();
        let make_tracks = || {
            std::array::from_fn(|_| DetonationTrack {
                duration_s: 0.054,
                events: vec![DetonationEvent {
                    time_s: 0.0,
                    intensity: 1.0,
                }],
            })
        };
        let als = EngineSpec::default().resolved_anti_lag();
        let mut ex = Exhaust::from_tracks_with_profile(make_tracks(), profile);
        let mut spls = Vec::with_capacity(400);
        for _ in 0..400 {
            ex.gear = 2;
            let _ = ex.step_als(6_800.0, 7_650.0, 3, false, true, true, 0.95, als);
            let rel = f32::from(ex.gain) / 255.0;
            let spl = profile.shift_max_spl_db + 20.0 * rel.log10();
            spls.push(spl);
            ex.remaining = 0.0;
            ex.sample = 0;
        }
        let min_spl = spls.iter().copied().fold(f32::INFINITY, f32::min);
        let max_spl = spls.iter().copied().fold(f32::NEG_INFINITY, f32::max);
        let mean_spl = spls.iter().sum::<f32>() / spls.len() as f32;
        let weak_count = spls.iter().filter(|&&v| v < 129.0).count();
        let strong_count = spls.iter().filter(|&&v| v > 137.0).count();
        assert!(min_spl <= 123.5, "min_spl={min_spl:.2} should drop <= 123.5 dB");
        assert!(max_spl >= 139.5, "max_spl={max_spl:.2} should reach >= 139.5 dB");
        assert!(
            max_spl - min_spl >= 16.0,
            "spread={:.2} should be >= 16.0 dB",
            max_spl - min_spl
        );
        assert!(
            mean_spl > 132.5,
            "mean_spl={mean_spl:.2} should exceed 132.5 dB (old fixed 131.0 dB)"
        );
        assert!(weak_count >= 40, "expected >= 40 weak pops (<129 dB), got {weak_count}");
        assert!(
            strong_count >= 80,
            "expected >= 80 strong pops (>137 dB), got {strong_count}"
        );

        let mut ex_low = Exhaust::from_tracks_with_profile(make_tracks(), profile);
        let mut low_sum = 0.0_f32;
        for _ in 0..400 {
            ex_low.gear = 1;
            let _ = ex_low.step_als(3_200.0, 7_650.0, 2, false, true, true, 0.15, als);
            let rel = f32::from(ex_low.gain) / 255.0;
            low_sum += profile.shift_max_spl_db + 20.0 * rel.log10();
            ex_low.remaining = 0.0;
            ex_low.sample = 0;
        }
        let low_mean = low_sum / 400.0;
        assert!(
            low_mean < mean_spl - 1.5,
            "low-load mean ({low_mean:.2} dB) should be softer than full-load ({mean_spl:.2} dB)"
        );
    }

    #[test]
    fn exhaust_reset_preserves_backfire_profile() {
        for profile in [
            BackfireProfile::peugeot_206(),
            BackfireProfile::subaru_impreza(),
            BackfireProfile::lancer_evo(),
        ] {
            let mut ex = Exhaust::from_tracks_with_profile(
                std::array::from_fn(|_| DetonationTrack {
                    duration_s: 0.054,
                    events: vec![DetonationEvent {
                        time_s: 0.0,
                        intensity: 1.0,
                    }],
                }),
                profile,
            );
            ex.overrun = true;
            ex.burst_phase = BurstPhase::InBurst;
            ex.burst_pops_left = 3;
            ex.bed_bang_timer_s = 0.04;
            ex.reset();
            assert_eq!(ex.profile, profile);
            assert_eq!(ex.shift_gain, 255);
            assert!(!ex.overrun);
            assert_eq!(ex.burst_phase, BurstPhase::Idle);
            assert_eq!(ex.burst_pops_left, 0);
            assert_eq!(ex.bed_bang_timer_s, 0.0);
        }
    }

    #[test]
    fn lancer_continuous_bed_sustains_seamless_overrun_without_quiet_gaps() {
        use super::super::engine::{Engine, EngineSpec, RPM_PER_RADIAN};
        let car_json: serde_json::Value =
            serde_json::from_str(include_str!("../../cars/lancer/car.json")).unwrap();
        let spec: EngineSpec = serde_json::from_value(car_json["engine"].clone()).unwrap();
        spec.validate().unwrap();
        let als = spec.resolved_anti_lag();

        let tracks: [DetonationTrack; 5] = std::array::from_fn(|_| DetonationTrack {
            duration_s: 0.78,
            events: vec![DetonationEvent {
                time_s: 0.0,
                intensity: 1.0,
            }],
        });
        let mut ex = Exhaust::from_tracks_with_profile(tracks.clone(), BackfireProfile::lancer_evo());
        let mut eng = Engine::new(spec);
        eng.spin = 6_500.0 / RPM_PER_RADIAN;
        eng.boost = 0.90;
        for _ in 0..30 {
            let _ = ex.step_als(6_500.0, spec.redline_rpm, 3, true, false, true, eng.boost, als);
        }

        let mut episode_seq = None;
        let mut flame_hits = 0usize;
        let mut boost_sum = 0.0_f32;
        let mut boost_count = 0usize;
        let mut min_gain = u8::MAX;
        let mut max_gain = 0u8;

        // 3.5 s sweep from 6500 down to 2600 RPM (above cutoff 2300 RPM).
        for tick in 0..420 {
            let rpm = 6_500.0 - 3_900.0 * (tick as f32 / 420.0);
            eng.spin = rpm / RPM_PER_RADIAN;
            eng.step(0.0, false, None);
            let step = ex.step_als(rpm, spec.redline_rpm, 3, false, false, true, eng.boost, als);
            eng.inject_als_impulse(step.als_impulse);

            assert!(ex.overrun, "tick {tick} rpm={rpm:.0}: ContinuousBed dropped overrun early");
            assert_eq!(ex.sample, 0, "ContinuousBed must keep sample=0 during episode");
            assert!(
                ex.gain >= 180,
                "tick {tick} rpm={rpm:.0}: expected smooth non-zero gain >= 180, got {}",
                ex.gain
            );
            let seq = ex.sequence;
            if let Some(expected_seq) = episode_seq {
                assert_eq!(seq, expected_seq, "ContinuousBed must keep constant episode seq");
            } else {
                episode_seq = Some(seq);
            }
            min_gain = min_gain.min(ex.gain);
            max_gain = max_gain.max(ex.gain);
            if step.flash > 0 {
                flame_hits += 1;
            }
            if tick >= 48 {
                boost_sum += eng.boost;
                boost_count += 1;
            }
        }
        let avg_boost = boost_sum / boost_count as f32;
        assert!(
            avg_boost > 0.45,
            "Lancer ContinuousBed must retain strong Fresh-Air boost, got {avg_boost:.3}"
        );
        assert!(flame_hits >= 15, "expected lively flame cadence, got {flame_hits}");
        assert!(
            max_gain > min_gain,
            "expected smooth gain taper with RPM ({min_gain}..{max_gain})"
        );

        // Downshift clamps bang timer for an immediate crackle accent.
        ex.bed_bang_timer_s = 0.080;
        let _ = ex.step_als(5_200.0, spec.redline_rpm, 2, false, false, true, eng.boost, als);
        assert!(ex.bed_bang_timer_s <= 0.015 + STEP);

        // Below cutoff_rpm -> disarms cleanly.
        let _ = ex.step_als(2_100.0, spec.redline_rpm, 2, false, false, true, eng.boost, als);
        assert!(!ex.overrun);
        assert_eq!(ex.gain, 0);

        // Throttle reopen -> cuts immediately.
        let _ = ex.step_als(5_000.0, spec.redline_rpm, 2, false, false, true, 0.4, als);
        assert!(ex.overrun && ex.gain >= 180);
        let _ = ex.step_als(5_000.0, spec.redline_rpm, 2, true, false, true, 0.4, als);
        assert!(!ex.overrun);
        assert_eq!(ex.gain, 0);

        // Launch control uses the same ContinuousBed episode seamlessly.
        let mut launch = Exhaust::from_tracks_with_profile(tracks, BackfireProfile::lancer_evo());
        let mut launch_seq = None;
        let mut launch_impulse = 0.0_f32;
        for _ in 0..240 {
            let s = launch.step_launch_als(true, 4_200.0, spec.redline_rpm, true, 0.7, als);
            launch_impulse += s.als_impulse;
            assert!(launch.overrun && launch.gain >= 180);
            if let Some(seq) = launch_seq {
                assert_eq!(launch.sequence, seq);
            } else {
                launch_seq = Some(launch.sequence);
            }
        }
        assert!(launch_impulse > 2.0);
        let _ = launch.step_launch_als(false, 4_200.0, spec.redline_rpm, true, 0.7, als);
        assert!(!launch.overrun && launch.gain == 0);
    }

    #[test]
    fn subaru_overrun_sustains_organic_random_microbursts_until_cutoff() {
        use super::super::engine::EngineSpec;
        let tracks: [DetonationTrack; 5] = std::array::from_fn(|_| DetonationTrack {
            duration_s: 0.20,
            events: vec![DetonationEvent {
                time_s: 0.0,
                intensity: 1.0,
            }],
        });
        let als = EngineSpec::default().resolved_anti_lag();

        let mut max_pause = 0.0_f32;
        let mut all_intra_gaps = Vec::new();
        let mut all_gains = Vec::new();
        let mut saw_burst = false;

        for seed_idx in 0..4_u64 {
            let mut ex =
                Exhaust::from_tracks_with_profile(tracks.clone(), BackfireProfile::subaru_impreza());
            ex.rng = DEFAULT_RNG_SEED
                .wrapping_add(seed_idx.wrapping_mul(0x9E37_79B9_7F4A_7C15).wrapping_add(1));
            // Warm up on full throttle in 3rd gear.
            for _ in 0..80 {
                let _ = ex.step_als(6_800.0, 7_500.0, 3, true, false, true, 0.90, als);
            }
            let mut last_seq = ex.sequence;
            let mut pop_times = Vec::new();
            let mut grains = Vec::new();
            // 8 s sustained coast off-throttle at 4500 RPM (960 ticks @ 120 Hz).
            for tick in 0..960 {
                let t = tick as f32 * STEP;
                let _ = ex.step_als(4_500.0, 7_500.0, 3, false, false, true, 0.30, als);
                if ex.sequence != last_seq {
                    last_seq = ex.sequence;
                    pop_times.push(t);
                    grains.push(decode_overrun_grain(ex.sample as usize));
                    all_gains.push(f32::from(ex.gain));
                }
            }
            let early_pops = pop_times.iter().filter(|&&t| t < 2.0).count();
            let late_pops = pop_times.iter().filter(|&&t| t >= 6.0).count();
            assert!(
                early_pops >= 2 && late_pops >= 2,
                "seed {seed_idx}: expected continuous ALS pops early ({early_pops}) and late ({late_pops})"
            );
            for w in pop_times.windows(2) {
                let dt = w[1] - w[0];
                if dt >= 0.16 {
                    max_pause = max_pause.max(dt);
                } else {
                    all_intra_gaps.push(dt);
                    saw_burst = true;
                }
            }
            // No immediate or 2-step grain repeats.
            for i in 1..grains.len() {
                assert_ne!(
                    grains[i],
                    grains[i - 1],
                    "seed {seed_idx}: immediate grain repeat at {i}"
                );
                if i >= 2 {
                    assert_ne!(
                        grains[i],
                        grains[i - 2],
                        "seed {seed_idx}: 2-step grain repeat at {i}"
                    );
                }
            }
            // Dropping RPM below cutoff immediately stops overrun.
            let _ = ex.step_als(2_100.0, 7_500.0, 3, false, false, true, 0.10, als);
            assert_eq!(ex.gain, 0, "dropping below cutoff_rpm must clear overrun gain");
            assert!(!ex.overrun);

            // Re-enter overrun and verify throttle reopen also stops immediately.
            let _ = ex.step_als(4_800.0, 7_500.0, 3, false, false, true, 0.30, als);
            assert!(ex.overrun);
            let _ = ex.step_als(4_800.0, 7_500.0, 3, true, false, true, 0.20, als);
            assert_eq!(ex.gain, 0, "throttle reopen must clear overrun gain");
            assert!(!ex.overrun);
        }

        assert!(saw_burst, "expected discrete intra-burst micro-clusters");
        assert!(
            max_pause >= 0.16,
            "expected brief inter-burst breaths >= 0.16 s, got {max_pause:.3}"
        );
        let min_gap = all_intra_gaps.iter().copied().fold(f32::INFINITY, f32::min);
        let max_gap = all_intra_gaps.iter().copied().fold(f32::NEG_INFINITY, f32::max);
        assert!(
            max_gap - min_gap >= 0.04,
            "expected organic variance in intra-burst gaps, got {min_gap:.3}..{max_gap:.3}"
        );
        let min_gain = all_gains.iter().copied().fold(f32::INFINITY, f32::min);
        let max_gain = all_gains.iter().copied().fold(f32::NEG_INFINITY, f32::max);
        let mean_gain = all_gains.iter().sum::<f32>() / all_gains.len().max(1) as f32;
        assert!(mean_gain < 225.0, "expected subtle mean gain < 225, got {mean_gain:.1}");
        assert!(
            max_gain - min_gain >= 25.0,
            "expected dynamic spread >= 25, got {min_gain:.1}..{max_gain:.1}"
        );
    }

    #[test]
    fn launch_uses_same_als_system_as_overrun_for_subaru_and_legacy() {
        use super::super::engine::AntiLagMode;
        let tracks: [DetonationTrack; 5] = std::array::from_fn(|_| DetonationTrack {
            duration_s: 0.20,
            events: vec![DetonationEvent {
                time_s: 0.0,
                intensity: 1.0,
            }],
        });
        let als_on = AntiLagMode::ThrottleKick.defaults();
        let als_off = AntiLagMode::Off.defaults();

        // Subaru: holding launch RPM runs the exact same continuous organic micro-bursts.
        let mut sub =
            Exhaust::from_tracks_with_profile(tracks.clone(), BackfireProfile::subaru_impreza());
        let mut last_seq = sub.sequence;
        let mut pop_times = Vec::new();
        let mut grains = Vec::new();
        let mut impulse_sum = 0.0_f32;
        for tick in 0..360 {
            let s = sub.step_launch_als(true, 4_118.0, 7_500.0, true, 0.7, als_on);
            impulse_sum += s.als_impulse;
            if sub.sequence != last_seq {
                last_seq = sub.sequence;
                pop_times.push(tick as f32 * STEP);
                grains.push(decode_overrun_grain(sub.sample as usize));
            }
        }
        let first_half = pop_times.iter().filter(|&&t| t < 1.5).count();
        let second_half = pop_times.iter().filter(|&&t| t >= 1.5).count();
        assert!(
            first_half >= 2 && second_half >= 2,
            "Subaru launch should sustain pops continuously (first={first_half}, second={second_half})"
        );
        assert!(impulse_sum > 1.0, "Subaru launch should retain mechanical ALS impulse");
        for i in 1..grains.len() {
            assert_ne!(grains[i], grains[i - 1], "no immediate grain repeat at launch");
            if i >= 2 {
                assert_ne!(grains[i], grains[i - 2], "no 2-step grain repeat at launch");
            }
        }
        let _ = sub.step_launch_als(false, 4_118.0, 7_500.0, true, 0.7, als_on);
        assert_eq!(sub.gain, 0);
        assert!(!sub.overrun);

        // ALS Off / NA: launch produces zero pops, flames, or ALS impulse.
        let mut na =
            Exhaust::from_tracks_with_profile(tracks.clone(), BackfireProfile::subaru_impreza());
        for _ in 0..120 {
            let s = na.step_launch_als(true, 4_200.0, 7_500.0, false, 0.0, als_off);
            assert_eq!(s, ExhaustStep::default());
            assert_eq!(na.gain, 0);
        }

        // LegacyLoop (206): launch triggers the unified legacy overrun scheduler and cuts cleanly.
        let mut leg = Exhaust::from_tracks_with_profile(tracks, BackfireProfile::peugeot_206());
        let leg_seq0 = leg.sequence;
        let _ = leg.step_launch_als(true, 4_200.0, 7_650.0, true, 0.7, als_on);
        assert!(leg.overrun);
        assert!(leg.sequence > leg_seq0);
        assert!(leg.gain > 0);
        let _ = leg.step_launch_als(false, 4_200.0, 7_650.0, true, 0.7, als_on);
        assert_eq!(leg.gain, 0);
        assert!(!leg.overrun);
    }

    #[test]
    fn subaru_downshift_during_decel_reexcites_subtle_burst() {
        use super::super::engine::EngineSpec;
        let tracks: [DetonationTrack; 5] = std::array::from_fn(|_| DetonationTrack {
            duration_s: 0.20,
            events: vec![DetonationEvent {
                time_s: 0.0,
                intensity: 1.0,
            }],
        });
        let als = EngineSpec::default().resolved_anti_lag();
        let mut ex = Exhaust::from_tracks_with_profile(tracks, BackfireProfile::subaru_impreza());
        for _ in 0..60 {
            let _ = ex.step_als(6_400.0, 7_500.0, 4, true, false, true, 0.85, als);
        }
        // Coast in 4th until initial burst enters InterBurstPause.
        let mut paused = false;
        for tick in 0..240 {
            let rpm = 6_400.0 - 1_500.0 * (tick as f32 / 240.0);
            let _ = ex.step_als(rpm, 7_500.0, 4, false, false, true, 0.25, als);
            if ex.overrun && ex.burst_phase == BurstPhase::InterBurstPause {
                paused = true;
                break;
            }
        }
        assert!(paused, "expected overrun to settle into InterBurstPause before downshift");
        let seq_before = ex.sequence;
        // Ensure a fresh long pause, then downshift 4 -> 3 jumping RPM to 5200.
        ex.burst_timer_s = 0.50;
        let _ = ex.step_als(5_200.0, 7_500.0, 3, false, false, true, 0.20, als);
        assert!(
            ex.burst_timer_s <= 0.075,
            "downshift should shorten inter-burst pause to <= 0.075 s, got {:.3}",
            ex.burst_timer_s
        );
        let mut refired = false;
        for tick in 0..12 {
            let rpm = 5_200.0 - 100.0 * (tick as f32 / 12.0);
            let _ = ex.step_als(rpm, 7_500.0, 3, false, false, true, 0.20, als);
            if ex.sequence != seq_before {
                refired = true;
                break;
            }
        }
        assert!(refired, "downshift during decel should trigger a fresh subtle burst within 100 ms");
    }

    #[test]
    fn subaru_overrun_flames_are_rare_and_quiet_pops_stay_flameless() {
        let profile = BackfireProfile::subaru_impreza();
        let mut rng = DEFAULT_RNG_SEED;
        // Quiet pop (raw_gain = 0.25): scaled intensity = 0.07 < 0.15 -> strictly flameless.
        for _ in 0..200 {
            let flame = roll_flame((0.25 * profile.overrun_flame_scale).clamp(0.0, 1.0), false, &mut rng);
            assert_eq!(flame, 0, "quiet Subaru overrun pops must stay flameless");
        }
        // Across realistic overrun raw gains (0.20..0.95), overall flame ratio stays rare (< 20%).
        let mut hits = 0usize;
        let trials = 600usize;
        for _ in 0..trials {
            let raw_gain = 0.20 + 0.75 * rand_unit(&mut rng);
            if roll_flame((raw_gain * profile.overrun_flame_scale).clamp(0.0, 1.0), false, &mut rng) > 0 {
                hits += 1;
            }
        }
        assert!(
            hits * 100 / trials < 20,
            "expected Subaru overrun flame ratio < 20%, got {hits}/{trials}"
        );
    }

    #[test]
    fn subaru_als_physics_retains_boost_with_subtle_bursts() {
        use super::super::engine::{Engine, EngineSpec, RPM_PER_RADIAN};
        let car_json: serde_json::Value =
            serde_json::from_str(include_str!("../../cars/impreza/car.json")).unwrap();
        let spec: EngineSpec = serde_json::from_value(car_json["engine"].clone()).unwrap();
        spec.validate().unwrap();
        let als = spec.resolved_anti_lag();

        let tracks: [DetonationTrack; 5] = std::array::from_fn(|_| DetonationTrack {
            duration_s: 0.20,
            events: vec![DetonationEvent {
                time_s: 0.0,
                intensity: 1.0,
            }],
        });
        let mut ex = Exhaust::from_tracks_with_profile(tracks, BackfireProfile::subaru_impreza());
        let mut eng = Engine::new(spec);
        eng.spin = 6_200.0 / RPM_PER_RADIAN;
        eng.boost = 0.92;
        for _ in 0..30 {
            let _ = ex.step_als(6_200.0, spec.redline_rpm, 3, true, false, true, eng.boost, als);
        }
        let mut sum = 0.0_f32;
        let mut count = 0usize;
        for tick in 0..240 {
            let rpm = 6_200.0 - 2_000.0 * (tick as f32 / 240.0);
            eng.spin = rpm / RPM_PER_RADIAN;
            eng.step(0.0, false, None);
            let step = ex.step_als(rpm, spec.redline_rpm, 3, false, false, true, eng.boost, als);
            eng.inject_als_impulse(step.als_impulse);
            if tick >= 48 {
                sum += eng.boost;
                count += 1;
            }
        }
        let avg_boost = sum / count as f32;
        assert!(
            avg_boost > 0.35,
            "Subaru subtle ALS must retain healthy boost, got avg_boost={avg_boost:.3}"
        );
    }
}
