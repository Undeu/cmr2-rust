use std::{f32::consts::TAU, sync::Arc};

use super::super::{calibration::spl_to_linear, wav::Pcm};
use crate::drive::exhaust::SHIFT_POP;

const BED_CLIPS: usize = SHIFT_POP;
const DEFAULT_XFADE_S: f32 = 0.060;
const MIN_SPAN_S: f32 = 0.240;
const MAX_SPAN_S: f32 = 0.520;
const MIN_VALLEY_GAP_S: f32 = 0.055;
const ATTACK_S: f32 = 0.012;
const RELEASE_S: f32 = 0.038;
const GAIN_SMOOTH_TAU_S: f32 = 0.025;
const PITCH_SMOOTH_TAU_S: f32 = 0.070;
const MAX_NORMALIZE_GAIN: f32 = 15.848_932; // +24 dB

#[inline]
fn next_rand(rng: &mut u64) -> u32 {
    let mut x = if *rng == 0 {
        0x517c_c1b7_2722_0a95
    } else {
        *rng
    };
    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    *rng = x;
    (x >> 32) as u32
}

#[inline]
fn rand_unit(rng: &mut u64) -> f32 {
    (next_rand(rng) % 10_000) as f32 / 10_000.0
}

#[inline]
fn splitmix64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^ (x >> 31)
}

#[derive(Clone)]
pub(super) struct ContinuousBedClip {
    pub(super) pcm: Pcm,
    pub(super) valleys: Vec<f32>,
    pub(super) xfade_samples: f32,
}

impl ContinuousBedClip {
    fn empty(rate: f32) -> Self {
        Self {
            pcm: Pcm {
                samples: Arc::from(Vec::new()),
                rate: rate.max(1.0),
            },
            valleys: Vec::new(),
            xfade_samples: 8.0,
        }
    }

    fn detect_valleys(samples: &[f32], rate: f32, clip_rms: f32, xfade_samples: f32) -> Vec<f32> {
        let len = samples.len();
        if len < 8 || clip_rms <= 1e-4 {
            return Vec::new();
        }
        let half_xfade = 0.5 * xfade_samples;
        let margin = (half_xfade + 4.0).min(len as f32 * 0.40);
        let max_pos = (len as f32 - margin).max(margin);

        let win = ((0.020 * rate).round() as usize).max(4).min(len);
        let hop = ((0.005 * rate).round() as usize).max(1);
        let min_gap = 0.055_f32.min((len as f32 / rate) * 0.25) * rate;
        let min_gap = min_gap.max(MIN_VALLEY_GAP_S * rate * 0.25);

        let mut env: Vec<(f32, f32)> = Vec::new();
        if len >= win {
            let mut i = 0usize;
            while i + win <= len {
                let mut sq = 0.0_f64;
                for &s in &samples[i..i + win] {
                    sq += f64::from(s) * f64::from(s);
                }
                let r = (sq / win as f64).sqrt() as f32;
                let center = i as f32 + win as f32 * 0.5;
                env.push((center, r));
                i += hop;
            }
        }

        let mut valleys = Vec::new();
        if env.len() >= 5 {
            let thresh = 0.90 * clip_rms;
            for idx in 2..(env.len() - 2) {
                let (pos, r) = env[idx];
                if pos < margin || pos > max_pos {
                    continue;
                }
                let is_min = r <= env[idx - 2].1
                    && r <= env[idx - 1].1
                    && r <= env[idx + 1].1
                    && r <= env[idx + 2].1;
                if is_min && r < thresh {
                    let far_enough = valleys
                        .last()
                        .is_none_or(|&prev: &f32| pos - prev >= min_gap);
                    if far_enough {
                        valleys.push(pos);
                    }
                }
            }
        }

        if valleys.len() < 2 {
            valleys.clear();
            valleys.push(margin);
            let span = max_pos - margin;
            if span >= min_gap * 2.0 {
                valleys.push(margin + 0.5 * span);
            }
            valleys.push((max_pos).max(margin + 1.0).min((len - 1) as f32));
        }

        valleys
    }

    fn pick_segment(&self, rng: &mut u64, is_first: bool) -> (f32, f32) {
        let len = self.pcm.samples.len() as f32;
        if self.valleys.len() < 2 || len < 16.0 {
            let margin = (0.5 * self.xfade_samples + 4.0).min(len * 0.40);
            let end = (len - margin).max(margin + 1.0).min((len - 1.0).max(0.0));
            return (margin.min(end), end);
        }

        let rate = self.pcm.rate.max(1.0);
        let min_span = (MIN_SPAN_S * rate).min(len * 0.45);
        let max_span = (MAX_SPAN_S * rate).max(min_span);
        let last_v = *self.valleys.last().unwrap_or(&0.0);

        let entry = if is_first {
            let early_cap = 0.150 * rate;
            let mut early_count = 0usize;
            for (i, &v) in self.valleys.iter().enumerate() {
                if i < 2 || v <= early_cap {
                    if v < last_v {
                        early_count = i + 1;
                    }
                } else {
                    break;
                }
            }
            if early_count > 0 {
                let idx = (next_rand(rng) as usize) % early_count;
                self.valleys[idx]
            } else {
                self.valleys[0]
            }
        } else {
            let mut valid_starts = 0usize;
            for &v in &self.valleys {
                if v + min_span <= last_v {
                    valid_starts += 1;
                }
            }
            if valid_starts > 0 {
                let target = (next_rand(rng) as usize) % valid_starts;
                let mut seen = 0usize;
                let mut chosen = self.valleys[0];
                for &v in &self.valleys {
                    if v + min_span <= last_v {
                        if seen == target {
                            chosen = v;
                            break;
                        }
                        seen += 1;
                    }
                }
                chosen
            } else {
                self.valleys[0]
            }
        };

        // Count exits within [min_span, max_span] after entry without heap allocation.
        let mut preferred_count = 0usize;
        let mut fallback_count = 0usize;
        for &v in &self.valleys {
            if v > entry {
                fallback_count += 1;
                let d = v - entry;
                if d >= min_span && d <= max_span {
                    preferred_count += 1;
                }
            }
        }

        let exit = if preferred_count > 0 {
            let target = (next_rand(rng) as usize) % preferred_count;
            let mut seen = 0usize;
            let mut chosen = last_v;
            for &v in &self.valleys {
                let d = v - entry;
                if v > entry && d >= min_span && d <= max_span {
                    if seen == target {
                        chosen = v;
                        break;
                    }
                    seen += 1;
                }
            }
            chosen
        } else if fallback_count > 0 {
            // Prefer the last valley strictly after entry if none fit the ideal window.
            self.valleys
                .iter()
                .copied()
                .rev()
                .find(|&v| v > entry)
                .unwrap_or(last_v)
        } else {
            last_v
        };

        (entry, exit.max(entry + 1.0))
    }
}

pub(super) struct ContinuousBedBank {
    pub(super) clips: [ContinuousBedClip; BED_CLIPS],
    pub(super) active_indices: Vec<usize>,
}

impl ContinuousBedBank {
    pub(super) fn build(backfire: &[Pcm; 5]) -> Self {
        let mut raw_bufs: [Vec<f32>; BED_CLIPS] = std::array::from_fn(|_| Vec::new());
        let mut rates = [22_050.0_f32; BED_CLIPS];
        let mut rms_list = [0.0_f32; BED_CLIPS];
        let mut active_indices = Vec::with_capacity(BED_CLIPS);
        let mut rms_sum = 0.0_f32;

        for i in 0..BED_CLIPS {
            let src = &backfire[i];
            rates[i] = src.rate.max(1.0);
            if src.samples.len() < 8 {
                continue;
            }
            let mean = src.samples.iter().copied().sum::<f32>() / src.samples.len() as f32;
            let mut centered = Vec::with_capacity(src.samples.len());
            let mut sq = 0.0_f64;
            for &s in src.samples.iter() {
                let c = s - mean;
                centered.push(c);
                sq += f64::from(c) * f64::from(c);
            }
            let rms = (sq / centered.len() as f64).sqrt() as f32;
            if rms > 1e-4 {
                rms_list[i] = rms;
                rms_sum += rms;
                active_indices.push(i);
            }
            raw_bufs[i] = centered;
        }

        if active_indices.is_empty() {
            return Self {
                clips: std::array::from_fn(|i| ContinuousBedClip::empty(rates[i])),
                active_indices,
            };
        }

        // Equalize all active clips to the exact same RMS, then apply one shared
        // peak normalization factor across the entire bank (capped at +24 dB).
        let mean_rms = rms_sum / active_indices.len() as f32;
        let mut global_peak = 0.0_f32;
        for &i in &active_indices {
            let eq_gain = mean_rms / rms_list[i];
            for s in &mut raw_bufs[i] {
                *s *= eq_gain;
                global_peak = global_peak.max(s.abs());
            }
        }
        let peak_gain = if global_peak > 1e-4 {
            (1.0 / global_peak).min(MAX_NORMALIZE_GAIN)
        } else {
            1.0
        };

        let clips = std::array::from_fn(|i| {
            if rms_list[i] <= 1e-4 {
                return ContinuousBedClip::empty(rates[i]);
            }
            let buf = &mut raw_bufs[i];
            let mut sq = 0.0_f64;
            for s in buf.iter_mut() {
                *s *= peak_gain;
                sq += f64::from(*s) * f64::from(*s);
            }
            let final_rms = (sq / buf.len() as f64).sqrt() as f32;
            let xfade_samples = (DEFAULT_XFADE_S * rates[i])
                .min(buf.len() as f32 * 0.25)
                .max(8.0);
            let valleys =
                ContinuousBedClip::detect_valleys(buf, rates[i], final_rms, xfade_samples);
            ContinuousBedClip {
                pcm: Pcm {
                    samples: Arc::from(std::mem::take(buf)),
                    rate: rates[i],
                },
                valleys,
                xfade_samples,
            }
        });

        Self {
            clips,
            active_indices,
        }
    }

    #[inline]
    pub(super) fn has_audio(&self) -> bool {
        !self.active_indices.is_empty()
    }
}

#[derive(Clone, Copy, Default)]
struct BedDeck {
    clip: usize,
    cursor: f32,
    exit_valley: f32,
    xfade_samples: f32,
}

#[derive(Clone, Copy)]
pub(super) struct ContinuousBedState {
    decks: [BedDeck; 2],
    active_deck: usize,
    xfading: bool,
    xfade_progress: f32,
    active: bool,
    gate_open: bool,
    gate_env: f32,
    target_gain: f32,
    smoothed_gain: f32,
    pitch_smooth: f32,
    pitch_primed: bool,
    lfo_phase_a: f32,
    lfo_phase_b: f32,
    rng: u64,
    episode_seq: u32,
    last_clips: [usize; 2],
}

impl Default for ContinuousBedState {
    fn default() -> Self {
        Self {
            decks: [BedDeck::default(); 2],
            active_deck: 0,
            xfading: false,
            xfade_progress: 0.0,
            active: false,
            gate_open: false,
            gate_env: 0.0,
            target_gain: 0.0,
            smoothed_gain: 0.0,
            pitch_smooth: 1.0,
            pitch_primed: false,
            lfo_phase_a: 0.0,
            lfo_phase_b: 0.0,
            rng: 0x517c_c1b7_2722_0a95,
            episode_seq: 0,
            last_clips: [usize::MAX; 2],
        }
    }
}

impl ContinuousBedState {
    pub(super) fn reset(&mut self) {
        *self = Self::default();
    }

    pub(super) fn release(&mut self) {
        self.gate_open = false;
    }

    fn pick_next_clip(&mut self, bank: &ContinuousBedBank) -> usize {
        let count = bank.active_indices.len();
        if count <= 1 {
            return bank.active_indices.first().copied().unwrap_or(0);
        }
        let avoid_prev2 = count >= 3;
        let mut eligible_count = 0usize;
        for &idx in &bank.active_indices {
            if idx != self.last_clips[0] && (!avoid_prev2 || idx != self.last_clips[1]) {
                eligible_count += 1;
            }
        }
        let chosen = if eligible_count > 0 {
            let pick = (next_rand(&mut self.rng) as usize) % eligible_count;
            let mut seen = 0usize;
            let mut result = bank.active_indices[0];
            for &idx in &bank.active_indices {
                if idx != self.last_clips[0] && (!avoid_prev2 || idx != self.last_clips[1]) {
                    if seen == pick {
                        result = idx;
                        break;
                    }
                    seen += 1;
                }
            }
            result
        } else {
            bank.active_indices[(next_rand(&mut self.rng) as usize) % count]
        };
        self.last_clips = [chosen, self.last_clips[0]];
        chosen
    }

    pub(super) fn update_command(
        &mut self,
        bank: &ContinuousBedBank,
        seq: u32,
        gain_byte: u8,
        overrun_peak_spl_db: f32,
    ) {
        if !bank.has_audio() || gain_byte == 0 {
            self.release();
            return;
        }
        let gain = spl_to_linear(overrun_peak_spl_db) * (f32::from(gain_byte) / 255.0);
        self.target_gain = gain;
        self.gate_open = true;

        if seq != self.episode_seq || !self.active {
            self.episode_seq = seq;
            let seed = splitmix64(u64::from(seq) ^ 0x9E37_79B9_7F4A_7C15);
            self.rng = if seed == 0 { 0x517c_c1b7_2722_0a95 } else { seed };
            self.lfo_phase_a = rand_unit(&mut self.rng) * TAU;
            self.lfo_phase_b = rand_unit(&mut self.rng) * TAU;

            let clip_idx = self.pick_next_clip(bank);
            let clip = &bank.clips[clip_idx];
            let (entry, exit) = clip.pick_segment(&mut self.rng, true);
            self.decks[0] = BedDeck {
                clip: clip_idx,
                cursor: entry,
                exit_valley: exit,
                xfade_samples: clip.xfade_samples,
            };
            self.active_deck = 0;
            self.xfading = false;
            self.xfade_progress = 0.0;
            self.active = true;
            if self.gate_env <= 1e-5 {
                self.smoothed_gain = gain;
                self.pitch_primed = false;
            }
        }
    }

    fn start_crossfade(&mut self, bank: &ContinuousBedBank, outgoing: usize) {
        let incoming = 1 - outgoing;
        let out_xfade = self.decks[outgoing].xfade_samples;
        let next_clip_idx = self.pick_next_clip(bank);
        let next_clip = &bank.clips[next_clip_idx];
        let (entry, exit) = next_clip.pick_segment(&mut self.rng, false);
        let xfade_samples = next_clip.xfade_samples.min(out_xfade).max(8.0);
        self.decks[incoming] = BedDeck {
            clip: next_clip_idx,
            cursor: (entry - 0.5 * xfade_samples).max(0.0),
            exit_valley: exit,
            xfade_samples: next_clip.xfade_samples,
        };
        self.decks[outgoing].xfade_samples = xfade_samples;
        self.xfading = true;
        self.xfade_progress = 0.0;
    }

    pub(super) fn sample(
        &mut self,
        bank: &ContinuousBedBank,
        sample_rate: f32,
        rpm_frac: f32,
    ) -> f32 {
        if !self.active || !bank.has_audio() {
            return 0.0;
        }
        let sr = sample_rate.max(1.0);
        let dt = 1.0 / sr;

        self.lfo_phase_a = (self.lfo_phase_a + TAU * 0.67 * dt).rem_euclid(TAU);
        self.lfo_phase_b = (self.lfo_phase_b + TAU * 1.19 * dt).rem_euclid(TAU);

        let target_pitch = (0.94
            + 0.13 * rpm_frac.clamp(0.0, 1.0)
            + 0.020 * self.lfo_phase_a.sin()
            + 0.011 * self.lfo_phase_b.sin())
        .clamp(0.88, 1.14);
        if !self.pitch_primed {
            self.pitch_smooth = target_pitch;
            self.pitch_primed = true;
        } else {
            let p_alpha = 1.0 - (-dt / PITCH_SMOOTH_TAU_S).exp();
            self.pitch_smooth += (target_pitch - self.pitch_smooth) * p_alpha;
        }

        let g_alpha = 1.0 - (-dt / GAIN_SMOOTH_TAU_S).exp();
        self.smoothed_gain += (self.target_gain - self.smoothed_gain) * g_alpha;

        if self.gate_open {
            self.gate_env = (self.gate_env + dt / ATTACK_S).min(1.0);
        } else {
            self.gate_env = (self.gate_env - dt / RELEASE_S).max(0.0);
            if self.gate_env <= 0.0 {
                self.active = false;
                self.xfading = false;
                self.xfade_progress = 0.0;
                return 0.0;
            }
        }

        let a = self.active_deck;
        let b = 1 - a;
        let out_clip_len = bank.clips[self.decks[a].clip].pcm.samples.len() as f32;
        let half_xfade = 0.5 * self.decks[a].xfade_samples;
        if !self.xfading
            && (self.decks[a].cursor >= self.decks[a].exit_valley - half_xfade
                || self.decks[a].cursor >= out_clip_len - 2.0)
        {
            self.start_crossfade(bank, a);
        }

        let da_clip = &bank.clips[self.decks[a].clip];
        let step_a = (da_clip.pcm.rate / sr) * self.pitch_smooth;
        let sa = da_clip.pcm.at(self.decks[a].cursor);
        self.decks[a].cursor += step_a;

        let raw = if self.xfading {
            let db_clip = &bank.clips[self.decks[b].clip];
            let step_b = (db_clip.pcm.rate / sr) * self.pitch_smooth;
            let sb = db_clip.pcm.at(self.decks[b].cursor);
            self.decks[b].cursor += step_b;

            let t = self.xfade_progress.clamp(0.0, 1.0);
            let angle = t * std::f32::consts::FRAC_PI_2;
            let blended = sa * angle.cos() + sb * angle.sin();

            // Advance crossfade in source-sample time so the -3 dB midpoint lands
            // squarely on both valleys regardless of RPM pitch.
            self.xfade_progress += step_a / self.decks[a].xfade_samples.max(1.0);
            if self.xfade_progress >= 1.0 {
                self.active_deck = b;
                self.xfading = false;
                self.xfade_progress = 0.0;
            }
            blended
        } else {
            if self.decks[a].cursor >= out_clip_len - 2.0 {
                self.start_crossfade(bank, a);
            }
            sa
        };

        // Subtle combustion swell uncorrelated with crossfade boundaries (in [0.88, 1.00]).
        let bed_mod = 0.94
            + 0.038 * (self.lfo_phase_a * 1.41 + 1.1).sin()
            + 0.022 * (self.lfo_phase_b * 1.73 + 2.4).sin();

        raw * self.smoothed_gain * self.gate_env * bed_mod
    }
}
