use std::time::Duration;

use rodio::Source;

/// Input headroom trim (`-2.0 dB`) so `0 dBFS` source WAVs never clip after
/// summing the direct path with the closed-earcup micro-cavity layer.
const HEADROOM_TRIM: f32 = 0.794_328_2;

/// Direct coherent (`L = R`) path gain (~84 % of linear amplitude).
const DIRECT_GAIN: f32 = 0.84;

/// Closed-earcup micro-cavity wet gain (~18 % of linear amplitude).
const WET_GAIN: f32 = 0.18;

/// Subtle M/S phase decorrelation term derived from `ap_l - ap_r` and `refl_l - refl_r`.
/// Strictly linear and cancels identically in mono `(L + R) * 0.5`.
const HEADSET_WIDTH_GAIN: f32 = 1.85;

/// Linear safety ceiling (never reached in normal operation thanks to headroom trim).
const SAFETY_CLAMP: f32 = 0.99;

/// Ring buffer capacity (power of two). Supports delays up to `255 / 1.62 ms ≈ 157 kHz`.
const DELAY_BUF_LEN: usize = 256;
const DELAY_BUF_MASK: usize = DELAY_BUF_LEN - 1;

/// Ultra-short closed-cup reflection taps (seconds, weights summing to 1.0).
const LEFT_TAPS: [(f32, f32); 3] = [(0.000_35, 0.45), (0.000_85, 0.33), (0.001_45, 0.22)];
const RIGHT_TAPS: [(f32, f32); 3] = [(0.000_42, 0.45), (0.000_97, 0.33), (0.001_62, 0.22)];

/// 1st-order all-pass filter frequencies (Hz) for gentle L/R phase decorrelation.
const AP_LEFT_HZ: f32 = 750.0;
const AP_RIGHT_HZ: f32 = 1050.0;

/// Foam-damping 1-pole low-pass cutoff (Hz) on closed-cup reflections.
const REFL_LP_HZ: f32 = 3200.0;

/// Closed-earcup warmth peaking EQ and gentle high-shelf.
const WARMTH_HZ: f32 = 300.0;
const WARMTH_Q: f32 = 0.9;
const WARMTH_DB: f32 = 1.5;

const SOFTEN_HZ: f32 = 5500.0;
const SOFTEN_Q: f32 = 0.707;
const SOFTEN_DB: f32 = -1.5;

/// Micro-asymmetry between physical left and right earcup transducers.
const TRANSDUCER_SHELF_HZ: f32 = 2800.0;
const TRANSDUCER_SHELF_Q: f32 = 0.707;
const TRANSDUCER_ASYM_DB: f32 = 0.25;

/// Anti-click fade-in and tail flush durations (seconds).
const FADE_IN_S: f32 = 0.0025;
const TAIL_FLUSH_S: f32 = 0.003;
const TAIL_FADE_OUT_S: f32 = 0.002;

#[derive(Clone, Copy, Debug)]
struct Biquad {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    z1: f32,
    z2: f32,
}

impl Biquad {
    fn bypass() -> Self {
        Self {
            b0: 1.0,
            b1: 0.0,
            b2: 0.0,
            a1: 0.0,
            a2: 0.0,
            z1: 0.0,
            z2: 0.0,
        }
    }

    fn peaking(sample_rate: f32, freq_hz: f32, q: f32, gain_db: f32) -> Self {
        if sample_rate <= 0.0 || freq_hz >= sample_rate * 0.45 {
            return Self::bypass();
        }
        let a = 10.0_f32.powf(gain_db / 40.0);
        let w0 = std::f32::consts::TAU * freq_hz / sample_rate;
        let cos_w0 = w0.cos();
        let alpha = w0.sin() / (2.0 * q);
        let b0 = 1.0 + alpha * a;
        let b1 = -2.0 * cos_w0;
        let b2 = 1.0 - alpha * a;
        let a0 = 1.0 + alpha / a;
        let a1 = -2.0 * cos_w0;
        let a2 = 1.0 - alpha / a;
        Self {
            b0: b0 / a0,
            b1: b1 / a0,
            b2: b2 / a0,
            a1: a1 / a0,
            a2: a2 / a0,
            z1: 0.0,
            z2: 0.0,
        }
    }

    fn high_shelf(sample_rate: f32, freq_hz: f32, q: f32, gain_db: f32) -> Self {
        if sample_rate <= 0.0 || freq_hz >= sample_rate * 0.45 {
            return Self::bypass();
        }
        let a = 10.0_f32.powf(gain_db / 40.0);
        let w0 = std::f32::consts::TAU * freq_hz / sample_rate;
        let cos_w0 = w0.cos();
        let alpha = w0.sin() / (2.0 * q);
        let two_sqrt_a_alpha = 2.0 * a.sqrt() * alpha;
        let b0 = a * ((a + 1.0) + (a - 1.0) * cos_w0 + two_sqrt_a_alpha);
        let b1 = -2.0 * a * ((a - 1.0) + (a + 1.0) * cos_w0);
        let b2 = a * ((a + 1.0) + (a - 1.0) * cos_w0 - two_sqrt_a_alpha);
        let a0 = (a + 1.0) - (a - 1.0) * cos_w0 + two_sqrt_a_alpha;
        let a1 = 2.0 * ((a - 1.0) - (a + 1.0) * cos_w0);
        let a2 = (a + 1.0) - (a - 1.0) * cos_w0 - two_sqrt_a_alpha;
        Self {
            b0: b0 / a0,
            b1: b1 / a0,
            b2: b2 / a0,
            a1: a1 / a0,
            a2: a2 / a0,
            z1: 0.0,
            z2: 0.0,
        }
    }

    #[inline]
    fn process(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }
}

#[derive(Clone, Copy, Debug)]
struct AllPass1 {
    coeff: f32,
    x_prev: f32,
    y_prev: f32,
}

impl AllPass1 {
    fn new(sample_rate: f32, freq_hz: f32) -> Self {
        let fc = freq_hz.clamp(20.0, (sample_rate * 0.45).max(20.0));
        let t = (std::f32::consts::PI * fc / sample_rate.max(1.0)).tan();
        let coeff = (t - 1.0) / (t + 1.0);
        Self {
            coeff,
            x_prev: 0.0,
            y_prev: 0.0,
        }
    }

    #[inline]
    fn process(&mut self, x: f32) -> f32 {
        let y = self.coeff * x + self.x_prev - self.coeff * self.y_prev;
        self.x_prev = x;
        self.y_prev = y;
        y
    }
}

#[derive(Clone, Copy, Debug)]
struct OnePoleLp {
    alpha: f32,
    y: f32,
}

impl OnePoleLp {
    fn new(sample_rate: f32, cutoff_hz: f32) -> Self {
        let sr = sample_rate.max(1.0);
        let rc = 1.0 / (std::f32::consts::TAU * cutoff_hz.clamp(20.0, sr * 0.45));
        let dt = 1.0 / sr;
        let alpha = dt / (rc + dt);
        Self { alpha, y: 0.0 }
    }

    #[inline]
    fn process(&mut self, x: f32) -> f32 {
        self.y += self.alpha * (x - self.y);
        self.y
    }
}

#[derive(Clone, Copy, Debug)]
struct MicroDelay {
    buf: [f32; DELAY_BUF_LEN],
    write: usize,
    taps: [(usize, f32); 3],
}

impl MicroDelay {
    fn new(sample_rate: f32, tap_defs: [(f32, f32); 3]) -> Self {
        let max_tap = DELAY_BUF_LEN - 1;
        let taps = tap_defs.map(|(sec, weight)| {
            let samples = (sample_rate * sec).round().clamp(1.0, max_tap as f32) as usize;
            (samples, weight)
        });
        Self {
            buf: [0.0; DELAY_BUF_LEN],
            write: 0,
            taps,
        }
    }

    #[inline]
    fn process(&mut self, x: f32) -> f32 {
        self.buf[self.write] = x;
        let mut out = 0.0;
        for (delay, weight) in self.taps {
            let read_idx = self.write.wrapping_sub(delay) & DELAY_BUF_MASK;
            out += self.buf[read_idx] * weight;
        }
        self.write = (self.write + 1) & DELAY_BUF_MASK;
        out
    }
}

#[inline]
fn sanitize(x: f32) -> f32 {
    if x.is_finite() { x } else { 0.0 }
}

/// Strictly linear closed-earcup intercom DSP processor (mono in -> stereo out).
///
/// Zero heap allocations, zero locks, zero non-linearities.
struct CopilotHeadsetDsp {
    warmth: Biquad,
    soften: Biquad,
    refl_lp: OnePoleLp,
    delay_l: MicroDelay,
    delay_r: MicroDelay,
    ap_l: AllPass1,
    ap_r: AllPass1,
    transducer_l: Biquad,
    transducer_r: Biquad,
    fade_in_len: usize,
    fade_in_pos: usize,
    tail_len: usize,
    tail_fade_len: usize,
}

impl CopilotHeadsetDsp {
    fn new(sample_rate: u32) -> Self {
        let sr = sample_rate.max(8000) as f32;
        Self {
            warmth: Biquad::peaking(sr, WARMTH_HZ, WARMTH_Q, WARMTH_DB),
            soften: Biquad::high_shelf(sr, SOFTEN_HZ, SOFTEN_Q, SOFTEN_DB),
            refl_lp: OnePoleLp::new(sr, REFL_LP_HZ),
            delay_l: MicroDelay::new(sr, LEFT_TAPS),
            delay_r: MicroDelay::new(sr, RIGHT_TAPS),
            ap_l: AllPass1::new(sr, AP_LEFT_HZ),
            ap_r: AllPass1::new(sr, AP_RIGHT_HZ),
            transducer_l: Biquad::high_shelf(
                sr,
                TRANSDUCER_SHELF_HZ,
                TRANSDUCER_SHELF_Q,
                TRANSDUCER_ASYM_DB,
            ),
            transducer_r: Biquad::high_shelf(
                sr,
                TRANSDUCER_SHELF_HZ,
                TRANSDUCER_SHELF_Q,
                -TRANSDUCER_ASYM_DB,
            ),
            fade_in_len: (sr * FADE_IN_S).round().max(1.0) as usize,
            fade_in_pos: 0,
            tail_len: (sr * TAIL_FLUSH_S).round().max(1.0) as usize,
            tail_fade_len: (sr * TAIL_FADE_OUT_S).round().max(1.0) as usize,
        }
    }

    #[inline]
    fn process_frame(&mut self, mono_in: f32) -> (f32, f32) {
        let x = sanitize(mono_in) * HEADROOM_TRIM;
        let x_eq = self.soften.process(self.warmth.process(x));

        let dry = x_eq * DIRECT_GAIN;

        let damped = self.refl_lp.process(x_eq);
        let refl_l = self.delay_l.process(damped);
        let refl_r = self.delay_r.process(damped);

        let ap_l = self.ap_l.process(x_eq);
        let ap_r = self.ap_r.process(x_eq);

        // Zero-mono-loss M/S phase decorrelation inside the headset cavity.
        // Lean on the foam-damped earcup reflections so sharp transients stay well under headroom.
        let side = (0.30 * (ap_l - ap_r) + 1.10 * (refl_l - refl_r)) * HEADSET_WIDTH_GAIN;

        let wet_l = (0.55 * refl_l + 0.45 * ap_l + side) * WET_GAIN;
        let wet_r = (0.55 * refl_r + 0.45 * ap_r - side) * WET_GAIN;

        let mut l = self.transducer_l.process(dry + wet_l);
        let mut r = self.transducer_r.process(dry + wet_r);

        if self.fade_in_pos < self.fade_in_len {
            let gain = (self.fade_in_pos as f32 + 1.0) / self.fade_in_len as f32;
            l *= gain;
            r *= gain;
            self.fade_in_pos += 1;
        }

        (
            sanitize(l).clamp(-SAFETY_CLAMP, SAFETY_CLAMP),
            sanitize(r).clamp(-SAFETY_CLAMP, SAFETY_CLAMP),
        )
    }
}

/// Stereo `rodio::Source` wrapping a copilot voice stream with a linear
/// closed-earcup rally intercom headset effect.
pub struct CopilotHeadsetSource<I> {
    input: I,
    input_channels: usize,
    sample_rate: u32,
    dsp: CopilotHeadsetDsp,
    pending_right: Option<f32>,
    tail_remaining: usize,
    input_done: bool,
}

impl<I> CopilotHeadsetSource<I>
where
    I: Source<Item = f32>,
{
    pub fn new(input: I) -> Self {
        let input_channels = input.channels().max(1) as usize;
        let sample_rate = input.sample_rate().max(8000);
        let dsp = CopilotHeadsetDsp::new(sample_rate);
        let tail_remaining = dsp.tail_len;
        Self {
            input,
            input_channels,
            sample_rate,
            dsp,
            pending_right: None,
            tail_remaining,
            input_done: false,
        }
    }

    #[inline]
    fn next_mono_frame(&mut self) -> Option<f32> {
        if self.input_done {
            return None;
        }
        let first = self.input.next()?;
        if self.input_channels == 1 {
            return Some(first);
        }
        let mut sum = sanitize(first);
        let mut count = 1usize;
        for _ in 1..self.input_channels {
            let Some(sample) = self.input.next() else {
                break;
            };
            sum += sanitize(sample);
            count += 1;
        }
        Some(sum / count as f32)
    }
}

impl<I> Iterator for CopilotHeadsetSource<I>
where
    I: Source<Item = f32>,
{
    type Item = f32;

    #[inline]
    fn next(&mut self) -> Option<f32> {
        if let Some(r) = self.pending_right.take() {
            return Some(r);
        }

        let (l, r) = if let Some(mono) = self.next_mono_frame() {
            self.dsp.process_frame(mono)
        } else {
            self.input_done = true;
            if self.tail_remaining == 0 {
                return None;
            }
            let (mut l, mut r) = self.dsp.process_frame(0.0);
            if self.tail_remaining <= self.dsp.tail_fade_len {
                let fade = (self.tail_remaining - 1) as f32 / self.dsp.tail_fade_len as f32;
                l *= fade;
                r *= fade;
            }
            self.tail_remaining -= 1;
            (l, r)
        };

        self.pending_right = Some(r);
        Some(l)
    }
}

impl<I> Source for CopilotHeadsetSource<I>
where
    I: Source<Item = f32>,
{
    fn current_frame_len(&self) -> Option<usize> {
        None
    }

    fn channels(&self) -> u16 {
        2
    }

    fn sample_rate(&self) -> u32 {
        self.sample_rate
    }

    fn total_duration(&self) -> Option<Duration> {
        let base = self.input.total_duration()?;
        let tail = Duration::from_secs_f64(self.dsp.tail_len as f64 / self.sample_rate as f64);
        Some(base + tail)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rodio::buffer::SamplesBuffer;

    fn sine_buffer(freq_hz: f32, amp: f32, sample_rate: u32, frames: usize) -> SamplesBuffer<f32> {
        let data: Vec<f32> = (0..frames)
            .map(|n| amp * (std::f32::consts::TAU * freq_hz * n as f32 / sample_rate as f32).sin())
            .collect();
        SamplesBuffer::new(1, sample_rate, data)
    }

    fn speech_proxy(sample_rate: u32, frames: usize) -> Vec<f32> {
        // Deterministic multi-tone + broadband harmonic proxy covering 300 Hz .. 4 kHz.
        let mut seed = 0x1234_5678_u32;
        (0..frames)
            .map(|n| {
                let t = n as f32 / sample_rate as f32;
                let tones = 0.22 * (std::f32::consts::TAU * 350.0 * t).sin()
                    + 0.20 * (std::f32::consts::TAU * 720.0 * t).sin()
                    + 0.20 * (std::f32::consts::TAU * 1350.0 * t).sin()
                    + 0.16 * (std::f32::consts::TAU * 2400.0 * t).sin()
                    + 0.12 * (std::f32::consts::TAU * 3600.0 * t).sin();
                seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let noise = ((seed >> 9) as f32 / ((1u32 << 23) as f32) - 0.5) * 0.25;
                (tones + noise).clamp(-0.9, 0.9)
            })
            .collect()
    }

    fn split_stereo(interleaved: &[f32]) -> (Vec<f32>, Vec<f32>) {
        assert_eq!(interleaved.len() % 2, 0);
        let mut l = Vec::with_capacity(interleaved.len() / 2);
        let mut r = Vec::with_capacity(interleaved.len() / 2);
        for chunk in interleaved.chunks_exact(2) {
            l.push(chunk[0]);
            r.push(chunk[1]);
        }
        (l, r)
    }

    fn rms(samples: &[f32]) -> f32 {
        let sum_sq: f32 = samples.iter().map(|s| s * s).sum();
        (sum_sq / samples.len().max(1) as f32).sqrt()
    }

    fn correlation(l: &[f32], r: &[f32]) -> f32 {
        let mut num = 0.0_f64;
        let mut dl = 0.0_f64;
        let mut dr = 0.0_f64;
        for (&a, &b) in l.iter().zip(r.iter()) {
            let a = f64::from(a);
            let b = f64::from(b);
            num += a * b;
            dl += a * a;
            dr += b * b;
        }
        (num / (dl.sqrt() * dr.sqrt()).max(1e-12)) as f32
    }

    #[test]
    fn outputs_stereo_with_finite_termination_at_22050_and_44100() {
        for sr in [22_050_u32, 44_100_u32] {
            let frames = (sr as usize) / 2;
            let src = sine_buffer(1000.0, 0.5, sr, frames);
            let headset = CopilotHeadsetSource::new(src);
            assert_eq!(headset.channels(), 2);
            assert_eq!(headset.sample_rate(), sr);
            let expected_tail = (sr as f32 * TAIL_FLUSH_S).round().max(1.0) as usize;
            let out: Vec<f32> = headset.collect();
            assert_eq!(out.len(), (frames + expected_tail) * 2);
            assert!(out.iter().all(|s| s.is_finite()));
        }
    }

    #[test]
    fn measurable_stereo_image_stays_centered_and_mono_compatible() {
        for sr in [11_025_u32, 22_050_u32, 44_100_u32] {
            let frames = sr as usize;
            let input = speech_proxy(sr, frames);
            let out: Vec<f32> =
                CopilotHeadsetSource::new(SamplesBuffer::new(1, sr, input.clone())).collect();
            let (l, r) = split_stereo(&out);
            let start = (sr as f32 * 0.01) as usize;
            let end = frames - (sr as f32 * 0.01) as usize;
            let l_body = &l[start..end];
            let r_body = &r[start..end];

            let diff: Vec<f32> = l_body
                .iter()
                .zip(r_body.iter())
                .map(|(a, b)| a - b)
                .collect();
            let sum: Vec<f32> = l_body
                .iter()
                .zip(r_body.iter())
                .map(|(a, b)| a + b)
                .collect();
            let mid: Vec<f32> = sum.iter().map(|s| 0.5 * s).collect();

            let width_ratio = rms(&diff) / rms(&sum).max(1e-9);
            let corr = correlation(l_body, r_body);
            let avg_chan_energy = 0.5 * (rms(l_body).powi(2) + rms(r_body).powi(2));
            let mono_retention = rms(&mid).powi(2) / avg_chan_energy.max(1e-9);

            assert!(
                width_ratio > 0.05,
                "sr={sr}: width_ratio={width_ratio:.4} must exceed 0.05"
            );
            assert!(
                (0.65..=0.94).contains(&corr),
                "sr={sr}: corr={corr:.4} must be within [0.65, 0.94]"
            );
            assert!(
                mono_retention >= 0.80,
                "sr={sr}: mono_retention={mono_retention:.4} must be >= 0.80"
            );
        }
    }

    #[test]
    fn strictly_linear_and_no_clipping_at_full_scale() {
        let sr = 44_100_u32;
        let frames = 22_050;
        let amp_low = 0.5_f32; // -6 dBFS
        let amp_half = amp_low * 0.5;

        let out_low: Vec<f32> =
            CopilotHeadsetSource::new(sine_buffer(1000.0, amp_low, sr, frames)).collect();
        let out_half: Vec<f32> =
            CopilotHeadsetSource::new(sine_buffer(1000.0, amp_half, sr, frames)).collect();
        for (&a, &b) in out_low.iter().zip(out_half.iter()) {
            assert!(
                (a - 2.0 * b).abs() < 1e-5,
                "non-linearity detected: {a} vs 2*{b}"
            );
        }

        // Full-scale +/-1.0 vocal-band sines (including worst-case 300 Hz warmth bump)
        // and full-scale broadband signal must stay strictly < 0.98.
        let out_sine_1k: Vec<f32> =
            CopilotHeadsetSource::new(sine_buffer(1000.0, 1.0, sr, frames)).collect();
        let peak_1k = out_sine_1k.iter().fold(0.0_f32, |m, s| m.max(s.abs()));
        assert!(peak_1k < 0.98, "full-scale 1kHz sine peak={peak_1k:.4} must be < 0.98");

        let out_sine_300: Vec<f32> =
            CopilotHeadsetSource::new(sine_buffer(300.0, 1.0, sr, frames)).collect();
        let peak_300 = out_sine_300.iter().fold(0.0_f32, |m, s| m.max(s.abs()));
        assert!(peak_300 < 0.98, "full-scale 300Hz sine peak={peak_300:.4} must be < 0.98");

        let full_scale_proxy: Vec<f32> = speech_proxy(sr, frames)
            .into_iter()
            .map(|s| s / 0.9)
            .collect();
        let out_fs: Vec<f32> =
            CopilotHeadsetSource::new(SamplesBuffer::new(1, sr, full_scale_proxy)).collect();
        let peak_proxy = out_fs.iter().fold(0.0_f32, |m, s| m.max(s.abs()));
        assert!(
            peak_proxy < 0.98,
            "full-scale speech proxy peak={peak_proxy:.4} must be < 0.98"
        );
    }

    #[test]
    fn sanitizes_non_finite_input_samples() {
        let sr = 44_100_u32;
        let bad = vec![0.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 0.2, -0.2];
        let out: Vec<f32> = CopilotHeadsetSource::new(SamplesBuffer::new(1, sr, bad)).collect();
        assert!(out.iter().all(|s| s.is_finite()));
    }

    #[test]
    fn stereo_input_is_summed_to_mono_and_processed() {
        let sr = 44_100_u32;
        let frames = 1024;
        let mut stereo = Vec::with_capacity(frames * 2);
        for n in 0..frames {
            let s = 0.4 * (std::f32::consts::TAU * 800.0 * n as f32 / sr as f32).sin();
            stereo.push(s);
            stereo.push(-s);
        }
        let out: Vec<f32> =
            CopilotHeadsetSource::new(SamplesBuffer::new(2, sr, stereo)).collect();
        let peak = out.iter().fold(0.0_f32, |m, s| m.max(s.abs()));
        assert!(peak < 1e-5, "opposite stereo input should cancel to silence, got {peak}");
    }

    #[test]
    #[ignore = "Requires PC install and CMR2_AUDIO_AUDIT_DIR"]
    fn export_copilot_audit_wavs() {
        let Some(audit_dir) = std::env::var_os("CMR2_AUDIO_AUDIT_DIR").map(std::path::PathBuf::from)
        else {
            return;
        };
        let Some(game) = crate::frontend::default_game() else {
            return;
        };
        let speech_path = game.join(format!(
            "{}/{}speech.bfl",
            super::super::assets::EUROPE,
            super::super::assets::LANGUAGES[0]
        ));
        if !speech_path.is_file() {
            return;
        }
        let bytes = crate::decode(&speech_path).expect("decode speech.bfl");
        let files = crate::archive(&bytes).expect("parse speech archive");
        let sample_bytes = files
            .get("countdown_3.wav")
            .or_else(|| files.get("go.wav"))
            .or_else(|| files.values().next())
            .expect("speech sample present");

        let dry_dec = rodio::Decoder::new(std::io::Cursor::new(sample_bytes.to_vec()))
            .expect("decode dry wav");
        let sr = dry_dec.sample_rate();
        let dry_ch = dry_dec.channels();
        let dry_f32: Vec<f32> = dry_dec.convert_samples::<f32>().collect();

        let wet_dec = rodio::Decoder::new(std::io::Cursor::new(sample_bytes.to_vec()))
            .expect("decode wet wav");
        let wet_f32: Vec<f32> = CopilotHeadsetSource::new(wet_dec.convert_samples::<f32>()).collect();

        let to_s16le = |samples: &[f32]| -> Vec<u8> {
            let mut out = Vec::with_capacity(samples.len() * 2);
            for &s in samples {
                let v = (s.clamp(-1.0, 1.0) * 32767.0).round() as i16;
                out.extend_from_slice(&v.to_le_bytes());
            }
            out
        };

        std::fs::create_dir_all(&audit_dir).expect("create audit dir");
        std::fs::write(
            audit_dir.join("copilot_dry.wav"),
            cmr2_formats::adpcm::wrap_pcm_wav(&to_s16le(&dry_f32), dry_ch, sr),
        )
        .expect("write copilot_dry.wav");
        std::fs::write(
            audit_dir.join("copilot_headset.wav"),
            cmr2_formats::adpcm::wrap_pcm_wav(&to_s16le(&wet_f32), 2, sr),
        )
        .expect("write copilot_headset.wav");
    }
}
