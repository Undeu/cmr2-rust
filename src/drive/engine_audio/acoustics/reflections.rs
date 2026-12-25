use audionimbus as steam;
use glam::Vec3;

use crate::Result;

use super::{BLOCK, MAX_DELAY, OUTDOOR_DECAY, geometry::point};

pub(super) struct Voice {
    history: Vec<f32>,
    cursor: usize,
    pub(super) valid: usize,
    pub(super) delay: f32,
    pub(super) target_delay: f32,
    pub(super) bands: [f32; 3],
    pub(super) filtered: [f32; 2],
    pub(super) pan: [f32; 8],
    pub(super) target_pan: [f32; 8],
}

impl Voice {
    pub(super) fn new(rate: f32) -> Self {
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

    pub(super) fn propagate(&mut self, input: f32, smooth: f32) -> f32 {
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

    pub(super) fn filter(
        &mut self,
        sample: f32,
        gains: [f32; 3],
        smooth: f32,
        filters: [f32; 2],
    ) -> f32 {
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

pub(super) struct Diffuse {
    early: EarlyReflections,
    gain: f32,
    pub(super) target_gain: f32,
    pub(super) late_send: f32,
}

impl Diffuse {
    pub(super) fn new(rate: f32) -> Self {
        Self {
            early: EarlyReflections::new(rate, 1_200.0),
            gain: 0.0,
            target_gain: 0.0,
            late_send: 0.0,
        }
    }

    pub(super) fn reset(&mut self) {
        self.early.reset();
        self.gain = 0.0;
    }

    pub(super) fn sample(&mut self, arrived: f32, smooth: f32) -> [f32; 2] {
        self.gain += (self.target_gain - self.gain) * smooth;
        self.early.sample(arrived).map(|value| value * self.gain)
    }
}

pub(super) struct EarlyReflections {
    history: Vec<f32>,
    cursor: usize,
    delays: [usize; 8],
    filtered: f32,
    filter: f32,
}

impl EarlyReflections {
    pub(super) fn new(rate: f32, cutoff: f32) -> Self {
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

    pub(super) fn reset(&mut self) {
        self.history.fill(0.0);
        self.cursor = 0;
        self.filtered = 0.0;
    }

    pub(super) fn sample(&mut self, arrived: f32) -> [f32; 2] {
        let arrived = if arrived.is_finite() { arrived } else { 0.0 };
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

pub(super) struct LateReflections {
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
    pub(super) fn new(rate: f32) -> Self {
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

    pub(super) fn reset(&mut self) {
        for line in &mut self.lines {
            line.history.fill(0.0);
            line.cursor = 0;
            line.filtered = 0.0;
        }
    }

    pub(super) fn sample(&mut self, [left, right]: [f32; 2]) -> [f32; 2] {
        let left = if left.is_finite() { left } else { 0.0 };
        let right = if right.is_finite() { right } else { 0.0 };
        let [a, b, c, d] = self.lines.each_mut().map(|line| {
            let returned = line.history[line.cursor];
            let returned = if returned.is_finite() { returned } else { 0.0 };
            line.filtered += (returned - line.filtered) * self.damping;
            if !line.filtered.is_finite() {
                line.filtered = 0.0;
            }
            line.filtered
        });
        // The orthogonal feedback matrix redistributes energy between paths.
        // The line gains control the decay, and the damping shortens it in the highs.
        let feedback = [a + b + c + d, a - b + c - d, a + b - c - d, a - b - c + d];
        let drive = [left, right, left, -right];
        for ((line, reflected), input) in self.lines.iter_mut().zip(feedback).zip(drive) {
            let next = input + 0.5 * reflected * line.feedback;
            line.history[line.cursor] = if next.is_finite() {
                next
            } else {
                line.filtered = 0.0;
                0.0
            };
            line.cursor += 1;
            if line.cursor == line.history.len() {
                line.cursor = 0;
            }
        }
        let out_l = 0.5 * (a + c);
        let out_r = 0.5 * (b - d);
        [
            if out_l.is_finite() { out_l } else { 0.0 },
            if out_r.is_finite() { out_r } else { 0.0 },
        ]
    }
}

pub(super) struct DirectBinaural {
    effect: steam::BinauralEffect,
    hrtf: steam::Hrtf,
    pub(super) direction: steam::Direction,
    input: Vec<f32>,
    output: Vec<f32>,
    #[cfg(test)]
    pub(super) phase_offset: usize,
    #[cfg(not(test))]
    phase_offset: usize,
    #[cfg(test)]
    pub(super) cursor: usize,
    #[cfg(not(test))]
    cursor: usize,
}

impl DirectBinaural {
    pub(super) fn new(
        context: &steam::Context,
        settings: &steam::AudioSettings,
        hrtf: &steam::Hrtf,
        phase_offset: usize,
    ) -> Result<Self> {
        let phase_offset = phase_offset % BLOCK;
        Ok(Self {
            effect: steam::BinauralEffect::try_new(
                context,
                settings,
                &steam::BinauralEffectSettings { hrtf: hrtf.clone() },
            )?,
            hrtf: hrtf.clone(),
            direction: point(Vec3::NEG_Z),
            input: vec![0.0; BLOCK],
            output: vec![0.0; 2 * BLOCK],
            phase_offset,
            cursor: phase_offset,
        })
    }

    pub(super) fn reset(&mut self) {
        self.effect.reset();
        self.input.fill(0.0);
        self.output.fill(0.0);
        self.cursor = self.phase_offset;
    }

    pub(super) fn sample(&mut self, sample: f32, out: &mut [f32; 8]) {
        out[0] += self.output[self.cursor];
        out[1] += self.output[BLOCK + self.cursor];
        self.input[self.cursor] = sample;
        self.cursor += 1;
        if self.cursor == BLOCK {
            self.cursor = 0;
            if self.render_block().is_err() {
                self.output.fill(0.0);
            }
        }
    }

    fn render_block(&mut self) -> Result<()> {
        let input = steam::AudioBufferRef::try_new(&self.input, 1)?;
        self.effect.apply(
            &steam::BinauralEffectParams {
                direction: self.direction,
                interpolation: steam::HrtfInterpolation::Bilinear,
                spatial_blend: 1.0,
                hrtf: self.hrtf.clone(),
                peak_delays: None,
            },
            &input,
            &mut steam::AudioBufferMut::try_new(&mut self.output, 2)?,
        )?;
        Ok(())
    }
}
