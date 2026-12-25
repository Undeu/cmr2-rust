use std::{collections::BTreeMap, sync::Arc};

use crate::{Result, field, u16_at, u32_at};

#[derive(Clone)]
pub(super) struct Pcm {
    pub(super) samples: Arc<[f32]>,
    pub(super) rate: f32,
}

impl Pcm {
    pub(super) fn load(entries: &BTreeMap<&str, &[u8]>, name: &str) -> Result<Self> {
        let (samples, rate) = Self::load_raw(entries, name)?;
        Ok(Self {
            samples: Arc::from(samples),
            rate,
        })
    }

    pub(super) fn load_raw(entries: &BTreeMap<&str, &[u8]>, name: &str) -> Result<(Vec<f32>, f32)> {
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

    pub(super) fn at(&self, position: f32) -> f32 {
        let index = position as usize;
        let frac = position - index as f32;
        let first = self.samples.get(index).copied().unwrap_or(0.0);
        let next = self.samples.get(index + 1).copied().unwrap_or(0.0);
        first + (next - first) * frac
    }
}

#[derive(Clone)]
pub(super) struct SampleLoop {
    pub(super) pcm: Pcm,
    pub(super) restart: f32,
    pub(super) end: f32,
    pub(super) position: f32,
}

impl SampleLoop {
    pub(super) fn load(entries: &BTreeMap<&str, &[u8]>, name: &str, start: usize) -> Result<Self> {
        Self::load_with_options(entries, name, start, false)
    }

    pub(super) fn load_with_options(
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

    pub(super) fn sample(&mut self, step: f32) -> f32 {
        let sample = self.pcm.at(self.position);
        self.position += step;
        if self.position >= self.end {
            self.position = self.restart + (self.position - self.end) % (self.end - self.restart);
        }
        sample
    }

    pub(super) fn sample_cubic(&mut self, step: f32) -> f32 {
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

#[cfg(test)]
pub(super) fn synthetic_wav(rate: u32, samples: &[i16]) -> Vec<u8> {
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

#[cfg(test)]
mod tests {
    use super::*;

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
}
