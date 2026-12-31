use std::{path::Path, sync::Mutex};

use glam::Vec3;

use super::super::physics::Impacts;
use super::acoustics::{ImpactReflections, ImpactRoute};
use super::calibration::{
    IMPACT_DECOR_MAX_SPL_DB, IMPACT_LANDING_MAX_SPL_DB, IMPACT_SCRAPE_MAX_SPL_DB,
    IMPACT_SIGN_MAX_SPL_DB, IMPACT_SOFT_MAX_SPL_DB, spl_to_linear,
};
use super::{ramp, wav::Pcm};
use crate::{Result, archive, decode};

const TRACKS: usize = 5;
const VOICES_PER_TRACK: usize = 2;
const TRACK_MAX_SPL_DB: [f32; TRACKS] = [
    IMPACT_DECOR_MAX_SPL_DB,
    IMPACT_SCRAPE_MAX_SPL_DB,
    IMPACT_LANDING_MAX_SPL_DB,
    IMPACT_SIGN_MAX_SPL_DB,
    IMPACT_SOFT_MAX_SPL_DB,
];
const SAMPLES: [[&str; 3]; TRACKS] = [
    ["collis1.wav", "collis3.wav", "collis5.wav"],
    ["swipe1.wav", "swipe2.wav", "swipe4.wav"],
    ["land1.wav", "land2.wav", "land3.wav"],
    ["swipe1.wav", "swipe2.wav", "swipe3.wav"],
    ["land1.wav", "land2.wav", "land3.wav"],
];

#[derive(Default)]
pub(super) struct ImpactCommands(Mutex<[Command; TRACKS]>);

#[derive(Clone, Copy, Default)]
struct Command {
    sequence: u32,
    gain: u8,
    pan: f32,
    variant: usize,
    position: Vec3,
    pending: bool,
}

impl ImpactCommands {
    pub fn send(&self, hits: Impacts) {
        let mut commands = self.0.lock().unwrap_or_else(|e| e.into_inner());
        for (command, (hit, minimum, heavy)) in commands.iter_mut().zip([
            (hits.scenery, 0.45, 8.5),
            (hits.scrape, 0.18, 2.7),
            (hits.ground, 0.80, 5.5),
            (hits.sign, 1.20, 18.0),
            (hits.soft, 0.70, 12.0),
        ]) {
            if hit.strength > minimum {
                let strength = ramp(hit.strength, minimum, heavy);
                // Fade up from silence at the threshold and reach full normalized fraction on hard hits.
                let gain = (strength * (1.5 - 0.5 * strength) * 255.0)
                    .round()
                    .clamp(0.0, 255.0) as u8;
                if gain == 0 || (command.pending && gain < command.gain) {
                    continue;
                }
                *command = Command {
                    sequence: command.sequence.wrapping_add(1),
                    gain,
                    pan: hit.pan,
                    variant: (strength * 3.0).min(2.0) as usize,
                    position: hit.position,
                    pending: true,
                };
            }
        }
    }

    pub fn reset(&self) {
        for command in self.0.lock().unwrap_or_else(|e| e.into_inner()).iter_mut() {
            *command = Command {
                sequence: command.sequence.wrapping_add(1),
                pending: true,
                ..Default::default()
            };
        }
    }
}

#[derive(Default)]
struct Voice {
    variant: usize,
    cursor: f32,
    age: f32,
    gain: f32,
    pan: f32,
    position: Vec3,
}

pub(super) struct ImpactMixer {
    samples: Vec<[Pcm; 3]>,
    track_commands: [u32; TRACKS],
    voices: [[Voice; VOICES_PER_TRACK]; TRACKS],
}

impl ImpactMixer {
    pub fn load(game: &Path) -> Result<Self> {
        let data = decode(&game.join("Game/Bigfiles/common.bfl"))?;
        let entries = archive(&data)?;
        let samples = SAMPLES
            .into_iter()
            .enumerate()
            .map(|(track_idx, [light, medium, heavy])| {
                let mut variants = [
                    Pcm::load(&entries, light)?,
                    Pcm::load(&entries, medium)?,
                    Pcm::load(&entries, heavy)?,
                ];
                if track_idx == 4 {
                    for pcm in &mut variants {
                        lowpass_pcm_muffled(pcm, 260.0);
                    }
                }
                for pcm in &mut variants {
                    pcm.normalize_peak(1.0, 24.0);
                }
                Ok(variants)
            })
            .collect::<Result<_>>()?;
        Ok(Self {
            samples,
            track_commands: [0; TRACKS],
            voices: Default::default(),
        })
    }

    pub fn receive(&mut self, commands: &ImpactCommands, flight_time: impl Fn(Vec3) -> f32) {
        let Ok(mut commands) = commands.0.try_lock() else {
            return;
        };
        let snapshot = *commands;
        for command in commands.iter_mut() {
            command.pending = false;
        }
        drop(commands);
        for ((((pool, track_seq), samples), command), max_spl_db) in self
            .voices
            .iter_mut()
            .zip(&mut self.track_commands)
            .zip(&self.samples)
            .zip(snapshot)
            .zip(TRACK_MAX_SPL_DB)
        {
            if command.sequence == *track_seq {
                continue;
            }
            *track_seq = command.sequence;
            let norm_gain = f32::from(command.gain) / 255.0;
            let gain = norm_gain * spl_to_linear(max_spl_db);
            if gain == 0.0 {
                for voice in pool.iter_mut() {
                    voice.gain = 0.0;
                }
                continue;
            }
            let newest = pool
                .iter()
                .filter(|v| v.gain > 0.0)
                .min_by(|a, b| a.age.total_cmp(&b.age));
            let free_slot = pool.iter().position(|v| v.gain == 0.0);
            let chosen = if let Some(slot) = free_slot {
                let allow = match newest {
                    None => true,
                    Some(v) => v.age >= 0.04 || gain > 1.3 * v.gain,
                };
                allow.then_some(slot)
            } else if let Some(v) = newest
                && (v.age >= 0.12 || gain > 1.6 * v.gain)
            {
                // Steal the oldest voice in the category.
                pool.iter()
                    .enumerate()
                    .max_by(|(_, a), (_, b)| a.age.total_cmp(&b.age))
                    .map(|(idx, _)| idx)
            } else {
                None
            };
            if let Some(slot) = chosen {
                let voice = &mut pool[slot];
                voice.variant = command.variant;
                voice.cursor = -flight_time(command.position) * samples[voice.variant].rate;
                voice.age = 0.0;
                voice.gain = gain;
                voice.pan = command.pan;
                voice.position = command.position;
            }
        }
    }

    pub fn routes(
        &self,
        route: impl Fn(Vec3) -> ImpactRoute,
    ) -> [[ImpactRoute; VOICES_PER_TRACK]; TRACKS] {
        self.voices.each_ref().map(|pool| {
            pool.each_ref().map(|voice| {
                if voice.gain > 0.0 {
                    route(voice.position)
                } else {
                    ImpactRoute::default()
                }
            })
        })
    }

    pub fn mix_spatial(
        &mut self,
        rate: f32,
        routes: &[[ImpactRoute; VOICES_PER_TRACK]; TRACKS],
        out: &mut [f32; 8],
    ) -> ImpactReflections {
        let mut reflections = ImpactReflections::default();
        self.sample_voices(rate, true, |track, slot, value, _| {
            let route = routes[track][slot];
            for (sample, gain) in out.iter_mut().zip(route.direct) {
                *sample += value * gain;
            }
            reflections.scene[route.tire] += value * route.reflection_gain;
            for (sample, gain) in reflections.diffuse.iter_mut().zip(route.diffuse) {
                *sample += value * gain;
            }
        });
        reflections
    }

    fn sample_voices(
        &mut self,
        rate: f32,
        spatial: bool,
        mut mix: impl FnMut(usize, usize, f32, f32),
    ) {
        for (track, (pool, samples)) in self.voices.iter_mut().zip(&self.samples).enumerate() {
            for (slot, voice) in pool.iter_mut().enumerate() {
                if voice.gain == 0.0 {
                    continue;
                }
                let pcm = &samples[voice.variant];
                voice.age += 1.0 / rate;
                if voice.cursor < 0.0 {
                    voice.cursor = if spatial {
                        voice.cursor + pcm.rate / rate
                    } else {
                        0.0
                    };
                    if spatial {
                        continue;
                    }
                }
                let attack = (voice.cursor / (0.001 * pcm.rate)).min(1.0);
                let value = pcm.at(voice.cursor) * voice.gain * attack;
                mix(track, slot, value, voice.pan);
                voice.cursor += pcm.rate / rate;
                if voice.cursor >= pcm.samples.len() as f32 {
                    voice.gain = 0.0;
                }
            }
        }
    }
}

fn lowpass_pcm_muffled(pcm: &mut Pcm, cutoff_hz: f32) {
    if pcm.samples.is_empty() || pcm.rate <= 0.0 {
        return;
    }
    let dt = 1.0 / pcm.rate;
    let rc = 1.0 / (std::f32::consts::TAU * cutoff_hz);
    let alpha = (dt / (rc + dt)).clamp(0.001, 1.0);
    let mut buf = pcm.samples.to_vec();
    for _ in 0..2 {
        let mut prev = 0.0_f32;
        for s in &mut buf {
            prev += alpha * (*s - prev);
            *s = prev;
        }
    }
    pcm.samples = std::sync::Arc::from(buf);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::physics::Impact;

    #[test]
    fn light_impacts_start_near_silence_and_heavy_impacts_keep_their_gain() {
        let commands = ImpactCommands::default();
        let hit = |strength| Impact {
            strength,
            ..Default::default()
        };
        let signal = |scenery, scrape, ground, sign, soft| Impacts {
            scenery: hit(scenery),
            scrape: hit(scrape),
            ground: hit(ground),
            sign: hit(sign),
            soft: hit(soft),
        };
        let snapshot = || commands.0.lock().unwrap().map(|command| command.gain);

        commands.send(signal(0.85, 0.31, 1.04, 2.04, 1.265));
        let light = snapshot();
        commands.send(signal(0.451, 0.181, 0.801, 1.201, 0.701));
        assert_eq!(snapshot(), light);

        commands.send(signal(8.5, 2.7, 5.5, 18.0, 12.0));
        let heavy = snapshot();
        assert_eq!(heavy, [255, 255, 255, 255, 255]);
        for (light, heavy) in light.into_iter().zip(heavy) {
            assert!(light > 0 && f32::from(light) < 0.08 * f32::from(heavy));
        }
    }

    #[test]
    #[ignore = "requiert les données de l’installation PC"]
    fn distant_impact_waits_for_arrival_and_keeps_the_contact_position() -> Result<()> {
        let game = crate::frontend::default_game().ok_or("Installation PC introuvable")?;
        let mut mixer = ImpactMixer::load(&game)?;
        let commands = ImpactCommands::default();
        let mut hits = Impacts::default();
        let contact = Vec3::NEG_X * 85.75;
        hits.scenery.record(9.0, 0.8, contact);
        commands.send(hits);
        mixer.receive(&commands, |position| {
            assert_eq!(position, contact);
            position.length() / 343.0
        });
        let routes = mixer.routes(|position| {
            assert_eq!(position, contact);
            ImpactRoute {
                direct: [0.0, 0.15, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                diffuse: [0.0, 0.1],
                tire: 2,
                reflection_gain: 0.6,
            }
        });
        let mut peak = 0.0_f32;
        for index in 0..24_000 {
            let mut out = [0.0; 8];
            let reflections = mixer.mix_spatial(48_000.0, &routes, &mut out);
            assert_eq!(out[0], 0.0);
            assert!((reflections.scene[2] - 4.0 * out[1]).abs() < 1e-6);
            assert!((reflections.diffuse[1] - (0.1 / 0.15) * out[1]).abs() < 1e-6);
            if index < 11_998 {
                assert_eq!(out[1], 0.0);
            }
            peak = peak.max(out[1].abs());
        }
        assert!(peak > 0.025);
        Ok(())
    }

    #[test]
    fn send_preserves_peak_gain_until_received() {
        let commands = ImpactCommands::default();
        let mut heavy = Impacts::default();
        heavy.scenery.record(8.5, 0.0, Vec3::ZERO);
        commands.send(heavy);
        let peak = commands.0.lock().unwrap()[0].gain;
        assert_eq!(peak, 255);

        let mut light = Impacts::default();
        light.scenery.record(1.0, 0.0, Vec3::ZERO);
        commands.send(light);
        assert_eq!(commands.0.lock().unwrap()[0].gain, peak);

        // Once consumed by receive(), a subsequent light hit is accepted.
        let pcm = Pcm {
            samples: std::sync::Arc::from(vec![0.5; 4_000]),
            rate: 22_050.0,
        };
        let mut mixer = ImpactMixer {
            samples: (0..TRACKS).map(|_| [pcm.clone(), pcm.clone(), pcm.clone()]).collect(),
            track_commands: [0; TRACKS],
            voices: Default::default(),
        };
        mixer.receive(&commands, |_| 0.0);
        assert!(
            (mixer.voices[0][0].gain - spl_to_linear(IMPACT_DECOR_MAX_SPL_DB)).abs() < 1e-3,
            "scenery impact voice should scale to IMPACT_DECOR_MAX_SPL_DB"
        );
        commands.send(light);
        assert!(commands.0.lock().unwrap()[0].gain < peak);
    }

    #[test]
    fn pool_plays_two_overlapping_impacts_per_category_and_resets_all_voices() {
        let pcm = Pcm {
            samples: std::sync::Arc::from(vec![0.5; 22_050]),
            rate: 22_050.0,
        };
        let mut mixer = ImpactMixer {
            samples: (0..TRACKS).map(|_| [pcm.clone(), pcm.clone(), pcm.clone()]).collect(),
            track_commands: [0; TRACKS],
            voices: Default::default(),
        };
        let commands = ImpactCommands::default();
        let mut first = Impacts::default();
        first.scenery.record(6.0, -0.5, Vec3::ZERO);
        commands.send(first);
        mixer.receive(&commands, |_| 0.0);
        let routes = mixer.routes(|_| ImpactRoute {
            direct: [1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            diffuse: [0.0, 0.0],
            tire: 0,
            reflection_gain: 0.0,
        });
        // Advance 50 ms so the first voice is still ringing and past the 40 ms debounce.
        for _ in 0..2_400 {
            let mut out = [0.0; 8];
            let _ = mixer.mix_spatial(48_000.0, &routes, &mut out);
        }
        let mut second = Impacts::default();
        second.scenery.record(6.0, 0.5, Vec3::ZERO);
        commands.send(second);
        mixer.receive(&commands, |_| 0.0);

        assert!(mixer.voices[0][0].gain > 0.0 && mixer.voices[0][1].gain > 0.0);
        let mut frame = [0.0; 8];
        let _ = mixer.mix_spatial(48_000.0, &routes, &mut frame);
        assert!(frame[0].abs() > 0.0 && frame[1].abs() > 0.0);

        commands.reset();
        mixer.receive(&commands, |_| 0.0);
        assert!(mixer.voices.iter().flatten().all(|v| v.gain == 0.0));
        let mut cleared = [0.0; 8];
        let _ = mixer.mix_spatial(48_000.0, &routes, &mut cleared);
        assert_eq!(cleared, [0.0; 8]);
    }
}
