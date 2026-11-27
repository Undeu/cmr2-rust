use std::{path::Path, sync::Mutex};

use macroquad::prelude::Vec3;

use super::super::physics::Impacts;
#[cfg(feature = "acoustics")]
use super::acoustics::{ImpactReflections, ImpactRoute};
use super::{Pcm, ramp};
use crate::{Result, archive, decode};

const TRACKS: usize = 4;
const SAMPLES: [[&str; 3]; TRACKS] = [
    ["collis1.wav", "collis3.wav", "collis5.wav"],
    ["swipe1.wav", "swipe2.wav", "swipe4.wav"],
    ["land1.wav", "land2.wav", "land3.wav"],
    ["swipe1.wav", "swipe2.wav", "swipe3.wav"],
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
}

impl ImpactCommands {
    pub fn send(&self, hits: Impacts) {
        let mut commands = self.0.lock().unwrap();
        for (command, (hit, minimum, heavy, max_gain)) in commands.iter_mut().zip([
            (hits.scenery, 0.45, 8.5, 0.85),
            (hits.scrape, 0.18, 2.7, 0.45),
            (hits.ground, 0.80, 5.5, 0.73),
            (hits.sign, 1.20, 18.0, 0.44),
        ]) {
            if hit.strength > minimum {
                let strength = ramp(hit.strength, minimum, heavy);
                // Fade up from silence at the threshold and reach the same peak on hard hits.
                let gain = (strength * (1.5 - 0.5 * strength) * max_gain * 255.0) as u8;
                if gain == 0 {
                    continue;
                }
                *command = Command {
                    sequence: command.sequence.wrapping_add(1),
                    gain,
                    pan: hit.pan,
                    variant: (strength * 3.0).min(2.0) as usize,
                    position: hit.position,
                };
            }
        }
    }

    pub fn reset(&self) {
        for command in self.0.lock().unwrap().iter_mut() {
            *command = Command {
                sequence: command.sequence.wrapping_add(1),
                ..Default::default()
            };
        }
    }
}

#[derive(Default)]
struct Voice {
    command: u32,
    variant: usize,
    cursor: f32,
    age: f32,
    gain: f32,
    pan: f32,
    position: Vec3,
}

pub(super) struct ImpactMixer {
    samples: Vec<[Pcm; 3]>,
    voices: [Voice; TRACKS],
}

impl ImpactMixer {
    pub fn load(game: &Path) -> Result<Self> {
        let data = decode(&game.join("Game/Bigfiles/common.bfl"))?;
        let entries = archive(&data)?;
        let samples = SAMPLES
            .into_iter()
            .map(|[light, medium, heavy]| {
                Ok([
                    Pcm::load(&entries, light)?,
                    Pcm::load(&entries, medium)?,
                    Pcm::load(&entries, heavy)?,
                ])
            })
            .collect::<Result<_>>()?;
        Ok(Self {
            samples,
            voices: Default::default(),
        })
    }

    pub fn receive(&mut self, commands: &ImpactCommands, flight_time: impl Fn(Vec3) -> f32) {
        let Ok(commands) = commands.0.try_lock() else {
            return;
        };
        let snapshot = *commands;
        drop(commands);
        for ((voice, samples), command) in self.voices.iter_mut().zip(&self.samples).zip(snapshot) {
            if command.sequence == voice.command {
                continue;
            }
            voice.command = command.sequence;
            let gain = f32::from(command.gain) / 255.0;
            // A single sustained contact can report impulses on several physics ticks.
            if gain == 0.0 || voice.gain == 0.0 || voice.age >= 0.12 || gain > 1.6 * voice.gain {
                voice.variant = command.variant;
                voice.cursor = -flight_time(command.position) * samples[voice.variant].rate;
                voice.age = 0.0;
                voice.gain = gain;
                voice.pan = command.pan;
                voice.position = command.position;
            }
        }
    }

    pub fn sample(&mut self, rate: f32) -> [f32; 2] {
        let mut stereo = [0.0; 2];
        self.sample_voices(rate, false, |_, value, pan| {
            stereo[0] += value * (0.67 - 0.30 * pan);
            stereo[1] += value * (0.67 + 0.30 * pan);
        });
        stereo
    }

    #[cfg(feature = "acoustics")]
    pub fn routes(&self, route: impl Fn(Vec3) -> ImpactRoute) -> [ImpactRoute; TRACKS] {
        self.voices.each_ref().map(|voice| {
            if voice.gain > 0.0 {
                route(voice.position)
            } else {
                ImpactRoute::default()
            }
        })
    }

    #[cfg(feature = "acoustics")]
    pub fn mix_spatial(
        &mut self,
        rate: f32,
        routes: &[ImpactRoute; TRACKS],
        out: &mut [f32; 8],
    ) -> ImpactReflections {
        let mut reflections = ImpactReflections::default();
        self.sample_voices(rate, true, |i, value, _| {
            let route = routes[i];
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

    fn sample_voices(&mut self, rate: f32, spatial: bool, mut mix: impl FnMut(usize, f32, f32)) {
        for (index, (voice, samples)) in self.voices.iter_mut().zip(&self.samples).enumerate() {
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
            mix(index, value, voice.pan);
            voice.cursor += pcm.rate / rate;
            if voice.cursor >= pcm.samples.len() as f32 {
                voice.gain = 0.0;
            }
        }
    }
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
        let signal = |scenery, scrape, ground, sign| Impacts {
            scenery: hit(scenery),
            scrape: hit(scrape),
            ground: hit(ground),
            sign: hit(sign),
        };
        let snapshot = || commands.0.lock().unwrap().map(|command| command.gain);

        commands.send(signal(0.85, 0.31, 1.04, 2.04));
        let light = snapshot();
        commands.send(signal(0.451, 0.181, 0.801, 1.201));
        assert_eq!(snapshot(), light);

        commands.send(signal(8.5, 2.7, 5.5, 18.0));
        let heavy = snapshot();
        assert_eq!(heavy, [216, 114, 186, 112]);
        for (light, heavy) in light.into_iter().zip(heavy) {
            assert!(light > 0 && f32::from(light) < 0.08 * f32::from(heavy));
        }
    }

    #[test]
    #[ignore = "requiert les données de l’installation PC"]
    fn plays_installed_collision_bank_and_clears_its_voices_on_restart() -> Result<()> {
        let game = crate::frontend::default_game().ok_or("Installation PC introuvable")?;
        let mut mixer = ImpactMixer::load(&game)?;
        let commands = ImpactCommands::default();
        let mut hits = Impacts::default();
        hits.scenery.record(9.0, 0.8, Vec3::ZERO);
        commands.send(hits);
        mixer.receive(&commands, |_| 0.0);
        let mut energy = [0.0; 2];
        for _ in 0..12_000 {
            let [left, right] = mixer.sample(48_000.0);
            energy[0] += left * left;
            energy[1] += right * right;
        }
        assert!(energy[0] > 0.1 && energy[0] > 3.0 * energy[1]);
        commands.reset();
        mixer.receive(&commands, |_| 0.0);
        assert_eq!(mixer.sample(48_000.0), [0.0; 2]);
        Ok(())
    }

    #[cfg(feature = "acoustics")]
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
}
