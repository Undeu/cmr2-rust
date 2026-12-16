use crate::gfx::rand::rand;

use super::{engine::REDLINE_RPM, physics::STEP, powertrain::Powertrain};

pub(super) const PLAYBACK_HZ: f32 = 22_050.0;
pub(super) const EXHAUST_TICK: f32 = 1.0 / 25.0;
pub(super) const SHIFT_POP: usize = 4;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) struct ExhaustSound {
    pub detonation: u32,
    pub chatter: u32,
}

pub(super) struct Exhaust {
    durations: [f32; 5],
    gear: i8,
    overrun: bool,
    quiet: bool,
    timer: f32,
    remaining: f32,
    sample: u32,
    sequence: u32,
    gain: u8,
    high_revs: bool,
    higher_gear: bool,
    chatter_played: bool,
    load_level: f32,
    chatter: u32,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn repeats_detonations_on_overrun_and_clears_them_on_reset() {
        let mut exhaust = Exhaust::new([0.25; 5]);
        exhaust.gear = 3;
        exhaust.step(7_000.0, 3, true, false, true);
        assert_eq!(exhaust.audio_command() as u8, 0);
        let mut flashes = exhaust.step(7_000.0, 3, false, false, true);
        assert_eq!(exhaust.audio_command() as u8, 255);
        for _ in 0..120 {
            // After entering above the high threshold, stay below it but above the low one.
            flashes += exhaust.step(5_200.0, 3, false, false, true);
        }
        assert!(exhaust.sequence >= 3);
        assert!(flashes <= 3);
        assert_eq!(exhaust.chatter & 1, 1);
        exhaust.step(3_000.0, 3, false, false, true);
        assert_eq!(exhaust.audio_command() as u8, 0);
        exhaust.reset();
        assert_eq!(exhaust.chatter & 1, 0);
        assert_eq!(exhaust.audio_command() as u8, 0);
    }

    #[test]
    fn upshift_plays_only_one_pop_through_the_ignition_cut() {
        let mut exhaust = Exhaust::new([0.05; 5]);
        exhaust.step(7_000.0, 1, true, false, true);
        assert_eq!(exhaust.step(7_000.0, 2, false, true, true), 2);
        assert_eq!(exhaust.sample, SHIFT_POP as u32);
        assert_eq!(exhaust.gain, 255);
        for _ in 0..14 {
            assert_eq!(exhaust.step(6_500.0, 2, false, true, true), 0);
        }
        exhaust.step(6_500.0, 2, true, false, true);
        assert_eq!(exhaust.sequence, 1);
        assert_eq!(exhaust.chatter, 0);
        assert_eq!(exhaust.gain, 0);
    }
}

impl Exhaust {
    pub fn new(durations: [f32; 5]) -> Self {
        Self {
            durations,
            gear: 0,
            overrun: false,
            quiet: false,
            timer: 0.0,
            remaining: 0.0,
            sample: 0,
            sequence: 0,
            gain: 0,
            high_revs: false,
            higher_gear: false,
            chatter_played: false,
            load_level: 0.0,
            chatter: 0,
        }
    }

    pub fn reset(&mut self) {
        let sequence = self.sequence.wrapping_add(1);
        let chatter = self.chatter.wrapping_add(2) & !1;
        *self = Self::new(self.durations);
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

    pub fn update(&mut self, powertrain: &Powertrain) -> u8 {
        let engine = &powertrain.engine;
        self.step(
            engine.rpm() * REDLINE_RPM / engine.spec.redline_rpm,
            powertrain.selected_gear,
            engine.combustion >= 0.05 || engine.limiter_cut,
            powertrain.is_shifting(),
            engine.spec.turbo,
        )
    }

    // PC Surface_UpdatePlayerEngineSounds. Its RPM input is scaled by the
    // original engine limit. Timers there are in centiseconds.
    fn step(&mut self, rpm: f32, gear: i8, throttle_open: bool, shifting: bool, turbo: bool) -> u8 {
        let revs = (6_500.0 * rpm / REDLINE_RPM).clamp(2_000.0, 8_500.0);
        self.remaining = (self.remaining - STEP).max(0.0);
        let upshift = shifting && self.gear > 0 && gear > self.gear;
        self.gear = gear;
        if upshift {
            self.overrun = false;
            self.start_voice(SHIFT_POP);
            self.gain = 255;
            self.chatter &= !1;
            return 2;
        }
        // The ignition cut used by the Rust gearbox is not a lift of the pedal.
        if shifting || (self.sample == SHIFT_POP as u32 && self.remaining > 0.0) {
            if self.sample != SHIFT_POP as u32 {
                self.remaining = 0.0;
            }
            self.gain = if self.remaining > 0.0 { 255 } else { 0 };
            return 0;
        }
        if !turbo {
            self.gain = 0;
            return 0;
        }
        self.timer -= STEP;
        if self.timer <= 0.0 {
            self.quiet = !self.quiet && revs < 4_000.0;
            self.timer = if self.quiet {
                (10.0 + (3_000.0 - revs.max(3_000.0)) * 0.005) * 0.01
            } else {
                (5 + rand() % 10) as f32 * 0.01
            };
        }

        let (high, low) = if gear == 0 {
            (3_000.0, 2_800.0)
        } else {
            (5_000.0, 3_000.0)
        };
        let mut flashes = 0;
        if self.overrun {
            self.overrun = revs >= low && !throttle_open;
        } else if !throttle_open && revs > high {
            self.overrun = true;
            self.quiet = false;
            self.timer = (10 + rand() % 10) as f32 * 0.01;
            if rand() % 100 < 75 {
                flashes = 2 + (rand() % 2) as u8;
            }
        }
        if self.overrun && !self.quiet && self.remaining == 0.0 {
            self.start_voice((rand() % SHIFT_POP as u32) as usize);
        }
        if !self.overrun && !throttle_open {
            self.remaining = 0.0;
        }
        self.gain = if self.remaining > 0.0 && (!self.overrun || !self.quiet) {
            255
        } else {
            0
        };

        // The turbo chatter is a separate one-shot on dropping the smoothed load.
        self.higher_gear |= gear > 1;
        self.high_revs |= revs + 2_000.0 > 5_000.0;
        let load = f32::from(throttle_open);
        self.load_level +=
            (load - self.load_level).clamp(-0.10 * STEP / EXHAUST_TICK, 0.20 * STEP / EXHAUST_TICK);
        if self.load_level > 0.0 {
            self.chatter_played = false;
        } else if self.higher_gear && self.high_revs && !self.chatter_played {
            self.chatter = (self.chatter & !1).wrapping_add(2) | 1;
            self.chatter_played = true;
            self.higher_gear = false;
            self.high_revs = false;
        }
        flashes
    }

    fn start_voice(&mut self, sample: usize) {
        self.sample = sample as u32;
        self.sequence = self.sequence.wrapping_add(1);
        self.remaining = self.durations[sample];
    }
}
