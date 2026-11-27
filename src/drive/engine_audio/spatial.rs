// Speaker bits in WAVEFORMATEXTENSIBLE order. The rear buses can use the
// side pair on a 5.1 layout, which has only one surround pair.
pub(super) const FRONT_LEFT: u32 = 0x01;
pub(super) const FRONT_RIGHT: u32 = 0x02;
pub(super) const CENTER: u32 = 0x04;
const BACK_LEFT: u32 = 0x10;
const BACK_RIGHT: u32 = 0x20;
const FRONT_LEFT_OF_CENTER: u32 = 0x40;
const FRONT_RIGHT_OF_CENTER: u32 = 0x80;
const BACK_CENTER: u32 = 0x100;
const SIDE_LEFT: u32 = 0x200;
const SIDE_RIGHT: u32 = 0x400;
const MAIN_SPEAKERS: u32 = FRONT_LEFT
    | FRONT_RIGHT
    | CENTER
    | BACK_LEFT
    | BACK_RIGHT
    | FRONT_LEFT_OF_CENTER
    | FRONT_RIGHT_OF_CENTER
    | BACK_CENTER
    | SIDE_LEFT
    | SIDE_RIGHT;
const BLEED: f32 = 0.25;

#[derive(Clone, Copy, Default)]
pub(super) struct CarSound {
    pub engine: f32,
    pub exhaust: f32,
    pub tires: [f32; 4],
    pub impact: [f32; 2],
}

pub(super) struct SpatialMix {
    routes: Vec<[f32; 8]>,
}

pub(super) fn speaker_order(channels: usize, mask: u32) -> Vec<u32> {
    if channels <= 1 {
        return vec![CENTER; channels];
    }
    if mask.count_ones() as usize == channels && mask & (FRONT_LEFT | FRONT_RIGHT | CENTER) != 0 {
        return (0..32)
            .map(|bit| 1 << bit)
            .filter(|bit| mask & bit != 0)
            .collect();
    }
    let mut speakers = vec![0; channels];
    speakers[..2].copy_from_slice(&[FRONT_LEFT, FRONT_RIGHT]);
    speakers
}

impl SpatialMix {
    #[cfg(feature = "acoustics")]
    pub fn channels(&self) -> usize {
        self.routes.len()
    }

    pub fn new(speakers: &[u32], exhaust_pan: f32) -> Self {
        // Sources: front tires, engine, rear tires, exhaust, left/right impacts.
        let mut routes = vec![[0.0_f32; 8]; speakers.len()];
        let index = |speaker| speakers.iter().position(|&bit| bit == speaker);
        let front_left = index(FRONT_LEFT);
        let front_right = index(FRONT_RIGHT);
        let center = index(CENTER);
        let rear_left = index(BACK_LEFT).or_else(|| index(SIDE_LEFT));
        let rear_right = index(BACK_RIGHT).or_else(|| index(SIDE_RIGHT));
        let rear_center = index(BACK_CENTER);

        if let Some(channel) = center {
            routes[channel][2] = 1.0;
            routes[channel][6..].fill(0.55);
        } else {
            for channel in [front_left, front_right].into_iter().flatten() {
                routes[channel][2] = 0.707;
            }
        }
        for (front, rear, front_bus, rear_bus, exhaust_gain) in [
            (front_left, rear_left, 0, 3, 0.65 - 0.30 * exhaust_pan),
            (front_right, rear_right, 1, 4, 0.65 + 0.30 * exhaust_pan),
        ] {
            let impact_bus = 6 + front_bus;
            if let Some(channel) = front.or(center) {
                routes[channel][front_bus] = if front.is_some() { 1.0 } else { 0.38 };
            }
            if let Some(channel) = front {
                routes[channel][impact_bus] = 1.0;
            }
            if let Some(channel) = rear.or(rear_center) {
                routes[channel][impact_bus] = 0.50;
            }
            if let Some(channel) = rear.or(rear_center).or(front).or(center) {
                let gain = if rear.is_some() { 1.0 } else { 0.60 };
                routes[channel][rear_bus] = gain;
                routes[channel][5] += gain * exhaust_gain;
            }
        }
        // Keep the direct levels, including both panned feeds of the exhaust.
        // The LFE route stays empty so the playback system handles bass management.
        for source in 0..8 {
            let strongest = routes.iter().map(|route| route[source]).fold(0.0, f32::max);
            for (route, &speaker) in routes.iter_mut().zip(speakers) {
                if speaker & MAIN_SPEAKERS != 0 && route[source] == 0.0 {
                    route[source] = strongest * BLEED;
                }
            }
        }
        Self { routes }
    }

    pub fn frame(&self, sound: CarSound) -> impl Iterator<Item = f32> + '_ {
        let [fl, fr, rl, rr] = sound.tires;
        let [left, right] = sound.impact;
        let buses = [fl, fr, sound.engine, rl, rr, sound.exhaust, left, right];
        self.routes.iter().map(move |route| {
            route
                .iter()
                .zip(buses)
                .map(|(gain, value)| gain * value)
                .sum::<f32>()
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_tire_keeps_its_direct_channel_and_bleeds_to_other_main_speakers() {
        for mask in [0x3f_u32, 0x60f, 0x63f] {
            let speakers = speaker_order(mask.count_ones() as usize, mask);
            let mix = SpatialMix::new(&speakers, 0.0);
            for (wheel, channel) in [0, 1, 4, 5].into_iter().enumerate() {
                let mut sound = CarSound::default();
                sound.tires[wheel] = 0.5;
                let actual: Vec<_> = mix.frame(sound).collect();
                let mut expected = vec![0.125; speakers.len()];
                expected[channel] = 0.5;
                expected[3] = 0.0;
                assert_eq!(actual, expected);
            }
        }
    }

    #[test]
    fn centers_engine_and_pans_exhaust_independently() {
        let mix = SpatialMix::new(&speaker_order(6, 0x60f), -0.6);
        let engine: Vec<_> = mix
            .frame(CarSound {
                engine: 0.5,
                ..Default::default()
            })
            .collect();
        assert_eq!(
            [engine[0], engine[1], engine[2], engine[4], engine[5]],
            [0.125, 0.125, 0.5, 0.125, 0.125]
        );
        assert_eq!(engine[3], 0.0);
        let exhaust: Vec<_> = mix
            .frame(CarSound {
                exhaust: 0.5,
                ..Default::default()
            })
            .collect();
        assert_eq!(exhaust[..3], [exhaust[4] * 0.25; 3]);
        assert!((exhaust[4] - 0.415).abs() < f32::EPSILON);
        assert!((exhaust[5] - 0.235).abs() < f32::EPSILON);

        assert_eq!(exhaust[3], 0.0);
    }

    #[test]
    fn folds_down_to_stereo_or_mono() {
        let sound = CarSound {
            engine: 0.5,
            tires: [0.0, 0.0, 0.4, 0.0],
            ..Default::default()
        };
        let stereo = SpatialMix::new(&speaker_order(2, 0), 0.0);
        let stereo: Vec<_> = stereo.frame(sound).collect();
        assert!(stereo[0] > stereo[1] && stereo[1] > 0.0);
        let mono = SpatialMix::new(&speaker_order(1, 0), 0.0);
        assert!(mono.frame(sound).next().unwrap() > 0.5);
        assert_eq!(speaker_order(6, 0), [FRONT_LEFT, FRONT_RIGHT, 0, 0, 0, 0]);
    }
}
