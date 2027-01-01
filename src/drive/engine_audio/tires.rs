use std::{fs, path::Path};

use crate::{Result, archive};

use super::{
    super::terrain::SurfaceKind,
    calibration::{
        DEFAULT_NOMINAL_RMS, TIRE_ASPHALT_MAX_SPL_DB, TIRE_ROLLING_BASE_SPL_DB,
        TIRE_SURFACE_MAX_SPL_DB, spl_to_linear,
    },
    ramp,
    wav::SampleLoop,
};

// Exterior samples from the installed surface bank. Winter groups follow the
// PC surface-class redirects for grainy snow, packed snow, deep snow and rock.
pub(super) const TIRE_SAMPLES: [&str; 6] = [
    "13_sko00.wav",
    "04_o00.wav",
    "22_o00.wav",
    "17_o00.wav",
    "19_o00.wav",
    "25_o00.wav",
];

pub(super) struct TireMixer {
    loops: [[SampleLoop; TIRE_SAMPLES.len()]; 4],
    levels: [[f32; TIRE_SAMPLES.len()]; 4],
}

impl TireMixer {
    pub(super) fn load(path: &Path) -> Result<Self> {
        // Unlike the car archives, the installed surface bank is a raw BFL.
        let data = fs::read(path)?;
        let entries = archive(&data)?;
        let [road, gravel, ice, snow, deep_snow, rock] =
            TIRE_SAMPLES.map(|name| SampleLoop::load(&entries, name, 0));
        let mut base = [road?, gravel?, ice?, snow?, deep_snow?, rock?];
        for sample in &mut base {
            sample.pcm.normalize_rms(DEFAULT_NOMINAL_RMS, 24.0);
        }
        let wheel = |fraction: f32| {
            let mut samples = base.clone();
            // Offset identical recordings so two sliding tires don't produce identical signals.
            for sample in &mut samples {
                sample.position = sample.end * fraction;
            }
            samples
        };
        Ok(Self {
            loops: [wheel(0.0), wheel(0.23), wheel(0.51), wheel(0.76)],
            levels: [[0.0; TIRE_SAMPLES.len()]; 4],
        })
    }

    pub(super) fn sample(
        &mut self,
        step: f32,
        targets: [[f32; TIRE_SAMPLES.len()]; 4],
        smoothing: f32,
    ) -> [f32; 4] {
        // Loops are normalized to DEFAULT_NOMINAL_RMS while targets are in HDR SPL linear RMS.
        let norm_scale = 1.0 / DEFAULT_NOMINAL_RMS;
        std::array::from_fn(|wheel| {
            self.levels[wheel]
                .iter_mut()
                .zip(&mut self.loops[wheel])
                .zip(targets[wheel])
                .map(|((level, sample), target)| {
                    *level += (target - *level) * smoothing;
                    if target == 0.0 && level.abs() < 1e-5 {
                        *level = 0.0;
                        return 0.0;
                    }
                    *level * norm_scale * sample.sample(step)
                })
                .sum()
        })
    }
}

pub(super) fn tire_surface_levels(
    kind: SurfaceKind,
    slip_speed: f32,
    rolling_speed: f32,
    speed: f32,
) -> [f32; TIRE_SAMPLES.len()] {
    let hard_road = matches!(kind, SurfaceKind::Asphalt | SurfaceKind::Road);
    let gain = if hard_road {
        ramp(slip_speed, 1.4, 6.5) * ramp(speed.max(slip_speed * 3.6), 3.0, 16.0)
    } else {
        ramp(slip_speed, 0.75, 8.0) * ramp(speed, 3.0, 16.0)
    };
    let max_hard_road = spl_to_linear(TIRE_ASPHALT_MAX_SPL_DB);
    let max_loose = spl_to_linear(TIRE_SURFACE_MAX_SPL_DB);
    let rolling_base = spl_to_linear(TIRE_ROLLING_BASE_SPL_DB);
    let (layer, level) = match kind {
        SurfaceKind::Asphalt => (5, max_hard_road * gain),
        SurfaceKind::Road => (0, max_hard_road * gain),
        SurfaceKind::Ice | SurfaceKind::GrainySnow => {
            let rolling = rolling_base * ramp(rolling_speed, 1.5, 25.0);
            (2, rolling + (max_loose - rolling) * gain)
        }
        SurfaceKind::PackedSnow => {
            let rolling = rolling_base * ramp(rolling_speed, 1.5, 25.0);
            (3, rolling + (max_loose - rolling) * gain)
        }
        SurfaceKind::SnowBank | SurfaceKind::SnowField | SurfaceKind::SnowScrub => {
            let rolling = rolling_base * ramp(rolling_speed, 1.5, 25.0);
            (4, rolling + (max_loose - rolling) * gain)
        }
        SurfaceKind::Rock => {
            let rolling = rolling_base * ramp(rolling_speed, 1.5, 25.0);
            (5, rolling + (max_loose - rolling) * gain)
        }
        SurfaceKind::Gravel
        | SurfaceKind::Soil
        | SurfaceKind::SoilGrassEdge
        | SurfaceKind::Grass
        | SurfaceKind::Mud
        | SurfaceKind::ShallowWater
        | SurfaceKind::DeepWater
        | SurfaceKind::Default => {
            let rolling = rolling_base * ramp(rolling_speed, 1.5, 25.0);
            (1, rolling + (max_loose - rolling) * gain)
        }
    };
    let mut levels = [0.0; TIRE_SAMPLES.len()];
    levels[layer] = level;
    levels
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tire_surface_levels_classifies_all_17_surface_kinds() {
        let cases = [
            (SurfaceKind::Asphalt, 5, false),
            (SurfaceKind::Road, 0, false),
            (SurfaceKind::Gravel, 1, true),
            (SurfaceKind::Soil, 1, true),
            (SurfaceKind::SoilGrassEdge, 1, true),
            (SurfaceKind::Grass, 1, true),
            (SurfaceKind::Rock, 5, true),
            (SurfaceKind::PackedSnow, 3, true),
            (SurfaceKind::GrainySnow, 2, true),
            (SurfaceKind::Ice, 2, true),
            (SurfaceKind::SnowBank, 4, true),
            (SurfaceKind::SnowField, 4, true),
            (SurfaceKind::SnowScrub, 4, true),
            (SurfaceKind::Mud, 1, true),
            (SurfaceKind::ShallowWater, 1, true),
            (SurfaceKind::DeepWater, 1, true),
            (SurfaceKind::Default, 1, true),
        ];
        assert_eq!(cases.len(), 17);
        for (kind, expected_layer, has_rolling) in cases {
            let rolling_only = tire_surface_levels(kind, 0.0, 20.0, 20.0);
            if has_rolling {
                assert!(
                    rolling_only[expected_layer] > 0.0,
                    "{kind:?} should emit rolling noise on layer {expected_layer}"
                );
            } else {
                assert_eq!(
                    rolling_only[expected_layer], 0.0,
                    "{kind:?} should stay silent without slip"
                );
            }
            for (layer, &level) in rolling_only.iter().enumerate() {
                if layer != expected_layer {
                    assert_eq!(level, 0.0, "{kind:?} leaked onto layer {layer}");
                }
            }
            let with_slip = tire_surface_levels(kind, 12.0, 20.0, 20.0);
            assert!(
                with_slip[expected_layer] > rolling_only[expected_layer],
                "{kind:?} should increase on slip"
            );
            let max_spl = if matches!(kind, SurfaceKind::Asphalt | SurfaceKind::Road) {
                TIRE_ASPHALT_MAX_SPL_DB
            } else {
                TIRE_SURFACE_MAX_SPL_DB
            };
            let max_lin = spl_to_linear(max_spl);
            assert!(
                with_slip[expected_layer] <= max_lin + 1e-6,
                "{kind:?} exceeded max SPL ({max_spl} dB): {}",
                with_slip[expected_layer]
            );
        }
    }

    #[test]
    fn asphalt_squeals_earlier_and_louder_than_rock_while_staying_silent_when_rolling() {
        let asphalt_at = |slip: f32, speed: f32| tire_surface_levels(SurfaceKind::Asphalt, slip, speed, speed)[5];
        let rock_at = |slip: f32, speed: f32| tire_surface_levels(SurfaceKind::Rock, slip, speed, speed)[5];

        assert_eq!(asphalt_at(0.0, 20.0), 0.0);
        assert_eq!(asphalt_at(1.0, 20.0), 0.0);

        let asph_corner = asphalt_at(2.8, 20.0);
        let rock_corner = rock_at(2.8, 20.0);
        assert!(asph_corner > 0.0, "asphalt should squeal at peak-grip slip 2.8 m/s");
        assert!(
            asph_corner > rock_corner,
            "asphalt ({asph_corner}) should be louder than rock ({rock_corner}) at 2.8 m/s slip"
        );

        let asph_full = asphalt_at(8.0, 20.0);
        let rock_full = rock_at(8.0, 20.0);
        assert!(
            (asph_full - spl_to_linear(TIRE_ASPHALT_MAX_SPL_DB)).abs() < 1e-4,
            "asphalt full squeal should match TIRE_ASPHALT_MAX_SPL_DB: {asph_full}"
        );
        assert!(
            (rock_full - spl_to_linear(TIRE_SURFACE_MAX_SPL_DB)).abs() < 1e-4,
            "rock full slip should stay at TIRE_SURFACE_MAX_SPL_DB: {rock_full}"
        );
        assert!(asph_full > rock_full);
    }
}
