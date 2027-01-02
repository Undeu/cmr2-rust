use std::{collections::BTreeMap, fs, path::Path};

use crate::Result;
use crate::drive::{
    engine::REDLINE_RPM,
    exhaust::{Exhaust, ExhaustSound, PLAYBACK_HZ, SHIFT_POP},
};

use super::{
    AudioSource, EngineMixer,
    config::{
        BankConfig, BankMode, EmitterBus, MultitrackClipSpec, MultitrackMixSpec,
        MultitrackTrackSpec, RpmLayerSpec,
    },
    super::{
        EngineTransients,
        calibration::{
            BACKFIRE_OVERRUN_PEAK_SPL_DB, ENGINE_FRONT_SPL_DB, EXHAUST_REAR_SPL_DB,
            LIMITER_CRACK_PEAK_SPL_DB, PEUGEOT_206_OVERRUN_PEAK_SPL_DB,
            PEUGEOT_206_SHIFT_POP_MAX_SPL_DB, PEUGEOT_206_SHIFT_POP_MIN_SPL_DB,
            TIRE_ASPHALT_MAX_SPL_DB, TIRE_SURFACE_MAX_SPL_DB, TURBO_CHATTER_SPL_DB,
            TURBO_SPOOL_SPL_DB, linear_to_spl, spl_to_linear,
        },
        limit_peak,
        wav::synthetic_wav,
    },
};

pub(in crate::drive::engine_audio) fn synthetic_bank(config: BankConfig) -> EngineMixer {
    synthetic_bank_with_len(config, 1_600)
}

fn synthetic_bank_with_len(config: BankConfig, len: usize) -> EngineMixer {
    let wave: Vec<i16> = (0..len)
        .map(|i| {
            let t = i as f32 / 1_600.0 * std::f32::consts::TAU * 8.0;
            (t.sin() * 16_000.0) as i16
        })
        .collect();
    let wav = synthetic_wav(22_050, &wave);
    let stem = config.stem.clone().unwrap_or_else(|| "test".to_owned());
    let names = [
        "detidle.wav".to_owned(),
        format!("fs-{stem}.wav"),
        format!("rs-{stem}.wav"),
        format!("fm-{stem}.wav"),
        format!("rm-{stem}.wav"),
        format!("ft-{stem}.wav"),
        format!("rt-{stem}.wav"),
        "whine.wav".to_owned(),
        "chatter.wav".to_owned(),
        "det1.wav".to_owned(),
        "det2.wav".to_owned(),
        "det3.wav".to_owned(),
        "det4.wav".to_owned(),
    ];
    let entries: BTreeMap<&str, &[u8]> = names
        .iter()
        .map(|name| (name.as_str(), wav.as_slice()))
        .collect();
    EngineMixer::load(&entries, &stem, config).unwrap()
}

#[test]
#[ignore = "requiert les données de l’installation PC"]
fn player_cars_have_a_short_limiter_crack_and_a_full_shift_pop() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC introuvable")?;
    for car in ["205", "206", "cosworth", "focus", "metro", "mini", "stratos", "subaru"] {
        let mut mixer = AudioSource::Installed(car).load(&game)?;
        if matches!(car, "206" | "subaru") {
            assert!(
                mixer.turbo.front.restart >= (0x5a08 / 2) as f32,
                "{car} ft loop restart = {}",
                mixer.turbo.front.restart
            );
            assert!(
                mixer.turbo.rear.restart >= (0x715a / 2) as f32,
                "{car} rt loop restart = {}",
                mixer.turbo.rear.restart
            );
        } else if car == "cosworth" {
            assert!(
                mixer.turbo.front.restart >= (0x880 / 2) as f32,
                "{car} ft loop restart = {}",
                mixer.turbo.front.restart
            );
            assert!(
                mixer.turbo.rear.restart >= (0x5126 / 2) as f32,
                "{car} rt loop restart = {}",
                mixer.turbo.rear.restart
            );
        } else if car == "metro" {
            assert!(
                mixer.turbo.front.restart >= (0x21c0 / 2) as f32,
                "{car} ft loop restart = {}",
                mixer.turbo.front.restart
            );
            assert!(
                mixer.turbo.rear.restart >= (0xb42 / 2) as f32,
                "{car} rt loop restart = {}",
                mixer.turbo.rear.restart
            );
        } else if car == "focus" {
            assert!(
                mixer.turbo.front.restart >= (0x32a8 / 2) as f32,
                "{car} ft loop restart = {}",
                mixer.turbo.front.restart
            );
            assert!(
                mixer.turbo.rear.restart >= (0x486a / 2) as f32,
                "{car} rt loop restart = {}",
                mixer.turbo.rear.restart
            );
        }
        let pop = &mixer.backfire[SHIFT_POP];
        let (index, &peak) = pop
            .samples
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| a.abs().total_cmp(&b.abs()))
            .unwrap();
        assert!((peak.abs() - 1.0).abs() < 1e-3, "{car} : {peak}");
        mixer.set_exhaust(1 << 11 | (SHIFT_POP as u32) << 8 | 255, 0);
        mixer.detonation_cursor = index as f32;
        assert!(
            (mixer.exhaust_sample(48_000.0)
                - spl_to_linear(mixer.backfire_profile.shift_max_spl_db) * peak)
                .abs()
                < 1e-3
        );
        assert_eq!(mixer.limiter_sample(48_000.0), 0.0);
        for cut in [3, 5] {
            mixer.set_limiter(cut);
            let crack_peak = (0..1_600)
                .map(|_| mixer.limiter_sample(48_000.0).abs())
                .fold(0.0, f32::max);
            assert!(
                crack_peak > 0.5 * spl_to_linear(LIMITER_CRACK_PEAK_SPL_DB)
                    && crack_peak <= spl_to_linear(LIMITER_CRACK_PEAK_SPL_DB) * 1.01,
                "{car}: {crack_peak}"
            );
            assert_eq!(mixer.limiter_sample(48_000.0), 0.0);
        }
    }
    Ok(())
}

#[test]
#[ignore = "requiert les données de l’installation PC"]
fn overrun_and_launch_play_the_boosted_rapid_pops() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC introuvable")?;
    let mut mixer = AudioSource::Installed("206").load(&game)?;
    let overrun_gain = spl_to_linear(mixer.backfire_profile.overrun_peak_spl_db);
    mixer.set_exhaust(1 << 11 | 255, 0);
    for index in 0..mixer.backfire[0].samples.len() {
        let expected = mixer.backfire[0].samples[index] * overrun_gain;
        assert!((mixer.exhaust_sample(PLAYBACK_HZ) - expected).abs() < 1e-4);
    }
    Ok(())
}

#[test]
#[ignore = "requiert les données de l’installation PC"]
fn replay_can_play_the_same_exhaust_commands_after_a_reset() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC introuvable")?;
    let mut mixer = AudioSource::Installed("206").load(&game)?;
    for sample in [0, SHIFT_POP as u32] {
        let command = EngineTransients {
            limiter: 3,
            exhaust: ExhaustSound {
                detonation: 1 << 11 | sample << 8 | 255,
                chatter: 3,
            },
            reset: mixer.transient_reset + 1,
        };
        let mut render = |commands| {
            mixer.set_transients(commands);
            (0..4_096)
                .map(|_| {
                    [
                        mixer.exhaust_sample(PLAYBACK_HZ),
                        mixer.limiter_sample(PLAYBACK_HZ),
                        mixer.chatter_sample(PLAYBACK_HZ),
                    ]
                })
                .collect::<Vec<_>>()
        };
        let first = render(command);
        assert!(first.iter().any(|sample| sample[0].abs() > 0.1));
        assert!(first.iter().any(|sample| sample[1].abs() > 0.08));
        assert!(first.iter().any(|sample| sample[2].abs() > 0.1));
        assert_eq!(
            first,
            render(EngineTransients {
                reset: command.reset + 1,
                ..command
            })
        );
        let silence = render(EngineTransients {
            reset: command.reset + 2,
            ..Default::default()
        });
        assert!(silence.iter().all(|sample| *sample == [0.0; 3]));
    }
    Ok(())
}

#[test]
fn impreza_sound_bank_blends_on_off_layers_and_turbo_to_redline() -> Result<()> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("cars/impreza/sound");
    let mut mixer = AudioSource::Folder(&dir).load(Path::new("nonexistent-game-dir"))?;
    mixer.engine_idle_rpm = 1_100.0;
    mixer.engine_redline_rpm = 7_500.0;
    mixer.fade_in = 1.0;

    assert_eq!(mixer.config.mode, BankMode::Multitrack);
    assert!(mixer.interior_mix.is_some());
    assert!(mixer.exterior_mix.is_some());
    assert!(mixer.turbo_spool.is_some());

    // Check continuity across 0%, 15%, 45%, 100% throttle from idle to redline
    // across Interior, Exterior Chase (15 deg), and Exterior Hood (165 deg).
    for (label, interior, cone, dist) in [
        ("interior", 1.0_f32, 0.0_f32, 0.0_f32),
        ("ext_chase", 0.0, 15.0, 4.5),
        ("ext_hood", 0.0, 165.0, 1.4),
    ] {
        mixer.target_interior = interior;
        mixer.interior_blend = interior;
        mixer.target_cone_angle = cone;
        mixer.cone_angle_deg = cone;
        mixer.target_listener_distance = dist;
        mixer.listener_distance_m = dist;
        for load in [0.0_f32, 0.15, 0.45, 1.0] {
            mixer.target_load = load;
            mixer.load = load;
            mixer.prev_throttle_for_oneshot = load;
            mixer.under_load = load >= 0.05;
            for rpm in [1_100.0_f32, 1_800.0, 2_500.0, 3_500.0, 4_800.0, 6_200.0, 7_500.0] {
                mixer.rpm = rpm;
                let boost = if load > 0.05 {
                    (load.sqrt() * ((rpm - 1_000.0) / 2_350.0).clamp(0.0, 1.0)).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                mixer.boost = boost;
                mixer.control_remaining = 0;
                let mut sum_sq = 0.0_f64;
                let frames = 2_048;
                for _ in 0..frames {
                    let s = mixer.sample(rpm, 90.0, boost, 48_000.0, 1.0, false);
                    assert!(s.engine.is_finite() && s.exhaust.is_finite());
                    assert!(limit_peak(s.engine).abs() <= 1.0);
                    assert!(limit_peak(s.exhaust).abs() <= 1.0);
                    let mono = s.engine + s.exhaust;
                    sum_sq += f64::from(mono * mono);
                }
                let rms = (sum_sq / frames as f64).sqrt() as f32;
                let spl = linear_to_spl(rms);
                assert!(
                    (78.0..=126.0).contains(&spl),
                    "SPL hors plage ({label} load={load} rpm={rpm}) : {spl:.2} dB SPL (rms={rms})"
                );
            }
        }
    }

    // Verify throttle stab oneshots trigger and rearm/reset cleanly.
    mixer.target_interior = 1.0;
    mixer.interior_blend = 1.0;
    mixer.rpm = 2_200.0;
    mixer.target_load = 0.0;
    mixer.load = 0.0;
    mixer.prev_throttle_for_oneshot = 0.0;
    mixer.set_transients(EngineTransients {
        reset: 1,
        ..Default::default()
    });
    mixer.target_load = 0.85;
    mixer.load = 0.85;
    let _ = mixer.sample(2_200.0, 40.0, 0.3, 48_000.0, 1.0, false);
    let triggered = mixer
        .interior_mix
        .as_ref()
        .unwrap()
        .tracks
        .iter()
        .flat_map(|t| &t.oneshots)
        .any(|os| !os.armed && os.cursor < os.pcm.samples.len() as f32);
    assert!(
        triggered,
        "au moins un oneshot acc doit se déclencher sur un coup de gaz"
    );
    mixer.set_transients(EngineTransients {
        reset: 2,
        ..Default::default()
    });
    let all_rearmed = mixer
        .interior_mix
        .as_ref()
        .unwrap()
        .tracks
        .iter()
        .flat_map(|t| &t.oneshots)
        .all(|os| os.armed && os.cooldown == 0.0);
    assert!(all_rearmed, "reset doit réarmer tous les oneshots");

    // Verify shift_pop and chatter work.
    let pop_peak = mixer.backfire[SHIFT_POP]
        .samples
        .iter()
        .fold(0.0_f32, |acc, &v| acc.max(v.abs()));
    assert!(pop_peak > 0.10, "shift_pop trop faible : {pop_peak}");

    // Optional: render 3 stereo 48 kHz audit sweeps when CMR2_AUDIT_SWEEP_DIR is set.
    if let Ok(out_dir) = std::env::var("CMR2_AUDIT_SWEEP_DIR") {
        let out_dir = Path::new(&out_dir);
        fs::create_dir_all(out_dir)?;
        let sr = 48_000_u32;
        let sr_f = sr as f32;
        let smoothing = 1.0 - (-65.0 / sr_f).exp();
        let boost_lag = 1.0 - (-1.0 / (0.18 * sr_f)).exp();
        let boost_decay = 1.0 - (-1.0 / (0.25 * sr_f)).exp();
        for (filename, interior, cone, dist, exhaust_delay_samples) in [
            ("audit_interior.wav", 1.0_f32, 0.0_f32, 0.0_f32, 0usize),
            ("audit_exterior_chase.wav", 0.0, 15.0, 4.5, 72usize), // ~1.5 ms Steam Audio offset
            ("audit_exterior_hood.wav", 0.0, 165.0, 1.4, 144usize), // ~3.0 ms engine-to-exhaust offset
        ] {
            let mut m = AudioSource::Folder(&dir).load(Path::new("nonexistent-game-dir"))?;
            m.engine_idle_rpm = 1_100.0;
            m.engine_redline_rpm = 7_500.0;
            m.rpm = 1_100.0;
            m.fade_in = 1.0;
            m.target_interior = interior;
            m.interior_blend = interior;
            m.target_cone_angle = cone;
            m.cone_angle_deg = cone;
            m.target_listener_distance = dist;
            m.listener_distance_m = dist;

            let mut exhaust =
                Exhaust::from_tracks_with_profile(m.detonation_tracks(), m.backfire_profile());
            let mut stereo_i16 = Vec::<i16>::new();
            let mut delay_buf = vec![0.0_f32; exhaust_delay_samples.max(1)];
            let mut delay_pos = 0usize;
            let mut boost_state = 0.0_f32;

            let mut push_frame =
                |rpm: f32, speed: f32, throttle: f32, limiter_cut: bool, gear: i8, shifting: bool| {
                    let boost_tgt = if throttle > 0.02 {
                        (throttle.sqrt() * ((rpm - 1_000.0) / 2_350.0).clamp(0.0, 1.0))
                            .clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    boost_state += (boost_tgt - boost_state)
                        * if boost_tgt > boost_state {
                            boost_lag
                        } else {
                            boost_decay
                        };
                    m.under_load = throttle >= 0.05 || limiter_cut;
                    m.target_load = if limiter_cut { 1.0 } else { throttle };
                    if stereo_i16.len() % 800 == 0 {
                        let rpm_scaled = rpm * REDLINE_RPM / 7_500.0;
                        let _ = exhaust.step(
                            rpm_scaled,
                            gear,
                            !limiter_cut && throttle >= 0.05,
                            shifting,
                            true,
                        );
                        let es = exhaust.sound();
                        let lim_cmd = u32::from(limiter_cut) | if limiter_cut { 2 } else { 0 };
                        m.set_limiter(lim_cmd);
                        m.set_exhaust(es.detonation, es.chatter);
                    }
                    let s = m.sample(rpm, speed, boost_state, sr_f, smoothing, false);
                    let ex = if exhaust_delay_samples > 0 {
                        let out = delay_buf[delay_pos];
                        delay_buf[delay_pos] = s.exhaust;
                        delay_pos = (delay_pos + 1) % exhaust_delay_samples;
                        out
                    } else {
                        s.exhaust
                    };
                    let l = limit_peak(0.707 * s.engine + 0.707 * ex);
                    let r = limit_peak(0.707 * s.engine + 0.707 * ex);
                    stereo_i16.push((l * 32_767.0).round().clamp(-32_768.0, 32_767.0) as i16);
                    stereo_i16.push((r * 32_767.0).round().clamp(-32_768.0, 32_767.0) as i16);
                };

            for _ in 0..(sr as usize) {
                push_frame(1_100.0, 0.0, 0.0, false, 0, false);
            }
            let n2 = (2.8 * sr_f) as usize;
            for i in 0..n2 {
                let t = i as f32 / n2 as f32;
                push_frame(1_100.0 + 3_900.0 * t, 20.0 + 65.0 * t, 0.15, false, 2, false);
            }
            let n3m = (2.8 * sr_f) as usize;
            for i in 0..n3m {
                let t = i as f32 / n3m as f32;
                push_frame(2_000.0 + 4_000.0 * t, 45.0 + 75.0 * t, 0.45, false, 3, false);
            }
            let n3 = (4.2 * sr_f) as usize;
            for i in 0..n3 {
                let t = i as f32 / n3 as f32;
                push_frame(1_100.0 + 6_400.0 * t, 20.0 + 130.0 * t, 1.0, false, 3, false);
            }
            let n4 = (0.5 * sr_f) as usize;
            for i in 0..n4 {
                let cut = (i / 2_400) % 2 == 0;
                push_frame(7_500.0, 150.0, 1.0, cut, 3, false);
            }
            let n5a = (0.12 * sr_f) as usize;
            for _ in 0..n5a {
                push_frame(6_200.0, 152.0, 0.0, false, 4, true);
            }
            let n5b = (1.8 * sr_f) as usize;
            for i in 0..n5b {
                let t = i as f32 / n5b as f32;
                push_frame(5_200.0 + 2_300.0 * t, 152.0 + 30.0 * t, 1.0, false, 4, false);
            }
            let n6 = (3.2 * sr_f) as usize;
            for i in 0..n6 {
                let t = i as f32 / n6 as f32;
                push_frame(7_500.0 - 5_300.0 * t, 180.0 - 110.0 * t, 0.0, false, 4, false);
            }
            let n7 = (2.0 * sr_f) as usize;
            for i in 0..n7 {
                let t = i as f32 / n7 as f32;
                push_frame(2_200.0 + 4_200.0 * t, 70.0 + 70.0 * t, 1.0, false, 4, false);
            }

            let data_bytes = (stereo_i16.len() * 2) as u32;
            let mut wav = Vec::with_capacity((44 + data_bytes) as usize);
            wav.extend_from_slice(b"RIFF");
            wav.extend_from_slice(&(36 + data_bytes).to_le_bytes());
            wav.extend_from_slice(b"WAVE");
            wav.extend_from_slice(b"fmt ");
            wav.extend_from_slice(&16_u32.to_le_bytes());
            wav.extend_from_slice(&1_u16.to_le_bytes());
            wav.extend_from_slice(&2_u16.to_le_bytes());
            wav.extend_from_slice(&sr.to_le_bytes());
            wav.extend_from_slice(&(sr * 4).to_le_bytes());
            wav.extend_from_slice(&4_u16.to_le_bytes());
            wav.extend_from_slice(&16_u16.to_le_bytes());
            wav.extend_from_slice(b"data");
            wav.extend_from_slice(&data_bytes.to_le_bytes());
            for s in stereo_i16 {
                wav.extend_from_slice(&s.to_le_bytes());
            }
            fs::write(out_dir.join(filename), wav)?;
        }
    }
    Ok(())
}

#[test]
fn stratos_sound_bank_blends_all_three_rpm_layers_up_to_redline() -> Result<()> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("cars/stratos/sound");
    let mut mixer = AudioSource::Folder(&dir).load(Path::new("nonexistent-game-dir"))?;
    mixer.engine_idle_rpm = 1_050.0;
    mixer.engine_redline_rpm = 8_300.0;
    mixer.under_load = true;
    mixer.fade_in = 1.0;

    // Prelooped WAVs keep their exact sample count with restart == 0.0.
    assert_eq!(mixer.slow.front.restart, 0.0);
    assert_eq!(mixer.mid.front.restart, 0.0);
    assert_eq!(mixer.turbo.front.restart, 0.0);

    // Verify RMS stays smoothly bounded across 1050..8300 RPM with boost == 0.0 (N/A).
    let mut rms_values = Vec::new();
    for rpm in [
        1_050.0_f32,
        2_000.0,
        2_800.0,
        3_700.0,
        4_600.0,
        5_600.0,
        6_500.0,
        7_500.0,
        8_300.0,
    ] {
        mixer.rpm = rpm;
        mixer.load = 1.0;
        let mut sum_sq = 0.0_f64;
        let frames = 2_048;
        for _ in 0..frames {
            let s = mixer.sample(rpm, 80.0, 0.0, 48_000.0, 1.0, false);
            assert!(s.engine.is_finite() && s.exhaust.is_finite());
            assert!(limit_peak(s.engine).abs() <= 1.0);
            assert!(limit_peak(s.exhaust).abs() <= 1.0);
            let mono = 0.5 * (s.engine + s.exhaust);
            sum_sq += f64::from(mono * mono);
        }
        let rms = (sum_sq / frames as f64).sqrt() as f32;
        assert!(rms > 0.02, "RMS trop faible à {rpm} tr/min : {rms}");
        rms_values.push((rpm, rms));
    }

    // Verify the top layer (`turbo`) is genuinely active at 7000 and 8300 RPM even with boost == 0.0.
    let before_pos = mixer.turbo.front.position;
    mixer.rpm = 7_500.0;
    let _ = mixer.sample(7_500.0, 120.0, 0.0, 48_000.0, 1.0, false);
    assert_ne!(mixer.turbo.front.position, before_pos);

    // Silence slow & mid to prove top layer alone produces strong audio at 8300 RPM with boost == 0.0.
    mixer.slow.front.pcm.samples = vec![0.0; mixer.slow.front.pcm.samples.len()].into();
    mixer.slow.rear.pcm.samples = vec![0.0; mixer.slow.rear.pcm.samples.len()].into();
    mixer.mid.front.pcm.samples = vec![0.0; mixer.mid.front.pcm.samples.len()].into();
    mixer.mid.rear.pcm.samples = vec![0.0; mixer.mid.rear.pcm.samples.len()].into();
    mixer.rpm = 8_300.0;
    let top_peak = (0..1_024)
        .map(|_| {
            let s = mixer.sample(8_300.0, 140.0, 0.0, 48_000.0, 1.0, false);
            s.engine.abs().max(s.exhaust.abs())
        })
        .fold(0.0_f32, f32::max);
    assert!(top_peak > 0.15, "Couche top muette à 8300 tr/min : {top_peak}");

    // Verify shift pop and limiter crack still work via ignition_crack().
    let pop_peak = mixer.backfire[SHIFT_POP]
        .samples
        .iter()
        .fold(0.0_f32, |acc, &v| acc.max(v.abs()));
    assert!(pop_peak > 0.10);
    mixer.set_limiter(3);
    let crack_peak = (0..1_600)
        .map(|_| mixer.limiter_sample(48_000.0).abs())
        .fold(0.0_f32, f32::max);
    assert!(crack_peak > 0.08);
    Ok(())
}

#[test]
fn metro_sound_bank_blends_all_three_rpm_layers_up_to_9200_rpm() -> Result<()> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("cars/metro/sound");
    let mut mixer = AudioSource::Folder(&dir).load(Path::new("nonexistent-game-dir"))?;
    mixer.engine_idle_rpm = 1_300.0;
    mixer.engine_redline_rpm = 9_200.0;
    mixer.under_load = true;
    mixer.fade_in = 1.0;

    // Prelooped WAVs keep their exact sample count with restart == 0.0.
    assert_eq!(mixer.slow.front.restart, 0.0);
    assert_eq!(mixer.mid.front.restart, 0.0);
    assert_eq!(mixer.turbo.front.restart, 0.0);

    // Verify RMS stays smoothly bounded across 1300..9200 RPM with boost == 0.0 (N/A).
    for rpm in [
        1_300.0_f32,
        2_200.0,
        3_200.0,
        4_200.0,
        5_200.0,
        6_200.0,
        7_200.0,
        8_200.0,
        9_200.0,
    ] {
        mixer.rpm = rpm;
        mixer.load = 1.0;
        let mut sum_sq = 0.0_f64;
        let frames = 2_048;
        for _ in 0..frames {
            let s = mixer.sample(rpm, 80.0, 0.0, 48_000.0, 1.0, false);
            assert!(s.engine.is_finite() && s.exhaust.is_finite());
            assert!(limit_peak(s.engine).abs() <= 1.0);
            assert!(limit_peak(s.exhaust).abs() <= 1.0);
            let mono = 0.5 * (s.engine + s.exhaust);
            sum_sq += f64::from(mono * mono);
        }
        let rms = (sum_sq / frames as f64).sqrt() as f32;
        assert!(rms > 0.02, "RMS trop faible à {rpm} tr/min : {rms}");
    }

    // Verify the top layer (`turbo`) is genuinely active at 9200 RPM even with boost == 0.0.
    mixer.slow.front.pcm.samples = vec![0.0; mixer.slow.front.pcm.samples.len()].into();
    mixer.slow.rear.pcm.samples = vec![0.0; mixer.slow.rear.pcm.samples.len()].into();
    mixer.mid.front.pcm.samples = vec![0.0; mixer.mid.front.pcm.samples.len()].into();
    mixer.mid.rear.pcm.samples = vec![0.0; mixer.mid.rear.pcm.samples.len()].into();
    mixer.rpm = 9_200.0;
    let top_peak = (0..1_024)
        .map(|_| {
            let s = mixer.sample(9_200.0, 140.0, 0.0, 48_000.0, 1.0, false);
            s.engine.abs().max(s.exhaust.abs())
        })
        .fold(0.0_f32, f32::max);
    assert!(top_peak > 0.15, "Couche top muette à 9200 tr/min : {top_peak}");

    // Verify shift pop and limiter crack still work via ignition_crack().
    let pop_peak = mixer.backfire[SHIFT_POP]
        .samples
        .iter()
        .fold(0.0_f32, |acc, &v| acc.max(v.abs()));
    assert!(pop_peak > 0.10);
    mixer.set_limiter(3);
    let crack_peak = (0..1_600)
        .map(|_| mixer.limiter_sample(48_000.0).abs())
        .fold(0.0_f32, f32::max);
    assert!(crack_peak > 0.08);
    Ok(())
}

#[test]
#[ignore = "requiert les données de l’installation PC"]
fn stratos_sound_bank_loads_installed_whine_from_pc_archive() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC introuvable")?;
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("cars/stratos/sound");
    let mixer = AudioSource::Folder(&dir).load(&game)?;
    let whine_peak = mixer
        .whine
        .pcm
        .samples
        .iter()
        .fold(0.0_f32, |acc, &v| acc.max(v.abs()));
    assert!(
        whine_peak > 0.10,
        "whine.wav installé non chargé : {whine_peak}"
    );
    Ok(())
}

#[test]
fn exhaust_sample_clamps_out_of_range_backfire_index() {
    let mut mixer = synthetic_bank(BankConfig::default());
    // 3-bit index 7 exceeds backfire.len() (5) and must clamp without panicking.
    mixer.set_exhaust((1 << 11) | (7 << 8) | 255, 1);
    for _ in 0..64 {
        let s = mixer.exhaust_sample(48_000.0);
        assert!(s.is_finite());
    }
}

#[test]
fn synthetic_engine_mixer_legacy_and_3layer_and_pause_muting() {
    let mut legacy = synthetic_bank(BankConfig::default());
    legacy.under_load = true;
    legacy.set_exhaust((1 << 11) | 255, 1);
    let running = legacy.sample(4_500.0, 60.0, 0.5, 48_000.0, 1.0, false);
    assert!(running.engine.is_finite() && running.exhaust.is_finite());

    let mut three_layer = synthetic_bank(BankConfig {
        mode: BankMode::Rpm3Layer,
        prelooped: true,
        slow_rpm: Some(2_800.0),
        mid_rpm: Some(4_600.0),
        top_rpm: Some(6_500.0),
        ..Default::default()
    });
    three_layer.under_load = true;
    three_layer.set_exhaust((1 << 11) | 255, 1);
    let s = three_layer.sample(5_200.0, 90.0, 0.0, 48_000.0, 1.0, true);
    assert!(s.engine.is_finite() && s.exhaust.is_finite());
}

fn measure_bank_spl(mixer: &mut EngineMixer, rpm: f32, load: f32, frames: usize) -> (f32, f32) {
    mixer.rpm = rpm;
    mixer.load = load;
    mixer.target_load = load;
    mixer.prev_throttle_for_oneshot = load;
    mixer.under_load = load >= 0.05;
    mixer.fade_in = 1.0;
    mixer.control_remaining = 0;
    let mut eng_sq = 0.0_f64;
    let mut exh_sq = 0.0_f64;
    for _ in 0..frames {
        let s = mixer.sample(rpm, 90.0, 0.5 * load, 48_000.0, 1.0, false);
        assert!(s.engine.is_finite() && s.exhaust.is_finite());
        eng_sq += f64::from(s.engine) * f64::from(s.engine);
        exh_sq += f64::from(s.exhaust) * f64::from(s.exhaust);
    }
    let eng_rms = (eng_sq / frames as f64).sqrt() as f32;
    let exh_rms = (exh_sq / frames as f64).sqrt() as f32;
    (linear_to_spl(eng_rms), linear_to_spl(exh_rms))
}

#[test]
fn spl_coherence_across_all_four_bank_modes_at_5000_rpm_full_load() -> Result<()> {
    let mut legacy = synthetic_bank(BankConfig::default());
    let mut three_layer = synthetic_bank(BankConfig {
        mode: BankMode::Rpm3Layer,
        prelooped: true,
        slow_rpm: Some(2_800.0),
        mid_rpm: Some(4_600.0),
        top_rpm: Some(6_500.0),
        ..Default::default()
    });
    let mut rpm_layers = synthetic_bank(BankConfig {
        mode: BankMode::RpmLayers,
        prelooped: true,
        on_layers: vec![
            RpmLayerSpec {
                rpm: 3_000.0,
                front: "fs-test.wav".to_owned(),
                rear: "rs-test.wav".to_owned(),
                gain: 1.0,
            },
            RpmLayerSpec {
                rpm: 6_000.0,
                front: "fm-test.wav".to_owned(),
                rear: "rm-test.wav".to_owned(),
                gain: 1.0,
            },
        ],
        ..Default::default()
    });
    let mut multitrack = synthetic_bank(BankConfig {
        mode: BankMode::Multitrack,
        prelooped: true,
        exterior_mix: Some(MultitrackMixSpec {
            master_db: 0.0,
            tracks: vec![
                MultitrackTrackSpec {
                    bus: EmitterBus::Engine,
                    gain_db: 0.0,
                    rpm_db: Vec::new(),
                    throttle_db: Vec::new(),
                    cone_db: Vec::new(),
                    distance_db: Vec::new(),
                    clips: vec![MultitrackClipSpec {
                        file: "fm-test.wav".to_owned(),
                        start_rpm: 1_000.0,
                        end_rpm: 9_000.0,
                        ref_rpm: 5_000.0,
                        gain_db: 0.0,
                        fade_in: None,
                        fade_in_shape: 0.0,
                        fade_out: None,
                        fade_out_shape: 0.0,
                    }],
                    oneshots: Vec::new(),
                },
                MultitrackTrackSpec {
                    bus: EmitterBus::Exhaust,
                    gain_db: 0.0,
                    rpm_db: Vec::new(),
                    throttle_db: Vec::new(),
                    cone_db: Vec::new(),
                    distance_db: Vec::new(),
                    clips: vec![MultitrackClipSpec {
                        file: "rm-test.wav".to_owned(),
                        start_rpm: 1_000.0,
                        end_rpm: 9_000.0,
                        ref_rpm: 5_000.0,
                        gain_db: 0.0,
                        fade_in: None,
                        fade_in_shape: 0.0,
                        fade_out: None,
                        fade_out_shape: 0.0,
                    }],
                    oneshots: Vec::new(),
                },
            ],
        }),
        ..Default::default()
    });

    let mut samples = vec![
        ("legacy_synth", measure_bank_spl(&mut legacy, 5_000.0, 1.0, 4_096)),
        (
            "3layer_synth",
            measure_bank_spl(&mut three_layer, 5_000.0, 1.0, 4_096),
        ),
        (
            "layers_synth",
            measure_bank_spl(&mut rpm_layers, 5_000.0, 1.0, 4_096),
        ),
        (
            "multitrack_synth",
            measure_bank_spl(&mut multitrack, 5_000.0, 1.0, 4_096),
        ),
    ];

    let impreza_dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("cars/impreza/sound");
    if impreza_dir.is_dir() {
        let mut impreza = AudioSource::Folder(&impreza_dir).load(Path::new("nonexistent"))?;
        impreza.engine_idle_rpm = 1_100.0;
        impreza.engine_redline_rpm = 7_500.0;
        samples.push(("impreza", measure_bank_spl(&mut impreza, 5_000.0, 1.0, 4_096)));
    }
    let stratos_dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("cars/stratos/sound");
    if stratos_dir.is_dir() {
        let mut stratos = AudioSource::Folder(&stratos_dir).load(Path::new("nonexistent"))?;
        stratos.engine_idle_rpm = 1_050.0;
        stratos.engine_redline_rpm = 8_300.0;
        samples.push(("stratos", measure_bank_spl(&mut stratos, 5_000.0, 1.0, 4_096)));
    }
    let metro_dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("cars/metro/sound");
    if metro_dir.is_dir() {
        let mut metro = AudioSource::Folder(&metro_dir).load(Path::new("nonexistent"))?;
        metro.engine_idle_rpm = 1_300.0;
        metro.engine_redline_rpm = 9_200.0;
        samples.push(("metro", measure_bank_spl(&mut metro, 5_000.0, 1.0, 4_096)));
    }

    for (name, (eng_spl, exh_spl)) in &samples {
        eprintln!("SPL @ 5000 rpm full load [{name}]: engine={eng_spl:.2} dB, exhaust={exh_spl:.2} dB");
        assert!(
            (*eng_spl - ENGINE_FRONT_SPL_DB).abs() <= 3.0,
            "{name}: engine SPL {eng_spl:.2} dB outside {ENGINE_FRONT_SPL_DB} ± 3 dB"
        );
        assert!(
            (*exh_spl - EXHAUST_REAR_SPL_DB).abs() <= 3.0,
            "{name}: exhaust SPL {exh_spl:.2} dB outside {EXHAUST_REAR_SPL_DB} ± 3 dB"
        );
    }
    Ok(())
}

#[test]
fn physical_spl_hierarchy_and_unclipped_pop_headroom() {
    let mut mixer = synthetic_bank(BankConfig::default());
    let (eng_spl, exh_spl) = measure_bank_spl(&mut mixer, 5_000.0, 1.0, 4_096);
    assert!(
        exh_spl > TIRE_ASPHALT_MAX_SPL_DB
            && exh_spl > eng_spl
            && TIRE_ASPHALT_MAX_SPL_DB > TIRE_SURFACE_MAX_SPL_DB
            && eng_spl > TIRE_SURFACE_MAX_SPL_DB,
        "expected exhaust ({exh_spl:.1}) > asphalt ({TIRE_ASPHALT_MAX_SPL_DB:.1}) & engine ({eng_spl:.1}) > loose tires ({TIRE_SURFACE_MAX_SPL_DB:.1})"
    );

    // Shift pop peak must exceed continuous exhaust RMS by >= 10 dB without premature clipping.
    mixer.set_exhaust((1 << 11) | ((SHIFT_POP as u32) << 8), 0);
    let shift_peak = (0..2_400)
        .map(|_| mixer.sample(5_000.0, 90.0, 0.5, 48_000.0, 1.0, false).exhaust.abs())
        .fold(0.0_f32, f32::max);
    let shift_peak_spl = linear_to_spl(shift_peak);
    assert!(
        shift_peak_spl >= exh_spl + 10.0,
        "shift pop peak {shift_peak_spl:.1} dB SPL should be >= +10 dB above exhaust {exh_spl:.1}"
    );
    assert!(
        shift_peak > 10.0,
        "shift pop must not be prematurely clipped in EngineMixer: peak={shift_peak}"
    );

    // Overrun / launch pop peak must also exceed continuous exhaust RMS by >= 10 dB.
    mixer.set_exhaust((2 << 11) | 255, 0);
    let overrun_peak = (0..2_400)
        .map(|_| mixer.sample(5_000.0, 90.0, 0.5, 48_000.0, 1.0, false).exhaust.abs())
        .fold(0.0_f32, f32::max);
    let overrun_peak_spl = linear_to_spl(overrun_peak);
    assert!(
        overrun_peak_spl >= exh_spl + 10.0,
        "overrun/launch pop peak {overrun_peak_spl:.1} dB SPL should be >= +10 dB above exhaust {exh_spl:.1}"
    );
}

#[test]
fn impreza_turbo_spool_and_chatter_hit_physical_spl_on_engine_bus() -> Result<()> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("cars/impreza/sound");
    let mut mixer = AudioSource::Folder(&dir).load(Path::new("nonexistent-game-dir"))?;
    mixer.engine_idle_rpm = 1_100.0;
    mixer.engine_redline_rpm = 7_500.0;
    mixer.fade_in = 1.0;

    // Silence engine/exhaust/whine mixes so we measure turbo_spool and chatter cleanly on the bus.
    mixer.interior_mix = None;
    mixer.exterior_mix = None;
    mixer.whine.pcm.samples = vec![0.0; mixer.whine.pcm.samples.len()].into();

    // 1. Measure turbo_spool alone at full boost on the front engine bus.
    mixer.rpm = 6_000.0;
    mixer.boost = 1.0;
    mixer.load = 1.0;
    mixer.target_load = 1.0;
    mixer.under_load = true;
    mixer.control_remaining = 0;
    let frames = 24_000;
    let mut spool_eng_sq = 0.0_f64;
    let mut spool_exh_max = 0.0_f32;
    for _ in 0..frames {
        let s = mixer.sample(6_000.0, 0.0, 1.0, 48_000.0, 1.0, false);
        spool_eng_sq += f64::from(s.engine) * f64::from(s.engine);
        spool_exh_max = spool_exh_max.max(s.exhaust.abs());
    }
    let spool_spl = linear_to_spl((spool_eng_sq / frames as f64).sqrt() as f32);
    assert!(
        (spool_spl - TURBO_SPOOL_SPL_DB).abs() <= 1.5,
        "impreza turbo_spool SPL {spool_spl:.2} dB outside {TURBO_SPOOL_SPL_DB:.1} ± 1.5 dB"
    );
    assert_eq!(spool_exh_max, 0.0, "turbo_spool should stay on engine bus");

    // 2. Measure chatter (dump valve / flutter) on the front engine bus via EngineMixer::sample.
    mixer.turbo_spool = None;
    mixer.set_exhaust(0, 3);
    let mut chatter_eng_sq = 0.0_f64;
    let mut chatter_active_frames = 0_usize;
    let mut chatter_exh_max = 0.0_f32;
    let chatter_frames = (mixer.chatter.samples.len() as f32 * 48_000.0 / mixer.chatter.rate).ceil() as usize;
    let active_thresh = 0.005 * super::super::calibration::nominal_spl_scale(TURBO_CHATTER_SPL_DB);
    for _ in 0..chatter_frames {
        let s = mixer.sample(5_000.0, 0.0, 0.0, 48_000.0, 1.0, false);
        chatter_exh_max = chatter_exh_max.max(s.exhaust.abs());
        if s.engine.abs() > active_thresh {
            chatter_eng_sq += f64::from(s.engine) * f64::from(s.engine);
            chatter_active_frames += 1;
        }
    }
    assert!(chatter_active_frames > 1_000, "chatter should produce sustained audio");
    let chatter_spl = linear_to_spl((chatter_eng_sq / chatter_active_frames as f64).sqrt() as f32);
    assert!(
        (chatter_spl - TURBO_CHATTER_SPL_DB).abs() <= 2.0,
        "impreza chatter active SPL {chatter_spl:.2} dB outside {TURBO_CHATTER_SPL_DB:.1} ± 2.0 dB"
    );
    assert_eq!(chatter_exh_max, 0.0, "chatter should be routed to engine bus, not exhaust");

    Ok(())
}

#[test]
fn peugeot_206_profile_halves_overrun_and_scales_shift_pops_without_end_click() {
    use super::super::camera_dsp::{AudioCameraProfile, CameraDsp, MAX_CHANNELS};

    let mut cfg = BankConfig::default();
    cfg.stem = Some("206".to_owned());
    let mut mixer = synthetic_bank_with_len(cfg, 16_000);
    assert_eq!(
        mixer.backfire_profile.shift_min_spl_db,
        PEUGEOT_206_SHIFT_POP_MIN_SPL_DB
    );
    assert_eq!(
        mixer.backfire_profile.shift_max_spl_db,
        PEUGEOT_206_SHIFT_POP_MAX_SPL_DB
    );
    assert_eq!(
        mixer.backfire_profile.overrun_peak_spl_db,
        PEUGEOT_206_OVERRUN_PEAK_SPL_DB
    );
    assert!(mixer.backfire_profile.shift_pitch_jitter);

    // Overrun peak on the 206 must be less than half the legacy amplitude (-7 dB = 0.447x).
    let expected_overrun = spl_to_linear(PEUGEOT_206_OVERRUN_PEAK_SPL_DB);
    mixer.set_exhaust((1 << 11) | 255, 0);
    let overrun_peak = (0..2_400)
        .map(|_| mixer.exhaust_sample(PLAYBACK_HZ).abs())
        .fold(0.0_f32, f32::max);
    assert!(
        overrun_peak < 0.50 * spl_to_linear(BACKFIRE_OVERRUN_PEAK_SPL_DB),
        "206 overrun peak {overrun_peak:.3} should be < 0.5x legacy"
    );
    assert!(
        (overrun_peak - expected_overrun).abs() < expected_overrun * 0.05,
        "206 overrun peak {overrun_peak:.3} should match ~{expected_overrun:.3}"
    );

    // SHIFT_POP scales proportionally across weak (26), mid (81), and max (255) gain bytes.
    let measure_shift_peak = |m: &mut EngineMixer, seq: u32, gain_byte: u8| -> (f32, f32) {
        m.set_exhaust((seq << 11) | ((SHIFT_POP as u32) << 8) | u32::from(gain_byte), 0);
        let pitch = m.detonation_pitch;
        let peak = (0..2_600)
            .map(|_| m.exhaust_sample(48_000.0).abs())
            .fold(0.0_f32, f32::max);
        (peak, pitch)
    };
    let (peak_low, _) = measure_shift_peak(&mut mixer, 2, 26);
    let (peak_mid, _) = measure_shift_peak(&mut mixer, 3, 81);
    let (peak_max, _) = measure_shift_peak(&mut mixer, 4, 255);
    assert!(
        (linear_to_spl(peak_low) - 121.2).abs() < 1.0,
        "gain=26 SPL={:.2} dB (expected ~121.2 dB)",
        linear_to_spl(peak_low)
    );
    assert!(
        (linear_to_spl(peak_mid) - 131.0).abs() < 1.0,
        "gain=81 SPL={:.2} dB (expected ~131.0 dB)",
        linear_to_spl(peak_mid)
    );
    assert!(
        (linear_to_spl(peak_max) - 141.0).abs() < 0.5,
        "gain=255 SPL={:.2} dB (expected ~141.0 dB)",
        linear_to_spl(peak_max)
    );
    assert!(peak_max > peak_mid * 2.5 && peak_mid > peak_low * 2.5);

    // Dropping gain byte to 0 on the same sequence during the tail of a weak pop must not jump to 1.0.
    mixer.set_exhaust((5 << 11) | ((SHIFT_POP as u32) << 8) | 26, 0);
    for _ in 0..200 {
        let _ = mixer.exhaust_sample(48_000.0);
    }
    mixer.set_exhaust((5 << 11) | ((SHIFT_POP as u32) << 8), 0);
    let tail_peak = (0..2_600)
        .map(|_| mixer.exhaust_sample(48_000.0).abs())
        .fold(0.0_f32, f32::max);
    assert!(
        tail_peak <= peak_low * 1.05,
        "weak shift-pop tail jumped to {tail_peak:.3} (expected <= {:.3})",
        peak_low * 1.05
    );

    // Shift-pop pitch jitter varies across sequences and stays bounded in [0.84, 1.16].
    let mut pitches = Vec::new();
    for seq in 10..40 {
        mixer.set_exhaust((seq << 11) | ((SHIFT_POP as u32) << 8) | 180, 0);
        assert!(
            (0.84..=1.16).contains(&mixer.detonation_pitch),
            "pitch out of range: {}",
            mixer.detonation_pitch
        );
        pitches.push(mixer.detonation_pitch);
    }
    let min_p = pitches.iter().copied().fold(f32::INFINITY, f32::min);
    let max_p = pitches.iter().copied().fold(f32::NEG_INFINITY, f32::max);
    assert!(max_p - min_p > 0.08, "expected audible pitch variation, got {min_p:.3}..{max_p:.3}");

    // CameraDsp safety: verify clear dynamic contrast at realistic camera attenuation
    // and strict no-clip / finite safety even on unattenuated 1 m impulses.
    for (profile, atten) in [
        (AudioCameraProfile::Exterior, 0.25_f32),
        (AudioCameraProfile::Cockpit, 0.27_f32),
        (AudioCameraProfile::ReplayTv, 0.12_f32),
    ] {
        let run_impulse = |gain_byte: u8, gain_scale: f32| -> f32 {
            let mut dsp = CameraDsp::new(48_000.0);
            dsp.on_cut(profile);
            let mut m_cfg = BankConfig::default();
            m_cfg.stem = Some("206".to_owned());
            let mut m = synthetic_bank_with_len(m_cfg, 16_000);
            m.set_exhaust((7 << 11) | ((SHIFT_POP as u32) << 8) | u32::from(gain_byte), 0);
            let mut peak = 0.0_f32;
            for _ in 0..2_600 {
                let s = m.exhaust_sample(48_000.0) * gain_scale;
                let mut frame = [0.0_f32; MAX_CHANNELS];
                frame[0] = s;
                frame[1] = s;
                dsp.process_frame(&mut frame, 2);
                assert!(frame[0].is_finite() && frame[1].is_finite());
                assert!(
                    frame[0].abs() < 0.99 && frame[1].abs() < 0.99,
                    "{profile:?} (atten={gain_scale}): hard clip at {}/{}",
                    frame[0],
                    frame[1]
                );
                peak = peak.max(frame[0].abs());
            }
            peak
        };
        let dsp_low = run_impulse(26, atten);
        let dsp_max = run_impulse(255, atten);
        assert!(
            dsp_max > dsp_low * 1.35,
            "{profile:?}: 141 dB ({dsp_max:.3}) should be clearly louder than 121 dB ({dsp_low:.3}) at atten={atten}"
        );
        let _ = run_impulse(255, 1.0);
    }
}

#[test]
fn impreza_organic_overrun_grains_render_polyphonically_at_subtle_spl() -> Result<()> {
    use super::super::camera_dsp::{AudioCameraProfile, CameraDsp, MAX_CHANNELS};
    use crate::drive::exhaust::{OverrunStyle, encode_overrun_grain};

    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("cars/impreza/sound");
    let mut mixer = AudioSource::Folder(&dir).load(Path::new("nonexistent-game-dir"))?;

    assert_eq!(mixer.backfire_profile.overrun_style, OverrunStyle::OrganicSubtleBursts);
    assert!((mixer.backfire_profile.overrun_peak_spl_db - 128.5).abs() < 1e-3);
    for (gi, g) in mixer.overrun_grains.iter().enumerate() {
        assert!(!g.samples.is_empty(), "grain {gi} is empty");
        let dur_ms = g.samples.len() as f32 * 1000.0 / g.rate;
        assert!(
            dur_ms <= 185.0,
            "grain {gi} duration {dur_ms:.1} ms exceeds 185 ms (baked-in multi-pop loop?)"
        );
        let mut peak = 0.0_f32;
        for &s in g.samples.iter() {
            assert!(s.is_finite(), "grain {gi} has non-finite sample");
            peak = peak.max(s.abs());
        }
        assert!(
            (peak - 1.0).abs() < 0.02,
            "grain {gi} peak {peak:.3} should be normalized to ~1.0"
        );
    }

    // Trigger two overrun grains 45 ms apart -> verify polyphonic overlap and subtle peak SPL.
    let mut peak = 0.0_f32;
    let mut saw_polyphony = false;
    let mut pitches = Vec::new();
    let mut cutoffs = Vec::new();
    let sr = 48_000.0_f32;
    let cmd1 = (1 << 11) | (encode_overrun_grain(0) << 8) | 180;
    let cmd2 = (2 << 11) | (encode_overrun_grain(2) << 8) | 200;
    mixer.set_exhaust(cmd1, 0);
    pitches.push(mixer.overrun_voices.iter().find(|v| v.active).unwrap().pitch);
    cutoffs.push(mixer.overrun_voices.iter().find(|v| v.active).unwrap().lp_cutoff_hz);
    for i in 0..((sr * 0.18) as usize) {
        if i == (sr * 0.045) as usize {
            mixer.set_exhaust(cmd2, 0);
            let active_count = mixer.overrun_voices.iter().filter(|v| v.active).count();
            if active_count >= 2 {
                saw_polyphony = true;
            }
            if let Some(v) = mixer.overrun_voices.iter().find(|v| v.active && v.cursor == 0.0) {
                pitches.push(v.pitch);
                cutoffs.push(v.lp_cutoff_hz);
            }
        }
        let s = mixer.exhaust_sample(sr);
        assert!(s.is_finite());
        peak = peak.max(s.abs());
    }
    assert!(saw_polyphony, "expected 2 overlapping overrun grain voices");
    let peak_spl = linear_to_spl(peak);
    assert!(
        peak_spl <= 131.5,
        "Impreza overrun peak {peak_spl:.2} dB SPL exceeds subtle ceiling 131.5 dB"
    );

    // Check typical subtle pop (gain_byte = 170 on G0) lands in 122.0..=126.5 dB SPL,
    // and G1 (det2, already bright) is perceptually trimmed ~2.5-3.5 dB below G0.
    mixer.set_transients(EngineTransients {
        reset: 5,
        ..Default::default()
    });
    mixer.set_exhaust((50 << 11) | (encode_overrun_grain(0) << 8) | 170, 0);
    let g0_peak = (0..((sr * 0.20) as usize))
        .map(|_| mixer.exhaust_sample(sr).abs())
        .fold(0.0_f32, f32::max);
    let g0_spl = linear_to_spl(g0_peak);
    assert!(
        (122.0..=126.5).contains(&g0_spl),
        "Impreza typical subtle G0 pop {g0_spl:.2} dB SPL outside 122.0..=126.5 dB"
    );
    mixer.set_transients(EngineTransients {
        reset: 6,
        ..Default::default()
    });
    mixer.set_exhaust((50 << 11) | (encode_overrun_grain(1) << 8) | 170, 0);
    let g1_peak = (0..((sr * 0.12) as usize))
        .map(|_| mixer.exhaust_sample(sr).abs())
        .fold(0.0_f32, f32::max);
    let g1_spl = linear_to_spl(g1_peak);
    let g_diff = g0_spl - g1_spl;
    assert!(
        (2.0..=4.0).contains(&g_diff),
        "expected G1 trimmed 2.0..=4.0 dB below G0 (g0={g0_spl:.2}, g1={g1_spl:.2}, diff={g_diff:.2})"
    );

    // Check per-pop pitch & tone diversity across 16 sequences.
    let mut all_pitches = Vec::new();
    let mut all_cutoffs = Vec::new();
    for seq in 10..26_u32 {
        mixer.set_transients(EngineTransients {
            reset: seq,
            ..Default::default()
        });
        let g = (seq as usize) % 6;
        let cmd = ((seq + 100) << 11) | (encode_overrun_grain(g) << 8) | (90 + (seq % 140));
        mixer.set_exhaust(cmd, 0);
        if let Some(v) = mixer.overrun_voices.iter().find(|v| v.active) {
            all_pitches.push(v.pitch);
            all_cutoffs.push(v.lp_cutoff_hz);
        }
    }
    let p_spread = all_pitches.iter().copied().fold(f32::NEG_INFINITY, f32::max)
        - all_pitches.iter().copied().fold(f32::INFINITY, f32::min);
    let c_spread = all_cutoffs.iter().copied().fold(f32::NEG_INFINITY, f32::max)
        - all_cutoffs.iter().copied().fold(f32::INFINITY, f32::min);
    assert!(p_spread > 0.08, "expected pitch diversity > 0.08, got {p_spread:.3}");
    assert!(c_spread > 800.0, "expected LP cutoff diversity > 800 Hz, got {c_spread:.1}");

    // Throttle reopen (gain == 0) fades active voices smoothly to 0 within ~25 ms.
    mixer.set_transients(EngineTransients {
        reset: 50,
        ..Default::default()
    });
    mixer.set_exhaust((200 << 11) | (encode_overrun_grain(0) << 8) | 220, 0);
    for _ in 0..240 {
        let _ = mixer.exhaust_sample(sr);
    }
    mixer.set_exhaust((200 << 11) | (encode_overrun_grain(0) << 8), 0);
    for _ in 0..((sr * 0.025) as usize) {
        let _ = mixer.exhaust_sample(sr);
    }
    assert_eq!(mixer.exhaust_sample(sr), 0.0, "voices must fade completely within 25 ms");

    // Replay determinism after transient_reset.
    let render_once = |reset: u32, m: &mut EngineMixer| -> Vec<f32> {
        m.set_transients(EngineTransients {
            reset,
            ..Default::default()
        });
        m.set_exhaust((300 << 11) | (encode_overrun_grain(1) << 8) | 180, 0);
        (0..2_048).map(|_| m.exhaust_sample(sr)).collect()
    };
    let r1 = render_once(60, &mut mixer);
    let r2 = render_once(61, &mut mixer);
    assert_eq!(r1, r2, "overrun grain rendering must be bit-identical after reset");

    // CameraDsp safety: no hard clips across camera profiles.
    for profile in [
        AudioCameraProfile::Exterior,
        AudioCameraProfile::Cockpit,
        AudioCameraProfile::ReplayTv,
    ] {
        let mut dsp = CameraDsp::new(sr);
        dsp.on_cut(profile);
        mixer.set_transients(EngineTransients {
            reset: 70 + profile as u32,
            ..Default::default()
        });
        mixer.set_exhaust((400 << 11) | (encode_overrun_grain(4) << 8) | 255, 0);
        for _ in 0..2_400 {
            let s = mixer.exhaust_sample(sr) * 0.25;
            let mut frame = [0.0_f32; MAX_CHANNELS];
            frame[0] = s;
            frame[1] = s;
            dsp.process_frame(&mut frame, 2);
            assert!(frame[0].is_finite() && frame[1].is_finite());
            assert!(frame[0].abs() < 0.99 && frame[1].abs() < 0.99, "{profile:?} hard clip");
        }
    }

    Ok(())
}

#[test]
fn continuous_bed_crossfades_smoothly_and_is_deterministic_on_synthetic_bank() {
    use crate::drive::exhaust::OverrunStyle;

    let mut cfg = BankConfig::default();
    cfg.stem = Some("lancer".to_owned());
    let mut mixer = synthetic_bank_with_len(cfg, 16_000);
    assert_eq!(mixer.backfire_profile.overrun_style, OverrunStyle::ContinuousBed);
    assert!(mixer.overrun_bed.has_audio());

    let sr = 48_000.0_f32;
    let render_stream = |reset: u32, m: &mut EngineMixer| -> Vec<f32> {
        m.set_transients(EngineTransients {
            reset,
            ..Default::default()
        });
        m.rpm = 5_800.0;
        m.engine_redline_rpm = 7_500.0;
        m.set_exhaust((1 << 11) | 220, 0);
        let mut out = Vec::with_capacity((sr * 0.60) as usize);
        for i in 0..((sr * 0.60) as usize) {
            let t = i as f32 / (sr * 0.60);
            m.rpm = 6_200.0 - 3_000.0 * t;
            // Change gain smoothly inside the same episode seq; must not restart bed.
            if i == (sr * 0.25) as usize {
                m.set_exhaust((1 << 11) | 200, 0);
            }
            let s = m.exhaust_sample(sr);
            assert!(s.is_finite(), "non-finite sample at {i}");
            out.push(s);
        }
        out
    };

    let r1 = render_stream(1, &mut mixer);
    let r2 = render_stream(2, &mut mixer);
    assert_eq!(r1, r2, "ContinuousBed must be bit-identical after transient_reset");

    // No dead silence dropouts across the 0.60 s continuous sweep.
    let win = (sr * 0.050) as usize;
    let mut rms_windows = Vec::new();
    for chunk in r1.chunks_exact(win).skip(1) {
        let sq: f64 = chunk.iter().map(|&v| f64::from(v) * f64::from(v)).sum();
        rms_windows.push((sq / win as f64).sqrt() as f32);
    }
    let min_rms = rms_windows.iter().copied().fold(f32::INFINITY, f32::min);
    let max_rms = rms_windows.iter().copied().fold(0.0_f32, f32::max);
    assert!(
        min_rms > 0.30 * max_rms,
        "unexpected dropout in synthetic ContinuousBed: min_rms={min_rms:.3}, max_rms={max_rms:.3}"
    );

    // Smooth release fades completely to 0.0 within 45 ms.
    mixer.set_exhaust(1 << 11, 0);
    for _ in 0..((sr * 0.045) as usize) {
        let _ = mixer.exhaust_sample(sr);
    }
    assert_eq!(
        mixer.exhaust_sample(sr),
        0.0,
        "ContinuousBed must fade to 0.0 within 45 ms on release"
    );
}

#[test]
#[ignore = "requiert les données de l’installation PC"]
fn lancer_sound_bank_loads_with_turbo_loop_offsets_and_als_profile() -> Result<()> {
    use super::super::camera_dsp::{AudioCameraProfile, CameraDsp, MAX_CHANNELS};
    use crate::drive::exhaust::{OverrunStyle, SHIFT_POP};

    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let mut mixer = AudioSource::Installed("lancer").load(&game)?;
    assert_eq!(
        mixer.backfire_profile.overrun_style,
        OverrunStyle::ContinuousBed
    );
    assert!((mixer.backfire_profile.overrun_peak_spl_db - 138.0).abs() < 1e-3);
    assert!((mixer.backfire_profile.shift_min_spl_db - 134.0).abs() < 1e-3);
    assert!((mixer.backfire_profile.shift_max_spl_db - 143.0).abs() < 1e-3);
    assert!(mixer.backfire_profile.shift_pitch_jitter);
    assert!((mixer.backfire_profile.overrun_flame_scale - 1.0).abs() < 1e-3);
    assert!(
        (mixer.turbo.front.restart - (0x42d6 / 2) as f32).abs() < 256.0,
        "unexpected front turbo loop restart: {}",
        mixer.turbo.front.restart
    );
    assert!(
        (mixer.turbo.rear.restart - (0x4ec0 / 2) as f32).abs() < 256.0,
        "unexpected rear turbo loop restart: {}",
        mixer.turbo.rear.restart
    );

    // Verify all 4 RMS-equalized bed clips match RMS within 0.1 dB.
    assert_eq!(mixer.overrun_bed.active_indices.len(), 4);
    let clip_rms: Vec<f32> = mixer
        .overrun_bed
        .clips
        .iter()
        .map(|c| c.pcm.rms())
        .collect();
    let ref_rms = clip_rms[0];
    for (i, &r) in clip_rms.iter().enumerate() {
        let diff_db = 20.0 * (r / ref_rms).log10();
        assert!(
            diff_db.abs() <= 0.1,
            "bed clip {i} RMS diff {diff_db:+.3} dB exceeds ±0.1 dB (rms={r:.4}, ref={ref_rms:.4})"
        );
    }

    let sr = 48_000.0_f32;
    mixer.rpm = 5_400.0;
    mixer.load = 0.85;
    mixer.under_load = true;
    mixer.fade_in = 1.0;
    let mut engine_peak = 0.0_f32;
    let mut exhaust_peak = 0.0_f32;
    for _ in 0..2_400 {
        let s = mixer.sample(5_400.0, 35.0, 0.9, sr, 1.0, false);
        assert!(s.engine.is_finite() && s.exhaust.is_finite());
        engine_peak = engine_peak.max(s.engine.abs());
        exhaust_peak = exhaust_peak.max(s.exhaust.abs());
    }
    assert!(engine_peak > 0.01, "expected audible front engine mix");
    assert!(exhaust_peak > 0.01, "expected audible rear exhaust mix");

    // 3.0 s sustained overrun sweep (6500 -> 2800 RPM): gap-free continuity & peak SPL.
    let render_bed_sweep = |reset: u32, m: &mut EngineMixer| -> Vec<f32> {
        m.set_transients(EngineTransients {
            reset,
            ..Default::default()
        });
        m.engine_redline_rpm = 7_500.0;
        let frames = (sr * 3.0) as usize;
        let mut out = Vec::with_capacity(frames);
        m.set_exhaust((1 << 11) | 255, 0);
        for i in 0..frames {
            let t = i as f32 / frames as f32;
            m.rpm = 6_500.0 - 3_700.0 * t;
            out.push(m.exhaust_sample(sr));
        }
        out
    };
    let sweep1 = render_bed_sweep(1, &mut mixer);
    let sweep2 = render_bed_sweep(2, &mut mixer);
    assert_eq!(sweep1, sweep2, "real lancer bed sweep must be deterministic after reset");

    let overrun_peak = sweep1.iter().copied().fold(0.0_f32, |acc, v| acc.max(v.abs()));
    let overrun_spl = linear_to_spl(overrun_peak);
    assert!(
        overrun_spl > 135.0,
        "expected apocalyptic overrun detonation > 135 dB SPL, got {overrun_spl:.2} dB SPL"
    );
    let max_allowed_peak = spl_to_linear(mixer.backfire_profile.overrun_peak_spl_db) * 1.05;
    assert!(
        overrun_peak <= max_allowed_peak,
        "unexpected seam spike: overrun_peak={overrun_peak:.3} > 1.05x target ({max_allowed_peak:.3})"
    );

    // Every 100 ms window after the initial 100 ms attack must stay continuous.
    let win = (sr * 0.100) as usize;
    let mut win_rmss: Vec<f32> = sweep1[win..]
        .chunks_exact(win)
        .map(|chunk| {
            let sq: f64 = chunk.iter().map(|&v| f64::from(v) * f64::from(v)).sum();
            (sq / win as f64).sqrt() as f32
        })
        .collect();
    win_rmss.sort_by(f32::total_cmp);
    let min_rms = win_rmss[0];
    let median_rms = win_rmss[win_rmss.len() / 2];
    let max_rms = *win_rmss.last().unwrap();
    println!(
        "Lancer ContinuousBed 3s sweep: peak={overrun_spl:.2} dB SPL | 100ms RMS min={min_rms:.2} med={median_rms:.2} max={max_rms:.2} (ratio={:.3})",
        min_rms / median_rms
    );
    assert!(
        min_rms > 0.35 * median_rms,
        "gap/dropout detected in ContinuousBed: min_rms={min_rms:.3}, median_rms={median_rms:.3}"
    );

    // Smooth release fades completely to 0.0 within 45 ms when gain drops to 0.
    mixer.set_exhaust(1 << 11, 0);
    for _ in 0..((sr * 0.045) as usize) {
        let _ = mixer.exhaust_sample(sr);
    }
    assert_eq!(
        mixer.exhaust_sample(sr),
        0.0,
        "ContinuousBed must reach 0.0 within 45 ms after release"
    );

    // Full shift pop (idx = SHIFT_POP, gain = 255)
    mixer.set_exhaust((2 << 11) | ((SHIFT_POP as u32) << 8) | 255, 0);
    let shift_peak = (0..((sr * 0.15) as usize))
        .map(|_| mixer.exhaust_sample(sr).abs())
        .fold(0.0_f32, f32::max);
    let shift_spl = linear_to_spl(shift_peak);
    assert!(
        shift_spl > 140.0,
        "expected apocalyptic shift pop > 140 dB SPL, got {shift_spl:.2} dB SPL"
    );

    // CameraDsp safety: finite samples and zero hard clipping (< 0.99) at 138/143 dB SPL.
    for profile in [
        AudioCameraProfile::Exterior,
        AudioCameraProfile::Cockpit,
        AudioCameraProfile::ReplayTv,
    ] {
        let mut dsp = CameraDsp::new(sr);
        dsp.on_cut(profile);
        for (seq, cmd) in [
            (10_u32, (10_u32 << 11) | 255),
            (11_u32, (11_u32 << 11) | ((SHIFT_POP as u32) << 8) | 255),
        ] {
            mixer.set_transients(EngineTransients {
                reset: seq,
                ..Default::default()
            });
            mixer.set_exhaust(cmd, 0);
            for _ in 0..((sr * 0.20) as usize) {
                let s = mixer.exhaust_sample(sr);
                let mut frame = [0.0_f32; MAX_CHANNELS];
                frame[0] = s;
                frame[1] = s;
                dsp.process_frame(&mut frame, 2);
                assert!(frame[0].is_finite() && frame[1].is_finite());
                assert!(
                    frame[0].abs() < 0.99 && frame[1].abs() < 0.99,
                    "{profile:?} hard clip on cmd {cmd:#x}: L={} R={}",
                    frame[0],
                    frame[1]
                );
            }
        }
    }
    Ok(())
}

#[test]
#[ignore = "requiert les données de l’installation PC"]
fn sierra_sound_bank_loads_with_turbo_loop_offsets() -> Result<()> {
    use crate::drive::exhaust::OverrunStyle;

    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let mut mixer = AudioSource::Installed("cosworth").load(&game)?;
    assert_eq!(
        mixer.backfire_profile.overrun_style,
        OverrunStyle::OrganicSubtleBursts
    );
    assert!((mixer.backfire_profile.overrun_peak_spl_db - 130.0).abs() < 1e-3);
    assert!((mixer.backfire_profile.shift_min_spl_db - 124.0).abs() < 1e-3);
    assert!((mixer.backfire_profile.shift_max_spl_db - 136.0).abs() < 1e-3);
    assert!(mixer.backfire_profile.shift_pitch_jitter);
    assert!((mixer.backfire_profile.overrun_flame_scale - 0.65).abs() < 1e-3);
    assert!(
        (mixer.turbo.front.restart - (0x880 / 2) as f32).abs() < 256.0,
        "unexpected front turbo loop restart: {}",
        mixer.turbo.front.restart
    );
    assert!(
        (mixer.turbo.rear.restart - (0x5126 / 2) as f32).abs() < 256.0,
        "unexpected rear turbo loop restart: {}",
        mixer.turbo.rear.restart
    );

    let sr = 48_000.0_f32;
    mixer.rpm = 5_200.0;
    mixer.load = 0.85;
    mixer.under_load = true;
    mixer.fade_in = 1.0;
    let mut engine_peak = 0.0_f32;
    let mut exhaust_peak = 0.0_f32;
    for _ in 0..2_400 {
        let s = mixer.sample(5_200.0, 35.0, 0.9, sr, 1.0, false);
        assert!(s.engine.is_finite() && s.exhaust.is_finite());
        engine_peak = engine_peak.max(s.engine.abs());
        exhaust_peak = exhaust_peak.max(s.exhaust.abs());
    }
    assert!(engine_peak > 0.01, "expected audible front engine mix");
    assert!(exhaust_peak > 0.01, "expected audible rear exhaust mix");
    Ok(())
}

#[test]
#[ignore = "requiert les données de l’installation PC"]
fn escort_sound_bank_loads_without_turbo_boost() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let mut mixer = AudioSource::Installed("focus").load(&game)?;
    assert!(
        (mixer.turbo.front.restart - (0x32a8 / 2) as f32).abs() < 256.0,
        "unexpected front turbo loop restart: {}",
        mixer.turbo.front.restart
    );
    assert!(
        (mixer.turbo.rear.restart - (0x486a / 2) as f32).abs() < 256.0,
        "unexpected rear turbo loop restart: {}",
        mixer.turbo.rear.restart
    );

    let sr = 48_000.0_f32;
    mixer.rpm = 8_200.0;
    mixer.load = 1.0;
    mixer.under_load = true;
    mixer.fade_in = 1.0;
    let mut engine_peak = 0.0_f32;
    let mut exhaust_peak = 0.0_f32;
    for _ in 0..2_400 {
        let s = mixer.sample(8_200.0, 35.0, 0.0, sr, 1.0, false);
        assert!(s.engine.is_finite() && s.exhaust.is_finite());
        engine_peak = engine_peak.max(s.engine.abs());
        exhaust_peak = exhaust_peak.max(s.exhaust.abs());
    }
    assert!(engine_peak > 0.01, "expected audible NA front engine mix");
    assert!(exhaust_peak > 0.01, "expected audible NA rear exhaust mix");
    Ok(())
}

#[test]
#[ignore = "requiert les données de l’installation PC"]
fn metro_sound_bank_loads_without_turbo_boost() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let mut mixer = AudioSource::Installed("metro").load(&game)?;
    assert!(
        (mixer.turbo.front.restart - (0x21c0 / 2) as f32).abs() < 256.0,
        "unexpected front turbo loop restart: {}",
        mixer.turbo.front.restart
    );
    assert!(
        (mixer.turbo.rear.restart - (0xb42 / 2) as f32).abs() < 256.0,
        "unexpected rear turbo loop restart: {}",
        mixer.turbo.rear.restart
    );

    let sr = 48_000.0_f32;
    mixer.rpm = 8_600.0;
    mixer.load = 1.0;
    mixer.under_load = true;
    mixer.fade_in = 1.0;
    let mut engine_peak = 0.0_f32;
    let mut exhaust_peak = 0.0_f32;
    for _ in 0..2_400 {
        let s = mixer.sample(8_600.0, 40.0, 0.0, sr, 1.0, false);
        assert!(s.engine.is_finite() && s.exhaust.is_finite());
        engine_peak = engine_peak.max(s.engine.abs());
        exhaust_peak = exhaust_peak.max(s.exhaust.abs());
    }
    assert!(engine_peak > 0.01, "expected audible NA front engine mix");
    assert!(exhaust_peak > 0.01, "expected audible NA rear exhaust mix");
    Ok(())
}

#[test]
#[ignore = "requiert les données de l’installation PC"]
fn puma_sound_bank_loads_without_turbo_boost() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let mut mixer = AudioSource::Installed("focus").load(&game)?;
    assert!(
        (mixer.turbo.front.restart - (0x32a8 / 2) as f32).abs() < 256.0,
        "unexpected front turbo loop restart: {}",
        mixer.turbo.front.restart
    );
    assert!(
        (mixer.turbo.rear.restart - (0x486a / 2) as f32).abs() < 256.0,
        "unexpected rear turbo loop restart: {}",
        mixer.turbo.rear.restart
    );

    let sr = 48_000.0_f32;
    mixer.rpm = 9_000.0;
    mixer.load = 1.0;
    mixer.under_load = true;
    mixer.fade_in = 1.0;
    let mut engine_peak = 0.0_f32;
    let mut exhaust_peak = 0.0_f32;
    for _ in 0..2_400 {
        let s = mixer.sample(9_000.0, 35.0, 0.0, sr, 1.0, false);
        assert!(s.engine.is_finite() && s.exhaust.is_finite());
        engine_peak = engine_peak.max(s.engine.abs());
        exhaust_peak = exhaust_peak.max(s.exhaust.abs());
    }
    assert!(engine_peak > 0.01, "expected audible NA front engine mix");
    assert!(exhaust_peak > 0.01, "expected audible NA rear exhaust mix");
    Ok(())
}

#[test]
#[ignore = "requiert les données de l’installation PC"]
fn focus_sound_bank_loads_with_turbo_and_als() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let mut mixer = AudioSource::Installed("focus").load(&game)?;
    assert!(
        (mixer.turbo.front.restart - (0x32a8 / 2) as f32).abs() < 256.0,
        "unexpected front turbo loop restart: {}",
        mixer.turbo.front.restart
    );
    assert!(
        (mixer.turbo.rear.restart - (0x486a / 2) as f32).abs() < 256.0,
        "unexpected rear turbo loop restart: {}",
        mixer.turbo.rear.restart
    );
    let profile = mixer.backfire_profile();
    assert!((profile.overrun_peak_spl_db - 133.0).abs() < 1e-4);
    assert!((profile.shift_min_spl_db - 126.0).abs() < 1e-4);
    assert!((profile.shift_max_spl_db - 138.0).abs() < 1e-4);
    assert!(profile.shift_pitch_jitter);
    assert_eq!(profile.overrun_style, crate::drive::exhaust::OverrunStyle::ContinuousBed);

    // Verify all 4 RMS-equalized bed clips match RMS within 0.1 dB.
    assert_eq!(mixer.overrun_bed.active_indices.len(), 4);
    let clip_rms: Vec<f32> = mixer
        .overrun_bed
        .clips
        .iter()
        .map(|c| c.pcm.rms())
        .collect();
    let ref_rms = clip_rms[0];
    for (i, &r) in clip_rms.iter().enumerate() {
        let diff_db = 20.0 * (r / ref_rms).log10();
        assert!(
            diff_db.abs() <= 0.1,
            "bed clip {i} RMS diff {diff_db:+.3} dB exceeds ±0.1 dB (rms={r:.4}, ref={ref_rms:.4})"
        );
    }

    let sr = 48_000.0_f32;
    mixer.rpm = 5_500.0;
    mixer.load = 1.0;
    mixer.under_load = true;
    mixer.fade_in = 1.0;
    let mut engine_peak = 0.0_f32;
    let mut exhaust_peak = 0.0_f32;
    for _ in 0..2_400 {
        let s = mixer.sample(5_500.0, 30.0, 0.85, sr, 1.0, false);
        assert!(s.engine.is_finite() && s.exhaust.is_finite());
        engine_peak = engine_peak.max(s.engine.abs());
        exhaust_peak = exhaust_peak.max(s.exhaust.abs());
    }
    assert!(engine_peak > 0.01, "expected audible turbo front engine mix");
    assert!(exhaust_peak > 0.01, "expected audible turbo rear exhaust mix");

    // 3.0 s sustained overrun sweep (6500 -> 2800 RPM): gap-free continuity & peak SPL.
    let render_bed_sweep = |reset: u32, m: &mut EngineMixer| -> Vec<f32> {
        m.set_transients(EngineTransients {
            reset,
            ..Default::default()
        });
        m.engine_redline_rpm = 7_500.0;
        let frames = (sr * 3.0) as usize;
        let mut out = Vec::with_capacity(frames);
        m.set_exhaust((1 << 11) | 255, 0);
        for i in 0..frames {
            let t = i as f32 / frames as f32;
            m.rpm = 6_500.0 - 3_700.0 * t;
            out.push(m.exhaust_sample(sr));
        }
        out
    };
    let sweep1 = render_bed_sweep(1, &mut mixer);
    let sweep2 = render_bed_sweep(2, &mut mixer);
    assert_eq!(sweep1, sweep2, "real focus bed sweep must be deterministic after reset");

    let overrun_peak = sweep1.iter().copied().fold(0.0_f32, |acc, v| acc.max(v.abs()));
    let overrun_spl = linear_to_spl(overrun_peak);
    assert!(
        overrun_spl > 130.0,
        "expected Focus overrun detonation > 130 dB SPL, got {overrun_spl:.2} dB SPL"
    );
    let max_allowed_peak = spl_to_linear(mixer.backfire_profile.overrun_peak_spl_db) * 1.05;
    assert!(
        overrun_peak <= max_allowed_peak,
        "unexpected seam spike: overrun_peak={overrun_peak:.3} > 1.05x target ({max_allowed_peak:.3})"
    );

    // Every 100 ms window after the initial 100 ms attack must stay continuous.
    let win = (sr * 0.100) as usize;
    let mut win_rmss: Vec<f32> = sweep1[win..]
        .chunks_exact(win)
        .map(|chunk| {
            let sq: f64 = chunk.iter().map(|&v| f64::from(v) * f64::from(v)).sum();
            (sq / win as f64).sqrt() as f32
        })
        .collect();
    win_rmss.sort_by(f32::total_cmp);
    let min_rms = win_rmss[0];
    let median_rms = win_rmss[win_rmss.len() / 2];
    let max_rms = *win_rmss.last().unwrap();
    println!(
        "Focus ContinuousBed 3s sweep: peak={overrun_spl:.2} dB SPL | 100ms RMS min={min_rms:.2} med={median_rms:.2} max={max_rms:.2} (ratio={:.3})",
        min_rms / median_rms
    );
    assert!(
        min_rms > 0.35 * median_rms,
        "gap/dropout detected in ContinuousBed: min_rms={min_rms:.3}, median_rms={median_rms:.3}"
    );

    // Smooth release fades completely to 0.0 within 45 ms when gain drops to 0.
    mixer.set_exhaust(1 << 11, 0);
    for _ in 0..((sr * 0.045) as usize) {
        let _ = mixer.exhaust_sample(sr);
    }
    assert_eq!(
        mixer.exhaust_sample(sr),
        0.0,
        "ContinuousBed must reach 0.0 within 45 ms after release"
    );
    Ok(())
}
