//! Harnais d'audit offline (`AUD-04`) : exécute le vrai `Renderer` (moteur + pneus +
//! impacts + Steam Audio + `camera_dsp`) sur un scénario standardisé de 16 s et/ou sur
//! un vrai replay `.cmr2rep.gz`, calcule les métriques acoustiques (`audit_report.json`)
//! et exporte optionnellement des WAV stéréo 48 kHz dans `CMR2_AUDIO_AUDIT_DIR`.
//!
//! Compilé uniquement en tests hors `--features demo`.

use std::{
    collections::BTreeMap,
    f32::consts::TAU,
    fs,
    path::{Path, PathBuf},
    sync::{Arc, Mutex, atomic::AtomicU32},
    time::Duration,
};

use glam::{Vec3, vec3};
use serde::Serialize;

use super::{
    AtomicEngineTransients, AudioCameraProfile, AudioSource, AudioTarget, DriveMixer, Renderer,
    acoustics,
    bank::{EngineMixer, config::BankConfig},
    calibration,
    camera_dsp::CameraDspSnapshot,
    wav::synthetic_wav,
};
use crate::drive::{
    exhaust::SHIFT_POP,
    obstacles::Obstacles,
    physics::{Impact, Impacts},
    replay::SavedReplay,
    terrain::{SurfaceKind, Terrain},
};
use cmr2_formats::adpcm::wrap_pcm_wav;

const SAMPLE_RATE: f32 = 48_000.0;
const BLOCK_FRAMES: usize = 256;
const CHANNELS: usize = 2;
const FFT_SIZE: usize = 1024;

// Durées des 6 phases du scénario standardisé (total = 16.0 s).
const IDLE_END_S: f32 = 1.5;
const LAUNCH_END_S: f32 = 3.5;
const WOT_END_S: f32 = 6.5;
const OVERRUN_END_S: f32 = 8.5;
const IMPACT_END_S: f32 = 10.0;
const SCENARIO_END_S: f32 = 16.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
enum PhaseId {
    Idle,
    LaunchWot,
    WotHigh,
    Overrun,
    Impact,
    Passby,
}

impl PhaseId {
    fn from_time(t: f32) -> Self {
        if t < IDLE_END_S {
            Self::Idle
        } else if t < LAUNCH_END_S {
            Self::LaunchWot
        } else if t < WOT_END_S {
            Self::WotHigh
        } else if t < OVERRUN_END_S {
            Self::Overrun
        } else if t < IMPACT_END_S {
            Self::Impact
        } else {
            Self::Passby
        }
    }
}

#[derive(Clone, Debug, Default, Serialize)]
struct BandEnergiesDb {
    sub_150_hz: f32,
    low_mid_150_800_hz: f32,
    mid_800_3000_hz: f32,
    high_mid_3000_7500_hz: f32,
    air_over_7500_hz: f32,
}

#[derive(Clone, Debug, Default, Serialize)]
struct PhaseMetrics {
    rms_dbfs: f32,
    peak_dbfs: f32,
    crest_factor_db: f32,
    sat_duty_pct: f32,
    agc_gain_min_db: f32,
    agc_gain_max_db: f32,
    agc_swing_db: f32,
}

#[derive(Clone, Debug, Serialize)]
struct ProfileReport {
    profile: String,
    duration_s: f32,
    global_rms_dbfs: f32,
    global_peak_dbfs: f32,
    global_crest_factor_db: f32,
    sat_duty_idle_pct: f32,
    sat_duty_wot_pct: f32,
    sat_duty_pops_pct: f32,
    sat_duty_passby_close_pct: f32,
    agc_gain_min_db: f32,
    agc_gain_max_db: f32,
    agc_swing_db: f32,
    passby_far_rms_dbfs: f32,
    passby_close_rms_dbfs: f32,
    passby_close_crest_db: f32,
    passby_agc_swing_db: f32,
    stereo_correlation: f32,
    dc_offset_abs: f32,
    hard_clips_count: usize,
    non_finite_count: usize,
    bands_wot_db: BandEnergiesDb,
    phases: BTreeMap<String, PhaseMetrics>,
}

#[derive(Clone, Debug, Serialize)]
struct AuditReport {
    source: String,
    sample_rate_hz: u32,
    duration_s: f32,
    profiles: BTreeMap<String, ProfileReport>,
}

#[derive(Default)]
struct Accum {
    sum_sq: f64,
    sum_l: f64,
    sum_r: f64,
    sum_l_sq: f64,
    sum_r_sq: f64,
    sum_lr: f64,
    peak: f32,
    frames: usize,
    sat_frames: usize,
    agc_min: f32,
    agc_max: f32,
    agc_seen: bool,
    hard_clips: usize,
    non_finite: usize,
}

impl Accum {
    fn push_sample(&mut self, l: f32, r: f32, sat_active: bool, agc_db: f32) {
        if !l.is_finite() || !r.is_finite() {
            self.non_finite += 1;
            return;
        }
        let ld = l as f64;
        let rd = r as f64;
        self.sum_sq += 0.5 * (ld * ld + rd * rd);
        self.sum_l += ld;
        self.sum_r += rd;
        self.sum_l_sq += ld * ld;
        self.sum_r_sq += rd * rd;
        self.sum_lr += ld * rd;
        let abs_max = l.abs().max(r.abs());
        if abs_max > self.peak {
            self.peak = abs_max;
        }
        if abs_max >= 0.999 {
            self.hard_clips += 1;
        }
        if sat_active {
            self.sat_frames += 1;
        }
        if agc_db.is_finite() {
            if !self.agc_seen {
                self.agc_min = agc_db;
                self.agc_max = agc_db;
                self.agc_seen = true;
            } else {
                self.agc_min = self.agc_min.min(agc_db);
                self.agc_max = self.agc_max.max(agc_db);
            }
        }
        self.frames += 1;
    }

    fn rms_dbfs(&self) -> f32 {
        if self.frames == 0 {
            return -120.0;
        }
        let rms = (self.sum_sq / self.frames as f64).sqrt() as f32;
        calibration::linear_to_db(rms)
    }

    fn peak_dbfs(&self) -> f32 {
        calibration::linear_to_db(self.peak)
    }

    fn sat_duty_pct(&self) -> f32 {
        if self.frames == 0 {
            0.0
        } else {
            100.0 * self.sat_frames as f32 / self.frames as f32
        }
    }

    fn agc_range(&self) -> (f32, f32, f32) {
        if self.agc_seen {
            (self.agc_min, self.agc_max, self.agc_max - self.agc_min)
        } else {
            (0.0, 0.0, 0.0)
        }
    }

    fn stereo_correlation(&self) -> f32 {
        if self.frames == 0 {
            return 0.0;
        }
        let denom = (self.sum_l_sq * self.sum_r_sq).sqrt();
        if denom < 1e-18 {
            0.0
        } else {
            (self.sum_lr / denom).clamp(-1.0, 1.0) as f32
        }
    }

    fn dc_offset_abs(&self) -> f32 {
        if self.frames == 0 {
            return 0.0;
        }
        let mean_l = (self.sum_l / self.frames as f64).abs();
        let mean_r = (self.sum_r / self.frames as f64).abs();
        mean_l.max(mean_r) as f32
    }

    fn to_phase_metrics(&self) -> PhaseMetrics {
        let rms_dbfs = self.rms_dbfs();
        let peak_dbfs = self.peak_dbfs();
        let (agc_min, agc_max, agc_swing) = self.agc_range();
        PhaseMetrics {
            rms_dbfs,
            peak_dbfs,
            crest_factor_db: peak_dbfs - rms_dbfs,
            sat_duty_pct: self.sat_duty_pct(),
            agc_gain_min_db: agc_min,
            agc_gain_max_db: agc_max,
            agc_swing_db: agc_swing,
        }
    }
}

fn next_rand(rng: &mut u64) -> f32 {
    let mut x = if *rng == 0 { 0x9e37_79b9_7f4a_7c15 } else { *rng };
    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    *rng = x;
    ((x >> 40) as f32) / ((1u32 << 24) as f32) * 2.0 - 1.0
}

/// Construit une banque moteur synthétique large bande et calibrée (harmoniques + bruit
/// d'échappement + pops réalistes) afin que les tests d'enveloppe s'exécutent sans données externes.
fn calibrated_synthetic_bank() -> EngineMixer {
    let sr = 22_050.0_f32;
    let len = 4_410usize; // 200 ms -> boucle propre à 5 Hz multiple
    let mut rng = 0x1234_5678_9abc_def0_u64;

    let make_loop = |f0: f32, harmonics: usize, noise_mix: f32, rng: &mut u64| -> Vec<u8> {
        let mut raw = Vec::with_capacity(len);
        for i in 0..len {
            let t = i as f32 / sr;
            let mut s = 0.0_f32;
            for h in 1..=harmonics {
                let fh = f0 * h as f32;
                if fh > sr * 0.44 {
                    break;
                }
                let amp = 1.0 / (h as f32).powf(0.85);
                let phase = h as f32 * 0.73;
                s += amp * (TAU * fh * t + phase).sin();
            }
            s += noise_mix * next_rand(rng);
            raw.push(s);
        }
        let rms = (raw.iter().map(|v| v * v).sum::<f32>() / raw.len() as f32)
            .sqrt()
            .max(1e-6);
        let scale = 0.22 / rms;
        let pcm: Vec<i16> = raw
            .into_iter()
            .map(|v| (v * scale * 32_767.0).clamp(-32_000.0, 32_000.0) as i16)
            .collect();
        synthetic_wav(22_050, &pcm)
    };

    let make_pop = |dur_samples: usize, rng: &mut u64| -> Vec<u8> {
        let mut pcm = Vec::with_capacity(dur_samples);
        for i in 0..dur_samples {
            let t = i as f32 / sr;
            let env = (-t * 28.0).exp() * (1.0 - (-t * 600.0).exp());
            let body = 0.6 * (TAU * 135.0 * t).sin() + 0.35 * (TAU * 340.0 * t).sin();
            let crack = 0.7 * next_rand(rng);
            let s = (body + crack) * env;
            pcm.push((s * 32_000.0).clamp(-32_000.0, 32_000.0) as i16);
        }
        synthetic_wav(22_050, &pcm)
    };

    let fs = make_loop(75.0, 18, 0.08, &mut rng);
    let rs = make_loop(75.0, 24, 0.16, &mut rng);
    let fm = make_loop(115.0, 22, 0.10, &mut rng);
    let rm = make_loop(115.0, 30, 0.22, &mut rng);
    let ft = make_loop(155.0, 24, 0.14, &mut rng);
    let rt = make_loop(155.0, 34, 0.28, &mut rng);
    let whine = make_loop(880.0, 4, 0.02, &mut rng);
    let chatter = make_pop(3_200, &mut rng);
    let det1 = make_pop(2_400, &mut rng);
    let det2 = make_pop(2_800, &mut rng);
    let det3 = make_pop(3_100, &mut rng);
    let det4 = make_pop(3_600, &mut rng);

    let names: [(&str, &[u8]); 13] = [
        ("detidle.wav", &fs),
        ("fs-test.wav", &fs),
        ("rs-test.wav", &rs),
        ("fm-test.wav", &fm),
        ("rm-test.wav", &rm),
        ("ft-test.wav", &ft),
        ("rt-test.wav", &rt),
        ("whine.wav", &whine),
        ("chatter.wav", &chatter),
        ("det1.wav", &det1),
        ("det2.wav", &det2),
        ("det3.wav", &det3),
        ("det4.wav", &det4),
    ];
    let entries: BTreeMap<&str, &[u8]> = names.into_iter().collect();
    EngineMixer::load(&entries, "test", BankConfig::default()).expect("synthetic bank loads")
}

/// Construit une géométrie acoustique plate (sol gravier + 2 murets latéraux pour les échos).
fn flat_stage_geometry() -> acoustics::Geometry {
    let half_w = 24.0_f32;
    let half_l = 180.0_f32;
    let ground_verts = vec![
        vec3(-half_w, 0.0, -half_l),
        vec3(half_w, 0.0, -half_l),
        vec3(half_w, 0.0, half_l),
        vec3(-half_w, 0.0, half_l),
    ];
    let gravel = SurfaceKind::Gravel as u16;
    let ground_faces = [(gravel, vec![[0usize, 1, 2], [0, 2, 3]])];
    let terrain = Terrain::from_geometry(ground_verts, ground_faces.into_iter());
    acoustics::Geometry::new(&terrain, &Obstacles::default())
}

fn build_target(profile: AudioCameraProfile) -> Arc<AudioTarget> {
    Arc::new(AudioTarget {
        volume: AtomicU32::new(1.0_f32.to_bits()),
        rpm: AtomicU32::new(850.0_f32.to_bits()),
        boost: AtomicU32::new(0.0_f32.to_bits()),
        speed: AtomicU32::new(0.0_f32.to_bits()),
        exhaust_damage: AtomicU32::new(0.0_f32.to_bits()),
        throttle: AtomicU32::new(0),
        load: AtomicU32::new(0.0_f32.to_bits()),
        interior: AtomicU32::new(0),
        cone_angle_deg: AtomicU32::new(20.0_f32.to_bits()),
        listener_distance_m: AtomicU32::new(4.0_f32.to_bits()),
        camera_profile: AtomicU32::new(profile as u32),
        audio_cut: AtomicU32::new(1),
        underbody_spray: AtomicU32::new(0),
        transients: AtomicEngineTransients::default(),
        tires: Default::default(),
        impacts: Default::default(),
        pending_bank: Mutex::new(None),
        retired_bank: Mutex::new(None),
        acoustics: Default::default(),
    })
}

fn pack_tire(surface: SurfaceKind, rolling_ms: f32, slip_ms: f32) -> u32 {
    let slip = (slip_ms * 4.0).round().clamp(0.0, 255.0) as u32;
    let rolling = (rolling_ms * 4.0).round().clamp(0.0, 255.0) as u32;
    (u32::from(surface as u16) << 16) | (rolling << 8) | slip
}

fn fft_radix2(re: &mut [f32; FFT_SIZE], im: &mut [f32; FFT_SIZE]) {
    let mut j = 0usize;
    for i in 1..FFT_SIZE {
        let mut bit = FFT_SIZE >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
    }
    let mut len = 2usize;
    while len <= FFT_SIZE {
        let half = len >> 1;
        let angle = -TAU / len as f32;
        let (wlen_im, wlen_re) = angle.sin_cos();
        let mut i = 0usize;
        while i < FFT_SIZE {
            let mut w_re = 1.0_f32;
            let mut w_im = 0.0_f32;
            for k in 0..half {
                let u = i + k;
                let v = u + half;
                let vr = re[v] * w_re - im[v] * w_im;
                let vi = re[v] * w_im + im[v] * w_re;
                re[v] = re[u] - vr;
                im[v] = im[u] - vi;
                re[u] += vr;
                im[u] += vi;
                let next_re = w_re * wlen_re - w_im * wlen_im;
                w_im = w_re * wlen_im + w_im * wlen_re;
                w_re = next_re;
            }
            i += len;
        }
        len <<= 1;
    }
}

fn compute_five_bands_db(samples_mono: &[f32], sample_rate: f32) -> BandEnergiesDb {
    if samples_mono.len() < FFT_SIZE {
        return BandEnergiesDb::default();
    }
    let mut bands = [0.0_f64; 5];
    let mut windows = 0usize;
    let hop = FFT_SIZE / 2;
    let mut start = 0usize;
    let mut re = [0.0_f32; FFT_SIZE];
    let mut im = [0.0_f32; FFT_SIZE];
    let mut win = [0.0_f32; FFT_SIZE];
    let mut win_sum_sq = 0.0_f64;
    for (i, w) in win.iter_mut().enumerate() {
        let v = 0.5 - 0.5 * (TAU * i as f32 / (FFT_SIZE - 1) as f32).cos();
        *w = v;
        win_sum_sq += (v as f64) * (v as f64);
    }
    while start + FFT_SIZE <= samples_mono.len() {
        for i in 0..FFT_SIZE {
            re[i] = samples_mono[start + i] * win[i];
            im[i] = 0.0;
        }
        fft_radix2(&mut re, &mut im);
        for bin in 1..FFT_SIZE / 2 {
            let freq = bin as f32 * sample_rate / FFT_SIZE as f32;
            let power = ((re[bin] as f64) * (re[bin] as f64) + (im[bin] as f64) * (im[bin] as f64))
                / win_sum_sq.max(1.0);
            let idx = if freq < 150.0 {
                0
            } else if freq < 800.0 {
                1
            } else if freq < 3_000.0 {
                2
            } else if freq < 7_500.0 {
                3
            } else {
                4
            };
            bands[idx] += power;
        }
        windows += 1;
        start += hop;
    }
    let to_db = |e: f64| {
        if windows == 0 {
            -120.0
        } else {
            let rms = ((e / windows as f64) / (FFT_SIZE as f64 * 0.5)).sqrt() as f32;
            calibration::linear_to_db(rms)
        }
    };
    BandEnergiesDb {
        sub_150_hz: to_db(bands[0]),
        low_mid_150_800_hz: to_db(bands[1]),
        mid_800_3000_hz: to_db(bands[2]),
        high_mid_3000_7500_hz: to_db(bands[3]),
        air_over_7500_hz: to_db(bands[4]),
    }
}

fn car_sources(car_pos: Vec3) -> [Vec3; acoustics::SOURCES] {
    [
        car_pos + vec3(0.0, 0.7, 1.4),  // Engine front
        car_pos + vec3(0.0, 0.4, -1.9), // Exhaust rear
        car_pos + vec3(0.8, 0.3, 1.2),  // FL
        car_pos + vec3(-0.8, 0.3, 1.2), // FR
        car_pos + vec3(0.8, 0.3, -1.2), // RL
        car_pos + vec3(-0.8, 0.3, -1.2),// RR
    ]
}

fn listener_pose_for(
    profile: AudioCameraProfile,
    car_pos: Vec3,
    phase: PhaseId,
    cut: u32,
) -> (acoustics::Pose, bool, f32, f32) {
    let (listener, ahead, interior, exhaust_occ, cone_deg) = match (profile, phase) {
        (AudioCameraProfile::Cockpit, _) => (
            car_pos + vec3(0.32, 1.05, 0.15),
            vec3(0.0, 0.0, 1.0),
            true,
            0.55,
            80.0,
        ),
        (AudioCameraProfile::Onboard, _) => (
            car_pos + vec3(0.0, 0.75, 1.95),
            vec3(0.0, 0.0, 1.0),
            false,
            0.35,
            60.0,
        ),
        (AudioCameraProfile::ReplayTv, PhaseId::Passby) => {
            let l = vec3(2.5, 1.4, 0.0);
            let dir = (car_pos - l).normalize_or_zero();
            (l, dir, false, 0.0, 20.0)
        }
        (AudioCameraProfile::ReplayTv, _) => {
            let l = vec3(3.2, 1.35, -3.5);
            let dir = (car_pos - l).normalize_or_zero();
            (l, dir, false, 0.0, 20.0)
        }
        (AudioCameraProfile::Exterior, _) => (
            car_pos + vec3(0.0, 1.55, -5.2),
            vec3(0.0, -0.05, 1.0).normalize(),
            false,
            0.0,
            18.0,
        ),
    };
    let distance = listener.distance(car_pos + vec3(0.0, 0.4, -1.9));
    let pose = acoustics::Pose {
        listener,
        ahead,
        up: Vec3::Y,
        sources: car_sources(car_pos),
        exhaust_occlusion: exhaust_occ,
        cut,
        enabled: true,
    };
    (pose, interior, cone_deg, distance)
}

fn profile_name(profile: AudioCameraProfile) -> &'static str {
    match profile {
        AudioCameraProfile::Exterior => "exterior",
        AudioCameraProfile::Cockpit => "cockpit",
        AudioCameraProfile::Onboard => "onboard",
        AudioCameraProfile::ReplayTv => "replay_tv",
    }
}

fn run_profile_audit(
    engine: EngineMixer,
    geometry: acoustics::Geometry,
    profile: AudioCameraProfile,
    export_wav_path: Option<&Path>,
) -> ProfileReport {
    let target = build_target(profile);
    let mixer = DriveMixer {
        engine: Some(engine),
        tires: None,
        impacts: None,
        geometry,
        binaural: false,
    };
    let mut renderer = Renderer::new(mixer, &[1, 2], SAMPLE_RATE, &target)
        .expect("Steam Audio renderer initializes for offline audit");

    let total_frames = (SCENARIO_END_S * SAMPLE_RATE) as usize;
    let mut block = Vec::with_capacity(BLOCK_FRAMES * CHANNELS);
    let mut wav_pcm = export_wav_path.map(|_| Vec::with_capacity(total_frames * CHANNELS * 2));
    let mut wot_mono = Vec::with_capacity((3.0 * SAMPLE_RATE) as usize);

    let mut global = Accum::default();
    let mut phases: [Accum; 6] = Default::default();
    let mut passby_far = Accum::default();
    let mut passby_close = Accum::default();

    let mut prev_phase = PhaseId::Idle;
    let mut cut = 1u32;
    let mut pop_seq = 0u32;
    let mut limiter_seq = 0u32;
    let mut last_shift_idx = 0u32;
    let mut last_overrun_idx = 0u32;
    let mut last_impact_sent = false;
    let mut done_frames = 0usize;

    // Laisser le worker Steam Audio calculer un premier état sur le point de départ.
    let (init_pose, _, _, _) = listener_pose_for(profile, Vec3::ZERO, PhaseId::Idle, cut);
    *target.acoustics.pose.lock().unwrap() = Some(init_pose);
    std::thread::sleep(Duration::from_millis(60));

    while done_frames < total_frames {
        let frames = BLOCK_FRAMES.min(total_frames - done_frames);
        let t = done_frames as f32 / SAMPLE_RATE;
        let phase = PhaseId::from_time(t);
        if phase != prev_phase {
            prev_phase = phase;
            if phase == PhaseId::Passby && profile == AudioCameraProfile::ReplayTv {
                cut = cut.wrapping_add(1);
                target.audio_cut.store(cut, std::sync::atomic::Ordering::Relaxed);
            }
        }

        let (rpm, boost, speed_kmh, load, under_load, launching, slip_ms, car_pos): (
            f32,
            f32,
            f32,
            f32,
            bool,
            bool,
            f32,
            Vec3,
        ) = match phase {
            PhaseId::Idle => (860.0, -0.45, 0.0, 0.0, false, false, 0.0, Vec3::ZERO),
            PhaseId::LaunchWot => {
                let lt = t - IDLE_END_S;
                if lt < 0.55 {
                    let pulse = ((lt * 11.0).floor() as u32) + 1;
                    if pulse > last_shift_idx {
                        last_shift_idx = pulse;
                        pop_seq = pop_seq.wrapping_add(1);
                        target.transients.publish(
                            0,
                            crate::drive::exhaust::ExhaustSound {
                                detonation: (pop_seq << 11) | ((SHIFT_POP as u32) << 8) | 220,
                                chatter: 0,
                            },
                        );
                    }
                    (4_900.0, 0.8, 0.0, 1.0, true, true, 0.0, Vec3::ZERO)
                } else {
                    let at = lt - 0.55;
                    let gear_idx = (at / 0.5).floor() as u32;
                    let in_gear = (at % 0.5) / 0.5;
                    let rpm = 4_200.0 + in_gear * 3_100.0;
                    if gear_idx > 0 && gear_idx + 10 > last_shift_idx {
                        last_shift_idx = gear_idx + 10;
                        pop_seq = pop_seq.wrapping_add(1);
                        target.transients.publish(
                            0,
                            crate::drive::exhaust::ExhaustSound {
                                detonation: (pop_seq << 11) | ((SHIFT_POP as u32) << 8) | 255,
                                chatter: 0,
                            },
                        );
                    }
                    let speed = 15.0 + at * 55.0;
                    (rpm, 1.0, speed, 1.0, true, false, 4.5, vec3(0.0, 0.0, at * 18.0))
                }
            }
            PhaseId::WotHigh => {
                let wt = t - LAUNCH_END_S;
                let rpm = 6_000.0 + 1_500.0 * (wt / 3.0).clamp(0.0, 1.0);
                let in_limiter = wt > 2.4;
                if in_limiter {
                    let cut_tick = ((wt - 2.4) * 14.0).floor() as u32 + 1;
                    if cut_tick > limiter_seq {
                        limiter_seq = cut_tick;
                        target
                            .transients
                            .publish((limiter_seq << 1) | 1, Default::default());
                    }
                }
                (rpm, 1.15, 118.0, 1.0, true, false, 7.5, vec3(0.0, 0.0, 30.0 + wt * 32.0))
            }
            PhaseId::Overrun => {
                let ot = t - WOT_END_S;
                let rpm = 6_200.0 - ot * 1_900.0;
                let pop_tick = (ot * 4.5).floor() as u32 + 1;
                if pop_tick > last_overrun_idx {
                    last_overrun_idx = pop_tick;
                    pop_seq = pop_seq.wrapping_add(1);
                    target.transients.publish(
                        0,
                        crate::drive::exhaust::ExhaustSound {
                            detonation: (pop_seq << 11) | ((pop_tick % 4) << 8) | 235,
                            chatter: 0,
                        },
                    );
                }
                (rpm.max(1_800.0), -0.5, 95.0 - ot * 22.0, 0.0, false, false, 2.0, vec3(0.0, 0.0, 125.0))
            }
            PhaseId::Impact => {
                if !last_impact_sent {
                    last_impact_sent = true;
                    target.impacts.send(Impacts {
                        scenery: Impact {
                            strength: 6.5,
                            energy_j: 25_000.0,
                            pan: -0.4,
                            position: vec3(1.2, 0.6, 126.0),
                            normal: vec3(-1.0, 0.0, 0.0),
                        },
                        ground: Impact {
                            strength: 4.2,
                            energy_j: 12_000.0,
                            pan: 0.0,
                            position: vec3(0.0, 0.0, 125.0),
                            normal: Vec3::Y,
                        },
                        ..Default::default()
                    });
                }
                (3_200.0, 0.1, 60.0, 0.45, true, false, 3.0, vec3(0.0, 0.0, 125.0))
            }
            PhaseId::Passby => {
                let pt = t - IMPACT_END_S;
                // Approche de -91.7 m à +91.7 m en 6 s à 110 km/h (30.56 m/s) ;
                // on place le départ à -120 m sur une rampe plus rapide pour couvrir -120 -> 0 -> +120 m.
                let z = -120.0 + (pt / 6.0) * 240.0;
                if pt > 2.95 && pt < 3.05 && last_shift_idx < 99 {
                    last_shift_idx = 99;
                    pop_seq = pop_seq.wrapping_add(1);
                    target.transients.publish(
                        0,
                        crate::drive::exhaust::ExhaustSound {
                            detonation: (pop_seq << 11) | ((SHIFT_POP as u32) << 8) | 255,
                            chatter: 0,
                        },
                    );
                }
                (6_800.0, 1.1, 110.0, 1.0, true, false, 5.0, vec3(0.0, 0.0, z))
            }
        };

        let (pose, interior, cone_deg, listener_dist) =
            listener_pose_for(profile, car_pos, phase, cut);
        *target.acoustics.pose.lock().unwrap() = Some(pose);
        target.rpm.store(rpm.to_bits(), std::sync::atomic::Ordering::Relaxed);
        target.boost.store(boost.to_bits(), std::sync::atomic::Ordering::Relaxed);
        target.speed.store(speed_kmh.to_bits(), std::sync::atomic::Ordering::Relaxed);
        target.load.store(load.to_bits(), std::sync::atomic::Ordering::Relaxed);
        target.interior.store(u32::from(interior), std::sync::atomic::Ordering::Relaxed);
        target
            .cone_angle_deg
            .store(cone_deg.to_bits(), std::sync::atomic::Ordering::Relaxed);
        target
            .listener_distance_m
            .store(listener_dist.to_bits(), std::sync::atomic::Ordering::Relaxed);
        let throttle = u32::from(launching || under_load) | (u32::from(launching) << 2);
        target.throttle.store(throttle, std::sync::atomic::Ordering::Relaxed);
        let packed = pack_tire(SurfaceKind::Gravel, speed_kmh / 3.6, slip_ms);
        for slot in &target.tires {
            slot.store(packed, std::sync::atomic::Ordering::Relaxed);
        }

        block.clear();
        renderer.render(frames, &target, |s| block.push(s));
        let snap: CameraDspSnapshot = renderer.camera_dsp.snapshot();

        let p_idx = phase as usize;
        for f in 0..frames {
            let l = block[f * 2];
            let r = block[f * 2 + 1];
            global.push_sample(l, r, snap.sat_active, snap.agc_gain_db);
            phases[p_idx].push_sample(l, r, snap.sat_active, snap.agc_gain_db);
            if phase == PhaseId::WotHigh {
                wot_mono.push(0.5 * (l + r));
            }
            if phase == PhaseId::Passby {
                let pt = (done_frames + f) as f32 / SAMPLE_RATE - IMPACT_END_S;
                let z = -120.0 + (pt / 6.0) * 240.0;
                let d = (z * z + 2.5 * 2.5).sqrt();
                if d >= 70.0 && z < 0.0 {
                    passby_far.push_sample(l, r, snap.sat_active, snap.agc_gain_db);
                } else if d <= 8.0 {
                    passby_close.push_sample(l, r, snap.sat_active, snap.agc_gain_db);
                }
            }
            if let Some(pcm) = &mut wav_pcm {
                let li = (l.clamp(-1.0, 1.0) * 32_767.0).round() as i16;
                let ri = (r.clamp(-1.0, 1.0) * 32_767.0).round() as i16;
                pcm.extend_from_slice(&li.to_le_bytes());
                pcm.extend_from_slice(&ri.to_le_bytes());
            }
        }
        done_frames += frames;
    }

    if let (Some(path), Some(pcm)) = (export_wav_path, wav_pcm) {
        let wav = wrap_pcm_wav(&pcm, CHANNELS as u16, SAMPLE_RATE as u32);
        if let Some(parent) = path.parent() {
            let _ = fs::create_dir_all(parent);
        }
        fs::write(path, wav).expect("write audit wav");
    }

    let phase_names = [
        "idle",
        "launch_wot",
        "wot_high",
        "overrun",
        "impact",
        "passby",
    ];
    let mut phase_map = BTreeMap::new();
    for (name, acc) in phase_names.into_iter().zip(&phases) {
        phase_map.insert(name.to_owned(), acc.to_phase_metrics());
    }
    let (agc_min, agc_max, agc_swing) = global.agc_range();
    let (_, _, passby_agc_swing) = phases[PhaseId::Passby as usize].agc_range();

    ProfileReport {
        profile: profile_name(profile).to_owned(),
        duration_s: SCENARIO_END_S,
        global_rms_dbfs: global.rms_dbfs(),
        global_peak_dbfs: global.peak_dbfs(),
        global_crest_factor_db: global.peak_dbfs() - global.rms_dbfs(),
        sat_duty_idle_pct: phases[PhaseId::Idle as usize].sat_duty_pct(),
        sat_duty_wot_pct: phases[PhaseId::WotHigh as usize].sat_duty_pct(),
        sat_duty_pops_pct: phases[PhaseId::LaunchWot as usize]
            .sat_duty_pct()
            .max(phases[PhaseId::Overrun as usize].sat_duty_pct()),
        sat_duty_passby_close_pct: passby_close.sat_duty_pct(),
        agc_gain_min_db: agc_min,
        agc_gain_max_db: agc_max,
        agc_swing_db: agc_swing,
        passby_far_rms_dbfs: passby_far.rms_dbfs(),
        passby_close_rms_dbfs: passby_close.rms_dbfs(),
        passby_close_crest_db: passby_close.peak_dbfs() - passby_close.rms_dbfs(),
        passby_agc_swing_db: passby_agc_swing,
        stereo_correlation: global.stereo_correlation(),
        dc_offset_abs: global.dc_offset_abs(),
        hard_clips_count: global.hard_clips,
        non_finite_count: global.non_finite,
        bands_wot_db: compute_five_bands_db(&wot_mono, SAMPLE_RATE),
        phases: phase_map,
    }
}

fn run_audit_suite(source_label: &str, mut make_engine: impl FnMut() -> EngineMixer, out_dir: Option<&Path>) -> AuditReport {
    let geometry = flat_stage_geometry();
    let mut profiles = BTreeMap::new();
    for profile in [
        AudioCameraProfile::Exterior,
        AudioCameraProfile::Cockpit,
        AudioCameraProfile::Onboard,
        AudioCameraProfile::ReplayTv,
    ] {
        let wav_path = out_dir.map(|dir| dir.join(format!("{}.wav", profile_name(profile))));
        let report = run_profile_audit(make_engine(), geometry.clone(), profile, wav_path.as_deref());
        profiles.insert(profile_name(profile).to_owned(), report);
    }
    let audit = AuditReport {
        source: source_label.to_owned(),
        sample_rate_hz: SAMPLE_RATE as u32,
        duration_s: SCENARIO_END_S,
        profiles,
    };
    if let Some(dir) = out_dir {
        let _ = fs::create_dir_all(dir);
        let json = serde_json::to_string_pretty(&audit).expect("serialize audit_report.json");
        fs::write(dir.join("audit_report.json"), json).expect("write audit_report.json");
    }
    audit
}

fn run_optional_replay_audit(replay_path: &Path, out_dir: &Path) {
    let replay = match SavedReplay::load(replay_path) {
        Ok(r) => r,
        Err(err) => {
            eprintln!("Impossible de charger le replay {}: {err}", replay_path.display());
            return;
        }
    };
    let sample_count = replay.samples.len();
    let duration_s = replay.total_time_s.min(16.0);
    let total_frames = (duration_s * SAMPLE_RATE) as usize;
    let geometry = flat_stage_geometry();
    let mut report_map = BTreeMap::new();

    for profile in [
        AudioCameraProfile::Exterior,
        AudioCameraProfile::Cockpit,
        AudioCameraProfile::Onboard,
        AudioCameraProfile::ReplayTv,
    ] {
        let target = build_target(profile);
        let mixer = DriveMixer {
            engine: Some(calibrated_synthetic_bank()),
            tires: None,
            impacts: None,
            geometry: geometry.clone(),
            binaural: false,
        };
        let mut renderer = Renderer::new(mixer, &[1, 2], SAMPLE_RATE, &target)
            .expect("Steam Audio renderer initializes for replay audit");
        let mut block = Vec::with_capacity(BLOCK_FRAMES * CHANNELS);
        let mut global = Accum::default();
        let mut done = 0usize;
        while done < total_frames && sample_count > 0 {
            let frames = BLOCK_FRAMES.min(total_frames - done);
            let frac = done as f32 / total_frames.max(1) as f32;
            let idx = ((frac * (sample_count - 1) as f32) as usize).min(sample_count - 1);
            let sample = replay.samples[idx];
            let pos = Vec3::from_array(sample.position);
            let speed_kmh = Vec3::from_array(sample.velocity).length() * 3.6;
            let (pose, interior, cone_deg, dist) =
                listener_pose_for(profile, pos, PhaseId::WotHigh, 1);
            *target.acoustics.pose.lock().unwrap() = Some(pose);
            target.rpm.store(sample.rpm.to_bits(), std::sync::atomic::Ordering::Relaxed);
            target.speed.store(speed_kmh.to_bits(), std::sync::atomic::Ordering::Relaxed);
            target.interior.store(u32::from(interior), std::sync::atomic::Ordering::Relaxed);
            target.cone_angle_deg.store(cone_deg.to_bits(), std::sync::atomic::Ordering::Relaxed);
            target.listener_distance_m.store(dist.to_bits(), std::sync::atomic::Ordering::Relaxed);
            target.throttle.store(1, std::sync::atomic::Ordering::Relaxed);
            target.load.store(0.8_f32.to_bits(), std::sync::atomic::Ordering::Relaxed);
            block.clear();
            renderer.render(frames, &target, |s| block.push(s));
            let snap = renderer.camera_dsp.snapshot();
            for f in 0..frames {
                global.push_sample(block[f * 2], block[f * 2 + 1], snap.sat_active, snap.agc_gain_db);
            }
            done += frames;
        }
        report_map.insert(profile_name(profile).to_owned(), global.to_phase_metrics());
    }
    let json = serde_json::to_string_pretty(&report_map).expect("serialize replay audit json");
    let _ = fs::create_dir_all(out_dir);
    let _ = fs::write(out_dir.join("replay_audit_report.json"), json);
}

#[test]
fn audit_synthetic_envelopes_within_targets() {
    let out_dir = std::env::var_os("CMR2_AUDIO_AUDIT_DIR").map(PathBuf::from);
    if let Some(dir) = &out_dir
        && let Some(replay_path) = std::env::var_os("CMR2_AUDIO_AUDIT_REPLAY").map(PathBuf::from)
    {
        run_optional_replay_audit(&replay_path, dir);
    }

    let report = run_audit_suite("synthetic_calibrated", calibrated_synthetic_bank, out_dir.as_deref());

    // Toujours vérifier la stabilité numérique absolue sur les 4 profils.
    for (name, p) in &report.profiles {
        assert_eq!(p.non_finite_count, 0, "{name}: non-finite samples detected");
        assert_eq!(p.hard_clips_count, 0, "{name}: hard clips detected ({})", p.hard_clips_count);
        assert!(p.dc_offset_abs < 1e-3, "{name}: dc_offset_abs={} >= 1e-3", p.dc_offset_abs);
        assert!(
            p.global_peak_dbfs < -0.1,
            "{name}: global_peak_dbfs={} >= -0.1",
            p.global_peak_dbfs
        );
    }

    let ext = &report.profiles["exterior"];
    let cok = &report.profiles["cockpit"];
    let onb = &report.profiles["onboard"];
    let tv = &report.profiles["replay_tv"];

    eprintln!("=== AUD-04 SUMMARY ===");
    for (name, p) in &report.profiles {
        let wot = &p.phases["wot_high"];
        eprintln!(
            "{name:9} | wot_rms={:6.2} dBFS crest={:5.2} dB | idle_sat={:5.2}% wot_sat={:5.2}% pops_sat={:5.2}% | far={:6.2} close={:6.2} tv_crest={:5.2} agc_sw={:5.2} dB | corr={:5.3} dc={:.2e} peak={:6.2} dBFS",
            wot.rms_dbfs,
            wot.crest_factor_db,
            p.sat_duty_idle_pct,
            p.sat_duty_wot_pct,
            p.sat_duty_pops_pct,
            p.passby_far_rms_dbfs,
            p.passby_close_rms_dbfs,
            p.passby_close_crest_db,
            p.passby_agc_swing_db,
            p.stereo_correlation,
            p.dc_offset_abs,
            p.global_peak_dbfs,
        );
    }

    // Export optionnel sur banque locale réelle si disponible (ex. cars/impreza/sound).
    if let Some(dir) = &out_dir {
        for (label, rel) in [("impreza", "cars/impreza/sound"), ("stratos", "cars/stratos/sound")] {
            let folder = Path::new(rel);
            if folder.join("bank.json").is_file() {
                let sub = dir.join(label);
                let empty = Path::new("");
                let loader = || {
                    AudioSource::Folder(folder)
                        .load(empty)
                        .expect("local car bank loads")
                };
                if AudioSource::Folder(folder).load(empty).is_ok() {
                    let _ = run_audit_suite(label, loader, Some(&sub));
                }
            }
        }
    }

    // Garde-fous acoustiques essentiels (non-régression).
    assert!(ext.phases["wot_high"].rms_dbfs > -24.0, "Exterior WOT too quiet: {}", ext.phases["wot_high"].rms_dbfs);
    assert!(cok.phases["wot_high"].rms_dbfs > -24.0, "Cockpit WOT too quiet: {}", cok.phases["wot_high"].rms_dbfs);
    assert!(onb.phases["wot_high"].rms_dbfs > -24.0, "Onboard WOT too quiet: {}", onb.phases["wot_high"].rms_dbfs);
    assert!(tv.passby_close_rms_dbfs > -20.0, "ReplayTv passby too quiet: {}", tv.passby_close_rms_dbfs);
    assert!(tv.stereo_correlation > 0.70, "ReplayTv should be quasi-mono: {}", tv.stereo_correlation);
    assert!(tv.bands_wot_db.air_over_7500_hz < ext.bands_wot_db.air_over_7500_hz - 4.0,
        "ReplayTv should roll off >7.5 kHz vs Exterior: tv={} ext={}",
        tv.bands_wot_db.air_over_7500_hz, ext.bands_wot_db.air_over_7500_hz);
    assert!(onb.bands_wot_db.sub_150_hz < ext.bands_wot_db.sub_150_hz - 1.5,
        "Onboard should roll off <150 Hz vs Exterior: onb={} ext={}",
        onb.bands_wot_db.sub_150_hz, ext.bands_wot_db.sub_150_hz);
}
