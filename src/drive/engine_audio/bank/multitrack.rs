use std::collections::BTreeMap;

use crate::Result;

use super::{
    EnginePair,
    config::{CurvePoint, EmitterBus, MultitrackMixSpec, TurboSpoolSpec},
    super::{
        calibration::DEFAULT_NOMINAL_RMS,
        smoothstep,
        wav::{Pcm, SampleLoop},
    },
};

/// Control-rate curve evaluation interval in audio samples (~1.33 ms at 48 kHz).
pub(super) const CONTROL_BLOCK: usize = 64;

pub(super) struct RpmLayer {
    pub(super) rpm: f32,
    pub(super) gain: f32,
    pub(super) pair: EnginePair,
}

pub(super) struct TurboSpool {
    loop_sample: SampleLoop,
    gain: f32,
    min_pitch: f32,
    max_pitch: f32,
    gain_db: Option<f32>,
    volume_db_curve: Vec<CurvePoint>,
    pitch_octaves_curve: Vec<CurvePoint>,
    current_pitch: f32,
    pitch_step: f32,
    current_gain: f32,
    gain_step: f32,
    primed: bool,
}

impl TurboSpool {
    pub(super) fn from_spec(
        spec: &TurboSpoolSpec,
        entries: &BTreeMap<&str, &[u8]>,
        prelooped: bool,
    ) -> Result<Self> {
        let mut loop_sample = SampleLoop::load_with_options(entries, &spec.file, 0, prelooped)?;
        loop_sample.pcm.normalize_rms(DEFAULT_NOMINAL_RMS, 18.0);
        Ok(Self {
            loop_sample,
            gain: spec.gain,
            min_pitch: spec.min_pitch,
            max_pitch: spec.max_pitch,
            gain_db: spec.gain_db,
            volume_db_curve: spec.volume_db_curve.clone(),
            pitch_octaves_curve: spec.pitch_octaves_curve.clone(),
            current_pitch: spec.min_pitch,
            pitch_step: 0.0,
            current_gain: 0.0,
            gain_step: 0.0,
            primed: false,
        })
    }

    pub(super) fn reset_control(&mut self) {
        self.primed = false;
    }

    pub(super) fn update_control(&mut self, boost: f32, load: f32, rpm_norm: f32, block_len: usize) {
        let (target_pitch, target_gain) = if !self.volume_db_curve.is_empty() {
            let db = fmod_slider_to_db(eval_curve(&self.volume_db_curve, boost))
                + self.gain_db.unwrap_or(0.0);
            let gain = db_to_linear(db);
            let pitch = if !self.pitch_octaves_curve.is_empty() {
                (2.0 * eval_curve(&self.pitch_octaves_curve, boost))
                    .exp2()
                    .clamp(0.25, 2.2)
            } else {
                self.min_pitch + (self.max_pitch - self.min_pitch) * boost.clamp(0.0, 1.0)
            };
            (pitch, gain)
        } else {
            let pitch = self.min_pitch
                + (self.max_pitch - self.min_pitch) * (0.65 * boost + 0.35 * rpm_norm);
            let gain = self.gain * boost.max(0.0).powf(1.2) * (0.25 + 0.75 * load);
            (pitch, gain)
        };
        if !self.primed || block_len <= 1 {
            self.current_pitch = target_pitch;
            self.current_gain = target_gain;
            self.pitch_step = 0.0;
            self.gain_step = 0.0;
            self.primed = true;
        } else {
            let inv = 1.0 / block_len as f32;
            self.pitch_step = (target_pitch - self.current_pitch) * inv;
            self.gain_step = (target_gain - self.current_gain) * inv;
        }
    }

    pub(super) fn sample(&mut self, sample_rate: f32, cubic: bool) -> f32 {
        let pitch = self.current_pitch;
        let t_gain = self.current_gain;
        self.current_pitch += self.pitch_step;
        self.current_gain += self.gain_step;
        let step = self.loop_sample.pcm.rate * pitch / sample_rate;
        let s = if cubic {
            self.loop_sample.sample_cubic(step)
        } else {
            self.loop_sample.sample(step)
        };
        s * t_gain
    }
}

#[derive(Clone)]
pub(super) struct MultitrackClip {
    loop_sample: SampleLoop,
    start_rpm: f32,
    end_rpm: f32,
    ref_rpm: f32,
    gain_lin: f32,
    fade_in: Option<[CurvePoint; 2]>,
    fade_out: Option<[CurvePoint; 2]>,
    current_fade_gain: f32,
    fade_gain_step: f32,
    active: bool,
    primed: bool,
}

#[derive(Clone)]
pub(super) struct ThrottleOneshot {
    pub(super) pcm: Pcm,
    threshold: f32,
    rearm: f32,
    gain_lin: f32,
    cooldown_s: f32,
    pub(super) cursor: f32,
    pub(super) cooldown: f32,
    pub(super) armed: bool,
}

impl ThrottleOneshot {
    fn reset(&mut self) {
        self.cursor = self.pcm.samples.len() as f32;
        self.cooldown = 0.0;
        self.armed = true;
    }
}

#[derive(Clone)]
pub(super) struct MultitrackTrack {
    bus: EmitterBus,
    gain_db: f32,
    rpm_db: Vec<CurvePoint>,
    throttle_db: Vec<CurvePoint>,
    cone_db: Vec<CurvePoint>,
    distance_db: Vec<CurvePoint>,
    clips: Vec<MultitrackClip>,
    pub(super) oneshots: Vec<ThrottleOneshot>,
    current_gain: f32,
    gain_step: f32,
    target_gain: f32,
    primed: bool,
}

#[derive(Clone)]
pub(super) struct MultitrackMix {
    master_db: f32,
    pub(super) tracks: Vec<MultitrackTrack>,
}

impl MultitrackMix {
    pub(super) fn load(
        spec: &MultitrackMixSpec,
        entries: &BTreeMap<&str, &[u8]>,
        prelooped: bool,
        loop_cache: &mut BTreeMap<String, SampleLoop>,
        pcm_cache: &mut BTreeMap<String, Pcm>,
    ) -> Result<Self> {
        let mut tracks = Vec::with_capacity(spec.tracks.len());
        for t in &spec.tracks {
            let mut clips = Vec::with_capacity(t.clips.len());
            for c in &t.clips {
                let mut loop_sample = if let Some(cached) = loop_cache.get(&c.file) {
                    cached.clone()
                } else {
                    let loaded = SampleLoop::load_with_options(entries, &c.file, 0, prelooped)?;
                    loop_cache.insert(c.file.clone(), loaded.clone());
                    loaded
                };
                // Slight deterministic phase offset per clip instance so shared loops never comb-filter.
                let phase_seed = (tracks.len() * 17 + clips.len() * 31) % 100;
                loop_sample.position = loop_sample.restart
                    + (loop_sample.end - loop_sample.restart) * (phase_seed as f32 / 100.0);
                let fade_in = c.fade_in.map(|[a, b]| {
                    [
                        CurvePoint {
                            x: a,
                            y: 0.0,
                            shape: c.fade_in_shape,
                        },
                        CurvePoint {
                            x: b,
                            y: 1.0,
                            shape: 0.0,
                        },
                    ]
                });
                let fade_out = c.fade_out.map(|[a, b]| {
                    [
                        CurvePoint {
                            x: a,
                            y: 1.0,
                            shape: c.fade_out_shape,
                        },
                        CurvePoint {
                            x: b,
                            y: 0.0,
                            shape: 0.0,
                        },
                    ]
                });
                clips.push(MultitrackClip {
                    loop_sample,
                    start_rpm: c.start_rpm,
                    end_rpm: c.end_rpm,
                    ref_rpm: c.ref_rpm,
                    gain_lin: db_to_linear(c.gain_db),
                    fade_in,
                    fade_out,
                    current_fade_gain: 0.0,
                    fade_gain_step: 0.0,
                    active: false,
                    primed: false,
                });
            }
            let mut oneshots = Vec::with_capacity(t.oneshots.len());
            for os in &t.oneshots {
                let pcm = if let Some(cached) = pcm_cache.get(&os.file) {
                    cached.clone()
                } else {
                    let loaded = Pcm::load(entries, &os.file)?;
                    pcm_cache.insert(os.file.clone(), loaded.clone());
                    loaded
                };
                let len = pcm.samples.len() as f32;
                oneshots.push(ThrottleOneshot {
                    pcm,
                    threshold: os.threshold,
                    rearm: os.rearm,
                    gain_lin: db_to_linear(os.gain_db),
                    cooldown_s: os.cooldown_s,
                    cursor: len,
                    cooldown: 0.0,
                    armed: true,
                });
            }
            tracks.push(MultitrackTrack {
                bus: t.bus,
                gain_db: t.gain_db,
                rpm_db: t.rpm_db.clone(),
                throttle_db: t.throttle_db.clone(),
                cone_db: t.cone_db.clone(),
                distance_db: t.distance_db.clone(),
                clips,
                oneshots,
                current_gain: 0.0,
                gain_step: 0.0,
                target_gain: 0.0,
                primed: false,
            });
        }
        Ok(Self {
            master_db: spec.master_db,
            tracks,
        })
    }

    /// Mesure offline le niveau RMS de référence `(engine, exhaust)` à pleine charge
    /// (5 000 tr/min, throttle = 1.0) sur un clone sans altérer la lecture ni les courbes FMOD.
    pub(super) fn measure_reference_rms(&self, ref_rpm: f32) -> [f32; 2] {
        let mut probe = self.clone();
        probe.reset_oneshots();
        const SR: f32 = 48_000.0;
        const FRAMES: usize = 24_000;
        let mut sum_sq = [0.0_f64; 2];
        for i in 0..FRAMES {
            if i % CONTROL_BLOCK == 0 {
                probe.update_control(ref_rpm, 1.0, 15.0, 4.0, CONTROL_BLOCK);
            }
            let s = probe.sample(ref_rpm, 1.0, 1.0, SR, true);
            sum_sq[0] += f64::from(s[0]) * f64::from(s[0]);
            sum_sq[1] += f64::from(s[1]) * f64::from(s[1]);
        }
        [
            (sum_sq[0] / FRAMES as f64).sqrt() as f32,
            (sum_sq[1] / FRAMES as f64).sqrt() as f32,
        ]
    }

    pub(super) fn reset_oneshots(&mut self) {
        for track in &mut self.tracks {
            track.primed = false;
            for clip in &mut track.clips {
                clip.primed = false;
            }
            for os in &mut track.oneshots {
                os.reset();
            }
        }
    }

    /// Evaluates track and clip curve gains once per control block.
    pub(super) fn update_control(
        &mut self,
        rpm: f32,
        throttle: f32,
        cone_angle_deg: f32,
        distance_m: f32,
        block_len: usize,
    ) {
        let inv = if block_len > 1 {
            1.0 / block_len as f32
        } else {
            0.0
        };
        for track in &mut self.tracks {
            let mut db = self.master_db + track.gain_db;
            if !track.rpm_db.is_empty() {
                db += fmod_slider_to_db(eval_curve(&track.rpm_db, rpm));
            }
            if !track.throttle_db.is_empty() {
                db += fmod_slider_to_db(eval_curve(&track.throttle_db, throttle));
            }
            if !track.cone_db.is_empty() {
                db += fmod_slider_to_db(eval_curve(&track.cone_db, cone_angle_deg));
            }
            if !track.distance_db.is_empty() {
                db += fmod_slider_to_db(eval_curve(&track.distance_db, distance_m));
            }
            let target_gain = db_to_linear(db);
            track.target_gain = target_gain;
            if !track.primed || block_len <= 1 {
                track.current_gain = target_gain;
                track.gain_step = 0.0;
                track.primed = true;
            } else {
                track.gain_step = (target_gain - track.current_gain) * inv;
            }
            if target_gain < 1e-4 && track.current_gain < 1e-4 {
                for clip in &mut track.clips {
                    clip.active = false;
                    clip.current_fade_gain = 0.0;
                    clip.fade_gain_step = 0.0;
                    clip.primed = true;
                }
                continue;
            }
            for clip in &mut track.clips {
                let in_range = rpm >= clip.start_rpm && rpm <= clip.end_rpm;
                let target_fade = if in_range {
                    let fade_in = clip.fade_in.as_ref().map_or(1.0, |c| eval_curve(c, rpm));
                    let fade_out = clip.fade_out.as_ref().map_or(1.0, |c| eval_curve(c, rpm));
                    fade_in * fade_out
                } else {
                    0.0
                };
                if !clip.primed || block_len <= 1 {
                    clip.current_fade_gain = target_fade;
                    clip.fade_gain_step = 0.0;
                    clip.primed = true;
                } else {
                    clip.fade_gain_step = (target_fade - clip.current_fade_gain) * inv;
                }
                clip.active = target_fade >= 1e-4 || clip.current_fade_gain >= 1e-4;
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn sample(
        &mut self,
        rpm: f32,
        throttle: f32,
        prev_throttle: f32,
        sample_rate: f32,
        paused: bool,
    ) -> [f32; 2] {
        let dt = 1.0 / sample_rate;
        let mut out = [0.0_f32; 2];
        for track in &mut self.tracks {
            let track_gain = track.current_gain;
            track.current_gain += track.gain_step;
            if track_gain < 1e-4 && track.target_gain < 1e-4 {
                if !paused {
                    for os in &mut track.oneshots {
                        os.cooldown = (os.cooldown - dt).max(0.0);
                        if throttle < os.rearm {
                            os.armed = true;
                        }
                        let len = os.pcm.samples.len() as f32;
                        if os.cursor < len {
                            os.cursor = (os.cursor + os.pcm.rate * dt).min(len);
                        }
                    }
                }
                continue;
            }
            let bus_idx = usize::from(track.bus == EmitterBus::Exhaust);
            for clip in &mut track.clips {
                if !clip.active {
                    continue;
                }
                let fade = clip.current_fade_gain;
                clip.current_fade_gain += clip.fade_gain_step;
                if fade < 1e-4 {
                    continue;
                }
                let ratio = if clip.ref_rpm > 0.0 {
                    (rpm / clip.ref_rpm).clamp(0.25, 2.60)
                } else {
                    1.0
                };
                let step = clip.loop_sample.pcm.rate * ratio / sample_rate;
                out[bus_idx] +=
                    clip.loop_sample.sample_cubic(step) * (fade * clip.gain_lin * track_gain);
            }
            if !paused {
                for os in &mut track.oneshots {
                    os.cooldown = (os.cooldown - dt).max(0.0);
                    if throttle < os.rearm {
                        os.armed = true;
                    }
                    if os.armed
                        && os.cooldown == 0.0
                        && prev_throttle < os.threshold
                        && throttle >= os.threshold
                    {
                        os.cursor = 0.0;
                        os.armed = false;
                        os.cooldown = os.cooldown_s;
                    }
                    let len = os.pcm.samples.len() as f32;
                    if os.cursor < len {
                        out[bus_idx] += os.pcm.at(os.cursor) * os.gain_lin * track_gain;
                        os.cursor = (os.cursor + os.pcm.rate * dt).min(len);
                    }
                }
            }
        }
        out
    }
}

pub(super) fn sample_layer_stack(layers: &mut [RpmLayer], rpm: f32, sample_rate: f32) -> [f32; 2] {
    if layers.is_empty() {
        return [0.0, 0.0];
    }
    let mut active = 0usize;
    let mut cross_t = 0.0_f32;
    let last = layers.len() - 1;
    if rpm <= layers[0].rpm {
        active = 0;
        cross_t = 0.0;
    } else if rpm >= layers[last].rpm {
        active = last;
        cross_t = 0.0;
    } else {
        for i in 0..last {
            let low = layers[i].rpm;
            let high = layers[i + 1].rpm;
            if rpm <= high {
                let span = (high - low).max(1.0);
                active = i;
                cross_t = smoothstep(rpm, low + 0.08 * span, high - 0.08 * span);
                break;
            }
        }
    }
    let (w0, w1) = if active < last && cross_t > 0.0 {
        let angle = cross_t * std::f32::consts::FRAC_PI_2;
        (angle.cos(), angle.sin())
    } else {
        (1.0, 0.0)
    };
    let mut out = [0.0_f32; 2];
    for (i, layer) in layers.iter_mut().enumerate() {
        let [f, r] = layer
            .pair
            .sample_for_rpm(rpm, layer.rpm, sample_rate, 0.35, 2.25);
        let weight = if i == active {
            w0 * layer.gain
        } else if i == active + 1 {
            w1 * layer.gain
        } else {
            0.0
        };
        if weight > 0.0 {
            out[0] += f * weight;
            out[1] += r * weight;
        }
    }
    out
}

fn eval_curve(pts: &[CurvePoint], x: f32) -> f32 {
    if pts.is_empty() {
        return 0.0;
    }
    if x <= pts[0].x {
        return pts[0].y;
    }
    let last = pts.len() - 1;
    if x >= pts[last].x {
        return pts[last].y;
    }
    for pair in pts.windows(2) {
        let (p0, p1) = (pair[0], pair[1]);
        if x <= p1.x {
            let t = ((x - p0.x) / (p1.x - p0.x).max(1e-6)).clamp(0.0, 1.0);
            let u = if p0.shape.abs() < 1e-5 {
                t
            } else {
                let p = 1.0 + 3.03 * p0.shape.abs();
                if p0.shape > 0.0 {
                    t.powf(p)
                } else {
                    1.0 - (1.0 - t).powf(p)
                }
            };
            return p0.y + (p1.y - p0.y) * u;
        }
    }
    pts[last].y
}

// Exact FMOD volume slider mapping extracted from MPGS d65ba128 in gra_subaru_555.bank.
const FMOD_VOL_MAP: [(f32, f32); 9] = [
    (-42.0, -80.0),
    (-39.0, -60.0),
    (-36.0, -50.0),
    (-32.0, -40.0),
    (-27.0, -30.0),
    (-20.0, -20.0),
    (-10.0, -10.0),
    (0.0, 0.0),
    (10.0, 10.0),
];

fn fmod_slider_to_db(slider: f32) -> f32 {
    if slider <= FMOD_VOL_MAP[0].0 {
        return -80.0;
    }
    let last = FMOD_VOL_MAP[FMOD_VOL_MAP.len() - 1];
    if slider >= last.0 {
        return last.1 + (slider - last.0);
    }
    for pair in FMOD_VOL_MAP.windows(2) {
        let ((x0, y0), (x1, y1)) = (pair[0], pair[1]);
        if slider <= x1 {
            return y0 + (y1 - y0) * (slider - x0) / (x1 - x0);
        }
    }
    0.0
}

fn db_to_linear(db: f32) -> f32 {
    if db <= -79.5 {
        0.0
    } else {
        10.0_f32.powf(db / 20.0)
    }
}
